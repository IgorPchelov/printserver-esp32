/*
 * PwgToPcl.h - streaming image/pwg-raster decoder + PCL 5 generator.
 *
 * PWG raster format (PWG 5102.4, verified against libcups raster-stream.c
 * and Android's lib_pwg.c producer):
 *   - 4-byte sync 0x52615332 ("RaS2", big-endian)
 *   - per page: 1796-byte cups_page_header2_t, multi-byte ints big-endian
 *   - then rows, compressed with modified PackBits:
 *       repeatCount byte N: this row is repeated (N+1) times
 *       per row: control bytes where
 *         0..127   -> repeat following bpp bytes (n+1) times
 *         128      -> fill rest of line with 0xFF (white)
 *         129..255 -> copy (257-n) literal bytes
 *     bpp = bytes per pixel (1 for 8-bit gray/SW, 3 for sRGB)
 *
 * PCL 5 output (generic PCL laser printer): reset, resolution, raster
 * graphics mode with 1 bit/pixel rows, end graphics, form feed per page.
 *
 * The class is a pull-parser: feed() consumes input bytes as they arrive
 * from the spool file; generated PCL bytes land in an internal ring buffer
 * and leave it ONLY through pump(), which calls the output sink one byte
 * at a time under a caller-supplied time budget. That keeps the print
 * engine non-blocking (2.4.3): a busy printer pauses pump() for one
 * budget slice, loop() services the web panel meanwhile, and the same
 * byte is retried - the previous all-blocking design froze the box for
 * 120 s PER OUTPUT BYTE on a hung port.
 *
 * Contract with the engine:
 *   feed() ALWAYS consumes the byte it was given, whatever it returns:
 *     OK    - decoded, output queued (or deferred to a pending emission)
 *     HELD  - output backpressure: STOP feeding input; pump() first
 *             (the byte was consumed - do NOT re-feed it)
 *     FAIL  - job is dead (bad input, or the sink hard-failed)
 *   The engine must not call feed() while needsPump() is true.
 *
 * Part of the GPLv3 port of gianluca-nitti/printserver-esp8266.
 */
#pragma once
#include <Arduino.h>
#include "config.h"

#define PWG_SYNC       0x52615332u
#define PWG_HDR_SIZE   1796
// verified with a host-compiled offsetof() run (tests/hdrsize.c):
#define PWG_OFF_HWRES_X    276
#define PWG_OFF_HWRES_Y    280
#define PWG_OFF_NUMCOPIES  348
#define PWG_OFF_PAGESIZE   352   // PageSize[2], points
#define PWG_OFF_WIDTH      372
#define PWG_OFF_HEIGHT     376
#define PWG_OFF_BPP        388   // cupsBitsPerPixel
#define PWG_OFF_BYTESLINE  392
#define PWG_OFF_COLORSPACE 400
#define PWG_OFF_INTEGER    452   // cupsInteger[16]

class PwgToPcl {
public:
  // Sink verdict per byte: OK = taken; HOLD = not taken, retry later
  // (printer busy over the write budget); FAIL = dead sink, abort job.
  enum class Sink : uint8_t { OK = 0, HOLD, FAIL };
  typedef Sink (*OutFn)(void* ctx, uint8_t b);
  // 2.6.1 (field report 10): OPTIONAL batch sink - one call per WHOLE ring
  // drain instead of one call per byte. A per-byte sink costs a
  // writeByteBudget() round trip per PCL byte: each round trip re-runs the
  // acceptance wait + strobe handshake (~80-120 us on a live printer), and
  // a 518 KB Android page (259 000 output bytes) burned ~30 s of pure
  // per-byte overhead on top of the printer's own pace. The batch sink
  // gets the whole contiguous run from the ring at once (still
  // budget-bounded: the sink returns HOLD when IT wants to give the loop a
  // slice). Legacy per-byte sinks keep working: begin(out, ctx) leaves
  // batchOut null and pump() falls back to the byte loop.
  // 2.6.18 (field report 27, "half sheet, whole after reboot"): the sink
  // ALSO reports how many bytes it actually took through `done` - a
  // budget-expiry mid-run leaves the strobed prefix in the port, and the
  // decoder used to drop those bytes (HOLD was interpreted as "nothing
  // taken"). The lost prefix was re-... no, it was LOST: the retried run
  // started at oHead while the printer had already consumed done bytes of
  // it, so every such slip shifted the PCL stream by that many bytes - a
  // shifted raster row boundary, which prints as a corrupted half page and
  // disappears on a fresh boot when the printer's timing does not trip
  // the budget. Returning `done` closes the hole: the ring advances by
  // exactly what left the port, no byte is sent twice, none is dropped.
  // (done == 0 on HOLD = the old behaviour, nothing was taken.)
  typedef Sink (*BatchOutFn)(void* ctx, const uint8_t* buf, size_t len,
                             size_t& done);
  void setBatchOut(BatchOutFn fn) { batchOut = fn; }

  // feed() verdict; FAIL == 0 so `if (!feed(b))` keeps working.
  enum class Feed : uint8_t { FAIL = 0, OK, HELD };

  void begin(OutFn out, void* ctx) {
    this->out = out; this->ctx = ctx;
    // 2.6.19: begin() no longer clears batchOut - PrintEngine arms the
    // decoder once (begin + setBatchOut) and REUSES the sink across jobs
    // (the .ino installs its LPT batch sink once at boot; per-job begin
    // used to wipe it, and the re-arm dance after every job was a defect
    // magnet: a path that forgot setBatchOut silently paid the 2.6.1
    // per-byte ceremony). A caller that WANTS the legacy per-byte sink
    // passes it here explicitly or calls setBatchOut(nullptr).
    phase = Phase::SYNC;
    fill = 0; syncVal = 0;
    pages = rowsOut = inRow = outRow = 0;
    fedBytes = 0;
    lastErr = nullptr;
    outFailed = false;
    oHead = 0; oCount = 0;
    pendEmit = Emit::NONE; pendEpiAfter = false;
    pendRepeats = 0; pendCmdLen = 0; pendRowLen = 0;
    pageOpen = false;
  }

  // Feed one input byte (see the contract above: the byte is consumed
  // even when the result is HELD). Row-unit note (verified against CUPS
  // cups/raster-stream.c): the PackBits "pixel" unit is
  // (cupsBitsPerPixel+7)/8 BYTES, so 1-bit rows repeat single bytes just
  // like 8-bit rows - the run decoding below is bit-depth agnostic.
  // Only the final unpacking of lineBuf into bits differs per depth.
  Feed feed(uint8_t b) {
    if (outFailed) {                   // the sink failed earlier (dead LPT):
      if (!lastErr) lastErr = "output stalled";   // abort instead of
      return Feed::FAIL;               // hammering it for the rest of the job
    }
    fedBytes++;                       // 2.4.10: INPUT progress (see fedBytes)
    switch (phase) {
      case Phase::SYNC:
        syncVal = (syncVal << 8) | b;
        if (++fill == 4) {
          if (syncVal != PWG_SYNC) { lastErr = "bad sync"; return Feed::FAIL; }
          phase = Phase::HDR; fill = 0;
        }
        break;
      case Phase::HDR:
        hdr[fill++] = b;
        if (fill == PWG_HDR_SIZE) {
          if (!parseHeader()) { lastErr = lastErr ? lastErr : "bad header"; return Feed::FAIL; }
          pageOpen = true;
          pendEmit = Emit::PROLOGUE;   // generated by pump() (see gen*())
          phase = Phase::ROWCTL; fill = 0;
          // 2.6.18 (field report 27, "dropped: line too wide" on sheet 2):
          // a NEW page starts with a clean row slate. inRow was zeroed ONLY
          // in begin(), never at the page boundary: finishLine() ends a page
          // by switching phase to HDR with inRow still at hdrH (or above),
          // so sheet 2's FIRST finishLine() did `inRow += rowRepeat` against
          // sheet 1's total, tripped `inRow >= hdrH` immediately, and the
          // decoder declared sheet 2 complete after one row. The rest of
          // sheet 2 was then consumed as a 1796-byte "page header" -
          // parseHeader() read width/height from row-byte offsets and the
          // job died as "line too wide" (or "bad header") at the ~42%-of-
          // input mark that is exactly the end of sheet 1 in a two-sheet
          // phone job. Sheets ARE identical, as the user reasoned - the
          // decoder state was not. colByte is re-zeroed by ROWCTL anyway;
          // resetting it here keeps the invariant in one visible place.
          inRow = 0;
          colByte = 0;
        }
        break;
      case Phase::ROWCTL:
        rowRepeat = (uint32_t)b + 1;
        phase = Phase::LINE;
        colByte = 0;
        break;
      case Phase::LINE: {
        // decode one compressed line into lineBuf
        if (b == 128) {                    // fill rest of line to the space's
          uint8_t fillByte = fillByteForSpace();  // "no ink" level (see fn)
          while (colByte < hdrBytesLine) lineBuf[colByte++] = fillByte;
          finishLine();
        } else if (b & 0x80) {             // literal run: (257-b)*bpp bytes
          runMode = 1; runLeft = (uint32_t)(257 - b) * hdrBpp;
          phase = Phase::LIT;
        } else {                           // repeat run: ((b+1)*bpp) bytes of one pixel
          runMode = 2; runLeft = (uint32_t)b + 1;   // pixel repetitions
          pxIdx = 0;
          phase = Phase::REP;
        }
        break;
      }
      case Phase::LIT:
        if (colByte < hdrBytesLine) lineBuf[colByte++] = b;
        if (--runLeft == 0) {
          if (colByte >= hdrBytesLine) finishLine();
          else phase = Phase::LINE;
        }
        break;
      case Phase::REP:
        px[pxIdx++] = b;
        if (pxIdx == hdrBpp) {             // got the pixel to repeat
          pxIdx = 0;
          // Expand the RAW pixel bytes (hdrBpp per repetition) - finishLine()
          // owns all depth conversion. Writing a pre-converted gray byte here
          // used to store only 1 byte per pixel for srgb_8 while finishLine()
          // reads 3 bytes per pixel: a repeat-coded colour row came out short
          // (the line never completed) and garbled. black_1 is unaffected:
          // its "pixel" is one packed byte (1=white, MSB first) copied
          // verbatim - finishLine() handles the bit semantics.
          while (runLeft-- > 0 && colByte + hdrBpp <= hdrBytesLine) {
            for (uint32_t k = 0; k < hdrBpp; k++) lineBuf[colByte++] = px[k];
          }
          if (colByte >= hdrBytesLine) finishLine();
          else phase = Phase::LINE;
        }
        break;
      case Phase::DONE:
        break;
    }
    // Output backpressure: an emission is pending (the ring could not fit
    // the next unit when it was requested). The input byte above IS
    // consumed; the engine pauses input and pumps the ring before feeding
    // more. This also fires after the LAST row of the document set its
    // pending ROW emission - feed() then returns HELD once, forcing one
    // final pump() cycle before the engine declares the job done.
    if (pendEmit != Emit::NONE) return Feed::HELD;
    return Feed::OK;
  }

  // Drain the ring + generate deferred emissions, bounded by budgetMs.
  //   OK   - everything emitted (ring empty, nothing pending)
  //   HELD - sink held a byte / budget expired with output remaining
  //   FAIL - the sink hard-failed (lastError "output stalled")
  Feed pump(uint32_t budgetMs) {
    uint32_t start = millis();
    for (;;) {
      resumeEmit();
      if (!out && !batchOut) { oHead = 0; oCount = 0; }  // no sink: discard
      if (oCount == 0 && pendEmit == Emit::NONE) return Feed::OK;
      if (oCount == 0) continue;             // ring empty + pending: a unit
                                             // just generated above; fall into
                                             // the send loop with it
      if (outFailed) return Feed::FAIL;
      if (millis() - start > budgetMs) return Feed::HELD;
      // 2.6.1: batch sink - drain the contiguous run in ONE call. The ring
      // is 640 B and rows wrap rarely; a run still ends at the ring's tail
      // (a wrapped remainder keeps its own contiguous span), so the sink
      // sees at most two spans per full ring. HOLD from the sink returns
      // immediately (the whole remaining run retries next pump()).
      if (batchOut) {
        size_t run = OBUF - oHead < oCount ? OBUF - oHead : oCount;
        // 2.6.18: `done` comes back from the sink (bytes that really left
        // the port). OK consumes them all; a HOLD/TIMEOUT may still have
        // taken a PREFIX - advance the ring by that prefix so the next
        // pump() resumes from the first UNSENT byte. Zero is fine (nothing
        // taken, the plain pre-2.6.18 behaviour); a prefix LONGER than the
        // run is clamped, defensive only - ParallelPort counts only bytes
        // it strobed.
        size_t done = 0;
        Sink s = batchOut(ctx, obuf + oHead, run, done);
        if (done > run) done = run;
        oHead = (oHead + done) % OBUF;
        oCount -= done;
        if (s == Sink::FAIL) {
          outFailed = true; lastErr = "output stalled";
          return Feed::FAIL;
        }
        if (s == Sink::HOLD) return Feed::HELD;
        if (done < run) return Feed::HELD;   // budget out mid-run: the rest
                                             // retries after the panel slice
        continue;
      }
      Sink s = out(ctx, obuf[oHead]);
      if (s == Sink::FAIL) {
        outFailed = true; lastErr = "output stalled";
        return Feed::FAIL;
      }
      if (s == Sink::HOLD) return Feed::HELD; // byte NOT consumed; retried
      oHead = (oHead + 1) % sizeof(obuf);     // by the next pump() call
      oCount--;
    }
  }

  // True while output remains (ring non-empty or an emission is pending):
  // the engine gates feed() on this and decides completion by its absence.
  bool needsPump() const { return oCount > 0 || pendEmit != Emit::NONE; }

  // 2.6.23 (live-box catch): the engine's hold path clears the stalled
  // latch when the port is alive again - the sink retried after the
  // deselect spell then behaves normally (the ring kept the unsent
  // bytes; they re-emit on the next pump).
  void unlatchStall() { if (outFailed) { outFailed = false; lastErr = nullptr; } }

  // Call when input ends. Queues the trailing form feed; a pending row/
  // prologue emission is NOT overwritten - the epilogue chains AFTER it
  // (pendEpiAfter), so nothing is lost. The job only completes when
  // pump() returns OK (engine responsibility).
  void end() {
    if (pageOpen) {
      if (pendEmit == Emit::NONE) pendEmit = Emit::EPILOGUE;
      else pendEpiAfter = true;      // current unit finishes, then epilogue
    }
    phase = Phase::DONE;
  }

  uint32_t pagesPrinted() const { return pages; }
  uint32_t rowsPrinted()  const { return rowsOut; }
  // 2.4.10: INPUT bytes consumed since begin(). The engine's progress line
  // ("напечатано A из Б") for PWG jobs reports THIS against the job file's
  // size: the OUTPUT (PCL) legitimately exceeds the compressed raster ~6x,
  // and a progress that quotes output bytes reads as "350% and slow" in the
  // field - while the conversion is actually at 350/6 = 58% of the INPUT.
  uint32_t inputFed()    const { return fedBytes; }
  const char* lastError() const { return lastErr ? lastErr : ""; }

private:
  enum class Phase : uint8_t { SYNC, HDR, ROWCTL, LINE, LIT, REP, DONE };
  // One deferred emission unit at a time; input pauses while one is set.
  enum class Emit : uint8_t { NONE, PROLOGUE, ROW, EPILOGUE };
  OutFn out = nullptr; void* ctx = nullptr;
  BatchOutFn batchOut = nullptr;   // 2.6.1: optional whole-run sink (setBatchOut)
  Phase phase = Phase::SYNC;
  uint32_t syncVal = 0, fill = 0;
  uint8_t hdr[PWG_HDR_SIZE];
  // parsed header
  uint32_t hdrW = 0, hdrH = 0, hdrBpp = 1, hdrBpc = 8, hdrBytesLine = 0, hdrCs = 0;
  uint32_t hdrResX = 300, hdrResY = 300;
  uint32_t rowRepeat = 0, runLeft = 0, runMode = 0, pxIdx = 0;
  uint8_t px[3];
  uint32_t colByte = 0;      // decoded bytes in current line
  uint32_t inRow = 0;        // PAGE rows emitted for current page (incl. repeats)
  uint32_t outRow = 0;       // rows emitted (incl. repeats)
  uint32_t pages = 0, rowsOut = 0;
  // 2.4.10: input bytes fed since begin() - see inputFed() above.
  uint32_t fedBytes = 0;
  const char* lastErr = nullptr;
  bool outFailed = false;    // the sink returned FAIL once
  bool pageOpen = false;     // a page started; its epilogue is still owed

  // ---- deferred emission state ----
  Emit pendEmit = Emit::NONE;
  bool pendEpiAfter = false;           // after the current unit: epilogue
  uint32_t pendRepeats = 0;            // remaining transfers of the row
  char pendCmd[16]; uint8_t pendCmdLen = 0;
  uint32_t pendRowLen = 0;

  // ---- output ring: decouples decode speed from port speed ----
  // Sized >= the largest emission unit (cmd + a full 2550-px 1-bit row =
  // 10 + 319 B) plus headroom, so a unit ALWAYS fits once the ring drains.
  static const uint16_t OBUF = 640;
  uint8_t obuf[OBUF];
  uint16_t oHead = 0, oCount = 0;

  uint16_t ringFree() const { return OBUF - oCount; }
  void ringPut(uint8_t b) { obuf[(oHead + oCount) % OBUF] = b; oCount++; }
  void ringPut(const uint8_t* p, size_t n) { for (size_t i = 0; i < n; i++) ringPut(p[i]); }
  void ringPut(const char* s) { while (*s) ringPut((uint8_t)*s++); }

  // Generate pending emission units while the ring has space for them.
  void resumeEmit() {
    while (pendEmit != Emit::NONE) {
      if (pendEmit == Emit::PROLOGUE) { if (!genPrologue()) return; }
      else if (pendEmit == Emit::ROW) { if (!genRowTransfer()) return; }
      else { if (!genEpilogue()) return; }
    }
  }

  bool genPrologue() {
    if (ringFree() < 64) return false;         // ~47 B of pieces; wait for drain
    char t[48];
    ringPut("\x1b" "E");                       // reset
    snprintf(t, sizeof(t), "\x1b&u%uD\x1b*t%uR", (unsigned)hdrResX, (unsigned)hdrResX);
    ringPut(t);                                 // units + raster resolution
    // PCL page size from the header's PageSize (points). The old code always
    // sent 26A (A4): a Letter-width raster (612x792 pt - one of the two media
    // we advertise in IPP) landed on a narrower declared page and was clipped
    // by the printer. 612 pt -> Letter (2A), 595 pt -> A4 (26A), else A4.
    uint32_t pw = be32hdr(PWG_OFF_PAGESIZE);
    const char* pageCode = "26";                // A4
    if (pw >= 600 && pw <= 625) pageCode = "2"; // US Letter 612 pt
    snprintf(t, sizeof(t), "\x1b&l%sA", pageCode);
    ringPut(t);
    snprintf(t, sizeof(t), "\x1b*r%uS\x1b*r%uT", (unsigned)hdrW, (unsigned)hdrH);
    ringPut(t);                                 // raster width/height
    ringPut("\x1b*r1A");                        // start raster at top of page
    ringPut("\x1b*b0M");                        // no compression on output
    pendEmit = pendEpiAfter ? Emit::EPILOGUE : Emit::NONE;
    pendEpiAfter = false;
    return true;
  }

  // One "\x1b*bNW + row bytes" transfer; repeats the row pendRepeats times
  // across successive calls. Returns false when the ring cannot fit it yet.
  // 2.4.17 (field report): printed output from Android came out INVERTED -
  // black where the page was white. Root: the CUPS raster bit convention
  // and the PCL raster bit convention are OPPOSITE for 1-bit data: CUPS
  // (libcups raster + rastertohp verify) uses 1 = white, 0 = black in
  // DeviceGray/K space, while the PCL printer marks a DOT where the bit
  // is 1 (PCL 5 reference, raster graphics: "a bit value of 1 prints a
  // dot"). finishLine() used to pre-set the row to 0xFF (all white) and
  // CLEAR bits for dark pixels - exactly backwards: a 1-bit input byte
  // copied verbatim made every WHITE input bit print a black dot. The
  // inversion now lives in finishLine() (single site, see comment there):
  // the row is emitted here VERBATIM in PCL convention.
  bool genRowTransfer() {
    if (ringFree() < pendCmdLen + pendRowLen) return false;
    ringPut((const uint8_t*)pendCmd, pendCmdLen);
    for (uint32_t i = 0; i < pendRowLen; i++) ringPut(pclRow[i]);
    rowsOut++; outRow++;
    pendRepeats--;
    if (pendRepeats == 0) {
      pendEmit = pendEpiAfter ? Emit::EPILOGUE : Emit::NONE;
      pendEpiAfter = false;
    }
    return true;
  }

  bool genEpilogue() {
    if (ringFree() < 16) return false;
    ringPut("\x1b*rB");                          // end raster
    ringPut("\x0c");                              // form feed
    pages++;
    pageOpen = false;
    pendEmit = Emit::NONE;
    return true;
  }

  uint32_t be32hdr(uint16_t o) {
    return ((uint32_t)hdr[o] << 24) | ((uint32_t)hdr[o+1] << 16) |
           ((uint32_t)hdr[o+2] << 8) | hdr[o+3];
  }

  bool parseHeader() {
    auto be32 = [&](uint16_t o) {
      return ((uint32_t)hdr[o] << 24) | ((uint32_t)hdr[o+1] << 16) |
             ((uint32_t)hdr[o+2] << 8) | hdr[o+3];
    };
    hdrW = be32(PWG_OFF_WIDTH); hdrH = be32(PWG_OFF_HEIGHT);
    hdrBpp = (be32(PWG_OFF_BPP) + 7) / 8;          // bytes per pixel
    hdrBpc = be32(PWG_OFF_BPP);                    // raw bits per pixel
    hdrBytesLine = be32(PWG_OFF_BYTESLINE);
    hdrCs = be32(PWG_OFF_COLORSPACE);
    hdrResX = be32(PWG_OFF_HWRES_X); hdrResY = be32(PWG_OFF_HWRES_Y);
    if (!hdrW || !hdrH || !hdrBytesLine || !hdrBpp) return false;
    // Pixel-width cap: the 1-bit OUTPUT row (pclRow) holds
    // (MAX_RASTER_WIDTH+7)/8 bytes, so hdrW beyond MAX_RASTER_WIDTH would
    // overflow it even when the packed INPUT line (hdrBytesLine, small for
    // 1-bit pages: a 600 dpi A4 black_1 needs only 620 B) passes the
    // lineBuf check below. We advertise 300 dpi in IPP; wider pages get an
    // honest "line too wide" refusal instead of memory corruption.
    if (hdrW > MAX_RASTER_WIDTH) {
      lastErr = "line too wide";
      return false;
    }
    // The INPUT line buffer is the size that matters here (it was wrongly
    // checked against pclRow, the 1-bit OUTPUT row, so any page wider than
    // ~300 px was rejected - a full A4 300dpi page never stood a chance).
    if (hdrBytesLine > sizeof(lineBuf)) {          // input line too wide
      lastErr = "line too wide";
      return false;
    }
    // Accept the color spaces Android/CUPS actually send a mono printserver:
    //   3  (K)   black, cupsBitsPerPixel=1 (black_1) or 8 (black_8)
    //   0  (W), 18 (SW)  gray / sGray, 8 bpp (sgray_8)
    //   1 (RGB), 19 (SRGB) 8bpc color (srgb_8) - converted to luma below
    // Anything else (CMYK etc.) cannot be honestly printed: reject instead
    // of emitting garbage.
    if (hdrCs != 0 && hdrCs != 1 && hdrCs != 3 && hdrCs != 18 && hdrCs != 19) {
      lastErr = "unsupported colorspace";
      return false;
    }
    // Bit-depth guard: finishLine() implements 1/8/24 bpp only. 16-bit gray
    // (bpc=16 -> 2 B/px) used to fall through to the "3 bytes/pixel" branch
    // and print garbage rows; anything else is refused honestly.
    if (hdrBpc != 1 && hdrBpc != 8 && hdrBpc != 24) {
      lastErr = "unsupported bit depth";
      return false;
    }
    if (hdrResX == 0 || hdrResY == 0) { hdrResX = hdrResY = 300; }
    return true;
  }

  // Convert the decoded line into a 1-bit PCL row; the EMISSION of the
  // rowRepeat transfers is deferred (pendEmit) so the port's pace never
  // blocks the caller - pump() generates and sends them by budget.
  // Input depth handling (verified against CUPS raster semantics):
  //  - hdrBpc == 1 (black_1): packed bits, MSB first, 1 = white, 0 = black.
  //    This matches the PDF embedding OpenPrinting's pwgtopdf uses for
  //    CUPS_CSPACE_K (DeviceGray, no /Decode array -> 0=black, 1=white).
  //  - hdrBpc == 8 (sgray_8): one gray byte per pixel, threshold at 128.
  //  - hdrBpc == 24 (srgb_8): 3 bytes/pixel, luma (BT.601), threshold 128.
  // 2.6.17 (field report 26): 8-bit inputs are DITHERED (Bayer 4x4), no
  // longer hard-thresholded. The phone PDF printed "very contrasty - solid
  // black shapes, no photo detail"; the hard g<128 cut IS that look: every
  // gray 128..254 became white and every 0..127 black, so a photo collapsed
  // to 2 levels. Ordered dithering keeps the tonal range: a pixel of gray g
  // prints a dot when g < BAYER[y%4][x%4] (matrix 0..240); 0 stays solid
  // black, 255 stays white, mid-gray prints half the pixels in a fixed
  // spatial pattern (300 dpi paper dots at ~50% coverage read as gray to
  // the eye). Same path for sgray_8 and srgb_8 (luma first). black_1 stays
  // verbatim: the client already made the halftone decision there,
  // 1 bit in = 1 bit out.
  void finishLine() {
    // 2.6.17: the 4x4 Bayer matrix as a function-local table - gcc 8
    // (xtensa) wants an out-of-line definition for a static member array;
    // a local static const has internal linkage and optimizes the same.
    static const uint8_t BAYER4[4][4] = {
      {   8, 136,  40, 168 },
      {  200,  72, 232, 104 },
      {  56, 184,  24, 152 },
      {  248, 120, 216,  88 },
    };
    // 2.4.17 polarity (see genRowTransfer): the PCL row buffer now holds
    // the PCL bit convention - bit SET (1) = print dot (black), bit CLEAR
    // (0) = paper white. genRowTransfer() emits it verbatim (no final
    // inversion anymore - the single inversion lives here, at build time).
    uint32_t outBytes = (hdrW + 7) / 8;
    for (uint32_t i = 0; i < outBytes; i++) pclRow[i] = 0x00;   // white default
    if (hdrBpc == 1) {
      // input line is already the packed 1-bit row: (hdrW+7)/8 bytes in
      // lineBuf, MSB-first, CUPS polarity 1 = white / 0 = black. PCL wants
      // the opposite (1 = dot), so invert every byte: black input bits (0)
      // become 1s that print dots. Trailing pad bits (input 1 = "white")
      // invert to 0 = no dot - harmless either way, same as before.
      uint32_t inBytes = hdrBytesLine < outBytes ? hdrBytesLine : outBytes;
      for (uint32_t i = 0; i < inBytes; i++) pclRow[i] = (uint8_t)~lineBuf[i];
    } else {
      for (uint32_t x = 0; x < hdrW; x++) {
        uint8_t g;
        if (hdrBpp == 1) g = (x < hdrBytesLine) ? lineBuf[x] : 0xFF;
        else {                                   // 3 bytes/pixel srgb_8
          uint32_t o = x * 3;
          g = (o + 2 < hdrBytesLine)
                ? (uint8_t)((lineBuf[o] * 30 + lineBuf[o+1] * 59 + lineBuf[o+2] * 11) / 100)
                : 0xFF;
        }
        // 2.6.17: dithered compare against the Bayer cell, not the flat 128.
        // Matrix values 8..248 center the gray ramp (g=8 black everywhere
        // except the single darkest cell, g=248 only in the darkest cell).
        if (g < BAYER4[inRow & 3][x & 3]) pclRow[x >> 3] |= (0x80 >> (x & 7));
      }
    }
    pendCmdLen = (uint8_t)snprintf(pendCmd, sizeof(pendCmd), "\x1b*b%uW", (unsigned)outBytes);
    pendRowLen = outBytes;
    pendRepeats = rowRepeat;                     // the row stands for this
    pendEmit = Emit::ROW;                        // many PAGE rows
    // A repeat-coded row stands for rowRepeat PAGE rows (the repeats below
    // each emit the same transfer again). Counting coding units here (the
    // old inRow++) left inRow below cupsHeight on pages with repeat-coded
    // rows, so the page never completed and the NEXT page's header was
    // decoded as garbage rows of this page (multi-page prints died with
    // "bad header").
    inRow += rowRepeat;
    if (inRow >= hdrH) {
      pendEpiAfter = true;                       // page done after the rows
      phase = Phase::HDR; fill = 0;               // next page header follows
    } else {
      phase = Phase::ROWCTL;
    }
  }

  // Byte the ctl=128 "fill rest of line" code expands to. CUPS
  // (cups/raster-stream.c, reader switch on cupsColorSpace) fills W/RGB/SW/
  // SRGB/RGBW/AdobeRGB with 0xFF (white) and EVERYTHING ELSE - including
  // K/black, i.e. black_1 jobs - with 0x00. Filling K with white here would
  // print solid black pages whenever Android ends a short line with 128.
  uint8_t fillByteForSpace() const {
    switch (hdrCs) {
      case 0: case 1: case 18: case 19: return 0xFF;   // W RGB SW SRGB
      default: return 0x00;                            // K(3) and everything else
    }
  }

  // 1-bit PCL output row: 8 pixels per byte, MSB first.
  // (MAX_RASTER_WIDTH + 7) / 8 = 319 B for 2550 px. The old
  // MAX_RASTER_WIDTH / 8 truncated to 318 B, so the last byte of a
  // full-width Letter (300 dpi) row wrote one byte past the end,
  // silently corrupting the adjacent lineBuf.
  uint8_t pclRow[(MAX_RASTER_WIDTH + 7) / 8 > 0 ? (MAX_RASTER_WIDTH + 7) / 8 : 1];

  // Input line buffer, worst case = full Letter width at 3 bytes/pixel
  // (srgb_8, which IPP advertises in pwg-raster-document-type-supported):
  // 2550 * 3 = 7650 B. 1-bit and 8-bit pages use a fraction of it. The old
  // 1 byte/px sizing silently rejected every full-width srgb_8 page with
  // "line too wide" AFTER the client had already started transferring.
  uint8_t lineBuf[MAX_RASTER_WIDTH * 3];
};
