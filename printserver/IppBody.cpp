/*
 * IppBody.cpp - see IppBody.h. Pure C++ (no Arduino types) so the host
 * unit tests compile it directly against a RAM buffer. The firmware side
 * wraps a WiFiClient in ipp::BodySource; printserver.ino does that.
 *
 * This file is part of printserver-esp8266 (GPLv3 port), see config.h.
 */
#include "IppBody.h"
#include <string.h>

namespace ipp {

BodyStream::BodyStream(BodySource& src, Framing f, long contentLength, uint32_t idleTimeoutMs)
    : src_(src), f_(f), remaining_(contentLength), idleTimeoutMs_(idleTimeoutMs) {
  if (f_ == Framing::UNKNOWN) err_ = true;
}

long BodyStream::readChunkHeader() {
  // hex size line terminated by \r\n; tolerate a bare \n. Max 8 hex digits
  // + CRLF - a longer line is garbage (or a smuggled request), refuse it.
  char line[10];
  size_t n = 0;
  uint32_t t0 = 0;  // caller-facing timeout is enforced by read()'s idle logic
  (void)t0;
  for (;;) {
    int av = src_.available();
    if (av <= 0) {
      if (!src_.connected()) return -1;
      src_.pump();
      continue;
    }
    int b = -1;
    uint8_t tmp;
    if (src_.read(&tmp, 1) == 1) b = tmp;
    if (b < 0) return -1;
    if (b == '\n') break;                       // end of the size line
    if (b == '\r') continue;                    // skip CRs
    if (n >= sizeof(line) - 1) return -1;       // absurdly long line
    line[n++] = (char)b;
  }
  line[n] = 0;
  if (!n) return -1;                            // empty size line is not valid
  // strtol with base 16; trailing junk already rejected by length cap
  long v = 0;
  for (size_t i = 0; i < n; i++) {
    char c = line[i];
    int d;
    if (c >= '0' && c <= '9') d = c - '0';
    else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
    else return -1;
    v = (v << 4) | d;
    if (v > (1L << 24)) return -1;              // no printable page chunk is 16 MB
  }
  return v;
}

int BodyStream::read(uint8_t* buf, size_t n) {
  if (err_) return -1;
  if (n == 0) return 0;
  size_t out = 0;
  // 2.6.5 (field report 14): PARTIAL RETURN. The loop below used to sit
  // until the FULL n (2 KiB) arrived - a slow sender (phone rendering the
  // raster on the fly, 1.1 KB/s in the field log) left our side holding a
  // half-filled call while the socket had bytes IT could ACK: the phone's
  // TCP window only opens when lwip's buffer drains into OUR read, and
  // with a full-2-KiB-or-nothing read that feedback loop limps. Now the
  // contract is recv()-like: BLOCK until the first byte (idle guard
  // applies), then return EVERYTHING currently readable - the ACK cycle
  // completes sooner, the phone's send window opens earlier, and its own
  // 15-s CUPS write deadline (httpSetTimeout in ipp_print.c) never trips.
  bool first = true;
  // overall inactivity guard: no payload byte for idleTimeoutMs_ = dead peer
  // 2.6.4 (field report 13, logs 1-3): the guard used to count LOOP PASSES,
  // not milliseconds - `++idle > idleTimeoutMs_` with idle counted per empty
  // read() call. One empty pass costs well under a millisecond when the
  // pump is cheap, so "30000" was reached in seconds, not in 30 s: the
  // phone's FIRST Print-Job (the raster is still being rendered on the
  // fly, the body arrives in bursts with multi-second stalls) was cut
  // mid-flight as "truncated" -> DENIED -> "Ошибка задания" on the phone.
  // The SECOND attempt always succeeded because the renderer cached the
  // raster by then and the body flowed without stalls - the exact
  // "первый раз не печатает, со второго - да" pattern of logs 1-3. The
  // guard is now wall-clock: nowMs() latches at the last
  // productive byte, the deadline check compares real elapsed time.
  uint32_t idleStart = 0;
  bool idleStarted = false;
  while (out < n) {
    if (f_ == Framing::LENGTH) {
      if (remaining_ == 0) return (int)out;     // body complete
      if (remaining_ < 0) { err_ = true; return -1; }  // unknown length: refuse
      size_t want = (size_t)remaining_ < (n - out) ? (size_t)remaining_ : (n - out);
      int r = src_.read(buf + out, want);
      if (r > 0) {
        out += (size_t)r;
        remaining_ -= r;
        st_.bodyBytes += (size_t)r;
        idleStarted = false;                    // productive pass: reset the clock
        continue;
      }
      if (!src_.connected()) { err_ = true; st_.truncated = true; return out ? (int)out : -1; }
      src_.pump();
      if (!idleStarted) { idleStart = src_.nowMs(); idleStarted = true; }
      else if (src_.nowMs() - idleStart > idleTimeoutMs_) {
        err_ = true; st_.truncated = true; return out ? (int)out : -1;
      }
      // 2.6.5 partial-return (see the top comment): once ANY byte is in
      // hand, an empty socket means "sender's turn is over for now" -
      // hand the bytes we HAVE back to the spool loop (it ACKs, writes,
      // pumps the panel) instead of sitting on them for a fuller buffer.
      if (!first && out) return (int)out;
      first = false;
      continue;
    }
    // CHUNKED
    if (done_) return (int)out;                    // terminal chunk already seen
    if (chunkHeaderPending_) {
      long sz = readChunkHeader();
      if (sz < 0) { err_ = true; st_.truncated = true; return out ? (int)out : -1; }
      if (sz == 0) { st_.sawTerminal = true; done_ = true; return (int)out; }   // terminal chunk
      chunkLeft_ = (size_t)sz;
      chunkHeaderPending_ = false;
      st_.chunkCount++;
      continue;
    }
    size_t want = chunkLeft_ < (n - out) ? chunkLeft_ : (n - out);
    int r = src_.read(buf + out, want);
    if (r > 0) {
      out += (size_t)r;
      chunkLeft_ -= (size_t)r;
      st_.bodyBytes += (size_t)r;
      idleStarted = false;                       // 2.6.4: wall-clock idle guard (see above)
      if (chunkLeft_ == 0) {
        // consume the trailing CRLF after the chunk body; tolerate only
        // CRLF / LF - anything else means a desynchronised stream
        uint8_t crlf[2];
        size_t got = 0;
        while (got < 2) {
          int av = src_.available();
          if (av > 0) { if (src_.read(crlf + got, 1) == 1) got++; }
          else if (!src_.connected()) break;
          else src_.pump();
        }
        if (got == 2 && (crlf[0] != '\r' || crlf[1] != '\n')) { err_ = true; return out ? (int)out : -1; }
        if (got == 1 && crlf[0] != '\n') { err_ = true; return out ? (int)out : -1; }
        chunkHeaderPending_ = true;
      }
      continue;
    }
    if (!src_.connected()) { err_ = true; st_.truncated = true; return out ? (int)out : -1; }
    src_.pump();
    // 2.6.4: wall-clock idle guard (was ++idle per pass - see the LENGTH
    // branch comment; the same fake-timeout killed chunked bodies mid-burst)
    if (!idleStarted) { idleStart = src_.nowMs(); idleStarted = true; }
    else if (src_.nowMs() - idleStart > idleTimeoutMs_) {
      err_ = true; st_.truncated = true; return out ? (int)out : -1;
    }
    // 2.6.5 partial-return (see the top comment): same contract on the
    // chunked path - bytes in hand + empty socket = return them now.
    if (!first && out) return (int)out;
    first = false;
  }
  return (int)out;
}

}  // namespace ipp
