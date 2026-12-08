/*
 * LogRing.h - tiny RAM ring buffer for the debug log shown in the web panel.
 *
 * Why (2.4.8, user request): the user had no serial monitor attached while
 * testing (Arduino IDE said "не подключено") and could not see WHY a job was
 * stuck - the only live hints were the badge and the flash number. The
 * firmware's own [dbg]/[ipp]/[raw]/[pwg] lines carry exactly that story, so
 * they are mirrored into a fixed 4 KB ring that the panel serves as JSON
 * (/log) and the index page shows live.
 *
 * Design constraints:
 *  - STRICTLY bounded memory: one static byte array + head index; no
 *    dynamic allocation (heap fragmentation on a long-running box is how
 *    prints die weeks in). 4 KB of the ~260 KB heap buys ~40 lines.
 *  - Line-oriented: complete lines only (a wrapped line's head bytes are
 *    discarded so the JSON never begins mid-line); \n terminators kept
 *    out of the stored text and re-added by the reader.
 *  - printf-style append via logf() so every existing Serial.printf /
 *    println call site converts by s/Serial.printf/logf/.
 *  - ISR/host-test friendly: no Arduino dependencies beyond vsnprintf
 *    (std headers), so the host unit test links it directly.
 *  - Concurrency: written from loop() context only (all print paths run
 *    there); the /log reader also runs in loop context (handleHttp is
 *    called from loop), so no locking is needed. If a future port moves
 *    logging to another core, add a critical section around append/reader.
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include <stdarg.h>
#include <stdio.h>

template <int N>  // N = capacity in bytes (4096 on the box)
class LogRingT {
public:
  // Append one formatted line. A '\n' terminator is APPENDED so every
  // entry is a complete line: copyOut() output can be dropped into a
  // <pre> verbatim, and the /log handler can find line boundaries.
  void logf(const char* fmt, ...) {
    char line[192];                     // ample for our log lines
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n < 0) return;                  // formatting error: drop silently
    if (n > (int)sizeof(line) - 1) n = (int)sizeof(line) - 1;
    append(line, (size_t)n);
  }

  // Raw line append (no printf machinery) - for pass-through sites that
  // already built their String. The '\n' is part of the payload: callers
  // pass text WITHOUT a trailing newline and append() adds it here.
  void append(const char* s, size_t len) {
    if (!s || len == 0) return;
    if (len > (size_t)N - 1) { s += len - ((size_t)N - 1); len = (size_t)N - 1; } // keep the tail (+\n room)
    // make room: drop OLDEST bytes until the new line + its '\n' fit.
    // 2.6.13 (field report 22, "иероглиф в первой строке"): eviction is
    // now WHOLE-LINE. The old byte-wise eviction could cut the ring's
    // oldest line mid-Cyrillic-character; lineStart() then served that
    // half-line's TAIL as the first "complete" line, and /log opened with
    // a stray UTF-8 continuation byte rendered as mojibake (" е нет
    // (включение питания), загрузка #1" in the field). Dropping through
    // to the previous '\n' costs at most one line of history and the
    // reader can never begin mid-word again.
    if (used + len + 1 > (size_t)N) {
      size_t need = used + len + 1 - (size_t)N;  // bytes to evict from the head
      if (need > used) need = used;
      // extend the eviction to the next '\n' (end of the oldest line)
      while (need < used &&
             buf[(head + need) % (size_t)N] != '\n') need++;
      if (need < used) need++;                   // past the terminator itself
      head = (head + need) % (size_t)N;
      used -= need;
      evicted_ = true;                            // 2.5.3: a line got cut
    }
    for (size_t i = 0; i < len; i++) {
      buf[(head + used) % (size_t)N] = s[i];
      used++;
    }
    buf[(head + used) % (size_t)N] = '\n';   // line terminator
    used++;
    lines++;                             // count appended lines
  }

  // Number of complete lines currently readable (for /log stats).
  unsigned linesAvailable() const { return lines; }

  // Copy out the readable bytes (oldest first). dst must hold used+1.
  // Returns the byte count copied (without the trailing NUL).
  size_t copyOut(char* dst, size_t cap) const {
    size_t n = used < cap ? used : cap;
    for (size_t i = 0; i < n; i++) dst[i] = buf[(head + i) % (size_t)N];
    return n;
  }

  // 2.5.3 streaming surface for the /log handler: the response is never
  // assembled in one buffer (the 2.5.1 handler held an 8193-byte array on
  // the 8192-byte loop-task stack - the boot-loop root of 2.5.1).
  // Logical offset of the first COMPLETE line: once a line has been evicted
  // the text must start after the next '\n', so no reader begins mid-line.
  size_t lineStart() const {
    if (!evicted_) return 0;
    for (size_t i = 0; i < used; i++)
      if (buf[(head + i) % (size_t)N] == '\n') return i + 1;
    return used;               // no terminator found: nothing readable
  }
  // Copy up to cap bytes starting at logical offset 'from' (from must be
  // at a line boundary - lineStart() guarantees that). Returns the byte
  // count copied; 0 = nothing left.
  size_t copyChunk(char* dst, size_t from, size_t cap) const {
    if (from >= used) return 0;
    size_t n = used - from < cap ? used - from : cap;
    for (size_t i = 0; i < n; i++) dst[i] = buf[(head + from + i) % (size_t)N];
    return n;
  }

  size_t usedBytes() const { return used; }
  bool empty() const { return used == 0; }
  void clear() { head = 0; used = 0; lines = 0; evicted_ = false; }

private:
  char    buf[N] = {0};
  size_t  head = 0;   // index of the OLDEST byte
  size_t  used = 0;
  unsigned lines = 0; // total lines ever appended (monotonic)
  bool    evicted_ = false;   // 2.5.3: at least one line was cut at the head
};

// The one instance the firmware logs into. 2.5.1: 8 KB (~80 lines) - the
// 4 KB ring evicted the boot banner within minutes of field chatter
// (log5: the [q] ОЗУ-спул line was already gone when the user fetched
// /log, so the log began mid-story with no clue which firmware or spool
// mode was even running). The tech header is additionally re-printed by
// the /log handler itself, so it survives any eviction.
// Host tests instantiate their own LogRingT<N> and never touch this.
#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
extern LogRingT<8192> logRing;
#endif
