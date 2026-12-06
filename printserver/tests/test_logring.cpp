// test_logring.cpp - host unit test for LogRing.h (2.4.8 web debug log).
//
// Pins the contract the /log endpoint and the index "Журнал" section rely
// on:
//   - append order is preserved (oldest first when copied out)
//   - bounded memory: overflowing the ring evicts the OLDEST bytes and
//     never grows; the copyOut stays <= capacity
//   - line integrity: after eviction the tail bytes still line up so the
//     /log handler can drop to the first \n and present whole lines
//   - logf() formatting is printf-compatible incl. multi-arg lines
//   - usedBytes/empty/clear bookkeeping
#include "../LogRing.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void ok(const char* m) { printf("ok:   %s\n", m); }
static void bad(const char* m) { printf("FAIL: %s\n", m); fails++; }
#define CHECK(cond, msg) (cond) ? ok(msg) : bad(msg)

int main() {
  LogRingT<128> r;                       // small ring: overflow is the point

  // ---- basic order + newline terminators ----
  r.logf("[ipp] op=0x%04X -> %s", 0x0002, "successful-ok");
  r.append("[raw] connect accepted", strlen("[raw] connect accepted"));
  char out[256];
  size_t n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  const char* want =
    "[ipp] op=0x0002 -> successful-ok\n[raw] connect accepted\n";
  CHECK(n == strlen(want), "logring: both lines stored, byte count matches");
  CHECK(strncmp(out, want, strlen(want)) == 0,
        "logring: full text with \\n terminators (printf formatting ok)");
  CHECK(r.usedBytes() == n, "logring: usedBytes matches copyOut count");

  // ---- overflow: bounded memory, oldest evicted ----
  // NOTE: every append stores "byte + '\n'" (2 bytes for these 1-char
  // lines), so the counts below are double what the payload says.
  r.clear();
  CHECK(r.empty() && r.usedBytes() == 0, "logring: clear resets state");
  r.append("AAAA", 4);                   // 5 bytes incl. \n
  r.append("BBBB", 4);                   // 10
  r.append("CCCC", 4);                   // 15
  r.append("DDDD", 4);                   // 20 ... keep pushing past 128
  for (int i = 0; i < 40; i++) r.append("E", 1);   // +80 -> 100
  for (int i = 0; i < 20; i++) r.append("F", 1);   // +40 -> 140 > 128!
  for (int i = 0; i < 20; i++) r.append("G", 1);
  for (int i = 0; i < 20; i++) r.append("H", 1);
  for (int i = 0; i < 20; i++) r.append("I", 1);
  n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  CHECK(r.usedBytes() <= 128, "logring: ring never exceeds capacity");
  CHECK(r.usedBytes() == n, "logring: copyOut returns exactly used bytes");
  CHECK(out[0] != 'A',
        "logring: OLDEST bytes evicted first (AAAA gone)");
  CHECK(strchr(out, 'A') == nullptr, "logring: nothing of the oldest line left");
  CHECK(out[n - 1] == '\n', "logring: ring always ends on a line terminator");
  // the last line must be the newest (I) - the very tail, before the '\n'
  CHECK(out[n - 2] == 'I', "logring: newest byte (I) still present");
  // the tail holds some whole I-lines: count them between the last G/H and end
  int tailI = 0;
  for (size_t i = n > 44 ? n - 44 : 0; i < n; i++) if (out[i] == 'I') tailI++;
  CHECK(tailI >= 18, "logring: newest lines intact after eviction");

  // ---- a line longer than the whole ring keeps its TAIL ----
  r.clear();
  {
    char longLine[200];
    memset(longLine, 'x', 199); longLine[199] = 0;
    r.append(longLine, 199);
  }
  // 127 'x' + '\n' = 128: the line was truncated, terminator still added
  CHECK(r.usedBytes() == 128, "logring: oversize line truncated to capacity");
  n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  CHECK(out[0] == 'x' && out[127] == '\n', "logring: oversize line tail kept");

  // ---- printf details used by the firmware ----
  r.clear();
  r.logf("[dbg] приём: байт=%lu | спул=%u Б | q=%d | heap=%u",
         484UL, 484U, 1, 258544U);
  n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  CHECK(strstr(out, "байт=484") != nullptr, "logring: %lu renders");
  CHECK(strstr(out, "спул=484 Б") != nullptr, "logring: %u renders");
  CHECK(strstr(out, "q=1") != nullptr, "logring: %d renders");

  // ---- repeated wraps keep it sane (hammer it) ----
  r.clear();
  for (int i = 0; i < 500; i++) r.logf("line %d", i);
  CHECK(r.usedBytes() <= 128, "logring: 500 appends stay bounded");
  n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  CHECK(n == r.usedBytes(), "logring: copyOut consistent after hammering");
  CHECK(out[n - 1] == '\n', "logring: hammered ring ends on a terminator");
  // newest line must be the last one appended (before the '\n')
  char last[32];
  snprintf(last, sizeof(last), "line %d", 499);
  CHECK(n > strlen(last) && strncmp(out + n - strlen(last) - 1, last, strlen(last)) == 0,
        "logring: newest line is the last appended (line 499)");

  // ---- 2.5.3 streaming surface (the /log handler) ----
  r.clear();
  r.append("AAAA", 4);                  // this line will be evicted whole
  r.append("BBB", 3);
  r.append("CCC", 3);
  // 4+1 + 3+1 + 3+1 = 13 <= 128: nothing evicted yet, lineStart is 0
  CHECK(r.lineStart() == 0, "logring: no eviction yet - lineStart is 0");
  for (int i = 0; i < 40; i++) r.append("DDDD", 4);   // pushes AAAA out
  CHECK(r.lineStart() > 0, "logring: lineStart skips the cut-off head line after eviction");
  // streaming the ring from lineStart must equal reading it whole
  size_t from = r.lineStart();
  size_t total = r.usedBytes();
  // stream from the first COMPLETE line: the '\\n' boundaries must hold
  char streamed[256];
  size_t sn = 0;
  for (size_t pos = from; pos < total; ) {
    char chunk[16];
    size_t c = r.copyChunk(chunk, pos, sizeof(chunk));
    if (c == 0) break;
    if (sn + c <= sizeof(streamed)) { memcpy(streamed + sn, chunk, c); sn += c; }
    pos += c;
  }
  n = r.copyOut(out, sizeof(out) - 1); out[n] = 0;
  // compare with the same region via copyOut: from..total
  CHECK(sn == total - from &&
        memcmp(streamed, out + from, total - from) == 0,
        "logring: copyChunk stream equals copyOut read from lineStart");
  CHECK(streamed[0] == 'D' && streamed[sn - 1] == '\n',
        "logring: the stream ends on a line terminator");
  CHECK(r.copyChunk(out, total, sizeof(out)) == 0,
        "logring: copyChunk past the end copies nothing");
  r.clear();
  CHECK(r.lineStart() == 0, "logring: clear resets the eviction flag");

  printf("%s: %s (%d failures)\n", fails ? "FAILED" : "PASSED", __FILE__, fails);
  return fails ? 1 : 0;
}
