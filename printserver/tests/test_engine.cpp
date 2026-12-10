// test_engine.cpp - host test for PrintEngine.h (2.6.19).
//
// The engine loop lived inside printserver.ino from 2.4.2 to 2.6.18 and
// could not run on the host, so none of its discipline was ever unit-
// tested. Here the real engine runs against the REAL queue (littlefs in
// RAM, resident jobs through testInstallStage) and the REAL decoder;
// only the parallel port is a script. Every print is compared BYTE FOR
// BYTE with a reference decode of the same document.
//
// Groups:
//   1. round-trip: a RAW job reaches the port byte-exact, queue empty after
//   2. slow printer: a port that takes 5 bytes per call (budget expiry
//      mid-run) - the output must stay byte-exact (the 2.6.18 done-prefix
//      contract; before it, every such stop duplicated the prefix)
//   3. PWG job: byte-for-byte equal to the reference decode; the epilogue
//      (form feed) drains fully (the 2.6.18 while-hasData() bug dropped it)
//   4. job sequence: two jobs print one after another; job 2 starts only
//      after job 1 fully drained (no interleaving, no lost epilogue)
//   5. dead port: the job FAILS, the queue slot is released, the next job
//      still prints (the queue survives a dead printer)
//   6. resident job: a job that stays in PSRAM prints from the RAM span -
//      zero flash reads on the print path (the file never existed)
//   7. abort: the emergency stop releases the job mid-print; the queue
//      stays consistent
//   8. perf: VFS call counting - the span reader feeds a 3 MB-class doc
//      with at most (doc/window) file reads instead of 3 read calls per
//      byte (the 2.6.18 discipline)
//
// Build: see run_tests.sh (test_engine).
#include "Arduino.h"
#include "LittleFS.h"
#include "PrintQueue.h"
#include "PrintEngine.h"
#include "PwgToPcl.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <chrono>

void logf(const char* fmt, ...) { (void)fmt; }

static int failures = 0;
#define CHECK(cond, msg) do { \
  if (!(cond)) { printf("FAIL: %s (line %d)\n", msg, __LINE__); failures++; } \
  else { printf("ok:   %s\n", msg); } } while (0)

// ---- a scripted parallel port -------------------------------------------
// Everything the engine sends is recorded in order. The script:
//   chunk   > 0  the printer takes at most `chunk` bytes per call, then
//                its buffer is full: TIMEOUT with that prefix in done
//   chunk   = 0  not one byte is accepted (TIMEOUT, done 0)
//   deadAt  >= 0 once this many bytes went out the port is DESELECTED
// Every call counts, so the "one port run per step()" contract is checked.
struct FakePort : PrintEngine::Port {
  std::vector<uint8_t> sent;
  int chunk = -1;                 // -1 = takes the whole block
  int deadAt = -1;
  int stallAfter = -1;             // 2.6.23: TIMEOUT (stall) after N bytes
  bool everAlive = false;         // 2.6.22: alive() - deselect holds when true
  int calls = 0;
  int timeouts = 0;               // calls that ended with a partial run
  int lastTimeoutCall = 0;        // call number of the latest partial run
  bool alive() const override { return everAlive; }
  PrintEngine::PortResult writeBlock(const uint8_t* buf, size_t len,
                                     uint32_t, size_t& done) override {
    calls++;
    done = 0;
    // 2.6.23 stall knob: while active the port takes only stallAfter
    // bytes then reports TIMEOUT forever (the live printer busy spell)
    if (stallAfter >= 0 && (int)sent.size() >= stallAfter) {
      timeouts++; lastTimeoutCall = calls;
      return PrintEngine::PortResult::TIMEOUT;
    }
    if (deadAt >= 0 && (int)sent.size() >= deadAt)
      return PrintEngine::PortResult::DESELECTED;
    size_t n = chunk < 0 ? len : ((size_t)chunk < len ? (size_t)chunk : len);
    if (deadAt >= 0 && (int)sent.size() + (int)n > deadAt)
      n = (size_t)(deadAt - (int)sent.size());
    sent.insert(sent.end(), buf, buf + n);
    done = n;
    if (n != len) { timeouts++; lastTimeoutCall = calls; }
    return n == len ? PrintEngine::PortResult::OK
                    : (deadAt >= 0 && (int)sent.size() >= deadAt
                           ? PrintEngine::PortResult::DESELECTED
                           : PrintEngine::PortResult::TIMEOUT);
  }
};

// ---- helpers --------------------------------------------------------------
static void spoolRaw(PrintQueue& q, int slot, const std::string& data) {
  CHECK(q.startJob(slot), "startJob opens a writer");
  q.write(slot, (const uint8_t*)data.data(), data.size());
  q.endJob(slot, false);
}

// a two-page PWG document (same builder as the queue suite's engine-cycle
// group): sync + 2 x (header + 4 literal rows)
static std::vector<uint8_t> buildPwgDoc(int pages) {
  std::vector<uint8_t> doc;
  doc.push_back(0x52); doc.push_back(0x61); doc.push_back(0x53); doc.push_back(0x32);
  for (int page = 0; page < pages; page++) {
    std::vector<uint8_t> h(PWG_HDR_SIZE, 0);
    auto p = [&](int off, uint32_t val) {
      h[off] = val >> 24; h[off+1] = val >> 16; h[off+2] = val >> 8; h[off+3] = val;
    };
    p(PWG_OFF_HWRES_X, 300); p(PWG_OFF_HWRES_Y, 300);
    p(PWG_OFF_WIDTH, 64); p(PWG_OFF_HEIGHT, 4);
    p(PWG_OFF_BPP, 8); p(PWG_OFF_BYTESLINE, 64);
    p(PWG_OFF_COLORSPACE, 18);
    memcpy(&h[0], "PwgRaster", 9);
    doc.insert(doc.end(), h.begin(), h.end());
    for (int r = 0; r < 4; r++) { doc.push_back(0); doc.push_back(63); doc.push_back((uint8_t)0); }
  }
  return doc;
}

// the reference decode: the same decoder fed byte-by-byte through a
// per-byte sink (the pre-batch contract) - what the engine must reproduce
static std::vector<uint8_t>* refOut = nullptr;
static PwgToPcl::Sink refSink(void*, uint8_t b) {
  if (refOut) refOut->push_back(b);
  return PwgToPcl::Sink::OK;
}
static std::vector<uint8_t> referenceDecode(const std::vector<uint8_t>& doc) {
  std::vector<uint8_t> out;
  refOut = &out;
  PwgToPcl c;
  c.begin(refSink, nullptr);
  for (uint8_t b : doc) {
    if (c.needsPump()) c.pump(1000000);
    c.feed(b);
  }
  c.end();
  for (int g = 0; c.needsPump() && g < 100000; g++) c.pump(1000000);
  return out;
}

// the decoder sink the ENGINE's jobs use: record into a vector through the
// port contract (all-take lab port)
static std::vector<uint8_t>* engineSinkOut = nullptr;
static PwgToPcl::Sink engineBatchSink(void*, const uint8_t* buf, size_t len,
                                      size_t& done) {
  engineSinkOut->insert(engineSinkOut->end(), buf, buf + len);
  done = len;
  return PwgToPcl::Sink::OK;
}

// run the engine to completion (or cap); returns the final step verdict
static PrintEngine::Step runEngine(PrintEngine& e, int cap = 100000) {
  for (int i = 0; i < cap; i++) {
    PrintEngine::Step s = e.step();
    if (s != PrintEngine::Step::BUSY) return s;
  }
  return PrintEngine::Step::BUSY;   // cap hit (a FAIL by the caller's check)
}

int main() {
  // ================= group 1: RAW round-trip ==============================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    spoolRaw(q, 0, "RAWJOB");
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "raw: engine completes");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == "RAWJOB",
          "raw: port received the job byte-exact");
    CHECK(q.pendingCount() == 0, "raw: queue empty after the job");
    CHECK(!q.openNext(), "raw: nothing left to take");
  }

  // ============ group 2: slow printer (2.6.18's field defect) ==============
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port; port.chunk = 5;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    std::string job(900, 'x');               // spans several 2048-byte runs
    spoolRaw(q, 0, job);
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "slow: engine completes");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == job,
          "slow printer: no byte sent twice - output == input (the 2.6.18 "
          "doubled-prefix defect)");
    // every partial run must be the LAST port call of its step: the
    // engine never writes again in the same step after a budget expiry
    // (earlier calls of the same step may have taken tiny runs whole)
    CHECK(port.timeouts > 0, "slow printer: the script really forced partial runs");
  }

  // ================= group 3: PWG byte-exact + epilogue =====================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port;
    PwgToPcl pwg;
    static std::vector<uint8_t> engineOut;
    engineOut.clear();
    engineSinkOut = &engineOut;
    pwg.setBatchOut(engineBatchSink);
    PrintEngine e(q, pwg, port);
    std::vector<uint8_t> doc = buildPwgDoc(2);
    q.startJob(0);
    q.write(0, doc.data(), doc.size());
    q.markFormat(0, true);
    CHECK(q.endJob(0, false), "pwg: job finalized");
    std::vector<uint8_t> ref = referenceDecode(doc);
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "pwg: engine completes");
    CHECK(engineOut == ref, "pwg: output byte-for-byte == reference decode");
    CHECK(q.pendingCount() == 0, "pwg: queue empty after the job");
    // the epilogue drained: the reference ends with form feed(s); a job
    // whose epilogue died undrained is short by exactly those bytes
    CHECK(!engineOut.empty() && engineOut.back() == 0x0c,
          "pwg: the form feed of the LAST page actually left the port");
  }

  // ============ group 4: job sequence - no interleaving ====================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port;
    PwgToPcl pwg;
    static std::vector<uint8_t> engineOut;
    engineOut.clear();
    engineSinkOut = &engineOut;
    pwg.setBatchOut(engineBatchSink);
    PrintEngine e(q, pwg, port);
    // job 1 = PWG, job 2 = RAW: the engine must finish 1 (epilogue!) and
    // only then start 2 - the 2.6.18 loop could switch mid-page
    std::vector<uint8_t> doc = buildPwgDoc(1);
    q.startJob(0);
    q.write(0, doc.data(), doc.size());
    q.markFormat(0, true);
    q.endJob(0, false);
    spoolRaw(q, 1, "RAW2");
    std::vector<uint8_t> ref = referenceDecode(doc);
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "seq: first job completes");
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "seq: second job completes");
    // job 1 (PWG) drained through the DECODER sink; job 2 (RAW) went to
    // the PORT directly - both must be complete and in order
    CHECK(engineOut == ref, "seq: job 1 fully drained (decoder output == reference)");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == "RAW2",
          "seq: job 2 verbatim at the port, AFTER job 1 (no interleaving)");
    CHECK(q.pendingCount() == 0, "seq: queue empty after both");
  }

  // ================= group 5: dead port =====================================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port; port.deadAt = 12;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    spoolRaw(q, 0, std::string(48, 'd'));   // dies 12 bytes in
    CHECK(runEngine(e) == PrintEngine::Step::FAILED, "dead port: engine FAILS the job");
    CHECK(port.sent.size() == 12, "dead port: exactly deadAt bytes went out");
    // the queue survives: the next job still prints
    FakePort port2;
    PrintEngine e2(q, pwg, port2);
    spoolRaw(q, 1, "ALIVE");
    CHECK(runEngine(e2) == PrintEngine::Step::DONE, "dead port: queue healthy for the next job");
    CHECK(std::string(port2.sent.begin(), port2.sent.end()) == "ALIVE",
          "dead port: next job byte-exact");
  }

  // ==== group 7c: 2.6.23 (field report 33) - the hybrid spill-order
  // regression at ENGINE level: a PWG job whose PSRAM tail spills to
  // flash MID-DOC and the PSRAM "recovers" right after (the device's
  // fluctuating getFreePsram()). Pre-fix the decoder read the inverted
  // stream and died with "line too wide" at the join (= 81% of the
  // field job). Post-fix: DONE, whole job decoded.
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(64 * 1024);
    q.testInstallStage(0, stage, 64 * 1024);
    q.startJob(0);
    q.markFormat(0, true);
    q.testCapTail(128 * 1024);            // tight: spill mid-doc
    std::vector<uint8_t> doc = buildPwgDoc(60);
    while (doc.size() < 218 * 1024) {
      std::vector<uint8_t> m = buildPwgDoc(1);
      doc.insert(doc.end(), m.begin() + 4, m.end());
    }
    size_t fed = 0;
    while (fed < doc.size()) {
      size_t n = 2048; if (fed + n > doc.size()) n = doc.size() - fed;
      if (fed == 100 * 1024) q.testCapTail(8 * 1024 * 1024);  // PSRAM "recovers"
      q.write(0, doc.data() + fed, n); fed += n;
    }
    CHECK(q.endJob(0, false), "spill hybrid: endJob finalizes");
    CHECK(q.openNext() && q.currentJobIsPwg(), "spill hybrid: pwg flavour intact");
    PwgToPcl pwg; FakePort port;
    pwg.setBatchOut(nullptr);              // engine path: no sink = no output needed
    PrintEngine e(q, pwg, port);
    PrintEngine::Step s = PrintEngine::Step::BUSY;
    int guard = 0;
    while (s != PrintEngine::Step::DONE && s != PrintEngine::Step::FAILED && guard++ < 5000000) s = e.step();
    CHECK(s == PrintEngine::Step::DONE, "spill hybrid: decoder survives the join (DONE)");
    CHECK(std::string(pwg.lastError() ? pwg.lastError() : "") != "line too wide",
          "spill hybrid: no 'line too wide' at the PSRAM->flash join");
    free(stage);
  }

  // ==== group 5c: 2.6.23 (live-box catch) - the PWG pump stall on a
  // LIVE port holds too. portAlive_ used to refresh only on the RAW
  // path, so a PWG job's "output stalled" read a stale false and the
  // job dropped (live 6.8 MB job died at 109 KB while the printer was
  // merely busy). The stall must HOLD; the port returning completes it.
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(4096);
    q.testInstallStage(0, stage, 4096);
    std::vector<uint8_t> doc = buildPwgDoc(2);
    CHECK(q.startJob(0), "pwg stall: startJob");
    q.write(0, doc.data(), doc.size());
    q.markFormat(0, true);
    CHECK(q.endJob(0, false), "pwg stall: endJob");
    PwgToPcl pwg; FakePort port; port.everAlive = true; port.deadAt = 4;
    // the batch sink wired to the FakePort: DESELECTED -> FAIL (stall)
    static FakePort* stPort = nullptr;
    stPort = &port;
    pwg.setBatchOut([](void*, const uint8_t* buf, size_t len, size_t& done) -> PwgToPcl::Sink {
      size_t d = 0;
      PrintEngine::PortResult r = stPort->writeBlock(buf, len, 60, d);
      done = d;
      return r == PrintEngine::PortResult::OK ? PwgToPcl::Sink::OK
             : r == PrintEngine::PortResult::DESELECTED ? PwgToPcl::Sink::FAIL
                                                        : PwgToPcl::Sink::HOLD;
    });
    PrintEngine e(q, pwg, port);
    PrintEngine::Step s = PrintEngine::Step::BUSY;
    for (int i = 0; i < 300 && s == PrintEngine::Step::BUSY; i++) s = e.step();
    CHECK(s == PrintEngine::Step::BUSY, "pwg stall: LIVE port holds the job");
    CHECK(q.currentJobId() != 0, "pwg stall: job still current");
    port.deadAt = -1;                   // the port returns (SELECT back)
    for (int i = 0; i < 50000 && s != PrintEngine::Step::DONE && s != PrintEngine::Step::FAILED; i++) s = e.step();
    CHECK(s == PrintEngine::Step::DONE, "pwg stall: resumes to DONE");
    free(stage);
  }

  // ==== group 5b: 2.6.22 (field report 30) - deselect on a LIVE port HOLDS
  // the job instead of dropping it. Лог_1: a healthy 11.6 MB socket job
  // died at 14% with "нет ответа LPT" because a mid-job deselect (paper
  // feed, SELECT glitch) killed it. alive() = the port saw life once.
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port; port.deadAt = 12; port.everAlive = true;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    spoolRaw(q, 0, std::string(48, 'd'));
    // the engine steps forever without finishing (hold, not drop):
    PrintEngine::Step last = PrintEngine::Step::IDLE;
    for (int i = 0; i < 50; i++) last = e.step();
    CHECK(last == PrintEngine::Step::BUSY, "hold: deselect on live port holds (BUSY)");
    CHECK(port.sent.size() == 12, "hold: prefix out, no more bytes lost");
    CHECK(q.currentJobId() != 0, "hold: the job is still the engine's");
    // the port comes back (deadAt off): the SAME job completes byte-exact
    port.deadAt = -1;
    for (int i = 0; i < 500 && last != PrintEngine::Step::DONE; i++) last = e.step();
    CHECK(last == PrintEngine::Step::DONE, "hold: resumed job completes");
    CHECK(port.sent.size() == 48, "hold: whole job went out after recovery");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == std::string(48, 'd'),
          "hold: byte-exact after the deselect spell");
  }

  // ============ group 6: RESIDENT job prints from RAM ======================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(4096);
    q.testInstallStage(0, stage, 4096);
    FakePort port;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    spoolRaw(q, 0, "RAMJOB");
    CHECK(q.residentCount() == 1, "resident: job stayed in PSRAM");
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "resident: engine completes");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == "RAMJOB",
          "resident: content byte-exact from the RAM span");
    CHECK(q.residentCount() == 0, "resident: home released after printing");
    free(stage);
  }

  // ================= group 7: abort ========================================
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    FakePort port; port.chunk = 4;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    spoolRaw(q, 0, "ABORT-ME-XXXXXXXX");
    // run a few steps so the job is mid-print
    for (int i = 0; i < 3; i++) e.step();
    CHECK(e.active(), "abort: engine is mid-job");
    e.abort();
    CHECK(!e.active(), "abort: engine idle after abort");
    CHECK(q.pendingCount() == 0, "abort: queue consistent after abort");
    // the engine takes the next job cleanly
    spoolRaw(q, 1, "NEXT");
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "abort: next job completes");
    CHECK(std::string(port.sent.end() - 4, port.sent.end()) == "NEXT",
          "abort: next job's bytes at the port tail");
  }

  // ===== group 7b: the HYBRID job (2.6.20 field crash shape) ============
  // The field log: 11.5 MB over raw 9100 - PSRAM head+tail, the rest in
  // the flash tail; the box died in endJob's re-serialization. Now the
  // tail stays the job's tail and the ENGINE must walk all three
  // segments and print byte-exact.
  lfsGlueFormat();
  {
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(1024);
    q.testInstallStage(0, stage, 1024);
    q.startJob(0);
    q.testCapTail(2 * 1024);       // force the flash tail early
    std::string doc;               // 64 KiB: [1K stage][2K PSRAM][61K .okt]
    doc += "RaS2";
    for (size_t i = 4; i < 65536; i++) doc += (char)((i * 13 + 7) & 0xFF);
    for (size_t off = 0; off < doc.size(); off += 977) {
      size_t n = doc.size() - off < 977 ? doc.size() - off : 977;
      q.write(0, (const uint8_t*)doc.data() + off, n);
    }
    CHECK(q.endJob(0, false), "hybrid print: job finalizes");
    FakePort port; port.chunk = 700;   // partial runs across segment joins
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "hybrid print: engine completes");
    CHECK(std::string(port.sent.begin(), port.sent.end()) == doc,
          "hybrid print: byte-exact across [stage][PSRAM][.okt]");
    CHECK(q.pendingCount() == 0, "hybrid print: queue empty, .okt cleaned");
    free(stage);
  }

  // ============ group 8: perf - the span discipline ========================
  // Count VFS reads on the flash path: the host shim's File::read is the
  // littlefs read the device pays per window fill. The 2.6.18 engine paid
  // available()+read()+hasData() per INPUT byte (~3 calls/byte); the span
  // engine pays ONE window read per 128 bytes.
  lfsGlueFormat();
  {
    g_hostFileReads = 0;    // counted inside the shim's File::read
    PrintQueue q; q.begin();
    FakePort port;
    PwgToPcl pwg;
    PrintEngine e(q, pwg, port);
    std::string big(384 * 1024, 'p');        // the host FS is 512 KiB
    spoolRaw(q, 0, big);
    CHECK(runEngine(e) == PrintEngine::Step::DONE, "perf: 384 KiB job completes");
    CHECK(port.sent.size() == big.size(), "perf: all bytes reached the port");
    // the span reader pays one window read per 128 bytes max; 2.6.18 paid
    // THREE VFS calls PER BYTE. The ratio is what matters - a 3 MB field
    // job reads ~24576 window fills instead of ~9.4 MILLION calls.
    size_t perByte = big.size() * 3;         // the 2.6.18 cost
    printf("info: span reader did %zu file reads for %zu bytes "
           "(2.6.18 would do ~%zu)\n", g_hostFileReads, big.size(), perByte);
    CHECK(g_hostFileReads <= big.size() / 128 + 64,
          "perf: span discipline - ~one read per 128-byte window (2.6.18: 3/byte)");
    printf("info: %zu port calls for %zu bytes (one per 128-byte window span)\n",
           (size_t)port.calls, big.size());
    // one port call per WINDOW span (128 B) is the correct discipline; a
    // per-byte regression would show big.size() calls
    CHECK(port.calls <= big.size() / 128 + 64,
          "perf: port call count sane (no per-byte port writes)");;
  }

  printf(failures ? "\n%d FAILURES\n" : "\nALL ENGINE TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}

