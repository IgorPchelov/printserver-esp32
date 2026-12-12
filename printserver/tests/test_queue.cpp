// Host unit test for PrintQueue.cpp running on a REAL littlefs in RAM
// (see host_littlefs/). First time the spool logic itself - not just the
// PWG decoder - is executed outside the firmware.
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <vector>
#include <string>
#include "../PrintQueue.h"
#include "../PwgToPcl.h"
#include "../PrintEngine.h"
#include "../config.h"
#include "IppTestKit.h"     // 2.6.25: group 18 polls the registry with a real IPP request

static int failures = 0;
#define CHECK(cond, msg) do { \
  if (!(cond)) { printf("FAIL: %s (line %d)\n", msg, __LINE__); failures++; } \
  else { printf("ok:   %s\n", msg); } } while (0)

// spool one job through the queue API and return its content
static void spool(PrintQueue& q, int clientId, const char* data, bool pwg) {
  CHECK(q.startJob(clientId), "startJob opens a writer");
  q.write(clientId, (const uint8_t*)data, strlen(data));
  q.markFormat(clientId, pwg);
  CHECK(q.endJob(clientId, false), "endJob finalizes a complete job");
}

// drain the reader fully; returns everything read (2.6.19: one job at a
// time - openNext, readSpan until exhausted, finishCurrent, repeat)
static std::string drain(PrintQueue& q) {
  std::string out;
  while (q.openNext()) {
    for (;;) {
      uint8_t* p = nullptr;
      size_t n = q.readSpan(p, 4096);
      if (!n) break;
      out.append((const char*)p, n);
      q.consume(n);
      if (out.size() > 100000) return out;   // safety
    }
    q.finishCurrent();
  }
  return out;
}

// read ONLY the current job (2.6.19: the job switch is explicit - take a
// job with openNext(), drain it, finish it with finishCurrent())
static std::string readJob(PrintQueue& q) {
  std::string out;
  if (!q.openNext()) return out;
  uint32_t id = q.currentJobId();
  while (q.currentJobId() == id) {
    uint8_t* p = nullptr;
    size_t n = q.readSpan(p, 256);
    if (!n) break;
    out.append((const char*)p, n);
    q.consume(n);
  }
  q.finishCurrent();
  return out;
}

int main() {
  // ---------- group 1: basic spool/print round-trip ----------
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(!q.hasData(), "empty queue: hasData false");
    CHECK(q.pendingCount() == 0, "empty queue: pending 0");
    // 2.4.7: payloadBytes() is the job-file sum, NOT the littlefs block-
    // usage floor - an empty box reads 0 (the web row hid "16384 Б" of
    // filesystem metadata behind a usage number the user had to interpret)
    CHECK(q.payloadBytes() == 0, "empty queue: payload 0 (not the FS floor)");
    spool(q, 0, "HelloPCL", false);
    CHECK(q.payloadBytes() == 8, "one spooled job: payload counts its bytes");
    CHECK(q.pendingCount() == 1, "one job spooled: pending 1");
    CHECK(q.hasData(), "job is ready to print");
    CHECK(q.openNext() && q.currentJobId() == 1, "first job taken: id is 1");
    CHECK(!q.currentJobIsPwg(), "raw job: currentJobIsPwg false");
    std::string out = drain(q);
    CHECK(out == "HelloPCL", "round-trip content matches");
    CHECK(!q.hasData(), "queue empty after full read");
    CHECK(q.pendingCount() == 0, "pending back to 0 after full read");
    CHECK(q.payloadBytes() == 0, "payload back to 0 after the job printed");
  }

  // ---------- group 2: the JOB BOUNDARY contract (2.6.19: explicit) ------
  // Jobs switch ONLY through openNext() - hasData() reports, it never
  // moves the reader (the 2.6.18 while-condition moved jobs mid-page and
  // the running job's epilogue died undrained). The old implicit-switch
  // precondition is now: job 1 drains to exhaustion, finishCurrent()
  // releases it, openNext() presents job 2 with the right id + flavour.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    spool(q, 0, "AAA", false);       // job 1: raw
    spool(q, 1, "PWG!", true);       // job 2: pwg raster
    CHECK(q.hasData(), "jobs are waiting");
    CHECK(q.openNext() && q.currentJobId() == 1 && !q.currentJobIsPwg(),
          "openNext takes job 1 (raw)");
    std::string out;
    for (int i = 0; i < 3; i++) {
      uint8_t* p = nullptr;
      size_t n = q.readSpan(p, 1);
      CHECK(n == 1, "one byte per readSpan(1)");
      out.push_back((char)*p);
      q.consume(1);
    }
    CHECK(out == "AAA", "job 1 content intact");
    uint8_t* p = nullptr;
    CHECK(q.readSpan(p, 8) == 0, "job 1 exhausted: readSpan says EOF");
    CHECK(q.hasData() == false, "job 1 done: hasData false (no silent switch)");
    q.finishCurrent();
    CHECK(q.openNext() && q.currentJobId() == 2 && q.currentJobIsPwg(),
          "job boundary: openNext presents job 2 with id + flavour");
    out.clear();
    for (;;) { int b = q.readByte(); if (b < 0) break; out.push_back((char)b); }
    CHECK(out == "PWG!", "job 2 content intact (legacy readByte path)");
    q.finishCurrent();
    CHECK(!q.hasData(), "both jobs drained");
    CHECK(!q.openNext(), "openNext: nothing left to take");
  }

  // ---------- group 2b: payload of an OPEN .tmp writer (2.4.8) ----------
  // payloadBytes() must count bytes that arrived but are still buffered in
  // the open writer - the 2.4.7 walk-only version showed 0 mid-receive while
  // the badge said 484 (field log: "приём: байт=484 | флэш=16384 Б").
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(2), "open writer: startJob succeeds");
    const char* data = "0123456789";      // 10 bytes, NOT flushed/ended yet
    q.write(2, (const uint8_t*)data, 10);
    CHECK(q.payloadBytes() == 10,
          "open writer: payload counts buffered writer bytes (2.4.8)");
    CHECK(q.endJob(2, false), "open writer: endJob stores it");
    CHECK(q.payloadBytes() == 10, "finalized .ok: payload still 10");
  }

  // ---------- group 3: reboot policy - begin() purges the whole queue ------
  // User-requested contract: every boot starts with an EMPTY queue (a
  // year-old spooled file must not flush to a newly attached printer).
  // Purged ids still advance nextId so a fresh spool never reuses a name
  // a stale client reference (IPP job-uri quoted before the reboot) could
  // point at. Replaces the old "survive reboot with ids" group.
  lfsGlueFormat();
  {
    PrintQueue q1;
    q1.begin();
    spool(q1, 0, "one", true);    // .okw (Android PWG flavour)
    spool(q1, 1, "two", false);   // .ok  (raw flavour)
    {   // plus a stray .tmp as a power-loss leftover
      File f = LittleFS.open("/q/9.tmp", "w");
      CHECK((bool)f, "stray .tmp created");
      f.write((const uint8_t*)"garbage", 7);
      f.close();
    }
    CHECK(q1.pendingCount() == 2, "two jobs queued before reboot");
    // "reboot": a fresh queue instance over the same (mounted) FS
    PrintQueue q2;
    q2.begin();
    CHECK(!q2.hasData(), "after reboot: queue is empty (policy)");
    CHECK(q2.pendingCount() == 0, "after reboot: pending is 0");
    CHECK(q2.purgedAtBoot() == 3, "purgedAtBoot counts .ok + .okw + .tmp");
    CHECK(!LittleFS.open("/q/1.okw"), "purged .okw file gone");
    CHECK(!LittleFS.open("/q/2.ok"), "purged .ok file gone");
    CHECK(!LittleFS.open("/q/9.tmp"), "stray .tmp also purged");
    // nextId must still run past the purged max (stray .tmp id 9 counts
    // too): job ids never wrap onto old filenames (stale job-uri safety),
    // content is fresh
    spool(q2, 0, "four", true);
    CHECK(q2.openNext() && q2.currentJobId() == 10, "new job got id 10 (past purged 1,2,9)");
    CHECK(readJob(q2) == "four", "fresh job content intact");
    CHECK(!q2.hasData(), "queue drained");
    // a second "reboot" on an EMPTY queue is a no-op, not an error
    PrintQueue q3;
    q3.begin();
    CHECK(!q3.hasData() && q3.purgedAtBoot() == 0, "reboot on empty queue is a no-op");
  }

  // ---------- group 4: stale .tmp cleanup at begin() ----------------------
  lfsGlueFormat();
  {
    LittleFS.mkdir("/q");
    {   // simulate a power loss mid-transfer: a closed .tmp file
      File f = LittleFS.open("/q/9.tmp", "w");
      CHECK((bool)f, "stray .tmp created");
      f.write((const uint8_t*)"garbage", 7);
      f.close();
    }
    PrintQueue q;
    q.begin();
    CHECK(!q.hasData(), "stale .tmp is not printable");
    CHECK(!LittleFS.open("/q/9.tmp"), "stale .tmp removed by begin()");
  }

  // ---------- group 5: cancelled and empty jobs never finalize -----------
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0), "startJob for the cancel test");
    q.write(0, (const uint8_t*)"data", 4);
    CHECK(!q.endJob(0, true), "cancelled job is not finalized");
    CHECK(!q.hasData(), "cancelled job is not printable");
    CHECK(q.startJob(1), "startJob for the empty test");
    CHECK(!q.endJob(1, false), "empty job is not finalized");
    CHECK(!q.hasData(), "empty job is not printable");
  }

  // ---------- group 6: pendingCount bookkeeping ---------------------------
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    spool(q, 0, "job1", false);
    spool(q, 1, "job2", false);
    CHECK(q.pendingCount() == 2, "two jobs pending");
    CHECK(q.openNext() && q.readByte() == 'j', "read one byte of job 1");
    q.dropCurrent();
    CHECK(q.pendingCount() == 1, "dropCurrent decrements pending");
    CHECK(q.openNext() && q.currentJobId() == 2, "next job after drop (openNext)");
    drain(q);
    CHECK(q.pendingCount() == 0, "pending 0 after draining");
  }

  // ---------- group 7: two writers in parallel ----------------------------
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0) && q.startJob(3), "concurrent writers on slots 0 and 3");
    q.write(0, (const uint8_t*)"A", 1);
    q.write(3, (const uint8_t*)"B", 1);
    q.markFormat(3, true);
    CHECK(q.endJob(0, false) && q.endJob(3, false), "both finalize");
    // lowest id first: slot 0's job
    CHECK(q.openNext() && q.currentJobId() == 1 && !q.currentJobIsPwg(),
          "slot 0's job is first (raw)");
    CHECK(readJob(q) == "A", "job 1 content intact");
    CHECK(q.openNext() && q.currentJobId() == 2 && q.currentJobIsPwg(),
          "slot 3's job is second (pwg)");
    CHECK(readJob(q) == "B", "job 2 content intact");
  }

  // ---------- group 8: flash fills mid-transfer -> job discarded ----------
  // The host FS (512 KiB since 2.6.11, see LittleFS.h) cannot hold
  // ~200 KiB below the 64-KiB floor. The sticky write-failure flag
  // (round-3 fix) must make endJob() discard the truncated job instead of
  // finalizing a file that would print as a half page.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0), "startJob for the overflow test");
    uint8_t buf[1024];
    memset(buf, 'x', sizeof(buf));
    for (int i = 0; i < 600; i++) q.write(0, buf, sizeof(buf));
    CHECK(!q.endJob(0, false), "overflowed job is NOT finalized (truncated)");
    CHECK(!q.hasData(), "overflowed job is not printable");
    CHECK(q.pendingCount() == 0, "overflowed job not counted");
    // and the queue still works afterwards:
    spool(q, 1, "after-full", false);
    CHECK(q.hasData() && drain(q) == "after-full",
          "queue healthy after the overflow");
  }

  // ---------- group 8b: WRITE_HEADROOM stops the writer BEFORE a full FS ----------
  // The 2.4.11 device crash: writeByte kept feeding littlefs until the FS
  // was 1404/1408 KiB full, and littlefs's allocator itself hit a
  // IntegerDivideByZero (decoded from the device backtrace: lfs_alloc via
  // lfs_file_write via File::write via PrintQueue::writeByte). The writer
  // now refuses bytes once free space is at/below WRITE_HEADROOM, so the
  // allocator is never handed a completely-full FS. Pin that contract:
  // after a monster write, writerFailed() latches AND freeBytes() never
  // dropped to zero (the headroom is exactly the cushion the allocator
  // needed). 2.6.11: the floor is 2x WRITE_HEADROOM (64 KiB) - the 2.6.10
  // field box crashed in lfs_alloc at the last block even WITH the 32-KiB
  // floor: littlefs metadata overcommit had eaten the margin the
  // accounting could not see.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0), "headroom test: startJob succeeds");
    CHECK(!q.writerFailed(0), "headroom test: writer starts healthy");
    uint8_t buf[1024];
    memset(buf, 'x', sizeof(buf));
    for (int i = 0; i < 600; i++) {
      q.write(0, buf, sizeof(buf));
      if (q.writerFailed(0)) break;      // the spooler said stop (2.4.11)
    }
    CHECK(q.writerFailed(0), "headroom test: monster write latches failure");
    CHECK(q.freeBytes() > 0,
          "headroom test: FS never filled to the last block");
    CHECK(q.freeBytes() <= WRITE_HEADROOM * 2,
          "headroom test: writer stopped at/below the 64-KiB floor");
    CHECK(!q.endJob(0, false), "headroom test: truncated job discarded");
    // the queue still works after the refusal:
    spool(q, 1, "after-headroom", false);
    CHECK(q.hasData() && drain(q) == "after-headroom",
          "queue healthy after the headroom refusal");
  }

  // ---------- group 8c (2.6.9, field report 18): freeBytes() counts FILE
  // DATA, not littlefs metadata blocks ----------
  // The 2.6.8 field log: a 5.7 MB Windows job was refused at 6.03 MB into
  // an 8 MB spool (~2 MB still free) because freeBytes() subtracted
  // usedBytes() - lfs_fs_size()*block_size, a METADATA-block count that
  // grows with the skip-list structure, not with the payload. The new
  // accounting: total - (open-writer bytes + finalized job file sizes),
  // with open .tmp files counted ONCE (host probe caught the first cut
  // double-counting them: free hit 0 with a 32-KiB writer on a 64-KiB
  // disk). 2.6.11: the host disk is 512 KiB (was 64) - the write floor
  // grew to 64 KiB and the old disk could not fit it. Pin the contract:
  // 200 KiB of data leaves ~300 KiB free by the new math - comfortably
  // over the 64-KiB floor - so the writer must still be healthy, and
  // freeBytes() must report the payload-based number, not a metadata-
  // drunk one.
  {
    lfsGlueFormat();
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0), "field18 test: startJob succeeds");
    uint8_t buf[1024];
    memset(buf, 'x', sizeof(buf));
    for (int i = 0; i < 200; i++) q.write(0, buf, sizeof(buf));
    CHECK(!q.writerFailed(0),
          "field18 test: 200 KiB into the 512 KiB spool still writing");
    CHECK(q.freeBytes() >= 200 * 1024,
          "field18 test: accounting sees the free space (payload-based)");
    // and the refusal still exists where it should: feed past the 64-KiB
    // headroom floor and confirm the latch + the honest margin left.
    for (int i = 0; i < 400; i++) {
      q.write(0, buf, sizeof(buf));
      if (q.writerFailed(0)) break;
    }
    CHECK(q.writerFailed(0), "field18 test: true ceiling latches failure");
    // 2.6.11: the refusal floor moved 32 -> 64 KiB (2x WRITE_HEADROOM).
    // The field 2.6.10 box CRASHED in lfs_alloc at the literal last
    // littlefs block: the 32-KiB floor passed a chunk when the walk said
    // 33 KiB free, but littlefs's metadata overcommit had already eaten
    // the real margin. 64 KiB keeps the allocator two orders of blocks
    // away from its div-by-zero zone.
    CHECK(q.freeBytes() <= WRITE_HEADROOM * 2,
          "field18 test: stopped at/below the 64-KiB floor");
    q.endJob(0, true);                    // discard, keep the test moving
  }

  // ---------- group 9: jobId() accessor (IPP job-id/job-uri regression) ----
  // The IPP Print-Job response quotes the REAL spool id via jobId(): a
  // hardcoded 1 used to point at a phantom /job/1 that could collide with
  // a genuinely spooled job #1. Pin the accessor's contract: live while the
  // writer is open, zero after endJob, and unique across concurrent slots.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    spool(q, 0, "one", false);               // job 1 (spool() opens+closes)
    CHECK(q.jobId(0) == 0, "jobId: closed slot reports 0");
    CHECK(q.startJob(1) && q.jobId(1) == 2, "jobId: live writer reports its id");
    CHECK(q.startJob(2) && q.jobId(2) == 3, "jobId: second concurrent slot distinct");
    CHECK(q.jobId(3) == 0, "jobId: never-opened slot reports 0");
    // give both writers data: an EMPTY job is discarded by endJob() by
    // design (group 5) - that path must not be confused with a broken one
    q.write(1, (const uint8_t*)"x", 1);
    q.write(2, (const uint8_t*)"y", 1);
    CHECK(q.endJob(1, false) && q.endJob(2, false), "both finalize");
    CHECK(q.jobId(1) == 0 && q.jobId(2) == 0, "jobId: back to 0 after endJob");
    CHECK(!q.jobId(4) && !q.jobId(-1), "jobId: out-of-range slot rejected");
  }

  // ---------- group 10: removeJobById (Cancel-Job, 2.4.0) ----------
  // Cancel-Job must remove a WAITING job by id and leave the others
  // (and their order) intact; the job the reader sits on mid-print must
  // refuse; unknown ids must fail cleanly.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    spool(q, 0, "J1", false);      // job 1
    spool(q, 0, "J2", false);      // job 2
    spool(q, 0, "J3", false);      // job 3
    CHECK(q.pendingCount() == 3, "cancel: three jobs waiting");
    CHECK(q.removeJobById(2), "cancel: job 2 removed by id");
    CHECK(q.pendingCount() == 2, "cancel: pending drops to 2");
    CHECK(!q.removeJobById(2), "cancel: same id gone -> false");
    CHECK(!q.removeJobById(0), "cancel: id 0 rejected");
    CHECK(!q.removeJobById(999), "cancel: unknown id -> false");
    CHECK(q.openNext() && q.currentJobId() == 1, "cancel: job 1 still first");
    std::string out = drain(q);
    CHECK(out == "J1J3", "cancel: remaining jobs intact and in order");

    // mid-print job cannot be cancelled: open the reader on a job
    lfsGlueFormat();
    PrintQueue q2;
    q2.begin();
    spool(q2, 0, "MID", false);
    CHECK(q2.openNext(), "cancel-mid: reader opened on job");
    CHECK(!q2.removeJobById(q2.currentJobId()),
          "cancel-mid: job under the reader is refused");
    CHECK(q2.pendingCount() == 1, "cancel-mid: pending unchanged");
    // PWG flavour removable too
    spool(q2, 0, "P", true);
    CHECK(q2.removeJobById(2), "cancel: .okw job removable by id");
    CHECK(!q2.hasData() || q2.currentJobId() != 2, "cancel: .okw gone from queue");
  }

  // ---------- group 11: job-state registry (Get-Job-Attributes, 2.4.1) ----------
  // endJob -> 3 (pending); engineSwitchJob/markJobState -> 5 (processing);
  // print end -> 9 (completed). Rolling window of JOB_HISTORY; unknown = 0.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    CHECK(q.jobStateOf(1) == 0, "registry: unseen id is unknown (0)");
    spool(q, 0, "A", false);                          // job 1 -> pending
    CHECK(q.jobStateOf(1) == 3, "registry: fresh spool = pending (3)");
    q.markJobState(1, 5);                              // engine starts it
    CHECK(q.jobStateOf(1) == 5, "registry: mark processing (5)");
    q.markJobState(1, 9);                              // engine finished it
    CHECK(q.jobStateOf(1) == 9, "registry: mark completed (9)");
    CHECK(q.jobStateOf(2) == 0, "registry: other id still unknown");
    // rolling window: JOB_HISTORY+2 distinct ids push id 1 out
    for (uint32_t i = 2; i <= PrintQueue::JOB_HISTORY + 3; i++) {
      q.startJob(0);
      q.write(0, (const uint8_t*)"x", 1);
      q.endJob(0, false);
    }
    CHECK(q.jobStateOf(1) == 0, "registry: window rolls, oldest forgotten");
    CHECK(q.jobStateOf(PrintQueue::JOB_HISTORY + 3) == 3,
          "registry: newest id still known");
  }

  // ---------- group 12: pushback (non-blocking engine, 2.4.2) ----------
  // readByte -> pushback -> readByte must replay the SAME byte once, then
  // continue in order. A byte lost or doubled here reprints garbage.
  lfsGlueFormat();
  {
    PrintQueue q;
    q.begin();
    spool(q, 0, "ABC", false);          // job 1 = "ABC"
    CHECK(q.openNext(), "pushback: job ready (openNext)");
    int b1 = q.readByte();
    CHECK(b1 == 'A', "pushback: first read = A");
    q.pushback();
    int b2 = q.readByte();
    CHECK(b2 == 'A', "pushback: replayed byte = A (not lost)");
    int b3 = q.readByte();
    int b4 = q.readByte();
    CHECK(b3 == 'B' && b4 == 'C', "pushback: stream continues B, C in order");
    // after an EOF read the pushback slot is spent: arming without a fresh
    // byte must NOT replay the last byte again (a doubled byte = garbage)
    CHECK(q.readByte() == -1, "pushback: stream at EOF after C");
    q.pushback();
    CHECK(q.readByte() == -1, "pushback: after EOF no byte is resurrected");
    // the honest use right after a successful read: C is held back and
    // replayed (printer busy retry) - already covered above with A
    q.finishCurrent();
    spool(q, 0, "XY", false);           // new job for a fresh replay
    CHECK(q.openNext(), "pushback: next job ready (openNext)");
    int x1 = q.readByte();
    CHECK(x1 == 'X', "pushback: new job reads X");
    q.pushback();
    CHECK(q.readByte() == 'X', "pushback: replay across the boundary stays exact");
  }

  // ---------- engine-cycle regression (2.4.5 discipline, 2.6.19 engine) ----
  // The 2.4.4 firmware drain stage declared a PWG job complete whenever the
  // output ring was empty - including after a TIME-SLICE exit with the
  // input file far from EOF. The spool file was never removed, the engine
  // re-took the SAME job on the next pass and the "converting -> complete"
  // pair cycled forever (field log: 9115 cycles, q=1, печать навсегда).
  // 2.6.19: the loop itself is PrintEngine.h now - this test runs THE REAL
  // ENGINE against the REAL queue + decoder with a scripted port and
  // asserts the same 2.4.5 discipline: completion happens exactly ONCE and
  // only when the input is fully drained.
  {
    lfsGlueFormat();
    LittleFS.begin(true);
    static std::vector<uint8_t> sinkOut;      // PCL bytes the "port" took
    sinkOut.clear();
    struct SinkPort : PrintEngine::Port {
      PrintEngine::PortResult writeBlock(const uint8_t* buf, size_t len,
                                         uint32_t, size_t& done) override {
        // a printer that takes 64 bytes per call then holds once in a
        // while: exercises the done-prefix discipline (2.6.18) on the
        // engine's RAW path and the pump budget on PWG
        static int calls = 0;
        size_t n = len < 64 ? len : 64;
        if (++calls % 5 == 0) n = n > 1 ? n / 2 : n;   // half run, budget out
        out.insert(out.end(), buf, buf + n);
        done = n;
        return n < len ? PrintEngine::PortResult::TIMEOUT
                       : PrintEngine::PortResult::OK;
      }
      std::vector<uint8_t> out;
    } port;
    // build a multi-slice PWG doc: >512 input bytes forces several slice
    // exits before EOF (each slice is the 2.4.4 trap)
    std::vector<uint8_t> doc;
    auto be32 = [&](std::vector<uint8_t>& v, uint32_t x) {
      v.push_back(x >> 24); v.push_back(x >> 16); v.push_back(x >> 8); v.push_back(x);
    };
    be32(doc, 0x52615332);                     // ONE sync at file start
    for (int page = 0; page < 2; page++) {     // 2 pages: headers alone = 3592 B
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
      for (int r = 0; r < 4; r++) {            // rows: repeatByte + ctl + pixel
        doc.push_back(0); doc.push_back(63); doc.push_back((uint8_t)0);
      }
    }
    PrintQueue q;
    q.begin();
    CHECK(q.startJob(0), "engine cycle: writer opens");
    q.write(0, doc.data(), doc.size());
    q.markFormat(0, true);
    CHECK(q.endJob(0, false), "engine cycle: job finalized");
    size_t usedWithJob = q.usedBytes();      // fs usage WITH the spool file
    CHECK(doc.size() > 512 + PWG_HDR_SIZE, "engine cycle: doc forces several slices");

    // ---- the REAL engine against the real queue + decoder ----
    PwgToPcl pwg;
    static std::vector<uint8_t> engineOut;
    engineOut.clear();
    // the decoder's batch sink = the port contract, installed ONCE (the
    // 2.6.19 begin() keeps it across jobs; the engine re-arms the decoder
    // per job through pwg.begin(nullptr, nullptr))
    auto batchSink = [](void*, const uint8_t* buf, size_t len,
                        size_t& done) -> PwgToPcl::Sink {
      // take everything (a lab port with no busy spells; the engine's
      // budget discipline is exercised by the RAW group in test_engine)
      engineOut.insert(engineOut.end(), buf, buf + len);
      done = len;
      return PwgToPcl::Sink::OK;
    };
    pwg.setBatchOut(batchSink);
    PrintEngine engine(q, pwg, port);
    int enginePasses = 0, completes = 0, failures = 0;
    for (;;) {
      enginePasses++;
      if (enginePasses > 200) break;            // hard cap: 2.4.4 cycled forever
      PrintEngine::Step s = engine.step();
      if (s == PrintEngine::Step::DONE) { completes++; continue; }
      if (s == PrintEngine::Step::FAILED) { failures++; break; }
      if (s == PrintEngine::Step::IDLE) break;
    }
    CHECK(failures == 0, "engine cycle: no decode failure");
    CHECK(completes == 1, "engine cycle: exactly ONE completion (2.4.4 cycled forever)");
    CHECK(enginePasses < 200, "engine cycle: terminates well under the cap");
    CHECK(q.pendingCount() == 0, "engine cycle: spool empty at the end");
    CHECK(q.usedBytes() < usedWithJob, "engine cycle: spool file actually removed");
    // both pages printed + form feeds left the "port" (through the
    // decoder's sink - the engine wires the port INTO the decoder)
    int formFeeds = 0;
    for (uint8_t b : engineOut) if (b == 0x0c) formFeeds++;
    CHECK(formFeeds == 2, "engine cycle: 2 pages -> 2 form feeds");
  }


  // ---------- group 13: RAM-FIRST SPOOL (2.5.0) ----------
  // The flash ceiling (~115 KiB/s, measured: 1 MiB = 8.9 s of littlefs
  // erase time) killed every ~1 MB Android job as "truncated transfer"
  // - the phone's IPP client gives a stalled TCP window ~10 s. Jobs now
  // land in a RAM stage on the receive path and are flushed to flash
  // ONCE at endJob() (after the client is answered - erase latency is
  // off the transfer path for good). One home per job at any moment:
  // RAM while receiving, flash once finalized; the reader is the same
  // file reader as 2.4.17. Tests install stages through the test hook
  // (psramFound() is false on the host) and pin the contract:
  //  a) a RAM-received job round-trips byte-for-byte after endJob
  //  b) a job BIGGER than the stage is refused honestly (ramRefused),
  //     nothing half-lands, the queue stays healthy
  //  c) jobId() works for a live RAM-receiving job (no flash writer open)
  //  d) payload counts RAM bytes mid-receive (badge keeps moving)
  //  e) cancel of a RAM job mid-receive leaves no trace
  //  f) consecutive jobs on the same slot reuse the stage cleanly
  //  g) no stage installed = the flash-direct 2.4.17 contract (guarded
  //     by every other group of this suite already - sanity one-liner)
  {
    // -- (a) RAM-received round-trip --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(4096);
      q.testInstallStage(0, stage, 4096);
      CHECK(q.startJob(0), "ram: startJob opens");
      CHECK(q.jobId(0) == 1, "ram: jobId live WITHOUT a flash writer");
      q.write(0, (const uint8_t*)"RAMJOB", 6);
      CHECK(!q.ramRefused(0), "ram: within capacity, not refused");
      CHECK(q.payloadBytes() == 6, "ram: payload counts RAM bytes mid-receive");
      CHECK(q.endJob(0, false), "ram: endJob finalizes (flush to flash)");
      CHECK(q.pendingCount() == 1, "ram: job counted pending after flush");
      CHECK(q.hasData(), "ram: flushed job servable");
      std::string out = drain(q);
      CHECK(out == "RAMJOB", "ram: round-trip content exact");
      CHECK(!q.hasData(), "ram: queue empty after drain");
      free(stage);
    }

    // -- (b) bigger than the stage (2.6.0: SPILLS to flash, no refusal) --
    // 2.5.0 refused honestly; 2.6.0 the same write spills (b2 below pins
    // the full contract). This block keeps the OLD shape but pins the
    // NEW verdict: within stage+flash capacity the job finalizes.
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      CHECK(q.startJob(0), "ramref: startJob opens");
      std::string doc(2560, 'z');
      q.write(0, (const uint8_t*)doc.data(), doc.size());
      CHECK(!q.ramRefused(0), "ramref: within stage+flash, not refused");
      CHECK(q.endJob(0, false), "ramref: spilled job finalizes");
      CHECK(q.hasData(), "ramref: job servable");
      CHECK(drain(q) == doc, "ramref: content exact after spill");
      CHECK(q.pendingCount() == 0, "ramref: pending back to 0 after drain");
      // the queue still works after the spill:
      spool(q, 0, "after-ramref", false);
      CHECK(q.hasData() && drain(q) == "after-ramref",
            "ramref: queue healthy after the spill");
      free(stage);
    }

    // -- (b2) 2.6.0 SPILL: a job bigger than the stage spills to flash
    // and still finalizes; the spilled+staged bytes round-trip in order
    // (stage holds the FIRST cap bytes, the .tmp writer takes the rest).
    // 2.6.1 (field report 10, log2): the data is NON-UNIFORM - a real PWG
    // stream has a 4-byte sync + 1796-B headers per page, and the 2.6.0
    // re-sequencing bug (tail appended after stage instead of the stage
    // written first) produced a ROTATED file. A uniform 'z' payload
    // cannot detect rotation; this pattern (byte value = offset & 0xFF,
    // plus a fake "RaS2"-alike sync at the head) pins the exact order.
    {
      lfsGlueFormat();
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      CHECK(q.startJob(0), "spill: startJob opens");
      std::string doc;                       // 2560 B: stage 1024 + spill 1536
      doc += "RaS2";                         // PWG-ish sync at the FRONT
      for (size_t i = 4; i < 2560; i++) doc += (char)(i & 0xFF);
      q.write(0, (const uint8_t*)doc.data(), doc.size());
      CHECK(!q.ramRefused(0), "spill: within stage+flash, NOT refused");
      CHECK(!q.writerFailed(0), "spill: flash writer alive");
      CHECK(q.endJob(0, false), "spill: endJob finalizes");
      CHECK(q.pendingCount() == 1, "spill: job pending");
      CHECK(q.hasData(), "spill: spilled job servable");
      std::string out = drain(q);
      CHECK(out == doc, "spill: round-trip exact, byte positions intact "
                        "(stage front + spill tail - NOT rotated)");
      CHECK(out.compare(0, 4, "RaS2") == 0,
            "spill: the sync word still leads the file after re-sequencing");
      CHECK(!q.hasData(), "spill: queue empty after drain");
      free(stage);
    }

    // -- (b2b) spill written in MULTIPLE chunks (the 2.6.0 field shape:
    // IPP 1 KiB chunks), same order verdict --
    {
      lfsGlueFormat();
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      CHECK(q.startJob(0), "spill2: startJob opens");
      std::string doc;
      for (size_t i = 0; i < 4096; i++) doc += (char)((i * 7 + 3) & 0xFF);
      for (size_t off = 0; off < doc.size(); off += 1000) {   // uneven chunks
        size_t n = doc.size() - off < 1000 ? doc.size() - off : 1000;
        q.write(0, (const uint8_t*)doc.data() + off, n);
      }
      CHECK(q.endJob(0, false), "spill2: endJob finalizes (multi-chunk spill)");
      CHECK(q.hasData(), "spill2: servable");
      CHECK(drain(q) == doc, "spill2: byte-exact order over uneven chunks");
      // 2.6.10 (field report 19): the spill's scratch files must be GONE
      // after finalize. The field log carried an ESP-IDF vfs_api E-line
      // ("remove(): /q/900002.tmp2 does not exists") because endJob
      // removed stagePath+"2" AFTER the rename had already consumed it.
      // Walk /q and assert only the finalized .ok (and no .tmp/.tmp2
      // scratch) remains.
      {
        File dir = LittleFS.open("/q");
        int tmpFiles = 0, okFiles = 0;
        if (dir && dir.isDirectory()) {
          File f;
          while ((f = dir.openNextFile())) {
            String n = f.name();
            if (n.indexOf(".tmp") >= 0) tmpFiles++;
            else if (n.indexOf(".ok") >= 0) okFiles++;
            f.close();
          }
        }
        dir.close();
        CHECK(tmpFiles == 0, "spill2: no .tmp scratch left after finalize");
        CHECK(okFiles == 0, "spill2: queue drained - no .ok left either");
      }
      free(stage);
    }

    // -- (b3) stage AND flash exhausted: the honest refusal, queue healthy --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(64);
      q.testInstallStage(0, stage, 64);
      CHECK(q.startJob(0), "spillfull: startJob opens");
      // 2.6.15: the HYBRID exhaustion contract. testCapTail(128 KiB)
      // forces the PSRAM tail to stop early; the overflow then SPILLS
      // to the flash tail (a .tail file opened at the spill point). The
      // host disk is 512 KiB with a 64 KiB headroom floor, so about
      // 448 KiB of flash tail fits - write 2 MB in 64 KiB chunks and the
      // flash tail must eventually refuse with writerFailed latched
      // (the same honest floor as the flash-direct writer), the job
      // discarded, the queue usable, and NO .tail litter left behind.
      q.testCapTail(128 * 1024);
      std::string chunk(64 * 1024, 'x');
      for (int i = 0; i < 32; i++) {
        q.write(0, (const uint8_t*)chunk.data(), chunk.size());
        if (q.writerFailed(0) || q.ramRefused(0)) break;
      }
      CHECK(q.writerFailed(0),
            "spillfull: flash tail exhausted latches writerFailed");
      CHECK(!q.endJob(0, false), "spillfull: job NOT finalized");
      CHECK(!q.hasData(), "spillfull: nothing servable from the refusal");
      {
        File dir = LittleFS.open("/q");
        int tails = 0;
        if (dir && dir.isDirectory()) {
          File f;
          while ((f = dir.openNextFile())) {
            if (String(f.name()).endsWith(".tail")) tails++;
            f.close();
          }
        }
        dir.close();
        CHECK(tails == 0, "spillfull: the .tail died with the discard");
      }
      // queue still healthy after the monster:
      spool(q, 0, "after-spillfull", false);
      CHECK(q.hasData() && drain(q) == "after-spillfull",
            "spillfull: queue healthy after the overflow");
      free(stage);
    }

    // -- (d2) 2.6.15 HYBRID SPILL: PSRAM tail capped small, overflow
    // lands in the flash tail, the job finalizes WHOLE and round-trips
    // byte-exact in order [stage][PSRAM tail][flash tail] - the field
    // shape of the 12-sheet PDF that 2.6.14 refused outright.
    {
      lfsGlueFormat();
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      CHECK(q.startJob(0), "hybrid: startJob opens");
      q.testCapTail(2 * 1024);      // PSRAM tail capped at 2 KiB
      // doc: 64 KiB total - stage 1 KiB + PSRAM tail 2 KiB + flash ~61 KiB
      std::string doc;
      doc += "RaS2";
      for (size_t i = 4; i < 65536; i++) doc += (char)((i * 7 + 3) & 0xFF);
      for (size_t off = 0; off < doc.size(); off += 977) {  // uneven chunks
        size_t n = doc.size() - off < 977 ? doc.size() - off : 977;
        q.write(0, (const uint8_t*)doc.data() + off, n);
      }
      CHECK(!q.ramRefused(0), "hybrid: PSRAM overflow did NOT refuse");
      CHECK(!q.writerFailed(0), "hybrid: flash tail alive (disk has room)");
      CHECK(q.endJob(0, false), "hybrid: spilled job finalizes WHOLE");
      CHECK(q.pendingCount() == 1, "hybrid: job pending");
      CHECK(q.hasData(), "hybrid: servable");
      std::string out = drain(q);
      CHECK(out == doc, "hybrid: byte-exact [stage][PSRAM][flash] order");
      CHECK(out.compare(0, 4, "RaS2") == 0, "hybrid: sync word leads");
      {
        File dir = LittleFS.open("/q");
        int tails = 0, okFiles = 0;
        if (dir && dir.isDirectory()) {
          File f;
          while ((f = dir.openNextFile())) {
            String n = f.name();
            if (n.indexOf(".tail") >= 0) tails++;
            else if (n.indexOf(".ok") >= 0) okFiles++;
            f.close();
          }
        }
        dir.close();
        CHECK(tails == 0, "hybrid: .tail consumed by finalize");
        CHECK(okFiles == 0, "hybrid: queue drained - no .ok left");
      }
      free(stage);
    }

    // -- (e) cancel mid-receive: no trace, stage reusable --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(4096);
      q.testInstallStage(0, stage, 4096);
      CHECK(q.startJob(0), "ram-cancel: startJob opens");
      q.write(0, (const uint8_t*)"CANCELME", 8);
      CHECK(!q.endJob(0, true), "ram-cancel: cancelled job not finalized");
      CHECK(q.pendingCount() == 0, "ram-cancel: pending 0");
      CHECK(!q.hasData(), "ram-cancel: nothing left to serve");
      // stage slot is immediately reusable for a new job:
      spool(q, 0, "REUSED", false);
      CHECK(q.hasData() && drain(q) == "REUSED",
            "ram-cancel: stage slot reusable right after the cancel");
      free(stage);
    }

    // -- (f) consecutive jobs reuse the stage cleanly --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(4096);
      q.testInstallStage(0, stage, 4096);
      spool(q, 0, "FIRST", false);
      spool(q, 0, "SECOND", false);
      spool(q, 0, "THIRD", false);
      CHECK(q.pendingCount() == 3, "ram-multi: three jobs pending");
      std::string out = drain(q);   // 2.6.19: openNext/readSpan discipline
      CHECK(out == "FIRSTSECONDTHIRD", "ram-multi: all three drain in order");
      free(stage);
    }

    // -- (g) no stage installed: flash-direct contract intact --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      CHECK(!q.ramSpoolActive(), "no-stage: ramSpoolActive false");
      spool(q, 0, "FLASHDIRECT", false);
      CHECK(q.hasData() && drain(q) == "FLASHDIRECT",
            "no-stage: flash-direct round-trip intact");
    }

    // ---------- group 14: HYBRID TAIL AS .okt (2.6.20, field crash) ------
    // The field log: an 11.5 MB raw job (12-page PDF) crossed PSRAM into
    // the flash tail; endJob() then RE-SERIALIZED the whole job into a
    // new .tmp - a second full flash write with no free-space guard - and
    // the box died inside lfs_alloc (IntegerDivideByZero) at finalize.
    // 2.6.20: the .tail is renamed to <id>.okt (zero payload writes) and
    // the reader walks [stage][PSRAM][.okt]. These groups pin the new
    // contract:
    //  a) finalize does not grow flash by the stage+PSRAM parts
    //  b) the .okt dies with the job (bookkeeping, no VFS noise)
    //  c) a genuinely-full flash refuses endJob honestly (no crash)
    //  d) honest freeBytes(): RAM bytes are NOT flash bytes; the open
    //     flash tail IS
    {
      // -- (a)+(b): finalize renames, then finishCurrent cleans up --
      lfsGlueFormat();
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      q.startJob(0);
      q.testCapTail(2 * 1024);
      std::string doc;
      doc += "RaS2";
      for (size_t i = 4; i < 65536; i++) doc += (char)((i * 11 + 5) & 0xFF);
      for (size_t off = 0; off < doc.size(); off += 977) {
        size_t n = doc.size() - off < 977 ? doc.size() - off : 977;
        q.write(0, (const uint8_t*)doc.data() + off, n);
      }
      size_t freeBefore = q.freeBytes();        // with the open .tail
      CHECK(q.endJob(0, false), "okt: hybrid finalizes");
      size_t freeAfter = q.freeBytes();
      // a rename moves nothing: free-bytes must be IDENTICAL. The old
      // re-write would have eaten ~64 KiB (the whole job again) - and on
      // a genuinely full disk it was the lfs_alloc crash of the field log.
      CHECK(freeAfter == freeBefore,
            "okt: finalize did NOT re-write the job (rename moves nothing)");
      // one .okt file in the directory, no .tmp, no .tail
      {
        int okt = 0, tmp = 0, tail = 0, ok = 0;
        File dir = LittleFS.open("/q");
        File f;
        while ((f = dir.openNextFile())) {
          String n = f.name();
          if (n.indexOf(".okt") >= 0) okt++;
          if (n.indexOf(".tmp") >= 0) tmp++;
          if (n.indexOf(".tail") >= 0) tail++;
          if (n.indexOf(".ok") >= 0 && n.indexOf(".okt") < 0) ok++;
          f.close();
        }
        dir.close();
        CHECK(okt == 1, "okt: exactly one .okt (the renamed tail)");
        CHECK(tmp == 0 && tail == 0 && ok == 0,
              "okt: no .tmp/.tail/.ok scratch left behind");
      }
      // the three-segment reader: byte-exact across [stage][PSRAM][.okt]
      CHECK(q.openNext() && q.currentJobSize() == doc.size(),
            "okt: reader sees the whole job size");
      std::string out;
      while (q.currentJobId()) {
        uint8_t* p = nullptr;
        size_t n = q.readSpan(p, 4096);
        if (!n) break;
        out.append((const char*)p, n);
        q.consume(n);
      }
      CHECK(out == doc, "okt: byte-exact [stage][PSRAM][.okt] span walk");
      q.finishCurrent();
      // (b) the .okt died with the job - directory empty again
      {
        int files = 0;
        File dir = LittleFS.open("/q");
        File f;
        while ((f = dir.openNextFile())) { files++; f.close(); }
        dir.close();
        CHECK(files == 0, "okt: .okt removed with the job (bookkeeping)");
      }
      CHECK(q.pendingCount() == 0, "okt: pending 0 after the job");
      free(stage);
    }

    // -- (d) honest freeBytes: RAM homes are not flash; tails are --
    // (cap the tail BEFORE the writes: the 2.6.13 tail grows by doubling
    // only on GROWTH - a big existing cap absorbs later chunks without
    // hitting the test ceiling, and no flash tail ever opens)
    {
      lfsGlueFormat();
      PrintQueue q;
      q.begin();
      size_t empty = q.freeBytes();
      uint8_t* stage = (uint8_t*)malloc(1024);
      q.testInstallStage(0, stage, 1024);
      q.startJob(0);
      q.testCapTail(2 * 1024);    // from byte one: PSRAM tail <= 2 KiB
      // 64 KiB: stage 1 KiB + PSRAM tail 2 KiB + ~61 KiB flash .tail
      std::string doc(65536, 'x');
      q.write(0, (const uint8_t*)doc.data(), doc.size());
      size_t withTail = q.freeBytes();
      CHECK(withTail < empty,
            "okt: the OPEN flash tail IS counted (the 2.6.19 lie)");
      CHECK(empty - withTail <= 64 * 1024,
            "okt: the open tail counts once, ~its own size");
      CHECK(q.freeBytes() == empty - (empty - withTail),
            "okt: accounting is stable between calls (no double count)");
      q.endJob(0, false);
      // after the rename the accounting must be IDENTICAL (rename moves
      // nothing): free-bytes unchanged by finalize
      CHECK(q.freeBytes() == withTail,
            "okt: finalize (rename) does not change free-bytes");
      free(stage);
    }

    // ---------- group 13b: PSRAM stage SELF-TEST (2.5.3) ----------
    // The 2.5.2 raw PSRAM probe read unmapped space and killed the box;
    // the test now goes through the stages the heap really handed out.
    // Two sweeps on purpose: fill ALL stages, then read ALL - only that
    // catches two slots aliasing one buffer (both pass a spot check).

    // -- (a) a healthy stage passes and keeps the spool --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(4096);
      memset(stage, 0, 4096);
      q.testInstallStage(0, stage, 4096);
      CHECK(q.selfTestRamSpool(), "ram-test: a healthy stage passes");
      CHECK(q.ramSpoolHealthy() && q.ramSpoolActive(),
            "ram-test: a pass keeps the RAM spool");
      spool(q, 0, "AFTERTEST", false);
      CHECK(drain(q) == "AFTERTEST",
            "ram-test: the stage still spools after the test");
      free(stage);
    }

    // -- (b) two slots sharing ONE buffer: the test must fail it --
    // 2.6.14 note: on the device lazy grabs make this impossible by
    // construction (each job ps_malloc's its own block), but the sweep
    // must still catch it - it is the detection mechanism for the exact
    // failure mode it exists for: two "different" allocations overlapping
    // (stuck/aliasing PSRAM). The contract "broken memory drops the whole
    // spool, box still prints flash-direct" stays pinned.
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* shared = (uint8_t*)malloc(4096);
      q.testInstallStage(0, shared, 4096);
      q.testInstallStage(1, shared, 4096);
      CHECK(!q.selfTestRamSpool(),
            "ram-test: aliased stages FAIL the pattern test");
      CHECK(!q.ramSpoolActive() && !q.ramSpoolAllowed(),
            "ram-test: a failure drops every stage");
      CHECK(q.ramTestFail()[0] != 0,
            "ram-test: the failure leaves evidence (slot/offset/want/got)");
      // and the queue still prints, flash-direct
      spool(q, 0, "STILLPRINTS", false);
      CHECK(drain(q) == "STILLPRINTS",
            "ram-test: flash-direct spool works after a failed test");
      free(shared);
    }

    // -- (c) a stage holding a LIVE job is left alone --
    lfsGlueFormat();
    {
      PrintQueue q;
      q.begin();
      uint8_t* stage = (uint8_t*)malloc(4096);
      q.testInstallStage(0, stage, 4096);
      spool(q, 0, "LIVEJOB", false);        // receiving into the stage now
      CHECK(q.selfTestRamSpool(),
            "ram-test: a stage holding a job is left alone (passes)");
      CHECK(drain(q) == "LIVEJOB",
            "ram-test: the job in the stage is intact");
      free(stage);
    }
  }

  // ============ group 16: 2.6.23 field report 33 - the spill ORDER
  // INVERSION. After the flash tail opens, tailAlloc() could still
  // succeed on later chunks (device: getFreePsram() fluctuates up
  // mid-receive) - those bytes landed in the PSRAM tail AFTER flash
  // bytes were written, but the reader serves [PSRAM tail][flash tail],
  // so the stream reached the printer INVERTED: the decoder read garbage
  // as a page header ("line too wide" at the 81% join, distorted bottom
  // of the last printed sheet). The latch: once tailFile_ exists, every
  // chunk goes to flash - order is physical write order.
  {
    lfsGlueFormat();
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(1024);
    q.testInstallStage(0, stage, 1024);
    CHECK(q.startJob(0), "spill order: startJob");
    q.testCapTail(2048);                    // PSRAM tight: spill early
    std::vector<uint8_t> doc;
    for (int i = 0; i < 20000; i++) doc.push_back((uint8_t)(i & 0xFF));
    size_t fed = 0;
    while (fed < doc.size()) {
      size_t n = 512; if (fed + n > doc.size()) n = doc.size() - fed;
      if (fed == 8192) q.testCapTail(1024 * 1024);  // PSRAM "recovers"
      q.write(0, doc.data() + fed, n); fed += n;
    }
    CHECK(q.endJob(0, false), "spill order: endJob finalizes the hybrid");
    CHECK(q.openNext(), "spill order: engine takes it");
    std::vector<uint8_t> out; uint8_t* p = nullptr; size_t n = 0;
    while ((n = q.readSpan(p, 333)) != 0) {
      out.insert(out.end(), p, p + n); q.consume(n);
    }
    CHECK(out == doc, "spill order: [stage][PSRAM][flash] NOT inverted");
    q.finishCurrent();
    free(stage);
  }

  // ============ group 15: 2.6.22 field report 30 - the resident PWG
  // flavour wipe. endJob() cleared writerIsPwg[] for the NEXT job on the
  // slot, but a RESIDENT job's only flavour carrier was that same array -
  // openNext() read it AFTER the wipe and every resident IPP job printed
  // as "raw passthrough" (the phone's PWG raster went to the printer as
  // raw bytes: tens of blank sheets, Лог_2/3). The durable isPwgJob_[]
  // keeps the flavour until the engine actually takes the job.
  {
    lfsGlueFormat();
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(4096);
    q.testInstallStage(0, stage, 4096);
    CHECK(q.startJob(0), "resident pwg: startJob");
    q.write(0, (const uint8_t*)"RaS2....", 8);
    q.markFormat(0, true);                      // image/pwg-raster
    CHECK(q.endJob(0, false), "resident pwg: endJob keeps the job resident");
    CHECK(q.hasData(), "resident pwg: job waits");
    CHECK(q.openNext(), "resident pwg: engine takes it");
    CHECK(q.currentJobIsPwg(),
          "resident pwg: flavour survives endJob (the 2.6.21 wipe bug)");
    q.finishCurrent();                       // void: the drain contract
    // the flash home never had the bug (.okw extension); a raw resident
    // still classifies raw - the flag is real, not stuck-on
    CHECK(q.startJob(0), "resident raw: startJob");
    q.write(0, (const uint8_t*)"PCL!", 4);
    q.markFormat(0, false);
    CHECK(q.endJob(0, false), "resident raw: endJob");
    CHECK(q.openNext(), "resident raw: engine takes it");
    CHECK(!q.currentJobIsPwg(), "resident raw: flavour stays raw");
    q.finishCurrent();                       // void: the drain contract
    free(stage);
  }

  // ============ group 17: 2.6.24 - the queue removes only what exists.
  // On the device a remove() of a missing path prints an [E] line (the
  // Arduino FS layer opens the file first). The field logs show two of
  // the three misses: Лог_1/Лог_2/Лог_3 (2.6.21-2.6.22) carry two lines
  // per accepted job from startJob() (it removed the names of the job
  // that was only STARTING), and the 2.6.14-2.6.15 logs carry one line
  // per discarded RAM job ("задание отброшено": a staged job never had a
  // .tmp). The third follows from the code: cancelling a plain flash job
  // removed "<id>.okt", which only a hybrid owns. The shim counts the
  // misses; each block also checks that a file that DOES exist is still
  // removed.
  {
    lfsGlueFormat();
    PrintQueue q; q.begin();
    uint8_t* stage = (uint8_t*)malloc(4096);
    q.testInstallStage(0, stage, 4096);
    FSClass::removeMisses = 0;
    // a) RAM jobs through the whole life: accept, finalize, print
    for (int round = 0; round < 3; round++) {
      CHECK(q.startJob(0), "quiet: startJob");
      q.write(0, (const uint8_t*)"RaS2....", 8);
      q.markFormat(0, true);
      CHECK(q.endJob(0, false), "quiet: endJob");
      CHECK(q.openNext(), "quiet: engine takes the job");
      q.finishCurrent();
    }
    CHECK(FSClass::removeMisses == 0,
          "quiet: accept + print of a RAM job removes nothing missing");
    // b) a discarded RAM job (truncated / refused transfer)
    CHECK(q.startJob(0), "quiet: startJob for the job to discard");
    q.write(0, (const uint8_t*)"RaS2", 4);
    CHECK(!q.endJob(0, true), "quiet: endJob(cancel) discards the job");
    CHECK(FSClass::removeMisses == 0,
          "quiet: a discarded RAM job removes nothing missing");
    free(stage);
  }
  {
    // c) flash-direct slots (no PSRAM stage): here the files are real
    lfsGlueFormat();
    PrintQueue q; q.begin();
    FSClass::removeMisses = 0;
    CHECK(q.startJob(0), "quiet flash: startJob");
    q.write(0, (const uint8_t*)"PCL-1", 5);
    CHECK(q.endJob(0, false), "quiet flash: endJob");
    CHECK(q.startJob(0), "quiet flash: startJob for the job to discard");
    q.write(0, (const uint8_t*)"PCL-2", 5);
    CHECK(!q.endJob(0, true), "quiet flash: endJob(cancel) discards the job");
    CHECK(!LittleFS.exists("/q/2.tmp"),
          "quiet flash: the discarded job's .tmp is really removed");
    CHECK(q.startJob(0), "quiet flash: startJob 2");
    q.write(0, (const uint8_t*)"PCL-3", 5);
    CHECK(q.endJob(0, false), "quiet flash: endJob 2");
    CHECK(q.pendingCount() == 2, "quiet flash: two jobs wait");
    CHECK(FSClass::removeMisses == 0,
          "quiet flash: accept + finalize + discard remove nothing missing");
    // d) Cancel-Job on a waiting plain flash job: it has an .ok, no .okt
    CHECK(q.removeJobById(3), "quiet flash: waiting job cancelled by id");
    CHECK(!LittleFS.exists("/q/3.ok"), "quiet flash: the cancelled .ok is really removed");
    CHECK(q.pendingCount() == 1, "quiet flash: one job left");
    CHECK(FSClass::removeMisses == 0,
          "quiet flash: cancelling a plain flash job removes nothing missing");
    CHECK(readJob(q) == "PCL-1", "quiet flash: the surviving job is intact");
  }
  {
    // e) the layout "[.ok head][.okt tail]": the reader still serves it
    // (openNext(): "hybrid: [file head][.okt tail]"), so a cancel must take
    // BOTH files. The receive paths no longer produce it (only a staged
    // slot opens a flash tail, and residentToFlash_() folds a tail into
    // the one .ok), so the two files are made directly here. littlefs
    // lists ".ok" BEFORE ".okt" of the same id: a walk that returns at
    // the head never sees the tail and leaves it orphaned.
    lfsGlueFormat();
    PrintQueue q; q.begin();
    FSClass::removeMisses = 0;
    {
      File h = LittleFS.open("/q/7.ok", "w");
      h.write((const uint8_t*)"PCL-7", 5); h.close();
      File t = LittleFS.open("/q/7.okt", "w");
      t.write((const uint8_t*)"TAIL", 4); t.close();
    }
    CHECK(LittleFS.exists("/q/7.ok") && LittleFS.exists("/q/7.okt"),
          "quiet hybrid: head and tail are both on flash");
    CHECK(q.removeJobById(7), "quiet hybrid: cancelled by id");
    CHECK(!LittleFS.exists("/q/7.ok"), "quiet hybrid: the head .ok is really removed");
    CHECK(!LittleFS.exists("/q/7.okt"), "quiet hybrid: the tail .okt is really removed");
    CHECK(FSClass::removeMisses == 0, "quiet hybrid: nothing missing was removed");
    CHECK(!q.removeJobById(7), "quiet hybrid: the same id is gone");
    CHECK(FSClass::removeMisses == 0, "quiet hybrid: an unknown id removes nothing");
  }

  // ============ group 18: 2.6.25 - field report 34 ("ошибка задания").
  // Right after Print-Job the phone asks for its job's state and its
  // spooler showed an error although the job printed; the field log ends
  // on "op=0x0009 -> client-error-not-found". The chain has three links,
  // each checked here against the REAL registry and the REAL request
  // parser (IppRequest.h):
  //  (a) the COMPLETED handleIpp() writes when the data is accepted must
  //      survive endJob() (which marks 3) and the engine (which marks 5) -
  //      both used to overwrite it, so the first poll said "pending";
  //  (b) a job whose data the box refused is ABORTED (7), never completed;
  //  (c) the poll carries job-id as four binary bytes; read as text that
  //      was 0, and job 0 was answered not-found.
  {
    lfsGlueFormat();
    PrintQueue q; q.begin();
    CHECK(!q.anyJobKnown(), "2.6.25: no job is known after boot");
    // (a) flash-direct job, in the order handleIpp() runs: slot, data,
    // answer "completed", endJob(), then the engine's marks
    CHECK(q.startJob(0), "2.6.25: Print-Job takes a slot");
    uint32_t id = q.jobId(0);
    CHECK(id == 1, "2.6.25: it is job 1, as in the field log");
    q.write(0, (const uint8_t*)"PCL-PAGE", 8);
    q.markFormat(0, false);
    q.markJobState(id, 9);
    CHECK(q.endJob(0, false), "2.6.25: endJob finalizes the accepted job");
    CHECK(q.jobStateOf(id) == 9, "2.6.25: endJob() no longer turns completed into pending");
    q.markJobState(id, 5);
    CHECK(q.jobStateOf(id) == 9, "2.6.25: the engine's processing mark cannot reopen it");
    CHECK(q.jobStateOf(id) == 9 && q.anyJobKnown(), "2.6.25: the job stays completed and known");
    // the poll of the log: Get-Job-Attributes, job-id = 1 as four bytes
    ippkit::Parsed poll = ippkit::parse(ippkit::getJobAttrs(id));
    ipp::JobAnswer ans = ipp::answerJobQuery(
        poll.req, id, [&](uint32_t j) { return q.jobStateOf(j); },
        [&]() { return q.anyJobKnown(); });
    CHECK(poll.req.hasTarget && poll.req.target == id,
          "2.6.25: the poll's binary job-id resolves to job 1");
    CHECK(ans.found && ans.state == 9 && !ans.synthesized,
          "2.6.25: the poll is answered completed (9) - not not-found");
    CHECK(q.openNext(), "2.6.25: the engine takes job 1");
    q.finishCurrent();
    // (a) again for a RAM-staged job (the field box spools into PSRAM and
    // endJob() takes the resident branch for it)
    uint8_t* stage = (uint8_t*)malloc(4096);
    q.testInstallStage(0, stage, 4096);
    CHECK(q.startJob(0), "2.6.25: a staged Print-Job takes the slot");
    uint32_t id2 = q.jobId(0);
    q.write(0, (const uint8_t*)"RaS2PAGE", 8);
    q.markFormat(0, true);
    q.markJobState(id2, 9);
    CHECK(q.endJob(0, false), "2.6.25: the staged job is finalized (resident)");
    CHECK(q.jobStateOf(id2) == 9, "2.6.25: a resident job keeps completed through endJob()");
    q.markJobState(id2, 5); q.markJobState(id2, 3);
    CHECK(q.jobStateOf(id2) == 9, "2.6.25: ...and through the engine's marks");
    CHECK(q.openNext(), "2.6.25: the engine takes the staged job");
    q.finishCurrent();
    free(stage);
    // (b) a refused job (truncated transfer): handleIpp() registers 7
    CHECK(q.startJob(1), "2.6.25: a second Print-Job takes a slot");
    uint32_t id3 = q.jobId(1);
    q.write(0, (const uint8_t*)"PCL-CUT", 7);
    q.markJobState(id3, 7);
    CHECK(!q.endJob(1, true), "2.6.25: the refused job is discarded");
    CHECK(q.jobStateOf(id3) == 7, "2.6.25: the refused job reads aborted (7)");
    q.markJobState(id3, 3);
    CHECK(q.jobStateOf(id3) == 7, "2.6.25: nothing turns aborted back into pending");
    CHECK(q.pendingCount() == 0, "2.6.25: the refused job is not in the queue");
    // (b') Cancel-Job of a waiting job: gone from the spool, so it must not
    // stay "pending" in the registry - it reads canceled (8)
    CHECK(q.startJob(0), "2.6.25: a waiting job for Cancel-Job");
    uint32_t id4 = q.jobId(0);
    q.write(0, (const uint8_t*)"PCL-WAIT", 8);
    CHECK(q.endJob(0, false), "2.6.25: it waits in the spool");
    CHECK(q.jobStateOf(id4) == 3, "2.6.25: a waiting job reads pending (3)");
    CHECK(q.removeJobById(id4), "2.6.25: Cancel-Job removes it from the spool");
    q.markJobState(id4, 8);                     // handleIpp() after the cancel
    q.markJobState(id4, 3);
    CHECK(q.jobStateOf(id4) == 8, "2.6.25: the cancelled job reads canceled (8)");
    CHECK(q.pendingCount() == 0, "2.6.25: nothing waits after the cancel");
    // (c) a request without a usable job id (what the old parser produced
    // for every job-id) asks about the last accepted job
    ippkit::Parsed noaddr = ippkit::parse(ippkit::getJobAttrs(0));
    CHECK(!noaddr.req.hasTarget, "2.6.25: job-id 0 is no address");
    ipp::JobAnswer last = ipp::answerJobQuery(
        noaddr.req, id2, [&](uint32_t j) { return q.jobStateOf(j); },
        [&]() { return q.anyJobKnown(); });
    CHECK(last.found && last.id == id2 && last.state == 9,
          "2.6.25: no address -> the last accepted job answers completed");
    // an id the registry never held: completed while the box knows jobs
    ippkit::Parsed other = ippkit::parse(ippkit::getJobAttrs(500));
    ipp::JobAnswer syn = ipp::answerJobQuery(
        other.req, id2, [&](uint32_t j) { return q.jobStateOf(j); },
        [&]() { return q.anyJobKnown(); });
    CHECK(syn.found && syn.synthesized && syn.id == 500 && syn.state == 9,
          "2.6.25: an unknown id is answered completed for that id");
    // ...but not-found when nothing was accepted since boot
    PrintQueue fresh; fresh.begin();
    ipp::JobAnswer none = ipp::answerJobQuery(
        other.req, 0, [&](uint32_t j) { return fresh.jobStateOf(j); },
        [&]() { return fresh.anyJobKnown(); });
    CHECK(!none.found, "2.6.25: empty registry -> the honest not-found stays");
  }

  printf(failures ? "\n%d FAILURES\n" : "\nALL QUEUE TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}

// 2.6.9: PrintQueue::write() logs the spool-full refusal with measured
// numbers (the .ino's logf on the device). Host build link stub.
void logf(const char* fmt, ...) {
  (void)fmt;                                 // quiet on host; numbers are
  va_list ap; va_start(ap, fmt); va_end(ap); // checked via the return path
}