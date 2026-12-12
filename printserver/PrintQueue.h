/*
 * PrintQueue.h - spooling of print jobs with sequential job ids.
 *
 * Fixes vs original printserver-esp8266:
 *  - original used `byte head/tail` counters and file names without a
 *    directory; after 255 jobs the counter wrapped and old files were
 *    mistaken for new ones (jobs re-printed or lost). Here: monotonically
 *    increasing 32-bit id + /q/ dir + cleanup of stale files at boot.
 *  - original stored head/tail in files keyed by printer id and trusted
 *    SPIFFS free space counters; here we re-scan the directory at boot.
 *  - multi-file streams (one open File per client) kept, but with flush
 *    every 4 KB so a power cut loses at most the current job.
 *
 * 2.5.0: RAM-FIRST SPOOL. The receive path never waits on flash at
 * all - every job lands in a PSRAM buffer at memcpy speed and moved to
 * LittleFS at endJob() (one sequential file write, off the receive
 * path). This is the fix for the field ceiling: writing littlefs
 * mid-transfer costs ~291 block erases per MiB = ~8.9 s of pure erase
 * time, a ~115 KiB/s cap that killed every ~1 MiB Android job as
 * "truncated transfer" while the phone's IPP client gave up on the
 * stalled TCP window.
 *
 * 2.6.19: RESIDENT JOBS. Up to 2.6.18 endJob() copied the whole job
 * from the PSRAM stage to a flash file - the ONLY reason the reader
 * could stay a plain file reader. Now a finalized job can stay RESIDENT
 * (its stage+PSRAM tail are the whole home: zero flash writes at
 * finalize, zero flash reads while it prints, the reader serves SPANS
 * straight from PSRAM). Flash remains the home for the jobs that no
 * longer fit PSRAM (spill + evict-on-pressure), and the reader gives
 * both homes one API: readSpan() hands out a contiguous run of the
 * CURRENT job - for a resident job a direct pointer into PSRAM, for a
 * flash job a small read-ahead window. The engine consumes the run with
 * consume(n) instead of per-byte available()/read() VFS calls (the
 * 2.6.18 cost: three VFS calls per input byte, ~28 us/byte measured in
 * the host bench - a 3 MB PWG job paid ~84 s of pure read ceremony).
 * Job selection is made EXPLICIT: openNext() takes the oldest waiting
 * job, hasData() only REPORTS (it never switches jobs by itself any
 * more - the 2.6.18 engine could be moved to the next job mid-page by
 * the while-loop condition, discarding the epilogue of the running job:
 * field-visible as "the last page of the previous job never ejected").
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include <Arduino.h>
#include <LittleFS.h>

#define MAX_CONCURRENT_JOBS 4
// 2.6.13: PSRAM tail growth granularity (first block size, then doubling).
// 256 KiB keeps the first realloc away until the job is really big, and
// the doubling caps a 6 MB job at ~5 reallocations total.
#define TAIL_GRAN (256 * 1024)

// 2.6.19: how many jobs may stay RESIDENT after finalize. The stage slot
// the job received in startJob() stays its home until it is PRINTED
// (read through readSpan from PSRAM), evicted (a new job needs the PSRAM
// more than an old resident needs to stay), or dropped (boot purge /
// cancel / queue clear). With 2 slots resident, a second phone job
// prints while the third receives - the field rhythm.
#define RESIDENT_JOBS 2

// 2.5.1: per-slot RAM spool size. 8 MB octal PSRAM on the N16R8 target.
// 2.6.19: the budget math changed with resident jobs - a job keeps its
// stage while it waits, so the ladder at begin() now reserves room for
// the RECEIVE stages first (up to 4 x 1792 KiB while PSRAM allows) and
// the resident capacity is whatever remains; jobs that do not fit as
// residents finalize to flash exactly like 2.6.18 did.
#define SPOOL_RAM_BYTES (size_t)(1792 * 1024)

class PrintQueue {
public:
  void begin();
  bool startJob(int clientId);               // open a spool file for a new incoming job
  void markFormat(int clientId, bool pwgRaster); // remember doc format for this job
  // Chunked write (2.4.12: the ONLY write path - the per-byte writeByte()
  // ran the freeBytes() guard once per BYTE, a full FS walk each time; the
  // raw receive rate collapsed to ~512 B/2 s in the field).
  void write(int clientId, const uint8_t* buf, size_t len);
  // Finalize or discard. Returns true only if the job was actually stored:
  // cancelled, empty, or write-failed (flash filled mid-transfer) jobs are
  // removed - a truncated file must never print as a half page.
  // 2.6.19: a finalized job with a live stage may now stay RESIDENT (no
  // flash write at all); the return value means "stored" either way.
  bool endJob(int clientId, bool cancel);
  // canStore() walks LittleFS.usedBytes() - a full metadata walk over the
  // 8 MB slice (thousands of flash reads). The IPP Get-Printer-Attributes
  // answer quotes it in printer-is-accepting-jobs, and Android polls that
  // every few seconds while a print runs - 2.6.1 (field report 10, the
  // "заблокировано" spooler streaks): the walk now re-runs at most once
  // per second and serves a cached verdict between; the WRITE path keeps
  // its own accounting cache (freeBytesCache_) and never uses this one.
  bool canStore();                           // flash space available (cached 1/s)
  // 2.4.11: free spool bytes (total - used, clamped). The writer stops at
  // WRITE_HEADROOM above zero so littlefs's allocator is never fed a
  // completely-full FS - on the DEVICE that path crashes inside lfs_alloc
  // with IntegerDivideByZero (field crash 2.4.10, backtrace decoded from
  // the device ELF: File::write -> fwrite -> lfs_file_write ->
  // lfs_ctz_extend -> lfs_alloc, spool 1404/1408 KiB full).
  size_t freeBytes() const;
  // 2.4.11: true once a write on this slot failed (flash full / headroom).
  // The raw pump polls it to stop draining a socket into a dead spooler
  // (see the "спул переполнен" path in printserver.ino).
  bool writerFailed(int clientId) const {
    return clientId < 0 || clientId >= MAX_CONCURRENT_JOBS ? false
                                                           : writerFailed_[clientId];
  }
  // 2.5.0: true when the RAM spool refused this job because it announced
  // (or grew past) the stage capacity - distinct from a flash-full
  // failure so the IPP answer can name the real reason.
  bool ramRefused(int clientId) const {
    return clientId < 0 || clientId >= MAX_CONCURRENT_JOBS ? false
                                                           : ramRefused_[clientId];
  }
  // Spool id of the job being written on this slot (0 = no open writer).
  // The IPP Print-Job response quotes it as the REAL job-id/job-uri - a
  // hardcoded 1 referenced a phantom /job/1 that could collide with a
  // genuinely spooled job #1 later.
  uint32_t jobId(int clientId) const;

  // ---- 2.6.19: the READER CONTRACT (explicit, span-based) ----
  // openNext(): take the OLDEST waiting job (resident or flash) as the
  // current job. Returns false when nothing waits. The call is IDEMPOTENT
  // while a job is being read: openNext() again keeps the current job
  // (a rescan must not switch jobs mid-page; job switching is an explicit
  // finish/drop by the engine). hasData() below only REPORTS.
  bool openNext();
  // True while the current job has unread bytes (or, with no current
  // job, while some job waits). NEVER advances/switches the reader by
  // itself (the 2.6.18 loop condition did exactly that, mid-page).
  bool hasData();
  // A contiguous run of the current job's bytes: for a RESIDENT job a
  // direct pointer into its PSRAM stage/tail (length up to `want`), for a
  // flash job a slice of the read-ahead window filled by ONE file-read.
  // Returns 0 when the job is exhausted (engine then finishes it).
  size_t readSpan(uint8_t*& p, size_t want);
  // Consume the first n bytes of the last readSpan() run (0 <= n <= the
  // returned length). Reading a new span before consuming the old one
  // is legal (the unconsumed remainder is dropped) - the engine only
  // consumes what the port actually took.
  void consume(size_t n);
  // ---- legacy per-byte surface, now BUILT ON the span reader (2.6.19):
  // kept for cancel/pushback semantics and any small caller. The engine
  // itself no longer uses it on the hot path.
  int  readByte();                           // -1 = EOF
  // Un-read the LAST byte readByte() returned (2.4.2): when the LPT write
  // is only deferred (printer busy, not dead), the print engine parks the
  // byte back instead of losing it, and continues in a later loop()
  // pass after the panel was serviced. One slot deep - exactly what a
  // deferred writeByteBudget() needs; a "dequeued and thrown away" byte
  // would reprint garbage.
  void pushback();                           // repeat the last read byte

  // Finish the current job (engine completed it): release its bytes and
  // its home (resident slot or flash file), advance to nothing. 2.6.18's
  // hasData() did this silently inside the loop condition.
  void finishCurrent();
  uint32_t currentJobId()  const { return curId; }
  // File size of the job being read (2.4.9): the denominator of the
  // "напечатано A из Б (N%)" progress. 0 while no reader is open.
  // 2.6.19: works for resident jobs too (stage+tails sum, no file).
  size_t  currentJobSize() const;
  bool currentJobIsPwg()   const { return curIsPwg; }   // true = needs PWG->PCL conversion
  bool currentJobResident() const { return resident_; } // 2.6.19: reading from PSRAM
  void dropCurrent();                         // delete job being read (error path)
  // Cancel-Job support: remove a WAITING job by spool id. Mid-print jobs
  // are refused (LPT has no pause/resume); unknown ids return false.
  bool removeJobById(uint32_t id);
  // Job-state registry for Get-Job-Attributes (2.4.1): Android polls job
  // state right after submitting; "unknown-job" made the notification flip
  // to failed/unresponsive while the job was actually queued. States:
  // 3 = pending (waiting in the spool), 5 = processing (engine feeds it),
  // 9 = completed (printed; kept as history, no file behind it anymore),
  // 7 = aborted (2.6.25: an IPP job whose data the box refused).
  // 2.6.25 (field report 34): 7 / 9 are TERMINAL. endJob() marks every
  // finalized job 3 and the engine 5 - which threw an IPP job the handler
  // had already reported COMPLETED back to pending, so a poll that arrived
  // before the engine picked the job up contradicted the Print-Job answer.
  // markJobState() no longer lets a non-terminal state overwrite a terminal
  // one (job ids never repeat within a boot, so the entry is that job's).
  static const uint32_t JOB_HISTORY = 8;         // remember the last N jobs
  uint8_t jobStateOf(uint32_t id) const;        // 0 = unknown
  void markJobState(uint32_t id, uint8_t state); // registry upkeep
  uint32_t historyJobId(uint32_t i) const {     // 2.6.7: Get-Jobs listing
    return i < JOB_HISTORY ? histIds[i] : 0;    // 0 = empty slot
  }
  // 2.6.25: true once at least one job was registered since boot - the
  // Get-Job-Attributes fallback (IppRequest.h answerJobQuery) is allowed
  // only for an id the box does not remember while it DOES remember jobs.
  bool anyJobKnown() const {
    for (uint32_t i = 0; i < JOB_HISTORY; i++)
      if (histIds[i]) return true;
    return false;
  }
  size_t usedBytes() const;
  // Spool PAYLOAD: the actual bytes of queued jobs (in PSRAM or flash),
  // NOT the filesystem's own metadata floor. The web row used to show
  // LittleFS.usedBytes() - a 16 KiB block-usage floor on an EMPTY box read
  // as "занято 16 КБ" and confused the user. Payload shows 0 when the box
  // is idle - and exactly the bytes waiting in the queue otherwise.
  // (Directory walk on every panel render is fine: the panel re-renders at
  // most every 3 s and /q holds at most a handful of files. 2.6.19: the
  // walk is skipped entirely whenever any job is resident/staged - the
  // RAM bookkeeping already knows the full sum then.)
  size_t payloadBytes() const;
  int pendingCount() const { return pending; }
  // 2.5.2 boot-watchtower gate: setRamSpoolAllowed(false) makes begin()
  // skip the PSRAM ladder even when psramFound() is true - the boot-loop
  // / verify-failed downgrade forces the proven flash-direct path.
  void setRamSpoolAllowed(bool ok) { ramSpoolAllowed_ = ok; }
  bool ramSpoolAllowed() const { return ramSpoolAllowed_; }
  // How many queued jobs (both flavours) the last begin() removed from /q
  // (user-requested reboot policy). Diagnostic: 0 is not worth a log line.
  int purgedAtBoot() const { return purgedBoot; }
  // 2.6.7: LIVE queue purge for the panel's "Очистить очередь" button
  // (public; the boot purgeAll() below stays private to begin()).
  // Closes open .tmp writers, removes every job file and every resident
  // job, recounts pending. The engine's CURRENT job is torn down by the
  // caller (engineAbort) before/after calling this.
  int purgeQueue();
  // 2.5.1 diagnostic: RAM spool installed (PSRAM present and staged).
  bool ramSpoolActive() const { return stageCap_ > 0; }
  size_t ramSpoolBytes() const { return stageCap_; }
  // 2.5.1: how many slots actually got a RAM stage (the boot banner and
  // the log header print it - "ОЗУ-спул: 1792 КБ x N слота"). With full
  // PSRAM it is MAX_CONCURRENT_JOBS; a starved PSRAM heap can hand out
  // fewer, and the rest of the slots then run flash-direct.
  // 2.6.14: slots report the BUDGET (how many jobs may hold a stage at
  // once), not the live count - the banner's "x N слота" describes what
  // jobs can get, and stages are grabbed lazily now.
  // 2.6.19: the budget covers receive stages AND resident jobs - a
  // finalized job keeps the slot it grabbed, so stageSlots_ is the
  // ceiling on (receiving + resident) PSRAM homes at once.
  int   ramSpoolSlots() const { return stageSlots_; }
  // 2.6.19: how many finalized jobs are resident right now (diagnostics
  // + host tests; the boot banner says "x N слота (M живут в ОЗУ)").
  int   residentCount() const;
  // ---- test hook: install a RAM stage as if PSRAM were present ----
  // Host tests cannot ps_malloc real PSRAM; this hands the queue a malloc'd
  // buffer per slot (or nullptr for "no stage on this slot") and the stage
  // capacity, exactly the state a job's startJob() builds on a PSRAM box.
  // The queue never owns these buffers on the host (the test frees them).
  void testInstallStage(int slot, uint8_t* buf, size_t cap) {
    if (slot < 0 || slot >= MAX_CONCURRENT_JOBS) return;
    stageBuf_[slot] = buf;
    stageCap_ = buf ? cap : 0;
    // host tests OWN this buffer (the test frees it): not queue-owned
    stageOwned_[slot] = false;
    if (buf) { stageSlots_ = MAX_CONCURRENT_JOBS; }   // host: the budget mirrors the install
  }
  // 2.6.13: cap the PSRAM tail's growth for the exhaustion test (0 =
  // device mode, ceiling = live getFreePsram()).
  void testCapTail(size_t cap) { tailTestCap_ = cap; }
  // 2.5.3 PSRAM self-test through the heap the core really handed out (the
  // 2.5.2 raw probe read unmapped space and killed the box - see the 2.5.3
  // note in printserver.ino). Writes an address-dependent pattern into
  // EVERY word of every stage, then reads it all back: two stages aliasing
  // one buffer, stuck bits or a missing range fail here. A stage currently
  // holding a job is left alone (a pass is reported - and the test never
  // runs while a job lives in a stage anyway). On failure every stage is
  // freed and dropped; the spool degrades to flash-direct for this boot,
  // with the failing slot/offset/want/got in ramTestFail() for the log.
  bool selfTestRamSpool();
  bool ramSpoolHealthy() const { return ramHealthy_; }
  const char* ramTestFail() const { return ramTestFail_; }
private:
  File writers[MAX_CONCURRENT_JOBS];
  uint32_t writerIds[MAX_CONCURRENT_JOBS] = {0};
  size_t   writerBytes[MAX_CONCURRENT_JOBS] = {0};
  bool     writerIsPwg[MAX_CONCURRENT_JOBS] = {false};
  // 2.6.22 (field report 30, the blank-sheets incident): the RESIDENT
  // job's flavour. endJob() wipes writerIsPwg[] at its end (line for the
  // next job on the slot), but a RESIDENT job's only flavour carrier IS
  // that array - openNext() read it AFTER endJob had already erased it,
  // so every resident IPP job classified "raw passthrough" and the engine
  // fed PWG raster bytes straight into the printer (blank sheets, tens
  // of them - the raster's control bytes never drew a dot). The flash
  // homes never had the bug: the .okw extension carries the flavour on
  // disk. This array is NOT wiped by endJob; only startJob (fresh job)
  // and finishCurrent/dropCurrent (job fully ended) clear it.
  bool     isPwgJob_[MAX_CONCURRENT_JOBS] = {false};
  bool     writerFailed_[MAX_CONCURRENT_JOBS] = {false}; // a write didn't fit
  bool     ramRefused_[MAX_CONCURRENT_JOBS] = {false};  // 2.5.0: > stage capacity
  // ---- the reader (2.6.19: one current job, two possible homes) ----
  File reader;                    // flash home of the current job (closed when resident)
  uint32_t curId = 0;             // spool id of the current job (0 = none)
  bool curIsPwg = false;
  bool bestIsPwg = false;
  bool resident_ = false;          // current job lives in PSRAM (stage+tails)
  int  curSlot_ = -1;              // resident home: the writer slot it came from
  // resident read position: [stage][PSRAM tail] walk
  size_t resOff_ = 0;              // consumed bytes of the resident job
  // flash read-ahead window (2.6.19): one File::read per span, not per byte
  uint8_t win_[128];
  size_t winLen_ = 0;              // bytes in the window
  size_t winBase_ = 0;             // window start = resOff_ when filled
  uint8_t pbByte = 0;        // pushback() slot: byte to re-read when armed
  bool pbValid = false;      // pushback armed (set by pushback, eaten by read)
  bool pbFresh = false;      // last readByte() returned a real byte
  // the span the engine currently holds (readSpan/consume bookkeeping)
  const uint8_t* span_ = nullptr;
  size_t   spanLen_ = 0;
  uint32_t nextId = 1;
  int pending = 0;
  int purgedBoot = 0;        // jobs begin() removed this boot (see purgedAtBoot())
  // 2.5.2: the .ino's boot-watchtower verdict - false = degrade to the
  // flash-direct spool this boot (boot loop or failed PSRAM verify).
  bool ramSpoolAllowed_ = true;
  // 2.4.17 free-space ACCOUNTING cache (see write()): freeBytes() is a
  // full littlefs metadata walk - far too slow to run per received chunk.
  // The cache refreshes at most once a second; write() decrements it by
  // the bytes it stored so the guard stays honest between refreshes.
  size_t   freeBytesCache_ = (size_t)-1;  // -1 = not measured yet
  uint32_t freeBytesCheckedAt_ = 0;
  // ---- 2.5.0 RAM-FIRST SPOOL ----
  // Receive side: stageBuf_[slot] holds the whole in-flight job in PSRAM
  // (memcpy speed, zero flash waits). endJob() either keeps it RESIDENT
  // (2.6.19: the finalized job keeps this stage as its home until it is
  // printed/evicted) or serializes [stage][PSRAM tail][flash tail] into
  // one sequential .tmp file exactly like 2.6.18.
  // nullptr stage = no PSRAM on that slot: flash-direct spool (2.4.17).
  uint8_t* stageBuf_[MAX_CONCURRENT_JOBS] = {nullptr, nullptr, nullptr, nullptr};
  size_t   stageLen_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  size_t   stageCap_ = 0;                   // per-slot stage bytes; 0 = PSRAM off
  // 2.6.14 lazy stages: budget from begin(), grabbed per job in startJob(),
  // returned in endJob()/purgeQueue(). stageSlots_ = how many jobs may hold
  // a stage simultaneously; stageLive_ = how many do right now.
  // 2.6.19: "holding a stage" includes RESIDENT finalized jobs - the slot
  // is not free until the job is printed, evicted or dropped.
  int      stageSlots_ = 0;
  int      stageLive_ = 0;
  // 2.6.14: who owns a slot's stage buffer. startJob()'s lazy grab owns it
  // (releaseStage frees it); a testInstallStage() buffer belongs to the
  // TEST (host tests malloc and free it themselves) and must NOT be
  // freed by the queue - freeing test-owned memory was the host suite's
  // "double free or corruption" after 2.6.14 made releaseStage live.
  bool     stageOwned_[MAX_CONCURRENT_JOBS] = {false, false, false, false};
  // release a slot's stage (the job behind it is gone): frees PSRAM when
  // queue-owned, always clears the bookkeeping
  void     releaseStage(int slot) {
    if (slot < 0 || slot >= MAX_CONCURRENT_JOBS) return;
    if (!stageBuf_[slot]) return;
    if (stageOwned_[slot]) free(stageBuf_[slot]);
    stageBuf_[slot] = nullptr;
    stageOwned_[slot] = false;
    stageLen_[slot] = 0;
    if (stageLive_ > 0) stageLive_--;
  }
  bool     ramHealthy_ = true;              // 2.5.3: stages held the pattern
  char     ramTestFail_[56] = {0};          // 2.5.3: slot/off/want/got evidence
  // ---- 2.6.13 PSRAM TAIL ----
  // A job bigger than the stage keeps its overflow in a PSRAM block that
  // grows by doubling (min 256 KiB), one per slot, freed at finalize/
  // discard. The receive path NEVER writes flash; a finalized RESIDENT
  // job reads its tail back through the same pointer (2.6.19).
  size_t   tailTestCap_ = 0;
  uint8_t* tailBuf_[MAX_CONCURRENT_JOBS] = {nullptr, nullptr, nullptr, nullptr};
  size_t   tailLen_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  size_t   tailCap_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  // ---- 2.6.15 FLASH TAIL ----
  // When the PSRAM tail cannot grow any more, the overflow lands in a
  // flash .tail file OPENED AT THE SPILL POINT and appended to since -
  // never re-sequenced, never copied at finalize. endJob() writes ONE
  // sequential .tmp in order [stage][PSRAM tail][flash tail] by streaming
  // the flash tail back through a 4 KiB window - the same single-finalize-
  // file contract 2.6.13 introduced. Free space is guarded by the SAME
  // accounting cache + 2x WRITE_HEADROOM floor as the flash-direct
  // writer; a full flash refuses the chunk and latches writerFailed_
  // exactly like flash-direct. A job with a flash tail CANNOT stay
  // resident (part of it is on flash) - it finalizes to flash like 2.6.18.
  File     tailFile_[MAX_CONCURRENT_JOBS] = {};   // open flash tail, or closed
  size_t   tailFileBytes_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};   // bytes in it
  size_t   tailFileSpilledAt_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};  // PSRAM-tail bytes when the spill began (log + capacity math)
  // grow the tail for one more chunk; returns the (possibly moved) tail
  // pointer or nullptr when the allocator refused (caller latches the
  // honest refusal). chunk/len are copied in on success.
  uint8_t* tailAlloc(uint8_t* cur, size_t len, size_t& cap,
                     const uint8_t* chunk, size_t chunkLen);
  // 2.6.19: count finalized jobs that still hold their stage (= resident)
  int      countResident_() const {
    int n = 0;
    for (int i = 0; i < MAX_CONCURRENT_JOBS; i++)
      if (stageBuf_[i] && finalized_[i]) n++;
    return n;
  }
  // 2.6.19: a slot's job is FINALIZED (waiting as pending, not receiving).
  // Receiving slots hold stageLen_ bytes but their job is not pending yet;
  // resident slots are finalized AND still own the stage.
  bool     finalized_[MAX_CONCURRENT_JOBS] = {false, false, false, false};
  // 2.6.19: evict the OLDEST resident job (write it to flash, free its
  // stage) when a new endJob wants to go resident but the resident cap
  // (RESIDENT_JOBS) is full. Returns true when room was made (or existed).
  bool     evictOldestResident_();
  // 2.6.19: write one resident job's bytes [stage][PSRAM tail] to its
  // flash file and release the stage (the eviction path; also the
  // finalize fallback when a job cannot stay resident). Returns false
  // only when flash refused the write (job keeps its home - the caller
  // may retry later; nothing is lost).
  bool     residentToFlash_(int slot);
  // 2.6.19: close the current reader WITHOUT removing the job (used when
  // the engine finishes a job: the pending job is spent and its home is
  // released right here, so this doubles as the cleanup).
  void     closeReader_() {
    reader.close();
    reader = File();
    oktFile_.close();               // 2.6.20: the hybrid tail reader
    oktFile_ = File();
    oktId_ = 0;
    seg1_ = seg2_ = 0;
    if (resident_) releaseStage(curSlot_);
    resident_ = false;
    curSlot_ = -1;
    resOff_ = 0;
    winLen_ = 0;
  }
  // ---- 2.6.20: the hybrid job's FLASH TAIL becomes its final home ----
  // The field crash (log 2.6.19, the 12-page 11.5 MB PDF over raw 9100):
  // endJob() re-serialized the whole hybrid [stage][PSRAM][.tail] into a
  // NEW .tmp - a SECOND full flash write (~11.5 MB) with ~2.4 MB free and
  // NO free-space guard, walking littlefs into lfs_alloc's div-by-zero
  // (the same 2.4.10/2.6.12 crash family). The .tail already IS the
  // bytes: finalize now only CLOSES it and renames to <id>.okt - zero
  // payload writes, one rename. The job's print path reads three segments
  // [stage][PSRAM tail][.okt window] through readSpan; the bookkeeping
  // below says which segment a resident/hybrid reader is in.
  // oktId_ != 0: the CURRENT reader's job has a flash tail under
  // /q/<oktId_>.okt (opened lazily by readSpan). Set by openNext().
  mutable uint32_t oktId_ = 0;
  mutable File oktFile_;           // lazy-opened .okt of the current job
  // the 3-segment geometry of the job being read:
  //   [0, seg1_)            = stage bytes (PSRAM)
  //   [seg1_, seg1_+seg2_)  = PSRAM tail bytes
  //   [seg1_+seg2_, +okt)   = the .okt flash tail
  mutable size_t seg1_ = 0;        // stageLen of the reader's slot
  mutable size_t seg2_ = 0;        // PSRAM tailLen of the reader's slot
  // per-slot: the finalized hybrid job kept its flash tail as <id>.okt
  // (tailFileBytes_ folded into hybridTail_). Set at endJob; cleaned by
  // finishCurrent/removeJobById/purgeQueue/begin-purge when the job dies.
  size_t   hybridTail_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  // 2.6.21: .okt ids seen by openNext()'s directory walk (the hybrid
  // tails of flash-head jobs). Replaces the open("r") probe on <id>.okt -
  // a probe on a missing file prints a VFS error line per pickup.
  static const int OKT_SCAN_MAX = 8;
  mutable uint32_t oktScanIds_[OKT_SCAN_MAX] = {0};
  mutable int oktScanCount_ = 0;
  // 2.6.1 canStore() cache (see the comment there): verdict + stamp.
  bool     canStore_ = true;
  uint32_t canStoreAt_ = 0;
  // rolling job-state registry (jobStateOf/markJobState), oldest replaced
  uint32_t histIds[JOB_HISTORY] = {0};
  uint8_t  histStates[JOB_HISTORY] = {0};
  uint32_t histNext = 0;     // ring index
  void rescan();            // rebuild pending count from directory listing
  void purgeAll();          // reboot policy: drop every job from /q
  String jobPath(uint32_t id, bool finalized) const;
};
