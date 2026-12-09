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
 * 2.5.0: RAM-FIRST SPOOL. The receive path no longer waits on flash at
 * all - every job lands in a PSRAM buffer at memcpy speed and moves to
 * LittleFS at endJob() (one sequential file write, off the receive
 * path). This is the fix for the field ceiling: writing littlefs
 * mid-transfer costs ~291 block erases per MiB = ~8.9 s of pure erase
 * time, a ~115 KiB/s cap that killed every ~1 MiB Android job as
 * "truncated transfer" while the phone's IPP client gave up on the
 * stalled TCP window.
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

// 2.5.1: per-slot RAM spool size. 8 MB octal PSRAM on the N16R8 target,
// 4 slots x 1792 KiB = 7 MiB staged concurrently, ~1 MiB left for the
// Arduino PSRAM heap and the PWG->PCL converter. Field log 5 pushed the
// envelope: the phone rendered the same 200 KiB photo into a 1 837 696 B
// PWG raster (A4 300 dpi is a ~1.75 MiB bitmap before any header) - the
// 2.5.0 1536 KiB stage would have REFUSED it honestly ("больше ОЗУ-
// спула") even with PSRAM actually working. 1792 KiB x 4 covers every
// raster seen so far with headroom; a job bigger than the stage is still
// REFUSED up front with "Задание больше ОЗУ-спула" rather than
// half-landing (the IPP client gets an honest server-error it can show,
// the spool never mixes homes for one job). PSRAM absent: stageCap_ = 0
// and the queue degrades to the 2.4.17 flash-direct spool, unchanged.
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
  bool hasData();                            // oldest complete job ready to print
  int  readByte();                           // -1 = EOF
  // Un-read the LAST byte readByte() returned (2.4.2): when the LPT write
  // is only deferred (printer busy, not dead), the print engine parks the
  // byte back instead of losing it, and continues in a later loop()
  // pass after the panel was serviced. One slot deep - exactly what a
  // deferred writeByteBudget() needs; a "dequeued and thrown away" byte
  // would reprint garbage.
  void pushback();                           // repeat the last read byte
  uint32_t currentJobId()  const { return curId; }
  // File size of the job being read (2.4.9): the denominator of the
  // "напечатано A из Б (N%)" progress. 0 while no reader is open.
  size_t  currentJobSize() const;
  bool currentJobIsPwg()   const { return curIsPwg; }   // true = needs PWG->PCL conversion
  void dropCurrent();                         // delete job being read (error path)
  // Cancel-Job support: remove a WAITING job by spool id. Mid-print jobs
  // are refused (LPT has no pause/resume); unknown ids return false.
  bool removeJobById(uint32_t id);
  // Job-state registry for Get-Job-Attributes (2.4.1): Android polls job
  // state right after submitting; "unknown-job" made the notification flip
  // to failed/unresponsive while the job was actually queued. States:
  // 3 = pending (waiting in the spool), 5 = processing (engine feeds it),
  // 9 = completed (printed; kept as history, no file behind it anymore).
  static const uint32_t JOB_HISTORY = 8;         // remember the last N jobs
  uint8_t jobStateOf(uint32_t id) const;        // 0 = unknown
  void markJobState(uint32_t id, uint8_t state); // registry upkeep
  uint32_t historyJobId(uint32_t i) const {     // 2.6.7: Get-Jobs listing
    return i < JOB_HISTORY ? histIds[i] : 0;    // 0 = empty slot
  }
  size_t usedBytes() const;
  // Spool PAYLOAD: the actual bytes of job files in /q (.tmp writers +
  // .ok/.okw finalized), NOT the filesystem's own metadata floor. The web
  // row used to show LittleFS.usedBytes() - a 16 KiB block-usage floor on
  // an EMPTY box read as "занято 16 КБ" and confused the user ("зачем мне
  // что-то высчитывать? логично писать 0"). Payload shows 0 when the box
  // is idle - and exactly the bytes waiting in the queue otherwise.
  // (Directory walk on every panel render is fine: the panel re-renders at
  // most every 3 s and /q holds at most a handful of files.)
  size_t payloadBytes() const;
  int pendingCount() const { return pending; }
  // 2.5.2 boot-watchtower gate: setRamSpoolAllowed(false) makes begin()
  // skip the PSRAM ladder even when psramFound() is true - the boot-loop
  // / verify-failed downgrade forces the proven flash-direct path.
  // Default true; the .ino calls it BEFORE queue.begin() when the
  // flight recorder flagged this boot (see printserver.ino bootWatch()).
  void setRamSpoolAllowed(bool ok) { ramSpoolAllowed_ = ok; }
  bool ramSpoolAllowed() const { return ramSpoolAllowed_; }
  // How many queued jobs (both flavours) the last begin() removed from /q
  // (user-requested reboot policy). Diagnostic: 0 is not worth a log line.
  int purgedAtBoot() const { return purgedBoot; }
  // 2.6.7: LIVE queue purge for the panel's "Очистить очередь" button
  // (public; the boot purgeAll() below stays private to begin()).
  // Closes open .tmp writers, removes every job file, recounts pending.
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
  int   ramSpoolSlots() const { return stageSlots_; }
  // ---- test hook: install a RAM stage as if PSRAM were present ----
  // Host tests cannot ps_malloc real PSRAM; this hands the queue a malloc'd
  // buffer per slot (or nullptr for "no stage on this slot") and the stage
  // capacity, exactly the state a job's startJob() builds on a PSRAM box
  // (2.6.14: lazily - begin() allocates nothing, the test sets the budget
  // and startJob-style installs happen through this hook). The queue
  // never owns these buffers on the host (the test frees them).
  void testInstallStage(int slot, uint8_t* buf, size_t cap) {
    if (slot < 0 || slot >= MAX_CONCURRENT_JOBS) return;
    stageBuf_[slot] = buf;
    stageCap_ = buf ? cap : 0;
    // host tests OWN this buffer (the test frees it): not queue-owned
    stageOwned_[slot] = false;
    if (buf) { stageSlots_ = MAX_CONCURRENT_JOBS; if (!stageLive_) stageLive_++; }   // host: the budget mirrors the install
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
  bool     writerFailed_[MAX_CONCURRENT_JOBS] = {false}; // a write didn't fit
  bool     ramRefused_[MAX_CONCURRENT_JOBS] = {false};  // 2.5.0: > stage capacity
  File reader;
  uint8_t pbByte = 0;        // pushback() slot: byte to re-read when armed
  bool pbValid = false;      // pushback armed (set by pushback, eaten by read)
  bool pbFresh = false;      // last readByte() returned a real byte
  uint32_t curId = 0;
  bool curIsPwg = false;
  bool bestIsPwg = false;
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
  // (memcpy speed, zero flash waits). endJob() flushes the buffer to a
  // .tmp file and renames - one sequential flash write AFTER the client
  // is already answered, so erase latency can never stall the transfer.
  // Read side is UNCHANGED 2.4.17 code: reader/pushback over the finalized
  // file. One home per job, no stage/file mixing, no dual bookkeeping.
  // nullptr stage = no PSRAM on that slot: flash-direct spool (2.4.17).
  uint8_t* stageBuf_[MAX_CONCURRENT_JOBS] = {nullptr, nullptr, nullptr, nullptr};
  size_t   stageLen_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  size_t   stageCap_ = 0;                   // per-slot stage bytes; 0 = PSRAM off
  // 2.6.14 lazy stages: budget from begin(), grabbed per job in startJob(),
  // returned in endJob()/purgeQueue(). stageSlots_ = how many jobs may hold
  // a stage simultaneously; stageLive_ = how many do right now.
  int      stageSlots_ = 0;
  int      stageLive_ = 0;
  // 2.6.14: who owns a slot's stage buffer. startJob()'s lazy grab owns it
  // (releaseStage frees it); a testInstallStage() buffer belongs to the
  // TEST (host tests malloc and free it themselves) and must NOT be
  // freed by the queue - freeing test-owned memory was the host suite's
  // "double free or corruption" after 2.6.14 made releaseStage live.
  bool     stageOwned_[MAX_CONCURRENT_JOBS] = {false, false, false, false};
  // release a slot's lazy stage back to the PSRAM pool (no-op if none)
  void     releaseStage(int clientId) {
    if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return;
    if (!stageBuf_[clientId]) return;
    if (stageOwned_[clientId]) free(stageBuf_[clientId]);
    stageBuf_[clientId] = nullptr;
    stageOwned_[clientId] = false;
    if (stageLive_ > 0) stageLive_--;
  }
  bool     ramHealthy_ = true;              // 2.5.3: stages held the pattern
  char     ramTestFail_[56] = {0};          // 2.5.3: slot/off/want/got evidence
  // ---- 2.6.13 PSRAM TAIL (replaces the 2.6.0 flash spill) ----
  // A job bigger than the stage keeps its overflow in a PSRAM block that
  // grows by doubling (min 256 KiB), one per slot, freed at finalize/
  // discard. The receive path NEVER writes flash; endJob() serializes
  // [stage][tail] into one sequential file. On the device the block is
  // expected to live in PSRAM (ps_realloc); host tests install it through
  // the same tailAlloc() hook with plain realloc so the contract is
  // pinned without PSRAM.
  size_t   tailTestCap_ = 0;
  uint8_t* tailBuf_[MAX_CONCURRENT_JOBS] = {nullptr, nullptr, nullptr, nullptr};
  size_t   tailLen_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  size_t   tailCap_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};
  // ---- 2.6.15 FLASH TAIL (the hybrid's last resort) ----
  // When the PSRAM tail cannot grow any more, the overflow lands in a
  // flash .tail file OPENED AT THE SPILL POINT and appended to since -
  // never re-sequenced, never copied at finalize. endJob() writes ONE
  // sequential .tmp in order [stage][PSRAM tail][flash tail] by
  // streaming the flash tail back through a 4 KiB window - the same
  // single-finalize-file contract 2.6.13 introduced, so the 2.6.12
  // crash shape (three simultaneous copies) cannot return. Free space
  // is guarded by the SAME accounting cache + 2x WRITE_HEADROOM floor
  // as the flash-direct writer; a full flash refuses the chunk and
  // latches writerFailed_ exactly like flash-direct.
  File     tailFile_[MAX_CONCURRENT_JOBS] = {};   // open flash tail, or closed
  size_t   tailFileBytes_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};   // bytes in it
  size_t   tailFileSpilledAt_[MAX_CONCURRENT_JOBS] = {0, 0, 0, 0};  // PSRAM-tail bytes when the spill began (log + capacity math)
  // grow the tail for one more chunk; returns the (possibly moved) tail
  // pointer or nullptr when the allocator refused (caller latches the
  // honest refusal). chunk/len are copied in on success.
  uint8_t* tailAlloc(uint8_t* cur, size_t len, size_t& cap,
                     const uint8_t* chunk, size_t chunkLen);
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
