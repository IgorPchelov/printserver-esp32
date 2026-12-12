/* PrintQueue.cpp - see PrintQueue.h. Part of the GPLv3 port of printserver-esp8266. */
#include "PrintQueue.h"
#include "config.h"
#include <stdio.h>                      // 2.5.3: snprintf for ramTestFail_

// logf lives in printserver.ino (the ESP build); the host test harness
// builds PrintQueue.cpp WITHOUT the .ino and needs the prototype. The
// stub Arduino.h in host_syntax provides the same forward declaration.
void logf(const char* fmt, ...);

String PrintQueue::jobPath(uint32_t id, bool finalized) const {
  String p = QUEUE_FILES_PREFIX;
  p += id;
  if (finalized) p += ".ok";
  else p += ".tmp";
  return p;
}

// 2.5.3 PSRAM self-test - see PrintQueue.h. Two sweeps on purpose: FILL
// every stage first, then READ them all back. A spot check per stage cannot
// see two stages aliasing one buffer (both would pass individually); with
// the address-dependent pattern an aliased cell holds the value of whoever
// wrote LAST, and the read-back of the other slot names the offset.
bool PrintQueue::selfTestRamSpool() {
  ramHealthy_ = true;
  ramTestFail_[0] = 0;
  if (!ramSpoolAllowed_ || !stageCap_) return true;   // no budget: nothing to test
  // A job is receiving into a stage right now: touching it would corrupt
  // the transfer. The call site runs this right after begin(), but the
  // contract is checked anyway (a host test pins it).
  for (int s = 0; s < MAX_CONCURRENT_JOBS; s++)
    if (stageBuf_[s] && stageLen_[s]) return true;
  // 2.6.14: WHAT to sweep depends on who owns the memory:
  //  - an INSTALLED stage (host testInstallStage, or a leftover from a
  //    caller that grabbed one before the test) is exactly the memory a
  //    job will use -> pattern IT (the 2.5.3 contract).
  //  - nothing installed (the device at begin()): stages are lazy now,
  //    so probe ONE ps_malloc block of stageCap_ - the identical
  //    allocation startJob() will make - sweep it, free it.
  // The sweep fills the whole region, then reads it all back: only
  // fill-all/read-all catches a wide failure (2.5.3 lesson).
  uint8_t* probe = nullptr;          // device probe (queue-owned)
  uint8_t* region[MAX_CONCURRENT_JOBS] = {nullptr, nullptr, nullptr, nullptr};
  bool anyInstalled = false;
  for (int s = 0; s < MAX_CONCURRENT_JOBS; s++)
    if (stageBuf_[s]) { region[s] = stageBuf_[s]; anyInstalled = true; }
  if (!anyInstalled) {
    probe = (uint8_t*)ps_malloc(stageCap_);
    if (!probe) return true;   // heap refused the probe: startJob's grab fails too, slots run flash-direct; not a pattern failure
    region[0] = probe;
  }
  const uint32_t salt[MAX_CONCURRENT_JOBS] = {0x9E3779B9u, 0x7F4A7C15u, 0x94D049BBu, 0x2545F491u};
  for (int s = 0; s < MAX_CONCURRENT_JOBS; s++) {          // sweep one: fill
    if (!region[s]) continue;
    for (size_t i = 0; i + 4 <= stageCap_; i += 4) {
      const uint32_t addr = (uint32_t)(uintptr_t)(region[s] + i);
      const uint32_t v = 0xA5000000u ^ (uint32_t)(i * 2654435761u) ^ salt[s] ^ (addr * 0x21u);
      memcpy(region[s] + i, &v, 4);
    }
  }
  for (int s = 0; s < MAX_CONCURRENT_JOBS && ramHealthy_; s++) {   // sweep two: verify
    if (!region[s]) continue;
    for (size_t i = 0; i + 4 <= stageCap_ && ramHealthy_; i += 4) {
      const uint32_t addr = (uint32_t)(uintptr_t)(region[s] + i);
      const uint32_t want = 0xA5000000u ^ (uint32_t)(i * 2654435761u) ^ salt[s] ^ (addr * 0x21u);
      uint32_t got = 0;
      memcpy(&got, region[s] + i, 4);
      if (got != want) {
        snprintf(ramTestFail_, sizeof(ramTestFail_), "slot=%d off=0x%08x want=%08x got=%08x",
                 s, (unsigned)i, (unsigned)want, (unsigned)got);
        ramHealthy_ = false;
      }
    }
  }
  if (probe) free(probe);
  if (!ramHealthy_) {
    // This boot must not spool into memory that cannot hold a pattern.
    // Installed buffers: HOST tests own theirs (the test frees them) -
    // the queue nulls its pointers so no job can grab them again. The
    // stage budget dies either way: lazy grabs gate on stageSlots_.
    for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) stageBuf_[i] = nullptr;
    stageCap_ = 0;
    stageSlots_ = 0;
    stageLive_ = 0;
    ramSpoolAllowed_ = false;
  }
  return ramHealthy_;
}

void PrintQueue::begin() {
  // Reboot policy (user request): every power-up starts with an EMPTY queue.
  // A print server is not an archive - a year-old spooled file flushed to a
  // newly attached printer would print mystery garbage. In-flight jobs died
  // with the power cut anyway (only .tmp files could hold a half-transfer,
  // and those are junk by definition), and the IPP/raw handlers only queue
  // while the network is up - a reboot clears exactly the stale leftovers.
  // This replaces the old "survive reboot with ids" contract (its .okw-id
  // fix is kept for nextId bookkeeping: ids still never wrap onto leftover
  // filenames); host test group 3 pins the new contract.
  purgeAll();
  LittleFS.mkdir("/q");
  rescan();
  // 2.5.0/2.5.1: allocate the PSRAM spool stages. ps_malloc = PSRAM-only
  // allocation (fails on boards without PSRAM instead of eating internal
  // RAM). No PSRAM / alloc failed -> stageCap_ stays 0 and the queue
  // degrades to the 2.4.17 flash-direct spool, contract unchanged (host
  // tests run exactly that configuration; the RAM path is exercised
  // through the test hook that installs malloc'd stages).
  // 2.5.1 FALLBACK LADDER: if the full 4 x 1792 KiB does not fit (a PSRAM
  // heap already partly consumed by WiFi/BT buffers), step down to
  // 3, 2 or 1 stage(s) instead of giving up on RAM entirely - one RAM
  // stage still takes the biggest job off the flash path; the slots that
  // got no stage run flash-direct, same as a no-PSRAM box. getPsramSize()
  // returning 0 while psramFound() is true happens on cores where the
  // heap accounting lags - the ladder handles that too (0 stages).
  stageCap_ = 0;
  stageLive_ = 0;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) finalized_[i] = false;
  // 2.5.2 gate: the boot watchtower (printserver.ino bootWatch()) may
  // have flagged this boot - a reboot streak or a failed PSRAM pattern
  // verify. Then skip the ladder entirely: psramFound() stays true but
  // the queue runs flash-direct, the 2.4.17-proven path. The tech
  // header and [q] banner name the reason, so this silence is honest.
  // 2.6.14 (field report 23, THE 2.6.13 CAPACITY REGRESSION): stages are
  // now LAZY. 2.6.13 allocated all 4 x 1792 KiB at begin() - 7 of the
  // 8 MiB PSRAM - leaving under 1 MiB for a big job's tail, which then
  // died at its first 1 MiB growth: every field job stopped at ~2.2 MB
  // ("ОЗУ-хвост переполнен: хвост 524288 Б (+чанк 2048 Б)"). Now begin()
  // only sizes the budget (stage count that FITS while leaving room for
  // a tail) and startJob() grabs a stage for a slot ON DEMAND, freed at
  // endJob - so one big job owns the whole PSRAM (up to ~7.5 MB), while
  // four small jobs still get their 4 stages. The uniform-slot contract
  // of 2.5.0 is retired: slots differ (some have a live stage, some
  // flash-direct), exactly what the capacity math demands.
  // 2.6.19: the same budget now also covers RESIDENT finalized jobs (a
  // printed-later job keeps its stage), so the ladder leaves tail room
  // as before - resident slots are just longer-lived stage holders.
  if (psramFound() && ramSpoolAllowed_) {
    const size_t psTotal = (size_t)ESP.getPsramSize();
    // stage count: leave at least TAIL_GRAN of headroom for the first
    // tail growth - the 2.6.13 bug was taking ALL whole MiBs for stages.
    int slots = 0;
    while (slots < MAX_CONCURRENT_JOBS &&
           (size_t)(slots + 1) * SPOOL_RAM_BYTES + TAIL_GRAN <= psTotal) {
      slots++;
    }
    stageSlots_ = slots;              // budget only; nothing malloc'd yet
    stageCap_ = slots > 0 ? SPOOL_RAM_BYTES : 0;   // per-stage size, as before
  }
}

void PrintQueue::purgeAll() {
  purgedBoot = 0;
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return;
  File f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    f.close();
    if (!n.startsWith("/") ) n = String(QUEUE_FILES_PREFIX) + n;
    bool pwg = n.endsWith(".okw");
    if (n.endsWith(".tmp") || n.endsWith(".ok") || n.endsWith(".tail")
        || n.endsWith(".okt") || pwg) {
      // ids still advance past purged files so a fresh spool can never
      // reuse a name that a cached/stale reference (IPP job-uri quoted to
      // a client before the reboot) might still point at.
      // Suffix cut: ".okw"/".tmp" are 4 chars, ".ok" is 3.
      bool isTail = n.endsWith(".tail") || n.endsWith(".okt");
      uint32_t id = isTail ? 0 : (uint32_t) n.substring(n.lastIndexOf('/') + 1,
                                           n.length() - (pwg || n.endsWith(".tmp") ? 4 : 3)).toInt();
      if (id >= nextId) nextId = id + 1;
      LittleFS.remove(n);
      purgedBoot++;
    }
  }
  dir.close();
}

// 2.6.7: runtime queue purge for the panel's "Очистить очередь" button
// (see /queue-clear in printserver.ino). purgeAll() is the BOOT policy
// (no writers can exist yet); this is the LIVE one: close every open
// .tmp writer first (a JetDirect slot mid-spool would otherwise keep
// writing into a removed file), then reuse the purgeAll() walk, then
// rebuild the counters (pending recount + nextId advance). The caller
// gates it on engState (never during PRINTING/RECEIVING) and tears the
// engine's current job down around it (engineAbort in the .ino).
int PrintQueue::purgeQueue() {
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) { writers[i].close(); writers[i] = File(); }
    writerFailed_[i] = false;
    ramRefused_[i] = false;
    stageLen_[i] = 0;               // any staged bytes die with the job
    finalized_[i] = false;           // 2.6.19: no resident jobs survive a purge
    hybridTail_[i] = 0;             // 2.6.20: hybrid tails are purged files
    releaseStage(i);                // 2.6.14: lazy stages all back to the pool
    // 2.6.13: any PSRAM tail dies with it
    if (tailBuf_[i]) { free(tailBuf_[i]); tailBuf_[i] = nullptr; }
    tailLen_[i] = 0;
    tailCap_[i] = 0;
    // 2.6.15: flash tails are closed and removed with the purge; the
    // shared purgeAll() walk below also removes any .tail that lingered
    // from an interrupted boot (it purges every non-.ok/.okw file).
    if (tailFile_[i]) { tailFile_[i].close(); tailFile_[i] = File(); }
    tailFileBytes_[i] = 0;
    tailFileSpilledAt_[i] = 0;
  }
  // 2.6.19: the ENGINE's current job dies with the purge too (the .ino
  // calls this from the queue-clear flow around engineAbort, which has
  // already stopped the feed; this makes the queue consistent even if a
  // future caller forgets): release the resident home / flash file.
  if (curId) {
    if (resident_) {
      // a resident current job: release its slot home, remove no file
      // (there is none) - but its registry state says it is gone
      closeReader_();
    } else if (reader) {
      // a flash current job: remove its file (+ the .okt tail hybrid,
      // by bookkeeping - no exists() probe, no VFS noise).
      // 2.6.23: close the readers FIRST - littlefs refuses unlinking an
      // open file ("Failed to unlink ... Has open FD" in the field log).
      oktFile_.close(); oktFile_ = File();
      reader.close(); reader = File();
      if (oktId_) LittleFS.remove(String(QUEUE_FILES_PREFIX) + oktId_ + String(".okt"));
      LittleFS.remove(jobPath(curId, true) + (curIsPwg ? "w" : ""));
      closeReader_();
    }
    if (pending > 0) pending--;
    curId = 0;
  }
  int before = pending;
  purgeAll();                        // shared walk: removes files, advances nextId
  rescan();                           // recount .ok/.okw from the directory
  canStore_ = true; canStoreAt_ = 0; // FS changed: verdicts re-walk
  freeBytesCache_ = (size_t)-1;      // cache invalid after mass removal
  return before;
}

void PrintQueue::rescan() {
  pending = 0;
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return;
  File f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    f.close();
    if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
    if (n.endsWith(".ok") || n.endsWith(".okw")) pending++;   // both flavours
  }
  dir.close();
  // 2.6.19: resident jobs are pending too - the directory walk cannot
  // see them. (Boot purge removed everything, so rescan() runs with all
  // finalized_ false here; the recount after purgeQueue() and the runtime
  // pending-- bookkeeping in endJob/finishCurrent keep this honest for
  // the rest of the session.)
  pending += countResident_();
}

bool PrintQueue::canStore() {
  // 2.6.1 (field report 10): cached verdict. usedBytes() is a full
  // littlefs metadata walk; the IPP 0x000B answer quotes this on every
  // Android poll (several per print job), and each walk stalled the
  // printing loop for tens of ms - the spooler's state question itself
  // slowed the print it was asking about. The cache refreshes at most
  // once a second (fresh after endJob/purge boundaries via canStoreAt_=0)
  // and is ALSO invalidated by the writer's own accounting: the cached
  // verdict never lags behind reality by more than one poll cycle.
  uint32_t now = millis();
  if (canStoreAt_ == 0 || (int32_t)(now - canStoreAt_) >= 1000) {
    bool ok = (size_t)LittleFS.totalBytes() - (size_t)LittleFS.usedBytes()
              > QUEUE_FREE_MARGIN;
    canStore_ = ok;
    canStoreAt_ = now;
    return ok;
  }
  return canStore_;
}

// 2.4.11: headroom the writer must leave on the FS. The 2.4.10 field crash
// (backtrace: lfs_alloc -> IntegerDivideByZero inside littlefs, from
// PrintQueue::writeByte via File::write) fired when the spool filled to the
// last block: littlefs's allocator divides by a count that reaches zero on
// a completely full filesystem, and the framework build has no guard.
// QUEUE_FREE_MARGIN (256 KiB) used to be the only brake, checked at
// accept-time and (2.4.11) per finalized job - but writeByte() kept going
// through canStore()'s margin into the last blocks, so a job LARGER than
// the spool still walked the allocator right into the div-by-zero. The
// writer now refuses bytes once free space is under WRITE_HEADROOM, well
// above the crash zone; endJob() discards the truncated job honestly.
// 2.6.9 (field report 18): "спул переполнен" fired at 6.03 MB into an
// 8 MB spool with ~2 MB still free (the Windows 5.7 MB PCL job, log
// line "приято 5.7 МБ" x30 then the refusal). usedBytes() is
// lfs_fs_size()*block_size - a METADATA-block count that does not map
// to "bytes of file data on disk", and on a big single .tmp its growth
// does not track the payload at all. Replace the metadata count with
// FILE-LEVEL accounting: total - (sum of job FILE lengths + every
// open writer's bytes). File storage is what the spool actually
// consumes (a 6 MB .tmp occupies ~6 MB of blocks regardless of how
// many metadata pairs back it), so the headroom verdict now tracks the
// real capacity. The LittleFS div-by-zero zone the headroom guards
// against is a COMPLETELY-full FS - total-minus-files still reaches
// the floor only when the partition really is out of room.
size_t PrintQueue::freeBytes() const {
  // 2.6.20 (field crash, the 12-page PDF): FLASH-ONLY accounting, honest
  // in both directions. The 2.6.19 version subtracted PSRAM-staged bytes
  // from FLASH capacity (an 11.5 MB job looked 6 MB "used" with an empty
  // flash) and never counted the OPEN .tail (the field job carried
  // ~5.5 MB on flash that the guard could not see) - the write path
  // believed it had 2.4 MB more than it had. Now:
  //   used = open .tmp writers' payload
  //        + open .tail / finalized .okt payload (from bookkeeping)
  //        + every other finalized file (the bounded directory walk)
  // RAM homes (stages, PSRAM tails, residents) are NOT flash bytes and do
  // not enter this number at all; the receive-side guard below therefore
  // stops exactly when FLASH is actually full.
  size_t total = (size_t)LittleFS.totalBytes();
  size_t used = 0;
  bool anyOpenWriter = false;
  bool anyTailBooked = false;     // .tail/.okt counted from bookkeeping
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) { used += writerBytes[i]; anyOpenWriter = true; }  // in-flight .tmp payload
    if (tailFile_[i] || hybridTail_[i]) {
      used += tailFileBytes_[i] + hybridTail_[i];
      anyTailBooked = true;
    }
  }
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (dir && dir.isDirectory()) {
    File f;
    while ((f = dir.openNextFile())) {
      String n = f.name();
      // open .tmp (payload in writerBytes_) and .tail/.okt (payload in
      // the bookkeeping above) are skipped in the walk - their flushed
      // file length would double-count (host test field18's lesson).
      if (!f.isDirectory() && !(anyOpenWriter && n.endsWith(".tmp"))
          && !(anyTailBooked && (n.endsWith(".tail") || n.endsWith(".okt"))))
        used += (size_t)f.size();
      f.close();
    }
  }
  dir.close();
  return used > total ? 0 : total - used;
}

bool PrintQueue::startJob(int clientId) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return false;
  // 2.6.19 (host-test catch, the ram-multi group): a slot whose previous
  // job stayed RESIDENT must first WRITE THAT JOB OUT to flash - a new
  // startJob on the same slot overwrites the bookkeeping (writerIds,
  // stageLen), and the resident job's bytes would be lost with it. The
  // write is the same eviction residentToFlash_() performs; flash
  // refusal honestly fails the startJob (the caller retries later -
  // the waiting job is not lost).
  if (stageBuf_[clientId] && finalized_[clientId] && writerIds[clientId]) {
    if (!residentToFlash_(clientId)) return false;
    releaseStage(clientId);
    finalized_[clientId] = false;
  }
  if (writers[clientId]) writers[clientId].close();
  writerIds[clientId] = nextId;
  writerBytes[clientId] = 0;
  isPwgJob_[clientId] = false;             // 2.6.22: fresh job, fresh flavour
  stageLen_[clientId] = 0;                    // 2.5.0: fresh RAM stage
  writerFailed_[clientId] = false;
  ramRefused_[clientId] = false;
  finalized_[clientId] = false;               // 2.6.19: receiving, not finalized
  // 2.6.13: a leftover tail from an aborted previous job on this slot
  // must not leak into the new one (endJob frees it, but a caller that
  // restarts a slot without endJob would have carried the bytes).
  if (tailBuf_[clientId]) { free(tailBuf_[clientId]); tailBuf_[clientId] = nullptr; }
  tailLen_[clientId] = 0;
  tailCap_[clientId] = 0;
  // 2.6.15: a leftover flash tail from an aborted job must not leak
  // either (endJob removes it; this is the belt for a slot restarted
  // without endJob - the same contract the PSRAM tail has above).
  if (tailFile_[clientId]) { tailFile_[clientId].close(); tailFile_[clientId] = File(); }
  // 2.6.24 (re-audit of field report 31's log): NOTHING else is removed
  // here. Until 2.6.23 this spot called remove() for "<nextId>.tmp.tail"
  // and "<nextId>.okt" - names of the job that is only STARTING. They
  // never existed: spool ids only advance, and purgeAll() moves nextId
  // past every id it removes. So both calls always missed, and on the
  // device a miss is an error line ("[E][vfs_api.cpp] remove(): ... does
  // not exists") - two per accepted job in the 2.6.21-2.6.22 field logs
  // (Лог_1/Лог_2/Лог_3: "<id>.tmp.tail" and "<id>.okt").
  // The history of that pair: 2.6.17 guarded it with exists() (the core's
  // exists() OPENS the file and printed its own two lines), 2.6.21 made
  // it unconditional on the theory that a miss happens only after a crash
  // - but the normal accept WAS the miss. Leftovers of a crash are the
  // boot purge's job (purgeAll() removes every spool file and advances
  // nextId). Test: test_queue group 17 counts the misses.
  tailFileBytes_[clientId] = 0;
  tailFileSpilledAt_[clientId] = 0;
  // 2.6.14: LAZY stage. The slot grabs a stage NOW (only when a job is
  // actually starting) out of the stage budget computed at begin(); a
  // failed grab leaves the slot flash-direct (the 2.4.17 path), and the
  // stage returns to the pool at endJob. Consequence for capacity: the
  // PSRAM a small job does not need stays free for another job's tail -
  // the 2.6.13 regression took all 4 stages up front and starved tails.
  // 2.6.19: the budget is shared with RESIDENT jobs (a finalized job that
  // keeps its stage while it waits). A full budget is NOT a failure: the
  // slot runs flash-direct, the 2.4.17 contract.
  if (stageCap_ && !stageBuf_[clientId] && stageLive_ < stageSlots_) {
    stageBuf_[clientId] = (uint8_t*)ps_malloc(stageCap_);
    if (stageBuf_[clientId]) { stageLive_++; stageOwned_[clientId] = true; }
  }
  // RAM spool present: NO flash file is opened on the receive path at all -
  // the whole job lands in PSRAM and reaches flash once, at endJob().
  // No stage (PSRAM absent or pool exhausted): flash-direct writer, exactly
  // the 2.4.17 contract (writer open from the first byte, guards live).
  if (stageBuf_[clientId]) {
    writers[clientId] = File();
  } else {
    writers[clientId] = LittleFS.open(jobPath(nextId, false), "w");
    if (!writers[clientId]) return false;
  }
  // 2.4.17: force the free-space cache to re-measure on the next write() -
  // a fresh job starts from the REAL walk, not a possibly-stale snapshot.
  freeBytesCheckedAt_ = 0;
  nextId++;
  return true;
}

void PrintQueue::markFormat(int clientId, bool pwgRaster) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return;
  writerIsPwg[clientId] = pwgRaster;   // honored at endJob() via file extension
  isPwgJob_[clientId] = pwgRaster;     // 2.6.22: durable copy for resident homes
}

// 2.6.13: grow (or first-allocate) a job's PSRAM tail for one more chunk.
// Growth is by doubling from a 256 KiB floor, so the realloc count for a
// 6 MB job is ~5, not thousands; each realloc on the DEVICE stays inside
// PSRAM (ps_realloc; the block never lived in flash). Refusal (nullptr)
// means the PSRAM heap is exhausted - write() turns that into the honest
// ramRefused_ verdict the IPP/raw callers already answer with.
// TAIL_GRAN gives the allocator useful slack so a job's final size class
// matches its tail; host tests reach the refusal path through the
// testCapTail() runtime knob.
uint8_t* PrintQueue::tailAlloc(uint8_t* cur, size_t len, size_t& cap,
                                const uint8_t* chunk, size_t chunkLen) {
  if (len + chunkLen <= cap) {                  // fits as-is
    memcpy(cur + len, chunk, chunkLen);
    return cur;
  }
  size_t want = cap ? cap * 2 : TAIL_GRAN;      // 256 KiB floor, doubling
  while (want < len + chunkLen) want *= 2;
  // device: refuse growth past the free PSRAM. Tests: testCapTail()
  // installs a tiny ceiling so the refusal path is pinned on the host
  // (a knob here beats an #ifdef: one PrintQueue class, no ODR dance).
  size_t ceiling = tailTestCap_ ? tailTestCap_ : (size_t)ESP.getFreePsram();
  if (want > ceiling) return nullptr;
  uint8_t* grown = (uint8_t*)ps_realloc(cur, want);
  if (!grown) return nullptr;
  cap = want;
  memcpy(grown + len, chunk, chunkLen);
  return grown;
}

void PrintQueue::write(int clientId, const uint8_t* buf, size_t len) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS || !buf || !len) return;
  // ---- 2.5.0 RAM-FIRST RECEIVE ----
  // Field report 3 (log3, ON firmware 2.4.17): a 761 KiB Android job still
  // died as "DENIED (truncated transfer)". Root cause measured host-side
  // against the same vendored littlefs with datasheet erase timings: a
  // 1 MiB spool file costs ~291 block erases = ~8.9 s of pure flash time
  // (~115 KiB/s ceiling); the phone's IPP client tolerates ~10 s of a
  // stalled TCP window, then RSTs -> truncated. 2.4.17's cache removed
  // the per-chunk FS walk but cannot remove physics: erase latency IS the
  // receive path when every chunk hits flash. So the job now lands in a
  // PSRAM stage (memcpy, zero flash) and only moves to LittleFS in
  // endJob(), AFTER the client is answered - erase latency can no longer
  // stall a transfer in progress.
  // 2.6.0 (field report 9): a job that OUTGROWS the stage now SPILLS to
  // flash mid-transfer instead of being refused. The 2.5.0 contract
  // ("RAM или честный отказ") threw away jobs a stock Windows box sends
  // every day: the user's 4.77 MB PDF became a 4.7 MB PCL stream over
  // raw 9100 and died at 1.83 MB with "задание больше ОЗУ-спула" - the
  // 8064 KiB spool slice sat EMPTY while the box refused the job.
  // 2.6.13 (field report 22, THE CRASH OF 2.6.12): the spill target is
  // now PSRAM, NOT FLASH. The 2.6.0-2.6.12 flash spill was the crash
  // generator: endJob() re-sequenced [stage][flash tail] by COPYING
  // through two more scratch files (stage->S, S+tail->tmp2), so a ~6 MB
  // job transiently needed ~3x its size on flash plus littlefs CTZ
  // metadata; the accounting (payload-only) never saw the cliff, and at
  // 5.97 MB the FS hit literal-full inside lfs_alloc's "no more free
  // space" branch - whose address-print does `(start+next) % block_count`
  // and, with the esp_littlefs config struct reading back 0, trapped as
  // IntegerDivideByZero (full backtrace decoded: endJob -> File::write
  // -> fflush -> lfs_file_write -> lfs_ctz_extend -> lfs_alloc). With
  // the tail in PSRAM there is NO mid-receive flash write at all, no
  // re-sequencing dance, no littlefs in the crash path: the job serializes
  // [stage][tail] straight into ONE sequential file at finalize. PSRAM
  // budget: 8 MiB total - stages - WiFi/BT leftovers; the tail allocator
  // (tailAlloc() below) refuses honestly when PSRAM is exhausted, and
  // the IPP/raw callers answer with the real reason.
  if (stageBuf_[clientId]) {
    size_t room = stageCap_ - stageLen_[clientId];
    if (len > room) {
      // fill the stage up to the brim, then hand the REST to the PSRAM
      // tail - the bytes already staged stay in RAM either way.
      if (room) {
        memcpy(stageBuf_[clientId] + stageLen_[clientId], buf, room);
        stageLen_[clientId] += room;
        writerBytes[clientId] += room;
        buf += room; len -= room;
      }
      // 2.6.13: the tail lives in PSRAM and grows by doubling (256 KiB
      // granularity). ps_realloc moves/copies inside PSRAM only - flash
      // is untouched for the whole receive. If PSRAM cannot fit the tail
      // (genuine exhaustion), ramRefused_ latches and endJob() discards;
      // the caller answers "больше ОЗУ+флэш спула" honestly. A no-PSRAM
      // box (stageBuf_ null) never reaches here - it runs flash-direct
      // below, the 2.4.17 contract.
      // 2.6.23 (field report 33, "line too wide" at 81% = the PSRAM->
      // flash-tail join): once ANY byte has spilled to the flash tail,
      // the PSRAM tail is FROZEN - every later chunk goes to flash too.
      // The reader serves [stage][PSRAM tail][flash tail] in that ORDER,
      // so a chunk that lands in PSRAM AFTER flash bytes were written
      // is served BEFORE them: stream inversion. On the device
      // getFreePsram() FLUCTUATES (async buffers freed mid-receive), so
      // tailAlloc() could succeed again after the spill - host proof:
      // ceiling raised mid-job => first divergence exactly at the join
      // => decoder reads garbage as a page header => "line too wide",
      // distorted bottom of the last printed sheet. The spilled latch
      // (tailFileSpilledAt_) is exactly that boundary: set once, checked
      // FIRST from now on - not only when growth fails.
      uint8_t* grown = tailFile_[clientId]
                           ? nullptr
                           : tailAlloc(tailBuf_[clientId], tailLen_[clientId],
                                       tailCap_[clientId], buf, len);
      if (!grown) {
        // 2.6.15 (field report 24, the 12-sheet PDF): PSRAM said no -
        // the job now SPILLS to the flash tail instead of dying. The
        // 8064 KiB spool slice sat empty while the box refused a 6 MB
        // job that 8 MiB PSRAM could not fit after WiFi's share. The
        // flash tail is opened HERE (at the spill point), appended to
        // on every subsequent chunk, and STREAMED back in order at
        // endJob - no re-sequencing copies (the 2.6.12 crash shape),
        // no rotated data (the 2.6.0 bug). One honest line names the
        // transition so a field log reads as a story:
        if (!tailFile_[clientId]) {
          if (!tailFileSpilledAt_[clientId]) {
            tailFileSpilledAt_[clientId] = tailLen_[clientId];
            logf("[q] ОЗУ-хвост переполнен: хвост %u Б (+чанк %u Б) не влез в PSRAM - перелив на флэш-хвост\n",
                 (unsigned)tailLen_[clientId], (unsigned)len);
          }
          tailFile_[clientId] = LittleFS.open(jobPath(writerIds[clientId], false) + String(".tail"), "w");
          if (!tailFile_[clientId]) {
            // flash refused the OPEN (not full yet, but busy/corrupt):
            // honest refusal, same as flash-direct's open failure
            logf("[q] флэш-хвост: не могу открыть файл - задание остановлено\n");
            ramRefused_[clientId] = true;
            return;
          }
          freeBytesCheckedAt_ = 0;   // FS changed: the cache re-walks
        }
        // write the chunk into the flash tail through the SAME guarded
        // accounting as the flash-direct writer (cache, 2x floor,
        // writerFailed latch) - a full flash refuses honestly here too.
        {
          uint32_t now = millis();
          if ((int32_t)(now - freeBytesCheckedAt_) >= 1000
              || freeBytesCache_ == (size_t)-1) {
            freeBytesCache_ = freeBytes();
            freeBytesCheckedAt_ = now;
          }
          if (freeBytesCache_ <= WRITE_HEADROOM * 2) {
            freeBytesCache_ = freeBytes();
            freeBytesCheckedAt_ = now;
          }
          if (freeBytesCache_ <= WRITE_HEADROOM * 2) {
            logf("[q] спул-флэш полон: свободно %u Б (лимит %u) - перелив остановлен, задание больше ОЗУ+флэш спула\n",
                 (unsigned)freeBytesCache_, (unsigned)(WRITE_HEADROOM * 2));
            writerFailed_[clientId] = true;
            return;
          }
          size_t w = tailFile_[clientId].write(buf, len);
          if (w < len) { writerFailed_[clientId] = true; return; }
          writerBytes[clientId] += len;
          tailFileBytes_[clientId] += len;
          if (freeBytesCache_ != (size_t)-1) freeBytesCache_ -= len;
          if (tailFileBytes_[clientId] % (32UL * 1024UL) < len) tailFile_[clientId].flush();
        }
        return;   // flash written mid-transfer - BY DESIGN now (the spill)
      }
      tailBuf_[clientId] = grown;
      tailLen_[clientId] += len;
      writerBytes[clientId] += len;
      return;                                    // flash untouched mid-transfer
    } else {
      if (len) {
        memcpy(stageBuf_[clientId] + stageLen_[clientId], buf, len);
        stageLen_[clientId] += len;
        writerBytes[clientId] += len;
      }
      return;                                    // flash untouched mid-transfer
    }
  }
  // ---- flash-direct / spill path (no PSRAM, or the stage is full) ----
  // 2.4.17 receive-speed fix (field report 2): freeBytes() walks the WHOLE
  // littlefs metadata tree (lfs_fs_size -> lfs_fs_traverse_ - one flash
  // read per metadata pair, ~2000 pairs on the 8 MB slice). One walk per
  // 1 KB IPP chunk / per 512 B raw chunk made the spool path the slowest
  // thing on the box: multi-megabyte Android jobs stalled for tens of
  // seconds, the phone's IPP client timed out and RST the connection -
  // "[ipp] Print-Job: 1003620 B - DENIED (truncated transfer)" in the
  // field log, on every ~1 MB job. Replace the per-chunk walk with an
  // ACCOUNTING cache: (free bytes at start) - (bytes written) tells the
  // truth as long as nothing else writes concurrently (nothing does:
  // all writers run in loop() context), and the walk is refreshed only
  // once a second / on job boundaries - a full FS is still caught
  // promptly by endJob()/canStore() at the next second tick.
  {
    uint32_t now = millis();
    if ((int32_t)(now - freeBytesCheckedAt_) >= 1000
        || freeBytesCache_ == (size_t)-1) {          // first use / stale
      freeBytesCache_ = freeBytes();
      freeBytesCheckedAt_ = now;
    }
    if (freeBytesCache_ <= WRITE_HEADROOM * 2) {
      // 2.6.11 (field report 20, THE CRASH): the write floor now sits at
      // 2x WRITE_HEADROOM, not 1x. The 2.6.10 field log shows the box
      // CRASHED (IntegerDivideByZero, littlefs lfs_alloc - the exact
      // 2.4.10 signature) mid-spill at 5.87 MB with NO refusal line
      // printed: the walk reported free just above the 32 KiB floor,
      // the chunk went through, and littlefs's own metadata overcommit
      // (CTZ pairs the accounting cache never counts) had the FS at its
      // literal last block - the allocator's lookahead math divides by
      // the remaining block count and dies. A 512 B chunk needs free >
      // HEADROOM + chunk + metadata-pairs; the 64 KiB floor guarantees
      // that for every chunk size we write (2 KiB max) with an order of
      // magnitude of safety. The refusal floor and the re-walk zone now
      // share the same 2x boundary - simpler to reason about, and the
      // lost 32 KiB of a 8 MiB spool is 0.4% capacity.
      freeBytesCache_ = freeBytes();
      freeBytesCheckedAt_ = now;
    }
    if (freeBytesCache_ <= WRITE_HEADROOM * 2) {
      // honestly full (cache floor): refuse the chunk, latch the failure.
      // No writerBytes term here - the cache is ALREADY decremented by
      // every stored byte above, so adding the slot's written count back
      // would double-count and let the writer run past the headroom.
      // 2.6.9 (field report 18): the refusal now NAMES the numbers the
      // accounting saw (free-by-walk, total, this writer's bytes) so a
      // field log tells at a glance whether the floor verdict was real
      // or the accounting lied - the 2.6.8 field log showed a refusal
      // at 6.03 MB into an 8 MB spool with no way to see why.
      logf("[q] спул-флэш полон: свободно %u Б (лимит %u), записано заданием %u Б - запись остановлена\n",
           (unsigned)freeBytesCache_, (unsigned)(WRITE_HEADROOM * 2),
           (unsigned)writerBytes[clientId]);
      writerFailed_[clientId] = true;
      return;
    }
  }
  size_t w = writers[clientId].write(buf, len);
  if (w < len) writerFailed_[clientId] = true;   // truncated write: flash full

  writerBytes[clientId] += w;
  // 2.4.17: keep the cache honest - every stored byte is one flash byte less
  // (littlefs may overcommit metadata, but the REAL walk runs at least once
  // a second and at endJob, so drift is bounded and always corrected).
  if (freeBytesCache_ != (size_t)-1) freeBytesCache_ -= w;
  // 2.4.17: flush every 32 KB instead of every 4 KB: each flush() syncs the
  // littlefs metadata chain (a multi-block flash write with an erase wait),
  // and at 4 KB cadence those syncs were the SECOND stall source in the
  // receive path. 32 KB bounds a power-cut loss to a page or two of raster
  // while cutting the sync count 8x. (2.6.0: applies to spill writes the
  // same way - the flush threshold is global per slot, not per home.)
  if (writerBytes[clientId] % (32UL * 1024UL) < len) writers[clientId].flush();
}

// 2.6.19: serialize one slot's RAM bytes [stage][PSRAM tail] (and stream
// its flash tail in at the right place) into the finalized .tmp file, then
// rename to .ok/.okw. Returns false when flash refused mid-write (caller
// treats it as "cannot live on flash" - the job keeps its RAM home when it
// has one, or is discarded when it does not).
bool PrintQueue::residentToFlash_(int slot) {
  uint32_t id = writerIds[slot];
  String tmp = jobPath(id, false);
  // 2.6.20 (field crash, the 12-page PDF): GUARD before the first byte.
  // The 2.6.19 copy wrote blindly - ~11.5 MB into ~2.4 MB free walked
  // littlefs into lfs_alloc's IntegerDivideByZero (the box died at
  // finalize, exactly like 2.4.10/2.6.12). The honest refusal keeps the
  // job's RAM home (the caller retries or discards, both say why).
  {
    size_t need = stageLen_[slot] + tailLen_[slot] + tailFileBytes_[slot];
    size_t freeb = freeBytes();
    if (need + WRITE_HEADROOM > freeb) {
      logf("[q] финализация на флэш: не хватает места (нужно %u Б, свободно %u Б) - задание остаётся в ОЗУ\n",
           (unsigned)need, (unsigned)freeb);
      return false;
    }
  }
  File f = LittleFS.open(tmp, "w");
  if (!f) return false;
  bool ok = true;
  size_t off = 0;
  while (ok && off < stageLen_[slot]) {
    size_t chunk = stageLen_[slot] - off;
    if (chunk > 4096) chunk = 4096;
    size_t w = f.write(stageBuf_[slot] + off, chunk);
    if (w != chunk) { ok = false; break; }
    off += chunk;
  }
  size_t toff = 0;
  while (ok && toff < tailLen_[slot]) {
    size_t chunk = tailLen_[slot] - toff;
    if (chunk > 4096) chunk = 4096;
    size_t w = f.write(tailBuf_[slot] + toff, chunk);
    if (w != chunk) { ok = false; break; }
    toff += chunk;
  }
  // 2.6.15: close the flash tail BEFORE streaming it back; append its
  // bytes AFTER the PSRAM tail - one .tmp, order [stage][PSRAM][flash],
  // a single sequential finalize write from the flash's viewpoint.
  if (ok && tailFile_[slot]) {
    tailFile_[slot].close();
    File tf = LittleFS.open(jobPath(id, false) + String(".tail"), "r");
    if (!tf) ok = false;
    uint8_t window[512];
    while (ok && tf.available() > 0) {
      size_t n = tf.read(window, sizeof(window));
      if (!n) break;
      size_t w = f.write(window, n);
      if (w != n) { ok = false; break; }
    }
    tf.close();
  }
  f.close();
  if (!ok) {
    LittleFS.remove(tmp);
    return false;
  }
  LittleFS.rename(tmp, jobPath(id, true) + (writerIsPwg[slot] ? "w" : ""));
  // the .tail is consumed either way (finalize streamed it). 2.6.20: no
  // exists() probe - the tailFileBytes_ flag IS the bookkeeping, and
  // exists() on a missing file makes the core's VFS print an error line
  // per miss (the log's "[E] open(): /q/1.tmp.tail does not exist" noise).
  if (tailFileBytes_[slot]) {
    String tailPath = jobPath(id, false) + String(".tail");
    LittleFS.remove(tailPath);
  }
  tailFile_[slot] = File();
  if (tailBuf_[slot]) { free(tailBuf_[slot]); tailBuf_[slot] = nullptr; }
  tailLen_[slot] = 0;
  tailCap_[slot] = 0;
  tailFileBytes_[slot] = 0;
  tailFileSpilledAt_[slot] = 0;
  return true;
}

// 2.6.19: make room for one more resident job. The OLDEST resident is
// written out to flash (it has waited the longest; the newest resident is
// the one the engine will likely take first). Returns true when the
// resident count is (or now is) under the cap.
bool PrintQueue::evictOldestResident_() {
  if (countResident_() < RESIDENT_JOBS) return true;
  int oldest = -1;
  uint32_t oldestId = 0;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    // 2.6.20: HYBRID residents (stage + .okt flash tail) are NOT
    // evictable: the .okt is the job's own tail, the reader walks
    // [stage][PSRAM][.okt] as ONE job - writing the stage out would
    // split the job across three files the plain reader cannot serve.
    // (The resident cap is a soft target: a hybrid holds its slot until
    // it prints - the next section's honest answer is "serialize to
    // flash" when the RAM-only residents cannot be evicted.)
    if (stageBuf_[i] && finalized_[i] && writerIds[i] && !hybridTail_[i] &&
        (oldest < 0 || writerIds[i] < oldestId)) {
      oldest = i; oldestId = writerIds[i];
    }
  }
  if (oldest < 0) {
    // only hybrids hold stages: the cap cannot be met by eviction - say
    // so honestly; the caller finalizes its job to flash instead.
    return false;
  }
  // the engine is READING this resident job right now? then do NOT touch
  // its home - the eviction is refused honestly (the caller finalizes to
  // flash instead; reading continues from the file, nothing is lost).
  if (resident_ && curSlot_ == oldest) return false;
  if (!residentToFlash_(oldest)) return false;   // flash refused: no room made
  releaseStage(oldest);
  finalized_[oldest] = false;
  return true;
}

// Returns true only if the job was finalized into the queue (resident or
// flash). A job whose writes failed anywhere (flash filled mid-transfer,
// RAM spool overflow) is DISCARDED: finalizing it would print half a page
// while telling the client "OK" (IPP handlers use the return value to
// answer honestly with 0x0503 instead).
bool PrintQueue::endJob(int clientId, bool cancel) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return false;
  uint32_t id = writerIds[clientId];
  bool empty = writerBytes[clientId] == 0;
  bool failed = writerFailed_[clientId];
  bool ramOver = ramRefused_[clientId];
  String tmp = jobPath(id, false);
  bool finalized = false;
  if (cancel || empty || failed || ramOver) {
    // discard: the RAM stage is dropped (a staged job never touched flash);
    // a flash-direct job removes its .tmp
    if (writers[clientId]) { writers[clientId].close(); writers[clientId] = File(); }
    // 2.6.24: only a flash-direct slot owns a .tmp - startJob() opens it
    // exactly when the slot got no stage. A staged job has none, so the
    // unconditional remove() below missed and printed a VFS error line on
    // every discarded or refused RAM job (truncated transfers included).
    if (!stageBuf_[clientId]) LittleFS.remove(tmp);
    stageLen_[clientId] = 0;
    finalized_[clientId] = false;
    // 2.6.13: a PSRAM-tailed job releases its tail with the discard.
    if (tailBuf_[clientId]) { free(tailBuf_[clientId]); tailBuf_[clientId] = nullptr; }
    tailLen_[clientId] = 0;
    tailCap_[clientId] = 0;
    // 2.6.15: the flash tail dies with the discard (close BEFORE remove -
    // littlefs refuses removing an open file).
    if (tailFile_[clientId]) {
      tailFile_[clientId].close(); tailFile_[clientId] = File();
      LittleFS.remove(jobPath(id, false) + String(".tail"));
    }
    tailFileBytes_[clientId] = 0;
    tailFileSpilledAt_[clientId] = 0;
    releaseStage(clientId);      // 2.6.14: lazy stage back to the pool
  } else if (stageBuf_[clientId] && !tailFile_[clientId]) {
    // 2.6.19: a pure-PSRAM job (stage [+ PSRAM tail]) may stay RESIDENT:
    // its home is the stage it already holds, no flash write at all. The
    // slot stays occupied (stageLive_ unchanged) until the job is printed,
    // evicted (a newer job needs the PSRAM more), or dropped. Resident
    // capacity is bounded (RESIDENT_JOBS) so a long printing queue cannot
    // starve the receive path; a job that cannot stay resident serializes
    // to flash through the same single-pass write as 2.6.18.
    bool stayResident =
        countResident_() < RESIDENT_JOBS || evictOldestResident_();
    if (stayResident) {
      // the .tmp the flash-direct path would have opened was never
      // created; the "file" for this job is its stage bookkeeping.
      writers[clientId] = File();          // never was open on this path
      finalized_[clientId] = true;
      pending++;
      finalized = true;
      markJobState(id, 3);   // pending: waiting for the print engine
    } else {
      // cannot stay resident (eviction refused AND the cap is reached, or
      // flash refused the eviction write): serialize to flash exactly
      // like 2.6.18 - one sequential pass, [stage][tail] in order.
      if (residentToFlash_(clientId)) {
        pending++;
        finalized = true;
        markJobState(id, 3);
        stageLen_[clientId] = 0;
        releaseStage(clientId);
      } else {
        // flash refused the finalize write: honest discard, no half page
        stageLen_[clientId] = 0;
        releaseStage(clientId);
      }
    }
  } else if (writers[clientId]) {
    // flash-direct job (no PSRAM): the .tmp writer already holds every
    // byte. (2.6.13: the SPILLED case no longer exists - spill tails
    // live in PSRAM and take the resident branch above, or a spilled-
    // to-FLASH job lands here with its .tmp + .tail to re-serialize.)
    // 2.6.1 fix (host-test catch): close the .tmp writer BEFORE the
    // rename - littlefs (and the host shim verbatim) refuses renaming
    // an OPEN file, so rename-then-close left the job invisible to
    // openNext() (pending=1, no .ok file) - the flash-direct path
    // regressed.
    if (tailFile_[clientId]) {
      // 2.6.20 (same field crash): flash-direct + open flash tail - NO
      // append copy (re-writing the whole .tail into the .tmp is exactly
      // the crash shape). Close the .tail, rename to <id>.okt: the
      // reader serves [.ok head][.okt tail] spans, zero extra writes.
      tailFile_[clientId].close();
      tailFile_[clientId] = File();
      LittleFS.rename(jobPath(id, false) + String(".tail"),
                     String(QUEUE_FILES_PREFIX) + id + String(".okt"));
      hybridTail_[clientId] = tailFileBytes_[clientId];
      tailFileBytes_[clientId] = 0;
      tailFileSpilledAt_[clientId] = 0;
    }
    if (tailBuf_[clientId]) {
      // flash-direct + PSRAM tail: RAM bytes must reach flash ONCE,
      // appended to the open .tmp (the only payload write of finalize,
      // bounded by the PSRAM tail's own size - never the whole job).
      size_t toff = 0;
      while (toff < tailLen_[clientId]) {
        size_t chunk = tailLen_[clientId] - toff;
        if (chunk > 4096) chunk = 4096;
        size_t w = writers[clientId].write(tailBuf_[clientId] + toff, chunk);
        if (w != chunk) {
          // flash refused mid-append: honest discard, no half page
          writers[clientId].close(); writers[clientId] = File();
          LittleFS.remove(tmp);
          free(tailBuf_[clientId]); tailBuf_[clientId] = nullptr;
          tailLen_[clientId] = 0; tailCap_[clientId] = 0;
          releaseStage(clientId);
          canStoreAt_ = 0;
          return false;
        }
        toff += chunk;
      }
      free(tailBuf_[clientId]);
      tailBuf_[clientId] = nullptr;
      tailLen_[clientId] = 0;
      tailCap_[clientId] = 0;
    }
    writers[clientId].close(); writers[clientId] = File();
    LittleFS.rename(tmp, jobPath(id, true) + (writerIsPwg[clientId] ? "w" : ""));
    pending++;
    finalized = true;
    markJobState(id, 3);   // pending: waiting for the print engine
    stageLen_[clientId] = 0;             // stage free for the next job
    releaseStage(clientId);              // 2.6.14: flash-direct slot had no stage; no-op keeps the contract one-liner
  } else if (stageBuf_[clientId] && tailFile_[clientId]) {
    // 2.6.20 (field crash fix, the 12-page 11.5 MB PDF): the hybrid
    // [stage][PSRAM tail][flash tail] NO LONGER re-serializes into a
    // .tmp. The 2.6.19 copy was a SECOND full flash write of the whole
    // job with no free-space guard - with ~2.4 MB free the box died at
    // finalize inside lfs_alloc (IntegerDivideByZero, reboot, job lost;
    // the boot purge then removed the leftover .tail too). The .tail
    // already IS the bytes: close it and RENAME to <id>.okt - zero
    // payload writes, one metadata rename. The job keeps its stage slot
    // (prints through readSpan's three segments); hybridTail_ holds the
    // flash-tail size for the reader and the cleanup paths.
    writers[clientId] = File();          // (never open on this path)
    tailFile_[clientId].close();
    tailFile_[clientId] = File();
    LittleFS.rename(jobPath(id, false) + String(".tail"),
                    String(QUEUE_FILES_PREFIX) + id + String(".okt"));
    hybridTail_[clientId] = tailFileBytes_[clientId];
    tailFileBytes_[clientId] = 0;
    tailFileSpilledAt_[clientId] = 0;
    finalized_[clientId] = true;
    pending++;
    finalized = true;
    markJobState(id, 3);   // pending: waiting for the print engine
  }
  writerIsPwg[clientId] = false;
  writerFailed_[clientId] = false;
  ramRefused_[clientId] = false;
  canStoreAt_ = 0;   // 2.6.1: endJob changed the FS - canStore() re-walks
  return finalized;
}

// 2.6.19 residentToFlashAppend_ (re-serialize a spilled job into
// its open .tmp) - REMOVED in 2.6.20: that re-write was exactly the
// field crash shape (a second full flash copy at finalize). The
// flash-direct+spill branch now renames the .tail to .okt and only
// appends the PSRAM tail's own bytes.


// ---- job-state registry (Get-Job-Attributes; see PrintQueue.h) ----
// 2.6.25 (field report 34): a TERMINAL state (7 aborted / 9 completed) is
// final. handleIpp() marks an accepted IPP job 9 when its data is in the
// spool ("the job is done" from the client's point of view, 2.6.3); the
// endJob() calls below used to overwrite it with 3 and the engine with 5,
// so the next poll said "pending" for a job the phone had been told was
// complete. Job ids never repeat within a boot, so an entry that reads 7
// or 9 belongs to a job that is over for good.
static inline bool jobStateTerminal(uint8_t st) { return st == 7 || st == 8 || st == 9; }

void PrintQueue::markJobState(uint32_t id, uint8_t state) {
  if (!id) return;
  for (uint32_t i = 0; i < JOB_HISTORY; i++)
    if (histIds[i] == id) {
      if (jobStateTerminal(histStates[i]) && !jobStateTerminal(state)) return;   // over
      histStates[i] = state;                                                    // update in place
      return;
    }
  histIds[histNext] = id;          // new entry, oldest slot replaced
  histStates[histNext] = state;
  histNext = (histNext + 1) % JOB_HISTORY;
}

uint8_t PrintQueue::jobStateOf(uint32_t id) const {
  if (!id) return 0;
  for (uint32_t i = 0; i < JOB_HISTORY; i++)
    if (histIds[i] == id) return histStates[i];
  return 0;   // unknown
}

uint32_t PrintQueue::jobId(int clientId) const {
  // 2.5.0: a RAM-staged job has no open flash writer - the id is live
  // while the slot holds the job (stage bytes or open writer).
  // 2.6.19: a RESIDENT finalized job also reports its id (the slot is
  // its home; the IPP Cancel-Job flow may target it).
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return 0;
  if (stageBuf_[clientId] && !writers[clientId]) return writerIds[clientId];  // RAM receiving (incl. spilled) or resident
  if (writers[clientId]) return writerIds[clientId];
  return 0;
}

// ---- 2.6.19: the span READER ----

// openNext(): take the oldest waiting job as the CURRENT job. Resident
// jobs and flash files compete by spool id (the arrival order). A job
// being read is NEVER re-taken by a later openNext() call: while curId
// is live and its bytes are not exhausted, openNext() is a no-op return
// true (the engine polls it in its loop condition; mid-page switching
// was the 2.6.18 structural bug).
bool PrintQueue::openNext() {
  // a current job with unread bytes: keep it (idempotent contract)
  if (curId) {
    if (resident_) {
      if (resOff_ < seg1_ + seg2_ + hybridTail_[curSlot_]) return true;
    } else if (reader && reader.available() > 0) {
      return true;
    }
    // exhausted: finish it right here (the engine may also call
    // finishCurrent() itself; both are safe)
    finishCurrent();
  }
  // find the oldest waiting job - the GLOBAL minimum spool id across BOTH
  // homes (a resident job and a flash job compete by arrival order; taking
  // residents first would print job 3 before jobs 1/2 that were evicted
  // to flash while waiting - the host ram-multi group pins the order).
  // Walk the directory for the lowest flash id, then pick whichever of
  // [lowest resident, lowest flash] is smaller.
  int bestSlot = -1;
  uint32_t bestResident = 0;
  uint32_t bestId = 0;              // lowest flash-home id (directory walk)
  // 2.6.20: a resident candidate includes HYBRID jobs (stage + flash
  // .okt tail) - they hold a stage slot and print through readSpan the
  // same way, so they compete by spool id with everyone else.
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (stageBuf_[i] && finalized_[i] && writerIds[i] &&
        (bestResident == 0 || writerIds[i] < bestResident)) {
      bestSlot = i; bestResident = writerIds[i];
    }
  }
  {
    // 2.6.21: the walk records .okt ids too (the hybrid tails of flash-
    // head jobs) - openNext then matches bestId against the LIST, not
    // an open() probe (a probe on a missing file prints a VFS error
    // line on every pickup: the 2.6.20 field log's noise).
    oktScanCount_ = 0;
    File dir = LittleFS.open(QUEUE_FILES_PREFIX);
    if (dir && dir.isDirectory()) {
      File f;
      while ((f = dir.openNextFile())) {
        String n = f.name();
        f.close();
        if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
        if (n.endsWith(".okt")) {
          uint32_t tid = (uint32_t) n.substring(n.lastIndexOf('/') + 1, n.length() - 4).toInt();
          if (tid && oktScanCount_ < OKT_SCAN_MAX)
            oktScanIds_[oktScanCount_++] = tid;
          continue;
        }
        bool pwg = n.endsWith(".okw");
        if (!pwg && !n.endsWith(".ok")) continue;
        uint32_t id = (uint32_t) n.substring(n.lastIndexOf('/') + 1, n.length() - (pwg ? 4 : 3)).toInt();
        if (id && (bestId == 0 || id < bestId)) { bestId = id; bestIsPwg = pwg; }
      }
      dir.close();
    }
  }
  if (bestSlot >= 0 && (bestId == 0 || bestResident < bestId)) {
    // resident (or hybrid) home: the slot's stage+tails are the job bytes
    curId = bestResident;
    // 2.6.22: writerIsPwg[bestSlot] was already wiped by endJob for the
    // resident home - the durable isPwgJob_[] is the flavour carrier.
    curIsPwg = isPwgJob_[bestSlot];
    resident_ = true;
    curSlot_ = bestSlot;
    resOff_ = 0;
    winLen_ = 0;
    reader = File();
    // 2.6.20: the reader's segment geometry + the .okt tail's id (opened
    // lazily by readSpan; oktId_ non-zero = hybrid current job)
    seg1_ = stageLen_[bestSlot];
    seg2_ = tailLen_[bestSlot];
    oktId_ = hybridTail_[bestSlot] ? bestResident : 0;
    oktFile_ = File();
    return true;
  }
  if (!bestId) return false;
  // flash home
  {
    String p = jobPath(bestId, true) + (bestIsPwg ? "w" : "");
    reader = LittleFS.open(p, "r");
    if (!reader) {
      // Listed but unopenable (littlefs corruption): remove it instead of
      // picking the same lowest id on every openNext() call forever - a
      // hot failed-open loop that starves loop().
      LittleFS.remove(p);
      if (pending > 0) pending--;
      return openNext();           // try the next candidate (bounded: ids are finite)
    }
    curId = bestId;
    curIsPwg = bestIsPwg;
    resident_ = false;
    curSlot_ = -1;
    resOff_ = 0;
    winLen_ = 0;
    // 2.6.20: a flash job MIGHT still be a head+tail pair (.ok finalized
    // from a flash-direct spill: the <id>.okt holds its tail) - the plain
    // reader serves the .ok and the engine continues into the .okt when
    // the head runs out only for hybrid slots; flash-head jobs with an
    // .okt are matched by id here.
    // 2.6.21: the probe open(r) printed a VFS error line on every job
    // pickup of a NON-hybrid file (the 2.6.20 field log). The directory
    // walk that found bestId ALREADY SAW every name - record .okt ids
    // during the walk and probe by that list, zero extra opens.
    oktId_ = 0; oktFile_ = File(); seg1_ = seg2_ = 0;
    for (uint32_t k = 0; k < oktScanCount_; k++) {
      if (oktScanIds_[k] == bestId) {
        oktId_ = bestId;      // hybrid: [file head][.okt tail] reading
        seg1_ = (size_t)reader.size();
        seg2_ = 0;
        break;
      }
    }
    return reader && reader.available() > 0;
  }
}

// readSpan(): a contiguous run of the current job's bytes. Resident:
// a pointer straight into PSRAM (the stage holds the head; a PSRAM tail
// holds the rest - the span ends at the stage boundary, the next span
// serves the tail). Flash: a slice of the read-ahead window (one
// File::read per fill). Returns 0 when the current job is exhausted
// (or no job is current - the engine treats that as "finish it").
size_t PrintQueue::readSpan(uint8_t*& p, size_t want) {
  p = nullptr;
  if (want == 0) return 0;
  if (!curId) return 0;
  if (resident_) {
    // 2.6.20: the hybrid job is three segments - [stage][PSRAM tail]
    // [.okt flash tail]; seg1_/seg2_ hold the geometry of the CURRENT
    // job (set at openNext; the .okt is opened lazily below).
    const size_t seg3 = hybridTail_[curSlot_];
    const size_t jobLen = seg1_ + seg2_ + seg3;
    if (resOff_ >= jobLen) return 0;
    if (resOff_ < seg1_) {                        // stage bytes (PSRAM)
      size_t n = seg1_ - resOff_;
      if (n > want) n = want;
      p = stageBuf_[curSlot_] + resOff_;
      span_ = p; spanLen_ = n;
      return n;
    }
    if (resOff_ < seg1_ + seg2_) {               // PSRAM tail bytes
      size_t toff = resOff_ - seg1_;
      size_t n = seg2_ - toff;
      if (n > want) n = want;
      p = tailBuf_[curSlot_] + toff;
      span_ = p; spanLen_ = n;
      return n;
    }
    // the .okt flash tail: a read-ahead window over the OPEN file. One
    // File::read per window-ful, exactly like the plain flash reader.
    {
      size_t toff = resOff_ - seg1_ - seg2_;
      if (toff >= seg3) return 0;                 // defensive: job ended
      if (!oktFile_) {
        oktFile_ = LittleFS.open(String(QUEUE_FILES_PREFIX) + curId + String(".okt"), "r");
        if (!oktFile_) { span_ = nullptr; spanLen_ = 0; return 0; }
      }
      // refill when the cursor is OUTSIDE the valid window (before it, or
      // at/past its end). The 2.6.20 first cut also required the cursor
      // to be 128 B past the window end - a cursor exactly AT the end
      // (the common case: the previous span consumed the window whole)
      // matched no refill branch and the reader returned EOF forever
      // (host catch: a 64 KiB hybrid stopped at 1152 B every run).
      if (resOff_ < winBase_ || resOff_ >= winBase_ + winLen_) {
        winBase_ = resOff_;
        winLen_ = oktFile_.read(win_, sizeof(win_));
      }
      if (resOff_ >= winBase_ + winLen_) { span_ = nullptr; spanLen_ = 0; return 0; }
      size_t off = resOff_ - winBase_;
      size_t n = winLen_ - off;
      if (n > want) n = want;
      p = win_ + off;
      span_ = p; spanLen_ = n;
      return n;
    }
  }
  // flash home: read-ahead window. One VFS read per window-ful, not one
  // per byte - the 2.6.18 engine paid available()+read()+hasData() per
  // INPUT byte (~28 us each on the host bench; a 3 MB PWG job spent
  // ~84 s in read ceremony alone before the port did any printing).
  if (resOff_ >= winBase_ + winLen_ || resOff_ < winBase_) {
    // (re)fill the window at the current offset
    winBase_ = resOff_;
    winLen_ = reader.read(win_, sizeof(win_));
  }
  if (resOff_ >= winBase_ + winLen_) return 0;   // EOF
  {
    size_t off = resOff_ - winBase_;
    size_t n = winLen_ - off;
    if (n > want) n = want;
    p = win_ + off;
    span_ = p; spanLen_ = n;
    return n;
  }
}

// consume(n): the first n bytes of the last span are spent. Partial
// consumption is the port-backpressure case (the printer took a prefix;
// the engine resumes the remainder on the next step).
void PrintQueue::consume(size_t n) {
  if (n == 0) return;
  if (n > spanLen_) n = spanLen_;
  resOff_ += n;
  spanLen_ -= n;
  span_ = span_ ? span_ + n : nullptr;
}

// pushback() semantics on the span reader: the engine's deferred byte is
// re-armed (pbValid) exactly like 2.4.2 - one byte, the last one READ
// by readByte(). The span API does not need pushback (the engine does
// not consume what the port did not take), but the legacy per-byte
// surface keeps the 2.4.2 contract for the raw path.
int PrintQueue::readByte() {
  if (pbValid) {
    pbValid = false;                    // consuming the pushback slot: the
    pbFresh = true;                     // replayed byte can itself be parked
    return pbByte;                      // again (a busy printer retries the
  }                                     // SAME byte indefinitely)
  uint8_t* p = nullptr;
  size_t n = readSpan(p, 1);
  if (!n) { pbValid = false; pbFresh = false; return -1; }
  pbByte = *p;
  pbFresh = true;
  consume(1);
  return pbByte;
}

void PrintQueue::pushback() {
  // Arm the replay of the byte readByte() returned LAST - but only if that
  // read was a real byte (pbFresh). After EOF (-1) or a drop/reopen there
  // is no fresh byte, and arming a stale one would replay it twice =
  // garbage in the printout. The replayed byte re-arms itself (pbFresh on
  // the replay path) so a printer that stays busy for many loop() passes
  // keeps retrying exactly the same byte, never advancing past it.
  if (pbFresh) pbValid = true;
}

// finishCurrent(): the engine completed the job - release everything the
// job held (a resident slot back to the pool / a flash file removed),
// leave the reader closed. Idempotent.
void PrintQueue::finishCurrent() {
  if (!curId) return;
  uint32_t id = curId;
  bool wasResident = resident_;
  int slot = curSlot_;
  // 2.6.20: a hybrid job's flash tail dies with the job (both homes).
  // The removal is by BOOKKEEPING (oktId_) - no exists() probe: the
  // core's VFS prints an error line per miss and the field log fills
  // with "[E] open(): /q/N.okt does not exist" noise (the 2.6.19 log
  // had exactly that for .tail on every accept).
  // 2.6.23 (field log 33): the .okt unlink ran BEFORE oktFile_.close() -
  // littlefs refuses removing an open file ("Failed to unlink ... Has
  // open FD", the orphan tail then survives the boot purge's unknown
  // extension). Close FIRST, then remove: same order every other file
  // in this teardown already uses.
  if (oktFile_) { oktFile_.close(); oktFile_ = File(); }
  if (oktId_) {
    LittleFS.remove(String(QUEUE_FILES_PREFIX) + oktId_ + String(".okt"));
    if (slot >= 0) hybridTail_[slot] = 0;
    oktId_ = 0;
  }
  oktFile_.close();
  oktFile_ = File();
  if (!wasResident && reader) {
    String p = jobPath(id, true) + (curIsPwg ? "w" : "");
    reader.close();
    LittleFS.remove(p);
  }
  closeReader_();
  curId = 0;
  if (pending > 0) pending--;
  // the slot's bookkeeping for a resident job dies with it
  if (wasResident && slot >= 0) {
    // releaseStage() already ran inside closeReader_(); clear the rest
    finalized_[slot] = false;
    writerIds[slot] = 0;
    stageLen_[slot] = 0;
    if (tailBuf_[slot]) { free(tailBuf_[slot]); tailBuf_[slot] = nullptr; }
    tailLen_[slot] = 0;
    tailCap_[slot] = 0;
    hybridTail_[slot] = 0;      // 2.6.20: the .okt died with the job
  }
  canStoreAt_ = 0;   // FS changed (file removed) - canStore() re-walks
  (void)id;
}

void PrintQueue::dropCurrent() {
  // the error-path twin of finishCurrent(): same teardown (the job is
  // GONE either way - printed fully or died), the caller names the reason
  // in its own log line.
  finishCurrent();
}

// Cancel-Job target: remove a WAITING job by its spool id. The job the
// print engine currently feeds is NOT waiting (it is mid-page on LPT) -
// cancelling that one is refused; the caller answers client-error-not-
// -found so the UI does not believe a running print was cancelled.
bool PrintQueue::removeJobById(uint32_t id) {
  if (!id) return false;
  if (curId == id && (resident_ ? resOff_ < stageLen_[curSlot_] + tailLen_[curSlot_]
                                : (reader && reader.available() > 0))) {
    return false;  // mid-print
  }
  // a resident waiting job with this id?
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (stageBuf_[i] && finalized_[i] && writerIds[i] == id) {
      if (resident_ && curSlot_ == i) return false;   // (guarded above)
      // 2.6.20: a hybrid's flash tail dies with the job (by bookkeeping)
      if (hybridTail_[i]) {
        LittleFS.remove(String(QUEUE_FILES_PREFIX) + id + String(".okt"));
        hybridTail_[i] = 0;
      }
      releaseStage(i);
      finalized_[i] = false;
      writerIds[i] = 0;
      if (tailBuf_[i]) { free(tailBuf_[i]); tailBuf_[i] = nullptr; }
      tailLen_[i] = 0; tailCap_[i] = 0;
      if (pending > 0) pending--;
      return true;
    }
  }
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return false;
  // 2.6.24: the walk only LOOKS; the removals come after it. The reader
  // still serves the layout "[.ok head][.okt tail]" (openNext), so a
  // cancel has to take both files of the job - and littlefs lists them by
  // name, ".ok" before ".okt". Returning at the ".ok" means the tail is
  // not seen yet; removing "<id>.okt" blind instead (2.6.20-2.6.23) made
  // every Cancel-Job of a plain flash job print a VFS error line on the
  // miss. So: collect both names, then remove what exists.
  String headName;      // the job's ".ok" / ".okw", if its head is on flash
  bool hasOkt = false;  // a flash-head hybrid's tail
  File f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    f.close();
    if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
    bool pwg = n.endsWith(".okw"), tail = n.endsWith(".okt");
    if (!pwg && !tail && !n.endsWith(".ok")) continue;
    uint32_t fid = (uint32_t) n.substring(n.lastIndexOf('/') + 1,
                                           n.length() - (pwg || tail ? 4 : 3)).toInt();
    if (fid != id) continue;
    if (tail) hasOkt = true; else headName = n;
  }
  dir.close();
  if (headName.length() == 0) return false;
  // the reader may sit on this very file with available()==0 (exhausted
  // but not yet finished): finishCurrent() would release it anyway;
  // removing here while the reader is still open is fine (close first)
  if (reader && curId == id) closeReader_();
  LittleFS.remove(headName);
  // 2.6.20: a flash-head hybrid's tail dies with it (the .okt of the
  // SAME id; a resident hybrid was handled above by the slot flag)
  if (hasOkt) LittleFS.remove(String(QUEUE_FILES_PREFIX) + id + String(".okt"));
  if (pending > 0) pending--;
  return true;
}

size_t PrintQueue::usedBytes() const {
  return (size_t)LittleFS.usedBytes();
}

size_t PrintQueue::payloadBytes() const {
  // Spool PAYLOAD: the bytes of queued jobs, wherever they live.
  //  1. OPEN .tmp writers - bytes that arrived but are still in the FS
  //     write buffer / not flushed to a readable file yet. Summing
  //     writerBytes[] for every open writer is walk-free and immediate.
  //  2. RESIDENT finalized jobs - their stage+tail bytes, straight from
  //     the bookkeeping (the flash walk cannot see them).
  //  3. finalized .ok/.okw files - read by a directory walk (a handful of
  //     files, at most one walk per panel render).
  // The 2.4.7 version only did the walk: a Windows socket job mid-receive
  // showed payload 0 while its bytes sat in the write buffer (2.4.8 field
  // log: badge 484 Б but the flash number frozen at the empty floor) - the
  // user watched a number that would not move while data kept arriving.
  // littlefs rounds file storage up to whole 4 KiB blocks, but f.size()
  // reports the FILE length - the payload actually queued, which is the
  // honest thing to show. Open writers are counted from writerBytes, NOT
  // from a walk of a file that is still growing.
  // 2.6.17: the FLASH tail is spooled payload too. Report 24's log froze
  // "спул=6029290 Б" for six seconds while 2.1 MB kept pouring into the
  // flash tail - the counter lied by exactly tailFileBytes_. Badge and
  // [dbg] now track the whole job wherever its bytes live.
  // 2.6.19: the walk runs ONLY when no RAM bookkeeping exists (idle box)
  // - with any writer/resident job the RAM sums are complete and exact.
  size_t sum = 0;
  bool anyRam = false;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) { sum += writerBytes[i]; anyRam = true; }        // in-flight .tmp writer
    else if (stageBuf_[i]) {
      sum += stageLen_[i] + tailLen_[i];                            // stage + PSRAM tail (receiving OR resident)
      anyRam = true;
    }
    if (tailFileBytes_[i]) { sum += tailFileBytes_[i]; anyRam = true; }
  }
  if (anyRam) return sum;
  // fast path: no open writers and no residents - only finalized flash
  // jobs can add payload
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return 0;
  File f;
  while ((f = dir.openNextFile())) {
    bool isJob = !f.isDirectory();
    if (isJob) sum += (size_t)f.size();
    f.close();
  }
  dir.close();
  return sum;
}

size_t PrintQueue::currentJobSize() const {
  // 2.6.19: resident jobs have no file - the size is the bookkeeping sum.
  // 2.6.20: a hybrid resident adds its .okt flash tail; a flash-head job
  // with an .okt (flash-direct spill) adds the tail to the .ok size.
  if (curId && resident_ && curSlot_ >= 0)
    return seg1_ + seg2_ + hybridTail_[curSlot_];
  if (curId && !resident_ && oktId_ == curId && reader)
    return (size_t)reader.size() + hybridTail_[curSlot_];
  return reader ? (size_t)reader.size() : 0;
}

int PrintQueue::residentCount() const {
  return countResident_();
}

// 2.6.18 hasData() - now a pure REPORT (the 2.6.18 version ALSO advanced
// the reader to the next job when the current one ran out of bytes: the
// while-loop condition of the old engine moved jobs mid-page and the
// previous job's epilogue died undrained; openNext() is the explicit
// switch now).
bool PrintQueue::hasData() {
  if (curId) {
    if (resident_) {
      // 2.6.20: the hybrid job's length includes its .okt flash tail
      const size_t jobLen = seg1_ + seg2_ + hybridTail_[curSlot_];
      return resOff_ < jobLen;
    }
    if (reader && reader.available() > 0) return true;
    // current flash job exhausted: it is finished, not switched
    return false;
  }
  // no current job: something waiting?
  if (countResident_() > 0) return true;
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return false;
  bool any = false;
  File f;
  while ((f = dir.openNextFile()) && !any) {
    String n = f.name();
    f.close();
    if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
    if (n.endsWith(".ok") || n.endsWith(".okw")) any = true;
  }
  dir.close();
  return any;
}
