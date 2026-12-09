/* PrintQueue.cpp - see PrintQueue.h. Part of the GPLv3 port of printserver-esp8266. */
#include "PrintQueue.h"
#include "config.h"
#include <stdio.h>                      // 2.5.3: snprintf for ramTestFail_

// logf lives in printserver.ino (the ESP build); the host test harness
// builds PrintQueue.cpp WITHOUT the .ino and needs the prototype. The
// stub Arduino.h in host_syntax provides the same forward declaration.
// 2.6.9: PrintQueue::write() now logs the spool-full refusal with the
// measured numbers, so this prototype moved here from "hope it compiles".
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
    if (n.endsWith(".tmp") || n.endsWith(".ok") || n.endsWith(".tail") || pwg) {
      // ids still advance past purged files so a fresh spool can never
      // reuse a name that a cached/stale reference (IPP job-uri quoted to
      // a client before the reboot) might still point at.
      // Suffix cut: ".okw"/".tmp" are 4 chars, ".ok" is 3.
      bool isTail = n.endsWith(".tail");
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
// gates it on engState (never during PRINTING/RECEIVING).
int PrintQueue::purgeQueue() {
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) { writers[i].close(); writers[i] = File(); }
    writerFailed_[i] = false;
    ramRefused_[i] = false;
    stageLen_[i] = 0;               // any staged bytes die with the job
    releaseStage(i);                // 2.6.14: lazy stages all back to the pool
    // 2.6.13: any PSRAM tail dies with it (a live-receive tail is
    // impossible here - the panel gates the purge on idle - but a
    // half-discarded one must not leak its PSRAM).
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
// SPLOAT-LEVEL accounting: total - (sum of job FILE lengths + every
// open writer's bytes). File storage is what the spool actually
// consumes (a 6 MB .tmp occupies ~6 MB of blocks regardless of how
// many metadata pairs back it), so the headroom verdict now tracks the
// real capacity. The LittleFS div-by-zero zone the headroom guards
// against is a COMPLETELY-full FS - total-minus-files still reaches
// the floor only when the partition really is out of room.
size_t PrintQueue::freeBytes() const {
  size_t total = (size_t)LittleFS.totalBytes();
  size_t used = 0;
  bool anyOpenWriter = false;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) { used += writerBytes[i]; anyOpenWriter = true; }  // in-flight .tmp payload
    else if (stageBuf_[i]) used += stageLen_[i] + tailLen_[i] + tailFileBytes_[i];  // 2.6.13 stage+tail; 2.6.15 flash tail (lands on flash as part of the finalize file)
  }
  bool anyOpenTail = false;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++)
    if (tailFile_[i]) anyOpenTail = true;
  // finalized job files (the small, bounded directory walk). The .tmp
  // files of OPEN writers are skipped: their payload is already counted
  // from writerBytes[] above, and f.size() of a flushed-but-open .tmp
  // would double it (host test field18 caught exactly that: free hit 0
  // with a single 32-KiB writer on a 64-KiB disk).
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (dir && dir.isDirectory()) {
    File f;
    while ((f = dir.openNextFile())) {
      String n = f.name();
      // open flash tails are counted from tailFileBytes_ (payload) -
      // their flushed file length would double-count like a .tmp's
      if (!f.isDirectory() && !(anyOpenWriter && n.endsWith(".tmp"))
          && !(anyOpenTail && n.endsWith(".tail")))
        used += (size_t)f.size();
      f.close();
    }
  }
  dir.close();
  return used > total ? 0 : total - used;
}

bool PrintQueue::startJob(int clientId) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return false;
  if (writers[clientId]) writers[clientId].close();
  writerIds[clientId] = nextId;
  writerBytes[clientId] = 0;
  stageLen_[clientId] = 0;                    // 2.5.0: fresh RAM stage
  writerFailed_[clientId] = false;
  ramRefused_[clientId] = false;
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
  // 2.6.17: exists() first. remove() on a file that is not there makes
  // ESP-IDF's VFS print "[E][vfs_api.cpp] remove(): ... does not exists" -
  // harmless, but it looked alarming in every field log since 2.6.15
  // ("странные надписи remove(): /q/1.tmp.tail", report 26).
  {
    String tailPath = jobPath(nextId, false) + String(".tail");
    if (LittleFS.exists(tailPath)) LittleFS.remove(tailPath);
  }
  tailFileBytes_[clientId] = 0;
  tailFileSpilledAt_[clientId] = 0;
  // 2.6.14: LAZY stage. The slot grabs a stage NOW (only when a job is
  // actually starting) out of the stage budget computed at begin(); a
  // failed grab leaves the slot flash-direct (the 2.4.17 path), and the
  // stage returns to the pool at endJob. Consequence for capacity: the
  // PSRAM a small job does not need stays free for another job's tail -
  // the 2.6.13 regression took all 4 stages up front and starved tails.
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
  // budget: 8 MiB total - 4 stages x 1792 KiB - WiFi/BT leftovers; the
  // tail allocator (tailAlloc() below) refuses honestly when PSRAM is
  // exhausted, and the IPP/raw callers answer with the real reason.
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
      uint8_t* grown = tailAlloc(tailBuf_[clientId], tailLen_[clientId],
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

// Returns true only if the job was finalized into the queue (renamed to
// .ok/.okw and counted in pending()). A job whose writes failed anywhere
// (flash filled mid-transfer, RAM spool overflow) is DISCARDED: finalizing
// it would print half a page while telling the client "OK" (IPP handlers
// use the return value to answer honestly with 0x0503 instead).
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
    LittleFS.remove(tmp);
    stageLen_[clientId] = 0;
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
  } else {
    // finalize. RAM-staged job: ONE sequential flash write now - the
    // client has already been answered, erase latency is off the
    // transfer path for good. Headroom-guarded like any other write; a
    // flush failure (flash genuinely full) discards honestly instead of
    // finalizing a half file.
    if (writers[clientId]) {
      // flash-direct job (no PSRAM): the .tmp writer already holds every
      // byte. (2.6.13: the SPILLED case no longer exists - spill tails
      // live in PSRAM and take the branch below.)
      // 2.6.1 fix (host-test catch): close the .tmp writer BEFORE the
      // rename - littlefs (and the host shim verbatim) refuses renaming
      // an OPEN file, so rename-then-close left the job invisible to
      // hasData() (pending=1, no .ok file) - the flash-direct path
      // regressed.
      writers[clientId].close(); writers[clientId] = File();
      LittleFS.rename(tmp, jobPath(id, true) + (writerIsPwg[clientId] ? "w" : ""));
      pending++;
      finalized = true;
      markJobState(id, 3);   // pending: waiting for the print engine
      stageLen_[clientId] = 0;             // stage free for the next job
      releaseStage(clientId);              // 2.6.14: flash-direct slot had no stage; no-op keeps the contract one-liner
    } else if (stageBuf_[clientId] && (stageLen_[clientId] || tailBuf_[clientId])) {
      // RAM job - pure stage (2.5.0) or stage+PSRAM tail (2.6.13): write
      // the job to .tmp in ONE sequential pass, [stage bytes][tail bytes]
      // in order, then rename. No re-sequencing scratch files, no second
      // .tmp, no CTZ metadata churn while the tail grew - the flash sees
      // exactly one file-sized sequential write and nothing else.
      // (2.6.1 history: the 2.6.0 flash-spill design had to REORDER
      // [tail][stage] into [stage][tail] through two scratch copies -
      // that tripled flash footprint at finalize and is what filled the
      // FS to literal-full at 5.97 MB and crashed lfs_alloc in the
      // field. The PSRAM tail is appended AFTER the stage by write()
      // itself, so the order is already right and no copy exists.)
      File f = LittleFS.open(tmp, "w");
      bool ok = (bool)f;
      size_t off = 0;
      while (ok && off < stageLen_[clientId]) {
        size_t chunk = stageLen_[clientId] - off;
        if (chunk > 4096) chunk = 4096;
        size_t w = f.write(stageBuf_[clientId] + off, chunk);
        if (w != chunk) { ok = false; break; }
        off += chunk;
      }
      size_t toff = 0;
      while (ok && toff < tailLen_[clientId]) {
        size_t chunk = tailLen_[clientId] - toff;
        if (chunk > 4096) chunk = 4096;
        size_t w = f.write(tailBuf_[clientId] + toff, chunk);
        if (w != chunk) { ok = false; break; }
        toff += chunk;
      }
      // 2.6.15: close the flash tail BEFORE streaming it back (an open
      // file reads fine, but the .tail must be removable afterwards and
      // a close is required anyway); then append its bytes AFTER the
      // PSRAM tail - one .tmp, one order [stage][PSRAM][flash], still
      // a single sequential finalize write from the flash's viewpoint.
      if (ok && tailFile_[clientId]) {
        tailFile_[clientId].close();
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
      if (ok) {
        LittleFS.rename(tmp, jobPath(id, true) + (writerIsPwg[clientId] ? "w" : ""));
        pending++;
        finalized = true;
        markJobState(id, 3);   // pending: waiting for the print engine
      } else {
        // flash refused mid-flush: honest discard, no half page
        LittleFS.remove(tmp);
      }
      stageLen_[clientId] = 0;                 // stage free for the next job
      releaseStage(clientId);                  // 2.6.14: lazy stage back to the pool
      if (tailBuf_[clientId]) { free(tailBuf_[clientId]); tailBuf_[clientId] = nullptr; }
      tailLen_[clientId] = 0;
      tailCap_[clientId] = 0;
      // 2.6.15: the .tail is consumed either way (finalize streamed it,
      // discard drops it); the File handle is already closed above.
      // 2.6.17: exists() first - a job that never spilled has no .tail,
      // and remove() on it was the [E] vfs_api noise (report 26).
      {
        String tailPath = jobPath(id, false) + String(".tail");
        if (LittleFS.exists(tailPath)) LittleFS.remove(tailPath);
      }
      tailFile_[clientId] = File();
      tailFileBytes_[clientId] = 0;
      tailFileSpilledAt_[clientId] = 0;
    }
  }
  writerIsPwg[clientId] = false;
  writerFailed_[clientId] = false;
  ramRefused_[clientId] = false;
  canStoreAt_ = 0;   // 2.6.1: endJob changed the FS - canStore() re-walks
  return finalized;
}

// ---- job-state registry (Get-Job-Attributes; see PrintQueue.h) ----
void PrintQueue::markJobState(uint32_t id, uint8_t state) {
  if (!id) return;
  for (uint32_t i = 0; i < JOB_HISTORY; i++)
    if (histIds[i] == id) { histStates[i] = state; return; }   // update in place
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
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return 0;
  if (stageBuf_[clientId] && !writers[clientId]) return writerIds[clientId];  // RAM receiving (incl. spilled)
  if (writers[clientId]) return writerIds[clientId];
  return 0;
}

bool PrintQueue::hasData() {
  if (reader && reader.available() > 0) return true;
  if (reader) {
    reader.close();
    LittleFS.remove(jobPath(curId, true) + (curIsPwg ? "w" : ""));
    pending--;
    pbValid = pbFresh = false;    // job completed: no byte left to replay
  }
  // find lowest finalized id >= 1
  uint32_t best = 0;
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (dir && dir.isDirectory()) {
    File f;
    while ((f = dir.openNextFile())) {
      String n = f.name();
      f.close();
      if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
      bool pwg = n.endsWith(".okw");
      if (!pwg && !n.endsWith(".ok")) continue;
      uint32_t id = (uint32_t) n.substring(n.lastIndexOf('/') + 1, n.length() - (pwg ? 4 : 3)).toInt();
      if (id && (best == 0 || id < best)) { best = id; bestIsPwg = pwg; }
    }
    dir.close();
  }
  if (!best) return false;
  curId = best;
  curIsPwg = bestIsPwg;
  String p = jobPath(best, true) + (curIsPwg ? "w" : "");
  reader = LittleFS.open(p, "r");
  if (!reader) {
    // Listed but unopenable (littlefs corruption): remove it instead of
    // picking the same lowest id on every hasData() call forever - a hot
    // failed-open loop that starves loop().
    LittleFS.remove(p);
    if (pending > 0) pending--;
    return false;
  }
  return reader && reader.available() > 0;
}

int PrintQueue::readByte() {
  if (pbValid) {
    pbValid = false;                    // consuming the pushback slot: the
    pbFresh = true;                      // replayed byte can itself be parked
    return pbByte;                       // again (a busy printer retries the
  }                                      // SAME byte indefinitely)
  if (!reader || !reader.available()) { pbValid = false; pbFresh = false; return -1; }
  int b = reader.read();
  if (b >= 0) { pbByte = (uint8_t)b; pbFresh = true; }   // armable
  return b;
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

void PrintQueue::dropCurrent() {
  if (reader) {
    reader.close();
    LittleFS.remove(jobPath(curId, true) + (curIsPwg ? "w" : ""));
    if (pending > 0) pending--;
    canStoreAt_ = 0;   // 2.6.1: FS changed - canStore() re-walks
  }
}

// Cancel-Job target: remove a WAITING job by its spool id. The job the
// print engine currently feeds is NOT waiting (it is mid-page on LPT) -
// cancelling that one is refused; the caller answers client-error-not-
// -found so the UI does not believe a running print was cancelled.
bool PrintQueue::removeJobById(uint32_t id) {
  if (!id) return false;
  if (reader && curId == id && reader.available() > 0) return false;  // mid-print
  File dir = LittleFS.open(QUEUE_FILES_PREFIX);
  if (!dir || !dir.isDirectory()) return false;
  File f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    f.close();
    if (!n.startsWith("/")) n = String(QUEUE_FILES_PREFIX) + n;
    bool pwg = n.endsWith(".okw");
    if (!pwg && !n.endsWith(".ok")) continue;
    uint32_t fid = (uint32_t) n.substring(n.lastIndexOf('/') + 1,
                                           n.length() - (pwg ? 4 : 3)).toInt();
    if (fid == id) {
      // the reader may sit on this very file with available()==0 (exhausted
      // but not yet advanced): hasData() would next close+remove it anyway;
      // removing here while the reader is still open is fine (close first)
      if (reader && curId == id) reader.close();
      LittleFS.remove(n);
      if (pending > 0) pending--;
      return true;
    }
  }
  dir.close();
  return false;
}

size_t PrintQueue::usedBytes() const {
  return (size_t)LittleFS.usedBytes();
}

size_t PrintQueue::payloadBytes() const {
  // Spool PAYLOAD: the bytes of job files waiting on flash. Two sources:
  //  1. OPEN .tmp writers - bytes that arrived but are still in the FS
  //     write buffer / not flushed to a readable file yet. Summing
  //     writerBytes[] for every open writer is walk-free and immediate.
  //  2. finalized .ok/.okw files - read by a directory walk (a handful of
  //     files, at most one walk per panel render).
  // The 2.4.7 version only did the walk: a Windows socket job mid-receive
  // showed payload 0 while its bytes sat in the write buffer (2.4.8 field
  // log: badge 484 Б but the flash number frozen at the empty floor) - the
  // user watched a number that would not move while data kept arriving.
  // littlefs rounds file storage up to whole 4 KiB blocks, but f.size()
  // reports the FILE length - the payload actually queued, which is the
  // honest thing to show. Open writers are counted from writerBytes, NOT
  // from a walk of a file that is still growing.
  // 2.5.0: RAM-staged bytes count too (a staged job is payload the flash
  // walk cannot see) - mid-receive the badge number keeps moving in RAM
  // exactly as it did on the flash-direct path. 2.6.13: a job with a
  // stage AND a PSRAM tail sums both (writerBytes[] already counts the
  // whole job on the flash-direct path, but this branch is the staged
  // one, so the tail term is added explicitly).
  size_t sum = 0;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) sum += writerBytes[i];        // in-flight .tmp writer
    else if (stageBuf_[i]) sum += stageLen_[i] + tailLen_[i];   // RAM stage + PSRAM tail
    // 2.6.17: the FLASH tail is spooled payload too. Report 24's log froze
    // "спул=6029290 Б" for six seconds while 2.1 MB kept pouring into the
    // flash tail - the counter lied by exactly tailFileBytes_. Badge and
    // [dbg] now track the whole job wherever its bytes live.
    if (tailFileBytes_[i]) sum += tailFileBytes_[i];
  }
  if (sum == 0) {
    // fast path: no open writers - only finalized jobs can add payload
    File dir = LittleFS.open(QUEUE_FILES_PREFIX);
    if (!dir || !dir.isDirectory()) return 0;
    File f;
    while ((f = dir.openNextFile())) {
      bool isJob = !f.isDirectory();
      if (isJob) sum += (size_t)f.size();
      f.close();
    }
    dir.close();
  }
  return sum;
}

size_t PrintQueue::currentJobSize() const {
  // 2.5.0: unchanged semantics (the reader is always a flash file now -
  // staged jobs are flushed at endJob before the engine can see them).
  return reader ? (size_t)reader.size() : 0;
}
