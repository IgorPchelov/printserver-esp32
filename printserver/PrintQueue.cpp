/* PrintQueue.cpp - see PrintQueue.h. Part of the GPLv3 port of printserver-esp8266. */
#include "PrintQueue.h"
#include "config.h"

String PrintQueue::jobPath(uint32_t id, bool finalized) const {
  String p = QUEUE_FILES_PREFIX;
  p += id;
  if (finalized) p += ".ok";
  else p += ".tmp";
  return p;
}

void PrintQueue::begin() {
  // Reboot policy (user request): every power-up starts with an EMPTY queue.
  // A print server is not an archive - a year-old spooled file flushed to a
  // newly attached printer would print mystery garbage. In-flight jobs died
  // with the power cut anyway (only .tmp files could hold a half-transfer,
  // and those are junk by definition), and the IPP/raw handlers only queue
  // while the network is up - a reboot clears exactly the stale leftovers.
  // This replaces the old "survive reboot with ids" contract (its
  // .okw-id fix is kept for nextId bookkeeping: ids still never wrap onto
  // leftover filenames); host test group 3 pins the new contract.
  purgeAll();
  LittleFS.mkdir("/q");
  rescan();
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
    if (n.endsWith(".tmp") || n.endsWith(".ok") || pwg) {
      // ids still advance past purged files so a fresh spool can never
      // reuse a name that a cached/stale reference (IPP job-uri quoted to
      // a client before the reboot) might still point at.
      // Suffix cut: ".okw"/".tmp" are 4 chars, ".ok" is 3.
      uint32_t id = (uint32_t) n.substring(n.lastIndexOf('/') + 1,
                                           n.length() - (pwg || n.endsWith(".tmp") ? 4 : 3)).toInt();
      if (id >= nextId) nextId = id + 1;
      LittleFS.remove(n);
      purgedBoot++;
    }
  }
  dir.close();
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
  return (size_t)LittleFS.totalBytes() - (size_t)LittleFS.usedBytes() > QUEUE_FREE_MARGIN;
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
size_t PrintQueue::freeBytes() const {
  size_t total = (size_t)LittleFS.totalBytes();
  size_t used = (size_t)LittleFS.usedBytes();
  return used > total ? 0 : total - used;
}

bool PrintQueue::startJob(int clientId) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS) return false;
  if (writers[clientId]) writers[clientId].close();
  String p = jobPath(nextId, false);
  writers[clientId] = LittleFS.open(p, "w");
  if (!writers[clientId]) return false;
  writerIds[clientId] = nextId;
  writerBytes[clientId] = 0;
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

void PrintQueue::write(int clientId, const uint8_t* buf, size_t len) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS || !writers[clientId] || !buf || !len) return;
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
      // Near-full zone: the accounting cache drifts against the real FS
      // (littlefs commits metadata blocks the cache does not count), so a
      // cache verdict here can lie in BOTH directions - refusing a job
      // that still fits (host test: healthy spool after the monster job
      // latched, because the cache said 32 KB while the walk said 37 KB)
      // or writing past the headroom. Near the floor we pay the real walk
      // again (this is at most a handful of chunks before the writer
      // latches for good, and one walk is still cheaper than the old
      // per-chunk policy).
      freeBytesCache_ = freeBytes();
      freeBytesCheckedAt_ = now;
    }
    if (freeBytesCache_ <= WRITE_HEADROOM) {
      // honestly full (cache floor): refuse the chunk, latch the failure.
      // No writerBytes term here - the cache is ALREADY decremented by
      // every stored byte above, so adding the slot's written count back
      // would double-count and let the writer run past the headroom.
      writerFailed_[clientId] = true;
      return;
    }
  }
  size_t w = writers[clientId].write(buf, len);
  if (w < len) writerFailed_[clientId] = true;   // truncated write: flash full
  writerBytes[clientId] += len;
  // 2.4.17: keep the cache honest - every stored byte is one flash byte less
  // (littlefs may overcommit metadata, but the REAL walk runs at least once
  // a second and at endJob, so drift is bounded and always corrected).
  if (freeBytesCache_ != (size_t)-1) freeBytesCache_ -= w;
  // 2.4.17: flush every 32 KB instead of every 4 KB: each flush() syncs the
  // littlefs metadata chain (a multi-block flash write with an erase wait),
  // and at 4 KB cadence those syncs were the SECOND stall source in the
  // receive path. 32 KB bounds a power-cut loss to a page or two of raster
  // while cutting the sync count 8x.
  if (writerBytes[clientId] % (32UL * 1024UL) < len) writers[clientId].flush();
}

// Returns true only if the job was finalized into the queue (renamed to
// .ok/.okw and counted in pending()). A job whose writes failed anywhere
// (flash filled mid-transfer) is DISCARDED: finalizing it would print half
// a page while telling the client "OK" (IPP handlers use the return value
// to answer honestly with 0x0503 instead).
bool PrintQueue::endJob(int clientId, bool cancel) {
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS || !writers[clientId]) return false;
  uint32_t id = writerIds[clientId];
  bool empty = writerBytes[clientId] == 0;
  bool failed = writerFailed_[clientId];
  String tmp = jobPath(id, false);
  writers[clientId].close();
  writers[clientId] = File();
  bool finalized = false;
  if (cancel || empty || failed) {
    LittleFS.remove(tmp);
  } else {
    // ".ok" = raw passthrough bytes; ".okw" = PWG raster (needs conversion)
    LittleFS.rename(tmp, jobPath(id, true) + (writerIsPwg[clientId] ? "w" : ""));
    pending++;
    finalized = true;
    markJobState(id, 3);   // pending: waiting for the print engine
  }
  writerIsPwg[clientId] = false;
  writerFailed_[clientId] = false;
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
  if (clientId < 0 || clientId >= MAX_CONCURRENT_JOBS || !writers[clientId]) return 0;
  return writerIds[clientId];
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
  size_t sum = 0;
  for (int i = 0; i < MAX_CONCURRENT_JOBS; i++) {
    if (writers[i]) sum += writerBytes[i];        // in-flight .tmp writer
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
