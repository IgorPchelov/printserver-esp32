/*
 * BootLedger.h - the flight recorder of the 2.5.x boot loops (2.5.3).
 *
 * The 2.5.2 watchtower could not answer the only question that mattered
 * after the 2.5.1 OTA incident ("WHERE did it die this time?") because its
 * counters lived in RTC_DATA_ATTR variables - the start-up code restores
 * those from flash at every boot, so the streak was always 1 again. The
 * same field log proved a second thing: a crash before the banner never
 * reaches the log at all, so the evidence must be written BEFORE the
 * serial console is up, and must survive the next reset by itself.
 *
 * The ledger lives in RTC_NOINIT memory (section .rtc_noinit, linked at
 * 0x50000000+, inside the RTC slow memory that the chip keeps across every
 * reset except power loss/brownout). Four slots, each CRC-protected: a slot
 * is a record only if magic and CRC agree, so garbage after a cold boot
 * (the memory starts in an unknown state) reads as "no record", and a slot
 * half-killed by a reset lands mid-write reads as damaged and is skipped.
 * begin() picks the NEWEST valid slot, writes the verdict, and stores a
 * fresh slot for THIS boot; mark()/heartbeat() update it as the boot
 * progresses; the next begin() reads what the dying boot last managed to
 * store. 4 slots x 32 B = 128 B of RTC memory; a reboot loop that damages
 * a slot every time still leaves three readable ones.
 *
 * The verdict this hands to the firmware:
 *   - recorded/prevCrashed/prevStage/prevUptimeMs: how the PREVIOUS boot
 *     ended (a crash? at which stage? after how long?) - the boot log line
 *     and the tech header both quote it;
 *   - crashes: crash-ends IN A ROW (a stable boot clears it, a requested
 *     restart never counts);
 *   - safeMode: two crash-ends in a row. The caller then keeps PSRAM out
 *     of the heap entirely (BootGate.cpp) and the spool runs flash-direct
 *     - the configuration 2.4.17 proved on this box.
 *
 * Pure C++, no Arduino includes: the host unit test (test_bootledger.cpp)
 * links this file directly and simulates 200 crash-ends across slot wraps.
 * The firmware instance lives in BootGate.cpp (testInstallStage-style glue,
 * outside the .ino so the Arduino prototype generator cannot touch it).
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

enum BootStage : uint32_t {
  BOOT_STAGE_NONE = 0,        // no record of where the boot got to
  BOOT_STAGE_EARLY,           // start-up code before setup() (the hook ran)
  BOOT_STAGE_SETUP,           // init (screen, flash, LPT, queue)
  BOOT_STAGE_WIFI,            // connecting to WiFi
  BOOT_STAGE_SERVERS,         // servers and mDNS up
  BOOT_STAGE_LOOP,            // the main loop is turning
  BOOT_STAGE_USER_REBOOT      // a reboot the user asked for (not a crash)
};

enum ResetKind : uint32_t {
  RESET_CLEAN = 0,           // power-on/brownout: RTC memory means nothing
  RESET_USER,                // ESP.restart() / RESET button / flashing tool
  RESET_CRASH                // panic, watchdog, unknown cause
};

inline const char* bootStageText(uint32_t stage) {
  switch (stage) {
    case BOOT_STAGE_EARLY:      return "запуск системы";
    case BOOT_STAGE_SETUP:      return "инициализация (экран, флэш, LPT, очередь)";
    case BOOT_STAGE_WIFI:       return "подключение к WiFi";
    case BOOT_STAGE_SERVERS:    return "запуск серверов и mDNS";
    case BOOT_STAGE_LOOP:       return "рабочий цикл";
    case BOOT_STAGE_USER_REBOOT: return "запрошенная перезагрузка";
    default:                    return "нет записи";
  }
}

struct BootLedgerSlot {
  uint32_t magic;      // LEDG ('LEDger' flight recorder)
  uint32_t seq;         // strictly growing: newest valid slot wins
  uint32_t boots;       // boots since the last clean start
  uint32_t crashes;     // crash-ends in a row
  uint32_t stage;       // how far this boot got (BootStage)
  uint32_t uptimeMs;    // uptime at the last mark/heartbeat
  uint32_t crc;         // CRC-32 (poly 0xEDB88320) over the fields above
};

class BootLedger {
public:
  struct Verdict {
    bool recorded;         // a valid slot from a previous boot was found
    bool prevCrashed;      // ...and it was not a requested restart
    uint32_t prevStage;    // where that boot got to
    uint32_t prevUptimeMs; // for how long
    uint32_t crashes;      // crash-ends in a row INCLUDING this verdict
    uint32_t boots;        // boots since the last clean start
    bool safeMode;         // two crash-ends in a row - keep PSRAM off
  };

  static const uint32_t SAFE_AFTER_CRASHES = 2;   // boot-loop threshold
  static const uint32_t STABLE_MS = 600000UL;     // 10 min alive = not a loop

  constexpr BootLedger(BootLedgerSlot* slots, size_t count)
      : slots_(slots), count_(count) {}

  // Judge the previous boot and open this boot's record. Call ONCE, as
  // early as possible. kind is the reset that started this boot.
  // RESET_CLEAN also resets the boot counter: with no record surviving,
  // "boots since power-on" starts at 1 again.
  void begin(ResetKind kind) {
    const int idx = newest();
    int src = idx;
    if (kind == RESET_CLEAN) {
      // power was off: whatever is in the slots means nothing now
      Verdict& v = verdict_;
      v.recorded = false;
      v.prevCrashed = false;
      v.prevStage = BOOT_STAGE_NONE;
      v.prevUptimeMs = 0;
      v.crashes = 0;
      v.boots = 1;
      v.safeMode = false;
      store(idx < 0 ? 0 : idx, 1, 1, 0, BOOT_STAGE_EARLY, 0);
      opened_ = true;
      return;
    }
    if (src < 0) {
      // no readable record: treat as a first boot, but the reset itself
      // was not clean (a crash with no surviving record - count it as
      // one crash: a loop of record-killing crashes still trips safe mode)
      Verdict& v = verdict_;
      v.recorded = false;
      v.prevCrashed = false;
      v.prevStage = BOOT_STAGE_NONE;
      v.prevUptimeMs = 0;
      v.crashes = (kind == RESET_CRASH) ? 1 : 0;
      v.boots = 1;
      v.safeMode = false;
      store(0, 1, 1, v.crashes, BOOT_STAGE_EARLY, 0);
      opened_ = true;
      return;
    }
    const BootLedgerSlot& s = slots_[src];
    const bool clean = (kind == RESET_USER) || (s.stage == BOOT_STAGE_USER_REBOOT);
    Verdict& v = verdict_;
    v.recorded = true;
    v.prevCrashed = !clean;
    v.prevStage = s.stage;
    v.prevUptimeMs = s.uptimeMs;
    v.crashes = clean ? 0 : s.crashes + 1;
    v.boots = s.boots + 1;
    v.safeMode = v.crashes >= SAFE_AFTER_CRASHES;
    store((src + 1) % count_, s.seq + 1, v.boots, v.crashes, BOOT_STAGE_EARLY, 0);
    opened_ = true;
  }

  // How far THIS boot has got. Cheap; called at stage boundaries.
  void mark(uint32_t stage, uint32_t uptimeMs) {
    if (!opened_) return;
    cur_.stage = stage;
    cur_.uptimeMs = uptimeMs;
    store(slot_, cur_.seq, cur_.boots, cur_.crashes, stage, uptimeMs);
  }

  // Stage LOOP + uptime refresh, called ~once a second from loop().
  // A boot that stays alive past STABLE_MS clears the crash count: two
  // crashes "in a row" must be two crashes close together, not a crash
  // two days apart.
  void heartbeat(uint32_t uptimeMs) {
    if (!opened_) return;
    if (uptimeMs >= STABLE_MS && cur_.crashes) {
      cur_.crashes = 0;
      verdict_.crashes = 0;
      verdict_.safeMode = false;
    }
    mark(BOOT_STAGE_LOOP, uptimeMs);
  }

  const Verdict& verdict() const { return verdict_; }
  uint32_t stage() const { return opened_ ? cur_.stage : BOOT_STAGE_NONE; }

  // Test hook: drop the crash count to zero (the panel's reboot reason).
  void forgetCrashes() {
    if (!opened_) return;
    cur_.crashes = 0;
    verdict_.crashes = 0;
    verdict_.safeMode = false;
  }

private:
  // Index of the valid slot with the highest seq, -1 if none is valid.
  int newest() const {
    int best = -1;
    uint32_t bestSeq = 0;
    for (size_t i = 0; i < count_; i++) {
      if (slots_[i].magic != MAGIC || !crcOk(slots_[i])) continue;
      if (best < 0 || slots_[i].seq > bestSeq) { best = (int)i; bestSeq = slots_[i].seq; }
    }
    return best;
  }

  void store(size_t slot, uint32_t seq, uint32_t boots, uint32_t crashes,
             uint32_t stage, uint32_t uptimeMs) {
    slot_ = slot;
    cur_.magic = MAGIC;
    cur_.seq = seq;
    cur_.boots = boots;
    cur_.crashes = crashes;
    cur_.stage = stage;
    cur_.uptimeMs = uptimeMs;
    cur_.crc = crcOf(cur_);
    slots_[slot] = cur_;
  }

  static uint32_t crcOf(const BootLedgerSlot& s) {
    // CRC-32 (reflected, poly 0xEDB88320) over the first 6 words.
    uint32_t crc = 0xFFFFFFFFu;
    const uint32_t* w = reinterpret_cast<const uint32_t*>(&s);
    for (int i = 0; i < 6; i++) {
      uint32_t x = w[i];
      for (int b = 0; b < 32; b++) {
        crc = (crc >> 1) ^ (0xEDB88320u & (0u - ((crc ^ x) & 1u)));
        x >>= 1;
      }
    }
    return crc ^ 0xFFFFFFFFu;
  }

  static bool crcOk(const BootLedgerSlot& s) { return s.crc == crcOf(s); }

  static const uint32_t MAGIC = 0x4C454447u;   // "LEDG"
  BootLedgerSlot* slots_;
  size_t count_;
  BootLedgerSlot cur_ = {0, 0, 0, 0, 0, 0, 0};
  size_t slot_ = 0;
  Verdict verdict_ = {false, false, 0, 0, 0, 1, false};
  bool opened_ = false;
};
