/*
 * BootGate.cpp - starts the flight recorder and gates PSRAM (2.5.3).
 * See BootGate.h / BootLedger.h.
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#include <Arduino.h>
#include <esp_system.h>
#include "BootGate.h"

#define BOOT_LEDGER_SLOTS 4

// RTC_NOINIT: not restored from flash and not zeroed at start-up, so the
// record of the boot that just died is still there. Lost on power-off and
// brownout - exactly the cases where "the previous boot" means nothing.
RTC_NOINIT_ATTR static BootLedgerSlot bootLedgerRaw[BOOT_LEDGER_SLOTS];
// Constant-initialised (constexpr constructor, no start-up code).
static BootLedger theLedger(bootLedgerRaw, BOOT_LEDGER_SLOTS);
static bool psramWanted = false;   // set by the hook: the IDF found PSRAM

BootLedger& bootLedger() { return theLedger; }

// The three meanings a reset start can have for the ledger.
static ResetKind resetKind() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:
    case ESP_RST_BROWNOUT:  return RESET_CLEAN;    // RTC memory means nothing now
    case ESP_RST_DEEPSLEEP:
    case ESP_RST_SDIO:      return RESET_CLEAN;    // not a crash of ours either
    case ESP_RST_SW:        return RESET_USER;     // ESP.restart() - asked for
    case ESP_RST_EXT:       return RESET_USER;     // RESET button / the flashing tool
    default:                return RESET_CRASH;    // panic, watchdogs, unknown
  }
}

extern "C" {
// Resolved by the linker's --wrap: the original function. Weak so the host
// syntax check (no wrap flag there) still compiles.
void __real_esp_spiram_add_to_heapalloc(void) __attribute__((weak));
// The IDF start-up calls this in place of esp_spiram_add_to_heapalloc(). It
// must NOT decide anything here: this runs before the IDF has read the reset
// reason (esp_reset_reason() would still answer ESP_RST_UNKNOWN, which would
// make every boot look like a crash). It only takes the note.
void __wrap_esp_spiram_add_to_heapalloc(void) { psramWanted = true; }
}

const BootLedger::Verdict& bootGateStart() {
  theLedger.begin(resetKind());
  if (psramWanted && !theLedger.verdict().safeMode && __real_esp_spiram_add_to_heapalloc)
    __real_esp_spiram_add_to_heapalloc();
  return theLedger.verdict();
}
