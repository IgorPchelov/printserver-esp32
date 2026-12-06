// test_bootgate.cpp - host unit test for BootGate.cpp (2.5.3).
//
// BootGate is the piece that sits between the IDF start-up and the flight
// recorder, and the first 2.5.3 build got it wrong: the verdict was made in
// the linker hook, before the IDF has read the reset reason. These checks
// pin the corrected contract:
//   - the hook itself decides NOTHING (it only notes that PSRAM exists);
//   - bootGateStart() judges the previous boot from a valid reset reason
//     and hands PSRAM to the heap unless the verdict asks for safe mode;
//   - a RESET button press or a panel reboot is never counted as a crash,
//     even straight after a real one.
#include "Arduino.h"   // host stub: esp_reset_reason() the test sets
#include "../BootGate.h"
#include <cstdio>

static int realCalls = 0;
extern "C" {
void __real_esp_spiram_add_to_heapalloc(void) { realCalls++; }
void __wrap_esp_spiram_add_to_heapalloc(void);
}

static int fails = 0;
static void ok(const char* m) { printf("ok:   %s\n", m); }
static void bad(const char* m) { printf("FAIL: %s\n", m); fails++; }
#define CHECK(cond, msg) (cond) ? ok(msg) : bad(msg)

int main() {
  // ---- a board without PSRAM: the IDF never calls the hook ----
  hostResetReason() = ESP_RST_POWERON;
  BootLedger::Verdict v = bootGateStart();
  CHECK(!v.recorded && v.crashes == 0 && !v.safeMode && realCalls == 0,
        "gate: no PSRAM (hook never called) - nothing to register");
  bootLedger().mark(BOOT_STAGE_LOOP, 5000);

  // ---- with PSRAM: the hook notes it, start() registers the heap once ----
  __wrap_esp_spiram_add_to_heapalloc();
  CHECK(realCalls == 0, "gate: the hook alone registers nothing");
  hostResetReason() = ESP_RST_PANIC;                 // the boot above died in a panic
  v = bootGateStart();
  CHECK(v.recorded && v.prevCrashed && v.crashes == 1 && !v.safeMode && realCalls == 1,
        "gate: one crash - PSRAM still registered");
  bootLedger().mark(BOOT_STAGE_SETUP, 300);

  // ---- the same crash again: safe mode, PSRAM stays out of the heap ----
  v = bootGateStart();
  CHECK(v.prevCrashed && v.crashes == 2 && v.safeMode && realCalls == 1,
        "gate: two crash-ends in a row - the heap function is NOT called");
  CHECK(v.prevStage == BOOT_STAGE_SETUP && v.prevUptimeMs == 300,
        "gate: ...and the crash site is on record");
  bootLedger().mark(BOOT_STAGE_LOOP, 9000);

  // ---- still a crash after that: safe mode stays ----
  hostResetReason() = ESP_RST_TASK_WDT;
  v = bootGateStart();
  CHECK(v.safeMode && v.crashes == 3 && realCalls == 1, "gate: safe mode holds while it keeps crashing");
  bootLedger().mark(BOOT_STAGE_LOOP, 7000);

  // ---- a panel reboot leaves safe mode: PSRAM gets a new chance ----
  bootLedger().mark(BOOT_STAGE_USER_REBOOT, 8000);
  hostResetReason() = ESP_RST_SW;
  v = bootGateStart();
  CHECK(!v.prevCrashed && v.crashes == 0 && !v.safeMode && realCalls == 2,
        "gate: a requested reboot ends safe mode and registers PSRAM again");
  bootLedger().mark(BOOT_STAGE_SETUP, 100);

  // ---- one crash, then the RESET button: not a second crash ----
  hostResetReason() = ESP_RST_PANIC;
  v = bootGateStart();
  CHECK(v.crashes == 1 && !v.safeMode && realCalls == 3, "gate: (setup) one crash after the reboot");
  bootLedger().mark(BOOT_STAGE_LOOP, 20000);
  hostResetReason() = ESP_RST_EXT;
  v = bootGateStart();
  CHECK(!v.prevCrashed && v.crashes == 0 && !v.safeMode && realCalls == 4,
        "gate: the RESET button after one crash is not a boot loop");
  bootLedger().mark(BOOT_STAGE_LOOP, 30000);

  // ---- brownout: the record means nothing ----
  hostResetReason() = ESP_RST_BROWNOUT;
  v = bootGateStart();
  CHECK(!v.recorded && v.crashes == 0 && !v.safeMode && realCalls == 5,
        "gate: a brownout is a clean slate");

  printf("%s: %s (%d failures)\n", fails ? "FAILED" : "PASSED", __FILE__, fails);
  return fails ? 1 : 0;
}
