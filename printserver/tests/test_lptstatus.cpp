// test_lptstatus.cpp - host regression test for ParallelPort::rawStatus()
// classification (2.4.16 field report).
//
// Field report: divider pack (10k from printer + 20k to GND) installed on
// all five status lines, NO printer plugged into the DB25. The 20k legs
// hold ERROR/ACK (active LOW) near 1.0 V - the weak ~45k internal pull-up
// loses the fight - so ERROR READS LOW and 2.4.15 said "ошибка принтера"
// about an empty connector; lifting the dividers' common GND wire let the
// internal pull-up win and the message flipped to "принтер не подключен"
// (the user's exact two observations).
//
// The fix: an ERROR assertion only counts when the port has ever seen
// life on a HIGH-active line (SELECT/BUSY/PE sticky in wiredMask); on an
// otherwise dead port ERROR-low is the pull-down artifact of a missing
// printer, and the honest status is UNKNOWN ("не подключен").
//
// Links ParallelPort.cpp against the host_syntax stubs; the bench sets
// pin levels through lptDigitalReadHook (see Arduino.h stub).
#include "Arduino.h"
#include "ParallelPort.h"
#include <cstdio>
#include <cstring>
#include <map>

static int fails = 0;
static void ok(const char* m) { printf("ok:   %s\n", m); }
static void bad(const char* m) { printf("FAIL: %s\n", m); fails++; }
#define CHECK(cond, msg) (cond) ? ok(msg) : bad(msg)

// ---- controllable pin levels (the "wiring bench") ----------------------
std::map<int,int> lptPinLevel;
int (*lptDigitalReadHook)(int) = nullptr;
static int benchRead(int pin) {
  auto it = lptPinLevel.find(pin);
  return it == lptPinLevel.end() ? 0 : it->second;
}
struct BenchInit { BenchInit() { lptDigitalReadHook = &benchRead; } } benchInit;

// convenience: set every status line to its PASSIVE level
static void passiveAll() {
  lptPinLevel[PIN_LPT_BUSY]   = LOW;   // passive = not busy
  lptPinLevel[PIN_LPT_ACK]    = HIGH;  // passive = no pulse
  lptPinLevel[PIN_LPT_PE]     = LOW;   // passive = paper present
  lptPinLevel[PIN_LPT_SELECT] = LOW;   // passive = offline/no printer
  lptPinLevel[PIN_LPT_ERROR]  = HIGH;  // passive = no error
  // NOTE: with the divider pack and NO printer the 20k beats the ~45k
  // internal pull-up on the LOW-active lines, so ERROR/ACK actually read
  // LOW - the 2.4.16 cases below test exactly that configuration.
}

int main() {
  // ============ A. divider pack, no printer (the field report) ==========
  {
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_ERROR] = LOW;    // 1.0 V artifact reads as LOW
    lptPinLevel[PIN_LPT_ACK]   = LOW;    // same artifact, harmless
    ParallelPort lpt;
    lpt.begin();                          // boot sampling sees ERROR low...
    CHECK(lpt.status() == LptStatus::UNKNOWN,
          "divider pack, no printer: UNKNOWN (не подключен), NOT ошибка");
    CHECK(strcmp(lptStatusName(lpt.status()), "принтер не подключен") == 0,
          "name for UNKNOWN is 'принтер не подключен'");
    lpt.poll();                           // must not flip it either
    CHECK(lpt.status() == LptStatus::UNKNOWN,
          "poll() keeps UNKNOWN when only the ERROR artifact asserts");
  }

  // ============ B. real printer, real error =============================
  {
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_SELECT] = HIGH;
    lptPinLevel[PIN_LPT_ERROR]  = LOW;   // genuinely asserted this time
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::ERROR_STATE,
          "real printer + real ERROR low: ERROR_STATE (ошибка принтера)");
  }

  // ============ C. printer comes up AFTER the ESP (self-heal) ==========
  {
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_ERROR] = LOW;    // pull-down artifact at boot
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::UNKNOWN, "boot dead: UNKNOWN");
    lptPinLevel[PIN_LPT_SELECT] = HIGH;   // printer powers on, jam inside
    lpt.poll();
    CHECK(lpt.status() == LptStatus::ERROR_STATE,
          "printer powered later, ERROR still low: now a real ERROR_STATE");
    lptPinLevel[PIN_LPT_ERROR] = HIGH;   // healthy after all
    lpt.poll();
    CHECK(lpt.status() == LptStatus::ONLINE,
          "printer powered healthy: ONLINE");
  }

  // ============ D. unwired floating port (no dividers at all) ==========
  {
    // Board on a desk, no cable: the internal pulls pin the idle levels
    // (BUSY low, ACK high, PE low, SELECT low, ERROR high). SELECT never
    // asserts -> rawStatus gives OFFLINE, and StatusDisplay renders both
    // OFFLINE and UNKNOWN as "принтер не подключен" (since 2.4.15 - the
    // wording the user saw with the GND wire lifted).
    lptPinLevel.clear();
    passiveAll();                         // ERROR high: passive, no error
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::OFFLINE,
          "floating port (no dividers): OFFLINE -> rendered 'не подключен'");
  }

  // ============ E. paper out still beats offline ========================
  {
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_PE] = HIGH;
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::PAPER_OUT,
          "PE high (printer-driven): PAPER_OUT, not UNKNOWN");
  }

  // ============ F. 2.4.17: paper-out outranks the ERROR artifact ========
  {
    // Field report 2: paper ran out (PE high) AND the ERROR node sat at its
    // empty-socket divider level (reads LOW). 2.4.16 checked ERROR first,
    // so the panel said "ошибка принтера" while the truth was "нет бумаги".
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_PE]    = HIGH;   // the real event
    lptPinLevel[PIN_LPT_ERROR] = LOW;    // the same divider artifact
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::PAPER_OUT,
          "PE high + ERROR artifact low: PAPER_OUT wins (2.4.17)");
  }

  // ============ G. 2.4.17: ERROR counts only on a SELECT/BUSY-live port =
  {
    // The printer is present (SELECT high) and jammed: a REAL error.
    // wiredMask at boot saw SELECT high -> everAlive via SELECT.
    lptPinLevel.clear();
    passiveAll();
    lptPinLevel[PIN_LPT_SELECT] = HIGH;
    lptPinLevel[PIN_LPT_ERROR]  = LOW;   // real jam now
    ParallelPort lpt;
    lpt.begin();
    CHECK(lpt.status() == LptStatus::ERROR_STATE,
          "SELECT-high + ERROR low: ERROR_STATE (real error on live port)");
  }

  printf(fails ? "\n%d FAIL\n" : "\nall lptstatus checks passed\n", fails);
  return fails ? 1 : 0;
}
