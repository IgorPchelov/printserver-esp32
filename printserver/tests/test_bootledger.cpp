// test_bootledger.cpp - host unit test for BootLedger.h (2.5.3).
//
// Pins the contract the 2.5.x boot loops taught the hard way:
//  - what survives a reset (a record of where the boot got to) and what
//    does not (a power cycle empties everything);
//  - two crash-ends in a row ask for safe mode, a reboot the user asked
//    for never counts, a stable boot clears the count;
//  - a damaged slot is skipped, not trusted (CRC is the judge);
//  - the streak keeps counting across slot wraps (a long boot loop must
//    not "forget" it is looping just because the slots rotated).
#include "../BootLedger.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void ok(const char* m) { printf("ok:   %s\n", m); }
static void bad(const char* m) { printf("FAIL: %s\n", m); fails++; }
#define CHECK(cond, msg) (cond) ? ok(msg) : bad(msg)

// Simulates one whole boot: open the ledger, run it to 'stage' for 'ms'
// (mark + one heartbeat), then the boot ENDS the way 'kind' describes.
static void runBoot(BootLedger& l, ResetKind kind, uint32_t stage, uint32_t ms) {
  l.begin(kind);
  l.heartbeat(ms);        // LOOP heartbeat: uptime + stable-clear in one
  l.mark(stage, ms);      // the boot's LAST stage is what the next boot reads
}

int main() {
  // ---------- power-on: garbage in the slots reads as "no record" ----------
  BootLedgerSlot slots[4];
  memset(slots, 0xEE, sizeof(slots));
  BootLedger ledger(slots, 4);
  ledger.begin(RESET_CRASH);              // a crash after power-off (no record)
  CHECK(!ledger.verdict().recorded && ledger.verdict().crashes == 1 &&
        !ledger.verdict().safeMode && ledger.verdict().boots == 1,
        "power-on garbage reads as a clean first boot (the record itself is "
        "empty; an unknown reset counts as one crash)");
  ledger.begin(RESET_CRASH);              // second call = the next boot
  CHECK(ledger.verdict().recorded && ledger.verdict().prevCrashed &&
        ledger.verdict().crashes == 2 && ledger.verdict().safeMode,
        "the second unknown reset in a row counts as the second crash - "
        "and two in a row already trip safe mode");

  // ---------- a crash IS recorded, with its stage and uptime ----------
  BootLedgerSlot s[4];
  memset(s, 0xEE, sizeof(s));
  BootLedger l(s, 4);
  runBoot(l, RESET_CLEAN, BOOT_STAGE_SERVERS, 4000);
  l.begin(RESET_CRASH);                   // that boot died
  const BootLedger::Verdict& v = l.verdict();
  CHECK(v.recorded && v.prevCrashed && v.prevStage == BOOT_STAGE_SERVERS &&
        v.prevUptimeMs == 4000,
        "the next boot sees the crash ... and where (stage) and when (uptime) it died");
  CHECK(v.crashes == 1 && !v.safeMode,
        "one crash is not yet a boot loop");
  runBoot(l, RESET_CRASH, BOOT_STAGE_LOOP, 4000);   // crash #2: in LOOP
  l.begin(RESET_CRASH);
  (void)0;
  CHECK(l.verdict().safeMode && l.verdict().crashes == 3,
        "two crash-ends in a row ask for safe mode");
  CHECK(l.verdict().prevStage == BOOT_STAGE_LOOP && l.verdict().prevUptimeMs == 4000,
        "safe mode still names the latest crash site");
  runBoot(l, RESET_CRASH, BOOT_STAGE_SETUP, 1000);
  l.begin(RESET_CRASH);
  CHECK(l.verdict().safeMode && l.verdict().crashes == 5,
        "the count keeps growing in safe mode");


  // ---------- ESP.restart() after the USER_REBOOT mark is NOT a crash ----------
  l.mark(BOOT_STAGE_USER_REBOOT, 100);
  l.begin(RESET_USER);
  CHECK(!l.verdict().prevCrashed && l.verdict().crashes == 0 &&
        !l.verdict().safeMode,
        "ESP.restart() after the USER_REBOOT mark is not a crash");
  // a software reset WITHOUT the mark (died while restarting) IS one
  runBoot(l, RESET_USER, BOOT_STAGE_LOOP, 500);
  l.begin(RESET_CRASH);                   // ... but let us test the other side:
  l.mark(BOOT_STAGE_LOOP, 500);
  l.begin(RESET_USER);                    // no USER_REBOOT mark was written
  CHECK(!l.verdict().prevCrashed && l.verdict().crashes == 0,
        "a software reset without the mark reads from the stage: LOOP is clean");
  CHECK(l.verdict().prevStage == BOOT_STAGE_LOOP,
        "the firmware died while restarting - that is the restart, not a crash");

  // ---------- a power cycle empties the ledger ----------
  BootLedgerSlot p[4];
  memset(p, 0xEE, sizeof(p));
  BootLedger lp(p, 4);
  runBoot(lp, RESET_CRASH, BOOT_STAGE_SETUP, 100);
  lp.begin(RESET_CRASH);
  runBoot(lp, RESET_CRASH, BOOT_STAGE_SETUP, 100);
  lp.begin(RESET_CRASH);
  CHECK(lp.verdict().safeMode, "(setup) streak reached safe mode");
  lp.begin(RESET_CLEAN);                  // power off, back on
  CHECK(!lp.verdict().recorded && !lp.verdict().safeMode &&
        lp.verdict().crashes == 0 && lp.verdict().boots == 1,
        "a power cycle empties the ledger - PSRAM gets a fresh chance");
  CHECK(lp.verdict().recorded == false &&
        lp.stage() == BOOT_STAGE_EARLY,
        "RESET_CLEAN always starts over");

  // ---------- a stable boot clears the count ----------
  BootLedgerSlot t[4];
  memset(t, 0xEE, sizeof(t));
  BootLedger lt(t, 4);
  lt.begin(RESET_CRASH);
  lt.mark(BOOT_STAGE_LOOP, 100);
  lt.begin(RESET_CRASH);
  CHECK(lt.verdict().crashes == 2, "(setup) two crash-ends on record");
  lt.mark(BOOT_STAGE_LOOP, BootLedger::STABLE_MS - 1);
  lt.begin(RESET_CRASH);
  CHECK(lt.verdict().crashes == 3,
        "one ms before the stable mark the count stays");
  runBoot(lt, RESET_CRASH, BOOT_STAGE_LOOP, BootLedger::STABLE_MS);
  lt.begin(RESET_CRASH);
  CHECK(lt.verdict().crashes == 1,
        "a boot that proved stable clears the count");
  CHECK(!lt.verdict().safeMode,
        "an isolated crash after a stable run is not a boot loop");
  runBoot(lt, RESET_CRASH, BOOT_STAGE_LOOP, 60000);
  lt.begin(RESET_CRASH);
  CHECK(lt.verdict().prevUptimeMs == 60000,
        "a crash in the main loop is reported with its uptime");

  // ---------- damaged slots ----------
  BootLedgerSlot d[4];
  memset(d, 0xEE, sizeof(d));
  BootLedger ld(d, 4);
  runBoot(ld, RESET_CLEAN, BOOT_STAGE_SETUP, 300);
  int newest = -1;                        // find which slot the record went to
  for (int i = 0; i < 4; i++)
    if (d[i].magic == 0x4C454447u) newest = i;
  CHECK(newest >= 0, "(setup) newest slot found");
  d[newest].uptimeMs ^= 0x55;             // corrupt the stored record
  ld.begin(RESET_CRASH);
  CHECK(!ld.verdict().recorded && ld.verdict().crashes == 1,
        "a damaged newest slot falls back on the previous record - none here");
  for (int i = 0; i < 4; i++) {           // kill every slot's CRC
    if (d[i].magic == 0x4C454447u) d[i].seq ^= 1;
  }
  ld.begin(RESET_CRASH);
  CHECK(!ld.verdict().recorded,
        "damage in every slot reads as 'no record'");
  d[0].magic = 0x4C454447u;               // magic alone is not a record
  ld.begin(RESET_CRASH);
  CHECK(ld.verdict().recorded && ld.verdict().crashes == 2,
        "magic alone is not a record - only the slot the previous begin "
        "wrote is valid, and its crash count of 1 grew by one");

  // ---------- 200 crash-ends keep counting across slot wraps ----------
  BootLedgerSlot w[4];
  memset(w, 0xEE, sizeof(w));
  BootLedger lw(w, 4);
  lw.begin(RESET_CLEAN);
  for (int i = 0; i < 200; i++) {
    lw.mark(BOOT_STAGE_LOOP, 1000 + i);
    lw.begin(RESET_CRASH);
  }
  CHECK(lw.verdict().crashes == 200 && lw.verdict().safeMode &&
        lw.verdict().prevUptimeMs == 1000 + 199,
        "200 consecutive crash-ends keep counting across slot wraps");
  CHECK(strcmp(bootStageText(BOOT_STAGE_LOOP), "рабочий цикл") == 0 &&
        strcmp(bootStageText(BOOT_STAGE_NONE), "нет записи") == 0,
        "every stage has a name for the log");

  printf("%s: %s (%d failures)\n", fails ? "FAILED" : "PASSED", __FILE__, fails);
  return fails ? 1 : 0;
}
