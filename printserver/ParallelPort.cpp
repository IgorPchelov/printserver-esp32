/*
 * ParallelPort.cpp - see ParallelPort.h
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#include "ParallelPort.h"

// DB25->GPIO map for the 8 data lines
static const int DATA_PINS[8] = {
  PIN_LPT_D0, PIN_LPT_D1, PIN_LPT_D2, PIN_LPT_D3,
  PIN_LPT_D4, PIN_LPT_D5, PIN_LPT_D6, PIN_LPT_D7
};

// status line detection masks
#define W_BUSY    0x01
#define W_ACK     0x02
#define W_PE      0x04
#define W_SELECT  0x08
#define W_ERROR   0x10

bool ParallelPort::selectEverWired() const {
  return (wiredMask & W_SELECT) != 0;
}

const char* lptStatusName(LptStatus s) {
  switch (s) {
    case LptStatus::ONLINE:      return "готов";
    case LptStatus::BUSY:        return "занят";
    case LptStatus::PAPER_OUT:   return "нет бумаги";
    case LptStatus::OFFLINE:     return "офлайн";
    case LptStatus::ERROR_STATE: return "ошибка принтера";
    case LptStatus::UNKNOWN:     return "принтер не подключен";
    default:                     return "принтер не подключен";
  }
}

void ParallelPort::begin() {
  for (int i = 0; i < 8; i++) {
    pinMode(DATA_PINS[i], OUTPUT);
    digitalWrite(DATA_PINS[i], LOW);
  }
  pinMode(PIN_LPT_STROBE, OUTPUT);
  digitalWrite(PIN_LPT_STROBE, HIGH);          // idle (inactive, STROBE is active-low)

  pinMode(PIN_LPT_BUSY,   INPUT);
  pinMode(PIN_LPT_ACK,    INPUT);
  pinMode(PIN_LPT_PE,     INPUT);
  pinMode(PIN_LPT_SELECT, INPUT);
  pinMode(PIN_LPT_ERROR,  INPUT);
  // Keep unwired inputs at a defined level: a floating status line slowly
  // drifts and can latch a phantom "ошибка" (ERROR pin reads LOW) hours
  // into idle. The internal pulls are weak (~45k) and lose against the
  // real printer's 5V-to-3.3V divider, so they only pin the floating
  // case. Idle-safe levels per the wiring table: BUSY low, ACK high,
  // PE low, SELECT low, ERROR high.
  pinMode(PIN_LPT_BUSY,   INPUT_PULLDOWN);
  pinMode(PIN_LPT_ACK,    INPUT_PULLUP);
  pinMode(PIN_LPT_PE,     INPUT_PULLDOWN);
  pinMode(PIN_LPT_SELECT, INPUT_PULLDOWN);
  pinMode(PIN_LPT_ERROR,  INPUT_PULLUP);

  pinMode(PIN_LPT_INIT, OUTPUT);
  digitalWrite(PIN_LPT_INIT, HIGH);            // inactive (INIT is active-low)
  pinMode(PIN_LPT_SELECTIN, OUTPUT);
  digitalWrite(PIN_LPT_SELECTIN, LOW);         // asserted: host requests printer online
  pinMode(PIN_LPT_AUTOFD, OUTPUT);
  digitalWrite(PIN_LPT_AUTOFD, HIGH);          // inactive (no forced LF)

  // Detect which status lines are physically wired: a line that never changes
  // from its power-up floating level during 30 ms of sampling is considered
  // floating. Floating inputs on ESP32-S3 usually read LOW (with GPIO47/48
  // having internal pull-ups), so we treat a stuck line as "not wired" only
  // if it also does not react to the printer being idle.
  uint8_t seen = 0;
  for (int i = 0; i < 30; i++) {
    if (digitalRead(PIN_LPT_BUSY)   == HIGH) seen |= W_BUSY;   // BUSY high while idle is odd but record it
    if (digitalRead(PIN_LPT_ACK)    == LOW)  seen |= W_ACK;
    if (digitalRead(PIN_LPT_PE)     == HIGH) seen |= W_PE;
    if (digitalRead(PIN_LPT_SELECT) == HIGH) seen |= W_SELECT;
    if (digitalRead(PIN_LPT_ERROR)  == LOW)  seen |= W_ERROR;
    delayMicroseconds(1000);
  }
  wiredMask = seen;

  // Pull-up/down guidance: with divider resistors installed a missing printer
  // must read: BUSY=LOW(=not busy), ACK=HIGH, PE=LOW, SELECT=LOW, ERROR=HIGH.
  // We bias the perception: if SELECT is not high at boot -> printer offline or absent.
  debStatus = rawStatus();
}

LptStatus ParallelPort::rawStatus() {
  // Only trust a status line that was seen wired at boot: a line the LPT
  // connector left floating (board on a desk with no printer/cable) must
  // not fake a printer into existence via a stray high level. A printer
  // that is really connected drives all five lines, so "SELECT wired AND
  // high" is the honest test of a present printer; everything unwired
  // reads as not asserted.
  bool err  = lineWired(W_ERROR)  && (digitalRead(PIN_LPT_ERROR)  == LOW);
  bool pe   = lineWired(W_PE)     && (digitalRead(PIN_LPT_PE)     == HIGH);
  bool sel  = lineWired(W_SELECT) && (digitalRead(PIN_LPT_SELECT) == HIGH);
  bool busy = lineWired(W_BUSY)   && (digitalRead(PIN_LPT_BUSY)   == HIGH);
  // 2.4.16 (field report): divider pack installed, NO printer on the DB25.
  // The 20k legs hold every line at its passive level - and on ERROR and
  // ACK (the only lines whose ACTIVE level is LOW) the 20k-to-GND beats
  // the weak internal pull-up (~45k), so ERROR sits near 1.0 V and READS
  // LOW: 2.4.15 reported "ошибка принтера" about an empty connector, and
  // lifting the dividers' GND wire "fixed" it (ERROR floated back HIGH).
  // The divider pack itself proves no printer is there: SELECT, BUSY and
  // PE can never assert without one driving them (their passive level is
  // the pull-down one, and the internal pulls only reinforce it). So an
  // ERROR assertion only counts as a REAL error when the port has ever
  // seen life on a HIGH-active line (SELECT/BUSY/PE sticky in wiredMask,
  // self-healed by poll() even when the printer powers up after the ESP);
  // ERROR "asserted" on an otherwise dead port is the pull-down artifact
  // of the missing printer - honest answer: "не подключен".
  bool everAlive = lineWired(W_SELECT) || lineWired(W_BUSY) || lineWired(W_PE);
  // 2.4.17 (field report 2): the printer ran out of paper, its PE line
  // went high - but the panel said "ошибка принтера", and pulling the
  // last sheet the panel STILL said error while the printer's own lamp
  // showed nothing: ERROR low was being read at its "empty-socket"
  // divider level (the same 2.4.16 artifact, now WITH the printer
  // present) and, being checked FIRST, it masked the genuine PE high.
  // Two changes: (a) PE outranks ERROR - paper-out is the more specific
  // operator action and the only one a divider pack can NEVER fake
  // (HIGH-active, the pack pulls it down); (b) an ERROR that reads low
  // on a port whose ONLY life was PE is treated as the artifact it is -
  // wiredMask[ERROR] never sticks (open-collector pulses), so a real
  // error on a live printer is "printer seen SELECT or BUSY at least
  // once", which selectEverWired()||BUSY covers.
  if (pe)             return LptStatus::PAPER_OUT;
  if (err && !everAlive) return LptStatus::UNKNOWN;
  if (err)            return LptStatus::ERROR_STATE;
  if (!sel)           return LptStatus::OFFLINE;
  if (busy)           return LptStatus::BUSY;
  return LptStatus::ONLINE;
}

bool ParallelPort::isAccepting() {
  // 2.4.17: the ERROR check is "line reads HIGH", not "was not asserted" -
  // with the divider pack and no printer the ERROR node sits ~1.0 V (the
  // 20k leg beats the ~45k internal pull-up) and reads LOW, which used to
  // fail isAccepting() on a dead port; the quiet-port fast path and the
  // writeByteBudget() pre-checks keyed off the same artifact. A port that
  // has never seen life cannot be "not accepting a byte" - it has no
  // printer at all. Guard the ERROR/PE terms the same way rawStatus()
  // does: only a live port can refuse bytes.
  bool everAlive = lineWired(W_SELECT) || lineWired(W_BUSY) || lineWired(W_PE);
  bool err = lineWired(W_ERROR)  && digitalRead(PIN_LPT_ERROR)  == LOW
             && everAlive;       // artifact on a dead port must not block
  bool pe  = lineWired(W_PE)     && digitalRead(PIN_LPT_PE)     == HIGH;
  return lineWired(W_SELECT) && digitalRead(PIN_LPT_SELECT) == HIGH
      && digitalRead(PIN_LPT_BUSY) == LOW
      && !err && !pe;
}

void ParallelPort::resetPrinter() {
  digitalWrite(PIN_LPT_INIT, LOW);
  delayMicroseconds(100);            // printer needs >= 50 us (IEEE 1284)
  digitalWrite(PIN_LPT_INIT, HIGH);
  delay(10);                          // printer re-initialises its I/F
}

// Budget write (2.4.2): the ONLY byte transfer this firmware uses. When the
// printer stays busy for the whole budget it returns TIMEOUT *without
// strobing* - the caller retries the same byte after servicing the panel
// (web, mDNS, OLED, LED). This is what keeps loop() responsive during long
// page-feed busy periods and, on a hung-BUSY emulator, turns a two-minute
// total freeze into "printing, but no data goes out" with the web UI alive.
// (The 2.4.1-and-earlier blocking writeByte() twin was removed in 2.4.6:
// after the non-blocking engine landed, no caller remained - only the
// dead feedByteToLpt() wrapper in printserver.ino referenced it.)
//
// 2.4.7 QUIET-PORT FAST PATH: a "printer" that latches neither BUSY nor ACK
// (the user's emulator: only 3.3 V on SELECT) paid the LPT_IDLE_ACCEPT_US
// acceptance wait on EVERY byte - a ~1 ms/byte crawl that made a 200 KB job
// take minutes and looked exactly like a hang. The port tracks how many
// consecutive bytes went by with ZERO handshake reaction (quietStreak);
// once the streak proves the sink is passive, writeByteBudget stops waiting
// for a handshake AT ALL and strobes bytes back-to-back (LPT_QUIET_FAST_US
// gap - still way above the IEEE 1284 minimum strobe cycle, so a slow but
// live printer that misses one edge mid-stream keeps receiving correctly).
// Any handshake line movement (BUSY edge / ACK pulse) resets the streak,
// returning the port to the full contract. A REAL printer always toggles
// BUSY within ~0.5 us of STROBE, so it never crosses the streak threshold.
ParallelPort::WriteResult ParallelPort::writeByteBudget(uint8_t b, uint32_t budgetMs) {
  uint32_t start = millis();
  bool selLow = false;
  uint32_t selLowSince = 0;
  // 2.4.8: BUSY already HIGH when we come in means a live printer is
  // claiming busy BEFORE our strobe - the strongest "not passive" signal
  // there is. Reset the quiet streak so a momentarily floating read can
  // not keep the port in fast-back-to-back mode across a real busy.
  if (digitalRead(PIN_LPT_BUSY) == HIGH) quietStreak = 0;
  while (!isAccepting()) {
    // 2.4.17: PE still aborts (paper-out is HIGH-active - only a real
    // printer can raise it), but a LOW-reading ERROR only aborts on a
    // port that has seen life (everAlive); the divider artifact on a
    // dead port would "deselect" every byte and stall a quiet-port
    // emulator that was printing fine (isAccepting() now clears it too).
    if (digitalRead(PIN_LPT_PE) == HIGH) return WriteResult::DESELECTED;
    {
      bool everAlive = (wiredMask & (W_SELECT | W_BUSY | W_PE)) != 0;
      if (digitalRead(PIN_LPT_ERROR) == LOW && everAlive)
        return WriteResult::DESELECTED;    // genuine error on a live port
    }
    if (digitalRead(PIN_LPT_SELECT) == HIGH) {
      selLow = false;
    } else if (!selLow) {
      selLow = true; selLowSince = millis();
    } else if (millis() - selLowSince >= 1000) {
      return WriteResult::DESELECTED;      // deselected for a solid second
    }
    if (millis() - start > budgetMs) return WriteResult::TIMEOUT;
    delayMicroseconds(20);
  }
  // ready: strobe the byte out (setup/hold times from the writeByte path)
  for (int i = 0; i < 8; i++) digitalWrite(DATA_PINS[i], (b >> i) & 1);
  delayMicroseconds(T_DS_SETUP_US);
  digitalWrite(PIN_LPT_STROBE, LOW);
  delayMicroseconds(T_STROBE_LOW_US);
  digitalWrite(PIN_LPT_STROBE, HIGH);
  // Quiet-port fast path (2.4.7): CONFIRMED passive sink - no BUSY edge, no
  // ACK pulse for LPT_QUIET_STREAK bytes in a row. Strobing back-to-back
  // (one fast gap) instead of paying the acceptance wait per byte.
  if (quietStreak >= LPT_QUIET_STREAK) {
    quietStreak++;
    delayMicroseconds(LPT_QUIET_FAST_US);
    return WriteResult::OK;
  }
  // BUSY rose-and-fell / ACK seen / timeout - same acceptance wait as
  // writeByte. The timeout is ACCEPTANCE-granular: on a real printer BUSY
  // rises within ~0.5 us of STROBE and falls when the byte is stored, so
  // the wait ends on the falling edge long before the cap. On a sink that
  // NEVER latches BUSY nor pulses ACK (a plain emulator, some Arduinos),
  // the old 10 ms cap burned the FULL 10 ms on EVERY byte - a 174 KB page
  // took half an hour and the user rebooted the box (2.4.4 field report).
  // New behaviour: wait up to T_ACCEPT_MS for a real handshake; if the
  // port showed NO activity at all (no BUSY edge, no ACK), it is such a
  // sink - accept the byte immediately instead of parking 10 ms per byte.
  // A port that DID handshake once keeps the full window for later bytes.
  uint32_t tAccept = millis();
  bool sawBusy = false;
  bool ackSeen = false;                   // ACK is a low pulse; sample-level detect
  while (true) {
    bool busy = digitalRead(PIN_LPT_BUSY) == HIGH;
    if (busy) sawBusy = true;
    if (digitalRead(PIN_LPT_ACK) == LOW) ackSeen = true;
    if (sawBusy && !busy) break;                            // BUSY rose and fell: accepted
    if (!sawBusy && digitalRead(PIN_LPT_ACK) == LOW) break; // very fast printer: ACK already
    if (millis() - tAccept > T_ACCEPT_MS) break;
    // interface never reacted so far: an idle-line sink will never accept;
    // do not burn the acceptance window on it every byte (2.4.4+)
    if (millis() - tAccept > 1 && !sawBusy && !ackSeen) {
      // 2.4.7: total silence past the 1 ms mark - count the byte onto the
      // streak; crossing the threshold flips the port into the fast path
      // above until some handshake line moves again.
      quietStreak++;
      break;
    }
  }
  if (sawBusy || ackSeen) quietStreak = 0;  // live printer: full contract back
  return WriteResult::OK;
}

ParallelPort::WriteResult ParallelPort::writeBlockBudget(
    const uint8_t* buf, size_t len, uint32_t budgetMs, size_t* doneOut) {
  // 2.6.1 (field report 10): whole-run transfer. Calling writeByteBudget()
  // per byte would re-run the full acceptance wait + strobe round trip
  // (~80-120 us each on a live printer) - 259 000 of them per Android
  // page burned ~30 s of pure ceremony; the raw 9100 path (far less
  // per-byte overhead) printed the same data ~1.5x faster. Here the run
  // shares ONE budget: each byte is still strobed + confirmed (quiet fast
  // path, BUSY-fell or ACK - a live printer's BUSY-fall gates the next
  // strobe, the contract did not get weaker), but the run stops for the
  // panel the moment the budget expires with bytes still queued.
  if (doneOut) *doneOut = 0;
  if (!buf || !len) return WriteResult::OK;
  uint32_t start = millis();
  size_t done = 0;
  while (done < len) {
    // wait for acceptance with the REMAINING run budget (not a fresh
    // per-byte one): a printer busy across the whole budget ends the
    // run with the prefix already sent, and the caller retries buf+done
    uint32_t left = (uint32_t)(budgetMs) - (millis() - start);
    ParallelPort::WriteResult r = writeByteBudget(buf[done], left);
    if (r == WriteResult::OK) {
      done++;
      if (doneOut) *doneOut = done;
      continue;
    }
    // TIMEOUT (budget out) / DESELECTED: prefix already counted in *done;
    // the caller resumes from buf+done after the panel slice
    return r;
  }
  return WriteResult::OK;
}

void ParallelPort::poll() {
  // Self-healing wiring mask: a line asserting its active level IS driven
  // by a real printer, so mark it wired from now on. A floating line,
  // biased by the internal pulls, can never assert - so "no line has ever
  // asserted" honestly means "no printer on the port". This also recovers
  // when the printer is powered on AFTER the ESP (boot sampling misses it).
  if (digitalRead(PIN_LPT_SELECT) == HIGH) wiredMask |= W_SELECT;
  if (digitalRead(PIN_LPT_BUSY)   == HIGH) wiredMask |= W_BUSY;
  if (digitalRead(PIN_LPT_PE)     == HIGH) wiredMask |= W_PE;
  if (digitalRead(PIN_LPT_ERROR)  == LOW)  wiredMask |= W_ERROR;
  if (digitalRead(PIN_LPT_ACK)    == LOW)  wiredMask |= W_ACK;
  // A status line moving at all is a live printer: keep the quiet-port
  // fast path (writeByteBudget, 2.4.7) OFF while any line actually moves.
  if (digitalRead(PIN_LPT_BUSY) != quietBusyLast ||
      digitalRead(PIN_LPT_ACK)  != quietAckLast) {
    quietStreak = 0;
  }
  quietBusyLast = digitalRead(PIN_LPT_BUSY);
  quietAckLast  = digitalRead(PIN_LPT_ACK);
  LptStatus s = rawStatus();
  if (s != debStatus) {
    debStatus = s;
    if (onStatusChange) onStatusChange(s);
  }
}

LptStatus ParallelPort::status() {
  return debStatus;
}
