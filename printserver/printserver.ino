/*
    This file is part of printserver-esp8266.

    printserver-esp8266 is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    printserver-esp8266 is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with printserver-esp8266.  If not, see <http://www.gnu.org/licenses/>.
*/

/*
  * printserver.ino - ESP32-S3 generic LPT/Centronics WiFi print server.
  * Port of gianluca-nitti/printserver-esp8266 (GPLv3), heavily reworked.
  *
 * Features:
 *  [done] direct LPT drive w/ full status lines, OLED, WiFi/AP+web setup,
 *         spool queue on LittleFS, Raw 9100, mDNS advertizing, IPP 1.1
 *         Get-Printer-Attributes / Validate-Job / Print-Job;
 *         PWG-raster (Android native print) decoded and converted to PCL
 *         at print time (PwgToPcl.h); raw PCL/PJL jobs pass through;
 *         OTA firmware update from the web panel (/update, dual app slots).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <Update.h>                     // OTA: write the uploaded bin into the
#include <esp_system.h>                // 2.5.3 flight recorder: esp_reset_reason()
#include <esp_ota_ops.h>              // 2.6.12: esp_ota_get_app_description()
// 2.5.3 flight recorder: the ledger's ESP32 glue (PSRAM gate + the one
// instance) lives in BootGate.cpp so the Arduino prototype generator
// cannot touch the extern "C" linker hook it needs.
                                        // idle app slot, then reboot into it
#include "config.h"
#include "ParallelPort.h"
#include "StatusDisplay.h"
#include "StatusLed.h"
#include "PrintQueue.h"
#include "NetService.h"
#include "PwgToPcl.h"
#include "PrintEngine.h"   // 2.6.19: the engine loop as a host-tested module
#include "WebPages.h"
#include "IppBody.h"
#include "IppRequest.h"    // 2.6.25: request-side IPP parse (host-tested)
#include "LogRing.h"
#include "BootLedger.h"
#include "BootGate.h"

ParallelPort lpt;
StatusDisplay display;
StatusLed led;
PrintQueue queue;
NetService net;

// ---------------- debug log ring (2.4.8, user request) ----------------
// Every log line the firmware prints goes through logf()/logln(): it lands
// BOTH on serial (when a monitor is attached) and in this RAM ring, which
// /log and the index page serve as plain text - the user tested without a
// monitor ("Arduino IDE: не подключено") and could not see why a job was
// stuck. 4 KB static, no allocation; see LogRing.h for the design notes.
// NOTE: hand-written prototypes below - the Arduino .ino preprocessor
// inserts ITS generated prototypes right after the first #include block,
// which lands BEFORE `enum class EngineState` (defined further down with
// the print engine). A generated `UiState uiFor(EngineState);` there
// breaks the build ("EngineState was not declared"), so uiFor() keeps an
// explicit prototype next to the enum instead.
// 53-91: the debug log ring. 2.5.1: 8 KB (see LogRing.h) and, right below
// it, logTechHeader() - the user asked for the box's technical identity at
// the TOP of every log fetch: version, chip, PSRAM, heap, spool mode.
LogRingT<8192> logRing;
// The tech header, re-usable by the /log handler (it prepends the header
// on every fetch so it survives ring eviction). Built once at boot, kept
// in a String (statically sized well under a KiB).
String techHeader;
void logTechHeader();                      // fills techHeader + logs it
void logln(const String& s);              // String overload (defined below)
void logf(const char* fmt, ...);          // printf-style log line
// 2.6.5 (field report 14, user request): every log line starts with the
// wall-clock MOMENT it was printed, [ЧЧ:ММ:СС] of the box's uptime (no
// RTC/NTP on this hardware - millis() since boot is the only honest
// clock, and it is exactly what correlating two log streams needs: the
// user's terminal log vs the web journal now line up line-for-line).
// Serial AND the web ring get the SAME prefix, so both views of the log
// are byte-identical from now on (minus the Arduino-core [E] lines the
// core prints straight to Serial - those bypass this logger by design).
static String logTimePrefix() {
  uint32_t ms = millis();
  uint32_t s = ms / 1000;
  char buf[14];
  snprintf(buf, sizeof(buf), "[%02u:%02u:%02u] ",
           (unsigned)((s / 3600) % 100), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
  return String(buf);
}
void logln(const String& s) {             // String overload
  String t = logTimePrefix() + s;        // timestamped copy for BOTH sinks
  Serial.println(t);
  logRing.append(t.c_str(), t.length());
}
void logf(const char* fmt, ...) {
  char body[288];                        // 2.6.10: 176 -> 288. The 176-byte
                                        // cap cut the boot line (205 bytes of
                                        // UTF-8) mid-word; 288 fits every
                                        // line we ship with room for the
                                        // [13] time prefix, still capped.
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(body, sizeof(body), fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > (int)sizeof(body) - 1) n = (int)sizeof(body) - 1;
  // 2.6.10 (field report 19, "иероглиф после запро"): the body buffer is
  // 176 bytes and the boot line is ~205 bytes of UTF-8 (Cyrillic = 2 bytes
  // per char), so vsnprintf cut MID-CHARACTER - the /log first line ended
  // with half a Cyrillic letter and the browser rendered the stray lead
  // byte as a mojibake glyph. Truncation still happens (the ring line is
  // bounded), but now on a CHARACTER boundary: back off while the last
  // byte is a UTF-8 continuation byte (0b10xxxxxx) or would start an
  // overlong sequence the buffer cannot finish. body[0] is always ASCII
  // ("["), so the loop terminates.
  while (n > 0 && ((unsigned char)body[n - 1] & 0xC0) == 0x80) n--;
  // 2.4.9: strip ONE trailing '\n' before Serial/append. Every logf() call
  // site carries "\n" at the end of their format string (println habit), while
  // LogRing::append() adds its own '\n' per line - the ring stored "\n\n"
  // and the web "Журнал" showed every line followed by a BLANK line
  // (the user's 2.4.9 report: "почему лог выводится через строчку, то
  // пустая, то с данными"). Serial keeps its newline from println().
  if (n > 0 && body[n - 1] == '\n') n--;
  body[n] = 0;
  String t = logTimePrefix() + body;     // 2.6.5: same prefix both sinks
  Serial.println(t);
  logRing.append(t.c_str(), t.length());
}

size_t fsTotal = 0;

// ---------------- flight recorder (2.5.3, field report 6) ----------------
// See BootLedger.h / BootGate.cpp for the mechanism. In short: the box
// keeps a CRC-protected record in RTC_NOINIT memory (kept across every
// reset except power loss) of how far the current boot has got. The next
// boot reads it and learns whether the previous one died, WHERE, and
// after how long - the evidence field report 6 could not capture because
// no serial monitor was attached. Two crash-ends in a row = SAFE MODE:
// PSRAM stays out of the heap (BootGate.cpp) and the spool runs
// flash-direct, the configuration 2.4.17 proved on this box. A power
// cycle empties the record; a reboot asked for never counts as a crash.
//
// Why the 2.5.2 watchtower never fired: it counted boots in RTC_DATA_ATTR
// variables, which the start-up code restores from flash at EVERY boot -
// the counter was 1 again each time. And both crashes it was meant to
// survive were bugs of ours, not faults of the board:
//   2.5.1 - the /log handler copied the ring into an 8193-byte array on
//           the Arduino loop task's stack. That stack is 8192 bytes
//           (CONFIG_ARDUINO_LOOP_STACK_SIZE) and the panel polls /log
//           every 2 s: the first poll after WiFi came up crashed the box,
//           and the open browser tab repeated the request after every
//           reboot (the boot loop with the LED reaching CONNECTED each
//           time).
//   2.5.2 - psramVerify() read PSRAM at SOC_EXTRAM_DATA_LOW (0x3D000000).
//           The core registers an 8 MiB PSRAM at 0x3E000000 - size, i.e.
//           0x3D800000 (disassembly of esp_spiram_add_to_heapalloc in the
//           shipped 2.5.2 image), so the probe read where nothing is
//           mapped: cache error, a panic handler that can only spin, and
//           the task-watchdog reset. PSRAM is now tested only through
//           memory the heap really handed out (PrintQueue::selfTestRamSpool).
bool ramSpoolDisabled = false;   // safe mode or a failed stage test: no RAM stages
bool psramVerified = false;      // the stages held the pattern test (header)
uint32_t psramTestMs = 0;        // how long that test took
const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "включение питания";
    case ESP_RST_SW:       return "программный перезапуск (ESP.restart)";
    case ESP_RST_PANIC:    return "перезагрузка после сбоя (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT: return "таймер контроля зависания (WDT)";
    case ESP_RST_WDT:      return "внешний WDT/пиновый";
    case ESP_RST_BROWNOUT: return "провал питания (brownout)";
    case ESP_RST_DEEPSLEEP:return "выход из сна";
    case ESP_RST_SDIO:     return "SDIO-сброс";
    default:                return "неясная причина";
  }
}
// The boot report: what the ledger knows about the previous boot. Goes
// out FIRST in setup(), before anything that could crash again.
void bootReport() {
  const BootLedger::Verdict& v = bootLedger().verdict();
  if (!v.recorded) {
    logf("[boot] записи о предыдущей загрузке нет (%s), загрузка #1\n",
         resetReasonText());
    return;
  }
  if (v.prevCrashed) {
    logf("[boot] ПРЕДЫДУЩАЯ ЗАГРУЗКА ОБОРВАЛАСЬ: стадия \"%s\", %lu мс\n",
         bootStageText(v.prevStage), (unsigned long)v.prevUptimeMs);
    logf("[boot] причина сброса: %s, аварий подряд: %u%s\n",
         resetReasonText(), (unsigned)v.crashes,
         v.safeMode ? " - ЗАЩИТА: ОЗУ-спул отключён, приём идёт во флэш (режим 2.4.17)" : "");
  } else {
    logf("[boot] загрузка #%u (%s), предыдущая завершилась штатно на стадии \"%s\"\n",
         (unsigned)v.boots, resetReasonText(), bootStageText(v.prevStage));
  }
}

// PSRAM is no longer probed raw (see the 2.5.3 note above); the stages
// the heap hands out are pattern-tested in setup() through
// PrintQueue::selfTestRamSpool() instead.

// ---------------- tech header (2.5.1, user request) ----------------
// The user's ask: "ещё ты хотел добавить в Лог версию прошивки. Думаю в
// начале лога нужна вся техническая информация" - every /log fetch should
// START with the box's identity, not mid-story chatter. Built ONCE after
// the queue is up (PSRAM known), then:
//  - logged to the ring at boot (visible in serial too);
//  - PREPENDED by the /log handler on every fetch - ring eviction can
//    never hide it again (log5: the 4 KB ring had already lost the boot
//    banner by the time the user opened /log, and the log looked like it
//    began nowhere).
void logTechHeader() {
  techHeader = String(FIRMWARE_NAME) + " " + FIRMWARE_VERSION + "\n";
  // 2.6.12 (field report 21): the build's identity. The field box runs a
  // REBUILT-from-source image (their Arduino IDE toolchain), not my
  // shipped .bin - two field panics printed ELF SHAs that match neither
  // my shipped bins nor my local build, and every crash decode against
  // my ELF was garbage because of it. From now on the panic line "ELF
  // file SHA256: XXXX..." can be compared against THIS line's sha:
  // match -> my build, no match -> a foreign rebuild (and a crash in it
  // is not decodable by me). The ESP-IDF exposes the embedded sha via
  // esp_app_get_description()->app_elf_sha256 (8 bytes shown, the same
  // truncation the panic handler prints).
  {
    const esp_app_desc_t* app = esp_ota_get_app_description();
    char sha[17];
    for (int i = 0; i < 8; i++) snprintf(sha + 2 * i, 3, "%02x", app->app_elf_sha256[i]);
    techHeader += String("билд: sha256 ") + String(sha) + "\n";
  }
  techHeader += String("чип: ") + ESP.getChipModel() +
                " rev." + String(ESP.getChipRevision()) +
                ", флэш " + String((ESP.getFlashChipSize() + 524287) / 1048576) + " МБ";
  techHeader += ", PSRAM " + String(psramFound() ?
                String((ESP.getPsramSize() + 524287) / 1048576) + " МБ" : String("нет"));
  techHeader += "\n";
  techHeader += "режим спула: ";
  if (queue.ramSpoolActive())
    // 2.6.15: hybrid - RAM-first with an honest overflow note (the
    // flash tail); the mode line must match what the box really does.
    techHeader += "ОЗУ " + String((queue.ramSpoolBytes() + 1023) / 1024) + " КБ x "
                + String(queue.ramSpoolSlots()) + " слота + перелив хвоста на флэш";
  else
    techHeader += ramSpoolDisabled ?
                String("флэш напрямую (защита после двух аварий подряд)") :
                String("флэш напрямую (PSRAM не найден)");
  techHeader += String("\n");
  techHeader += "ОЗУ кучи: " + String(ESP.getHeapSize() / 1024) + " КБ, свободно "
                + String(ESP.getFreeHeap() / 1024) + " КБ";
  techHeader += ", спул-флэш " + String(fsTotal / 1024) + " КБ из "
                + String((size_t)LittleFS.totalBytes() / 1024) + " КБ\n";
  // 2.5.2 flight-recorder lines: why did the PREVIOUS boot end, and what
  // does this boot think of its PSRAM. A boot loop reads here as
  // "перезагрузка после сбоя" + "ЦИКЛ ПЕРЕЗАГРУЗОК" - the evidence the
  // field report could not capture (no serial monitor attached).
  const BootLedger::Verdict& v = bootLedger().verdict();
  techHeader += String("самописец: загрузка #") + String((unsigned)v.boots)
                + ", аварий подряд " + String((unsigned)v.crashes) + "\n";
  techHeader += String("предыдущая загрузка: ");
  if (v.recorded && v.prevCrashed)
    techHeader += String("ОБОРВАЛАСЬ на стадии \"") + bootStageText(v.prevStage)
                + String("\", проработала ") + String((unsigned)v.prevUptimeMs) + " мс";
  else if (v.recorded)
    techHeader += String("завершилась штатно на стадии \"")
                + bootStageText(v.prevStage) + "\"";
  else
    techHeader += "нет записи";
  techHeader += "\n";
  if (psramFound())
    techHeader += String("PSRAM: ") + (v.safeMode ?
                String("обнаружен, отключён защитой (две аварии подряд)") :
                psramVerified ?
                String("проверка пройдена за ") + String((unsigned)psramTestMs) + " мс" :
                String("проверка ПРОВАЛЕНА (") + String(queue.ramTestFail()) + ")") + "\n";
  // 2.5.4 (field report 7, "экран не работает"): the OLED probe ran in
  // display.begin() (a real I2C ACK check at 0x3C, see StatusDisplay.cpp)
  // and the header carries its verdict, so the FIRST /log after boot
  // answers "where is my screen" - found + address, or the exact wiring
  // suspects. u8g2's own begin() would swallow the failure silently.
  techHeader += String("экран: ") + (display.ok() ?
                String("подключён (") + display.statusText() + ")" :
                String("НЕ НАЙДЕН - ") + display.statusText()) + "\n";
  // into the ring + serial, so even a raw serial session sees it
  int last = 0;
  while (last < (int)techHeader.length()) {
    int nl = techHeader.indexOf('\n', last);
    String l = techHeader.substring(last, nl < 0 ? (int)techHeader.length() : nl);
    if (l.length()) logln("[i] " + l);
    if (nl < 0) break;
    last = nl + 1;
  }
}

// ---------------- spool capacity hint (2.4.8) ----------------
// REAL mounted size of the littlefs partition, read once at boot. The web
// "Спул ... из N" hint used the compile-time LITTLEFS_TOTAL guess, which
// read 8064 КБ on a 16 MB board and confused the user ("у нас esp вроде
// 16384"). totalBytes() is what littlefs actually mounted, so the hint
// always matches the partition table; a boot line states it once.

// ---------------- raw 9100 (JetDirect) ----------------
// Spool slots shared by ALL inbound protocols: the raw 9100 accept loop AND
// the IPP Print-Job handler pick their slot from the same rawActive[] array,
// while the queue itself (PrintQueue) carries MAX_CONCURRENT_JOBS writers.
// Hardcoding 2 here left slots 2..3 of the queue unreachable and made IPP
// refuse a job whenever both raw slots were busy, despite spare capacity.
#define MAX_RAW_CLIENTS MAX_CONCURRENT_JOBS
WiFiServer rawServer(RAW_PORT);
WiFiClient rawClients[MAX_RAW_CLIENTS];
bool rawActive[MAX_RAW_CLIENTS];
// 2.4.0 lazy spool: true once the slot's first byte opened the spool file.
// A raw connection that never sends (Android printer probing) stays at
// false and leaves no .tmp behind.
bool rawSpooled[MAX_RAW_CLIENTS] = {false};
// last time each raw slot saw a byte. A slot whose client goes silent for
// RAW_IDLE_TIMEOUT_MS (crashed sender / half-open TCP that never FINs) is
// reaped below - without this, four such ghosts wedge every slot and the
// box stops accepting jobs until rebooted.
uint32_t rawLastByte[MAX_RAW_CLIENTS] = {0};
// 2.4.9: last byte count the [raw] "приято N" announce line was printed at
// (per slot). Reset when a slot starts spooling - see the first-byte branch.
uint32_t rawAnnounced[MAX_RAW_CLIENTS] = {0};
// 2.6.8: partial sniff prefix of a slow-drip raw connection (the 5-byte
// HTTP/PDF gate needs the first bytes; a peer that trickles 1-2 bytes per
// pass parks them here until the window is full or the reaper drops it).
uint8_t rawSniffBuf[MAX_RAW_CLIENTS][5];
uint8_t rawSniffLen[MAX_RAW_CLIENTS] = {0};

// ---------------- HTTP (status + wifi setup) ----------------
WiFiServer httpServer(HTTP_PORT);

// ---------------- IPP ----------------
WiFiServer ippServer(IPP_PORT);

// ---------------- print engine ----------------
enum class EngineState { IDLE, RECEIVING, PRINTING };
EngineState engState = EngineState::IDLE;
UiState uiFor(EngineState e);             // explicit prototype: the .ino
                                         // preprocessor would insert its
                                         // generated one before this enum
                                         // (see the log-ring note above)
uint32_t printBytes = 0;
// Size of the file the engine is printing NOW (2.4.9). The "Печатано байт"
// row showed a bare counter the user could not map to anything ("странное
// поле, которое непонятно что и зачем выводит"); the row now reads
// "напечатано A из Б (N%)" - Б is THIS size, captured at the job boundary
// from the reader's File::size() so it stays correct even while the queue
// directory mutates around it. 0 = unknown (engine idle).
uint32_t engineJobBytes = 0;
// 2.4.10: a raw slot's socket was closed by the PEER (FIN received /
// _connected() false) while rawActive[] is still true. Set by the guard at
// the top of the raw pump when a slot's WiFiClient turns false; consumed by
// reapRawSlot() in the SAME loop() pass - the reaper no longer relies on
// rawClients[i] staying true to run at all (see reapRawSlot for the whole
// story: both 2.4.9 closures died behind the `if (!rawClients[i]) continue`
// guard).
bool rawDead[MAX_RAW_CLIENTS] = {false};
// Bytes RECEIVED by the spool for the job currently being received (2.4.7).
// While a Windows socket print drips its 168 KB over minutes, the badge and
// the [dbg] line show THIS counter - "ПРИЁМ ДАННЫХ · 0 байт" made the user
// believe nothing was arriving (printBytes is honestly 0 until the engine
// starts printing). One counter per box, not per slot: the display path
// only renders it while engState == RECEIVING, and the spoolers finalize
// jobs sequentially anyway; a second concurrent sender would show a merged
// count - honest enough for a progress indicator.
uint32_t recvBytes = 0;
// 2.4.15: the TOTAL the receiving line can promise ("Загрузка А из Б").
// IPP announces it up front (Content-Length of the whole HTTP body); the
// spool loop sets it once at start from the BodyStream stats so the OLED
// line reads "Загрузка 1.2 из 3 МБ" from the first second. A raw 9100
// socket announces nothing - stays 0 and the line degrades to the honest
// running count ("Загрузка 503 КБ..."). Cleared when the job finalizes.
uint32_t recvTotal = 0;
// 2.4.11: FROZEN numerator for a finished PWG job. At completion the
// engine used to drop pwgActive first, so the panel/badge/[dbg] numerator
// flipped from the INPUT position (pwg.inputFed(), <= the job size) to the
// PCL OUTPUT count (printBytes, ~6x the input) while the denominator stayed
// the job size - the status row read "1.0 МБ из 304 КБ (356%)" right after
// a perfect print. The completion path now latches the input position
// here; every display site quotes max(pwgActive ? inputFed : printBytes,
// lastPwgFed) so a finished job keeps its honest 100%.
uint32_t lastPwgFed = 0;
UiState uiFor(EngineState e) {
  return e == EngineState::RECEIVING ? UiState::RECEIVING :
         e == EngineState::PRINTING  ? UiState::PRINTING  :
         (net.isAp() ? UiState::AP_MODE : UiState::CONNECTED);
}

// Deferred-write outcome for the non-blocking engine loop: OK went to the
// port, TIMEOUT means "printer busy the whole budget - byte NOT sent",
// DESELECTED means "printer gone/offline - stop trying".

// One byte of RAW job data -> LPT, non-blocking flavour (2.4.2). On TIMEOUT
// the byte is pushed back and retried in a later loop() pass; on
// DESELECTED the whole job is held (printer offline, wait for SELECT) or
// dropped (nothing ever wired). Long-busy waits no longer freeze loop():
// the panel (web/mDNS/OLED/LED) is serviced between single-byte retries.
// INIT recovery lives in tryInitRecovery() with its own rate limit - a
// hung printer must not be hammered with reset pulses every 20 ms budget.
ParallelPort::WriteResult feedByteBudget(uint8_t b, uint32_t budgetMs) {
  return lpt.writeByteBudget(b, budgetMs);
}

// INIT-pulse recovery for a byte that exhausted its write budget with the
// printer SELECTED but not accepting (hung interface, not page-feed busy).
// Rate-limited to one pulse per LPT_INIT_RETRY_MS: the pulse resets the
// printer's interface logic (IEEE 1284: >= 50 us) and a REAL printer mid-
// page must not be reset-stormed - one pulse, then minutes of patience.
// Returns true when the pulse was actually given (caller retries the byte
// immediately after; the pulse itself often unhangs BUSY).
bool tryInitRecovery(uint8_t& heldByte) {
  static uint32_t lastInit = 0;
  if (millis() - lastInit < LPT_INIT_RETRY_MS) return false;
  lastInit = millis();
  (void)heldByte;                     // diagnostic hook: which byte stalls
  lpt.resetPrinter();
  return true;
}

// ---- BOOT button: hold BTN_HOLD_MS to force the configuration AP --------
// Polled in loop() and in the blocking-connect pumps (net.waitConnected /
// net.connectTo), so the button also works while the box is stuck joining
// a bad network - exactly when the user needs it most.
uint32_t btnDownSince = 0;          // 0 = not pressed
void pollButton() {
  if (digitalRead(PIN_BTN) == LOW) {          // pressed (button pulls GPIO0 low)
    if (!btnDownSince) btnDownSince = millis();
    if (millis() - btnDownSince >= BTN_HOLD_MS && !net.isForcedAp()) {
      // fires once per hold: forceAp() sets the static forcedAp flag, and
      // the !isForcedAp() guard above keeps it from re-firing while held.
      // It re-arms for the next hold after new credentials are saved
      // (connectTo() clears the flag) or after a reboot.
      logln("[btn] long press -> forcing configuration AP");
      net.forceAp();                          // STA down, AP up, retries off
      display.setState(UiState::AP_MODE);     // line 2 says "настройка" (not
      led.setMode(UiState::AP_MODE);          // "сеть не найдена") via isForcedAp()
    }
  } else {
    btnDownSince = 0;
  }
}

// Keep LED and OLED telling the same story: call wherever the UiState or
// the printer-attention condition changes.
void syncLed() {
  led.setMode(display.uiState());
  led.setAttention(lpt.status() == LptStatus::PAPER_OUT ||
                   lpt.status() == LptStatus::ERROR_STATE);
}

void handleHttp(WiFiClient c);   // 2.6.2: panelPump services web requests

// Panel keep-alive for code paths that BLOCK loop() for seconds (the wifi
// join waits, the IPP transfer loops): OLED, LED, LPT polling and the BOOT
// button all stay serviced while a handler sits in a read loop. NOT called
// from the OTA flash-write loop - see the comment there (RMT/I2C activity
// during Update.write() erase windows); LittleFS page writes from the
// spoolers are short, and loop() itself already interleaves them with the
// panel ticks.
void panelPump() {
  lpt.poll();
  display.tick();
  syncLed();
  led.tick();
  pollButton();
  // 2.6.2 (field report 11, log 7/8): the web panel went UNRESPONSIVE for
  // the whole Android receive ("веб-интерфейс виснет, потом вроде пошло").
  // During an IPP receive this pump is the ONLY thing that runs - the
  // spool loop sits inside handleIpp, loop() never turns, so
  // httpServer.accept() on the loop() line below was never reached. Now
  // the pump accepts ONE web request per call (handleHttp is short; a
  // POST /update is still gated by the busy check inside). The byte-count
  // / badge updates also flow: the panel's /badge poll keeps answering
  // while the phone's 2.3 MB streams in, which is where "загрузка 0 Б"
  // came from - the panel could not ask, and the OLED line it mirrors
  // showed the stale boot value.
  if (WiFiClient hc = httpServer.accept()) handleHttp(hc);
  // 2.6.4: NOTE on mDNS servicing - the ESP32 Arduino core has NO
  // MDNS.update() (that API is ESP8266-only); the IDF mdns component
  // answers queries from its own esp_netif task once mdns_init() ran in
  // MDNS.begin(). What 2.6.3 and earlier were actually missing for the
  // POCO X8 Pro discovery was the _ipps._tcp advertisement (added above
  // in setup) - the Default Print Service browses both service types.
  delay(1);
}


// ---- print engine (2.6.19) ----
// The engine LOOP itself is PrintEngine.h - a host-tested module (see
// tests/test_engine.cpp). Everything device-specific lives HERE and only
// here: the LPT Port adapter, the state machine the web panel and the
// OLED read, the numerator bookkeeping, the honest verdict lines. The old
// in-.ino loop (2.4.2-2.6.18) is retired: its per-byte VFS reads (three
// queue calls per input byte, ~28 us each - a 3 MB PWG job paid ~84 s of
// pure read ceremony) and its while-hasData() structure (which moved the
// reader to the NEXT job the moment this one ran out of bytes, discarding
// the running job's epilogue - the last page of the previous job never
// ejected) both live only in the history notes now.
PwgToPcl pwg;                       // the decoder the engine feeds
// 2.6.19: the decoder's sinks (set up ONCE in setup(); begin() no longer
// wipes them - see PwgToPcl.h). The batch sink is the only one the engine
// uses; the per-byte sink below exists as the safe fallback the decoder
// itself would use if a code path ever dropped batchOut.
static PwgToPcl::Sink engineOutBatch_(void*, const uint8_t* buf, size_t len,
                                       size_t& done) {
  size_t d = 0;
  ParallelPort::WriteResult r =
      lpt.writeBlockBudget(buf, len, PWG_PUMP_BUDGET_MS, &d);
  done = d;
  printBytes += d;                   // LPT bytes out (the raw numerator)
  switch (r) {
    case ParallelPort::WriteResult::OK:
      return PwgToPcl::Sink::OK;
    case ParallelPort::WriteResult::DESELECTED:
      return PwgToPcl::Sink::FAIL;      // engine drops by port status
    default:
      return PwgToPcl::Sink::HOLD;       // budget out mid-run: retry the rest
  }
}
static PwgToPcl::Sink engineOut_(void*, uint8_t b) {
  ParallelPort::WriteResult r = lpt.writeByteBudget(b, LPT_BYTE_BUDGET_MS);
  switch (r) {
    case ParallelPort::WriteResult::OK:
      printBytes++;
      return PwgToPcl::Sink::OK;
    case ParallelPort::WriteResult::DESELECTED:
      return PwgToPcl::Sink::FAIL;
    default:
      return PwgToPcl::Sink::HOLD;
  }
}

// LPT as the engine's Port: one writeBlockBudget() per span, `done`
// counted (the 2.6.18 byte-exact contract - see PwgToPcl.h).
struct LptPort : PrintEngine::Port {
  PrintEngine::PortResult writeBlock(const uint8_t* buf, size_t len,
                                     uint32_t budgetMs, size_t& done) override {
    ParallelPort::WriteResult r = lpt.writeBlockBudget(buf, len, budgetMs, &done);
    return r == ParallelPort::WriteResult::OK
               ? PrintEngine::PortResult::OK
               : r == ParallelPort::WriteResult::DESELECTED
                     ? PrintEngine::PortResult::DESELECTED
                     : PrintEngine::PortResult::TIMEOUT;
  }
  // 2.6.22: SELECT seen at least once - a mid-job deselect then HOLDS the
  // job (the engine waits for the printer to come back) instead of
  // dropping a healthy multi-megabyte print at 14%.
  bool alive() const override { return lpt.selectEverWired(); }
} lptPort;
PrintEngine engine(queue, pwg, lptPort);

// 2.4.11: the ONE numerator for every "напечатано A из Б" display site.
// While a PWG job prints: the INPUT position (the decoder's inputFed()).
// After it completes: the LATCHED value - NOT printBytes, which counts the
// ~6x-inflated PCL output and reads as "356%" against the input-size
// denominator. Raw pass-through jobs have no decoder: LPT bytes are the
// input bytes, printBytes stays the numerator.
static unsigned long engineDoneBytes() {
  if (engine.active() && engine.isPwg()) { lastPwgFed = engine.inputFed(); return lastPwgFed; }
  if (engine.active() && !engine.isPwg()) return engine.inputFed();   // raw: LPT bytes
  if (lastPwgFed) return lastPwgFed;         // latched at completion (PWG)
  return printBytes;                          // idle / raw-session total
}
bool pwgFailed = false;
// Job id the engine currently works on (verdict lines + registry upkeep).
uint32_t engineJobId = 0;            // (engineJobBytes stays the 2.4.9
                                     // global above - the panel reads it)

// 2.6.8: EMERGENCY STOP for the /queue-clear button (field report 17: the
// web reboot was refused with a queue behind a paper-out printer and the
// user had to press the devboard's EN button). Tears the CURRENT job
// down: the decoder state, the queue's reader/job and the engine state go
// together. The LPT port may finish the block it already latched (no
// pause exists on a parallel port); the engine stops FEEDING after it.
// Callers run in loop() context only (the web handler is serviced from
// panelPump).
void engineAbortCurrentJob(const char* why) {
  if (!engine.active()) return;              // nothing to stop
  logf("%s\n", why);
  engine.abort();                             // queue release + engine idle
  pwgFailed = false;
  lastPwgFed = 0;
  engineJobId = 0;
  engState = EngineState::IDLE;
  display.setState(uiFor(engState));
}

// The thin loop wrapper: state machine + honest verdict lines around the
// engine module's step(). One step per loop() pass keeps the panel alive;
// the busy-port waits inside step() are budget-bounded as always.
void processQueue() {
  net.setBusy(engState != EngineState::IDLE);   // defer AP->STA switchover while a
                                                // job is in flight (it would die)
  if (engState == EngineState::RECEIVING) return;    // spool first
  LptStatus st = lpt.status();
  // 2.6.7 (field report 16): the paper-out WAIT is honest, but the operator
  // who walked away comes back to "Заданий в очереди: 4" with no hint WHY
  // the queue is not moving. One reminder line per minute into the log
  // names the stall and the exit: add paper, or clear the queue from the
  // web panel (/queue-clear, new button).
  static uint32_t paperWaitLastMs = 0;
  static uint32_t paperWaitSinceMs = 0;
  if (engState == EngineState::PRINTING &&
      (st == LptStatus::PAPER_OUT || st == LptStatus::ERROR_STATE)) {
    display.setPrinterStatus(st);      // keep job, wait for operator
    uint32_t now = millis();
    if (paperWaitSinceMs == 0) paperWaitSinceMs = now;
    if (now - paperWaitLastMs >= 60000UL) {
      paperWaitLastMs = now;
      logf("[q] печать стоит: %s, заданий в очереди %d (%lu c) - "
           "вставьте бумагу или очистите очередь на веб-панели\n",
           st == LptStatus::PAPER_OUT ? "нет бумаги" : "ошибка принтера",
           queue.pendingCount(),
           (unsigned long)((now - paperWaitSinceMs) / 1000UL));
    }
    return;
  }
  if ((st == LptStatus::ONLINE || st == LptStatus::BUSY) && paperWaitSinceMs) {
    // printing resumed after the wait: reset the reminder timers so a
    // NEW paper-out starts a fresh 60 s cadence
    paperWaitLastMs = 0;
    paperWaitSinceMs = 0;
  }
  // Printer KNOWN to be connected (SELECT driven high at least once) but
  // deselected right now (powered off / offline button): hold the job and
  // wait - the moment poll() sees SELECT high again, printing resumes from
  // exactly this span. A port where SELECT never asserted (nothing wired)
  // does NOT pause here: writeBlock fails fast and the job drops with
  // "нет ответа LPT" instead of silently piling up forever.
  if (engState == EngineState::PRINTING && st == LptStatus::OFFLINE &&
      lpt.selectEverWired()) {
    display.setPrinterStatus(LptStatus::OFFLINE);
    return;
  }
  // ---- one engine step ----
  // 2.6.22: latch the flavour BEFORE stepping - step() clears the
  // engine's state_ on DONE/FAILED (state_==PWG false at the verdict
  // line), so a completed PWG job printed the RAW verdict text "[q] raw
  // job complete" since the 2.6.19 engine refactor - the job itself
  // decoded correctly, only the log line lied about its flavour.
  bool stepWasPwg = engine.isPwg();
  PrintEngine::Step s = engine.step();
  if (s == PrintEngine::Step::IDLE) return;   // nothing to do
  if (engine.active() && engineJobId != queue.currentJobId()) {
    // a job OPENED this step (or the id changed - it never changes mid-job
    // now: openNext() is idempotent while bytes remain): arm the
    // per-job bookkeeping and log the flavour line.
    engineJobId = queue.currentJobId();
    engineJobBytes = (uint32_t)queue.currentJobSize();
    printBytes = 0;
    lastPwgFed = 0;
    queue.markJobState(engineJobId, 5);   // processing: engine feeds it now
    if (engine.isPwg()) {
      logln("[pwg] job is image/pwg-raster -> converting to PCL");
    } else {
      logln("[q] raw job (passthrough: данные как есть) -> LPT");
    }
    engState = EngineState::PRINTING;
    display.setState(UiState::PRINTING);
  }
  switch (s) {
    case PrintEngine::Step::BUSY:
      break;                     // work done or busy port; next pass continues
    case PrintEngine::Step::DONE: {
      // the job finished fully - epilogue drained (PWG) / last span out (RAW)
      logln(stepWasPwg ? "[pwg] job complete (epilogue drained)"
                       : "[q] raw job complete");
      queue.markJobState(engineJobId, 9);      // completed
      engineJobId = 0;
      engState = EngineState::IDLE;
      display.setState(uiFor(engState));
      break;
    }
    case PrintEngine::Step::FAILED: {
      // the job died: decoder error (bad sync/header/line too wide) or a
      // dead port. Say WHY: pwg.lastError() is the exact reason; the OLED
      // gets the short human text ("output stalled" = LPT dead).
      String pwgErr = stepWasPwg ? String(pwg.lastError()) : String("нет ответа LPT");
      logln(String("[pwg] dropped: ") + pwgErr);
      display.setError(pwgErr == "output stalled" ? "нет ответа LPT" : "битый файл");
      lastPwgFed = 0;            // drop latches no numerator
      engineJobId = 0;
      engState = EngineState::IDLE;
      display.setState(uiFor(engState));
      break;
    }
    case PrintEngine::Step::IDLE:
      break;
  }
}
// ---------------- HTTP helpers ----------------
String urlDecode(String str);   // from NetService.cpp
void httpSendCode(WiFiClient& c, int code, const char* text,
                  const String& type, const String& body) {
  c.printf("HTTP/1.1 %d %s\r\nContent-Type: %s\r\nConnection: close\r\nContent-Length: %d\r\n\r\n",
           code, text, type.c_str(), body.length());
  c.print(body);
}
void httpSend(WiFiClient& c, const String& type, const String& body) {
  httpSendCode(c, 200, "OK", type, body);
}

void handleHttp(WiFiClient c) {
  String req = c.readStringUntil('\r');
  c.readStringUntil('\n');
  int sp = req.indexOf(' '), sp2 = req.lastIndexOf(' ');
  if (sp <= 0 || sp2 <= sp) { c.stop(); return; }
  String method = req.substring(0, sp);
  String path   = req.substring(sp + 1, sp2);

  // drain headers. Line-capped: a client that drips a header line every
  // ~0.9 s (broken TCP stack, slowloris-ish tool) would otherwise keep this
  // loop alive indefinitely while c.connected() stays true - the box stops
  // serving. Real requests carry well under 40 header lines.
  // POST /update additionally needs two header values (the raw-body upload
  // has no other way to learn its size / password), so those are captured
  // while draining. Header names are case-insensitive (RFC 7230); values
  // may carry one leading space.
  long contentLen = -1;                 // POST /update: exact image size
  String otaKey;                        // POST /update: X-OTA-Key value, if sent
  bool otaExpect100 = false;            // POST /update: Expect: 100-Continue (curl)
  for (int lines = 0; c.connected() && lines < 40; lines++) {
    String h = c.readStringUntil('\r'); c.readStringUntil('\n');
    if (h.length() == 0) break;
    if (method == "POST" && path == "/update") {
      String hl = h; hl.toLowerCase();
      if (hl.startsWith("content-length:")) contentLen = hl.substring(15).toInt();
      else if (hl.startsWith("x-ota-key:")) {
        int v = 10;                      // past "x-ota-key:", skip spaces
        while (v < (int)h.length() && h.charAt(v) == ' ') v++;
        otaKey = h.substring(v);
      }
      else if (hl.startsWith("expect:") && hl.indexOf("100-continue") >= 0)
        otaExpect100 = true;             // same handling as handleIpp below
    }
  }

  if (method == "GET" && (path == "/" || path == "/index.html")) {
    bool printing = (engState == EngineState::PRINTING || engState == EngineState::RECEIVING);
    String body = String("<!DOCTYPE html><html><head><meta charset=utf-8>"
      "<meta name=viewport content='width=device-width,initial-scale=1'>"
      "<title>") + PRINTER_NAME + " " + FIRMWARE_VERSION + "</title>"
      "<style>body{font-family:sans-serif;max-width:640px;margin:2em auto;padding:0 1em}"
      "h1{font-size:1.4em}h2{font-size:1.1em}table{border-collapse:collapse;width:100%;margin:.4em 0 1em}"
      "td,th{border:1px solid #ccc;padding:.4em}"
      // print badge (2.4.4): a BIG, unmistakable indicator instead of the
      // tiny corner flicker the user could not read. Big colored block with
      // the state word + live byte counter; pulsing border while printing.
      "#badge{display:block;border-radius:8px;padding:.6em 1em;margin:.6em 0 1em;"
      "font-size:1.15em;font-weight:bold;text-align:center}"
      ".b-print{background:#ffd;color:#660;border:3px solid #d80;animation:bp 1.2s infinite}"
      ".b-ready{background:#efe;color:#060;border:3px solid #0a0}"
      ".b-off{background:#fee;color:#900;border:3px solid #c00}"
      "@keyframes bp{50%{border-color:#fb0}}</style></head><body>"
      "<h1>" PRINTER_NAME "</h1>";
    // badge first: state is the thing the user checks most
    {
      const char* cls = printing ? "b-print"
                      : (lpt.status() == LptStatus::OFFLINE || lpt.status() == LptStatus::UNKNOWN)
                          ? "b-off" : "b-ready";
      const char* txt = engState == EngineState::PRINTING ? "ПЕЧАТЬ ИДЁТ"
                      : engState == EngineState::RECEIVING ? "ПРИЁМ ДАННЫХ"
                      : (lpt.status() == LptStatus::OFFLINE || lpt.status() == LptStatus::UNKNOWN)
                          ? "ПРИНТЕР НЕ ПОДКЛЮЧЁН" : "ГОТОВ";
      // 2.4.7: while RECEIVING, the badge counts bytes ARRIVING at the spool
      // (recvBytes) - printBytes stays 0 until the engine starts and "0 байт"
      // on a slow Windows transfer looked like a dead box. While PRINTING,
      // it counts bytes fed to LPT (printBytes), as before.
      // 2.4.8: the count is fmtBytes()-formatted - "515773 байт" was a hard
      // to read wall of digits; "503.7 КБ" reads at a glance and the one
      // decimal keeps the number visibly moving while receiving.
      // 2.4.10: for a PWG job the badge quotes the INPUT position
      // (pwg.inputFed()) - the PCL OUTPUT inflates ~6x over the compressed
      // raster, and a badge that counts output bytes showed "1.0 МБ" for a
      // 309 КБ job (the field report: "почему 350%?").
      // 2.4.11: engineDoneBytes() also latches that INPUT value after the
      // job completes - the badge kept flipping to the OUTPUT count right
      // after the last byte ("1.0 МБ из 304 КБ (356%)" in the field log).
      unsigned long badgeBytes = engState == EngineState::RECEIVING ? recvBytes
                                 : engineDoneBytes();
      char buf[96];
      snprintf(buf, sizeof(buf), "<span id=badge class='%s'>%s &middot; %s</span>", cls, txt,
               fmtBytes(badgeBytes).c_str());
      body += buf;
    }
    // status table with the firmware version as its first row (the user
    // needs to see which build the box runs - especially with OTA updates)
    // - see WebPages.h
    // 2.4.8: real mounted-filesystem size (LittleFS.totalBytes()), not the
    // compile-time partition guess - see the fsTotal setup note in setup()
    // 2.4.10: for PWG jobs the progress is measured on the INPUT (fed bytes
    // against the job file) - see the badge comment above.
    // 2.5.4: the panel mirrors the OLED probe verdict as its own row, so
    // the very first page load of a dark-screen box answers "экран: НЕ
    // НАЙДЕН - проверь питание и пины 8/9" without a serial monitor.
    body += indexStatusTable(lptStatusName(lpt.status()), net.info(),
                             queue.pendingCount(), engineDoneBytes(),
                             queue.payloadBytes(), fsTotal, FIRMWARE_VERSION,
                             engineJobBytes,
                             String("Экран (") + (display.ok() ?
                               String("подключён") : String("НЕ НАЙДЕН")) + "): "
                               + display.statusText());
    // print endpoints: one endpoint per row (was one long line the user
    // found hard to read) - see WebPages.h
    body += printEndpointsTable(net.ip());
    // ---- live debug log section (2.4.8, user request) ----
    // The user tests without a serial monitor; the firmware's own log
    // lines are the only story of WHY a job is stuck. The section polls
    // /log every 2 s and shows the last lines; collapsed by default on
    // narrow screens it stays out of the way (a <details> does both jobs
    // with zero JS state). Serializing the whole ring per poll is cheap
    // here (4 KB) and keeps the JS dumb.
    // 2.4.9 buttons (user request): "Сохранить журнал" fetches
    // /log/download (2.6.0: the saved file gets the tech header FIRST -
    // see the endpoint; the on-screen /log poll stays header-free) and
    // hands it to the browser as a DOWNLOADED .txt (Blob + a temporary
    // object URL - a click on a plain /log link would navigate away from
    // the panel and many mobile browsers render it inline instead); the
    // file is named printserver-log-<ip>.txt. "Перезагрузить ESP" POSTs
    // /reboot (see below) after a confirm(); the endpoint refuses while
    // a job prints - the response text explains that, so the alert reads
    // honest rather than "nothing happened". 2.6.7 (field report 16):
    // "Очистить очередь" POSTs /queue-clear after a confirm() - the four
    // jobs that sat in the spool behind a paper-out printer had no way
    // out short of a reboot; the button names what it will drop.
    body += "<h2 style='font-size:1.1em'>Журнал</h2>"
            "<button id=savelog>Сохранить журнал</button> "
            "<button id=clrq>Очистить очередь</button> "
            "<button id=reboot>Перезагрузить ESP</button> "
            // 2.6.10 (field report 19): the LED brightness knob. Three
            // division-dims looked identical (perception math in
            // StatusLed.cpp); the buttons walk a perceptual 0..8 ladder,
            // 3 = the shipped default. +/-$B right away; the level and
            // hint sit next to the row.
            "<button id=leddn>&minus;Яркость</button> "
            "<button id=ledup>Яркость+</button> "
            "<span id=ledmsg class=hint></span> "
            "<span id=rbmsg class=hint></span>"
            "<details open><summary class=hint>последние события прошивки</summary>"
            "<pre id=log style='background:#f5f5f5;padding:.5em;overflow-x:auto;"
            "font-size:.85em;white-space:pre-wrap'>загрузка...</pre></details>"
            "<script>function lp(){fetch('/log').then(r=>r.text()).then(t=>{"
            "document.getElementById('log').textContent=t;"
            "setTimeout(lp,2000);}).catch(()=>setTimeout(lp,5000));}"
            "lp();"
            "document.getElementById('savelog').onclick=function(){"
            "fetch('/log/download').then(r=>r.text()).then(t=>{"
            "var b=new Blob([t],{type:'text/plain'});"
            "var a=document.createElement('a');"
            "a.href=URL.createObjectURL(b);"
            "a.download='printserver-log.txt';"
            "document.body.appendChild(a);a.click();"
            "setTimeout(function(){URL.revokeObjectURL(a.href);a.remove();},2000);"
            "}).catch(()=>{});};"
            "document.getElementById('clrq').onclick=function(){"
            "if(!confirm('Удалить все задания из очереди принт-сервера?'))return;"
            "var m=document.getElementById('rbmsg');m.textContent='...';"
            "fetch('/queue-clear',{method:'POST'}).then(r=>r.text().then(t=>{"
            "m.textContent=r.ok?('Удалено: '+t):t;})).catch(()=>{m.textContent='сбой сети';});"
            "setTimeout(function(){location.reload()},1500);};"
            "document.getElementById('reboot').onclick=function(){"
            "if(!confirm('Перезагрузить принт-сервер? Неисполненное задание будет удалено.'))return;"
            "var m=document.getElementById('rbmsg');m.textContent='...';"
            "fetch('/reboot',{method:'POST'}).then(r=>r.text().then(t=>{"
            "m.textContent=r.ok?'Перезагрузка...':t;})).catch(()=>{m.textContent='сбой сети';});};"
            // 2.6.10: LED brightness walk (POST /led?level=N). The panel
            // does not know the current level server-side (the index page
            // is static HTML) - the buttons keep their own counter in the
            // browser, seeded at the default 3; the server clamps and
            // echoes the applied level in the response text, and the echo
            // re-seeds the counter so refreshes stay honest.
            // 2.6.11 (field report 20, "кнопки ничего не делают"): the
            // 2.6.10 parser stripped every non-digit from the response
            // "OK. Яркость: 8 из 8" and parseInt'd the CONCATENATED
            // digits "88" -> the browser counter jumped to 88, every
            // following click clamped to 8 and POSTed 8 forever - three
            // button presses in the field log all say "уровень 8". Fix:
            // the server response is now "OK L" (a bare number, the
            // FIRST token digits only), and the parser takes parseInt of
            // the response directly. The server-side /led handler sends
            // the level as a bare number in 2.6.11.
            "window.ledLevel=3;"
            "function ledSet(l){l=Math.max(0,Math.min(8,l));"
            "var m=document.getElementById('ledmsg');m.textContent='...';"
            "fetch('/led',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},"
            "body:'level='+l}).then(r=>r.text().then(t=>{"
            "var n=parseInt(t,10);"
            "if(isNaN(n)||n<0||n>8)n=l;"
            "window.ledLevel=n;"
            "m.textContent='яркость: '+n+' из 8 (0=выкл)';"
            "})).catch(()=>{m.textContent='сбой сети';});}"
            "document.getElementById('leddn').onclick=function(){ledSet(window.ledLevel-1);};"
            "document.getElementById('ledup').onclick=function(){ledSet(window.ledLevel+1);};"
            "</script>";
    body += "<p><a href='/wifi'>Настройка WiFi</a> &middot; "
            "<a href='/update'>Обновление прошивки</a></p>"
            // live progress (2.4.4): the user REFRESHED the page manually to
            // watch "Печатано байт" grow. While printing (or spooling) the
            // page now reloads itself every 3 s; a settled box does not
            // re-render at all (the LED/mDNS/OLED keep the panel cheap).
            // A fixed-badge printout also updates without a manual reload.
            "<script>if(" + String(printing ? 1 : 0) + ")"
            "setTimeout(function(){location.reload()},3000);</script>"
            "</body></html>";
    httpSend(c, "text/html; charset=utf-8", body);
  } else if (method == "GET" && path == "/log") {
    // Debug-log endpoint (2.4.8): the RAM ring as plain text, oldest line
    // first. Served as text/plain: the index page's fetch() drops it into
    // a <pre> verbatim, and a desktop browser (curl / "открыть в новой
    // вкладке") shows the same story without the panel chrome.
    // 2.6.0 (field report 9, user request): the tech header is NOT
    // prepended here anymore - "когда я нажимаю кнопку Сохранить журнал, то
    // в сохраняемом файле эта информация добавляется в начало файла
    // принудительно всегда" was the exact complaint, and /log is what the
    // panel polls every 2 s, so the header used to arrive dozens of times
    // per minute. The header IS in the ring already (logged once at boot
    // by logTechHeader()), so a fetch of the ring shows it exactly once
    // - at boot, at the top, like a header should. Ring eviction can eat
    // it on a long session; that is honest - it was there once. The
    // "Сохранить журнал" button goes to /log/download (below) which DOES
    // force the header first, so a SAVED file always starts with the box
    // identity even after the ring evicted the boot banner.
    // 2.5.3: STREAMED in chunks, never assembled in one buffer - the
    // 2.5.1 handler held an 8193-byte array on the loop task's stack and
    // that stack is 8192 bytes (CONFIG_ARDUINO_LOOP_STACK_SIZE); the
    // panel polls /log every 2 s, so the first poll after WiFi came up
    // overflowed it.
    const size_t from = logRing.lineStart();     // first COMPLETE line
    const size_t total = logRing.usedBytes();
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\n"
             "Connection: close\r\nContent-Length: %u\r\n\r\n",
             (unsigned)(total - from));
    char chunk[256];
    for (size_t pos = from; pos < total; ) {
      size_t n = logRing.copyChunk(chunk, pos, sizeof(chunk));
      if (n == 0) break;                        // defensive: nothing more
      // 2.6.5 (field report 14): ABORT the stream on a failed/partial
      // write. The old loop pushed every remaining chunk into a socket
      // the reader had already RST'd - the terminal log showed the SAME
      // fd failing 12 times over 4 minutes ("[E][WiFiClient.cpp:429]
      // write(): fail ... errno: 104") while a /log download sat on a
      // phone whose browser died mid-fetch. write() returns the bytes
      // actually accepted; anything short of n means the peer is gone -
      // stop writing, the log is served as far as it can be.
      if (c.write((const uint8_t*)chunk, n) != (size_t)n) break;
      pos += n;
    }
    c.stop();
  } else if (method == "GET" && path == "/log/download") {
    // 2.6.0: the SAVED log (the panel's "Сохранить журнал" button): tech
    // header FIRST, then the separator, then the ring - exactly the file
    // layout the user asked for originally ("в сохраняемом файле эта
    // информация добавляется в начало файла"), while /log itself stays
    // header-free. Same streaming discipline as /log (no assembled
    // buffer on the 8 KB loop stack).
    static const char sep[] = "=== журнал ===\n";
    const size_t from = logRing.lineStart();
    const size_t total = logRing.usedBytes();
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\n"
             "Connection: close\r\nContent-Length: %u\r\n\r\n",
             (unsigned)(techHeader.length() + strlen(sep) + (total - from)));
    c.print(techHeader);
    c.print(sep);
    char chunk[256];
    for (size_t pos = from; pos < total; ) {
      size_t n = logRing.copyChunk(chunk, pos, sizeof(chunk));
      if (n == 0) break;
      if (c.write((const uint8_t*)chunk, n) != (size_t)n) break;   // 2.6.5: dead reader - stop
      pos += n;
    }
    c.stop();
  } else if (method == "POST" && path == "/queue-clear") {
    // 2.6.7 (field report 16): "Очистить очередь" button. The field story
    // behind it: the panel said "Заданий в очереди: 4" with the printer
    // out of paper for a long stretch - four jobs sat in the spool with
    // no way to drop them short of a reboot (which also purges, but
    // kills WiFi for half a minute). A mid-print job cannot be stopped
    // mid-page (same LPT truth as /reboot), so the endpoint refuses ONLY
    // while a page is actually coming out of the engine; queued-but-not-
    // printing jobs are dropped by purgeQueue() (.tmp writers torn down,
    // .ok/.okw files removed, pending recount) and the response names the
    // count so the user sees it worked.
    // 2.6.8 (field report 17, THE TRAP): the refusal made the button
    // USELESS exactly when the user needed it most - the printer stood
    // paper-out with jobs behind it, the web reboot was refused too
    // ("очередь не пуста"), and the only way out was the physical EN
    // button on the devboard. The panel reboot policy purges every job
    // anyway; the clear button now acts as the EMERGENCY STOP it reads
    // as: it stops the current job (drops the in-flight reader/writer,
    // the engine goes idle) and drops every queued job in one action.
    // The mid-page LPT truth stays: whatever byte the printer already
    // latched may finish on the sheet - the engine stops feeding after
    // it, which is what "stop" means on a parallel-port printer.
    if (engState == EngineState::RECEIVING) {
      // a receive in progress owns a spool slot and its .tmp writer:
      // tearing THAT down mid-POST would answer the phone's Print-Job
      // with a half-closed TCP stream. The receive is seconds long and
      // self-bounded - let it land, then clear. Honest refusal text.
      httpSendCode(c, 503, "Service Unavailable", "text/plain; charset=utf-8",
                   String("Идёт приём задания (секунды) - дождитесь окончания и повторите."));
    } else {
      int dropped = queue.purgeQueue();
      // 2.6.8: PRINTING is cleared too (emergency stop): tear the engine's
      // current job down so it does not pick the NEXT queued file after
      // the purge. engineAbort() stops the feed and resets the decoder;
      // the LPT port may finish the byte it latched (no pause on LPT).
      if (engState == EngineState::PRINTING) {
        engineAbortCurrentJob("[web] очередь очищена с панели: текущее задание остановлено");
      }
      logf("[web] очередь очищена с панели: удалено %d заданий%s\n", dropped,
           engState == EngineState::PRINTING ? " (печать остановлена)" : "");
      httpSend(c, "text/plain; charset=utf-8",
               String("ОК. Удалено заданий: ") + String(dropped) +
               (engState == EngineState::PRINTING ? " (печать остановлена)" : ""));
    }
  } else if (method == "POST" && path == "/reboot") {
    // 2.4.9 (user request): a "Перезагрузить ESP" button on the panel.
    // Refused while printing or with jobs queued (mirrors the /update gate):
    // a reboot mid-page kills the in-flight job - LPT has no resume - and
    // the reboot policy purges every spooled job anyway, so a queued job
    // would be printed half-way then silently deleted. The 503 body says
    // exactly that; on success the response goes out FIRST, the box waits
    // 1 s (TCP flush) and then ESP.restart() - the browser's fetch
    // resolves before the socket dies, so the UI shows "Перезагрузка..."
    // instead of a network error.
    if (engState != EngineState::IDLE || queue.pendingCount() > 0) {
      httpSendCode(c, 503, "Service Unavailable", "text/plain; charset=utf-8",
                   String("Нельзя перезагрузить: идёт печать или очередь не пуста"
                          " (задания при перезагрузке удаляются)."));
    } else {
      logln("[web] reboot requested from the panel");
      bootLedger().mark(BOOT_STAGE_USER_REBOOT, millis());   // not a crash
      httpSend(c, "text/plain; charset=utf-8",
               "OK. Перезагрузка...");
      delay(1000);                    // let the response reach the browser
      ESP.restart();
    }
  } else if (method == "POST" && path == "/led") {
    // 2.6.10 (field report 19): LED brightness knob. Three dimming
    // requests by division all looked like no change (the perception
    // math is in StatusLed.cpp); the knob speaks in perceptual levels
    // 0..8 (3 = the 2.6.7 default, 8 = full). Level persists in
    // LittleFS (/led.cfg) so a reboot keeps it; the file is one ASCII
    // digit, written with the queue at rest only (config writes during
    // a spool write could contend on the same FS - refused while
    // printing/receiving to keep that impossible).
    // POST /led?level=N (form-encoded, like /wifi-connect's parser).
    if (engState != EngineState::IDLE) {
      httpSendCode(c, 503, "Service Unavailable", "text/plain; charset=utf-8",
                   String("Настройка яркости недоступна во время печати/приёма."));
    } else {
      String body = c.readString();
      int a = body.indexOf("level=");
      uint8_t level = 3;
      if (a >= 0) level = (uint8_t)body.substring(a + 6, a + 7).toInt();
      if (level > 8) level = 8;
      led.setDim(level);
      char one[2] = { (char)('0' + led.dim()), 0 };
      File f = LittleFS.open("/led.cfg", "w");
      if (f) { f.write((const uint8_t*)one, 1); f.close(); }
      logf("[web] яркость RGB: уровень %u (0..8, 3 = прежний)\n", (unsigned)led.dim());
      // 2.6.11: the body is a BARE number - the 2.6.10 text "OK. Яркость:
      // 8 из 8" made the panel's parseInt glue the digits together ("88")
      // and the browser counter jumped out of range (see the panel JS
      // comment for the full story). Bare "L" is parseable by both the
      // panel JS and a curl one-liner.
      httpSend(c, "text/plain; charset=utf-8", String(led.dim()));
    }
  } else if (method == "GET" && path == "/wifi") {
    // Wi-Fi setup page: scanned network list (click to pick) AND manual
    // SSID/password entry - both ways, per user request.
    String body = "<!DOCTYPE html><html><head><meta charset=utf-8>"
      "<meta name=viewport content='width=device-width,initial-scale=1'><title>WiFi</title>"
      "<style>body{font-family:sans-serif;max-width:640px;margin:1em auto;padding:0 1em}"
      "h1{font-size:1.3em}.net{display:block;padding:.55em .7em;margin:.25em 0;"
      "border:1px solid #ccc;border-radius:6px;text-decoration:none;color:#000;"
      "display:flex;justify-content:space-between;gap:.5em}.net:hover{background:#eef}"
      ".sig{white-space:nowrap;color:#666}input{margin:.2em 0 .6em;padding:.4em;"
      "width:100%;box-sizing:border-box}button{padding:.5em 1.2em}"
      ".hint{color:#666;font-size:.9em}#spin{display:none}</style></head><body>"
      "<h1>Настройка WiFi</h1>"
      "<p class=hint>Нажмите на сеть из списка или введите SSID вручную.</p>"
      "<div id=list><span id=spin>Поиск сетей...</span></div>"
      "<h2 style='font-size:1.1em'>Ручной ввод</h2>"
      "<form method=POST action=/wifi-connect>"
      "SSID: <input name=SSID id=ssid maxlength=32 required><br>"
      "Пароль: <input type=password name=password maxlength=64><br>"
      "<button>Подключить</button></form>"
      "<p>Текущее: " + net.info() + "</p>"
      "<p class=hint>Версия прошивки: " FIRMWARE_VERSION "</p>"
      "<script>"
      // poll every second until the scan is done, then render the list
      "function load(){fetch('/scan').then(r=>r.json()).then(a=>{"
      "if(a.busy){setTimeout(load,1000);return;}"
      "var L=document.getElementById('list');L.innerHTML='';"
      "if(!a.length){L.innerHTML='<p class=hint>Сети не найдены - введите SSID вручную.</p>';}"
      "a.sort((x,y)=>x.ssid.localeCompare(y.ssid)).forEach(n=>{"
      "var a2=document.createElement('a');a2.className='net';"
      "a2.href='javascript:void(0)';"
      "a2.onclick=()=>{document.getElementById('ssid').value=n.ssid;window.scrollTo(0,document.body.scrollHeight)};"
      "var s=document.createElement('span');s.textContent=n.ssid;"
      "var r=document.createElement('span');r.className='sig';"
      "r.textContent=(n.sec?'[закрытая] ':'[открытая] ')+n.rssi+' dBm';"
      "a2.appendChild(s);a2.appendChild(r);L.appendChild(a2);});"
      "}).catch(()=>{document.getElementById('spin').textContent='Скан недоступен, введите SSID вручную';});}"
      "load();"
      "</script></body></html>";
    httpSend(c, "text/html; charset=utf-8", body);
  } else if (method == "GET" && path == "/scan") {
    // Wi-Fi scan endpoint for the /wifi page. First call kicks an async
    // scan (~1.6 s with the fast 120 ms/channel timing) and reports busy;
    // the page polls every second until results (or an error) come back.
    String json;
    int st = net.scanStatus();
    if (st == -1) {                       // still scanning
      json = "{\"busy\":true}";
    } else if (st == 0) {                 // idle: kick one off, caller retries
      net.startScan();
      json = "{\"busy\":true}";
    } else if (st == -2) {                // scan failed
      json = "[]";
    } else {
      json = net.scanJson();              // st == 1: results ready (possibly 0)
    }
    httpSend(c, "application/json", json);
  } else if (method == "POST" && path == "/wifi-connect") {
    // tiny urlencoded parser
    String body = c.readString();
    String ssid, pass;
    int a = body.indexOf("SSID="), b = body.indexOf("&password=");
    if (a >= 0) ssid = urlDecode(body.substring(a + 5, b));
    if (b >= 0) pass = urlDecode(body.substring(b + 10));
    httpSend(c, "text/html; charset=utf-8", "<html><body>Подключение к " + ssid + "...</body></html>");
    delay(500);
    display.setState(UiState::WIFI_CONNECTING);   // repaint before the blocking
    display.tick();                               // connectTo() so the user sees it
    net.connectTo(ssid, pass, panelPump);
    display.setState(net.isAp() ? UiState::AP_MODE : UiState::CONNECTED);
  } else if (method == "GET" && path == "/update") {
    // OTA page: file picker + progress bar; the actual upload logic lives
    // in WebPages.h (page) and the POST branch below (flash write).
    bool busy = engState != EngineState::IDLE || queue.pendingCount() > 0;
    httpSend(c, "text/html; charset=utf-8",
             otaPageHtml(busy, strlen(OTA_PASS) > 0, FIRMWARE_VERSION));
  } else if (method == "POST" && path == "/update") {
    // OTA flash write. The browser's XHR sends the .bin as the raw POST
    // body with Content-Length - no multipart to parse. Design notes:
    //  - refused while a job prints/spools (see otaPostGate in WebPages.h):
    //    the flash write hogs the CPU for the whole transfer and the
    //    post-success reboot would kill an in-flight job mid-page
    //  - first byte must be 0xE9 (ESP image magic) - wrong file refused
    //    early with a clear message, not after a full flash write
    //  - the read loop yields with delay(1) (task watchdog) and polls only
    //    the LPT GPIO lines - no OLED/LED updates during flash writes, see
    //    the comment inside the loop
    //  - Update.end(true) validates the image (checksum) before the
    //    response is sent; only then ESP.restart() into the new slot
    bool busy = engState != EngineState::IDLE || queue.pendingCount() > 0;
    bool keyRequired = strlen(OTA_PASS) > 0;
    bool keyOk = !keyRequired || otaKey == OTA_PASS;
    int gate = otaPostGate(busy, keyRequired, keyOk, contentLen > 0);
    if (gate != 200) {
      const char* st = gate == 503 ? "Service Unavailable" :
                       gate == 401 ? "Unauthorized" : "Bad Request";
      httpSendCode(c, gate, st, "text/plain; charset=utf-8", String(otaGateText(gate)));
    } else {
      // gate passed: unblock a curl that waits for 100-Continue before
      // sending its body (browsers never ask, this is curl/headless only).
      // Sent only AFTER the gate - a refused request gets the final status
      // immediately and the body is never transferred.
      if (otaExpect100) c.print("HTTP/1.1 100 Continue\r\n\r\n");
      if (!Update.begin((size_t)contentLen)) {
        // too big for the idle OTA slot (or flash layer trouble)
        httpSendCode(c, 500, "Internal Server Error", "text/plain; charset=utf-8",
                     String("Update.begin: ") + Update.errorString());
      } else {
        String fail;                       // "" until something goes wrong
        uint8_t ubuf[2048];
        long got = 0;
        uint32_t idle = 0;                 // ms without a byte
        bool magicChecked = false;
        while (got < contentLen) {
          int av = c.available();
          if (av > 0) {
            int n = c.read(ubuf, min((size_t)av, min((size_t)(contentLen - got), sizeof(ubuf))));
            if (n <= 0) { fail = "обрыв приёма данных"; break; }
            if (!magicChecked) {
              magicChecked = true;
              if (!otaMagicOk(ubuf[0])) { fail = "файл не похож на прошивку ESP32 (нет магического байта 0xE9)"; break; }
            }
            if (Update.write(ubuf, (size_t)n) != (size_t)n) {
              fail = String("ошибка записи flash: ") + Update.errorString();
              break;
            }
            got += n;
            idle = 0;
          } else {
            // dead peer fast-fail: connected() stays true while data is still
            // buffered, so reaching here with it false means the socket is
            // gone AND everything sent was consumed - no point waiting out
            // the full OTA_XFER_TIMEOUT_MS for a client that already left.
            if (!c.connected()) { fail = "обрыв соединения"; break; }
            delay(1);                       // yield: watchdog + stack
            if (++idle > OTA_XFER_TIMEOUT_MS) { fail = "тайм-аут приёма (клиент пропал)"; break; }
            // Deliberately NO display.tick()/led.tick() in this loop, unlike
            // the /wifi-connect pump: Update.write() opens flash erase/
            // program windows with the cache off and interrupts restricted,
            // and the WS2812 (RMT) / OLED (I2C) drivers do not guarantee
            // IRAM-safe ISRs - one firing mid-erase can panic the box.
            // The panel simply holds its last state for the few seconds of
            // the upload. LPT polling is pure GPIO reads (safe) and keeps
            // the "printer unplugged" detection live. pollButton is skipped
            // for the same radio reason as before.
            lpt.poll();
          }
        }
        if (fail.length() == 0 && got == contentLen && Update.end(true)) {
          bootLedger().mark(BOOT_STAGE_USER_REBOOT, millis());   // not a crash
          logf("[ota] %ld bytes written into the idle slot, rebooting\n", (long)contentLen);
          httpSend(c, "text/plain; charset=utf-8", "OK. Прошивка записана, перезагрузка...");
          delay(1000);                      // let the response reach the browser
          ESP.restart();                    // boot into the new image
        } else {
          if (fail.length() == 0)
            fail = String("Update.end: ") + Update.errorString();
          Update.abort();                   // leave the running image untouched
          logln(String("[ota] failed: ") + fail);
          httpSendCode(c, 500, "Internal Server Error", "text/plain; charset=utf-8", fail);
        }
      }
    }
  } else {
    c.printf("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n");
  }
  c.stop();
}

// ---------------- minimal IPP (RFC 8011 subset) ----------------
// Supports: Get-Printer-Attributes, Validate-Job, Print-Job, Create-Job +
// Send-Document (the two-step flavour Android's IPP stack actually uses),
// Get-Job-Attributes, Get-Jobs, Cancel-Job (client-side cancel).
// Print data is spooled raw (PCL/PJL passthrough). If the client sends
// image/pwg-raster (Android's built-in print service does, since we
// advertise it), the spooled file is converted to PCL at print time - see
// processQueue() and PwgToPcl.h.
//
// All body reads go through ipp::BodyStream (IppBody.h) so a chunked
// Transfer-Encoding is decoded for the IPP header AND attribute groups
// too - the old code read chunk-size lines as IPP bytes, got garbage
// operation ids and rejected valid jobs (2.4.0).

// live spool handles for Send-Document: job created by Create-Job, waiting
// for its document. slot == -1 = none. Only ONE at a time: Android sends
// Create-Job -> Send-Document back to back on the SAME connection pool.
static int ippOpenSlot = -1;
static uint32_t ippOpenJobId = 0;
static uint32_t ippOpenSince = 0;
// Create-Job->Send-Document pairing needs the job-id from the LAST
// Create-Job response; when a Create-Job call comes with an open spool
// already hanging (client died between the two calls), the stale spool
// is dropped first (removeJobById, below).
static uint32_t ippLastCreatedId = 0;
// 2.6.25 (field report 34): the job the box ACCEPTED last, whichever
// operation brought it in (Print-Job, Send-Document, Create-Job). A job-state
// request that names no usable job asks about this one. ippLastCreatedId is
// NOT enough for that: only Create-Job sets it, and the phone's jobs arrive
// as Print-Job - the poll fell to job 0 and answered not-found.
static uint32_t ippLastJobId = 0;

// status code -> short serial text so every IPP answer line says its verdict
const char* ippStatusText(uint16_t st) {
  switch (st) {
    case 0x0000: return "successful-ok";
    case 0x0400: return "client-error-bad-request";
    case 0x040D: return "client-error-document-format-not-supported";
    case 0x0404: return "client-error-not-found";
    case 0x040C: return "client-error-operation-not-supported";
    case 0x0408: return "client-error-request-too-long";
    case 0x0503: return "server-error-device-error";
    case 0x0506: return "server-error-not-accepting-jobs";
    default:     return "status-(unknown)";
  }
}

// Wrap the accepted WiFiClient in the host-testable BodySource interface.
struct IppClientSource : public ipp::BodySource {
  WiFiClient c;
  explicit IppClientSource(WiFiClient client) : c(client) {}
  int  read(uint8_t* buf, size_t n) override { return c.read(buf, n); }
  int  available() override { return c.available(); }
  bool connected() override { return c.connected(); }
  void pump() override { panelPump(); }
  uint32_t nowMs() override { return millis(); }   // 2.6.4: wall-clock idle guard
};

void handleIpp(WiFiClient c) {
  IppClientSource src(c);

  // ---- parse HTTP headers (content-length or chunked) ----
  int contentLength = -1;
  bool chunked = false;
  bool expect100 = false;
  String reqLine = c.readStringUntil('\r'); c.readStringUntil('\n');
  // Minimal request line the client actually sent - Android adds a printer
  // by bare IP and probes ports; when a job never arrives ("q=0" in the
  // [dbg] line, no [ipp] log at all) the probe/POST line tells whether the
  // phone reached the box at all and which path it hit. Empty request lines
  // (the [ipp] blank in the field log) are TCP keepalives from port probes.
  // 2.6.6 (field report 15, the "иероглифы"): a request line with CONTROL
  // bytes is NOT text at all - it is a TLS ClientHello (bytes 0x16 0x03
  // 0x01...): a phone that preferred the (now-removed) _ipps record opens
  // a TLS connection to port 631 and the handshake lands in our plain-IPP
  // listener. Logging the raw bytes produced the unreadable garbage lines;
  // the log now says what it IS (TLS probe) plus a short hex fingerprint,
  // and the line below treats it as probe junk: close quietly, no answer
  // (we cannot speak TLS; the phone retries in plain IPP per the _ipp
  // record it also holds).
  {
    bool binary = false;
    for (unsigned i = 0; i < reqLine.length(); i++) {
      uint8_t ch = (uint8_t)reqLine[i];
      if (ch < 0x09 || (ch > 0x0D && ch < 0x20) || ch == 0x7F) { binary = true; break; }
    }
    if (binary && reqLine.length() >= 2) {
      char hex[9];
      snprintf(hex, sizeof(hex), "%02X%02X%02X",
               (unsigned)(uint8_t)reqLine[0], (unsigned)(uint8_t)reqLine[1],
               (unsigned)(uint8_t)reqLine[2]);
      logln(String("[ipp] бинарный проб (первые байты ") + hex + " - TLS?) - закрыл тихо");
      c.stop();
      return;
    }
  }
  logln(String("[ipp] ") + (reqLine.length() ? reqLine.substring(0, 60) : "(empty line - port probe)"));
  // 2.6.2 (field report 11, log 7/8): Android ALSO probes the IPP port
  // with a plain GET (and repeats it after every 400 - the "print spooler
  // shows Ошибка задания / Ошибка печати" trail in both logs is GET ->
  // 400 -> retry). The GET has no Content-Length and no chunked framing
  // by design, so the framing check below answered 400 Bad Request - a
  // status the spooler reads as "printer rejected the job". Answer GETs
  // with a short honest HTTP 200 (the box is an IPP endpoint, GET / is a
  // liveness probe) instead, BEFORE any framing logic; only a genuine
  // malformed POST still gets the 400.
  if (reqLine.length() >= 3 && reqLine.startsWith("GET")) {
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n"
             "Content-Length: 21\r\nConnection: close\r\n\r\n"
             "ESP Print Server IPP\n");
    c.stop();
    return;
  }
  // 2.6.2: a request line that is EMPTY (keepalive tick) or not an HTTP
  // method at all is a probe too - close it without a verdict so the next
  // real POST on the SAME connection stays framed: after an empty line
  // the old code fell into the header loop with the NEXT line (the real
  // request line) consumed as a "header", and the FOLLOWING POST came
  // with its request line already eaten - log 7 shows exactly that pair
  // (empty line -> 400, then POST ... -> 400 with the POST line logged
  // but framing "absent"). This resync: no request line = close quietly;
  // non-method junk = close quietly (never a 400 the spooler may count).
  {
    int sp = reqLine.indexOf(' ');
    String method = sp > 0 ? reqLine.substring(0, sp) : String();
    if (method != "POST" && method != "GET") {
      c.stop();   // probe/keepalive junk: nothing to answer meaningfully
      return;
    }
  }
  // Line-capped like handleHttp: see the comment there.
  int hdrLines = 0;   // 2.6.25: header lines seen before the blank line (log only)
  for (int lines = 0; c.connected() && lines < 40; lines++) {
    String h = c.readStringUntil('\r'); c.readStringUntil('\n');
    if (h.length() == 0) break;
    hdrLines++;
    h.toLowerCase();
    if (h.startsWith("content-length:")) contentLength = h.substring(15).toInt();
    else if (h.startsWith("transfer-encoding:") && h.indexOf("chunked") >= 0) chunked = true;
    else if (h.startsWith("expect:") && h.indexOf("100-continue") >= 0) expect100 = true;
  }
  if (contentLength == -1 && !chunked) {
    // 2.6.7 (field report 16): a POST with no framing that arrives right
    // behind a big Print-Job is the phone's CUPS keepalive (httpWaitEOF
    // pipeline artifact - the NEXT request's first bytes ride the same
    // TCP stream); the phone retries it on a fresh connection seconds
    // later and succeeds (the field log: three 400s, then the same
    // poll answered successful-ok). The 400 ANSWER stays (honest HTTP,
    // and a dropped socket is indistinguishable from a dead box) but
    // the log line no longer reads like a refusal of a REAL job.
    // 2.6.25: the line says how many header lines preceded the blank
    // one. 0 = the request line came alone; 1 or more = real headers
    // without Content-Length / chunked. The field log of report 34
    // shows one such POST between every Print-Job and the job-state
    // polls, and its shape was never visible in the log.
    logf("[ipp] keepalive-POST без фрейминга (заголовков: %d, телефон перешлёт на новом сокете) - 400\n",
         hdrLines);
    // answer, do not just drop the socket: a silently dropped connection is
    // indistinguishable from a dead box and the client retries forever
    c.printf("HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    c.stop();
    return;
  }

  if (expect100) c.print("HTTP/1.1 100 Continue\r\n\r\n");

  // ---- IPP body over ONE transport view (Content-Length or chunked) ----
  // BodyStream de-chunks EVERYTHING that follows - header, attribute groups
  // and (in the spool path) the document - so the parsing code below never
  // sees a chunk boundary as an IPP byte (2.4.0; the old code parsed the
  // raw socket and mis-parsed chunked requests).
  ipp::Framing framing = chunked ? ipp::Framing::CHUNKED : ipp::Framing::LENGTH;
  // 2.6.3: idle timeout 10 s -> 30 s (field report 12, log (1)). The phone
  // mid-body can pause longer than 10 s (radio power save, its own spooler
  // state machine re-rendering, Mopria re-auth of the socket) - the cut
  // was reading as OUR dead peer and killing the transfer as "truncated".
  // A stalled client is still bounded (30 s), a dead one is caught by
  // connected() immediately.
  ipp::BodyStream bs(src, framing, contentLength, 30000);
  // 2.6.25: the header and the attribute groups are parsed by IppRequest.h
  // (pure C++ over BodyStream, covered by tests/test_ippreq.cpp). Until
  // 2.6.24 the walk lived here and read job-id with String::toInt() - see
  // the header for why that cost the phone its job state.
  ipp::Request req;
  if (!ipp::readHeader(bs, req)) {
    logln("[ipp] refused: IPP header never arrived - 400");
    c.printf("HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
    c.stop();
    return;
  }
  uint16_t opId = req.opId;
  uint32_t reqId = req.reqId;

  bool createJob = (opId == 0x0005);  // Create-Job
  bool sendDoc   = (opId == 0x0006);  // Send-Document
  bool printJob  = (opId == 0x0002);  // Print-Job (one-shot: attrs + doc)
  int slot = -1;
  // 2.6.5: the format gate flag, default-open until the attribute walk
  // (below) reads the job's document-format. Print-Job carries the format
  // IN the same body as the document, so the gate fires after the walk;
  // Validate-Job/Get-Printer-Attributes set it from the request attrs.
  // (pdfRefused is what keeps a PDF job from taking a spool slot.)
  bool pdfRefused = false;
  // Capacity is taken BEFORE parsing attributes, the same instant the
  // request is classified - and the SAME code path for Print-Job and
  // Create-Job. 2.4.0 regression: Print-Job took its slot inside a branch
  // guarded by `slot >= 0` (a catch-22: the slot only opens if already
  // open), so every Print-Job fell to the "not accepting" answer -
  // `op=0x0002 -> server-error-not-accepting-jobs` in the monitor with a
  // healthy empty box. Create-Job/Send-Document were unaffected, which
  // is why the printer still added and queried fine.
  if (createJob || printJob) {
    for (int i = 0; i < MAX_RAW_CLIENTS; i++) if (!rawActive[i]) { slot = i; break; }
    if (slot >= 0 && (!queue.canStore() || !queue.startJob(slot))) slot = -1;
    if (slot >= 0) {
      rawActive[slot] = true;
      if (engState == EngineState::IDLE) {
        engState = EngineState::RECEIVING;
        display.setState(UiState::RECEIVING);
      }
    }
  }
  if (createJob && slot >= 0) {
    ippOpenSlot = slot; ippOpenJobId = queue.jobId(slot); ippOpenSince = millis();
    ippLastCreatedId = ippOpenJobId;
    ippLastJobId = ippOpenJobId;     // 2.6.25: accepted - see the static's comment
    // 2.6.25: the job exists from this moment (its document follows in
    // Send-Document). Register it pending, as the answer says: a poll that
    // lands between the two requests must not take it for an unknown id.
    queue.markJobState(ippOpenJobId, 3);
  }
  if (printJob && slot < 0)
    logln("[ipp] Print-Job refused: no slot free or flash full");
  if (createJob && slot < 0)
    logln("[ipp] Create-Job refused: no slot free or flash full");
  if (sendDoc) {
    // Pair with the job Create-Job opened. Android does Create-Job ->
    // Send-Document on the same connection; the job-id attribute in the
    // request may be absent (implicit "last created").
    if (ippOpenSlot >= 0 && !rawActive[ippOpenSlot]) ippOpenSlot = -1;  // stale
    slot = ippOpenSlot;
    if (slot >= 0) {
      if (engState == EngineState::IDLE) {
        engState = EngineState::RECEIVING;
        display.setState(UiState::RECEIVING);
      }
    }
  }

  // ---- walk attribute groups to find end-of-attributes (0x03) ----
  // While walking, remember the requested document-format so we know whether
  // the incoming document is PWG raster (Android) or raw PCL (desktops),
  // and the job a job-targeted request (Send-Document / Cancel-Job /
  // Get-Job-Attributes / Get-Jobs) names.
  // 2.6.25 (field report 34): the walk itself is ipp::readAttributes() in
  // IppRequest.h. The inline version read job-id with String::toInt() -
  // job-id is an IPP integer (four binary bytes), so the result was always
  // 0 and a phone addressing its job by job-id was told not-found.
  {
    int walk = ipp::readAttributes(bs, req);
    if (walk < 0) logln("[ipp] тело запроса оборвано внутри атрибутов - отвечаю по прочитанному");
  }
  String docFormat = req.hasDocFormat ? String(req.docFormat)
                                      : String("application/octet-stream");
  uint32_t reqJobId = req.hasTarget ? req.target : 0;   // Cancel-Job target

  bool isPwg = docFormat == "image/pwg-raster";

  // 2.6.6 (field report 15): "application/pdf" is NO LONGER ADVERTISED -
  // hyperOS read the list, chose its PDF pipeline and sent a REAL PDF
  // Print-Job; our 0x040D refusal was correct IPP but hyperOS has no
  // re-render fallback (stock Android wprint does, Xiaomi's service does
  // NOT) - the job just failed. Advertise only what we actually accept;
  // a phone that wants to print then renders to image/pwg-raster itself
  // (the default BIPS/wprint behavior on a pwg-only printer). The gate
  // below stays as a SAFETY NET for a client that sends pdf anyway
  // (misbehaving third-party spoolers): refuse honestly with 0x040D.
  // 2.6.5: the gate fires HERE - after the attribute walk read the job's
  // document-format, before the spool loop drinks the document. A PDF job
  // releases the slot it took at classification time (above): endJob(discard)
  // tears the .tmp down, rawActive[] frees the capacity, and the answer
  // 0x040D tells the phone to re-render as PWG raster. The refused body
  // is still DRAINED (below) so the connection's HTTP framing survives
  // for the retry.
  if ((docFormat == "application/pdf" || docFormat == "application/postscript") &&
      (printJob || createJob || sendDoc)) {
    pdfRefused = true;
    logln(String("[ipp] document-format ") + docFormat + " отклонён (нет декодера PDF) - телефон перерендерит в PWG-растр");
    if (slot >= 0) {
      uint32_t jid = queue.jobId(slot);
      queue.endJob(slot, true);          // discard the never-filled stage
      if (jid) queue.markJobState(jid, 7);   // 2.6.25: refused job reads aborted (7)
      rawActive[slot] = false;
      if (opId == 0x0006) { ippOpenSlot = -1; ippOpenJobId = 0; }
      if (engState == EngineState::RECEIVING) {
        engState = EngineState::IDLE;
        display.setState(uiFor(engState));
      }
      slot = -1;                          // the spool loop must not run
    }
  }

  // response builder
  String ippResp = "HTTP/1.1 200 OK\r\nContent-Type: application/ipp\r\n"
                   "Connection: close\r\n\r\n";
  auto attrStr = [&](uint8_t tag, const char* name, const char* val) {
    uint16_t nl = strlen(name), vl = strlen(val);
    ippResp += (char)tag; ippResp += (char)(nl >> 8); ippResp += (char)(nl & 255);
    ippResp += name;
    ippResp += (char)(vl >> 8); ippResp += (char)(vl & 255);
    ippResp += val;
  };
  // multi-value: first value carries the name, the rest have empty name
  auto attrStrMulti = [&](uint8_t tag, const char* name, std::initializer_list<const char*> vals) {
    bool first = true;
    for (const char* v : vals) {
      uint16_t nl = first ? strlen(name) : 0, vl = strlen(v);
      ippResp += (char)tag; ippResp += (char)(nl >> 8); ippResp += (char)(nl & 255);
      if (first) ippResp += name;
      ippResp += (char)(vl >> 8); ippResp += (char)(vl & 255);
      ippResp += v;
      first = false;
    }
  };
  // integer (0x21) / enum (0x23) values are BINARY 4-byte. The old code sent
  // queued-job-count / copies-default / printer-up-time as keyword strings
  // ("0"/"1") - a type mismatch a strict RFC 8011 client rejects the whole
  // response for - and job-id/printer-state were hand-rolled per-attribute.
  auto attrInt = [&](uint8_t tag, const char* name, uint32_t v) {
    uint16_t nl = strlen(name);
    ippResp += (char)tag; ippResp += (char)(nl >> 8); ippResp += (char)(nl & 255);
    ippResp += name;
    ippResp += (char)0; ippResp += (char)4;
    ippResp += (char)(v >> 24); ippResp += (char)(v >> 16);
    ippResp += (char)(v >> 8);  ippResp += (char)(v);
  };
  ippResp += (char)0x01; ippResp += (char)0x01;   // version 1.1
  uint16_t status = 0;
  ippResp += (char)(status >> 8); ippResp += (char)(status & 255);
  ippResp += (char)((reqId >> 24) & 255); ippResp += (char)((reqId >> 16) & 255);
  ippResp += (char)((reqId >> 8) & 255); ippResp += (char)(reqId & 255);
  // remember where the status-code bytes sit inside ippResp so a refusal
  // (disk full) can patch them in place later - they follow the HTTP header
  // ("\r\n\r\n") and the 2 version bytes.
  const size_t ippBodyStart = ippResp.indexOf("\r\n\r\n") + 4;
  const size_t statusOff = ippBodyStart + 2;
  // 2.6.25: send the answer with an explicit Content-Length. The IPP body
  // is binary (it holds NUL bytes), so until now the response was delimited
  // by the closing connection only - legal HTTP, but a client that reads
  // the body by Content-Length (or one that sees the socket linger) had to
  // fall back to end-of-file to know the answer was complete. The header
  // block ends at ippBodyStart - 2 (its last CRLF); the length is inserted
  // there and the body follows unchanged.
  auto sendIpp = [&]() {
    c.print(ippResp.substring(0, ippBodyStart - 2));
    c.printf("Content-Length: %u\r\n\r\n",
             (unsigned)(ippResp.length() - ippBodyStart));
    c.print(ippResp.substring(ippBodyStart));
  };
  // job-uri of a spool id - the address Android's wprint monitors and
  // cancels by (2.6.2); every job group of an answer carries it
  auto jobUri = [&](uint32_t id) {
    return "ipp://" + net.ip() + ":" + String(IPP_PORT) + "/lp/job/" + String(id);
  };
  ippResp += (char)0x01;                          // operation attributes tag
  attrStr(0x47, "attributes-charset", "utf-8");
  attrStr(0x48, "attributes-natural-language", "en-us");

  bool supported = (opId == 0x000B || opId == 0x0004 || opId == 0x0002 ||
                    opId == 0x0005 || opId == 0x0006 || opId == 0x0009 ||
                    opId == 0x000A || opId == 0x0008);
  // Get-Printer-Attributes / Validate-Job / Print-Job / Create-Job /
  // Send-Document / Get-Job-Attributes / Get-Jobs / Cancel-Job
  if (supported) {
    if (opId == 0x000B) {
      ippResp += (char)0x04;                       // printer-attributes-tag
      // NOTE ordering below follows the RFC 8011 "required order" so strict
      // clients (Android wprint, iOS) parse it: charset, natural-language,
      // printer-uri-* ..., then everything else.
      attrStr(0x45, "printer-uri-supported", ("ipp://" + net.ip() + ":" + String(IPP_PORT) + "/lp").c_str());
      attrStr(0x44, "uri-security-supported", "none");
      attrStr(0x44, "uri-authentication-supported", "none");
      attrStr(0x42, "printer-name", PRINTER_NAME);
      attrStr(0x41, "printer-make-and-model", "ESP Print Server (parallel port)");
      attrStr(0x41, "printer-info", PRINTER_INFO);
      attrStr(0x41, "printer-location", "LPT");
      // PWG raster first: Android wprint picks the format by exact string
      // match against document-format-supported; without image/pwg-raster
      // here, Android shows "принтер не поддерживается".
      attrStrMulti(0x49, "document-format-supported",
                   {"image/pwg-raster", "application/vnd.hp-pcl", "application/octet-stream"});
      // 2.6.6 (field report 15): application/pdf REMOVED from the
      // advertisement - 2.6.5 listed it to please hyperOS' validator, and
      // hyperOS took the invitation LITERALLY: it sent a real
      // document-format=application/pdf Print-Job (its native pipeline for
      // pictures) and treated our correct 0x040D refusal as a hard job
      // failure (Xiaomi's service, unlike stock Android wprint, has NO
      // re-render fallback - nothing printed). A pwg-only advertisement is
      // what stock Android BIPS expects anyway; the phone then renders to
      // image/pwg-raster itself. The 0x040D gate for an incoming pdf body
      // stays (safety net for spoolers that ignore the list).
      attrStrMulti(0x44, "ipp-versions-supported", {"1.1", "2.0"});
      // 2.6.5 (X8 Pro): printer-uuid in the attributes too - the Mopria
      // validation path keys a "printer" on a stable UUID across
      // discovery (TXT UUID) AND capabilities (this attribute); a response
      // without it reads as "generic endpoint", and Xiaomi's list drops
      // it even though every probe returned successful-ok. Type is uri
      // (0x45) per RFC 8011, value the SAME urn as the mDNS TXT UUID.
      attrStr(0x45, "printer-uuid",
              (String("urn:uuid:964") + String((uint32_t)ESP.getEfuseMac(), HEX) + "-esp32s3").c_str());
      // operations-supported: the FULL set this build actually answers -
      // clients probe it (Get-Printer-Attributes + CUPS ops) to decide
      // whether two-step Create-Job/Send-Document may be used. The old list
      // lacked Create-Job/Send-Document/Get-Job-Attributes/Get-Jobs/
      // Cancel-Job, so Android's IPP stack either fell back to Print-Job or
      // failed on its preferred path.
      attrStrMulti(0x44, "operations-supported",
                   {"0x0002", "0x0004", "0x0005", "0x0006", "0x0008", "0x0009", "0x000A", "0x000B"});
      // printer-state: RFC 8011 enum, emitted ONCE (a keyword "idle" copy
      // used to precede it - two attributes with the same name and
      // conflicting types in one group). Live: 5 (processing) while the
      // engine feeds a job, 3 (idle) otherwise.
      attrInt(0x23, "printer-state", engState == EngineState::PRINTING ? 5 : 3);
      // honest reasons: paper-out and LPT error are things the client/user
      // can actually act on; a dead disk is "other"
      attrStr(0x44, "printer-state-reasons",
              lpt.status() == LptStatus::PAPER_OUT ? "media-empty" :
              lpt.status() == LptStatus::ERROR_STATE ? "other" : "none");
      // boolean printer-is-accepting-jobs: tied to actual spool capacity
      // (flash below the free margin = not accepting), not a hard "yes"
      {
        const char* n = "printer-is-accepting-jobs";
        uint16_t nl = strlen(n);
        ippResp += (char)0x22; ippResp += (char)(nl >> 8); ippResp += (char)(nl & 255);
        ippResp += n; ippResp += (char)0; ippResp += (char)1;
        ippResp += (char)(queue.canStore() ? 1 : 0);
      }
      attrInt(0x21, "queued-job-count", (uint32_t)queue.pendingCount());   // live, not "0"
      attrStrMulti(0x44, "media-supported", {"iso_a4_210x297mm", "na_letter_8.5x11in"});
      attrStr(0x44, "media-default", "iso_a4_210x297mm");
      attrStr(0x44, "print-color-mode-default", "monochrome");
      attrStrMulti(0x44, "print-color-mode-supported", {"monochrome"});
      attrStr(0x44, "pdl-override-supported", "not-attempted");
      attrStrMulti(0x44, "compression-supported", {"none"});
      attrStrMulti(0x44, "sides-supported", {"one-sided"});
      attrInt(0x21, "copies-default", 1);
      attrInt(0x21, "printer-up-time", millis() / 1000);
      // pwg-raster-document-parameters Android looks for. A B&W printserver
      // must advertise BOTH types (Michael Sweet's guidance on the PWG list,
      // https://www.pwg.org/archives/ipp/2014/018345.html): black_1 (1-bit)
      // and sgray_8 (8-bit gray) - whichever the client picks, the firmware
      // decoder handles both (PwgToPcl). srgb_8 is also accepted (luma).
      attrStr(0x44, "pwg-raster-document-resolution-supported", "300dpi");
      attrStrMulti(0x44, "pwg-raster-document-type-supported",
                   {"black_1", "sgray_8", "srgb_8"});
      attrStr(0x44, "pwg-raster-document-sheet-back", "normal");
      attrStr(0x44, "printer-device-id", "MFG:ESP;MDL:PrintServer;CMD:PCL;");
      attrStrMulti(0x44, "printer-resolution-supported", {"300dpi"});
    } else if (opId == 0x0002 || opId == 0x0005 || opId == 0x0006) {
      // job attributes for Print-Job / Create-Job / Send-Document.
      // REAL spool id (see PrintQueue::jobId): a hardcoded 1 pointed at a
      // phantom /job/1 that could collide with a truly spooled job #1.
      uint32_t jid;
      if (opId == 0x0002) {
        jid = slot >= 0 ? queue.jobId(slot) : 0;   // slot already opened above
      } else if (opId == 0x0005) {
        jid = slot >= 0 ? queue.jobId(slot) : 0;
      } else {              // Send-Document: the paired job id
        jid = (slot >= 0) ? ippOpenJobId : 0;
      }
      ippResp += (char)0x02;                       // job attributes tag
      attrInt(0x21, "job-id", jid);                // integer
      if (opId == 0x0005) {
        attrInt(0x23, "job-state", 3);             // pending: document not yet sent
      } else {
        // 2.6.3 (field report 12, user request): Print-Job answers with
        // the job ALREADY completed (9). The phone's spooler window
        // closes the moment its monitor hears "completed" - what the
        // box does with the job afterwards (queue -> LPT print) is the
        // box's own business. The user said it plainly: "нам дальше всё
        // равно, главное чтобы Android отправил задание - пусть думает,
        // что всё ОК". An honest pending(3) made wprint hold the
        // notification open until its terminal poll - which it issued
        // exactly ONCE (log (2)) and then waited forever on a state we
        // never progressed in time. Completed-at-acknowledge is also
        // what a dumb network print box does: the job was accepted and
        // handed to the device; the device is a black box from the
        // client's point of view.
        attrInt(0x23, "job-state", 9);             // enum: 9 = completed
      }
      attrStr(0x44, "job-state-reasons", "none");
      attrStr(0x42, "job-uri", ("ipp://" + net.ip() + ":" + String(IPP_PORT) + "/lp/job/" + String(jid)).c_str());
    } else if (opId == 0x0009 || opId == 0x000A) {   // Get-Job-Attributes / Get-Jobs
      // 2.4.1: answer from the job-state registry (PrintQueue). Android
      // polls these right after Print-Job - an "unknown-job" answer made
      // its notification flip to failed while the job sat in the spool.
      //
      // 2.6.25 (field report 34: the phone's spooler shows "ошибка задания"
      // after EVERY print, although the job prints). The field log of
      // 2.6.24 reads Print-Job -> successful-ok, Get-Jobs -> successful-ok,
      // Get-Job-Attributes -> client-error-not-found, and ends there: the
      // spooler takes 0x0404 for "the job is gone" and fails the job. The
      // id resolution moved to ipp::answerJobQuery() (IppRequest.h, host
      // tested); it closes the three ways that request could miss:
      //  - job-id is an IPP integer (four binary bytes) and was read as
      //    text, i.e. as 0;
      //  - with no usable id the old code fell back to ippLastCreatedId,
      //    which only Create-Job sets - a Print-Job job had none to fall
      //    back to;
      //  - an id the registry does not hold answered not-found. Since the
      //    Print-Job answer already reports the job COMPLETED (2.6.3, on
      //    the user's request), a later poll must not contradict it: while
      //    the box remembers any job this boot, a forgotten id is answered
      //    as completed. With an empty registry (nothing accepted since
      //    boot) the honest not-found stays - a job lost to a reboot was
      //    not printed.
      ipp::JobAnswer ans = ipp::answerJobQuery(
          req, ippLastJobId,
          [](uint32_t id) { return queue.jobStateOf(id); },
          []() { return queue.anyJobKnown(); });
      // one line per poll: which job was asked for, how it was addressed
      // and what the box answered - the field log never showed the id
      // behind the not-found verdicts.
      logf("[ipp] запрос состояния: job %u (%s) -> %s\n",
           (unsigned)(ans.found ? ans.id : (req.hasTarget ? req.target : 0)),
           req.hasTarget ? (req.targetFromUri ? "по job-uri" : "по job-id")
                         : (ippLastJobId ? "без адреса - последнее задание"
                                         : "без адреса, заданий не было"),
           ans.found ? (ans.synthesized ? "неизвестный id - отвечаю completed (9)"
                                        : (opId == 0x000A ? "список заданий реестра"
                                                          : "состояние из реестра"))
                     : "not-found (0x0404)");
      // job-state-reasons of a registry state: the IPP keyword "none" for
      // every live state; a job the box refused (7, see the spool loop) and
      // one the phone cancelled (8, Cancel-Job below) are reported with the
      // RFC 8011 reason that matches them.
      auto stateReasons = [](uint8_t s) -> const char* {
        return s == 7 ? "job-aborted-by-system" : s == 8 ? "job-canceled-by-user" : "none";
      };
      if (opId == 0x000A) {
        // 2.6.7 (field report 16, the OLD phone's spooler never closes):
        // Get-Jobs without a resolvable job-uri (the phone's monitor
        // lists ALL jobs) got the EMPTY answer above - an empty job list
        // is IPP-legal, but the phone's print monitor reads it as "no
        // job in any state" and its notification window stays open
        // forever (the paper came out, the box says completed, the
        // phone still shows "печать..."). The registry IS a list - the
        // last JOB_HISTORY jobs with their states - answer with ALL of
        // them; a monitor that matched its job by uri/id finds it with
        // job-state=9 and closes the window; a client that asked for
        // not-completed jobs sees the honest per-job states.
        bool listed = false;                    // is the requested job among them?
        for (uint32_t i = 0; i < PrintQueue::JOB_HISTORY; i++) {
          uint32_t id = queue.historyJobId(i);
          if (!id) continue;
          uint8_t s = queue.jobStateOf(id);
          if (id == ans.id) listed = true;
          ippResp += (char)0x02;                   // job attributes tag
          attrInt(0x21, "job-id", id);             // integer
          attrInt(0x23, "job-state", s);           // enum: 3/5/7/8/9
          attrStr(0x44, "job-state-reasons", stateReasons(s));
          attrStr(0x42, "job-uri", jobUri(id).c_str());
        }
        // 2.6.25: a job the request names that is no longer in the list
        // gets the same answer the 0x0009 path gives - completed - instead
        // of "vanished from the queue".
        if (ans.synthesized && !listed) {
          ippResp += (char)0x02;                   // job attributes tag
          attrInt(0x21, "job-id", ans.id);         // integer
          attrInt(0x23, "job-state", ans.state);   // enum: 9 completed
          attrStr(0x44, "job-state-reasons", "none");
          attrStr(0x42, "job-uri", jobUri(ans.id).c_str());
        }
        // Get-Jobs with no registry entries at all: empty answer stays legal
      } else if (ans.found) {
        ippResp += (char)0x02;                     // job attributes tag
        attrInt(0x21, "job-id", ans.id);           // integer
        attrInt(0x23, "job-state", ans.state);     // enum: 3/5/7/8/9 (see registry)
        attrStr(0x44, "job-state-reasons", stateReasons(ans.state));
        attrStr(0x42, "job-uri", jobUri(ans.id).c_str());
      } else {
        // registry empty and nothing to fall back to: job unknown - not-found
        ippResp = ippResp.substring(0, statusOff) + (char)0x04 + (char)0x04 +
                  ippResp.substring(statusOff + 2);
        ippResp += (char)0x02;                     // job attributes tag
      }
    } else if (opId == 0x0008) {                   // Cancel-Job
      // cancel the pending job if it is still waiting in the spool; a job
      // mid-print cannot be stopped mid-page (no pause/resume on LPT)
      uint32_t target = reqJobId ? reqJobId : ippLastCreatedId;
      bool cancelled = queue.removeJobById(target);
      if (cancelled) {
        // 2.6.25: the job is gone from the spool - the registry must not
        // keep listing it as pending (3) forever. It reads canceled (8)
        // from now on; a job already reported completed stays completed.
        queue.markJobState(target, 8);
        logf("[ipp] Cancel-Job: removed job %u from the spool\n",
             (unsigned)target);
      }
      // 2.6.2 (field report 11, log 8): a job that already COMPLETED (or
      // was removed after printing) is gone from the spool, and the old
      // path answered 0x0404 not-found - Android's "отмена задания" window
      // then never closed (it retries, gets not-found again, forever).
      // RFC 8011: a cancel for a job already in a terminal state is
      // successful-ok (the job is cancelled-or-completed; nothing to do).
      // Only a job the registry never saw at all stays not-found.
      if (!cancelled) {
        if (queue.jobStateOf(target)) {
          // known job, already terminal (9) or no longer in the spool:
          // acknowledge so the phone's cancel window closes
          logf("[ipp] Cancel-Job: job %u already terminal - acknowledged\n",
               (unsigned)target);
        } else {
          ippResp = ippResp.substring(0, statusOff) + (char)0x04 + (char)0x04 +
                    ippResp.substring(statusOff + 2);
        }
      }
    }
    ippResp += (char)0x03;                         // end-of-attributes
    bool stored = true;                            // endJob verdict (below)
    bool truncated = false;                        // transfer ended before all
    bool answered = false;                         // 2.6.3: spool loop already sent the response
                                                   // promised bytes (denied below)
    // stream the document data (after the attr groups) into the spool.
    // Handles both Content-Length and chunked transfer via BodyStream, and
    // knows the doc format (isPwg) - PWG raster files get converted to PCL
    // at print time. Send-Document closes the spool; a Create-Job with no
    // document keeps its slot open for the following Send-Document.
    if ((opId == 0x0002 || opId == 0x0006) && slot >= 0) {
      // slot was taken at request classification (see the capacity-gate
      // comment above): Print-Job and Create-Job BEFORE attribute parsing,
      // Send-Document from the Create-Job pairing. Spool straight here.
      {
        queue.markFormat(slot, isPwg);
        // 2.6.22 (field reports 30-31, the blank-sheets incident): the
        // attribute says image/pwg-raster, but the phone may send the
        // raster anyway even with octet-stream/default format (the field
        // logs' 7.4 MB jobs were classified raw and fed to the printer
        // as raw PCL - tens of blank sheets). Sniff the PWG magic on the
        // FIRST bytes of the document: "RaS2" at the stream head IS the
        // format, whatever the attribute claims. The classifier runs
        // once per job (first 4 document bytes), costs nothing mid-loop.
        // (The raw-9100 path gains the same sniff below - see the
        // first-byte gate comment there.)
        uint32_t magic = 0; uint8_t magicGot = 0;   // 2.6.22: PWG magic sniff
        recvBytes = 0;                  // fresh progress counter (2.4.7)
        uint32_t spoolStartMs = millis();   // 2.6.6: verdict line time/rate
        // 2.4.15: LENGTH-framed bodies promise their exact size - the OLED
        // "Загрузка А из Б" line gets a real Б. Chunked framing promises
        // nothing (the terminal chunk has not arrived), so it keeps 0 and
        // the line stays the honest running count. bs already consumed the
        // IPP header + attribute groups by here: those bytes belong to the
        // SAME body, so the total is the whole Content-Length and the
        // numerator starts at the bytes the attribute walk already ate
        // (bs.stats().bodyBytes) - the fraction stays honest end-to-end.
        recvTotal = (framing == ipp::Framing::LENGTH && contentLength > 0)
                      ? (uint32_t)contentLength : 0;
        uint32_t hdrAte = (uint32_t)bs.stats().bodyBytes;
        recvBytes = hdrAte;              // numerator starts where bs is now
        // 2.6.2: 2 KiB receive window (was 1 KiB). The chunked path runs
        // a pump() every time the socket is momentarily empty; halving the
        // read() call count halves the per-call ceremony over a 2.3 MB
        // Android body (~2300 -> ~1150 round trips), and the LWIP receive
        // window (2 x TCP_MSS) fills a 2 KiB read in one shot when the
        // phone keeps up.
        // 2.6.16: heap window, not stack. The IPP receive loop sits at the
        // deepest call chain in the box (handleIpp -> spool loop with
        // IppClientSource + BodyStream + String temps below it); a 2 KiB
        // stack array here was measured against the loopTask canary in
        // the field (phone jpeg, report 25: "Stack canary watchpoint
        // triggered (loopTask)"). One heap allocation, reused for every
        // job (loopTask is single-threaded); malloc failure degrades to
        // the honest truncated path.
        static uint8_t* buf = nullptr;
        if (!buf) buf = (uint8_t*)malloc(2048);
        const bool noWindow = (buf == nullptr);   // OOM: bail below, no break
        const size_t BUFN = 2048;
        size_t spoolBytes = 0;        // bytes actually stored (for the log line)
        int r;
        // 2.4.11: the loop breaks the moment the spool writer refuses
        // (WRITE_HEADROOM / flash full). IPP is chunked: the body reader
        // behind bs ends at Content-Length/chunk end, so a spurious
        // "truncated" answer would go to the client; the explicit
        // full-flag keeps that honest (a job that did not fit is a
        // server-error, not a client-desync).
        bool full = false;
        bool ramOver = false;   // 2.5.0: RAM spool refused (job > SPOOL_RAM_BYTES)
        if (noWindow) { truncated = true; }
        while (!truncated && (r = bs.read(buf, BUFN)) != 0) {
          if (r < 0) { truncated = true; break; }
          // 2.6.22: PWG magic sniff on the document's first 4 bytes -
          // "RaS2" IS image/pwg-raster regardless of the attribute (the
          // field jobs arrived with no format attribute at all and the
          // raster hit the printer as raw PCL: blank sheets). One check
          // per job, zero cost after the 4th byte.
          if (magicGot < 4) {
            for (int mi = 0; mi < r && magicGot < 4; mi++)
              magic = (magic << 8) | buf[mi], magicGot++;
            if (magicGot == 4) {
              if (magic == 0x52615332u /* "RaS2" */) {
                if (!isPwg) logln("[ipp] PWG-магия RaS2 в документе без атрибута - конвертирую как image/pwg-raster");
                isPwg = true;
              } else if (isPwg) {
                logln("[ipp] документ не начинается с RaS2 при заявленном image/pwg-raster - печатаю как raw");
                isPwg = false;
              }
              queue.markFormat(slot, isPwg);   // re-classify BEFORE finalize
            }
          }
          queue.write(slot, buf, (size_t)r);
          if (queue.writerFailed(slot)) { full = true; break; }
          if (queue.ramRefused(slot)) { ramOver = true; break; }
        spoolBytes += (size_t)r;
        recvBytes = hdrAte + (uint32_t)spoolBytes;   // badge/[dbg]/OLED pulse while spooling
        // 2.6.3 (field report 12, logs (1)/(2)): keep the panel and the
        // OLED ALIVE while the phone's body streams in. With a healthy
        // sender the socket is NEVER empty - bs.read() returns immediately
        // every pass - so BodyStream's src_.pump() (which carries the
        // web-accept and the OLED service) never ran: the badge stayed at
        // its boot value ("загрузка 0 Б" on the screen the whole transfer,
        // the web panel hung, and setRecvProgress in loop() never executed
        // because loop() does not turn during a receive). Now every 64 KiB
        // of accepted body pays one pump(): the display line and the web
        // panel update ~30 times over a 2 MB job - the phone sees them
        // through the /badge poll that panelPump answers.
        if ((spoolBytes & 0xFFFF) < (uint32_t)r) {
          display.setRecvProgress(recvBytes, recvTotal);
          panelPump();                 // OLED + LED + web + LPT poll
        }
        }
        if (full) logln("[ipp] спул переполнен: задание отброшено (не влезло во флэш)");
        // 2.6.13: ramRefused fires when the PSRAM tail cannot grow
        // further (8 MiB minus stages consumed) - the wording names the
        // real ceiling: ОЗУ целиком, флэш в приёме больше не участвует.
        if (ramOver) logln("[ipp] задание больше ОЗУ-спула (стейдж 1792 КБ + PSRAM-хвост): разбейте документ");
        // 2.6.11 (field report 20, user request): both IPP refusals reach
        // the OLED as "переполнение памяти" - the same verdict the raw
        // path now shows, so the operator can split the document and
        // re-send it in halves regardless of transport.
        if (full || ramOver) display.setError("переполнение памяти");
        recvTotal = 0;                  // 2.4.15: finalize clears the promise;
        recvBytes = 0;                  // 2.5.1: ...and the OLED line goes quiet
        // (log5 symptom "Написано на экране загрузка 0 чего-то байт": after a
        // DENIED transfer the numerator kept the last mid-receive value
        // until the next job overwrote it, while engState had already
        // returned to IDLE - the RECEIVING line showed a frozen "0 Б".
        // Zeroing BOTH fields here matches the raw-path finalize.)
        uint32_t jid = queue.jobId(slot);    // 0 after endJob - capture first
        // 2.6.3 (field report 12, logs (1)/(2)): ANSWER FIRST, FINALIZE
        // AFTER. endJob() moves the whole PSRAM stage into LittleFS - for
        // the field 1.96 MB job that is ~10-20 s of flash erase/program
        // while the phone's TCP connection sits open with NOTHING being
        // written to it. The phone's IPP client gives up on the silent
        // socket, RSTs it, the remaining body bytes never arrive, and
        // bs.read() returns -1 -> truncated -> the job that had arrived
        // in full gets DENIED ("Print-Job: 1959331 B - DENIED (truncated
        // transfer)" in log (1) - the transfer was fine until the silence;
        // the retry then hit the empty-line resync hole and died with
        // the framing 400). The response now leaves BEFORE the flash
        // work and endJob() runs once the socket is served; every
        // verdict field (truncated/full/ramOver) is already known here.
        uint16_t deny = truncated ? 0x0400 : (full || ramOver) ? 0x0503 : 0;
        if (deny) {
          ippResp = ippResp.substring(0, statusOff) + (char)(deny >> 8) + (char)(deny & 255) +
                    ippResp.substring(statusOff + 2);
        }
        sendIpp();                     // verdict to the client NOW
        // 2.6.6 (field report 15): transfer TIME and RATE in the verdict
        // line - the previous field logs had to be reconstructed from the
        // core's millisecond stamps; now every Print-Job verdict says how
        // long the body took and at what speed (284569 B in 255 s = 1.1
        // KB/s would have been visible at a glance as a phone-side crawl).
        {
          uint32_t tMs = millis() - spoolStartMs;
          unsigned kb = (unsigned)(spoolBytes / 1024);
          logf("[ipp] %s: %u B (job %u)%s%s [%lu мс, %u КБ/с]\n",
                      opId == 0x0006 ? "Send-Document" : "Print-Job",
                      (unsigned)spoolBytes, (unsigned)jid,
                      truncated ? " - DENIED (truncated transfer)" :
                      ramOver ? " - DENIED (больше ОЗУ+флэш спула)" :
                      " - stored",
                      full ? " - флэш спула переполнен" : "",
                      (unsigned long)tMs,
                      tMs > 512 ? kb / (unsigned)(tMs / 1024) : kb);
        }
        // 2.6.3: the job-state registry says COMPLETED from this instant -
        // the answer above already told the phone job-state 9, and any
        // follow-up Get-Job-Attributes/Get-Jobs poll must agree with it
        // (a poll hitting 3 here would re-open the spooler window wprint
        // just closed on our own answer).
        // 2.6.25 (field report 34): until now this mark was the FIRST of
        // three - endJob() below re-marked the job 3 (pending) and the
        // engine 5 (processing), so the very next poll said "pending" for
        // a job the Print-Job answer had called completed. 7 and 9 are now
        // terminal in PrintQueue::markJobState(); the later marks bounce.
        // A job the box REFUSED (truncated body, spool full, RAM spool
        // over) is registered as 7 (aborted) instead: its Print-Job answer
        // was an error status, and a poll must not call that job printed.
        if (!truncated && !ramOver && !full) {
          queue.markJobState(jid, 9);
          ippLastJobId = jid;          // accepted - see the static's comment
        } else if (jid) {
          queue.markJobState(jid, 7);
          if (!ippLastJobId) ippLastJobId = jid;   // the only job this boot
        }
        stored = queue.endJob(slot, truncated || full || ramOver);
        rawActive[slot] = false;
        if (opId == 0x0006) { ippOpenSlot = -1; ippOpenJobId = 0; }
        // IDLE only from RECEIVING - see the slot-taking comment above: never
        // clobber PRINTING, or the running job's decoder restarts mid-file.
        if (engState == EngineState::RECEIVING) {
          engState = EngineState::IDLE;
          display.setState(uiFor(engState));
        }
        answered = true;               // the c.print below must not repeat
      }
    }
    if (pdfRefused) {
      // 2.6.5: honest 0x040D - the phone re-renders the job as PWG raster
      // (the format this box actually decodes) and resends; RFC 8011's
      // document-format-not-supported is exactly this negotiation.
      // DRAIN the refused body first (below) so the HTTP framing of the
      // SAME connection stays intact for the retry that follows.
      ippResp = ippResp.substring(0, statusOff) + (char)0x04 + (char)0x0D +
                ippResp.substring(statusOff + 2);
    } else if ((opId == 0x0002 || opId == 0x0005) && slot < 0) {
      // Create-Job/Print-Job refused BEFORE spooling (disk full / too many
      // concurrent jobs): 0x0506 not-accepting rather than a bare device
      // error - the client can hold its job and retry later.
      ippResp = ippResp.substring(0, statusOff) + (char)0x05 + (char)0x06 +
                ippResp.substring(statusOff + 2);
    } else if (slot >= 0 && !stored && !answered) {
      // refused BEFORE spooling (disk full / too many concurrent jobs), the
      // flash filled mid-transfer, or the transfer was truncated: tell the
      // client honestly instead of "OK" + a vanishing/half job. RFC 8011:
      // 0x0503 = server-error-device-error (our side is full/broken),
      // 0x0400 = client-error-bad-request (truncated request body).
      // 2.6.3: a Print-Job/Send-Document that reached the spool loop is
      // answered INSIDE it (answered=true) before endJob(); only the
      // pre-spool refusals (slot taken, canStore false, endJob reject
      // before any byte) still land here.
      uint16_t deny = truncated ? 0x0400 : 0x0503;
      ippResp = ippResp.substring(0, statusOff) + (char)(deny >> 8) + (char)(deny & 255) +
                ippResp.substring(statusOff + 2);
    }
    // final status text into the serial verdict line
    if (pdfRefused && opId != 0x000B && opId != 0x0004) {
      // 2.6.5: DRAIN the refused (PDF) body before answering. The phone
      // keeps sending once the response arrives (it cannot know we will
      // refuse); drinking the promised bytes keeps this connection's HTTP
      // framing intact so the retry (re-rendered as PWG raster) arrives
      // as a clean request, not as garbage after undrained body bytes.
      // Bounded by the same 30 s idle guard; bytes are discarded.
      uint8_t sink[1024];
      while ((bs.read(sink, sizeof(sink))) > 0) { /* discard */ }
    }
    if (!answered) sendIpp();            // 2.6.3: answered already inside the spool loop
  } else {
    // unsupported operation (e.g. CUPS Get-Notifications): respond with
    // client-error-operation-not-supported (0x040C) and a VALID attribute
    // list. The old code appended two stray bytes where attributes were
    // expected and left the success status (0x0000) in place - strict
    // clients failed parsing the whole response.
    ippResp = ippResp.substring(0, statusOff) + (char)0x04 + (char)0x0C +
              ippResp.substring(statusOff + 2);
    ippResp += (char)0x03;                         // end-of-attributes
    sendIpp();
  }
  logf("[ipp] op=0x%04X -> %s\n", (unsigned)opId,
                ippStatusText((uint16_t)((unsigned char)ippResp[statusOff] << 8 |
                                        (unsigned char)ippResp[statusOff + 1])));
  c.stop();
}

void setup() {
  Serial.begin(115200);
  delay(100);
  // 2.5.3 flight recorder FIRST: judge the previous boot, and only then
  // let PSRAM join the heap (never in safe mode). Done here, not in the
  // IDF hook that intercepted the original call: at that point the IDF
  // has not read the reset reason yet, and a verdict made on an unknown
  // reason would count EVERY boot as a crash. From here on the record is
  // live: if this boot crashes anywhere below, the next one knows how far
  // we got.
  bootGateStart();
  bootReport();
  ramSpoolDisabled = bootLedger().verdict().safeMode;
  bootLedger().mark(BOOT_STAGE_SETUP, millis());
  // WIFI_CONNECTING before display.begin(): begin() calls render() itself,
  // so "ESP Print Server / Подкл. к ХХХ" is on screen the moment the OLED is
  // initialised - not only after the (blocking) net.begin().
  display.setState(UiState::WIFI_CONNECTING);
  display.begin();
  led.begin();                            // status LED mirrors the OLED from now on
  // 2.6.10 (field report 19): restore the saved LED brightness level
  // (POST /led writes /led.cfg, one ASCII digit). The read happens AFTER
  // LittleFS is up (the FS mounts further down in setup()) - deferred:
  // restoreLedLevel() is called right after the mount instead. Missing
  // file / parse error leaves the 2.6.7-equivalent default (level 3).
  pinMode(PIN_BTN, INPUT_PULLUP);         // BOOT button: hold = configuration AP
  // 2.5.2: a boot loop or a bad PSRAM verify is a display-level event too -
  // the user watches the box from across the room, not the serial port.
  if (ramSpoolDisabled)
    display.setError("защита: 2 аварии - без ОЗУ-спула");

  // 2.4.14: explicit "storage" label. begin(true) with no label looks for a
  // "spiffs"-labeled partition, the partition table here names the data
  // slice "storage" -> ESP_ERR_NOT_FOUND, no format, no mount, and every
  // queue open() then errors "File system is not mounted" ~every 7 ms
  // (2.4.13 field report). With the right label the first boot formats
  // the blank slice and mounts it for real.
  // 2.5.4 (field report 7): the first boot of the flashed full image sat
  // SILENT for 91 s ("не работает") - the blank spool slice needs a one-off
  // LittleFS format, and begin(true) formats with NO word of warning while
  // the box looks dead. The mount is now staged honestly:
  //   1) try WITHOUT formatting first: a healthy filesystem mounts in ~ms
  //      and the 91 s only ever happen on a truly blank/dirty slice;
  //   2) only on failure log that a ~90 s one-off format follows (the
  //      16 MB storage slice = 8064 KiB = 2016 blocks x ~45 ms erase) AND
  //      latch the OLED/LED state so "подготовка спула ~90 с" is on screen
  //      while it runs - the format is ONE blocking IDF call, tick() cannot
  //      pump through it. A reboot DURING the format restarts it from zero
  //      (each power-cycle also wiped the ledger: the field log's two
  //      "загрузка #1" lines), which is why the user's two reboots made it
  //      worse - the log line says exactly that.
  uint32_t lfsMountT0 = millis();
  if (LittleFS.begin(false, "/littlefs", 10, "storage")) {
    logf("[q] LittleFS: смонтирован за %lu мс\n",
         (unsigned long)(millis() - lfsMountT0));
  } else {
    logln("[q] LittleFS: раздел пуст/повреждён - одноразовый формат ~90 с, НЕ выключайте питание");
    display.setError("подготовка спула ~90 с");
    display.tick();                         // render NOW: line 2 carries it
    led.setMode(UiState::WIFI_CONNECTING); // blue blink = alive, working
    led.tick();
    uint32_t lfsFmtT0 = millis();
    bool ok = LittleFS.format();
    logf("[q] LittleFS: формат занял %lu мс, %s\n",
         (unsigned long)(millis() - lfsFmtT0),
         ok ? "готово" : "ОШИБКА формата");
    if (ok) {
      if (!LittleFS.begin(false, "/littlefs", 10, "storage"))
        logln("[q] LittleFS mount FAILED после форматирования\n");
    } else {
      logln("[q] LittleFS mount FAILED: check the partition label\n");
    }
    display.clearError();                   // back to the normal join story
  }
  fsTotal = LittleFS.totalBytes();       // real mounted size (2.4.8): the web
                                         // "Спул ... из N" hint and the boot
                                         // line state the ACTUAL partition,
                                         // not a compile-time guess - on this
                                         // 16 MB board the storage slice is
                                         // 0x7E0000 = 8064 КБ (app0+app1 take
                                         // 8 МБ of the 16), which read as a
                                         // mismatch against "16384" the user
                                         // expected; totalBytes() says the
                                         // same 8064 КБ but now as a checked
                                         // fact, printed once at boot.
  logf("[q] spool: %u КБ из %u КБ флэша\n",
       (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(fsTotal / 1024));
  // 2.6.10: the LED brightness level persisted by POST /led (see the
  // handler) - restore it now that LittleFS is mounted. One digit file;
  // anything unexpected falls back to the 2.6.7-equivalent level 3.
  {
    File f = LittleFS.open("/led.cfg", "r");
    if (f && f.available()) {
      int lv = f.read() - '0';
      if (lv >= 0 && lv <= 8) {
        led.setDim((uint8_t)lv);
        logf("[q] яркость RGB: уровень %u (из /led.cfg)\n", (unsigned)lv);
      }
    }
    f.close();
  }
  lpt.begin();
  // 2.5.3: the gate goes BEFORE the stages exist (the 2.5.2 call site ran
  // after begin() had already allocated them), then the stages that WERE
  // taken get pattern-tested: two stages aliasing one buffer, stuck bits
  // or a missing range fail HERE with slot/offset/want/got in the log,
  // not as a mystery crash later in WiFi code.
  queue.setRamSpoolAllowed(!ramSpoolDisabled);
  queue.begin();   // reboot policy: wipes any queued jobs (see PrintQueue)
  // 2.5.1: the tech header FIRST (user request: "в начале лога нужна вся
  // техническая информация"), right after the queue is up so the PSRAM
  // state is already known - version, chip, PSRAM, heap, spool mode.
  if (queue.ramSpoolActive()) {
    uint32_t t0 = millis();
    psramVerified = queue.selfTestRamSpool();
    psramTestMs = millis() - t0;
    if (psramVerified)
      logf("[psram] проверка пройдена: %u КБ за %lu мс\n",
           (unsigned)(queue.ramSpoolBytes() / 1024), (unsigned long)psramTestMs);
    else {
      ramSpoolDisabled = true;                // drop the spool: flash-direct now
      logf("[psram] этапы не удержали шаблон (%s) - ОЗУ-спул отключён, приём во флэш\n",
           queue.ramTestFail());
    }
  }
  logTechHeader();
  // 2.5.0 banner kept as its own [q] line (the header names the mode too,
  // but the [q] prefix groups it with the other queue lines; the slot
  // count now tells how many stages the PSRAM heap actually handed out).
  if (queue.ramSpoolActive())
    // 2.6.15: hybrid wording - the flash tail is part of the mode now.
    logf("[q] ОЗУ-спул: %u КБ x %d слота + перелив хвоста на флэш\n",
         (unsigned)(queue.ramSpoolBytes() / 1024), queue.ramSpoolSlots());
  else
    logln("[q] ОЗУ-спул: НЕТ (PSRAM не найден или отключён) - приём прямо во флэш");
  if (queue.purgedAtBoot() > 0)
    logf("[q] reboot policy: purged %d queued job(s) from flash\n",
                  queue.purgedAtBoot());
  bootLedger().mark(BOOT_STAGE_WIFI, millis());
  net.begin();                           // non-blocking join with stored credentials
  net.waitConnected(panelPump);
  display.setState(net.isAp() ? UiState::AP_MODE : UiState::CONNECTED);

  bootLedger().mark(BOOT_STAGE_SERVERS, millis());
  rawServer.begin();
  httpServer.begin();
  ippServer.begin();

  // mDNS: advertize _ipp._tcp (Android native discovery), _pdl-datastream (raw)
  // and _http._tcp (the web panel). ONE instance name for all services
  // (2.4.6, user decision): the box is ONE printer with several doors -
  // Android tells the entries apart by service TYPE (_ipp vs
  // _pdl-datastream), not by instance name, and both resolve to the same
  // LPT port either way. The 2.4.x per-service names ("(IPP)"/"(socket)")
  // needed a raw IDF API call (the Arduino wrapper sets one GLOBAL
  // instance name) and only ever existed to work around a one-off glitch
  // of two same-named entries on the user's phone - see config.h.
  if (MDNS.begin(NetService::hostName().c_str())) {
    MDNS.addService("ipp", "tcp", IPP_PORT);
    // 2.6.6 (field report 15): the _ipps._tcp ADVERTISEMENT IS REMOVED.
    // It was added in 2.6.4 to make hyperOS' "search available printers"
    // list show the box (AOSP browses _ipp AND _ipps, preferring ipps).
    // What it bought in the field: (a) phones that PREFER ipps open a TLS
    // connection to port 631 - our plain IPP listener answers nothing
    // sensible to a ClientHello, and the terminal log filled with binary
    // "request lines" (the иероглифы in the user's log 15 - the TLS
    // ClientHello bytes read as text); (b) the phone marks the ipps entry
    // unreachable after the failed handshake and the list entry flips
    // "недоступен"/"доступен" - the user watched ESPPrint-9d68 go stale
    // and another entry appear; (c) X8 Pro finds the printer via _ipp
    // + printer-uuid JUST FINE (2.6.5 proof: the phone listed and probed
    // it). One honest _ipp record, one name, one stable entry.
    String uuid    = String("964") + String((uint32_t)ESP.getEfuseMac(), HEX) + "-esp32s3";
    String uuidRaw = String("965") + String((uint32_t)ESP.getEfuseMac(), HEX) + "-esp32s3";
    // TXT records tuned for Android's printer validator (2.4.4): the
    // discovery flow (PrinterRegistry / LocalPrinterDiscovery in the
    // Android print service) resolves the service and then probes the
    // IPP endpoint; an entry missing the TXT keys it looks for is marked
    // unusable and DISAPPEARS from the "nearby printers" list moments
    // after first showing (field report: "мелькает и исчезает"). The
    // keys below are the set Android actually reads from an _ipp._tcp
    // advertisement (AIRPRINT-ish printer):
    //   rp / UUID              - identification
    //   adminurl               - a reachable web panel URL (validator checks
    //                            resolvability of the admin interface)
    //   pdl_datastream         - the RAW JetDirect port: lets Android fall
    //                            back to a plain 9100 stream for clients
    //                            without IPP transport
    //   ty / product / usb_MFG - vendor strings shown in the picker and used
    //                            to tell "real hardware" from random _ipp
    //                            services (a service without ty is often
    //                            treated as a non-printer by the validator)
    // note= was dropped (2.4.5): it duplicated ty with the same value, and
    // the two vendor-string TXTs confused some resolvers. Every service
    // carries its OWN UUID: with the _pdl-datastream entry UUID-less, Android
    // keyed it onto the same printer as the _ipp entry and hid one of the
    // two rows, re-showing it whenever the mDNS announce order changed -
    // the visible "мелькает и исчезает" (2.4.5 field report).
    // (uuid/uuidRaw live at the top of the MDNS block since 2.6.4 - the
    // _ipps entries above need them too)
    MDNS.addServiceTxt("ipp", "tcp", "rp", "lp");
    MDNS.addServiceTxt("ipp", "tcp", "UUID", uuid);
    MDNS.addServiceTxt("ipp", "tcp", "adminurl", "http://" + net.ip() + "/");
    MDNS.addServiceTxt("ipp", "tcp", "pdl_datastream", "application/vnd.hp-pcl");
    MDNS.addServiceTxt("ipp", "tcp", "ty", PRINTER_NAME);
    MDNS.addServiceTxt("ipp", "tcp", "product", "esp32s3-lpt");
    MDNS.addServiceTxt("ipp", "tcp", "usb_MFG", "ESP");
    MDNS.addService("pdl-datastream", "tcp", RAW_PORT);
    MDNS.addServiceTxt("pdl-datastream", "tcp", "UUID", uuidRaw);
    MDNS.addServiceTxt("pdl-datastream", "tcp", "ty", PRINTER_NAME);
    MDNS.addServiceTxt("pdl-datastream", "tcp", "product", "esp32s3-lpt");
    MDNS.addServiceTxt("pdl-datastream", "tcp", "usb_MFG", "ESP");
    MDNS.addService("http", "tcp", HTTP_PORT);
  }

  // 2.6.19: the decoder's output sinks are installed ONCE (begin() no
  // longer wipes them - see PwgToPcl.h): the batch sink is the engine's
  // real port path; the per-byte sink is the fallback. The engine object
  // reuses the queue, the decoder and the LptPort adapter below.
  pwg.begin(engineOut_, nullptr);
  pwg.setBatchOut(engineOutBatch_);
  lpt.onStatusChange = [](LptStatus s) {
    display.setPrinterStatus(s);
    // "ошибка принтера" (not a bare "ошибка"): in AP mode the user thought
    // the box itself / the WiFi was failing, while this is the LPT ERROR line.
    if (s == LptStatus::ERROR_STATE) display.setError("ошибка принтера");
    // 2.6.18 (field report 27): no clearError() on the other transitions.
    // The lines flap ONLINE<->BUSY many times a second while printing, and
    // every flap wiped a transient banner ("переполнение памяти", "нет
    // ответа LPT") the operator had not read yet. A banner now expires by
    // itself after OLED_ERROR_SHOW_MS; only the paper-out "wait for the
    // operator" flow keeps its own line-2 wording.
  };
  display.setPrinterStatus(lpt.status());   // pump the boot-time status in:
  // with no printer on the port the display must say "принтер не подключен"
  // right away - the callback only fires on a status CHANGE
  logln("boot ok: " + net.info());
  bootLedger().mark(BOOT_STAGE_LOOP, millis());   // setup() survived in full
}

void loop() {
  bool wasAp = net.isAp();
  net.tick();
  // 2.6.4: no MDNS.update() here - the ESP32 core's mdns runs on its own
  // IDF task (see the panelPump note); the _ipps advertisement is what
  // the phone's discovery needed.
  // 2.5.3 flight recorder heartbeat: keeps the uptime current so a crash
  // in the main loop is dated, and clears the crash count once this boot
  // has survived BOOT_LEDGER_STABLE_MS (see BootLedger.h).
  static uint32_t ledgerBeatAt = 0;
  if (millis() - ledgerBeatAt >= 1000) {
    ledgerBeatAt = millis();
    bootLedger().heartbeat(ledgerBeatAt);
  }
  lpt.poll();
  // queued-jobs digit (2.4.5): feed the spool depth to the OLED every
  // loop pass - "готов" with a digit in the corner now honestly says
  // "and there are N more jobs waiting". Cheap: an int copy, the digit
  // only redraws on the OLED_UPDATE_MS cadence.
  display.setQueuedJobs(queue.pendingCount());
  // 2.4.15 (user request): live progress on the OLED, mirroring the web
  // badge/row. PRINTING: "Печать NN%" (or fed bytes when the total is
  // unknown); RECEIVING: "Загрузка А из Б" when the transport announced
  // the size (IPP Content-Length), else "Загрузка А...". Cheap: two int
  // copies per pass, render() already runs on the OLED_UPDATE_MS cadence.
  // engineDoneBytes() is the one honest numerator (2.4.11: PWG input
  // position, latched at completion; raw jobs quote LPT bytes).
  display.setPrintProgress(engineDoneBytes(),
                           engineJobBytes ? engineJobBytes : 0UL);
  display.setRecvProgress(recvBytes, recvTotal);
  display.setPrinterProblem(lpt.status() == LptStatus::PAPER_OUT ||
                            lpt.status() == LptStatus::ERROR_STATE);
  display.tick();
  pollButton();                           // BOOT hold: force AP (works while joining too)
  syncLed();                              // LED mirrors the OLED state + printer attention
  led.tick();

  // self-heal made visible: when the supervised AP retry joined the router,
  // refresh the display state (IP line + "готов") instead of showing stale
  // AP info until the next print job
  if (wasAp != net.isAp())
    display.setState(net.isAp() ? UiState::AP_MODE : UiState::CONNECTED);

  // raw 9100 accept + pump
  // LAZY spool (2.4.0): Android/HyperOS "add printer" probes port 9100 by
  // opening a connection and closing it without sending a byte. The old
  // accept path opened a spool file and turned the OLED to "Загрузка
  // данных" for every such probe - four probes, four .tmp files, "purged 4
  // queued job(s)" after the reboot. Now the slot is only ATTACHED to the
  // queue when the first byte arrives; probe connections that close with
  // zero bytes leave no trace.
  WiFiClient nc = rawServer.accept();
  if (nc) {
    int slot = -1;
    for (int i = 0; i < MAX_RAW_CLIENTS; i++) if (!rawActive[i]) { slot = i; break; }
    if (slot < 0) {
      logln("[raw] connect refused: no slot free");
      nc.stop();      // all slots busy: refuse the connection
    } else {
      // 2.6.14 (field report 23, "откуда берется задание"): the accept
      // line names the SENDER'S address. The 2.6.13 field log showed
      // seven inbound JetDirect connections re-pushing the same ~2.2 MB
      // job every ~16 s with no client identity, and the user had no
      // way to answer "who is sending this" - the Windows queue was
      // empty and the port forward was already down.
      logf("[raw] connect accepted (JetDirect 9100) от %s\n",
           nc.remoteIP().toString().c_str());
      rawClients[slot] = nc; rawActive[slot] = true;
      rawSpooled[slot] = false;               // no spool file yet - see below
      rawDead[slot] = false;                  // fresh socket
      rawLastByte[slot] = millis();
      rawSniffLen[slot] = 0;                   // 2.6.8: fresh sniff window
    }
  }
  for (int i = 0; i < MAX_RAW_CLIENTS; i++) {
    if (!rawActive[i]) continue;
    // 2.4.10 THE fix. 2.4.6..2.4.9 all guarded this loop with
    // `if (!rawActive[i] || !rawClients[i]) continue;` - and WiFiClient's
    // operator bool() is the CACHED _connected flag, which the lwip event
    // layer flips to false the moment the peer sends its FIN. Android
    // (JetDirect semantics) does shutdown(WR) after the last byte and keeps
    // the socket half-open for the server's close; from that instant the
    // guard skipped EVERYTHING - the av>0 branch never ran, the
    // connected()-branch never ran, and (2.4.9) even the unconditional
    // reaper below it never ran, because it sat behind the same guard.
    // Field logs of BOTH releases show exactly that: "приём: байт=484"
    // repeating forever with not one finalize line. rawActive[] is OUR
    // bookkeeping and stays true; only the SOCKET's cached flag died.
    // So: remember the death instead of acting on the cached flag, and let
    // ONE reaper (below) own every way a slot ends.
    bool sockOk = rawClients[i];
    if (!sockOk && !rawDead[i]) rawDead[i] = true;    // FIN/failure observed
    int av = sockOk ? rawClients[i].available() : 0;
    // 2.4.11: stop DRAINING a socket whose spool writes already failed.
    // writeByte's WRITE_HEADROOM guard flips writerFailed[] once the FS is
    // at its limit; every further read() from the socket is bytes read and
    // thrown away - the 2.4.10 field log shows the box mopping up 1.3 MiB
    // into the void at full line speed while the job on disk is already
    // doomed, and the funnels that follow all the way to the littlefs
    // allocator crash. Kill the slot NOW: discard, log, close - the client
    // retries or reports the refusal like an adult instead of re-meeting
    // a rebooted box.
    if (av > 0 && rawSpooled[i] && (queue.writerFailed(i) || queue.ramRefused(i))) {
      queue.endJob(i, true);
      logf("[raw] slot %d: спул переполнен (задание %s не влезло) - соединение закрыто, задание отброшено\n",
                    i, fmtBytes((unsigned long)recvBytes).c_str());
      // 2.6.11 (field report 20, user request): the refusal lands on the
      // OLED too - until now the box went straight from "Загрузка данных"
      // to "готов" and the only trace of a dropped 5 MB job was a serial
      // line. The user asked to SEE "Переполнение памяти" so a document
      // can be re-sent in halves. setError's transient text shows until
      // the next state change, exactly long enough to read it.
      display.setError("переполнение памяти");
      rawClients[i].stop();
      rawActive[i] = false;
      rawDead[i] = false;
      if (engState == EngineState::RECEIVING) {
        engState = EngineState::IDLE;
        display.setState(uiFor(engState));
      }
      continue;
    }
    if (av > 0) {
      // No canStore() poll here (it walks the FS): a mid-receive fill is
      // caught exactly by PrintQueue's sticky write-failure flag - writeByte
      // returns 0 once the FS is full, endJob() then discards the truncated
      // job instead of finalizing a half page. The accept-time check below
      // covers the "already full" case.
      // 2.4.8 idle-reaper fix: rawLastByte is bumped ONLY on bytes that
      // read() actually returned. The 2.4.6..2.4.7 order bumped it on
      // available()>0 alone; a Windows box whose TCP stack reports readable
      // data that never materializes in read() (finished spool, socket held
      // open - JetDirect close semantics) re-bumped the timer every pass,
      // so the 30 s reaper below could NEVER fire: the field log showed
      // "[dbg] приём: байт=484" repeating for 5+ minutes, no FINALIZED
      // line, OLED stuck on "Загрузка данных". Now such a connection ages
      // out honestly: the reaper finalizes the stored job and closes.
      // 2.6.8 (field report 17, THE GARBAGE-PRINT incident): SNIFF GATE.
      // A raw connection's first bytes decide whether this is a print
      // stream at all, BEFORE the spool commits. My own port-forward
      // probes in the previous session put an HTTP request ("GET /
      // HTTP/1.1\r\nHost: kolobki...:9100") straight into the spool and
      // the printer typeset it onto real sheets; a "print to PDF" sender
      // puts "%PDF-1.x" there the same way. Both die HERE: no .tmp, no
      // queue entry, no paper. Real print streams (PCL/PJL start with
      // ESC @PJL..., PWG starts with "RaS") and anything else unknown
      // still pass through untouched - this stays a dumb print box.
      // The gate reads AT MOST 5 bytes (a method fits in 5, %PDF in 4):
      // a legal stream is held by one read; the sniffed prefix is then
      // written into the spool as the job's first bytes.
      if (!rawSpooled[i]) {
        // prepend any prefix parked by an earlier pass (slow drip), then
        // read up to the 5-byte window total
        uint8_t sbuf[5];
        int sl = rawSniffLen[i];
        if (sl > 5) sl = 5;               // paranoia: bound the park index
        memcpy(sbuf, rawSniffBuf[i], sl);
        while (sl < 5 && rawClients[i].available() > 0) {
          int m = rawClients[i].read(sbuf + sl, 5 - sl);
          if (m <= 0) break;
          rawLastByte[i] = millis();          // real bytes: re-arm the reaper
          sl += m;
        }
        if (sl > 0) recvBytes = (uint32_t)sl;  // progress while sniffing
        if (sl >= 4 && !memcmp(sbuf, "%PDF", 4)) {
          logln("[raw] PDF-поток отклонён (нет декодера PDF: через IPP телефон рендерит сам, для 9100 нужен PCL-драйвер) - соединение закрыто, ничего не напечатано");
          rawClients[i].stop();
          rawActive[i] = false;
          rawDead[i] = false;
          continue;
        }
        if ((sl >= 5 && (!memcmp(sbuf, "GET /", 5) || !memcmp(sbuf, "POST ", 5) ||
                        !memcmp(sbuf, "HEAD ", 5) || !memcmp(sbuf, "OPTIO", 5) ||
                        !memcmp(sbuf, "PUT /", 5) || !memcmp(sbuf, "DELET", 5) ||
                        !memcmp(sbuf, "CONNE", 5) || !memcmp(sbuf, "TRACE", 5))) ||
            (sl == 4 && !memcmp(sbuf, "GET ", 4))) {
          logln("[raw] HTTP-запрос отклонён (порт 9100 - только печать) - соединение закрыто, ничего не напечатано");
          rawClients[i].stop();
          rawActive[i] = false;
          rawDead[i] = false;
          continue;
        }
        if (sl < 5) {
          // fewer than 5 bytes so far (slow drip / probe fragment): keep
          // the slot, remember the prefix, retry next loop pass. The
          // reaper below still bounds the total wait at 30 s.
          memcpy(rawSniffBuf[i], sbuf, sl);
          rawSniffLen[i] = (uint8_t)sl;
          continue;
        }
        // 2.6.22 (field reports 30-31): PWG magic on 9100 too. A phone
        // or a "print to file" sender may drop a PWG raster on the raw
        // port; the engine would passthrough it into the printer as if
        // it were PCL (blank sheets, the raster never draws a dot). The
        // first 4 bytes "RaS2" decide the job's flavour HERE, at the same
        // gate that already knows the stream's identity - markFormat
        // before the first spool write below.
        bool sniffPwg = (sl >= 4 && !memcmp(sbuf, "RaS2", 4));
        // 5 bytes that are NOT HTTP/PDF: a real print stream. Commit the
        // slot and write the prefix as the job's first bytes.
        // 2.6.12 (field report 21): the ghost-job guard. Both crash boots
        // woke to "purged 2 queued job(s)" and a spool at 5864/8064 KiB -
        // crashed transfers leave their .ok/.tmp remnants, and the NEXT
        // job's spill then works against a half-full flash the operator
        // cannot see from outside (q=0 at accept time lies: those files
        // are there). Before accepting a NEW raw job, sweep the queue of
        // stale leftovers: no printer activity + old files = junk from
        // a previous crashed attempt. The engine is idle here (RECEIVING
        // only transitions from IDLE), so a sweep cannot kill a live job.
        if (queue.pendingCount() > 0 && engState == EngineState::IDLE &&
            !queue.hasData()) {
          logf("[q] очистка: %d зависшее задание(й) с прошлого раза удалено(ы) перед приёмом\n",
               queue.pendingCount());
          queue.purgeQueue();
        }
        if (!queue.canStore() || !queue.startJob(i)) {
          logln("[raw] first byte refused: flash full - dropping connection");
          rawClients[i].stop();
          rawActive[i] = false;
          continue;
        }
        rawSpooled[i] = true;
        rawAnnounced[i] = 0;    // fresh announce bookkeeping for THIS job
        recvBytes = 0;               // fresh progress counter for THIS job (2.4.7)
        recvTotal = 0;               // 2.4.15: raw 9100 announces no size
        queue.markFormat(i, sniffPwg);  // 2.6.22: RaS2 magic -> PWG decode
        if (sniffPwg)
          logln("[raw] PWG-магия RaS2 на порту 9100 - конвертирую как image/pwg-raster");
        queue.write(i, sbuf, 5);      // the sniffed prefix is job data
        recvBytes = 5;
        // RECEIVING only from IDLE. Overwriting PRINTING here would pause the
        // in-flight job, and the later IDLE->PRINTING transition restarts the
        // PWG decoder on a mid-file reader -> "bad sync" -> job dropped.
        // Receiving while printing is fine: spool and print run in parallel.
        if (engState == EngineState::IDLE) {
          engState = EngineState::RECEIVING;
          display.setState(UiState::RECEIVING);
        }
      }
      // 2.6.12 (field report 21): 512 -> 2048 B chunks. The crash backtrace
      // (both field panics) passes through the per-chunk write machinery
      // ~11 000 times a minute at 512 B; 4x fewer passes through every
      // layer of the path. Also halves the loop's per-byte overhead during
      // the spill phase, which is the actual receive-rate limiter.
      // 2.6.16: static - the raw JetDirect path is also loop()-deep;
      // same canary math as the IPP window above.
      static uint8_t buf[2048];
      // 2.6.21: drain up to 64 KiB per loop pass in 2 KiB reads. One
      // read per pass bounded the drain to (2048 / loop-period) B/s: any
      // loop() slowdown (panel render, heap pulse, engine feed) backed
      // the lwIP RX window up, the sender stalled, and a Windows
      // JetDirect sender that stalls long enough goes silent WITHOUT
      // closing - our 30 s reaper then finalizes a partial job (field
      // report 29: a whole job stopped at exactly 262144 B and printed
      // garbage). Draining the socket dry keeps the window open even on
      // a slow loop pass; the bound keeps one client from monopolizing
      // a pass (the other slots and the LPT poll still run).
      size_t drainedThisPass = 0;
      int n = 0;
      while (drainedThisPass < 64UL * 1024UL &&
             (n = rawClients[i].read(buf, min(av, (int)sizeof(buf)))) > 0) {
        av -= n;  // the bytes we just took leave the available count
        drainedThisPass += (size_t)n;
        rawLastByte[i] = millis();         // a REAL byte: re-arm the reaper
        recvBytes += (uint32_t)n;    // badge/[dbg] progress while receiving
        // 2.4.12: ONE chunked write per read() - the 2.4.11 loop fed the
        // socket bytes to writeByte() one at a time, and each call ran the
        // WRITE_HEADROOM guard, which walks the whole filesystem
        // (lfs_fs_size over flash). 512 guard runs per 512-byte chunk =
        // ~150x slower than 2.4.10 (field log: the receive pulse grew by
        // exactly 512 B per 2 s; a Windows "Загрузка данных" sat on
        // "ошибки печати" retries until a 67 KiB job finally limped
        // through). queue.write() checks the guard ONCE for the whole
        // chunk; its short-write path (w < len) still latches
        // writerFailed_ for endJob() to discard the truncated job.
        queue.write(i, buf, (size_t)n);
        // 2.5.1: the RAW path must honour the spool refusal exactly like
        // the IPP path. 2.6.13 note: the overflow tail lives in PSRAM, so
        // this fires only when the PSRAM tail cannot grow any further -
        // the wording says the RAM ceiling, not flash.
        if (queue.ramRefused(i)) {
          queue.endJob(i, true);
          logln("[raw] задание больше ОЗУ-спула (стейдж 1792 КБ + PSRAM-хвост) - соединение закрыто, задание отброшено");
          // 2.6.11: same OLED verdict as the flash refusal - the operator
          // sees WHY the job vanished and can split the document.
          display.setError("переполнение памяти");
          rawClients[i].stop();
          rawActive[i] = false;
          rawDead[i] = false;
          if (engState == EngineState::RECEIVING) {
            engState = EngineState::IDLE;
            display.setState(uiFor(engState));
          }
          break;   // 2.6.21: inside the drain while - skip to the next slot
        }
        // 2.4.9: a raw job arriving byte-by-byte left NO trace until the
        // finalize line (the [dbg] приём pulse is 2 s-cadenced). Announce
        // the first byte and then each step - the log now tells the same
        // story IPP's "[ipp] Print-Job: N B stored" does.
        // 2.6.20 (field log, the 12-page PDF): the 2.4.9 step was 16 KiB
        // - an 11.5 MB spool over a healthy LAN printed ~470 lines in one
        // transfer, evicting EVERYTHING else from the 8 KB log ring (the
        // boot banner and the spill verdict were gone before the crash
        // we needed them for). The step is 512 KiB now: a healthy LAN
        // print leaves ~20 lines, a drip still shows movement every
        // announce, and the [dbg] 2 s pulse keeps the fine cadence.
        // 2.6.21: announce the FIRST 2 KiB too, then every 512 KiB. The
        // 2.6.20 field log had ZERO "приято" lines for a whole 256 KiB
        // receive (nothing crossed the 512 KiB step) - the log could not
        // prove the job was even flowing. First announce at 2 KiB keeps
        // that proof cheap (one line per job), the 512 KiB step keeps the
        // 11.5 MB spam bound of 2.6.20 (~20 lines per transfer).
        if (recvBytes - rawAnnounced[i] >= 512UL * 1024UL ||
            (rawAnnounced[i] < 2048 && recvBytes >= 2048)) {
          logf("[raw] slot %d: приято %s\n", i,
                        fmtBytes((unsigned long)recvBytes).c_str());
          rawAnnounced[i] = recvBytes;
        }
      }   // (while-drain loop: 2.6.21; body above ends per-chunk bookkeeping)
      // n <= 0 with available()>0: nothing actually arrived - see the
      // 2.4.8 comment above; rawLastByte stays stale so the reaper below
      // can fire and finalize/close a wordless-but-connected Windows peer.
    }
    // ---- ONE reaper for every way a raw slot ends (2.4.10) ----
    // Before 2.4.10 there were two finalize sites - a "!connected() branch"
    // and an idle-timeout branch - and BOTH were unreachable for an
    // Android/Windows JetDirect peer: the peer half-closes (shutdown(WR),
    // FIN) after the last byte, the lwip event layer flips WiFiClient's
    // CACHED _connected to false, and the `if (!rawClients[i]) continue`
    // guard above skipped the whole body: no finalize, no close, no idle
    // check - the slot just leaked with the job spooled, the badge stuck
    // on "ПРИЁМ ДАННЫХ" and Android's "Загрузка данных" forever (field logs
    // 2.4.6..2.4.9, "приём: байт=484" repeating for minutes).
    // Now the guard only RECORDS the death (rawDead[i]); the slot stays in
    // rawActive[] and THIS block ends it, in one of two honest ways:
    //   * peer gone (rawDead) or silent past RAW_IDLE_TIMEOUT_MS with the
    //     socket still cached-alive: the transfer is OVER. Windows/CUPS
    //     keep the 9100 socket open waiting for the SERVER to close first
    //     (JetDirect close semantics), so the data on disk is complete:
    //     FINALIZE (endJob(cancel=false)) - cancelling here killed every
    //     Windows print in 2.4.5.
    //   * nothing ever spooled: a probe/ghost connection - drop silently.
    // The finalized count goes into the line: the byte size was only
    // guessable from the flash row before 2.4.9.
    bool peerGone = rawDead[i] ||
                    (rawClients[i] ? !rawClients[i].connected() : true);
    bool timedOut = millis() - rawLastByte[i] > RAW_IDLE_TIMEOUT_MS;
    if (peerGone || timedOut) {
      if (rawSpooled[i]) {
        bool stored = queue.endJob(i, false);
        // 2.6.10 (field report 19): recvBytes was zeroed BEFORE the log
        // line quoted it, so every finalize read "(0 Б)" no matter how
        // many bytes the job actually carried (field log: "job FINALIZED
        // (0 Б)" right before the engine ground the same job's 2.7 MB).
        // Snapshot the count first, then reset.
        unsigned long jobBytes = recvBytes;
        recvTotal = 0;                // 2.4.15: promise consumed, line goes quiet
        recvBytes = 0;                // 2.5.1: numerator too (see the IPP finalize)
        logf("[raw] slot %d: %s - job %s (%s)\n", i,
                      peerGone ? "peer gone (FIN/half-closed, JetDirect)"
                                : "idle timeout",
                      stored ? "FINALIZED (queued for printing)"
                             : "discarded (empty/failed writes)",
                      fmtBytes(jobBytes).c_str());
      } else {
        logf("[raw] slot %d: %s, no data - dropping connection\n", i,
                      peerGone ? "peer gone" : "idle timeout");
      }
      rawClients[i].stop();
      rawActive[i] = false;
      rawDead[i] = false;
      // leave RECEIVING only (never clobber PRINTING - decoder-restart bug,
      // see the first-byte comment above)
      if (engState == EngineState::RECEIVING) {
        engState = EngineState::IDLE;
        display.setState(uiFor(engState));
      }
    }
  }

  // a Create-Job whose Send-Document never came (client died between the
  // two calls) holds a spool slot + a .tmp file forever. Bound it: half a
  // minute without the pairing request finalizes what arrived (usually
  // nothing) and frees the slot.
  if (ippOpenSlot >= 0 && millis() - ippOpenSince > 30000) {
    logln("[ipp] Create-Job pairing timed out - dropping half-open spool");
    queue.endJob(ippOpenSlot, true);
    // 2.6.25: the job was accepted (Create-Job said pending) but never got
    // its document - it must not stay "pending" forever in the registry
    queue.markJobState(ippOpenJobId, 7);
    rawActive[ippOpenSlot] = false;
    ippOpenSlot = -1; ippOpenJobId = 0;
    if (engState == EngineState::RECEIVING) {
      engState = EngineState::IDLE;
      display.setState(uiFor(engState));
    }
  }

  // HTTP + IPP accept
  if (WiFiClient hc = httpServer.accept()) handleHttp(hc);
  if (WiFiClient ic = ippServer.accept()) handleIpp(ic);

  processQueue();

  // status LED heartbeat + debug
  static uint32_t lastDbg = 0;
  static uint32_t lastDbgPrint = 0;
  if (engState == EngineState::PRINTING) {
    // progress line while printing (2.4.4): the 10 s [dbg] cadence is far
    // too slow to see a print move; a 2 s cadence with the byte counter
    // answers "is it printing or hung?" at a glance
    if (millis() - lastDbgPrint > 2000) {
      lastDbgPrint = millis();
      // 2.4.9: "A из Б (N%)" in the serial pulse too - a bare byte count
      // answers neither "how much is left" nor "how long"; the denominator
      // is the job file's size (engineJobBytes).
      // 2.4.10: for PWG jobs the numerator is the INPUT position
      // (pwg.inputFed()) - the OUTPUT count inflates ~6x over the
      // compressed raster and read as "350% and slow" in the field, while
      // the conversion was in fact at 350/6 = 58% of the input. Raw
      // pass-through jobs keep quoting LPT bytes (printBytes).
      // 2.4.11: engineDoneBytes() latches the INPUT value after completion
      // too - the pulse used to flip to the OUTPUT count on the last line
      // ("1.0 МБ из 304 КБ (356%)" in the field log).
      unsigned long done = engineDoneBytes();
      // 2.6.24 (field report 31, "long pauses between sheets"): the LPT
      // state rides on the pulse. A counter that stands still while the
      // port says "занят" is the printer's own page cycle (it is not
      // taking bytes); one that stands still while the port says "готов"
      // would be the box not feeding - the two cases were indistinguishable
      // in every log so far. status() only returns the debounced value
      // poll() refreshed this loop, so the line costs nothing.
      logf("[dbg] печать: %s из %s (%u%%) | q=%d | heap=%u | ОЗУ=%s | lpt=%s\n",
                    fmtBytes(done).c_str(),
                    engineJobBytes ? fmtBytes((unsigned long)engineJobBytes).c_str() : "?",
                    engineJobBytes ? (unsigned)(done * 100UL / engineJobBytes) : 0U,
                    queue.pendingCount(), (unsigned)ESP.getFreeHeap(),
                    queue.ramSpoolActive() ? "спул" : "нет",
                    lptStatusName(lpt.status()));
    }
  } else if (engState == EngineState::RECEIVING) {
    // 2 s receive pulse too (2.4.7): a Windows socket print drips over
    // minutes; "q=0, badge 0 байт" with no serial motion read exactly
    // like a dead box. 2.4.8: the flash number is the spool PAYLOAD
    // (payloadBytes, freshly summed from the open writer), not whole-
    // partition littlefs block usage - the 2.4.7 line printed the 16 KiB
    // filesystem floor ("флэш=16384 Б") for a job whose real payload was
    // 484 Б, numbers the user could not map to anything.
    if (millis() - lastDbgPrint > 2000) {
      lastDbgPrint = millis();
      logf("[dbg] приём: байт=%lu | спул=%u Б | q=%d | heap=%u | ОЗУ-спул=%s\n",
                    (unsigned long)recvBytes,
                    (unsigned)queue.payloadBytes(), queue.pendingCount(),
                    (unsigned)ESP.getFreeHeap(),
                    queue.ramSpoolActive() ? "да" : "НЕТ");
      // 2.6.21 (field report 29): the receive FROZE at 262144 B for 28 s
      // with no line saying so - the reaper fired blind. Name a stall the
      // moment it exists: no growth between two pulses while any raw slot
      // is still active and its socket reports bytes/connected. The next
      // field log answers the open question - sender stopped sending, or
      // server stopped reading - with data instead of silence.
      static unsigned long stallPrev = 0;
      static uint8_t stallSaid = 0;
      if (recvBytes == stallPrev && recvBytes > 0) {
        if (!stallSaid) {
          for (int s = 0; s < MAX_RAW_CLIENTS; s++) {
            if (rawActive[s] && rawSpooled[s]) {
              int avx = rawClients[s] ? rawClients[s].available() : -1;
              logf("[dbg] приём стоит: байт=%lu, сокет %d available=%d, connected=%d\n",
                   (unsigned long)recvBytes, s, avx,
                   rawClients[s] ? (int)rawClients[s].connected() : 0);
              break;
            }
          }
          stallSaid = 1;
        }
      } else {
        stallPrev = recvBytes;
        stallSaid = 0;
      }
    }
  } else {
    if (millis() - lastDbg > 10000) {
      lastDbg = millis();
      logf("[dbg] %s | lpt=%s | q=%d | heap=%u\n",
                    net.info().c_str(), lptStatusName(lpt.status()), queue.pendingCount(),
                    (unsigned)ESP.getFreeHeap());
    }
  }
  // 2.4.8: delay(1) only when IDLE. In PRINTING/RECEIVING every loop pass
  // used to pay a full 1 ms tick - that capped a raw-socket read at ~1
  // read/ms and taxed every engine byte slice; the WiFi task already gets
  // its airtime from the stack's own yields, so the tick buys nothing
  // while busy. Data moves meaningfully faster without it.
  if (engState == EngineState::IDLE) delay(1);
}
