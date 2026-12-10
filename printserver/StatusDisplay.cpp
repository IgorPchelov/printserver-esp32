/*
 * StatusDisplay.cpp - see StatusDisplay.h
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#include "StatusDisplay.h"
#include "ParallelPort.h"
#include "NetService.h"      // joiningSsid(), isForcedAp(): wifi state the OLED shows
#include "WebPages.h"        // fmtBytes(): the same Б/КБ/МБ units as the web panel
#include "Wire.h"           // 2.5.4: the I2C probe that diagnoses a dead panel

// Triangle-wave scroll offset for a line wider than the 128 px viewport.
// One period = 2*span half-steps: sweep left to -span (= -(w-128) minus a
// 16 px dwell margin that shows the line's END clearly before reversing),
// then sweep back to 0. The old formula folded the second half of the
// period at shift>16, so long lines drifted 16 px left, JUMPED to the far
// end and crawled back - the left sweep never happened; the uint8_t frame
// counter additionally wrapped before wide lines completed one cycle.
int16_t StatusDisplay::scrollShift(uint16_t w, uint32_t frame) {
  if (w <= 128) return 0;
  const uint32_t span = (uint32_t)w - 128 + 16;
  uint32_t t = (frame / 2) % (2 * span);
  int16_t shift = (t < span) ? (int16_t)t : (int16_t)(2 * span - t);
  return -shift;
}

// 2.4.15: pure wording helper for line 2 - see the header. Kept next to
// scrollShift (same host-test discipline): the exact strings users quote
// ("Печать 13%", "Загрузка 1.2 из 3 МБ") are pinned by test_scroll.cpp,
// so a rewording that survives a test run is a deliberate decision, not
// an accident of refactoring.
String StatusDisplay::progressText(bool printing, unsigned long done, unsigned long total) {
  if (!printing) {
    return total ? "Загрузка " + fmtBytes(done) + " из " + fmtBytes(total)
                 : "Загрузка " + fmtBytes(done) + "...";
  }
  if (!total) return "Печать " + fmtBytes(done);
  unsigned pct = (unsigned)((done * 100UL) / total);
  if (pct > 999) pct = 999;                       // PWG->PCL inflation cap
  char buf[24];
  snprintf(buf, sizeof(buf), "Печать %u%%", pct);
  return String(buf);
}

// 2.5.4 (field report 7, "экран не работает"): probe the bus BEFORE the
// u8g2 object exists. One begin/endTransmission pair at OLED_ADDR: an ACK
// (0) means a device (hopefully our SSD1306) is on pins SDA/SCL; anything
// else names the usual wiring suspects in oledStatus. u8g2's own begin()
// would swallow the failure silently - every later render() just draws into
// the void and the user sees a dark panel with no hint whether the display,
// the wiring or the code is at fault. The verdict feeds the /log tech
// header and the web panel row, so the FIRST log after boot answers
// "where is my screen". Return codes per the core's Wire.cpp: 0 = ACK,
// 2 = NACK (ESP_FAIL), 5 = timeout.
bool StatusDisplay::probeI2c() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.setTimeOut(50);                   // ms; explicit, the core default is the same
  Wire.beginTransmission(OLED_ADDR);
  uint8_t err = Wire.endTransmission();
  switch (err) {
    case 0:  oledOk = true;  oledStatus = "найден по адресу 0x3C"; return true;
    case 2:  oledOk = false; oledStatus = "нет ACK по 0x3C - проверь питание дисплея и пины 8(SDA)/9(SCL)"; return false;
    case 5:  oledOk = false; oledStatus = "шина не отвечает (таймаут) - проверь провода 8(SDA)/9(SCL)"; return false;
    default: oledOk = false; oledStatus = "ошибка шины I2C - проверь провода 8(SDA)/9(SCL) и подтяжки"; return false;
  }
}

void StatusDisplay::begin() {
  probeI2c();
  // 2.5.5 (field report 8, "экран не горит" на 2.5.4 при "найден по адресу
  // 0x3C"): сам ДИАГНОЗ 2.5.4 был верный - панель действительно ACKала на
  // 0x3C, - но конструктор u8g2 получал пины в НЕПРАВИЛЬНЫХ РОЛЯХ.
  // Сигнатура vendored U8g2 2.35.30 (U8g2lib.h:5853):
  //   U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C(rotation, reset, clock, data)
  // а вызов был  (R0, PIN_OLED_SCL=9, PIN_OLED_SDA=8, NONE):
  //   reset = 9 (провод SCL!), clock = 8, data = NONE.
  // Два следствия. (1) u8x8_gpio_and_delay_arduino в GPIO_INIT ставит
  // pinMode(9, OUTPUT) и делает reset-импульс 1/0/1 - GPIO9 это наш SCL.
  // (2) в u8x8_byte_arduino_hw_i2c BYTE_INIT условие
  // "data != U8X8_PIN_NONE" ложно, поэтому Wire.begin() вызывается БЕЗ
  // пинов - шина уезжает на дефолты варианта платы (esp32_s3r8n16:
  // SDA=17/SCL=18, а это PIN_LPT_SELECT/PIN_LPT_ERROR из config.h:459).
  // Рендер уходил на несуществующую шину, каждая endTransmission ждала
  // таймаут, экран оставался чёрным, а бут полз. Правильный порядок
  // (reset=NONE, clock=SCL, data=SDA) заставляет u8g2 самому вызвать
  // Wire.begin(SDA, SCL) в BYTE_INIT. Probe уже поднял Wire.begin(8,9) -
  // Wire.end() перед конструктором гарантирует чистый BYTE_INIT с нашими
  // пинами (повторный begin на живой шине в ранних ядрах давал бы лишь
  // log_w 'Bus already started').
  Wire.end();
  u8g2 = new U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, PIN_OLED_SCL, PIN_OLED_SDA);
  u8g2->setI2CAddress(OLED_ADDR << 1);
  u8g2->begin();
  u8g2->setFontMode(1);
  u8g2->setFontDirection(0);
  u8g2->setContrast(128);
  render();
}

void StatusDisplay::setState(UiState s) {
  if (state != s) { state = s; dirty = true; }
}

void StatusDisplay::setError(const String& e) {
  if (errorText != e) { errorText = e; dirty = true; }
  errorUntil = millis() + OLED_ERROR_SHOW_MS;   // auto-expires, see tick()
}

void StatusDisplay::clearError() {
  if (errorText.length()) { errorText = ""; dirty = true; }
}

// 2.6.18 (field report 27, "экран стал менее подробным"): which of the
// line-2 WORDINGS a status renders as. ONLINE and BUSY are the printer's
// normal handshake - the status lines flap many times a second while it
// prints, and until 2.6.18 every ONLINE<->BUSY flip set `dirty`, and dirty
// bypasses the OLED_UPDATE_MS throttle: one full 512-byte I2C frame
// (12-46 ms of blocked loop()) per handshake. The 2.4.15 progress lines
// ("Печать NN%") were then forced through the same storm, and the panel
// visibly lost its idle sharpness. Only a change of the rendered CLASS
// redraws now: paper-out/error (operator must act), offline/unknown (no
// printer), or the normal online/busy/ready frame.
static uint8_t statusClass(LptStatus s) {
  if (s == LptStatus::PAPER_OUT || s == LptStatus::ERROR_STATE) return 1;  // operator must act
  if (s == LptStatus::OFFLINE || s == LptStatus::UNKNOWN) return 2;        // no printer
  return 0;                                                                // online / busy
}

// 2.6.18: an unchanged frame is re-sent at most this often (a glitched
// panel may otherwise stay garbled until the next real change; a forced
// refresh proves it is alive). Between forced refreshes the I2C bus stays
// free for the loop().
#define OLED_FORCED_REFRESH_MS 2000

void StatusDisplay::setPrinterStatus(LptStatus s) {
  // 2.6.19 (fix of the 2.6.18 attempt): compare by RENDERED CLASS only.
  // The 2.6.18 filter never worked - it also compared the raw enum
  // (`|| printerStatus != s`), so every ONLINE<->BUSY flap still set
  // dirty and the throttle was bypassed exactly as before. printerStatus
  // itself is updated silently inside one class: render() picks the
  // wording (ONLINE/BUSY both render the working frame), and the
  // next-drawn frame reflects it without a redraw STORM.
  uint8_t cls = statusClass(s);
  printerStatus = s;                          // always honest for render()
  if (cls != lastStatusClass_) {
    lastStatusClass_ = cls;
    dirty = true;                             // the visible class changed
  }
}

void StatusDisplay::tick() {
  if (!u8g2) return;
  uint32_t now = millis();
  // transient error banner auto-expires so the network line (line 1) is
  // never held hostage by a one-shot failure message
  if (errorText.length() && (int32_t)(now - errorUntil) >= 0) {
    errorText = ""; dirty = true;
  }
  if (now - lastDraw < OLED_UPDATE_MS && !dirty) return;
  lastDraw = now;
  animFrame++;
  dirty = false;
  u8g2->setPowerSave(0);
  render();
}

void StatusDisplay::render() {
  if (!u8g2) return;
  u8g2->clearBuffer();
  // 2.6.18: scratch for the frame key the caller (tick) records after
  // sendBuffer - see the tail of this function.
  int16_t x = 0, x2 = 0;

  // Display concept (user): line 1 = connectivity - firmware name at boot,
  // station IP once joined, AP IP while in setup mode; line 2 = what is
  // going on / printer state. Line 1 never shows job or printer states.
  String line1;
  bool busyAnim = false;
  LptStatus effective = printerStatus;

  // current connectivity address: AP IP in AP mode (even if the STA side
  // briefly associates during a retry - the user is on our AP), otherwise
  // the station IP; a job can also legitimately arrive from a client on
  // our own AP, so the working states reuse the same choice
  String addr;
  if (state == UiState::AP_MODE) {
    addr = "AP " + WiFi.softAPIP().toString();
  } else if (WiFi.status() == WL_CONNECTED) {
    addr = "IP " + WiFi.localIP().toString();
  } else {
    String ap = WiFi.softAPIP().toString();
    addr = (ap != "0.0.0.0") ? "AP " + ap : "IP " + WiFi.localIP().toString();
  }

  switch (state) {
    case UiState::BOOT:            line1 = FIRMWARE_NAME; break;
    case UiState::WIFI_CONNECTING: line1 = FIRMWARE_NAME; break;
    case UiState::AP_MODE:         line1 = addr; break;                               // b)
    case UiState::CONNECTED:       line1 = addr; break;                               // c)
    case UiState::RECEIVING:       line1 = addr; busyAnim = true; break;              // d)
    case UiState::PRINTING:        line1 = addr; busyAnim = true; break;              // e)
  }

  // --- line 1: 12px font, up to ~21 latin / ~10 cyrillic chars -------
  u8g2->setFont(u8g2_font_6x12_t_cyrillic);
  uint16_t w = u8g2->getUTF8Width(line1.c_str());
  x = scrollShift(w, animFrame);
  u8g2->drawUTF8(x, 12, line1.c_str());

  // --- line 2: same 12px font as line 1, one status line (user concept) --
  String line2;
  if (errorText.length()) {                        // g) transient errors first
    line2 = errorText;
  } else if (state == UiState::WIFI_CONNECTING || state == UiState::BOOT) {
    // "Подкл. к ХХХ" (user request): the SSID we are trying to join, straight
    // from the STA configuration (WiFi.SSID() stays empty until the link is
    // actually up, so it cannot be used here). Known SSID -> "Подкл. к
    // HomeWiFi..."; unknown/empty (blank first-boot config) -> the generic
    // "Подключение к WiFi...".
    String ssid = NetService::joiningSsid();
    line2 = ssid.length() ? "Подкл. к " + ssid + "..." : "Подключение к WiFi...";
                                        // a) join can take up to 20 s
  } else if (state == UiState::AP_MODE) {
    line2 = NetService::isForcedAp() ? "настройка" : "сеть не найдена";   // why we are in AP mode
  } else if (state == UiState::RECEIVING) {
    // 2.4.15 (user request): the OLED shows what the web badge has shown
    // since 2.4.7 - a bare "Загрузка данных" read as "nothing happens"
    // while a multi-MB job dripped in for minutes. Wording lives in
    // progressText() (host-pinned); values are pushed by loop().
    line2 = progressText(false, recvDone, recvTotal);                  // d)
  } else if (state == UiState::PRINTING) {
    // 2.4.15 (user request): "Печать 13%" mirrors the web row. The
    // per-printer status texts (paper out / error / offline) WIN over the
    // fraction - the operator needs the reason, not the progress, when
    // they must intervene. (OFFLINE = paused, waiting for the printer.)
    if (printerProblem || effective == LptStatus::PAPER_OUT ||
        effective == LptStatus::ERROR_STATE || effective == LptStatus::OFFLINE) {
      line2 = String(lptStatusName(effective));    // operator must act   // e)
    } else {
      line2 = progressText(true, printDone, printTotal);
    }
  } else if (effective == LptStatus::PAPER_OUT || effective == LptStatus::ERROR_STATE) {
    line2 = lptStatusName(effective);              // f) "нет бумаги" / "ошибка принтера"
  } else if (effective == LptStatus::OFFLINE || effective == LptStatus::UNKNOWN) {
    line2 = "принтер не подключен";                // unwired / SELECT low
  } else {
    line2 = "готов";                               // connected + printer online
  }
  if (line2.length()) {
    u8g2->setFont(u8g2_font_6x12_t_cyrillic);          // same as line 1
    uint16_t w2 = u8g2->getUTF8Width(line2.c_str());
    x2 = scrollShift(w2, animFrame);           // ping-pong, same as line 1
    u8g2->drawUTF8(x2, 27, line2.c_str());             // baseline 27 keeps 12px glyphs inside 32px
  }

  // --- activity icon (top-right): a 10x10 "printer working" badge (2.4.4) --
  // The 2.4.3 6x6 two-pixel stick was unreadable on the display ("что-то
  // мелькает, не разглядеть" - field report). New glyph: the universal
  // "printer" pictogram (body + paper sheet) with the sheet ANIMATING -
  // the paper grows out of the printer on frame 1..3, one row at a time.
  // 4 frames make a visible loop at OLED_UPDATE_MS cadence; the drawing
  // is plain drawLine/drawBox, no font needed, fits the 128x64 corner.
  if (busyAnim) {
    // printer body: 10x5 box, top-left at (117, 1)
    u8g2->drawFrame(117, 1, 10, 5);
    // output slot: a 6-wide lip under the body
    u8g2->drawHLine(119, 6, 6);
    // paper sheet: grows downward frame by frame (rows 7..9 = 3 steps)
    // frame & 3: 0 -> empty (printer still chewing), 1..3 -> 1..3 rows
    uint8_t rows = (animFrame >> 2) & 3;      // slow: 4 ticks per frame
    if (rows) {
      u8g2->drawFrame(120, 7, 5, rows + 1);   // sheet outline, growing
      u8g2->drawHLine(121, 7 + rows, 3);      // last line "ink" on the page
    }
  }

  // --- queued-jobs digit (top-right, 2.4.5): jobs waiting in the spool ---
  // User request: the box shows "готов" while a job still sits queued (e.g.
  // waiting behind the current print, or parked when LPT went offline) and
  // nothing on screen said so. Digit + small "queue" glyph in the top-right
  // corner; hidden when the queue is empty. Coexists with the busy icon:
  // the digit goes to the very corner (x>=112) and the busy printer badge
  // below-left of it; on this 128x32 panel only one of them fits, so while
  // PRINTING/RECEIVING the busy badge wins (a printing engine implies the
  // queue state anyway) and the digit shows in every OTHER state.
  if (queuedJobs > 0 && !busyAnim) {
    // digit, 12px font, right-aligned against the 128 px edge
    char qn[4];
    snprintf(qn, sizeof(qn), "%d", queuedJobs > 99 ? 99 : queuedJobs);
    uint16_t qw = u8g2->getUTF8Width(qn);
    u8g2->setFont(u8g2_font_6x12_t_cyrillic);
    u8g2->drawUTF8(128 - 1 - qw, 12, qn);
    // tiny inbox glyph left of the digit: a 5x5 tray with the stack count
    u8g2->drawHLine(128 - 1 - qw - 7, 9, 5);      // tray floor
    u8g2->drawVLine(128 - 1 - qw - 7, 9, 3);      // tray left wall
    u8g2->drawVLine(128 - 1 - qw - 3, 9, 3);      // tray right wall
    if (queuedJobs > 1) u8g2->drawHLine(128 - 1 - qw - 6, 8, 3);  // second sheet
    if (queuedJobs > 2) u8g2->drawHLine(128 - 1 - qw - 6, 7, 3);  // third sheet
  }

  // 2.6.18 (field report 27): skip the transfer when nothing on the panel
  // changed. An idle box ("IP ... / готов") used to push the same 512
  // bytes over I2C four times a second - every transfer blocks loop() for
  // the whole frame (12-46 ms), which is exactly the "display became
  // less responsive" feel of the field report. Animated content (scroll
  // offsets, icon phase, queue digit) is part of the key, so it still
  // redraws at its cadence; a forced refresh every
  // OLED_FORCED_REFRESH_MS proves the panel stays alive.
  {
    String key = line1;
    key += '\x01';
    key += line2;
    key += '\x02';
    key += String(x) + "," + String(x2) + "," +
           String(busyAnim ? ((animFrame >> 2) & 3) : -1) + "," + String(queuedJobs);
    uint32_t now = millis();
    if (key == lastFrame && (uint32_t)(now - lastSentMs) < OLED_FORCED_REFRESH_MS)
      return;
    lastFrame = key;
    lastSentMs = now;
  }
  u8g2->sendBuffer();
}
