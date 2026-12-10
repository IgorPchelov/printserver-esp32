/*
 * StatusDisplay.h - 0.91" 128x32 SSD1306 OLED status line.
 *
 * Layout concept (user): line 1 = connectivity only - firmware name at
 * boot / while joining WiFi, station IP once connected, AP IP while in
 * setup mode. Line 2 = what is going on / printer state:
 *   a) "Подкл. к ХХХ..."      while joining network XXX (generic
 *                              "Подключение к WiFi..." when the SSID is
 *                              unknown, e.g. blank first-boot config)
 *   b) "сеть не найдена"       why we are in access-point mode
 *   c) "готов"                 connected + printer online
 *   d) "Загрузка А из Б"     while receiving a print job (А = bytes in,
 *                              Б = promised total when the transport
 *                              announced one - IPP Content-Length; raw
 *                              9100 announces nothing and the line reads
 *                              "Загрузка А...")          (2.4.15)
 *   e) "Печать NN%"          while feeding bytes to the printer (unknown
 *                              total degrades to "Печать А"; the paper-
 *                              out/error/offline texts still win) (2.4.15)
 *   f) "нет бумаги"            when PE is asserted
 *   g) "ошибка принтера"       LPT ERROR asserted (transient errors like
 *                              "ошибка LPT"/"ошибка PWG" also land here and
 *                              auto-expire after OLED_ERROR_SHOW_MS so line 1
 *                              is never held hostage by a one-shot message)
 *   h) "принтер не подключен"  LPT status lines unreadable / SELECT low
 * A small activity icon in the top-right corner animates while busy.
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include <U8g2lib.h>
#include <WiFi.h>
#include "config.h"
#include "ParallelPort.h"

enum class UiState : uint8_t {
  BOOT,
  WIFI_CONNECTING,   // a
  AP_MODE,           // b
  CONNECTED,         // c
  RECEIVING,         // d
  PRINTING,          // e
};

class StatusDisplay {
public:
  void begin();
  void setState(UiState s);          // network/job driven state
  UiState uiState() const { return state; }   // for StatusLed: LED mirrors the OLED
  void setError(const String& e);    // transient error text (g)
  void clearError();
  void setPrinterStatus(LptStatus s);// reflects LPT lines (f/g handled here too)
  // Jobs waiting in the spool (2.4.5, user request): a digit in the
  // top-right corner shows jobs still queued while the box says "готов"
  // - "не напечаталось, а в очереди что-то висит" was invisible on the
  // OLED until now. Updated from loop() every panel pass; 0 hides it.
  void setQueuedJobs(int n) { queuedJobs = n; }
  // ---- live progress on line 2 (2.4.15, user request) ----
  // "Печать 13%" / "Загрузка 1.2 из 3 МБ" (user examples). The web panel
  // has shown exactly these numbers for releases; now the OLED mirrors
  // them so the box does not just say "печать..." while a multi-minute
  // job runs. Progress is PUSHED from loop() every pass (cheap: two int
  // copies); a total of 0 means "unknown" and the line falls back to the
  // bare running count. setPrinterProblem() lets the per-printer status
  // text ("нет бумаги") win over the percent line - the operator needs
  // the reason, not the fraction, when intervention is required.
  // 2.6.0 (field report 9): the setters NO LONGER touch `dirty`. The old
  // "if changed -> dirty = true" re-rendered the panel on EVERY loop()
  // pass whenever the numerator moved - which during a print/receive is
  // EVERY pass, and render() is a full 512-byte I2C frame (~40-50 ms with
  // the pin fix from 2.5.5 actually sending it). The loop then never got
  // around to the spool/engine: the field logs measured ~1.5 KiB per
  // 2-second [dbg] pulse (~750 B/s) where the socket path ran 200+ KiB/s,
  // and the web panel froze mid-job ("веб-интерфейс не реагирует") - the
  // box was redrawing its own screen instead of serving. tick()'s own
  // OLED_UPDATE_MS cadence (250 ms) is the single render rhythm now; the
  // numbers on line 2 update at that cadence, 4x per second, which is
  // exactly how fast a human can read them anyway.
  void setPrintProgress(unsigned long done, unsigned long total) {
    printDone = done; printTotal = total;
  }
  void setRecvProgress(unsigned long done, unsigned long total) {
    recvDone = done; recvTotal = total;
  }
  void setPrinterProblem(bool p) { printerProblem = p; }
  void tick();                       // periodic refresh, animations

  // Horizontal draw offset for a line wider than the 128 px viewport.
  // Pure function (host-testable, see tests/test_scroll.cpp): a triangle
  // wave that sweeps left to -(w-128)-16, dwells, and sweeps back.
  static int16_t scrollShift(uint16_t w, uint32_t frame);
  // Line-2 progress wording (2.4.15, host-testable the same way):
  // printing=true -> "Печать NN%" ("Печать А" when total is unknown - a
  // raw job announces no size; PWG inflation capped at 999%); printing=
  // false -> "Загрузка А из Б" when the transport promised a total (IPP
  // Content-Length), else "Загрузка А...". Values are fmtBytes()-unit'ed.
  static String progressText(bool printing, unsigned long done, unsigned long total);
  // ---- 2.5.4 OLED diagnostics (field report 7: "экран не работает") ----
  // begin() PROBES the I2C bus (begin/endTransmission at 0x3C) BEFORE u8g2
  // is constructed, so a missing/dead/wired-wrong panel is REPORTED instead
  // of silently rendering into the void all boot. ok() feeds the /log tech
  // header; statusText() is the one-line Russian verdict for it and for
  // the web panel row.
  bool ok() const { return oledOk; }
  const String& statusText() const { return oledStatus; }
private:
  bool probeI2c();                     // true = a device ACKed at OLED_ADDR
  bool oledOk = false;
  String oledStatus = "";
  void render();
  U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C* u8g2 = nullptr;
  UiState state = UiState::BOOT;
  LptStatus printerStatus = LptStatus::UNKNOWN;
  String errorText = "";
  uint32_t errorUntil = 0;           // millis() when errorText auto-expires
  uint32_t lastDraw = 0;
  // 32-bit so the scroll triangle completes its cycle even for wide lines:
  // the old uint8_t counter wrapped at 128 half-steps, before a ~200 px line
  // ever finished its sweep (see scrollShift in the .cpp).
  uint32_t animFrame = 0;
  int queuedJobs = 0;                // spool depth (setQueuedJobs), drawn top-right
  // live progress (2.4.15): pushed by loop() every pass, rendered by
  // render() into line 2 - see setPrintProgress()/setRecvProgress()
  unsigned long printDone = 0, printTotal = 0;
  unsigned long recvDone = 0, recvTotal = 0;
  bool printerProblem = false;       // paper-out/error beats the percent line
  bool dirty = true;
  // 2.6.19: the rendered CLASS of the last status (0 online/busy, 1
  // operator-must-act, 2 no printer) - the only thing setPrinterStatus()
  // compares; ONLINE<->BUSY flaps inside one class never set dirty.
  uint8_t lastStatusClass_ = 2;       // UNKNOWN's class at boot
  // 2.6.18 (field report 27): the last frame actually SENT over I2C (the
  // render() key: lines + scroll offsets + icon phase + queue digit) and
  // when. Identical content is not re-sent until the forced refresh
  // (OLED_FORCED_REFRESH_MS in the .cpp) - every frame is 512 bytes of
  // I2C that block loop() for 12-46 ms, and the idle box used to push
  // them four times a second.
  String lastFrame = "";
  uint32_t lastSentMs = 0;
};
