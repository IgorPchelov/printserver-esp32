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
 *   d) "Загрузка данных"       while receiving a print job
 *   e) "печать..."             while feeding bytes to the printer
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
  void tick();                       // periodic refresh, animations

  // Horizontal draw offset for a line wider than the 128 px viewport.
  // Pure function (host-testable, see tests/test_scroll.cpp): a triangle
  // wave that sweeps left to -(w-128)-16, dwells, and sweeps back.
  static int16_t scrollShift(uint16_t w, uint32_t frame);
private:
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
  bool dirty = true;
  void render();
};
