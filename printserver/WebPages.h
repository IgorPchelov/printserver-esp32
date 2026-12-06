/*
 * WebPages.h - pure HTML builders + request-gate logic for the web panel,
 * kept OUT of printserver.ino so the host tests can regress them directly
 * (tests/test_web.cpp): the OTA page requirements (file field, upload
 * progress, busy lock, optional password) and the index print-endpoint
 * table (one endpoint per row - the user found the old single line hard
 * to read) live here as free functions with no hardware dependencies.
 * The index status table (with the firmware version as its first row)
 * also lives here: with OTA updates flying around, the panel must answer
 * "which build is this box running?" at a glance.
 *
 * This file is part of printserver-esp8266 (GPLv3), see printserver.ino.
 */
#pragma once

#include "config.h"      // String (via Arduino.h), FIRMWARE_VERSION / RAW_PORT / IPP_PORT

// ---- byte-count formatter (2.4.8, user request) --------------------------
// Raw byte counts ("515773", "1103776") are long and hard to read; the
// user asked for Б / КБ / МБ while keeping the number visibly moving on a
// slow receive: small values keep one decimal (a 2 s refresh still sees the
// digit move while a Windows job drips in), bigger values read as whole
// units. Thresholds: Б below 1 KiB, decimal КБ to 10 KiB, whole КБ to
// 1 MiB, decimal МБ above ("484 Б", "4.7 КБ", "503 КБ", "1.1 МБ").
inline String fmtBytes(unsigned long b) {
  char out[24];
  if (b < 1024UL)            snprintf(out, sizeof(out), "%lu Б", b);
  else if (b < 10UL * 1024) snprintf(out, sizeof(out), "%lu.%lu КБ", b / 1024, (b % 1024) * 10 / 1024);
  else if (b < 1024UL * 1024UL) snprintf(out, sizeof(out), "%lu КБ", b / 1024);
  else                       snprintf(out, sizeof(out), "%lu.%lu МБ", b / (1024UL * 1024UL), (b % (1024UL * 1024UL)) * 10 / (1024UL * 1024UL));
  return String(out);
}

// ---- index page: status table, firmware version as the FIRST row --------
// Versioning convention (user request): EVERY change to the firmware bumps
// FIRMWARE_VERSION in config.h (minor for notable features, patch for small
// tweaks/fixes) - that is what makes this row able to tell builds apart.
// Row wording (2.4.9, user request "непонятно, что это поле выводит"):
//   - "Напечатано" = "A из Б (N%)" where A = bytes of the CURRENT job fed
//     to LPT so far and Б = the job file's size (engineJobBytes, reset at
//     every job boundary). The old bare counter could not be mapped to
//     anything - no denominator, no expected total, no ETA. Percent shown
//     only when Б > 0 (a raw pass-through with unknown size shows just
//     "A"; PWG-conversion jobs inflate the total: the PCL output can
//     exceed the input several times over, so A can legitimately pass Б).
//     Values are fmtBytes()-formatted.
//   - "Спул" = PAYLOAD bytes: spooled job files in /q, hidden at 0 on an
//     idle box. While RECEIVING it grows live (the Windows drip becomes
//     visible here too). The capacity hint next to it is the REAL
//     filesystem size discovered at runtime (littlefs total), not the
//     compile-time LITTLEFS_TOTAL guess: on this 16 MB board the
//     "из 8064 КБ" label asked "why not 16384?" - the partition label
//     already says 8 МБ for the storage slice, and the hint now states
//     the actual mounted size, checked at boot (see printserver.ino).
inline String printProgressText(unsigned long printed, unsigned long total) {
  // "напечатано A из Б (N%)" - the user-requested wording for the row that
  // used to be a bare "Печатано байт" counter. Kept as a separate helper so
  // the host test can pin the exact shape (percent only with a known total,
  // fmtBytes units, the parenthesised percentage).
  if (total == 0) return fmtBytes(printed);          // unknown total: bytes only
  unsigned pct = (unsigned)((printed * 100UL) / total);
  if (pct > 999) pct = 999;                         // PWG->PCL inflation cap
  String s = fmtBytes(printed) + " из " + fmtBytes(total) + " (";
  s += String((int)pct) + "%)";
  return s;
}

inline String indexStatusTable(const char* status, const String& netInfo,
                               int pending, unsigned long printed,
                               unsigned long payload, size_t fsTotal,
                               const char* version, unsigned long jobTotal,
                               const String& oledStatus = String("")) {
  String flashRow = payload > 0
    ? String("</td></tr><tr><th>Спул (задания во флэше)</th><td>") + fmtBytes(payload)
        + String(" <span class=hint>из ") + fmtBytes((unsigned long)fsTotal) + "</span>"
    : String("");
  // 2.5.4 (field report 7): the panel answers "где мой экран" at a glance -
  // the OLED probe verdict as its own row. An empty string (host tests,
  // the default) keeps the old row count and HTML byte-for-byte.
  String oledRow = oledStatus.length()
    ? String("</td></tr><tr><th>Экран</th><td>") + oledStatus
    : String("");
  return String("<style>.hint{color:#666;font-size:.9em;font-weight:normal}</style>"
       "<table><tr><th>Версия прошивки</th><td>") + version
       + "</td></tr><tr><th>Состояние</th><td>" + status
       + "</td></tr><tr><th>Сеть</th><td>" + netInfo
       + "</td></tr><tr><th>Заданий в очереди</th><td>" + String(pending)
       + "</td></tr><tr><th>Напечатано</th><td>" + printProgressText(printed, jobTotal)
       + " <span class=hint>(текущее задание)</span>"
       + flashRow + oledRow + "</td></tr></table>";
}

// ---- index page: print endpoints, one endpoint per table row -------------
// Was one long paragraph line: "печать: socket://ip:9100 · ipp://ip:631/lp".
// The endpoints are the thing users type into client dialogs, so each now
// gets its own bordered row (same table style as the status block above).
inline String printEndpointsTable(const String& ip) {
  return String("<h2 style='font-size:1.1em'>Печать</h2><table>")
       + "<tr><th>Raw 9100 (JetDirect)</th><td>socket://" + ip + ":" + String(RAW_PORT) + "</td></tr>"
       + "<tr><th>IPP (Android, CUPS)</th><td>ipp://" + ip + ":" + String(IPP_PORT) + "/lp</td></tr>"
       + "</table>";
}

// ---- /update page ---------------------------------------------------------
// busy:    engine printing or jobs spooled -> red warning (the POST gate
//          below refuses anyway; the warning just tells the user BEFORE the
//          multi-MB upload, not after)
// needKey: OTA_PASS set in config.h -> show the password field; the JS
//          sends it along as the X-OTA-Key header
// version: FIRMWARE_VERSION, shown so the user can compare old vs new bin
inline String otaPageHtml(bool busy, bool needKey, const char* version) {
  String s = String("<!DOCTYPE html><html><head><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>Обновление</title>"
    "<style>body{font-family:sans-serif;max-width:640px;margin:1em auto;padding:0 1em}"
    "h1{font-size:1.3em}.hint{color:#666;font-size:.9em}"
    "input{display:block;margin:.3em 0 .8em}button{padding:.5em 1.2em}"
    "#bar{display:none;margin-top:1em;border:1px solid #ccc;border-radius:6px;"
    "overflow:hidden}#fill{width:0;height:1.2em;background:#2a2}"
    "#msg{margin-top:.6em}</style></head><body>"
    "<h1>Обновление прошивки</h1>"
    "<p class=hint>Текущая версия: ");
  s += version;
  s += ". Файл .bin берётся из своей сборки (pio run: .pio/build/esp32s3/firmware.bin;"
       " Arduino IDE: Скетч &rarr; Экспорт бинарного файла) или из firmware/ репозитория."
       " Прошивать только образы, собранные под ESP32-S3.</p>";
  if (busy)
    s += "<p style='color:#a00'>Идёт печать или очередь не пуста - обновление"
         " заблокировано до окончания печати.</p>";
  if (needKey)
    s += "Пароль обновления: <input type=password id=key>";
  s += "<input type=file id=f accept='.bin'>"
       "<button id=go>Загрузить и прошить</button>"
       "<div id=bar><div id=fill></div></div><div id=msg></div>"
       "<script>"
       "var m=document.getElementById('msg');"
       "function up(){"
       "var f=document.getElementById('f').files[0];"
       "if(!f){m.textContent='Сначала выберите файл .bin';return;}"
       "if(!/\\.bin$/i.test(f.name)){m.textContent='Нужен файл с расширением .bin';return;}"
       "var k=document.getElementById('key');"
       "var xhr=new XMLHttpRequest();"
       "xhr.open('POST','/update');"
       "if(k)xhr.setRequestHeader('X-OTA-Key',k.value);"
       "document.getElementById('bar').style.display='block';"
       "xhr.upload.onprogress=function(e){if(e.lengthComputable){"
       "var p=Math.round(100*e.loaded/e.total);"
       "document.getElementById('fill').style.width=p+'%';"
       "m.textContent='Загрузка '+p+'%';}};"
       "xhr.onload=function(){"
       "if(xhr.status==200){document.body.innerHTML='<h1>Обновление прошивки</h1>"
       "<p>Прошивка записана, устройство перезагружается (~15 с)."
       " Затем <a href=\"/\">откройте панель</a>.</p>';}"
       "else{m.textContent='Ошибка '+xhr.status+': '+xhr.responseText;}};"
       "xhr.onerror=function(){m.textContent='Сбой сети при передаче файла.';};"
       "m.textContent='Передача...';"
       "xhr.send(f);}"
       "document.getElementById('go').onclick=up;"
       "</script></body></html>";
  return s;
}

// ---- POST /update gate (pure decision, host-tested in test_web.cpp) ------
// Which HTTP status the POST must be answered with BEFORE any flash write:
//   503 - printing or spooled jobs: the flash write hogs the CPU for the
//         whole transfer and the post-success reboot would kill an
//         in-flight job mid-page (a half-printed page cannot be resumed)
//   401 - OTA_PASS set and the X-OTA-Key header doesn't match. Plain ==,
//         not constant-time - acceptable for this device's LAN threat
//         model (the /wifi page is equally open)
//   400 - no Content-Length: a raw-body upload needs the exact size up
//         front (Update.begin(len) and the read loop's end condition)
//   200 - proceed to Update.begin()
inline int otaPostGate(bool busy, bool keyRequired, bool keyOk, bool hasLength) {
  if (busy) return 503;
  if (keyRequired && !keyOk) return 401;
  if (!hasLength) return 400;
  return 200;
}

// one-line human reason shown by the page's error handler (plain text body)
inline const char* otaGateText(int code) {
  switch (code) {
    case 503: return "принтер занят (печать/очередь), дождитесь окончания и повторите";
    case 401: return "неверный пароль обновления";
    case 400: return "в запросе нет Content-Length";
    default:  return "";
  }
}

// ESP32 app images always start with 0xE9 (esp_image header magic). A wrong
// file (zip, random binary, an ESP8266 image) is refused on the FIRST byte
// with a clear message, instead of a cryptic Update error after the whole
// multi-MB transfer has already been written to flash.
inline bool otaMagicOk(uint8_t firstByte) { return firstByte == 0xE9; }
