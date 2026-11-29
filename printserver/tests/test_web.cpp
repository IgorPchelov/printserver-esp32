// test_web.cpp - host regression test for the web panel page builders
// (WebPages.h).
//
// Covers the user-facing requirements and the OTA refusal rules:
//   - index page: firmware version as the FIRST status row (so a flashed
//     box always answers "which build am I running?"), with the version
//     convention guarded: FIRMWARE_VERSION must stay X.Y.Z
//   - index page: raw 9100 / IPP endpoints shown ONE PER TABLE ROW (was a
//     single line "socket://ip:9100 · ipp://ip:631/lp" the user found
//     hard to read)
//   - /update page: file picker for the .bin, XHR upload with progress,
//     busy warning exactly when a job is in flight, password field
//     exactly when OTA_PASS is configured
//   - POST /update gate: busy -> 503 (wins over everything), bad key ->
//     401, no Content-Length -> 400, all clear -> 200
//   - first-byte check: only 0xE9 (ESP32 image magic) accepted
#include "../WebPages.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void ok(const char* m) { printf("ok:   %s\n", m); }
static void bad(const char* m) { printf("FAIL: %s\n", m); fails++; }
#define CHECK(cond, msg) (cond) ? ok(msg) : bad(msg)

// is [needle..needle+len) entirely inside the i-th <tr>...</tr> row?
static bool insideRow(const String& html, const char* needle, int row) {
  int r = -1, rEnd = -1;
  for (int i = 0; i <= row; i++) {
    r = html.indexOf("<tr>", rEnd + 1);
    if (r < 0) return false;
    rEnd = html.indexOf("</tr>", r);
    if (rEnd < 0) return false;
  }
  int p = html.indexOf(needle, (unsigned)(r + 1));
  return p > r && p < rEnd;
}

// count how many <tr> rows the table has
static int rowCount(const String& html) {
  int n = 0, p = -1;
  while ((p = html.indexOf("<tr>", p + 1)) >= 0) n++;
  return n;
}

int main() {
  // ---------- fmtBytes (2.4.8, user request: readable units) ----------
  CHECK(fmtBytes(0UL) == "0 Б", "fmtBytes: zero is plain");
  CHECK(fmtBytes(483UL) == "483 Б", "fmtBytes: sub-KB plain bytes");
  CHECK(fmtBytes(1024UL) == "1.0 КБ", "fmtBytes: 1 KiB one decimal");
  CHECK(fmtBytes(4832UL) == "4.7 КБ", "fmtBytes: decimal КБ under 10 KiB");
  CHECK(fmtBytes(171703UL) == "167 КБ", "fmtBytes: 171703 -> 167 КБ (whole)");
  CHECK(fmtBytes(515773UL) == "503 КБ", "fmtBytes: 515773 -> 503 КБ (whole)");
  CHECK(fmtBytes(1103776UL) == "1.0 МБ", "fmtBytes: 1 MiB one decimal МБ");
  CHECK(fmtBytes((10UL * 1024UL * 1024UL) + 512UL * 1024UL) == "10.5 МБ",
        "fmtBytes: 10.5 MiB one decimal");

  // ---------- print progress "A из Б (N%)" (2.4.9, user request) ----------
  // The old "Печатано байт" row showed a bare counter the user could not
  // map to anything ("непонятно, что это поле выводит"). Now: total known ->
  // "A из Б (N%)"; total unknown (0) -> bytes only, no percent.
  CHECK(printProgressText(0UL, 0UL) == "0 Б",
        "progress: no total -> plain bytes, no percent");
  CHECK(printProgressText(120000UL, 0UL) == "117 КБ",
        "progress: unknown total keeps plain bytes");
  CHECK(printProgressText(350000UL, 1000000UL) == "341 КБ из 976 КБ (35%)",
        "progress: 350k of 1 MB -> '341 КБ из 976 КБ (35%)'");
  CHECK(printProgressText(484UL, 484UL) == "484 Б из 484 Б (100%)",
        "progress: finished job reads 100%");
  CHECK(printProgressText(0UL, 484UL) == "0 Б из 484 Б (0%)",
        "progress: start of a known-size job reads 0%");
  // 2.4.10: PWG jobs quote the INPUT position (PwgToPcl::inputFed()) as
  // the numerator, so "из Б" never exceeds 100% in the field: the OUTPUT
  // (PCL) inflates ~6x over the compressed raster, and the 2.4.9 field log
  // read "1.0 МБ из 309 КБ (350%)" - a number that looked like a bug while
  // the conversion was at 58% of the input. The formatter still keeps the
  // honest percent for raw pass-through should the numerator legitimately
  // exceed a wrong-size denominator - pinned here so a regression cannot
  // hide behind rounding.
  String big = printProgressText(1103776UL, 171703UL);
  CHECK(big == "1.0 МБ из 167 КБ (642%)",
        "progress: honest percent kept when numerator exceeds total");
  CHECK(printProgressText(180000UL, 309058UL) == "175 КБ из 301 КБ (58%)",
        "progress: PWG job quoted on INPUT reads 58%, never 350%");

  // ---------- index status table: version as the first row ----------
  String st = indexStatusTable("готов", "Home IP=192.168.1.45 RSSI=-52dBm",
                               7, 123456UL, 789UL, 8257536UL, "9.9.9",
                               171703UL);
  CHECK(rowCount(st) == 6, "status: 6 rows (version + 5 status lines)");
  CHECK(insideRow(st, "9.9.9", 0), "status: version value in row 1");
  CHECK(insideRow(st, "Версия прошивки", 0), "status: row 1 labeled 'Версия прошивки'");
  CHECK(insideRow(st, "готов", 1), "status: printer state in row 2");
  CHECK(insideRow(st, "RSSI=-52dBm", 2), "status: network info in row 3");
  CHECK(insideRow(st, ">7<", 3), "status: pending jobs count in row 4");
  // printed=123456 of total=171703: 123456/171703 = 71% -> "120 КБ из 167 КБ (71%)"
  CHECK(insideRow(st, "120 КБ из 167 КБ (71%)", 4),
        "status: row 5 shows 'A из Б (N%)' progress (2.4.9)");
  CHECK(insideRow(st, "789 Б", 5), "status: spool payload value in row 6");
  CHECK(insideRow(st, "Спул", 5),
        "status: row 6 labeled 'Спул (задания во флэше)'");
  CHECK(insideRow(st, "7.8 МБ", 5),
        "status: capacity hint is the REAL mounted size (2.4.8)");
  CHECK(insideRow(st, "текущее задание", 4),
        "status: printed-bytes row hints it counts the current job");
  CHECK(insideRow(st, "Напечатано", 4),
        "status: row 5 labeled 'Напечатано' (was the cryptic 'Печатано байт')");
  CHECK(st.indexOf("9.9.9") < st.indexOf("готов"), "status: version row above state row");
  CHECK(indexStatusTable("готов", "net", 0, 0, 0, 8257536UL, FIRMWARE_VERSION, 0UL)
          .indexOf(FIRMWARE_VERSION) > 0,
        "status: builder renders the live FIRMWARE_VERSION");
  // 2.4.7: payload 0 -> the spool row is HIDDEN (idle box shows no usage
  // numbers at all - "16384 Б занято из 8064 КБ" on an empty box confused
  // the user)
  String idle = indexStatusTable("готов", "net", 0, 0, 0UL, 8257536UL,
                                 FIRMWARE_VERSION, 0UL);
  CHECK(rowCount(idle) == 5, "status: idle box - spool row hidden at payload 0");
  CHECK(idle.indexOf("Спул") < 0, "status: no 'Спул' text when payload is 0");

  // ---------- versioning convention: X.Y.Z, bumped every change ----------
  String v = String(FIRMWARE_VERSION);
  int d1 = v.indexOf('.');
  int d2 = v.indexOf('.', (unsigned)(d1 + 1));
  CHECK(d1 > 0 && d2 > d1, "version: X.Y.Z shape (two dots)");
  CHECK(v.indexOf('.', (unsigned)(d2 + 1)) < 0, "version: exactly two dots");
  bool digits = true;
  for (unsigned i = 0; i < v.length() && digits; i++)
    if (v.charAt(i) != '.' && (v.charAt(i) < '0' || v.charAt(i) > '9')) digits = false;
  CHECK(digits, "version: digits and dots only");
  CHECK(v != "2.2.0" && v != "2.1.0", "version: bumped past the previous releases");

  // ---------- print endpoints: one endpoint per row ----------
  String t = printEndpointsTable(String("10.0.0.42"));
  CHECK(t.indexOf("socket://10.0.0.42:9100") > 0, "endpoints: raw socket URI with ip+port");
  CHECK(t.indexOf("ipp://10.0.0.42:631/lp") > 0, "endpoints: ipp URI with ip+port+path");
  CHECK(t.indexOf("<table>") > 0, "endpoints: rendered as a table");
  CHECK(insideRow(t, "socket://", 0), "endpoints: raw sits in its own row 1");
  CHECK(insideRow(t, "ipp://", 1), "endpoints: ipp sits in its own row 2");
  CHECK(!insideRow(t, "ipp://", 0), "endpoints: ipp NOT in row 1 (column layout)");
  CHECK(t.indexOf("9100") < t.indexOf("631"), "endpoints: row order raw, then ipp");
  // ports must come from config.h, not be retyped here
  String cfg = String("port check: ") + String(RAW_PORT) + "/" + String(IPP_PORT);
  CHECK(cfg == "port check: 9100/631", "endpoints: RAW_PORT/IPP_PORT config values");

  // ---------- /update page ----------
  String p = otaPageHtml(false, false, "9.9.9");
  CHECK(p.indexOf("<input type=file") > 0, "ota page: file picker present");
  CHECK(p.indexOf("accept='.bin'") > 0, "ota page: .bin filter on the picker");
  CHECK(p.indexOf("id=go") > 0, "ota page: upload button present");
  CHECK(p.indexOf("XMLHttpRequest") > 0, "ota page: XHR upload (progress events)");
  CHECK(p.indexOf("onprogress") > 0, "ota page: upload progress handler");
  CHECK(p.indexOf("id=bar") > 0 && p.indexOf("id=fill") > 0, "ota page: progress bar elements");
  CHECK(p.indexOf("9.9.9") > 0, "ota page: firmware version shown");
  CHECK(p.indexOf("id=key") < 0, "ota page: no password field when OTA_PASS empty");
  CHECK(p.indexOf("заблокировано") < 0, "ota page: no busy warning when idle");
  CHECK(p.indexOf("/update") > 0, "ota page: posts to /update");

  String busy = otaPageHtml(true, false, "9.9.9");
  CHECK(busy.indexOf("заблокировано") > 0, "ota page: busy warning when printing");
  CHECK(busy.indexOf("id=key") < 0, "ota page: busy alone adds no password field");

  String keyed = otaPageHtml(false, true, "9.9.9");
  CHECK(keyed.indexOf("id=key") > 0, "ota page: password field when OTA_PASS set");
  CHECK(keyed.indexOf("заблокировано") < 0, "ota page: needKey alone adds no busy warning");
  CHECK(keyed.indexOf("X-OTA-Key") > 0, "ota page: JS sends the X-OTA-Key header");

  String both = otaPageHtml(true, true, "9.9.9");
  CHECK(both.indexOf("id=key") > 0 && both.indexOf("заблокировано") > 0,
        "ota page: busy + password independent of each other");

  // ---------- POST /update gate ----------
  CHECK(otaPostGate(true, false, true, true) == 503, "gate: busy -> 503");
  CHECK(otaPostGate(true, true, false, false) == 503, "gate: busy wins over bad key + no length");
  CHECK(otaPostGate(false, true, false, true) == 401, "gate: key required, wrong -> 401");
  CHECK(otaPostGate(false, true, true, true) == 200, "gate: key required, correct -> 200");
  CHECK(otaPostGate(false, false, false, true) == 200, "gate: no key configured -> 200");
  CHECK(otaPostGate(false, false, true, false) == 400, "gate: no Content-Length -> 400");
  CHECK(otaPostGate(false, true, false, false) == 401, "gate: key checked before length");
  CHECK(strlen(otaGateText(503)) > 0 && strlen(otaGateText(401)) > 0 &&
        strlen(otaGateText(400)) > 0, "gate: 503/401/400 carry a human reason");

  // ---------- ESP32 image magic ----------
  CHECK(otaMagicOk(0xE9), "magic: 0xE9 accepted");
  CHECK(!otaMagicOk(0x00), "magic: 0x00 rejected");
  CHECK(!otaMagicOk(0xEA), "magic: 0xEA rejected");
  CHECK(!otaMagicOk(0xE8), "magic: 0xE8 rejected");

  return fails ? 1 : 0;
}
