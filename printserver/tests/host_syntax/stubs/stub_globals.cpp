// Definitions for the stub globals (syntax check link is not needed, but
// -fsyntax-only doesn't require them; keep for -c completeness).
#include "Arduino.h"
#include "WiFi.h"
#include "U8g2lib.h"
HardwareSerial Serial;
EspClass ESP;
FSClass LittleFS;
WiFiClass WiFi;
MDNSClass MDNS;
TwoWire Wire;               // 2.5.4 OLED probe surface
const void* u8g2_font_6x12_t_cyrillic = 0;
// digitalRead behaviour hook (null = always-0 default). Defined here so
// every TU that links stub_globals gets the symbol; test_lptstatus.cpp
// installs its wiring-bench callback into it at static-init time.
int (*lptDigitalReadHook)(int) = nullptr;

// 2.6.14: logln/logf (NetService.cpp declares the .ino's functions;
// the linked host binaries never had a definition - the 2.5.4-era suite
void logln(const String& s) { (void)s; }
void logf(const char* fmt, ...) { (void)fmt; }
