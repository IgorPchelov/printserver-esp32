// Minimal Arduino/ESP32 core stubs so every firmware module can be
// SYNTAX-checked on the host (g++ -fsyntax-only). NOT a behaviour
// emulation: method bodies are empty / return defaults.
#pragma once
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <string>

typedef uint8_t byte;
typedef std::string _StdStr;

#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define HEX 16
#define LOW 0
#define HIGH 1

// ---- Arduino String (just enough surface; heap semantics ignored) ----
class String : public _StdStr {
public:
  String() {}
  String(const char* s) : _StdStr(s ? s : "") {}
  String(const _StdStr& s) : _StdStr(s) {}
  String(char c) : _StdStr(1, c) {}
  String(int v) : _StdStr(std::to_string(v)) {}
  String(unsigned v) : _StdStr(std::to_string(v)) {}
  String(long v) : _StdStr(std::to_string(v)) {}
  String(unsigned long v) : _StdStr(std::to_string(v)) {}
  String(uint32_t v, int base) : _StdStr("hex") {}
  const char* c_str() const { return _StdStr::c_str(); }
  unsigned length() const { return (unsigned)_StdStr::size(); }
  char charAt(unsigned i) const { return (*this)[i]; }
  int indexOf(char c) const { auto p = _StdStr::find(c); return p == npos ? -1 : (int)p; }
  int indexOf(char c, unsigned from) const { auto p = _StdStr::find(c, from); return p == npos ? -1 : (int)p; }
  int indexOf(const char* s) const { auto p = _StdStr::find(s); return p == npos ? -1 : (int)p; }
  int indexOf(const char* s, unsigned from) const { auto p = _StdStr::find(s, from); return p == npos ? -1 : (int)p; }
  int lastIndexOf(char c) const { auto p = _StdStr::rfind(c); return p == npos ? -1 : (int)p; }
  int lastIndexOf(const char* s) const { auto p = _StdStr::rfind(s); return p == npos ? -1 : (int)p; }
  int lastIndexOf(const char* s, unsigned from) const { auto p = _StdStr::rfind(s, from); return p == npos ? -1 : (int)p; }
  String substring(unsigned a) const { return String(_StdStr::substr(a)); }
  String substring(unsigned a, unsigned b) const { return String(_StdStr::substr(a, b - a)); }
  bool startsWith(const char* s) const { return _StdStr::compare(0, strlen(s), s) == 0; }
  bool endsWith(const char* s) const {
    size_t n = strlen(s); return size() >= n && _StdStr::compare(size() - n, n, s) == 0;
  }
  void toLowerCase() { for (auto& c : *this) c = tolower((unsigned char)c); }
  int toInt() const { return atoi(c_str()); }
  void reserve(size_t) {}
  String operator+(const String& o) const { return String(_StdStr(*this) + _StdStr(o)); }
  String& operator+=(const String& o) { _StdStr::append(o); return *this; }
  String& operator+=(const char* o) { _StdStr::append(o); return *this; }
  String& operator+=(char c) { _StdStr::push_back(c); return *this; }
  // numeric overloads - without them `str += someUint32` binds to
  // operator+=(char) and silently builds garbage (see host_littlefs shim)
  String& operator+=(int v) { _StdStr::append(std::to_string(v)); return *this; }
  String& operator+=(unsigned v) { _StdStr::append(std::to_string(v)); return *this; }
  String& operator+=(long v) { _StdStr::append(std::to_string(v)); return *this; }
  String& operator+=(unsigned long v) { _StdStr::append(std::to_string(v)); return *this; }
};
inline String operator+(const char* a, const String& b) { return String(a) + b; }
inline bool operator==(const String& a, const char* b) { return a.compare(b) == 0; }

inline uint32_t millis() { return 0; }
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
// Behaviour hook for the LPT classification test (test_lptstatus.cpp):
// when non-null, digitalRead routes through it, so the test can emulate
// a wiring bench (divider pack levels). Null = the old always-0 default,
// which keeps every other syntax-check link unchanged.
extern int (*lptDigitalReadHook)(int);
inline int digitalRead(int pin) { return lptDigitalReadHook ? lptDigitalReadHook(pin) : 0; }
inline int min(int a, int b) { return a < b ? a : b; }
inline size_t min(size_t a, size_t b) { return a < b ? a : b; }
inline int max(int a, int b) { return a > b ? a : b; }

class HardwareSerial {
public:
  void begin(unsigned long) {}
  void println(const char* = "") {}
  void println(const String&) {}
  void printf(const char*, ...) {}
};
extern HardwareSerial Serial;

class EspClass {
public:
  uint64_t getEfuseMac() { return 0; }
  uint32_t getFreeHeap() { return 0; }
  // 2.4.18 PSRAM stage: host syntax-check surface (returns "no PSRAM" -
  // the real firmware gates on these before ps_malloc)
  bool psramFound() { return false; }
  size_t getPsramSize() { return 0; }
  size_t getFreePsram() { return 0; }   // 2.6.13 tailAlloc surface
  // 2.5.1 tech-header surface (logTechHeader): chip identity + heap/flash
  // numbers, all constant on the host - syntax check only
  const char* getChipModel() { return "ESP32-S3"; }
  uint8_t getChipRevision() { return 0; }
  size_t getFlashChipSize() { return 16UL * 1024UL * 1024UL; }
  size_t getHeapSize() { return 0; }
  void restart() {}                       // OTA path: ESP.restart() after Update.end
};

// Reset-reason surface for the flight recorder (BootGate.cpp /
// printserver.ino). The test chooses the reason of the boot it simulates
// (test_bootgate.cpp); host default is ESP_RST_POWERON.
enum esp_reset_reason_t_stub {
  ESP_RST_POWERON, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT,
  ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_BROWNOUT, ESP_RST_DEEPSLEEP,
  ESP_RST_SDIO, ESP_RST_EXT, ESP_RST_UNKNOWN
};
#define ESP_RST_POWERON ESP_RST_POWERON
#define ESP_RST_SW ESP_RST_SW
#define ESP_RST_PANIC ESP_RST_PANIC
#define ESP_RST_INT_WDT ESP_RST_INT_WDT
#define ESP_RST_TASK_WDT ESP_RST_TASK_WDT
#define ESP_RST_WDT ESP_RST_WDT
#define ESP_RST_BROWNOUT ESP_RST_BROWNOUT
#define ESP_RST_DEEPSLEEP ESP_RST_DEEPSLEEP
#define ESP_RST_SDIO ESP_RST_SDIO
#define ESP_RST_EXT ESP_RST_EXT
inline esp_reset_reason_t_stub& hostResetReason() {
  static esp_reset_reason_t_stub r = ESP_RST_POWERON;
  return r;
}
inline esp_reset_reason_t_stub esp_reset_reason() { return hostResetReason(); }
// The flight recorder lives in .rtc_noinit on the target (BootGate.cpp);
// on the host it is plain storage the test fills with garbage itself.
#define RTC_NOINIT_ATTR
#define RTC_DATA_ATTR
extern EspClass ESP;

// 2.4.18 PSRAM-only allocation; on the host it is plain malloc (tests
// install stages through the test hook, not through psramFound())
inline void* ps_malloc(size_t n) { return malloc(n); }

inline void neopixelWrite(int, uint8_t, uint8_t, uint8_t) {}

// FS/File (LittleFS surface)
class File {
public:
  operator bool() const { return false; }
  bool isDirectory() const { return false; }
  String name() const { return String(); }
  size_t size() const { return 0; }
  size_t available() const { return 0; }
  File openNextFile() { return File(); }
  int read() { return -1; }
  size_t read(uint8_t*, size_t) { return 0; }
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t*, size_t) { return 0; }
  void flush() {}
  void close() {}
};
class FSClass {
public:
  bool begin(bool = false) { return true; }
  bool begin(bool, const char*, uint8_t, const char*) { return true; }
  bool format() { return true; }   // 2.5.4: the staged LittleFS mount probe
  bool mkdir(const char*) { return true; }
  bool remove(const String&) { return true; }
  bool exists(const String&) { return false; }   // 2.6.17: guarded removes
  bool rename(const String&, const String&) { return true; }
  File open(const String&, const char* = "r") { return File(); }
  size_t totalBytes() const { return 16 * 1024 * 1024; }
  size_t usedBytes() const { return 0; }
};
extern FSClass LittleFS;

// 2.5.0: real Arduino-ESP32 surface used by PrintQueue::begin() - free
// psramFound() (esp32-hal-psram.h). Syntax-check only; behaviour stubs
// live in host_littlefs for the queue tests.
inline bool psramFound() { return false; }
// 2.6.13: ps_realloc for the syntax-only build (declaration parity).
inline void* ps_realloc(void* p, size_t n) { return realloc(p, n); }
