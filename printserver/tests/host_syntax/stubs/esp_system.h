// Host syntax-check stub for <esp_system.h> (2.5.2 boot watchtower).
// The real header (ESP-IDF) declares esp_reset_reason()/esp_reset_reason_t;
// on the host the .ino only needs the surface to EXIST so the syntax pass
// compiles. The enum + function live in the Arduino.h stub; this header
// just satisfies the #include.
#include "Arduino.h"
