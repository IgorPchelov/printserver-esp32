/*
 * BootGate.h - the flight recorder's ESP32 glue (2.5.3).
 *
 * BootLedger.h is the pure mechanism; this pair of files owns the one
 * instance and decides, at the start of setup(), whether PSRAM may join
 * the heap. The IDF start-up normally hands PSRAM to the heap itself, by
 * calling esp_spiram_add_to_heapalloc() before setup() runs. The build
 * wraps that call (-Wl,--wrap=esp_spiram_add_to_heapalloc, see
 * platformio.ini), so the start-up only NOTES that PSRAM is there, and
 * bootGateStart() performs the real registration - unless the ledger says
 * safe mode, in which case PSRAM is never added and nothing in the
 * firmware can allocate from it.
 *
 * Why the hook cannot decide itself: it runs inside the IDF start-up,
 * before esp_reset_reason_init() - the first 2.5.3 build judged the verdict
 * there and would have read ESP_RST_UNKNOWN on every boot, counting every
 * power-on as a crash. The verdict is made at the start of setup(), where
 * the reason is valid; the hook only takes the note.
 *
 * The glue lives in a .cpp file on purpose: the Arduino build generates
 * extra prototypes for every function defined in a .ino, with C++
 * linkage, which cannot coexist with the extern "C" the linker hook needs.
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include "BootLedger.h"

// First call of setup(). Reads the record the previous boot left, classifies
// the reset that started this boot (esp_reset_reason() is valid by then),
// writes the new record and registers PSRAM with the heap unless the verdict
// asks for safe mode. Must run before anything allocates memory.
const BootLedger::Verdict& bootGateStart();

// The box's one flight recorder, for mark()/heartbeat()/verdict().
BootLedger& bootLedger();
