// Minimal Arduino.h shim for host-side unit tests of firmware modules.
#pragma once
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <string>
typedef uint8_t byte;
// millis() for PwgToPcl::pump() budgeting: a fake clock the test can advance
// (default 0 = "budget never expires", exactly what the host tests want:
// pump() drains as fast as the sink accepts).
inline uint32_t g_shimMillis = 0;
inline uint32_t millis() { return g_shimMillis; }
inline void delayMicroseconds(uint32_t) {}
// 2.6.13: PSRAM-tail allocations (PrintQueue::tailAlloc). On the host these
// are plain malloc/realloc - the queue's growth/refusal contract is what
// the tests pin, not which heap backs it.
inline void* ps_malloc(size_t n) { return malloc(n); }
inline void* ps_realloc(void* p, size_t n) { return realloc(p, n); }
inline bool psramFound() { return false; }   // stages come from the test hook
