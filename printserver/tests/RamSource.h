// RAM-backed ipp::BodySource for the host tests that read an IPP request
// through ipp::BodyStream (test_ippreq, and the registry group of
// test_queue). A preset byte buffer plus two switches the request tests
// need:
//   maxPerRead - the source hands out at most that many bytes per read
//   dribble    - one byte per read, and then "nothing arrived yet" until
//                pump() runs: BodyStream's partial return (2.6.5) then
//                hands its caller ONE byte per call, the shape a length
//                field has when a TCP segment ends in the middle of it.
// test_ippbody.cpp carries its own copy with the idle-guard clock switches;
// this file is the request-side subset.
#pragma once
#include <cstring>
#include <vector>
#include "../IppBody.h"

struct RamSource : public ipp::BodySource {
  std::vector<uint8_t> data;
  size_t pos = 0;
  size_t maxPerRead = (size_t)-1;
  bool dribble = false;
  bool gate = false;          // dribble: a byte was handed out, pump() reopens
  int pumps = 0;
  int read(uint8_t* buf, size_t n) override {
    if (dribble && gate) return 0;
    size_t avail = data.size() - pos;
    size_t take = n < avail ? n : avail;
    if (take > maxPerRead) take = maxPerRead;
    if (dribble && take > 1) take = 1;
    memcpy(buf, data.data() + pos, take);
    pos += take;
    if (dribble) gate = true;
    return (int)take;
  }
  int available() override {
    if (dribble && gate) return 0;
    return (int)(data.size() - pos);
  }
  bool connected() override { return true; }
  void pump() override { pumps++; if (dribble) gate = false; }
  uint32_t nowMs() override { return 0; }   // frozen clock: waits never time out
};
