// Shared helpers of the IPP REQUEST-side host tests (2.6.25): a wire-format
// request builder and a "parse this body like handleIpp() does" runner.
// Used by test_ippreq.cpp (parser + verdict table) and by the registry
// group of test_queue.cpp (the same request against the REAL PrintQueue).
#pragma once
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "RamSource.h"
#include "../IppRequest.h"

namespace ippkit {

// IPP request builder (wire format, RFC 8011 3.1.4)
struct Buf {
  std::vector<uint8_t> b;
  void u8(unsigned v) { b.push_back((uint8_t)v); }
  void u16(unsigned v) { u8(v >> 8); u8(v & 255); }
  void u32(uint32_t v) { u8(v >> 24); u8(v >> 16); u8(v >> 8); u8(v); }
  void raw(const void* p, size_t n) {
    const uint8_t* q = (const uint8_t*)p;
    for (size_t i = 0; i < n; i++) b.push_back(q[i]);
  }
  // value tag + name-length + name + value-length + value
  void attr(unsigned tag, const char* name, const void* val, size_t vlen) {
    size_t nl = strlen(name);
    u8(tag); u16((unsigned)nl); raw(name, nl); u16((unsigned)vlen); raw(val, vlen);
  }
  void attrText(unsigned tag, const char* name, const char* val) {
    attr(tag, name, val, strlen(val));
  }
  void attrInt(unsigned tag, const char* name, uint32_t v) {
    u8(tag); size_t nl = strlen(name); u16((unsigned)nl); raw(name, nl);
    u16(4); u32(v);
  }
  void header(unsigned op, uint32_t reqId) { u8(1); u8(1); u16(op); u32(reqId); }  // IPP 1.1
};

// the attributes every request starts with
inline void opGroup(Buf& b) {
  b.u8(0x01);                                   // operation-attributes-tag
  b.attrText(0x47, "attributes-charset", "utf-8");
  b.attrText(0x48, "attributes-natural-language", "en-us");
  b.attrText(0x45, "printer-uri", "ipp://192.168.1.45:631/lp");
}

struct Parsed {
  bool hdr = false;
  ipp::Request req;
  int walk = -99;
  std::string rest;                             // body bytes after the attributes
};

// run a whole body through header + attribute walk, LENGTH-framed unless told
inline Parsed parse(const Buf& body, ipp::Framing f = ipp::Framing::LENGTH,
                    long contentLength = -2) {
  RamSource s;
  s.data = body.b;
  if (contentLength == -2) contentLength = (long)body.b.size();
  ipp::BodyStream bs(s, f, contentLength, 1000);
  Parsed p;
  p.hdr = ipp::readHeader(bs, p.req);
  if (p.hdr) p.walk = ipp::readAttributes(bs, p.req);
  uint8_t buf[256];
  for (;;) {
    int r = bs.read(buf, sizeof(buf));
    if (r <= 0) break;
    p.rest.append((char*)buf, (size_t)r);
    if (p.rest.size() > 100000) break;          // safety
  }
  return p;
}

// Get-Job-Attributes with the given job-id as an IPP integer (four bytes)
inline Buf getJobAttrs(uint32_t jobId) {
  Buf b;
  b.header(0x0009, 0x0001002Au);
  opGroup(b);
  b.attrInt(0x21, "job-id", jobId);
  b.u8(0x03);
  return b;
}

// chunked wire form of a body, one chunk per cut point (byte offsets,
// ascending) - the caller gets the exact chunk boundaries
inline std::vector<uint8_t> chunked(const Buf& body, const std::vector<size_t>& cuts) {
  std::vector<uint8_t> out;
  size_t from = 0;
  for (size_t i = 0; i <= cuts.size(); i++) {
    size_t to = i < cuts.size() ? cuts[i] : body.b.size();
    char hex[16];
    snprintf(hex, sizeof(hex), "%zx\r\n", to - from);
    for (const char* p = hex; *p; p++) out.push_back((uint8_t)*p);
    for (size_t k = from; k < to; k++) out.push_back(body.b[k]);
    out.push_back('\r'); out.push_back('\n');
    from = to;
  }
  const char* end = "0\r\n\r\n";
  for (const char* p = end; *p; p++) out.push_back((uint8_t)*p);
  return out;
}

}  // namespace ippkit
