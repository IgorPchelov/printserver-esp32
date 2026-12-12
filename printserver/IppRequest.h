/*
 * IppRequest.h - the REQUEST side of the box's IPP subset (RFC 8011):
 * the 8-byte message header and the operation attributes handleIpp()
 * acts on. Pure C++ over ipp::BodyStream, so the host suite compiles it
 * directly (tests/test_ippreq.cpp) - no WiFi types, no Serial.
 *
 * WHY THIS FILE EXISTS (2.6.25, field report 34: "ошибка задания" in the
 * phone's spooler after every print, although the job printed). The field
 * log shows the trail: Print-Job -> successful-ok, then the phone asks
 * Get-Job-Attributes (0x0009) and the box answers client-error-not-found
 * (0x0404) - the phone reads that as "job failed" and stops polling. The
 * request attribute walk lived inline in handleIpp() and read the job
 * target like this:
 *
 *     if (inOpGroup && name == "job-id") reqJobId = (uint32_t)val.toInt();
 *
 * job-id is an IPP integer: FOUR BINARY BYTES, 00 00 00 01 for job 1.
 * toInt() on that String is 0, so a client that addresses its job by
 * job-id (instead of the job-uri Android's wprint uses) never resolved
 * to a known job - and an unknown job answered not-found. Three logs of
 * the same phone (2.6.21/2.6.22/2.6.24) end on exactly that line.
 *
 * This module parses job-id as the integer it is (and still accepts the
 * trailing number of job-uri), and holds the decision table a job-state
 * query is answered by: a job whose data the box has accepted is
 * COMPLETED from the client's point of view - what the engine does with
 * it afterwards (queue -> LPT -> paper) is the box's own business.
 *
 * This file is part of printserver-esp8266 (GPLv3 port), see config.h.
 */
#pragma once
#include "IppBody.h"
#include <string.h>

namespace ipp {

// Operation attributes of a request that the box acts on. Everything
// else in the request is skipped (still consumed byte-exactly, so the
// document of a Print-Job starts at the right offset).
struct Request {
  uint16_t opId = 0;         // operation-id: 0x0002 Print-Job, 0x0009 Get-Job-Attributes, ...
  uint32_t reqId = 0;        // request-id, echoed by the response
  // document-format (Print-Job / Validate-Job). Absent: hasDocFormat = false.
  bool hasDocFormat = false;
  char docFormat[40] = {0};  // NUL-terminated; over-long values are cut to fit
  // Job target: the integer job-id, or the trailing number of job-uri.
  // hasTarget = false when the request names no usable job.
  bool hasTarget = false;
  bool targetFromUri = false;
  uint32_t target = 0;
};

// Reads the 8-byte IPP message header (version, operation-id, request-id).
// False: the body held fewer than 8 bytes.
inline bool readHeader(BodyStream& bs, Request& out) {
  uint8_t hdr[8];
  size_t got = 0;
  while (got < sizeof(hdr)) {
    int r = bs.read(hdr + got, sizeof(hdr) - got);
    if (r <= 0) return false;       // <0: peer gone / idle guard; 0: body ended
    got += (size_t)r;
  }
  out.opId = (uint16_t)((hdr[2] << 8) | hdr[3]);
  out.reqId = ((uint32_t)hdr[4] << 24) | ((uint32_t)hdr[5] << 16) |
              ((uint32_t)hdr[6] << 8) | hdr[7];
  return true;
}

// Decimal text -> number (for a client that sends job-id as text, which
// the model does not allow but a home-made one might). No digits: false.
inline bool decimal(const char* s, uint32_t& v) {
  if (!*s) return false;
  uint32_t n = 0;
  for (; *s; s++) {
    if (*s < '0' || *s > '9') return false;
    n = n * 10 + (uint32_t)(*s - '0');
  }
  v = n;
  return true;
}

// Reads exactly n bytes. BodyStream::read() returns after the FIRST byte
// it has ("partial return", 2.6.5) - a length field split across two TCP
// segments comes back as 1 byte, then 1 byte. The inline walk tested
// `bs.read(b2, 2) != 2` and gave up there: the rest of the request was
// taken for document data. 0 = got them, -1 = body ended / peer gone.
inline int readExact(BodyStream& bs, uint8_t* buf, size_t n) {
  size_t got = 0;
  while (got < n) {
    int r = bs.read(buf + got, n - got);
    if (r <= 0) return -1;
    got += (size_t)r;
  }
  return 0;
}

// Consumes a value of len bytes: the first cap bytes are kept in keep
// (NUL-terminated, kept = their count), the first four also land in num as
// a big-endian integer (numGot = how many of the four arrived). Values
// longer than cap are consumed and cut, never over-read.
inline int swallow(BodyStream& bs, uint16_t len, char* keep, size_t cap,
                   size_t& kept, uint32_t& num, uint8_t& numGot) {
  uint8_t tmp[32];
  kept = 0; num = 0; numGot = 0;
  while (len) {
    size_t take = len < sizeof(tmp) ? len : sizeof(tmp);
    if (readExact(bs, tmp, take) < 0) return -1;
    for (size_t i = 0; i < take; i++) {
      if (numGot < 4) { num = (num << 8) | tmp[i]; numGot++; }
      if (kept < cap) keep[kept++] = (char)tmp[i];
    }
    len = (uint16_t)(len - take);
  }
  keep[kept] = 0;
  return 0;
}

// Walks the attribute groups up to the end-of-attributes tag (0x03),
// which is consumed. Returns
//    1  end tag reached - the next body byte is the first document byte
//    0  a delimiter tag outside 0x01-0x05 (out of spec): the walk stops
//       and the rest of the body is treated as document data
//   -1  the body ended before the end tag (truncated request)
// Every value is consumed in full; only document-format, job-id and
// job-uri of the operation-attributes group are remembered.
inline int readAttributes(BodyStream& bs, Request& out) {
  bool inOpGroup = true;   // first group after the header is operation-attributes (0x01)
  uint8_t b2[2];
  for (;;) {
    uint8_t tag;
    if (readExact(bs, &tag, 1) < 0) return -1;
    if (tag == 0x03) return 1;                      // end-of-attributes
    if (tag <= 0x0F) {                              // delimiter tags
      if (tag >= 0x01 && tag <= 0x05) { inOpGroup = (tag == 0x01); continue; }
      return 0;                                     // out of spec; bail to data
    }
    // value tag: name-length, name, value-length, value (RFC 8011 3.1.4)
    if (readExact(bs, b2, 2) < 0) return -1;
    uint16_t nlen = (uint16_t)((b2[0] << 8) | b2[1]);
    char name[24]; size_t n; uint32_t dummy; uint8_t dg;
    if (swallow(bs, nlen, name, sizeof(name) - 1, n, dummy, dg) < 0) return -1;
    if (readExact(bs, b2, 2) < 0) return -1;
    uint16_t vlen = (uint16_t)((b2[0] << 8) | b2[1]);
    char val[40]; size_t vlenKept; uint32_t num; uint8_t numGot;
    if (swallow(bs, vlen, val, sizeof(val) - 1, vlenKept, num, numGot) < 0) return -1;
    // name-length 0 = an additional value of the previous attribute (1setOf)
    if (!nlen || !inOpGroup) continue;
    if (!strcmp(name, "document-format")) {
      memcpy(out.docFormat, val, vlenKept + 1);
      out.hasDocFormat = true;
    } else if (!strcmp(name, "job-id")) {
      // integer / enum (0x21 / 0x23): binary, four bytes, big-endian. IPP
      // job ids start at 1 - a 0 names no job and is skipped here.
      uint32_t id = 0;
      if (numGot == 4 && (tag == 0x21 || tag == 0x23)) id = num;
      else if (!decimal(val, id)) id = 0;
      if (id) { out.target = id; out.hasTarget = true; out.targetFromUri = false; }
    } else if (!strcmp(name, "job-uri")) {
      // ".../lp/job/12": the trailing number after the last slash is the id
      const char* slash = strrchr(val, '/');
      uint32_t id;
      if (slash && decimal(slash + 1, id)) {
        out.target = id; out.hasTarget = true; out.targetFromUri = true;
      }
    }
  }
}

// ---- what a job-state query is answered with (Get-Job-Attributes) ----
// The box reports a job COMPLETED the moment its data is accepted (the
// Print-Job answer says so since 2.6.3, on the user's request: "пусть
// телефон думает, что всё ОК"). A poll must never contradict that with
// not-found - the field phone stops polling on 0x0404 and shows
// "ошибка задания".
//   known id            -> its registry state (accepted IPP job: 9)
//   unknown, non-empty  -> 0x0404 is what broke the phone: the id is one
//                          the box no longer remembers (or never issued
//                          - a client counting its own job numbers), so
//                          answer for the id the client asked about
//   nothing known       -> no job was accepted this boot: honest
//                          not-found (a job lost to a reboot is not
//                          "printed")
struct JobAnswer {
  uint32_t id = 0;        // job-id to echo
  uint8_t  state = 0;     // 3 pending / 5 processing / 7 aborted / 9 completed
  bool found = false;     // false: answer client-error-not-found (0x0404)
  bool synthesized = false;  // true: the id was unknown, state assumed
};

// stateOf(id) -> registry state (0 = unknown); anyKnown() -> the registry
// holds at least one job. lastJobId: the job the box accepted last (a
// request that names no job asks about it).
template <class StateOf, class AnyKnown>
inline JobAnswer answerJobQuery(const Request& req, uint32_t lastJobId,
                                StateOf stateOf, AnyKnown anyKnown) {
  JobAnswer a;
  // job-id 0 is outside IPP's 1:MAX range - a client sending it named no
  // job, so the request falls back to the last accepted one.
  uint32_t wanted = (req.hasTarget && req.target) ? req.target : lastJobId;
  if (!wanted) return a;                 // no job to speak of: not-found
  uint8_t st = stateOf(wanted);
  if (st) { a.id = wanted; a.state = st; a.found = true; return a; }
  if (!anyKnown()) return a;             // nothing accepted this boot
  a.id = wanted; a.state = 9; a.found = true; a.synthesized = true;
  return a;
}

}  // namespace ipp
