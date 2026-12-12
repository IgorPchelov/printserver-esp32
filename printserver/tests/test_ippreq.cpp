// Host unit test for IppRequest.h - the REQUEST side of the box's IPP
// subset: the 8-byte message header, the operation attributes the handler
// acts on, and the verdict table a job-state query is answered by.
//
// Reproduces field report 34 (2.6.24, printserver-log4): the phone printed
// every job, and its spooler showed "ошибка задания" after every one. The
// log: Print-Job -> successful-ok, Get-Jobs -> successful-ok,
// Get-Job-Attributes -> client-error-not-found. The request's job-id is an
// IPP integer - four binary bytes - and the inline parser read it as text,
// which is 0; the poll for job 0 found nothing and answered not-found.
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include "IppTestKit.h"

using namespace ippkit;

static int failures = 0;
#define CHECK(cond, msg) do { \
  if (!(cond)) { printf("FAIL: %s (line %d)\n", msg, __LINE__); failures++; } \
  else { printf("ok:   %s\n", msg); } } while (0)

// a small job-state registry for the verdict table (the real one is
// PrintQueue's, covered in test_queue group 18)
struct Reg {
  uint32_t ids[8] = {0};
  uint8_t st[8] = {0};
  int n = 0;
  void add(uint32_t id, uint8_t s) { ids[n] = id; st[n] = s; n++; }
  uint8_t of(uint32_t id) const {
    for (int i = 0; i < n; i++) if (ids[i] == id) return st[i];
    return 0;
  }
  bool any() const { return n > 0; }
};

static ipp::JobAnswer ask(const Buf& body, uint32_t lastJobId, const Reg& reg) {
  Parsed p = parse(body);
  return ipp::answerJobQuery(p.req, lastJobId,
                             [&](uint32_t id) { return reg.of(id); },
                             [&]() { return reg.any(); });
}

int main() {
  // the document: binary bytes, like a PWG raster (built piecewise - the
  // bytes include NULs)
  const std::string doc = std::string("RaS2") + char(0x00) + char(0x01) +
                          char(0x02) + "DOCUMENT-BYTES" + char(0xFF);

  // ---------- group 1: message header ----------
  {
    Parsed p = parse(getJobAttrs(1));
    CHECK(p.hdr, "header: 8 bytes read");
    CHECK(p.req.opId == 0x0009, "header: operation-id 0x0009 (Get-Job-Attributes)");
    CHECK(p.req.reqId == 0x0001002Au, "header: request-id is read big-endian");
    Buf b; b.header(0x0002, 0xFFFFFFFFu);
    Parsed q = parse(b);
    CHECK(q.hdr && q.req.opId == 0x0002 && q.req.reqId == 0xFFFFFFFFu,
          "header: Print-Job, request-id 0xFFFFFFFF");
    b.b.resize(7);                              // one byte short
    CHECK(!parse(b).hdr, "header: 7 bytes is not a header (false)");
    b.b.clear();
    CHECK(!parse(b).hdr, "header: empty body is not a header (false)");
  }

  // ---------- group 2: job-id is an integer (the field bug) ----------
  {
    Parsed p = parse(getJobAttrs(1));
    CHECK(p.walk == 1, "job-id: end-of-attributes reached");
    CHECK(p.req.hasTarget && p.req.target == 1, "job-id: 00 00 00 01 reads as job 1");
    CHECK(!p.req.targetFromUri, "job-id: addressed by job-id, not job-uri");
    // what the 2.6.24 parser saw: the same four bytes as text
    char four[5] = {0, 0, 0, 1, 0};
    CHECK(atoi(four) == 0,
          "job-id: the old String::toInt() read of those bytes is 0 (report 34)");
    Parsed big = parse(getJobAttrs(0x00012345u));
    CHECK(big.req.target == 0x00012345u, "job-id: 32-bit value read whole (74565)");
    Parsed zero = parse(getJobAttrs(0));
    CHECK(!zero.req.hasTarget, "job-id: value 0 names no job");
    Buf e = getJobAttrs(9);
    e.b[e.b.size() - 16] = 0x23;                // the value tag byte (16 from the end)
    Parsed eq = parse(e);
    CHECK(eq.req.hasTarget && eq.req.target == 9, "job-id: enum tag (0x23) is binary too");
  }

  // ---------- group 3: job-uri (the 2.6.2 address form) ----------
  {
    Buf b;
    b.header(0x0009, 5);
    opGroup(b);
    b.attrText(0x45, "job-uri", "ipp://192.168.1.45:631/lp/job/7");
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(p.req.hasTarget && p.req.target == 7, "job-uri: trailing number is the id (7)");
    CHECK(p.req.targetFromUri, "job-uri: addressed by job-uri");
    // both present: the last one wins (a request carries one of the two)
    b.b.pop_back();
    b.attrInt(0x21, "job-id", 7);
    b.u8(0x03);
    Parsed both = parse(b);
    CHECK(both.req.target == 7, "job-id + job-uri: the agreeing pair resolves");
    // no trailing number: no address
    b.b.clear(); b.header(0x0009, 5); opGroup(b);
    b.attrText(0x45, "job-uri", "ipp://192.168.1.45:631/lp/job/");
    b.u8(0x03);
    CHECK(!parse(b).req.hasTarget, "job-uri: no number after the last slash names no job");
    b.b.clear(); b.header(0x0009, 5); opGroup(b);
    b.attrText(0x45, "job-uri", "ipp://192.168.1.45:631/lp/job/7?verbose");
    b.u8(0x03);
    CHECK(!parse(b).req.hasTarget, "job-uri: a query suffix is not a number");
  }

  // ---------- group 4: a request that names no job ----------
  {
    Buf b;
    b.header(0x0009, 5);
    opGroup(b);
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(!p.req.hasTarget, "no target: Get-Job-Attributes without job-id / job-uri");
    CHECK(p.rest.empty(), "no target: nothing follows the end tag");
  }

  // ---------- group 5: Print-Job keeps the document intact ----------
  {
    Buf b;
    b.header(0x0002, 1);
    opGroup(b);
    b.attrText(0x41, "requesting-user-name", "guest");
    b.attrText(0x42, "job-name", "IMG_20261212.jpg");
    b.attrText(0x49, "document-format", "image/pwg-raster");
    b.u8(0x02);                                 // job-attributes-tag
    b.attrInt(0x21, "copies", 1);
    b.attrText(0x44, "sides", "one-sided");
    b.u8(0x03);
    b.raw(doc.data(), doc.size());
    Parsed p = parse(b);
    CHECK(p.walk == 1, "Print-Job: end-of-attributes reached");
    CHECK(p.req.hasDocFormat && !strcmp(p.req.docFormat, "image/pwg-raster"),
          "Print-Job: document-format image/pwg-raster");
    CHECK(p.rest == doc, "Print-Job: the document starts right after the end tag, byte-exact");
    CHECK(p.req.opId == 0x0002, "Print-Job: operation-id");
    // job attributes are not operation attributes: the copies integer is no target
    CHECK(!p.req.hasTarget, "Print-Job: a job-group attribute is not a job address");
    // without document-format the handler applies its own default
    b.b.clear(); b.header(0x0002, 1); opGroup(b); b.u8(0x03); b.raw("PCL!", 4);
    Parsed d = parse(b);
    CHECK(!d.req.hasDocFormat, "Print-Job: no document-format attribute -> none read");
    CHECK(d.rest == "PCL!", "Print-Job: a body without a job group parses too");
    // the format the box refuses (2.6.5 gate)
    b.b.clear(); b.header(0x0002, 1); opGroup(b);
    b.attrText(0x49, "document-format", "application/pdf"); b.u8(0x03); b.raw("%PDF", 4);
    Parsed pdf = parse(b);
    CHECK(pdf.req.hasDocFormat && !strcmp(pdf.req.docFormat, "application/pdf"),
          "Print-Job: document-format application/pdf");
  }

  // ---------- group 6: multi-valued attributes (1setOf) ----------
  {
    Buf b;
    b.header(0x0004, 1);                         // Validate-Job
    opGroup(b);
    b.attrText(0x44, "document-format", "application/octet-stream");
    b.attrText(0x44, "", "image/pwg-raster");    // additional value: empty name
    b.attrText(0x44, "media", "na_letter_8.5x11in");
    b.attrText(0x44, "", "iso_a4_210x297mm");
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(p.walk == 1, "1setOf: additional values are consumed");
    CHECK(p.req.hasDocFormat && !strcmp(p.req.docFormat, "application/octet-stream"),
          "1setOf: the named value is the one read");
    CHECK(p.rest.empty(), "1setOf: the walk ends exactly at the end tag");
  }

  // ---------- group 7: a job-id outside the operation group is no address ----------
  {
    Buf b;
    b.header(0x0009, 5);
    opGroup(b);
    b.u8(0x02);                                 // job-attributes-tag ...
    b.attrInt(0x21, "job-id", 42);              // ... is not the request's target
    b.u8(0x03);
    CHECK(!parse(b).req.hasTarget, "groups: job-id in the job group is ignored");
  }

  // ---------- group 8: truncated requests ----------
  {
    Buf b = getJobAttrs(3);
    b.b.resize(b.b.size() - 3);                 // cut inside the end tag's predecessor
    CHECK(parse(b).walk == -1, "truncated: body ends inside an attribute -> -1");
    Buf h; h.header(0x0009, 5);
    CHECK(parse(h).walk == -1, "truncated: nothing after the header -> -1");
    Buf m = getJobAttrs(3); m.b.resize(9);      // one byte of the group tag...
    CHECK(parse(m).walk == -1, "truncated: one byte after the header -> -1");
  }

  // ---------- group 9: chunked transport, a chunk boundary inside job-id ----------
  {
    Buf b = getJobAttrs(1);
    // the job-id value is the last four bytes before the end tag
    size_t valAt = b.b.size() - 5;
    std::vector<size_t> cuts = {8, valAt + 2};  // after the header; inside the value
    std::vector<uint8_t> wire = chunked(b, cuts);
    Buf w; w.b = wire;
    Parsed p = parse(w, ipp::Framing::CHUNKED, -1);
    CHECK(p.walk == 1, "chunked: end-of-attributes reached across chunk boundaries");
    CHECK(p.req.hasTarget && p.req.target == 1, "chunked: job-id value split by a chunk still reads 1");
    // and the document of a chunked Print-Job
    Buf pj;
    pj.header(0x0002, 1); opGroup(pj); pj.u8(0x03); pj.raw(doc.data(), doc.size());
    Buf w2; w2.b = chunked(pj, {3, 8, pj.b.size() - 4});
    Parsed q = parse(w2, ipp::Framing::CHUNKED, -1);
    CHECK(q.walk == 1 && q.rest == doc, "chunked: Print-Job document is byte-exact");
  }

  // ---------- group 10: out-of-spec delimiter -> data, not an error ----------
  {
    Buf b;
    b.header(0x0002, 1);
    opGroup(b);
    b.u8(0x07);                                 // reserved delimiter tag
    b.raw(doc.data(), doc.size());
    Parsed p = parse(b);
    CHECK(p.walk == 0, "out of spec: a reserved delimiter stops the walk (0)");
    CHECK(p.rest == doc, "out of spec: what follows is handed over as document data");
  }

  // ---------- group 11: long names and values are consumed exactly ----------
  {
    Buf b;
    b.header(0x0002, 1);
    opGroup(b);
    std::string longName(60, 'n');              // longer than the name buffer
    std::string longVal(300, 'v');              // longer than the value buffer
    b.attr(0x41, longName.c_str(), longVal.data(), longVal.size());
    b.attrText(0x41, "job-name", std::string(80, 'j').c_str());
    b.attrText(0x49, "document-format", "application/octet-stream");
    b.u8(0x03);
    b.raw(doc.data(), doc.size());
    Parsed p = parse(b);
    CHECK(p.walk == 1, "long: walk stays aligned past a 60-char name and a 300-byte value");
    CHECK(p.rest == doc, "long: the document still starts at the end tag");
    CHECK(!p.req.hasTarget, "long: nothing in there names a job");
    CHECK(p.req.hasDocFormat && !strcmp(p.req.docFormat, "application/octet-stream"),
          "long: a normal attribute after the long ones is read");
  }

  // ---------- group 12: one byte per read (a length field split by TCP) ----------
  {
    Buf b = getJobAttrs(12);
    RamSource s;
    s.data = b.b;
    s.dribble = true;
    ipp::BodyStream bs(s, ipp::Framing::LENGTH, (long)b.b.size(), 1000);
    ipp::Request req;
    CHECK(ipp::readHeader(bs, req), "split: header read one byte at a time");
    int walk = ipp::readAttributes(bs, req);
    CHECK(walk == 1, "split: attribute walk read one byte at a time");
    CHECK(req.hasTarget && req.target == 12, "split: job-id 12 read across partial reads");
    CHECK(s.pumps > 20, "split: every single-byte read went through a pump");
    // the same through chunked framing
    Buf pj;
    pj.header(0x0002, 1); opGroup(pj); pj.u8(0x03); pj.raw(doc.data(), doc.size());
    RamSource t;
    t.data = chunked(pj, {5, 20, pj.b.size() - 2});
    t.dribble = true;
    ipp::BodyStream cs(t, ipp::Framing::CHUNKED, -1, 1000);
    ipp::Request r2;
    CHECK(ipp::readHeader(cs, r2) && ipp::readAttributes(cs, r2) == 1,
          "split: chunked request read one byte at a time");
    std::string rest;
    uint8_t buf[64];
    for (;;) {
      int r = cs.read(buf, sizeof(buf));
      if (r <= 0) break;
      rest.append((char*)buf, (size_t)r);
    }
    CHECK(rest == doc, "split: chunked document byte-exact one byte at a time");
  }

  // ---------- group 13: job-id sent as decimal text ----------
  {
    Buf b;
    b.header(0x0009, 5);
    opGroup(b);
    b.attrText(0x44, "job-id", "12");           // wrong type for the model, tolerated
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(p.req.hasTarget && p.req.target == 12, "text job-id: \"12\" reads as 12");
    b.b.clear(); b.header(0x0009, 5); opGroup(b);
    b.attrText(0x44, "job-id", "job-12");
    b.u8(0x03);
    CHECK(!parse(b).req.hasTarget, "text job-id: \"job-12\" names no job");
  }

  // ---------- group 14: empty values ----------
  {
    Buf b;
    b.header(0x0009, 5);
    opGroup(b);
    b.attr(0x21, "job-id", "", 0);              // zero-length value
    b.attr(0x49, "document-format", "", 0);
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(p.walk == 1 && !p.req.hasTarget, "empty: a zero-length job-id names no job");
    CHECK(p.req.hasDocFormat && p.req.docFormat[0] == 0, "empty: a zero-length format is read as empty");
  }

  // ---------- group 15: no attributes at all ----------
  {
    Buf b;
    b.header(0x000B, 3);                        // Get-Printer-Attributes
    b.u8(0x03);
    Parsed p = parse(b);
    CHECK(p.hdr && p.walk == 1 && !p.req.hasDocFormat && !p.req.hasTarget,
          "bare: header + end tag parses clean");
  }

  // ---------- group 16: the verdict table of a job-state query ----------
  {
    Reg reg;                                    // nothing accepted this boot
    Buf ask1 = getJobAttrs(1);
    ipp::JobAnswer a = ask(ask1, 0, reg);
    CHECK(!a.found, "verdict: empty registry, no last job -> not-found");
    CHECK(!ask(ask1, 4, reg).found,
          "verdict: an empty registry answers not-found even with a last-job id");

    Reg one; one.add(1, 9);                     // the job of the field log, completed
    a = ask(ask1, 1, one);
    CHECK(a.found && a.state == 9 && a.id == 1 && !a.synthesized,
          "verdict: job 1 asked by binary job-id -> completed (9) from the registry");

    Reg two; two.add(1, 9); two.add(2, 9); two.add(3, 7);
    a = ask(getJobAttrs(3), 2, two);
    CHECK(a.found && a.state == 7 && !a.synthesized,
          "verdict: a job the box refused stays aborted (7)");
    Reg pend; pend.add(5, 3);                   // Create-Job without its document yet
    a = ask(getJobAttrs(5), 5, pend);
    CHECK(a.found && a.state == 3, "verdict: a job still waiting reads pending (3)");

    // the case the old code failed: an id the registry does not hold while
    // the box did accept jobs - answered completed for the id asked about
    a = ask(getJobAttrs(77), 1, one);
    CHECK(a.found && a.synthesized && a.state == 9 && a.id == 77,
          "verdict: unknown id with jobs accepted -> completed (9) for id 77");

    // no address in the request -> the last accepted job
    Buf none;
    none.header(0x0009, 5); opGroup(none); none.u8(0x03);
    a = ask(none, 2, two);
    CHECK(a.found && a.id == 2 && a.state == 9 && !a.synthesized,
          "verdict: no address -> the last accepted job (2)");
    // job-id 0 is no address either
    a = ask(getJobAttrs(0), 2, two);
    CHECK(a.found && a.id == 2 && a.state == 9,
          "verdict: job-id 0 -> the last accepted job (2)");
    // by job-uri
    Buf uri;
    uri.header(0x0009, 5); opGroup(uri);
    uri.attrText(0x45, "job-uri", "ipp://192.168.1.45:631/lp/job/3");
    uri.u8(0x03);
    a = ask(uri, 2, two);
    CHECK(a.found && a.id == 3 && a.state == 7, "verdict: job-uri addresses job 3 (aborted)");
  }

  // ---------- group 17: the field log of report 34, request by request ----------
  {
    // registry states as 2.6.24 left them right after Print-Job: the
    // handler wrote 9, endJob() wrote 3 over it, the engine 5 over that.
    // With the job KNOWN, only the id resolution was missing.
    Reg reg; reg.add(1, 9);
    // 1. Get-Jobs: answers from the registry (no target needed)
    Buf gj;
    gj.header(0x000A, 7); opGroup(gj); gj.u8(0x03);
    Parsed g = parse(gj);
    CHECK(g.hdr && g.walk == 1 && g.req.opId == 0x000A, "log: Get-Jobs parses");
    // 2. Get-Job-Attributes for job 1 - the request that got 0x0404
    Parsed p = parse(getJobAttrs(1));
    ipp::JobAnswer a = ipp::answerJobQuery(
        p.req, 1, [&](uint32_t id) { return reg.of(id); }, [&]() { return reg.any(); });
    CHECK(a.found && a.state == 9 && !a.synthesized,
          "log: Get-Job-Attributes (job 1) -> completed (9), not not-found");
    // 3. the same when the phone's own numbering does not match the box's
    Parsed q = parse(getJobAttrs(1001));
    ipp::JobAnswer b = ipp::answerJobQuery(
        q.req, 1, [&](uint32_t id) { return reg.of(id); }, [&]() { return reg.any(); });
    CHECK(b.found && b.state == 9 && b.synthesized && b.id == 1001,
          "log: an id the box never issued -> completed for that id");
  }

  printf(failures ? "\n%d FAILURES\n" : "\nALL IPP REQUEST TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}
