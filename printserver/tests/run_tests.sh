#!/bin/sh
# Host unit tests (no hardware needed)
#   test_pwg     - PWG-raster -> PCL converter (PwgToPcl.h)
#   test_queue   - spool queue logic (PrintQueue.cpp) on a REAL littlefs
#                  in RAM (host_littlefs/ shim, littlefs v2.9 vendored)
#   test_ippbody - IPP transport body reader (IppBody.h): Content-Length
#                  and chunked decode, truncation flags (the 2.4.0 fix for
#                  Android chunked requests mis-parsed off the raw socket)
#   test_ippreq - IPP request side (IppRequest.h, 2.6.25): message header,
#                  job-id as a binary integer / job-uri, document kept
#                  byte-exact, verdict table of a job-state query (the
#                  "ошибка задания" fix of field report 34)
#   test_scroll  - OLED ping-pong scroll trajectory (StatusDisplay.cpp linked
#                  against the host_syntax stubs)
#   test_web     - web panel page builders (WebPages.h): OTA /update page,
#                  one-endpoint-per-row table, POST /update refusal rules
#   syntax       - g++ -fsyntax-only of every firmware module via stubs
#                  (host_syntax/), so .ino edits are compile-checked too
cd "$(dirname "$0")"
rc=0

echo "== PWG decoder tests =="
g++ -std=c++17 -w -I. -Iarduino_shim -o test_pwg test_pwg.cpp && ./test_pwg || rc=1

echo "== PrintQueue tests (real littlefs in RAM) =="
g++ -std=c++17 -w -I. -Ihost_littlefs -o test_queue \
    test_queue.cpp ../PrintQueue.cpp ../IppBody.cpp host_littlefs/glue.cpp \
    -x c host_littlefs/littlefs/lfs.c \
    -x c host_littlefs/littlefs/lfs_util.c -x none || rc=1
{ ./test_queue > test_queue.out 2>&1; qst=$?; \
  grep -v "littlefs/lfs.c:.*error:" test_queue.out; [ $qst -eq 0 ] || rc=1; }

echo "== Print engine tests (2.6.19): engine + queue + decoder + fake port =="
g++ -std=c++17 -w -I. -I.. -Ihost_littlefs -Ihost_syntax/stubs -o test_engine \
    test_engine.cpp ../PrintQueue.cpp host_littlefs/glue.cpp \
    -x c host_littlefs/littlefs/lfs.c \
    -x c host_littlefs/littlefs/lfs_util.c -x none || rc=1
{ ./test_engine > test_engine.out 2>&1; est=$?; \
  grep -v "littlefs/lfs.c:.*error:" test_engine.out; [ $est -eq 0 ] || rc=1; }

echo "== IPP transport body tests =="
g++ -std=c++17 -w -I. -o test_ippbody \
    test_ippbody.cpp ../IppBody.cpp && ./test_ippbody || rc=1

echo "== IPP request-side tests (2.6.25) =="
g++ -std=c++17 -w -I. -o test_ippreq \
    test_ippreq.cpp ../IppBody.cpp && ./test_ippreq || rc=1

echo "== OLED scroll trajectory tests =="
g++ -std=c++17 -w -I. -I.. -Ihost_syntax/stubs -o test_scroll \
    test_scroll.cpp ../StatusDisplay.cpp ../ParallelPort.cpp \
    ../NetService.cpp host_syntax/stubs/stub_globals.cpp && \
    ./test_scroll || rc=1

echo "== LPT status classification tests (2.4.16) =="
g++ -std=c++17 -w -I. -I.. -Ihost_syntax/stubs -o test_lptstatus \
    test_lptstatus.cpp ../ParallelPort.cpp && \
    ./test_lptstatus || rc=1

echo "== Web panel page tests =="
g++ -std=c++17 -w -I. -I.. -Ihost_syntax/stubs -o test_web \
    test_web.cpp && ./test_web || rc=1

echo "== LogRing (web debug log) tests =="
g++ -std=c++17 -w -I. -I.. -o test_logring \
    test_logring.cpp && ./test_logring || rc=1

echo "== Boot ledger / boot gate tests (2.5.3) =="
g++ -std=c++17 -w -I. -I.. -o test_bootledger \
    test_bootledger.cpp && ./test_bootledger || rc=1
g++ -std=c++17 -w -I. -I.. -Ihost_syntax/stubs -o test_bootgate \
    test_bootgate.cpp ../BootGate.cpp host_syntax/stubs/stub_globals.cpp && \
    ./test_bootgate || rc=1

echo "== firmware syntax check =="
for f in printserver.ino ParallelPort.cpp PrintQueue.cpp NetService.cpp \
         StatusDisplay.cpp StatusLed.cpp IppBody.cpp BootGate.cpp; do
  g++ -std=c++17 -fsyntax-only -I host_syntax/stubs -x c++ "../$f" || rc=1
done
echo "syntax check done (no output above = clean)"

exit $rc
