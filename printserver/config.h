/*
 * config.h - central pin & feature configuration for the ESP32-S3 LPT print server.
 *
 * Hardware: ESP32-S3-DevKitC-1 N16R8 (16MB flash, 8MB PSRAM, octal PSRAM).
 * Printer:  ANY Centronics/IEEE-1284 compatibility-mode parallel printer
 *           (PCL-compatible laser printers work best). No model-specific
 *           logic anywhere in the firmware.
 * Display:  OLED 0.91" 128x32 I2C (SSD1306).
 *
 * This file is part of a port of gianluca-nitti/printserver-esp8266 (GPLv3).
 */
#pragma once

#include <Arduino.h>

// ---------------------------------------------------------------- Version
// CONVENTION (user request): every change to the firmware bumps this - the
// web panel (index page first status row, /wifi footer, /update page) shows
// it, so anyone can tell which build a flashed box is running. Minor for
// notable features, patch for small tweaks/fixes.
#define FIRMWARE_NAME    "ESP Print Server"
#define FIRMWARE_VERSION "2.6.23"
// 2.5.3 (field report 6 + its 2.5.2 serial log): BOTH crashes of the
// 2.5.x line were bugs of OURS, found by disassembling the shipped ELFs.
// The board and its PSRAM were never at fault - the "silicon-level PSRAM
// misbehaviour" suspect of 2.5.2 is withdrawn.
// (1) 2.5.1: the /log handler copied the ring into an 8193-byte array on
// the Arduino loop task's stack. That stack is 8192 bytes
// (CONFIG_ARDUINO_LOOP_STACK_SIZE) and the panel polls /log every 2 s:
// the first poll after WiFi came up overflowed the stack, and the open
// browser tab repeated the request after every reboot - the "boot loop"
// with the LED reaching CONNECTED each time. /log is now STREAMED in
// 256-byte pieces; nothing bigger than a line goes onto that stack.
// (2) 2.5.2: psramVerify() read PSRAM at SOC_EXTRAM_DATA_LOW
// (0x3D000000). The core registers an 8 MiB PSRAM at 0x3E000000 - size =
// 0x3D800000 (esp_spiram_add_to_heapalloc in the shipped image is
// literally `l32r 3E000000; sub`), so the probe hit unmapped space:
// cache error, a panic handler that can only spin (the watchdog's
// Saved PC 0x4201bedf is the `j self` at panic_handler.c:148), then the
// task-watchdog reset. The raw probe is gone. PSRAM is now tested only
// through stages the heap really handed out: PrintQueue::selfTestRamSpool
// () writes an address-dependent pattern into every word of every stage
// and then reads it all back - two stages aliasing one cell, stuck bits
// or missing ranges fail here (slot/offset/want/got in the log). A failed
// test drops the RAM spool for that boot; the box prints from flash.
// (3) The 2.5.2 "boot watchtower" never worked: it counted boots in
// RTC_DATA_ATTR variables, which the start-up code restores from flash at
// EVERY boot (the field log read "#1" each time), and its downgrade flag
// was set only AFTER queue.begin() had already taken the stages.
// Replaced by BootLedger.h: a CRC-protected record in RTC_NOINIT memory
// (kept across every reset except power loss) holding the stage and the
// uptime of the boot that wrote it. The next boot logs how the previous
// one ended ("ОБОРВАЛАСЬ: стадия ..., N мс"). Two crash-ends in a row
// switch the box to SAFE MODE: PSRAM is not added to the heap at all
// (BootGate.cpp holds back the IDF's registration and decides at the
// start of setup(), where esp_reset_reason() is already valid - the
// first 2.5.3 build decided inside the IDF hook and would have read
// ESP_RST_UNKNOWN there, i.e. counted EVERY boot as a crash), and the
// spool runs flash-direct - the configuration 2.4.17 proved here. A
// power cycle empties the ledger and a reboot from the panel clears the
// count, so the next boot tries PSRAM again.
// The device information (tech header) stays the FIRST thing in every
// /log response: the panel's "Сохранить журнал" button saves exactly that
// response into a file, so the saved log starts with the device data
// (user request) - and it now carries the flight-recorder lines too.
// 2.5.1 (field report 5, log5 ON 2.5.0 - the PSRAM never engaged): the
// 1 837 696 B job died as "DENIED (truncated transfer)" AGAIN, and the
// log had neither the "[q] ОЗУ-спул" banner nor any "больше ОЗУ-спула"
// refusal - the RAM spool was never installed. Root cause found by
// disassembling the shipped firmware ELF: psramFound() was literally
// `movi a2,0; ret` - a stub. The stock board manifest
// esp32-s3-devkitc-1 is DevKitC-1-N8 "No PSRAM": no BOARD_HAS_PSRAM, no
// arduino.memory_type - the core compiled esp32-hal-psram.c's #else
// branch, psramInit() was never linked, and no qio_opi flag in
// platformio.ini can fix that (it only selects the SDK libs). Fix: a
// custom board manifest in the project (boards/esp32-s3-n16r8-printserver
// .json, modelled on the 4d_systems R8N16 one): qio_opi memory type,
// BOARD_HAS_PSRAM, 16 MB flash, esp32_s3r8n16 variant. Rebuilt and
// verified the same way: psramFound() now reads the real spiramDetected
// flag. Second finding in the same log: the boot banner was MISSING
// from /log because the 4 KB ring had already evicted it - /log now
// PREPENDS a tech header on every fetch (version, chip, PSRAM, heap,
// spool mode; user request "в начале лога нужна вся техническая
// информация") and the ring is 8 KB. The stage grew 1536->1792 KiB
// (log5's raster is 1 837 696 B = 1794.6 KiB - it would have been
// REFUSED by the old stage even with PSRAM working), with a fallback
// ladder (4/3/2/1 stages) when the PSRAM heap is partly consumed. The
// "[dbg] приём/печать" pulses now name the RAM mode; the OLED "Загрузка"
// numerator is zeroed at every finalize (the frozen "0 байт" after a
// DENIED job). The raw 9100 path honours ramRefused like IPP does.
// 2.5.0 (field report 3, RAM-FIRST SPOOL): the ~1 MB Android jobs STILL
// died as "DENIED (truncated transfer)" ON 2.4.17 - the FS-walk cache was
// not the remaining bottleneck. Measured host-side against the same
// vendored littlefs with datasheet erase timings: a 1 MiB spool file
// costs ~291 block erases = ~8.9 s of pure flash time (~115 KiB/s
// ceiling); the phone's IPP client tolerates ~10 s of a stalled TCP
// window, then RSTs. Erase latency IS the receive path when every
// chunk hits flash. Jobs now land in a PSRAM stage (4 x 1536 KiB =
// 6 MiB of the 8 MiB octal PSRAM, memcpy speed) and reach LittleFS
// exactly once, at endJob(), AFTER the client is answered - one home
// per job (RAM while receiving, flash once finalized), the reader is
// the unchanged 2.4.17 file reader. Jobs over the stage are refused
// honestly ("больше ОЗУ-спула" in the [ipp] line) instead of half-
// landing. No PSRAM on the board: stageCap_=0, the flash-direct
// 2.4.17 spool runs unchanged. Boot banner states which mode is live:
// "[q] ОЗУ-спул: 1536 КБ x 4 слота (приём без записи на флэш)".
// Host suite 2180 ok / 0 fail (queue +7: RAM round-trip, oversize
// refusal + recovery, cancel-mid-RAM, stage reuse x3, flash-direct
// no-PSRAM sanity; jobId live without a flash writer).
// 2.4.17 (field report 2): three field symptoms, three roots. (а)
// ANDROID PRINTS CAME OUT INVERTED (white<->black): CUPS raster 1-bit
// convention is 1=white/0=black, PCL raster wants 1=dot - finishLine()
// copied bytes verbatim and SET no bits for dark pixels, so every white
// input bit printed a dot. The row is now built in PCL convention
// (1=dot) directly: black_1 bytes inverted, 8/24-bit paths set the bit
// for dark. (б) PAPER-OUT READ AS "ошибка принтера": the ERROR node at
// its empty-socket divider level reads LOW even WITH the printer, and
// 2.4.16 checked it before PE - PE now outranks ERROR (it is HIGH-active,
// no divider can fake it), and ERROR only aborts accepting/writes on a
// port that has seen SELECT/BUSY life. (в) ~1 MB ANDROID JOBS DIED AS
// "DENIED (truncated transfer)": PrintQueue::write() walked the WHOLE
// littlefs metadata tree per chunk (lfs_fs_size), multi-second stalls
// -> the phone's IPP client timed out and RST; free space is now an
// accounting cache (real walk at most 1 s, re-walked near the full
// floor, decremented per stored byte), flush 4->32 KB. Host suite:
// 2173 ok / 0 fail.
// 2.4.16 (field report): divider pack (10k/20k) installed on all five
// status lines, NO printer on the DB25 - the 20k legs beat the weak ~45k
// internal pull-ups on the LOW-active lines, ERROR read ~1.0 V = LOW, and
// rawStatus() checked ERROR first: the box said "ошибка принтера" about
// an empty connector (lifting the dividers' GND wire let the pull-up win
// and it flipped to "принтер не подключен" - the user's two observations,
// both explained by the same root). Fix: an ERROR assertion only counts
// as a real error when the port has ever seen life on a HIGH-active line
// (SELECT/BUSY/PE sticky in wiredMask); an otherwise dead port reports
// UNKNOWN ("не подключен"). Host-pinned by tests/test_lptstatus.cpp.
// 2.4.15: OLED progress lines (user request): "Печать NN%" while the
// engine feeds the printer (unknown total -> the honest fed-byte count;
// paper-out/error/offline texts still win), "Загрузка А из Б" while a job
// arrives when the transport promised its size (IPP Content-Length; raw
// 9100 announces nothing -> "Загрузка А..."). The wording lives in the
// host-pinned StatusDisplay::progressText() next to scrollShift().
// 2.4.14: LittleFS now mounts by the real partition label "storage" - the
// default-label begin(true) hunted a "spiffs"-labeled slice, found none and
// silently left the FS unmounted (2.4.13 field report: "File system is not
// mounted" spam ~every 7 ms, spool dead). First boot with 2.4.14 formats the
// blank storage slice and mounts it; mount failure now logs an explicit
// error line instead of failing silently.
// 2.4.13: onboard RGB dimmer (user request "чуть меньше"): StatusLed::raw()
// now scales WS2812 channels /4 (~25%) instead of /3 (~33%) - the DevKitC-1
// diffused LED still reads its blink patterns in daylight but the steady
// green CONNECTED no longer lights up a dark room. One-line change, no
// behaviour otherwise.
// 2.4.12: the 2.4.11 disk-full guard ran freeBytes() (a full LittleFS
// walk over flash) on EVERY writeByte() call - and the raw socket pump fed
// bytes one by one, so a 512-byte chunk paid 512 filesystem walks. The
// receive rate collapsed ~150x vs 2.4.10 (field log: the [dbg] pulse grew
// by exactly 512 B per 2 s, "Загрузка данных" forever, Windows printing
// "ошибки печати" retries, a hot MCU - the walk IS flash traffic).
// writeByte() is deleted; the raw pump now makes ONE chunked queue.write()
// per socket read, and the guard runs once per chunk. Same crash safety,
// full line speed.
// 2.4.11: two field bugs closed:
// (1) IntegerDivideByZero CRASH when the spool filled to the last block
//     (1404/1408 KiB, a ~1.41 MiB Windows job; backtrace decoded from the
//     device ELF: writeByte -> File::write -> fwrite -> lfs_file_write ->
//     lfs_ctz_extend -> lfs_alloc - a div-by-zero INSIDE littlefs on a
//     completely full FS). QUEUE_FREE_MARGIN alone did not stop it: the
//     job walked past the margin into the last block. Now the writers
//     (writeByte/write) refuse bytes at WRITE_HEADROOM above empty, the
//     raw pump and the IPP spool loop STOP draining the client the moment
//     writerFailed() latches, endJob() discards the truncated job, the
//     socket closes cleanly - no reboot, no infinite Windows retry loop.
// (2) "1.0 МБ из 304 КБ (356%)" right after a perfect print: at job
//     completion pwgActive dropped first and the numerator flipped from
//     the INPUT position to the ~6x-inflated PCL OUTPUT count while the
//     denominator stayed the job size. engineDoneBytes() now latches the
//     input value at completion: the row reads 100% and stays there.    // 2.4.10: THE socket-hang root found:
                                    //      a raw slot was skipped WHOLE by
                                    //      `if (!rawActive[i] || !rawClients[i])
                                    //      continue;` - WiFiClient's operator
                                    //      bool() is the CACHED _connected flag
                                    //      and lwip flips it to false the moment
                                    //      the peer sends FIN. Android prints
                                    //      via JetDirect semantics: shutdown(WR)
                                    //      after the last byte, socket kept
                                    //      half-open for the server's close. From
                                    //      that instant EVERY 2.4.6..2.4.9 build
                                    //      skipped the slot entirely: no av>0
                                    //      branch, no connected() branch, and
                                    //      (2.4.9) not even the "unconditional"
                                    //      reaper - it sat behind the SAME guard.
                                    //      Field logs of both releases: "приём:
                                    //      байт=484" repeating for minutes, no
                                    //      finalize line, badge stuck on
                                    //      "ПРИЁМ ДАННЫХ". The guard now only
                                    //      RECORDS the death (rawDead[i]); ONE
                                    //      reaper ends the slot - peer gone OR
                                    //      30 s idle - with endJob(false):
                                    //      FINALIZED, closed, printed. Progress
                                    //      for PWG jobs now quotes the INPUT
                                    //      position (PwgToPcl::inputFed()) - the
                                    //      PCL output inflates ~6x over the
                                    //      compressed raster and "1.0 МБ из
                                    //      309 КБ (350%)" read as a bug while
                                    //      the conversion was at 58% of the
                                    //      input; "почему код по-разному
                                    //      отрабатывает" answered in README #39.
                                    //      2.4.8 fix moved rawLastByte off
                                    //      available()>0 but left the
                                    //      timeout CHECK in the else-chain
                                    // AFTER the av>0 branch - a Windows
                                    // stack that keeps available()>0
                                    // forever (readable-but-empty, socket
                                    // held open, JetDirect close semantics)
                                    // starved the reaper of ANY evaluation:
                                    // the field log showed "приём: байт=484"
                                    // repeating for minutes with no
                                    // FINALIZED line. The idle check now
                                    // runs on EVERY pass regardless of
                                    // available(). (b) Panel buttons
                                    // (user request): "Сохранить журнал"
                                    // downloads the log as a .txt file,
                                    // "Перезагрузить ESP" hits POST /reboot
                                    // (refused while printing). (c) Print
                                    // progress "напечатано A из Б (N%)"
                                    // replaces the cryptic printed-bytes row
                                    // (user request). (d) RAW job story:
                                    // spool lines [raw] now show byte
                                    // counts - a socket job that arrived
                                    //      2.4.8 (kept): the reaper timestamp
                                    //      moves only on bytes read() actually
                                    //      returned; the web log ring (LogRing.h,
                                    //      /log, "Журнал" section); fmtBytes()
                                    //      units; the payload/spool row; the 20 us
                                    //      quiet-port gap; delay(1) skipped while
                                    //      PRINTING/RECEIVING.
                                    // 2.4.7 (kept): QUIET-PORT FAST PATH
                                    //      (LPT_QUIET_STREAK = 8, any BUSY
                                    //      edge restores IEEE 1284) and
                                    //      RECEIVE VISIBILITY: while
                                    //      RECEIVING the web badge + the
                                    //      new 2 s "[dbg] приём: байт=N"
                                    //      pulse show bytes ARRIVING at
                                    //      the spool (recvBytes), not
                                    //      printBytes (a slow Windows
                                    //      socket drip showed "0 байт"
                                    //      and looked dead - the field
                                    //      log's 168 KB WAS spooling all
                                    //      along, flash 184320 B). Web
                                    //      spool row: PAYLOAD bytes (sum
                                    //      of /q job files), 0 and HIDDEN
                                    //      on an idle box - the old row
                                    //      showed whole-partition LittleFS
                                    //      blocks ("16384 Б занято из 8064
                                    //      КБ" on an EMPTY box, numbers
                                    //      the user had to interpret).
                                    // 2.4.6: RAW 9100 idle-timeout FIX -
                                    //      the 2.4.5 branch called
                                    //      endJob(i, true) = CANCEL: every
                                    //      socket print from a PC (Windows
                                    //      holds the 9100 connection open
                                    //      waiting for the server to close,
                                    //      JetDirect semantics) was silently
                                    //      DISCARDED after the 30 s idle gap
                                    //      - q=0, printed 0, spool back to
                                    //      the empty floor; the user's field
                                    //      log. Now the timeout FINALIZES
                                    //      the spooled job (endJob(false)):
                                    //      the data is complete on disk and
                                    //      prints. "Печатано байт" resets at
                                    //      every job boundary (was a
                                    //      lifetime total across jobs - the
                                    //      36641 field-report number carried
                                    //      earlier jobs). Printer naming
                                    //      un-confused (user decision): ONE
                                    //      name "ESP32 WiFi_to_LPT" for
                                    //      both advertised services, the
                                    //      "(IPP)"/"(socket)" suffixes and
                                    //      per-service mDNS instance-name
                                    //      code dropped - two protocols,
                                    //      one printer, one name; the web
                                    //      title no longer says "(IPP)".
                                    //      Dead code removed (legacy
                                    //      blocking writeByte path and its
                                    //      feedByteToLpt wrapper, cleanupStale,
                                    //      unused getters/config defines).
                                    // 2.4.5: the 2.4.4 drain stage
                                    //      "completed" PWG jobs on a
                                    //      TIME-SLICE boundary (n==512)
                                    //      with the ring empty and the
                                    //      input file thousands of bytes
                                    //      from EOF - the spool file was
                                    //      never removed and the engine
                                    //      re-took the SAME job forever
                                    //      (field log: converting ->
                                    //      complete pair cycling 9115x,
                                    //      q=1, печать навсегда). Drain
                                    //      now runs ONLY at genuine input
                                    //      EOF. RAW 9100 idle timeout
                                    //      30 s (Windows holds the socket
                                    //      open waiting for the server
                                    //      to close - JetDirect
                                    //      semantics; the endless
                                    //      "Загрузка данных" ends in
                                    //      half a minute, not five
                                    //      minutes). OLED: queued-jobs
                                    //      digit top-right (user
                                    //      request: "хочется видеть, что
                                    //      в очереди еще что-то
                                    //      осталось"). mDNS: per-service
                                    //      UUIDs + note= dropped (the
                                    //      UUID-less _pdl-datastream row
                                    //      merged with the _ipp row in
                                    //      Android's picker and the
                                    //      entry flickered out).
                                    // 2.4.4: field report follow-up -
                                    //      PWG jobs never COMPLETED: the
                                    //      drain pump only ran inside
                                    //      while(hasData()) and at input-EOF
                                    //      nobody pumped the epilogue (form
                                    //      feed) out; job hung "printing"
                                    //      forever (q=1). Drain now runs
                                    //      after the byte loop; page
                                    //      completion + [pwg] job complete
                                    //      line when the ring empties. Byte
                                    //      acceptance: a port that latches
                                    //      neither BUSY nor ACK (emulator)
                                    //      is accepted after 1 ms instead of
                                    //      burning 10 ms per byte (the page
                                    //      crawled; user rebooted). mDNS TXT
                                    //      for Android discovery: adminurl/
                                    //      pdl_datastream/ty/product/usb_MFG
                                    //      added - the validator used to
                                    //      drop the entry moments after it
                                    //      flashed in the picker. Web: big
                                    //      state badge + 3 s self-refresh
                                    //      while printing; OLED: readable
                                    //      10x10 printer icon with growing
                                    //      page (the 6x6 flicker was
                                    //      unreadable); [dbg] progress every
                                    //      2 s during printing.
                                    // 2.4.3: the PWG path (EVERY Android
                                    //      job) still froze the box: the
                                    //      decoder wrote to LPT blocking
                                    //      (120 s budget/byte). PwgToPcl now
                                    //      emits into a ring buffer and a
                                    //      pump() drains it under a 20 ms
                                    //      per-byte budget (OK/HOLD/FAIL
                                    //      sink contract) - loop() returns
                                    //      to web/mDNS/OLED between slices;
                                    //      INIT recovery rate-limited to 1
                                    //      per 10 s (was a reset storm);
                                    //      _ipp instance name set via IDF
                                    //      per-service call (Android never
                                    //      showed "(IPP)");
                                    // 2.4.2: non-blocking print engine - a
                                    //      busy/hung printer no longer
                                    //      freezes loop() for 120 s PER BYTE
                                    //      (web UI dead, mDNS dead, box
                                    //      "hung" - field report): writeByte
                                    //      gets a 20 ms budget, the byte is
                                    //      pushed back and retried after the
                                    //      panel (web/OLED/LED) is serviced;
                                    //      OLED activity icon is now the
                                    //      classic /-\| spinner (old random
                                    //      bars read as noise);
                                    // 2.4.1: Print-Job regression fix - the
                                    //      slot-open code sat inside a
                                    //      `slot >= 0` guard (a catch-22), so
                                    //      EVERY Print-Job was answered with
                                    //      server-error-not-accepting-jobs on
                                    //      a perfectly healthy empty box;
                                    //      capacity now taken BEFORE parsing,
                                    //      same path as Create-Job, refusal
                                    //      reason in the log. Plus: WiFi modem
                                    //      sleep disabled (mDNS answers lost -
                                    //      the Android printer list flickered:
                                    //      "shows for a second, then gone");
                                    //      Get-Job-Attributes answers from a
                                    //      live job-state registry (pending /
                                    //      processing / completed) instead of
                                    //      unknown-job (Android notification
                                    //      flipped to failed while the job
                                    //      sat in the spool);
                                    // 2.4.0: Android-print fix round -
                                    //      IPP body (header AND attribute
                                    //      walk AND document) now read
                                    //      through one BodyStream so chunked
                                    //      Transfer-Encoding is decoded
                                    //      everywhere (Android/curl jobs
                                    //      used to mis-parse and retry);
                                    //      Create-Job/Send-Document/Get-Jobs/
                                    //      Get-Job-Attributes/Cancel-Job
                                    //      supported (the two-step flavour
                                    //      Android actually uses), 0x0506 on
                                    //      a full spool; raw 9100 lazy spool -
                                    //      probe connections no longer open
                                    //      .tmp files / claim "Загрузка
                                    //      данных" on the OLED; per-service
                                    //      mDNS names "(IPP)"/"(socket)";
                                    //      every IPP answer logs its status
                                    //      code; empty request lines logged
                                    //      as port probes; bin filename
                                    //      carries the version;
                                    // 2.3.0: reboot policy - begin() purges the
                                    //      whole queue (no stale jobs after power-up),
                                    //      [ipp]/[raw]/[q] serial logs for connections
                                    //      and verdicts (a job that never arrived is
                                    //      now visible in the monitor);
                                    // 2.2.3: panel flash row renamed to
                                    //      "Занято во флэше (spool)" - it shows
                                    //      whole-partition usage, not queue payload;
                                    // 2.2.2: IPP review round (panel alive during
                                    //      IPP transfers, real job-id/job-uri);
                                    // 2.2.1: version shown on the web panel;
                                    // 2.2.0: web OTA update + endpoint column layout

// ---------------------------------------------------------------- Hostname / names (generic, model-agnostic)
// 2.6.6 (field report 15): the hostname IS the mDNS instance name phones
// display for the box ("ESPPrint-9d68" in the user's list while the TXT
// ty said "ESP32 WiFi_to_LPT" - TWO different-looking printers for ONE
// box, and the user reasonably treated them as two devices). The prefix
// now matches PRINTER_NAME so instance == ty == printer-name everywhere:
// one box, one name, in every list, on every phone.
#define HOST_NAME_PREFIX  "ESP32-WiFi-to-LPT"   // hostname/mDNS prefix; full: ESP32-WiFi-to-LPT-XXXX.local
// ONE printer, ONE name (2.4.6, user decision): the box advertises two
// PROTOCOLS (_ipp._tcp for Android/CUPS printing and _pdl-datastream._tcp
// for the raw 9100 socket), but they are two DOORS into the same physical
// printer - not two printers. The 2.4.x "(IPP)"/"(socket)" suffixes came
// from a misunderstanding (the user's phone showed two same-named entries
// during a glitch and the suffixes were asked for to tell them apart);
// they complicated the code (per-service mDNS instance names via the raw
// IDF API, because the Arduino wrapper can only set one global instance)
// and muddied the naming: the WEB page title also said "(IPP)" although
// the web panel has nothing to do with the IPP protocol. Both services
// now advertise PRINTER_NAME verbatim; Android keys entries by service
// TYPE (_ipp vs _pdl-datastream), not by instance name, so the two rows
// in its printer list are still distinguishable - and both resolve to
// the same box and the same LPT port either way.
#define PRINTER_NAME        "ESP32 WiFi_to_LPT"             // _ipp/_pdl-datastream instance + IPP printer-name
#define PRINTER_INFO        "ESP32 WiFi_to_LPT print server"// IPP printer-info (description)
#define AP_SSID_PREFIX    "ESPPrintServer-"    // + chip id suffix

// ---------------------------------------------------------------- LPT pins (Centronics / DB25)
// Data lines D0..D7 (DB25 pins 2..9). ESP32-S3 GPIO are 3.3V only.
// Most parallel printers have 5V TTL inputs: drive D0..D7 / STROBE directly
// from ESP32-S3 (3.3V CMOS HIGH is read as TTL HIGH), and level-shift the
// printer's 5V outputs (BUSY/ACK/PE/SELECT/ERROR) DOWN to 3.3V with a
// resistor divider (see README wiring table).
//
// Pin map chosen to avoid: strapping pins 0/3/45/46, flash SPI 26-32,
// PSRAM octal 33-37, USB pins 19/20, I2C for OLED (8/9).
#define PIN_LPT_D0        4
#define PIN_LPT_D1        5
#define PIN_LPT_D2        6
#define PIN_LPT_D3        7
#define PIN_LPT_D4        10
#define PIN_LPT_D5        11
#define PIN_LPT_D6        12
#define PIN_LPT_D7        13
#define PIN_LPT_STROBE    14   // DB25 pin 1, inverted: LOW = data valid
#define PIN_LPT_ACK       15   // DB25 pin 10, input, LOW pulse = byte accepted
#define PIN_LPT_PE        16   // DB25 pin 12, input, HIGH = paper empty
#define PIN_LPT_SELECT    17   // DB25 pin 13, input, HIGH = printer online
#define PIN_LPT_ERROR     18   // DB25 pin 15, input, LOW = printer error
#define PIN_LPT_BUSY      21   // DB25 pin 11, input, HIGH = printer busy
// Control outputs (optional wiring):
#define PIN_LPT_INIT      38   // DB25 pin 16, output, LOW pulse >=50us resets printer
#define PIN_LPT_SELECTIN  39   // DB25 pin 17, output, must be LOW for printer to accept data
#define PIN_LPT_AUTOFD    40   // DB25 pin 14, output, LOW = auto linefeed (unused, tied high)

// Status-line detection is built into ParallelPort::begin()/poll() (the
// self-healing wiredMask): nothing to configure here.

// ---------------------------------------------------------------- OLED (I2C)
#define PIN_OLED_SDA      8
#define PIN_OLED_SCL      9
#define OLED_ADDR         0x3C
#define OLED_W            128
#define OLED_H            32

// ---------------------------------------------------------------- Button
// BOOT button of the ESP32-S3-DevKitC-1 (wired to GPIO0). Hold it while
// powering on - or any time later - to force the configuration AP.
#define PIN_BTN           0   // BOOT button on DevKitC-1 (GPIO0, has external pull-up)
#define BTN_HOLD_MS       3000UL  // hold this long to force AP mode

// ---------------------------------------------------------------- LEDs
// Status indication that does not depend on the OLED (user request: the
// box must stay readable even with a dead/unfitted display).
#define PIN_LED_RGB       48  // onboard WS2812 RGB LED of the DevKitC-1: GPIO48
                              // on N16R8 boards (octal PSRAM, the boards this
                              // project targets). On quad-PSRAM revisions the
                              // RGB sits on GPIO38 - unusable here, that pin
                              // drives LPT INIT. 255 = no WS2812 fitted.
#define PIN_LED_WIFI      2   // optional simple LED (anode to GPIO2 via ~470R,
                              // cathode to GND), mirrors the RGB patterns as
                              // on/off blinks; 255 = not wired. Kept for the
                              // original wiring docs of this project.

// ---------------------------------------------------------------- Timings (microseconds) - IEEE 1284 compatibility mode
#define T_DS_SETUP_US     1    // data setup before STROBE falling (>=0.5 us)
#define T_STROBE_LOW_US   2    // STROBE low pulse width (>=0.5 us, typ 1..5)
#define LPT_BYTE_BUDGET_MS    20UL // per-byte write budget in the non-blocking
                                    // engine (2.4.2): a busy printer holds the
                                    // engine for at most this long per byte,
                                    // then loop() takes over and services the
                                    // panel/web/mDNS. 20 ms stays invisible to
                                    // print throughput on a real printer.
#define LPT_PANEL_SERVICE_MS  50UL // panel pump cadence inside busy retries
#define LPT_INIT_RETRY_MS   10000UL // INIT-pulse recovery rate limit (2.4.3):
                                    // a hung interface gets ONE reset pulse
                                    // per 10 s max - never a reset storm on a
                                    // real printer mid-page
#define T_ACCEPT_MS            10UL // acceptance window per byte (the IEEE
                                    // 1284 handshake cap in writeByte /
                                    // writeByteBudget; see the idle-line
                                    // short-circuit there - 2.4.4)
#define LPT_IDLE_ACCEPT_US   1000UL // acceptance wait per byte on a port that
                                    // showed NO handshake activity (no BUSY
                                    // edge, no ACK pulse - plain emulator /
                                    // bare 3.3 V on SELECT). The short-circuit
                                    // in writeByteBudget ends the wait after
                                    // this instead of burning T_ACCEPT_MS:
                                    // ~1 ms keeps line timings generous for
                                    // slow GPIO settling while capping a
                                    // quiet port at ~1 KB/s per loop pass -
                                    // a full page still takes minutes, so
                                    // 2.4.7 gives such sinks a fast path
                                    // (see LPT_QUIET_FAST_US).
#define LPT_QUIET_STREAK     8        // consecutive no-reaction bytes that
                                    // CONFIRM a passive sink before the fast
                                    // path engages; one BUSY edge / ACK pulse
                                    // anywhere resets it (see quietStreak in
                                    // ParallelPort.cpp)
#define LPT_QUIET_FAST_US    20UL  // STROBE-period cap for a CONFIRMED quiet
                                    // port: after LPT_QUIET_STREAK consecutive
                                    // bytes with zero handshake reaction
                                    // (emulator with only SELECT wired), the
                                    // port stops waiting for BUSY/ACK
                                    // entirely and strobes bytes back-to-back
                                    // with just this gap. 20 us still covers
                                    // the IEEE 1284 minimum strobe cycle with
                                    // 4x margin (0.5 us low + 0.5 us setup +
                                    // GPIO settle) - a slow-but-alive printer
                                    // that lost one edge mid-stream still
                                    // sees every byte; the count resets the
                                    // moment any line moves again (see
                                    // quietStreak in ParallelPort.cpp). The
                                    // 2.4.7 value (60 us = ~16 KB/s) still
                                    // crawled: the user's 1.1 MB PWG->PCL job
                                    // took minutes; 20 us ≈ 50 KB/s. 2.4.8
                                    // also resets the streak when BUSY is
                                    // HIGH on ENTRY to the transfer loop (a
                                    // live printer claiming busy before the
                                    // byte is the strongest "not passive"
                                    // signal there is) - see
                                    // writeByteBudget.
#define PWG_PUMP_BUDGET_MS    120UL // one pump() pass drains the PWG output
                                    // ring for at most this long before
                                    // returning to loop() (2.4.4): panel
                                    // serviced between slices, port fed
// 2.6.19: the span sizes the engine asks the queue for per step(). The
// PWG span bounds the per-pass decode work (feed() until the ring fills);
// the RAW span bounds one port writeBlock() run - 2 KiB shares the port
// budget with the biggest chunk a live printer takes in one busy spell,
// and the flash read-ahead window (128 B) serves it in ~16 VFS reads per
// 2 KiB span instead of ~6144 per-byte available()/read() calls (the
// 2.6.18 per-byte cost, ~28 us each, ~84 s of pure read ceremony on a
// 3 MB PWG job).
#define PWG_FEED_SPAN          1024  // input bytes decoded per engine step
#define RAW_WRITE_SPAN         2048  // bytes per one RAW port writeBlock()
#define RAW_WRITE_BUDGET_MS    60UL  // one RAW port write's time budget

// ---------------------------------------------------------------- Network
#define HTTP_PORT         80
#define IPP_PORT          631
#define RAW_PORT          9100   // JetDirect / AppSocket
#define RAW_IDLE_TIMEOUT_MS 30000UL // raw client silent this long = done/dead:
                                     // Windows keeps the 9100 socket OPEN after
                                     // the last byte (it waits for the SERVER to
                                     // close first - JetDirect close semantics),
                                     // so the spooled job finalizes only after
                                     // this idle gap. 30 s ends the "Загрузка
                                     // данных" screen in half a minute instead
                                     // of the 2.4.4 five minutes (field report:
                                     // "endless upload" for a one-character
                                     // page, user rebooted the box). The job is
                                     // then FINALIZED (2.4.6: it was cancelled
                                     // here - every PC socket print died
                                     // silently); a healthy stream never
                                     // pauses 30 s mid-send. A crashed/half-
                                     // open sender's partial job finalizes too -
                                     // preferable to killing every Windows print.
#define AP_PASSWORD       ""     // open AP by default; set via web panel
#define WIFI_STA_TIMEOUT_MS 20000UL
#define SCAN_TIMEOUT_MS     15000UL  // /scan watchdog: a stuck async scan must not
                                     // leave the page spinning on "Поиск сетей..."
#define AP_RETRY_MS         120000UL // AP mode: retry the stored network this often
                                     // (self-heal when the router comes back)
#define AP_RETRY_TIMEOUT_MS 10000UL  // give each background retry this long before
                                     // returning the radio to clean AP duty
// ---------------------------------------------------------------- OTA web update (/update page)
// POST /update streams the uploaded .bin straight into the idle OTA slot
// (app0/app1, 4 MB each - see partitions-16mb.csv) and reboots. The FIRST
// flash of a new board still has to go over USB: OTA only updates a box
// that already runs this firmware.
#define OTA_PASS          ""     // optional password for the /update POST. Empty =
                                 // open update (same trust model as the /wifi page:
                                 // trusted LAN). Set a non-empty string and the page
                                 // asks for it (sent as the X-OTA-Key header).
#define OTA_XFER_TIMEOUT_MS 20000UL // upload stall: no byte for this long = dead
                                    // client, abort the flash write cleanly. Bytes
                                    // flowing reset it, so a slow WiFi link is fine.

// ---------------------------------------------------------------- Print queue (LittleFS)
#define QUEUE_FILES_PREFIX "/q/"             // directory for spooled jobs
#define QUEUE_FREE_MARGIN  (256 * 1024)      // stop accepting below this free space
// 2.4.11: the spool WRITER stops this many bytes above an empty filesystem.
// The 2.4.10 device crash (IntegerDivideByZero inside littlefs's lfs_alloc,
// spool filled to 1404/1408 KiB by a ~1.41 MiB Windows job) fires only on a
// COMPLETELY full FS, and QUEUE_FREE_MARGIN alone did not stop it: a job
// larger than the spool walked writeByte() past the margin to the last
// block. The headroom keeps the allocator out of its div-by-zero zone; the
// truncated job is then discarded honestly by endJob() (writerFailed), no
// reboot, and the client sees a clean refusal instead of a crashed box.
#define WRITE_HEADROOM      (32 * 1024)
// The spool partition (storage, see partitions-16mb.csv): 0x7E0000 = 7936 KiB.
// Shown as "занято из N КБ" on the web panel so the usage row reads as a
// share of a known capacity, not a bare growing number.
#define LITTLEFS_TOTAL     0x7E0000UL

// ---------------------------------------------------------------- Raster pipeline
#define DEFAULT_DPI        300
// 8.5in (US Letter, the widest common paper - WIDER than A4's 8.27in):
// buffers sized to 2400 used to reject a full-width A4 page (2480 px @300dpi)
// and would have cut a Letter page to 8.0in. The decoder sizes its buffers
// from this: input lineBuf = 2550*3 B (srgb_8 worst case, 3 B/px - what IPP
// advertises), output pclRow = (2550+7)/8 = 319 B (1 bit/px, rounded UP -
// truncating to 318 let a full-width Letter row write 1 byte out of bounds).
// hdrW above MAX_RASTER_WIDTH (e.g. 600dpi pages) is refused with
// "line too wide": the spool only advertises 300 dpi anyway.
#define MAX_RASTER_WIDTH   (DEFAULT_DPI * 17 / 2)   // 8.5in at 300dpi = 2550

// ---------------------------------------------------------------- Misc
#define OLED_UPDATE_MS     250    // OLED refresh period
#define OLED_ERROR_SHOW_MS 10000  // transient error banner (line 2) lifetime;
                                  // line 1 (network) must not stay hidden long
