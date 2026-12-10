/*
 * PrintEngine.h - the core loop of the print engine (2.6.19).
 *
 * One job at a time, from openNext() until the job is done or dropped:
 *
 *   PWG raster job:  input bytes go through PwgToPcl::feed(); the PCL
 *                    output leaves the decoder only through pump(), under
 *                    a write budget, into the port.
 *   RAW job:         the input bytes ARE the print data; they go to the
 *                    port block by block under the same budget discipline.
 *
 * The queue hands out SPANS (readSpan): a contiguous run of input bytes -
 * for a job resident in PSRAM a direct pointer into the buffer, for
 * flash-stored bytes a small read-ahead window. The engine consumes the
 * span as the port takes it (consume(n)), and the PWG decoder is fed
 * byte-by-byte from the span without any queue call per byte.
 *
 * Why a class of its own: until 2.6.18 this loop lived inside
 * printserver.ino and could not be compiled on the host, so it was never
 * unit-tested - and it carried a structural bug (field report 27): the
 * loop condition hasData() advanced the reader to the NEXT queued job the
 * moment the current one ran out of bytes, the converter was then
 * re-opened for that next job, and the previous job's epilogue (end
 * raster + form feed) was discarded undrained: its last page was never
 * ejected and the next job printed over it. Here a job is finished
 * EXPLICITLY - epilogue drained, queue finished - before another opens.
 *
 * Everything the engine needs from the outside comes through references
 * (queue, decoder) and one Port interface, so the whole loop runs in the
 * host test bench against the real queue and the real decoder
 * (tests/test_engine.cpp).
 *
 * The non-blocking discipline is unchanged since 2.4.3: every port call is
 * budget-bounded; a busy printer pauses the pump, loop() returns and
 * services the web panel/OLED/mDNS, and the SAME bytes are retried on
 * the next step() (the 2.6.18 batch-sink `done` contract guarantees no
 * byte leaves the port twice).
 *
 * Part of the GPLv3 port of printserver-esp8266.
 */
#pragma once
#include <Arduino.h>
#include "config.h"
#include "PrintQueue.h"
#include "PwgToPcl.h"

class PrintEngine {
public:
  // Port call verdicts (writeBlock below)
  enum class PortResult : uint8_t { OK = 0, TIMEOUT, DESELECTED };
  // The port the engine writes to. writeBlock() gets ONE contiguous run
  // and ONE time budget; `done` returns how many bytes actually left
  // (a budget expiry mid-run leaves the prefix counted - the 2.6.18
  // contract that keeps the PCL stream byte-exact across busy spells).
  //   OK        - all len bytes went out (done == len)
  //   TIMEOUT   - the budget expired (done = prefix that DID go out)
  //   DESELECTED - the port is gone (done = prefix, the job is dead)
  struct Port {
    virtual ~Port() {}
    virtual PortResult writeBlock(const uint8_t* buf, size_t len,
                                  uint32_t budgetMs, size_t& done) = 0;
    // 2.6.22: has the port EVER seen a live printer (SELECT asserted at
    // least once since boot)? A deselect mid-job on such a port HOLDS the
    // job; a port that never saw life fails fast as before.
    virtual bool alive() const { return false; }
  };

  // step verdicts for the .ino loop:
  //   IDLE    - nothing to do (no job; the engine polls openNext())
  //   BUSY    - did work or waited on a busy port; call step() again
  //   DONE    - the current job finished fully (epilogue drained)
  //   FAILED  - the current job died (decoder/parse/port error)
  enum class Step : uint8_t { IDLE, BUSY, DONE, FAILED };

  PrintEngine(PrintQueue& q, PwgToPcl& pwg, Port& port)
      : queue_(q), pwg_(pwg), port_(port) {}

  // One engine step. Cheap enough for every loop() pass; does port work
  // only under the budget. The .ino keeps processQueue() a thin wrapper
  // around this (state machine + display wiring live THERE, not here).
  Step step() {
    if (state_ == State::IDLE) {
      if (!queue_.openNext()) return Step::IDLE;
      // a job opened: set the decoder up for it
      startJob();
      return Step::BUSY;
    }
    if (state_ == State::PWG) return stepPwg();
    return stepRaw();
  }

  // True while a job is open (the .ino gates /reboot, /queue-clear etc.)
  bool active() const { return state_ != State::IDLE; }
  bool isPwg()  const { return state_ == State::PWG; }
  // input bytes of the current job (the "напечатано A из Б" numerator for
  // PWG jobs: the INPUT position, not the ~6x-inflated PCL output)
  uint32_t inputFed() const {
    return isPwg() ? pwg_.inputFed() : fedRaw_;
  }
  // total input size of the current job (span bookkeeping, both homes)
  uint32_t jobBytes() const { return jobBytes_; }

  // Emergency stop (queue clear / panel stop): the current job is dropped
  // without printing the rest. The queue slot is released; the port may
  // finish the block it already latched (no pause exists on LPT).
  void abort() {
    if (state_ == State::IDLE) return;
    if (state_ == State::PWG) pwg_.end();       // flush decoder state
    queue_.dropCurrent();
    state_ = State::IDLE;
    fedRaw_ = 0;
  }

private:
  enum class State : uint8_t { IDLE, PWG, RAW };

  // take the freshly-opened job from the queue and arm the right path
  void startJob() {
    jobBytes_ = (uint32_t)queue_.currentJobSize();
    fedRaw_ = 0;
    inputEof_ = false;
    if (queue_.currentJobIsPwg()) {
      pwg_.begin(nullptr, nullptr);    // fresh decoder state
      state_ = State::PWG;
    } else {
      state_ = State::RAW;
    }
  }

  // finish the current job explicitly: drain nothing more (the caller
  // made sure the decoder owes nothing), release the queue slot
  void finishJob() {
    queue_.finishCurrent();
    state_ = State::IDLE;
    fedRaw_ = 0;
  }

  // the error twin of finishJob(): the job is dead - release the slot and
  // the file WITHOUT the "completed" semantics (the .ino prints its own
  // error verdict line)
  void dropJob() {
    queue_.dropCurrent();
    state_ = State::IDLE;
    fedRaw_ = 0;
  }

  // ---- PWG path ----
  Step stepPwg() {
    // 2.6.23 (live-box catch): portAlive_ was only refreshed on the RAW
    // path - on a PWG job it held the last RAW job's stale value (false
    // after boot), so the "output stalled" hold never fired and a LIVE
    // port's PWG job still dropped (live log: 6.8 MB job died at 109 KB
    // with the printer busy). Refresh it HERE: the sink just talked to
    // the port, its verdict is the freshest truth.
    portAlive_ = port_.alive();
    // 1) output first: the ring may hold PCL bytes the port has not taken
    //    yet (or a pending emission). pump() under the port budget.
    if (pwg_.needsPump()) {
      PwgToPcl::Feed pf = pwg_.pump(PWG_PUMP_BUDGET_MS);
      if (pf == PwgToPcl::Feed::FAIL) {
        // 2.6.22: "output stalled" (the LPT sink refused - the very
        // incident of Лог_2/3's blank-sheet jobs dying at 6 KB) holds a
        // LIVE port's job: the decoder latched outFailed but the port
        // came back; un-latch by ending the decoder run cleanly is NOT
        // possible mid-page, so hold the pump and let the .ino's OFFLINE
        // wait (SELECT returns -> the operator re-feeds paper) end with
        // a drop only when the port never saw life at all.
        if (String(pwg_.lastError()) == "output stalled" && portAlive_) {
          if (port_.alive()) pwg_.unlatchStall();   // port back: retry the sink
          return Step::BUSY;          // hold: sink stalled but port alive
        }
        dropJob(); return Step::FAILED;
      }
      if (pf == PwgToPcl::Feed::HELD) return Step::BUSY;   // busy port: later pass
      return Step::BUSY;                                   // drained this slice
    }
    // 2) the epilogue is drained and nothing is pending: the job is DONE
    //    (input EOF + pump OK + needsPump false = everything printed)
    if (inputEof_) {
      finishJob();
      return Step::DONE;
    }
    // 3) decoder idle: feed input from the current span (get one if empty)
    if (spanLen_ == 0) {
      uint8_t* p = nullptr;
      size_t n = queue_.readSpan(p, PWG_FEED_SPAN);
      if (n == 0) {
        // input exhausted: close the decoder (queues the epilogue) and
        // drop to the drain stage - step 1 above drains it on later calls
        pwg_.end();
        inputEof_ = true;
        return Step::BUSY;
      }
      span_ = p; spanLen_ = n; spanOff_ = 0;
    }
    // 4) feed bytes from the span until the decoder wants a pump
    while (spanOff_ < spanLen_) {
      PwgToPcl::Feed f = pwg_.feed(span_[spanOff_]);
      spanOff_++;                       // the byte is consumed either way
      fed_ = pwg_.inputFed();            // (cheap: a counter copy)
      // 2.6.19 (host-test catch): every byte fed through pwg_.feed() is
      // CONSUMED in the queue right here - decoder contract "the byte is
      // consumed even when the result is HELD". Dropping the span without
      // consuming its fed prefix re-fed those bytes on the next step
      // (double feed -> shifted page headers -> "line too wide" on a
      // healthy second page). The queue's readSpan hands the SAME span
      // again until consume() is called explicitly.
      queue_.consume(1);
      // 2.6.23: the feed-loop twin of the pump hold - feed() latches
      // outFailed the same way and returns FAIL forever after a sink
      // refusal; on a LIVE port that spell must HOLD too (the box's
      // 6.8 MB job died through exactly this leak).
      if (f == PwgToPcl::Feed::FAIL) {
        if (String(pwg_.lastError()) == "output stalled" && portAlive_) {
          if (port_.alive()) pwg_.unlatchStall(); // port back: retry
          spanLen_ = 0;
          return Step::BUSY;            // hold: the port will come back
        }
        spanLen_ = 0; dropJob(); return Step::FAILED;
      }
      if (f == PwgToPcl::Feed::HELD) { spanLen_ = 0; return Step::BUSY; }
      if (pwg_.needsPump()) { spanLen_ = 0; return Step::BUSY; }
    }
    spanLen_ = 0;
    return Step::BUSY;
  }

  // ---- RAW path ----
  Step stepRaw() {
    if (spanLen_ == 0) {
      uint8_t* p = nullptr;
      size_t n = queue_.readSpan(p, RAW_WRITE_SPAN);
      if (n == 0) {
        // the whole job went out: close it EXPLICITLY (queue slot, flash
        // file, pending count) before reporting DONE - the 2.6.18 loop
        // closed/removed files silently inside its while-condition; here
        // the engine owns the boundary.
        finishJob();
        return Step::DONE;
      }
      span_ = p; spanLen_ = n; spanOff_ = 0;
    }
    size_t left = spanLen_ - spanOff_;
    size_t done = 0;
    PortResult r = port_.writeBlock(span_ + spanOff_, left,
                                    RAW_WRITE_BUDGET_MS, done);
    portAlive_ = port_.alive();
    if (done > left) done = left;
    spanOff_ += done;
    fedRaw_ += done;
    // 2.6.19 (host-test catch): exactly the bytes the port took leave the
    // queue - the span contract. Without this consume the reader never
    // advanced and the same 7 bytes re-printed forever (the first host
    // run of this module: RAW jobs looped endlessly).
    queue_.consume(done);
    if (done == left) spanLen_ = 0;
    // 2.6.22 (field report 30, the 2-of-12-sheets print): DESELECTED no
    // longer kills a LIVE job. The port can deselect mid-job (buffer-full
    // glitch on SELECT, a paper jam the operator clears, a lead that
    // reseats) - Лог_1 shows the port flipping готов/занят/нет бумаги
    // right before the engine dropped a healthy 11.6 MB job at 14%.
    // A port that has EVER seen life (selectEverWired) gets the same
    // contract the .ino gives OFFLINE: HOLD the job, keep the span, wait
    // for SELECT to come back. Only a port that never saw life fails
    // fast (nothing is wired: the job would never go anywhere).
    if (r == PortResult::DESELECTED) {
      if (portAlive_) return Step::BUSY;   // hold: resume when SELECT returns
      dropJob();
      return Step::FAILED;
    }
    if (done < left) return Step::BUSY;   // budget expired mid-run
    return Step::BUSY;
  }

  PrintQueue& queue_;
  PwgToPcl& pwg_;
  Port& port_;
  State state_ = State::IDLE;
  // the current input span (a queue readSpan() run)
  const uint8_t* span_ = nullptr;
  size_t spanLen_ = 0, spanOff_ = 0;
  // progress numerators
  uint32_t jobBytes_ = 0;
  uint32_t fedRaw_ = 0;
  uint32_t fed_ = 0;        // (PWG: mirrors pwg_.inputFed(); kept for accessors)
  bool inputEof_ = false;  // PWG: input ended, drain stage running
  bool portAlive_ = false; // 2.6.22: the port saw life (SELECT) - deselect holds
};
