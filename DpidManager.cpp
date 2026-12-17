#include "DpidManager.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

namespace dpid {

Manager::Manager(HostIo& io, const DpidDef* defs, uint8_t ndefs, const Config& cfg)
    : io_(io), defs_(defs), ndefs_(ndefs), cfg_(cfg) {
  memset(&stats, 0, sizeof(stats));
  char err[64];
  if (!validate(err, sizeof err)) { st_ = ST_INVALID; logf("DPID table invalid: %s", err); }
  stateStart_ = io_.nowMs();
  startFmt_ = cfg_.firstFormat < kFormats ? cfg_.firstFormat : 0;
}

bool Manager::validate(char* err, size_t n) const {
  if (ndefs_ == 0 || ndefs_ > kMaxDefs) { snprintf(err, n, "need 1..%u DPIDs", kMaxDefs); return false; }
  for (uint8_t i = 0; i < ndefs_; i++) {
    const DpidDef& d = defs_[i];
    if (d.id == 0x00 || d.id == 0xFF) { snprintf(err, n, "DPID %u: id %02X not allowed", i, d.id); return false; }
    for (uint8_t j = 0; j < i; j++)
      if (defs_[j].id == d.id) { snprintf(err, n, "DPID %02X listed twice", d.id); return false; }
    if (d.nslots == 0 || d.nslots > 6) { snprintf(err, n, "DPID %02X: 1..6 slots", d.id); return false; }
    unsigned total = 0;
    for (uint8_t s = 0; s < d.nslots; s++) {
      if (d.slots[s].len == 0 || d.slots[s].len > 6) { snprintf(err, n, "DPID %02X slot %u: len 1..6", d.id, s); return false; }
      total += d.slots[s].len;
    }
    if (total > 6) { snprintf(err, n, "DPID %02X uses %u bytes (max 6)", d.id, total); return false; }
  }
  return true;
}

uint32_t Manager::slotRaw(const DpidDef& def, uint8_t slot, const uint8_t* data) {
  uint8_t pos = 0;
  for (uint8_t s = 0; s < slot && s < def.nslots; s++) pos += def.slots[s].len;
  uint32_t v = 0;
  for (uint8_t k = 0; k < def.slots[slot].len && pos + k < 6; k++) v = (v << 8) | data[pos + k];
  return v;
}

// $2A formats tried in turn until one produces packets:
//   0  cfg.rate,            DPID list padded to 4 slots with 00 (Tech2-style capture)
//   1  cfg.rate,            not padded
//   2  the other of 14/04,  padded
//   3  the other of 14/04,  not padded
//   4  rate 01 = one reply per request, repeated every pollIntervalMs ("poll mode").
//      This is the format shown working on a C5 PCM: 6C 10 F1 2A 01 FD FE.
// Builds 6C <pcm> <tester> 2A <rate> <dpids...> [00 padding] for the current format.
uint8_t Manager::buildStart(uint8_t* c) const {
  c[0] = 0x6C; c[1] = cfg_.pcm; c[2] = cfg_.tester; c[3] = 0x2A; c[4] = startRate();
  uint8_t len = 5;
  for (uint8_t i = 0; i < ndefs_; i++) if (dpidActive(i)) c[len++] = defs_[i].id;
  if (len == 5) return 0;
  if (startPadded()) while (len < 9) c[len++] = 0x00;   // 4 DPID slots, unused = 00
  return len;
}

uint8_t Manager::startRate() const {
  switch (startFmt_) {
    case 0: case 1: return cfg_.rate;
    case 2: case 3: return cfg_.rate == 0x14 ? 0x04 : 0x14;
    default:        return RATE_ONCE;
  }
}
bool Manager::startPadded() const { return startFmt_ == 0 || startFmt_ == 2; }

bool Manager::dpidActive(uint8_t index) const {
  const uint8_t all = (uint8_t)((1u << defs_[index].nslots) - 1);
  return (rejected_[index] & all) != all;
}

bool Manager::skipToAcceptedSlot() {
  while (defIdx_ < ndefs_) {
    if (slotIdx_ >= defs_[defIdx_].nslots) { defIdx_++; slotIdx_ = 0; continue; }
    if (!slotOk(defIdx_, slotIdx_)) { slotIdx_++; continue; }
    return true;
  }
  return false;
}

bool Manager::repliesDue(uint32_t now) const {
  if (st_ != ST_RUN || startRate() != RATE_ONCE) return false;
  uint8_t want = 0;
  for (uint8_t i = 0; i < ndefs_; i++) if (dpidActive(i)) want |= (uint8_t)(1u << i);
  return (gotMask_ & want) != want && now - lastPollMs_ < cfg_.pollTimeoutMs;
}

bool Manager::busy(uint32_t now) const {
  if (st_ == ST_INVALID || st_ == ST_BACKOFF) return false;
  return wait_ != W_NONE || repliesDue(now);
}

const char* Manager::stateName() const {
  static const char* n[] = {"IDENTIFY", "CONFIG", "DEFINE", "START", "RUN", "BACKOFF", "INVALID"};
  return n[st_];
}

void Manager::logf(const char* fmt, ...) {
  char b[128];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  io_.log(b);
}

uint16_t Manager::staleLimit() const {
  if (cfg_.staleMs) return cfg_.staleMs;
  switch (startRate()) {
    case RATE_ONCE:   return 1000;   // poll mode: we ask every pollIntervalMs
    case RATE_SLOW:   return 3500;
    case RATE_MEDIUM: return 1500;
    default:          return 1000;
  }
}

// Issue a command and start waiting for its result. false = link busy, try again.
bool Manager::issue(uint8_t cmd, const uint8_t* d, uint8_t n, Wait w, uint32_t tmo) {
  if (!io_.send(cmd, d, n)) return false;
  wait_ = w; waitStart_ = io_.nowMs(); waitTmo_ = tmo;
  gotAck_ = gotNack_ = gotDone_ = false;
  doneStatus_ = 0xFF; ackData_ = 0; respLen_ = 0;
  return true;
}

void Manager::fail(const char* why, uint32_t backoffMs) {
  backoffNow_ = backoffMs ? backoffMs : cfg_.backoffMs;
  logf("DPID: %s (state %s) -> retry in %u ms", why, stateName(), (unsigned)backoffNow_);
  stats.restarts++;
  st_ = ST_BACKOFF; step_ = 0; wait_ = W_NONE; rearms_ = 0;
  stateStart_ = io_.nowMs();
}

void Manager::restart(const char* why) {
  if (st_ != ST_INVALID) fail(why);
}

void Manager::handleEvent(uint8_t cmd, const uint8_t* d, uint8_t n) {
  switch (cmd) {
    case EV_ACK:
      if (wait_ == W_ACK) { gotAck_ = true; ackData_ = n ? d[0] : 0; }
      break;                                  // W_REQ: the REQUEST's first ACK, ignore
    case EV_NACK:
      if (wait_ != W_NONE) gotNack_ = true;
      break;
    case EV_RESPONSE:
      if (wait_ == W_REQ) { respLen_ = n > sizeof resp_ ? sizeof resp_ : n; memcpy(resp_, d, respLen_); }
      break;
    case EV_REQ_DONE:
      if (wait_ == W_REQ) { gotDone_ = true; doneStatus_ = n ? d[0] : 0xFF; }
      break;
    case EV_RX:
      handleBusFrame(d, n);
      break;
    default: break;                           // STATUS, RX_EXT, ... not used here
  }
}

// f = J1850 frame including the CRC byte.
void Manager::handleBusFrame(const uint8_t* f, uint8_t n) {
  if (n < 5 || f[1] != cfg_.tester || f[2] != cfg_.pcm) return;
  if (f[3] == 0x6A && n >= 6) {
    if (st_ != ST_RUN && st_ != ST_START) return;
    uint8_t data[6] = {0};
    uint8_t plen = n - 6;                     // hdr(3) + 6A + dpid + ... + crc
    memcpy(data, f + 5, plen > 6 ? 6 : plen);
    for (uint8_t i = 0; i < ndefs_; i++) {
      if (defs_[i].id != f[4]) continue;
      uint32_t t = io_.nowMs();
      lastSeen_[i] = t;
      stats.packets++;
      rearms_ = 0;                            // stream is alive again
      gotMask_ |= (uint8_t)(1u << i);
      if (startRate() == RATE_ONCE) {                 // timing for the status line
        uint8_t want = 0;
        for (uint8_t k = 0; k < ndefs_; k++) if (dpidActive(k)) want |= (uint8_t)(1u << k);
        if (gotMask_ == want) {
          const uint32_t d = t - lastPollMs_;
          stats.pollReplyMs = stats.pollReplyMs ? (uint16_t)((stats.pollReplyMs * 7u + d) / 8u) : (uint16_t)d;
        }
      }
      if (!startLocked_) {
        startLocked_ = true;
        logf("DPID: $2A format %u works (rate %02X, %s)", startFmt_, startRate(),
             startPadded() ? "padded" : "not padded");
      }
      if (fn_) fn_(ctx_, i, f[4], data, t);
      return;
    }
  } else if (f[3] == 0x7F) {
    stats.nrcs++;
    stats.lastNrcMode = f[4];
    stats.lastNrc = f[n - 2];
    logf("DPID: PCM negative response to $%02X, code %02X", f[4], f[n - 2]);
    // A $2A refusal is only noted here. Whether the format works is decided by
    // packets arriving (see ST_RUN): a PCM may stream the real DPIDs and still
    // complain about the 00 padding slots.
    if (f[4] == 0x2A) startNrc_ = true;
  }
}

void Manager::poll() {
  uint8_t cmd, len, buf[64];
  for (int i = 0; i < 16 && io_.read(cmd, buf, len); i++) handleEvent(cmd, buf, len);
  if (st_ == ST_INVALID) return;

  // Is the outstanding command finished?
  bool timedOut = false;
  if (wait_ != W_NONE) {
    bool done = (wait_ == W_ACK) ? (gotAck_ || gotNack_) : (gotDone_ || gotNack_);
    if (!done) {
      if (io_.nowMs() - waitStart_ < waitTmo_) {
        if (st_ == ST_RUN) advance();         // keep the watchdog running meanwhile
        return;
      }
      timedOut = true;
    }
  }
  if (timedOut && st_ != ST_RUN) { fail("no reply from coprocessor"); return; }
  if (timedOut) { stats.txFails++; wait_ = W_NONE; }
  advance();
}

void Manager::advance() {
  const uint32_t now = io_.nowMs();
  const bool ok = gotAck_ && !gotNack_;
  const bool idle = (wait_ == W_NONE);
  // "pending result" = a command we issued has settled and its result is unread
  const bool result = !idle && ((wait_ == W_ACK) ? (gotAck_ || gotNack_) : (gotDone_ || gotNack_));

  switch (st_) {
    case ST_IDENTIFY: {
      if (step_ == 0) {
        if (issue(CMD_IDENTIFY, nullptr, 0, W_ACK, cfg_.cmdTimeoutMs)) step_ = 1;
      } else if (result) {
        wait_ = W_NONE;
        if (ok && ackData_ == 0x4A) { st_ = ST_CONFIG; step_ = 0; }
        else fail("IDENTIFY failed");
      }
      break;
    }

    case ST_CONFIG: {
      if (result) {
        wait_ = W_NONE;
        // step 4 is "$2A 00 stop all": a NACK there is harmless
        if (!ok && step_ != 4) { fail("config command NACKed"); break; }
        if (step_ == 4) { st_ = ST_DEFINE; step_ = 0; defIdx_ = slotIdx_ = tries_ = 0; break; }
      }
      if (!idle && !result) break;
      if (step_ == 0) {
        const uint8_t c[] = {0x02, 0x01, 0x03, cfg_.tester};  // GM NB convention, node addr
        if (issue(CMD_SET_CONFIG, c, sizeof c, W_ACK, cfg_.cmdTimeoutMs)) step_ = 1;
      } else if (step_ == 1) {
        const uint8_t c[] = {0x00};                            // stop streaming to us
        if (issue(CMD_RX_MODE, c, 1, W_ACK, cfg_.cmdTimeoutMs)) step_ = 2;
      } else if (step_ == 2) {
        const uint8_t c[] = {0x00};                            // clear filters
        if (issue(CMD_SET_FILTER, c, 1, W_ACK, cfg_.cmdTimeoutMs)) step_ = 3;
      } else if (step_ == 3) {
        if (hold_) break;
        // Stop any old streaming so the PCM accepts new definitions.
        const uint8_t c[] = {0x6C, cfg_.pcm, cfg_.tester, 0x2A, 0x00};
        if (issue(CMD_SEND, c, sizeof c, W_ACK, cfg_.cmdTimeoutMs)) step_ = 4;
      }
      break;
    }

    case ST_DEFINE: {
      if (step_ == 0 && !skipToAcceptedSlot()) {          // every slot done (or refused)
        st_ = ST_START; step_ = cfg_.disableNormalComms ? 0 : 1;
        break;
      }
      const DpidDef& d = defs_[defIdx_];
      if (step_ == 0) {
        if (hold_) break;                                // a module/fallback poll is out: wait
        uint8_t pos = 1;
        for (uint8_t s = 0; s < slotIdx_; s++) pos += d.slots[s].len;
        const PidSlot& sl = d.slots[slotIdx_];
        const uint8_t def = (uint8_t)((0x01 << 6) | (pos << 3) | sl.len);   // type PID
        const uint16_t tmo = cfg_.defineTimeoutMs;
        // GM Class 2 / LS1 format: def byte, then two PID fields; the unused second one is FF FF.
        // (Without the padding an LS1 PCM answers 7F 2C ... 12, bad format.)
        const uint8_t c[] = {(uint8_t)(tmo >> 8), (uint8_t)tmo, 0x01,       // window, max 1 reply
                             0x6C, cfg_.pcm, cfg_.tester, 0x2C, d.id, def,
                             (uint8_t)(sl.pid >> 8), (uint8_t)sl.pid, 0xFF, 0xFF};
        if (issue(CMD_REQUEST, c, sizeof c, W_REQ, tmo + cfg_.cmdTimeoutMs)) step_ = 1;
      } else if (result) {
        wait_ = W_NONE;
        const PidSlot& sl = d.slots[slotIdx_];
        if (gotNack_ || doneStatus_ == 2) { stats.txFails++; fail("$2C not sent (bus)"); break; }
        if (respLen_ >= 6 && resp_[3] == 0x7F) {
          stats.nrcs++; stats.defineFails++;
          stats.lastNrcMode = resp_[4]; stats.lastNrc = resp_[respLen_ - 2];
          logf("DPID: $2C %02X PID %04X rejected, code %02X", d.id, sl.pid, stats.lastNrc);
          // Only "not supported" answers mean this PID can't go in a DPID: 11 mode not
          // supported, 12 bad format / PID not allowed, 31 out of range. Anything else
          // (21 busy, 22 conditions not correct, 78 pending ...) is retried later.
          const uint8_t nrc = stats.lastNrc;
          const bool permanent = nrc == 0x11 || nrc == 0x12 || nrc == 0x31;
          if (!cfg_.skipRejected || !permanent) { fail("definition rejected"); break; }
          rejected_[defIdx_] |= (uint8_t)(1u << slotIdx_);   // leave it out from now on
          tries_ = 0; step_ = 0; slotIdx_++;
          break;
        }
        if (respLen_ >= 5 && resp_[3] == 0x6C) {
          tries_ = 0; step_ = 0; slotIdx_++;                // next slot / DPID: step 0 works it out
          break;
        }
        if (++tries_ <= cfg_.defineRetries) { step_ = 0; break; }   // timeout: try again
        stats.defineFails++;
        logf("DPID: no answer to $2C %02X PID %04X (key on?)", d.id, sl.pid);
        fail("PCM not answering");
      }
      break;
    }

    case ST_START: {
      if (result) {
        wait_ = W_NONE;
        if (!ok) { stats.txFails++; fail("start command failed"); break; }
        if (step_ == 4) {
          st_ = ST_RUN; step_ = 0; runStart_ = lastTp_ = now;
          startSentMs_ = lastPollMs_ = now; packetsAtStart_ = stats.packets; gotMask_ = 0;
          for (uint8_t i = 0; i < ndefs_; i++) lastSeen_[i] = now;   // grace period
          logf("DPID: $2A sent (format %u: rate %02X, %s)", startFmt_, startRate(),
               startPadded() ? "padded" : "not padded");
          break;
        }
      }
      if (!idle && !result) break;
      if (step_ == 0) {
        const uint8_t c[] = {0x6C, cfg_.pcm, cfg_.tester, 0x28};           // disable normal comms
        if (issue(CMD_SEND, c, sizeof c, W_ACK, cfg_.cmdTimeoutMs)) step_ = 1;
      } else if (step_ == 1) {
        const uint8_t c[] = {0x01, 0x00, cfg_.tester, cfg_.pcm, 0x00, 0xFF, 0xFF};  // to us, from PCM
        if (issue(CMD_SET_FILTER, c, sizeof c, W_ACK, cfg_.cmdTimeoutMs)) step_ = 2;
      } else if (step_ == 2) {
        const uint8_t c[] = {0x01};                                        // stream valid frames
        if (issue(CMD_RX_MODE, c, 1, W_ACK, cfg_.cmdTimeoutMs)) step_ = 3;
      } else if (step_ == 3) {
        if (hold_) break;                                                  // another request is out
        uint8_t c[9 + kMaxDefs];
        uint8_t len = buildStart(c);
        if (len == 0) {
          // Nothing to stream. Keep the refusals during the long wait (so the values are
          // polled meanwhile), then forget them and try the whole table again, so a
          // refusal doesn't stick until a reboot.
          clearOnRetry_ = true;
          fail("PCM refused every PID", cfg_.refusedBackoffMs);
          break;
        }
        if (issue(CMD_SEND, c, len, W_ACK, cfg_.cmdTimeoutMs)) { step_ = 4; startNrc_ = false; pollCount_++; }
      }
      break;
    }

    case ST_RUN: {
      if (result) {                                  // tester-present ACK
        wait_ = W_NONE;
        if (!ok) stats.txFails++;
      }
      // Repeat the $2A: in poll mode ($2A 01) every pollIntervalMs for the next reply,
      // otherwise every refreshMs so a PCM that stops streaming after a few seconds
      // (a C5 stops after ~10 s) never gets there.
      {
        bool due;
        if (startRate() == RATE_ONCE) {
          // Poll mode: ask again only once every DPID has answered the last request
          // (or pollTimeoutMs has passed), and no sooner than pollIntervalMs. Asking
          // while replies are still arriving makes the bus collide with them.
          uint8_t want = 0;
          for (uint8_t i = 0; i < ndefs_; i++) if (dpidActive(i)) want |= (uint8_t)(1u << i);
          const bool allIn = (gotMask_ & want) == want;
          due = now - lastPollMs_ >= (allIn ? cfg_.pollIntervalMs : cfg_.pollTimeoutMs);
        } else {
          due = startLocked_ && cfg_.refreshMs && now - lastPollMs_ >= cfg_.refreshMs;
        }
        if (due && wait_ == W_NONE && !hold_) {
          uint8_t c[9 + kMaxDefs];
          uint8_t len = buildStart(c);
          if (len && issue(CMD_SEND, c, len, W_ACK, cfg_.cmdTimeoutMs)) { lastPollMs_ = now; gotMask_ = 0; pollCount_++; }
        }
      }
      if (wait_ == W_NONE && !hold_ && !repliesDue(now) && now - lastTp_ >= cfg_.testerPresentMs) {
        const uint8_t c[] = {0x8C, 0xFE, cfg_.tester, 0x3F};   // functional tester present
        if (issue(CMD_SEND, c, sizeof c, W_ACK, cfg_.cmdTimeoutMs)) lastTp_ = now;
      }
      // Format search: no packet 300 ms after $2A (or 1 s if the PCM said nothing)
      // means this format doesn't work here; try the next one.
      if (!startLocked_ && stats.packets == packetsAtStart_ &&
          now - startSentMs_ > (startNrc_ ? 300u : 1000u)) {
        if (startTries_ < kFormats - 1) {
          startTries_++;
          startFmt_ = (uint8_t)((startFmt_ + 1) % kFormats);
          logf("DPID: no packets, trying $2A format %u (rate %02X, %s)", startFmt_, startRate(),
               startPadded() ? "padded" : "not padded");
          wait_ = W_NONE; st_ = ST_START; step_ = 3;
        } else {
          startTries_ = 0;
          startFmt_ = (uint8_t)((startFmt_ + 1) % kFormats);   // next round starts where this one began
          fail("no $2A format produced packets", cfg_.refusedBackoffMs);
        }
        break;
      }
      const uint16_t lim = staleLimit();
      if (lim && startLocked_) {
        for (uint8_t i = 0; i < ndefs_; i++) {
          if (dpidActive(i) && now - lastSeen_[i] > lim) {
            logf("DPID: %02X silent for %u ms", defs_[i].id, (unsigned)(now - lastSeen_[i]));
            // Some PCMs stop streaming after a few seconds. Ask again with $2A first
            // (cheap, and it restores the filter and RX mode in case the coprocessor
            // reset); only define everything again if that doesn't bring it back.
            if (rearms_ < 2) {
              rearms_++; stats.rearms++;
              wait_ = W_NONE; st_ = ST_START; step_ = 1;
              break;
            }
            fail("stream stopped");
            break;
          }
        }
      }
      break;
    }

    case ST_BACKOFF:
      if (now - stateStart_ >= backoffNow_) {
        if (clearOnRetry_) { clearRejected(); clearOnRetry_ = false; }
        st_ = ST_IDENTIFY; step_ = 0;
      }
      break;

    case ST_INVALID:
      break;
  }
}

}  // namespace dpid
