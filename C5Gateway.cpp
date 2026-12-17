#include "C5Gateway.h"
#include <string.h>

namespace c5 {

static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

Gateway::Gateway(dpid::Manager& mgr, const dpid::DpidDef* defs, const DpidMap& map,
                 const Options& opt, SendFn send, void* sendCtx)
    : mgr_(mgr), defs_(defs), map_(map), opt_(opt), send_(send), sendCtx_(sendCtx),
      absCombined_(opt.absCombined) {}

// ---------------------------------------------------------------- PCM DPID stream
void Gateway::onDpid(uint8_t idx, const uint8_t* d, uint32_t now) {
  using dpid::Manager;
  if (idx == map_.engIdx) {
    const dpid::DpidDef& def = defs_[idx];
    if (opt_.useJ1850Rpm && mgr_.slotOk(idx, map_.rpmSlot)) { rpm = Manager::slotRaw(def, map_.rpmSlot, d) / 4.0f; rpmMs = now; }
    if (mgr_.slotOk(idx, map_.spdSlot)) { speedKph = (uint16_t)Manager::slotRaw(def, map_.spdSlot, d); spdMs = now; }
    if (mgr_.slotOk(idx, map_.tpsSlot)) { tpsPct = Manager::slotRaw(def, map_.tpsSlot, d) * 100.0f / 255.0f; tpsMs = now; }
    if (mgr_.slotOk(idx, map_.cltSlot)) { cltC = (int)Manager::slotRaw(def, map_.cltSlot, d) - 40; cltMs = now; }
    if (mgr_.slotOk(idx, map_.iatSlot)) { iatC = (int)Manager::slotRaw(def, map_.iatSlot, d) - 40; iatMs = now; }
  }
  if (idx == map_.ptIdx) {
    const dpid::DpidDef& def = defs_[idx];
    if (mgr_.slotOk(idx, map_.transSlot)) { transRaw = (uint8_t)Manager::slotRaw(def, map_.transSlot, d); transMs = now; }
    if (mgr_.slotOk(idx, map_.oilPSlot))  { oilPRaw  = (uint8_t)Manager::slotRaw(def, map_.oilPSlot, d);  oilPMs = now; }
    if (map_.battSlot < def.nslots && mgr_.slotOk(idx, map_.battSlot)) {
      const float v = Manager::slotRaw(def, map_.battSlot, d) * opt_.pcmBattScale;
      if (v >= 6.0f && v <= 18.0f) { pcmBattV = v; pcmBattMs = now; }
    }
    if (map_.fuelPctSlot < def.nslots && mgr_.slotOk(idx, map_.fuelPctSlot)) {
      pcmFuelPctRaw = (uint8_t)Manager::slotRaw(def, map_.fuelPctSlot, d);
      pcmFuelPct = pcmFuelPctRaw * 100.0f / 255.0f; pcmFuelPctMs = now;
    }
    if (map_.fuelVSlot < def.nslots && mgr_.slotOk(idx, map_.fuelVSlot)) {
      pcmFuelVRaw = (uint8_t)Manager::slotRaw(def, map_.fuelVSlot, d);
      pcmFuelV = pcmFuelVRaw * 5.0f / 255.0f; pcmFuelVMs = now;
    }
  }
}

// ---------------------------------------------------------------- everything else heard
void Gateway::onFrame(const uint8_t* f, uint8_t n, uint32_t now) {
  lastFrameMs_ = now | 1;
  if (n < 5) return;
  const uint8_t m = n - 1;                       // without the CRC byte

  // Module $2A replies: 6C F1 <module> 6A <DPID> <data>
  if (f[1] == opt_.node && f[3] == 0x6A) {
    const uint8_t mod = f[2], dp = f[4], dn = m - 5;
    const uint8_t* d = f + 5;
    if (mod == 0x28 && dp == 0x20 && dn >= 4) { memcpy(wheelRaw, d, 4); wheelMs = now; absReply(P_WHEEL, 1, now); }
    else if (mod == 0x28 && dp == 0x41 && dn >= 6) { brakeV = d[5] * 5.0f / 255.0f; brakeMs = now; absReply(P_BRAKE, 4, now); }
    else if (mod == 0x28 && dp == 0x40 && dn >= 6) {
      steerEF = (int16_t)(((uint16_t)d[4] << 8) | d[5]); steerMs = now; absReply(P_STEER, 2, now);
    }
    else if (mod == 0x60 && dp == 0x12 && dn >= 2) { oilB = d[1]; oilMs = now; done(P_OIL, now); }
    return;
  }
  // PCM Mode 22 replies (fallback): 6C F1 10 62 <hi> <lo> <value>
  if (f[1] == opt_.node && f[2] == 0x10 && f[3] == 0x62 && m >= 7) {
    if (f[4] == 0x19 && f[5] == 0x40) { transRaw = f[6]; transMs = now; done(P_TRANS, now); }
    else if (f[4] == 0x11 && f[5] == 0x5C) { oilPRaw = f[6]; oilPMs = now; done(P_OILP, now); }
    return;
  }
  // Mode 01 replies (fallback): 48 6B 10 41 <PID> <data>
  if (f[0] == 0x48 && f[1] == 0x6B && f[3] == 0x41 && m >= 6) {
    const uint8_t pid = f[4];
    if (pid == 0x0C && m >= 7 && opt_.useJ1850Rpm) { rpm = ((f[5] << 8) | f[6]) / 4.0f; rpmMs = now; done(P_RPM, now); }
    else if (pid == 0x0D) { speedKph = f[5]; spdMs = now; done(P_SPD, now); }
    else if (pid == 0x11) { tpsPct = f[5] * 100.0f / 255.0f; tpsMs = now; done(P_TPS, now); }
    else if (pid == 0x05) { cltC = (int)f[5] - 40; cltMs = now; done(P_CLT, now); }
    return;
  }
  // Passive broadcasts
  if (opt_.useJ1850Rpm && m >= 6 && f[0] == 0x88 && f[1] == 0x1B && f[2] == 0x10 && f[3] == 0x10) {
    rpm = (((uint16_t)f[4] << 8) | f[5]) / 4.0f; rpmMs = now;
  } else if (m >= 5 && f[0] == 0x68 && f[1] == 0x49 && f[2] == 0x10 && f[3] == 0x10) {
    cltC = (int)f[4] - 40; cltMs = now;
  } else if (m >= 6 && f[0] == 0xA8 && f[1] == 0x73 && f[2] == 0x60 && f[3] == 0x08) {
    float v = (((uint16_t)f[4] << 8) | f[5]) / 100.0f;
    if (v >= 6.0f && v <= 18.0f) { bcBattV = v; battMs = now; }
  } else if (m >= 6 && f[0] == 0xA8 && f[1] == 0x83 && f[2] == 0x10 && f[3] == 0x13) {
    fuelRaw = (uint16_t)((f[4] << 8) | f[5]); fuelMs = now;
  }
}

// Broadcast-only values (battery, fuel): valid while the bus is active, or for battHoldMs.
bool Gateway::held(uint32_t t, uint32_t now) const {
  if (!t) return false;
  if (lastFrameMs_ && now - lastFrameMs_ < opt_.busQuietMs) return true;   // bus active
  return now - t < opt_.battHoldMs;                                        // then held, as canTask
}

// ---------------------------------------------------------------- polling
// One ABS reply. In combined mode the request is finished once all three are in.
void Gateway::absReply(Item single, uint8_t bit, uint32_t now) {
  if (awaiting_ && awaitItem_ == P_ABS) {
    absGot_ |= bit;
    if (absGot_ == 7) {
      const uint32_t d = now - reqMs_;
      absReplyMs = absReplyMs ? (uint16_t)((absReplyMs * 7u + d) / 8u) : (uint16_t)d;
      absPartial_ = 0; done(P_ABS, now);
    }
  } else {
    done(single, now);
  }
}

bool Gateway::polling(Item it) const {
  switch (it) {
    case P_ABS:   return absCombined_;
    case P_WHEEL: case P_STEER: case P_BRAKE: return !absCombined_;
    case P_OIL:   return true;
    case P_RPM:   return opt_.useJ1850Rpm && (fallback_ || !mgr_.slotOk(map_.engIdx, map_.rpmSlot));
    case P_SPD:   return fallback_ || !mgr_.slotOk(map_.engIdx, map_.spdSlot);
    case P_TPS:   return fallback_ || !mgr_.slotOk(map_.engIdx, map_.tpsSlot);
    case P_CLT:   return fallback_ || !mgr_.slotOk(map_.engIdx, map_.cltSlot);
    case P_TRANS: return fallback_ || !mgr_.slotOk(map_.ptIdx, map_.transSlot);
    case P_OILP:  return fallback_ || !mgr_.slotOk(map_.ptIdx, map_.oilPSlot);
    default:      return false;
  }
}

void Gateway::done(Item it, uint32_t now) {
  pollsOk++;
  fails_[it] = 0; holdoff_[it] = 0;
  if (awaiting_ && awaitItem_ == it) { awaiting_ = false; lastDoneMs_ = now; }
}

bool Gateway::eligible(Item it, uint32_t now) const {
  if (!polling(it) || (holdoff_[it] && (int32_t)(now - holdoff_[it]) < 0)) return false;
  if (it == P_OIL && lastOilReqMs_ && now - lastOilReqMs_ < opt_.oilEveryMs) return false;
  return true;
}

void Gateway::pollTask(uint32_t now) {
  // Poll the PCM values whenever no DPID packet has arrived for 3 s. (Going by packets,
  // not by the RUN state: a PCM that accepts the setup but rejects $2A passes through
  // RUN every second without ever streaming.)
  if (mgr_.stats.packets != lastPackets_) { lastPackets_ = mgr_.stats.packets; lastRunMs_ = now; }
  fallback_ = now - lastRunMs_ > 3000;

  const uint32_t tmo = (awaiting_ && awaitItem_ == P_ABS) ? opt_.absTimeoutMs : opt_.pollTimeoutMs;
  if (awaiting_ && now - reqMs_ > tmo) {
    awaiting_ = false; lastDoneMs_ = now; pollTimeouts++;
    if (awaitItem_ == P_ABS && (absGot_ & 1) && absGot_ != 7) {
      // Wheels came back but not steering/brake: this ABS answers only the first DPID
      // of a list. After 5 such requests ask one DPID at a time instead.
      if (++absPartial_ >= 5) absCombined_ = false;
    } else if (++fails_[awaitItem_] >= 3) {
      holdoff_[awaitItem_] = now + 10000;   // module not answering: back off 10 s
    }
  }

  // Turn-taking with the DPID manager. In poll mode each $2A cycle gives us one turn
  // (two when the cluster oil poll is due), so PCM and ABS updates come equally often.
  // Never transmit while the PCM's $2A replies are due or the manager is sending, and
  // hold the manager's next $2A while our turn isn't used up yet.
  const bool strict = mgr_.pollMode();
  if (strict && mgr_.pollCount() != seenPollCount_) {
    seenPollCount_ = mgr_.pollCount();
    turns_ = (eligible(P_OIL, now) ? 2 : 1);
  }
  bool any = false;
  for (uint8_t k = 0; k < P_COUNT && !any; k++) any = eligible((Item)k, now);
  const bool wantTurn = strict && turns_ > 0 && any;
  struct Hold { dpid::Manager& m; bool h; ~Hold() { m.holdTx(h); } } hold{mgr_, true};
  hold.h = awaiting_ || wantTurn;
  if (awaiting_ || now - lastDoneMs_ < opt_.pollGapMs) return;
  if (mgr_.busy(now)) return;
  if (strict && !wantTurn) { hold.h = false; return; }

  for (uint8_t k = 0; k < P_COUNT; k++) {
    Item it = (Item)next_;
    next_ = (uint8_t)((next_ + 1) % P_COUNT);
    if (!eligible(it, now)) continue;
    // the oil poll is the extra turn: take ABS first when it's due too
    if (it == P_OIL && strict && turns_ == 2 && eligible(P_ABS, now)) it = P_ABS, next_ = P_OIL;

    uint8_t req[8]; uint8_t len = 0;
    switch (it) {
      case P_ABS: {
        const uint8_t r[] = {0x6C, 0x28, opt_.node, 0x2A, 0x01, 0x20, 0x40, 0x41};  // three replies
        memcpy(req, r, len = 8);
        absGot_ = 0;
        break;
      }
      case P_WHEEL: case P_STEER: case P_BRAKE: case P_OIL: {
        static const uint8_t mod[] = {0x28, 0x28, 0x28, 0x60}, dp[] = {0x20, 0x40, 0x41, 0x12};
        const uint8_t i = it - P_WHEEL;
        const uint8_t r[] = {0x6C, mod[i], opt_.node, 0x2A, 0x01, dp[i]};     // $2A rate 01 = one reply
        if (it == P_OIL) lastOilReqMs_ = now | 1;
        memcpy(req, r, len = 6);
        break;
      }
      case P_RPM: case P_SPD: case P_TPS: case P_CLT: {
        static const uint8_t pid[] = {0x0C, 0x0D, 0x11, 0x05};
        const uint8_t r[] = {0x68, 0x6A, opt_.node, 0x01, pid[it - P_RPM]};    // Mode 01, functional
        memcpy(req, r, len = 5);
        break;
      }
      case P_TRANS: case P_OILP: {
        const uint8_t hi = it == P_TRANS ? 0x19 : 0x11, lo = it == P_TRANS ? 0x40 : 0x5C;
        const uint8_t r[] = {0x6C, 0x10, opt_.node, 0x22, hi, lo, 0x01};       // Mode 22, as in the c5 sketch
        memcpy(req, r, len = 7);
        break;
      }
      default: continue;
    }
    if (!send_(sendCtx_, req, len)) return;
    pollsSent++;
    if (strict && turns_) turns_--;
    hold.h = true;
    awaiting_ = true; awaitItem_ = it; reqMs_ = now;
    return;
  }
}

// ---------------------------------------------------------------- CAN frames (same as canTask)
void Gateway::build(uint32_t now, Frames& o) {
  memset(&o, 0, sizeof o);
  o.id[0] = 0x600; o.id[1] = 0x601; o.id[2] = 0x602;

  // 0x600 engine
  const uint32_t FRESH_MS = 1000;
  bool vR = opt_.useJ1850Rpm && rpmMs && now - rpmMs < FRESH_MS;
  bool vS = spdMs && now - spdMs < FRESH_MS;
  bool vT = tpsMs && now - tpsMs < FRESH_MS;
  bool vC = cltMs && now - cltMs < 5000;
  uint16_t rpmRaw = vR ? (uint16_t)(rpm + 0.5f) : 0;
  uint8_t spd = vS ? (uint8_t)(speedKph < 255 ? speedKph : 255) : 0;
  uint8_t thr = vT ? (uint8_t)clampi((int)(tpsPct * 2.0f + 0.5f), 0, 200) : 0;
  uint8_t clt = vC ? (uint8_t)clampi(cltC + 40, 0, 255) : 0;
  uint8_t* e = o.data[0];
  e[0] = rpmRaw >> 8; e[1] = rpmRaw & 0xFF; e[2] = spd; e[3] = thr; e[4] = clt;
  e[5] = (vR ? 1 : 0) | (vS ? 2 : 0) | (vT ? 4 : 0) | (vC ? 8 : 0);
  e[6] = counter_ >> 8; e[7] = counter_ & 0xFF;
  counter_++;

  // 0x601 chassis
  bool vW = wheelMs && now - wheelMs < 2000;
  bool vB = brakeMs && now - brakeMs < 2000;
  bool vO = oilMs && now - oilMs < 5000;
  const bool pcmV = pcmBattMs && now - pcmBattMs < 2000;
  battV = pcmV ? pcmBattV : bcBattV;
  bool vV = pcmV || held(battMs, now);
  float bp = (brakeV - opt_.brakeVRest) * opt_.brakePctAtMax / (opt_.brakeVMax - opt_.brakeVRest);
  uint8_t* c = o.data[1];
  for (uint8_t k = 0; k < 4; k++) c[k] = vW ? wheelRaw[k] : 0;
  c[4] = vB ? (uint8_t)clampi((int)(bp * 2.0f + 0.5f), 0, 200) : 0;
  c[5] = vO ? oilB : 0;
  c[6] = vV ? (uint8_t)clampi((int)(battV * 10.0f + 0.5f), 0, 255) : 0;
  c[7] = (vW ? 1 : 0) | (vB ? 2 : 0) | (vO ? 4 : 0) | (vV ? 8 : 0);

  // 0x602 powertrain
  bool vTr = transMs && now - transMs < 5000;
  bool vOP = oilPMs && now - oilPMs < 2000;
  bool vSt = steerMs && now - steerMs < 2000;
  bool vF  = held(fuelMs, now);
  int16_t st = vSt ? steerEF : 0;
  uint8_t* p = o.data[2];
  p[0] = vTr ? transRaw : 0;
  p[1] = vOP ? oilPRaw : 0;
  p[2] = (vTr ? 1 : 0) | (vOP ? 2 : 0) | (vSt ? 4 : 0);
  p[3] = (uint8_t)((uint16_t)st >> 8);
  p[4] = (uint8_t)((uint16_t)st & 0xFF);
  p[5] = vF ? (fuelRaw >> 8) : 0;
  p[6] = vF ? (fuelRaw & 0xFF) : 0;
  p[7] = vF ? 1 : 0;
}

}  // namespace c5
