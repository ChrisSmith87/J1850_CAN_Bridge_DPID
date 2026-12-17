#include "Hc58Host.h"
#include <stdio.h>
#include <string.h>

using namespace dpid;

Hc58Host::Hc58Host(Hc58Port& port, const Hc58Config& cfg) : port_(port), cfg_(cfg) {
  memset(&stats, 0, sizeof(stats));
}

uint8_t Hc58Host::crc8(const uint8_t* b, uint8_t n) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < n; i++) {
    crc ^= b[i];
    for (int k = 0; k < 8; k++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
  }
  return (uint8_t)~crc;
}

void Hc58Host::begin() {
  uint8_t st, d;
  port_.cycle(cfg_.configData, cfg_.configCmd, st, d, cfg_.rxGapUs);
  frameLen_ = 0; qCount_ = 0; reqActive_ = false; rxMode_ = 0; nFilt_ = 0;
}

// ---------------------------------------------------------------- events
void Hc58Host::push(uint8_t cmd, const uint8_t* d, uint8_t n) {
  if (qCount_ >= kQ) { stats.eventsDropped++; return; }
  Ev& e = q_[(qHead_ + qCount_) % kQ];
  e.cmd = cmd;
  e.len = n > sizeof e.d ? sizeof e.d : n;
  if (e.len) memcpy(e.d, d, e.len);
  qCount_++;
}

bool Hc58Host::read(uint8_t& cmd, uint8_t* data, uint8_t& len) {
  pump();
  if (!qCount_) return false;
  Ev& e = q_[qHead_];
  cmd = e.cmd; len = e.len; memcpy(data, e.d, e.len);
  qHead_ = (qHead_ + 1) % kQ; qCount_--;
  return true;
}

// ---------------------------------------------------------------- transmit
void Hc58Host::transmit(const uint8_t* b, uint8_t n) {
  // Don't start while a frame is being received: finish reading it first (max 20 ms).
  const uint32_t t0 = port_.us();
  do { pump(); } while (frameLen_ && (uint32_t)(port_.us() - t0) < 20000);

  uint8_t st, d;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t cmd = (i == 0) ? 0x14 : (i == n - 1) ? 0x0C : 0x04;
    port_.cycle(b[i], cmd, st, d, cfg_.txGapUs);
    // The HC58 only holds a few received bytes. Loading a frame takes ~15 ms, so keep
    // reading between bytes or replies arriving meanwhile are lost (seen on the car as
    // one DPID's header fused with another's data).
    if (cfg_.readDuringTx) pump();
  }
  stats.txFrames++;
}

bool Hc58Host::send(uint8_t cmd, const uint8_t* d, uint8_t n) {
  static const uint8_t kIdent = 0x4A;
  switch (cmd) {
    case CMD_IDENTIFY:
      push(EV_ACK, &kIdent, 1);
      return true;

    case CMD_SET_CONFIG:        // GM NB / node address: the HC58 config cycle covers this
      push(EV_ACK, nullptr, 0);
      return true;

    case CMD_RX_MODE:
      rxMode_ = n ? d[0] : 0;
      push(EV_ACK, nullptr, 0);
      return true;

    case CMD_SET_FILTER: {
      uint8_t cnt = n ? d[0] : 0;
      if (cnt > 4 || n < 1 + cnt * 6) { push(EV_NACK, nullptr, 0); return true; }
      nFilt_ = cnt;
      for (uint8_t i = 0; i < cnt; i++) memcpy(filt_[i], d + 1 + i * 6, 6);
      push(EV_ACK, nullptr, 0);
      return true;
    }

    case CMD_SEND:
      if (n < 1 || n > 11) { push(EV_NACK, nullptr, 0); return true; }   // 12 bytes with CRC
      transmit(d, n);
      push(EV_ACK, nullptr, 0);
      return true;

    case CMD_REQUEST: {
      if (n < 4 || n - 3 > 11 || reqActive_) { push(EV_NACK, nullptr, 0); return true; }
      const uint8_t* f = d + 3;
      uint16_t win = (uint16_t)((d[0] << 8) | d[1]);
      push(EV_ACK, nullptr, 0);
      transmit(f, n - 3);
      reqActive_ = true;
      reqFunctional_ = (f[0] & 0x04) == 0;      // header bit 2: 1 physical, 0 functional
      reqTarget_ = f[1]; reqSrc_ = f[2]; reqMode_ = n - 3 >= 4 ? f[3] : 0;
      reqMax_ = d[2]; reqCount_ = 0;
      reqDeadline_ = port_.ms() + win;
      return true;
    }

    default:
      push(EV_NACK, nullptr, 0);
      return true;
  }
}

// ---------------------------------------------------------------- receive
bool Hc58Host::passesFilter(const uint8_t* f, uint8_t n) const {
  if (nFilt_ == 0) return true;
  if (n < 3) return false;
  for (uint8_t i = 0; i < nFilt_; i++) {
    const uint8_t* F = filt_[i];
    if (((f[0] ^ F[0]) & F[3]) == 0 && ((f[1] ^ F[1]) & F[4]) == 0 && ((f[2] ^ F[2]) & F[5]) == 0) return true;
  }
  return false;
}

void Hc58Host::frameDone() {
  if (frameLen_ == 0) return;
  uint8_t f[sizeof frame_ + 1];
  uint8_t n = frameLen_;
  memcpy(f, frame_, n);
  frameLen_ = 0;
  if (!cfg_.rxHasCrc) f[n] = crc8(f, n), n++;   // keep "frame includes CRC" like the STM32
  stats.frames++;

  bool echo = n >= 3 && f[2] == cfg_.node;
  if (tap_) tap_(tapCtx_, f, n, echo);
  if (echo) { stats.echoes++; return; }

  if (reqActive_ && n >= 4) {
    bool match = reqFunctional_ ? (f[1] == (uint8_t)(reqTarget_ + 1))
                                : (f[1] == reqSrc_ && f[2] == reqTarget_);
    // Only a reply to the same mode (positive = mode + 40, or 7F <mode>), so a
    // module poll answered in the same window can't be taken for it.
    match = match && n >= 5 && (f[3] == (uint8_t)(reqMode_ + 0x40) || (f[3] == 0x7F && f[4] == reqMode_));
    if (match) {
      push(EV_RESPONSE, f, n);
      reqCount_++;
      checkRequest();
      return;
    }
  }
  if (rxMode_ == 1 && passesFilter(f, n)) push(EV_RX, f, n);
}

void Hc58Host::checkRequest() {
  if (!reqActive_) return;
  bool full = reqMax_ && reqCount_ >= reqMax_;
  if (full || (int32_t)(port_.ms() - reqDeadline_) >= 0) {
    uint8_t done[4] = {(uint8_t)(reqCount_ ? 0 : 1), reqCount_, 0, 0};
    push(EV_REQ_DONE, done, 4);
    reqActive_ = false;
  }
}

void Hc58Host::pump() {
  for (uint8_t i = 0; i < cfg_.maxReadsPerPump; i++) {
    uint8_t st, d;
    port_.cycle(0x00, 0x02, st, d, cfg_.rxGapUs);

    if (st == 0x00 || st == 0x03 || st == 0x10 || st == 0x13) break;   // nothing new

    if (cfg_.rawDebug) {
      char b[32]; snprintf(b, sizeof b, "HC58 ST %02X DATA %02X", st, d); port_.log(b);
    }
    if ((st & 0x80) && (st & 0x60)) {                                     // end of frame
      if (d == 0x30) stats.txOkMarkers++;
      frameDone();
      continue;
    }
    if (frameLen_ < sizeof frame_) frame_[frameLen_++] = d;
    else stats.overlong++;
    lastByteUs_ = port_.us();
  }
  if (frameLen_ && (uint32_t)(port_.us() - lastByteUs_) > cfg_.frameIdleUs) {
    stats.idleClosed++;
    frameDone();
  }
  checkRequest();
}
