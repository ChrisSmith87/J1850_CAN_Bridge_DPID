// Hc58Host: drives an XC68HC58 J1850 VPW data link controller over SPI and
// presents it to DpidManager as if it were the STM32 coprocessor (host
// protocol v2.1 subset). DpidManager runs unchanged on either board.
//
// HC58 behaviour used here comes from the garnerm91/J1850 examples and from
// raw logs on a C5 (c5_vpw_sniff_poll.ino), not from the Motorola datasheet:
//   one SPI cycle = 2 bytes out (data, command), 2 bytes back (status, data)
//   commands: 0x18 config (data 0x12), 0x02 read, 0x14/0x04/0x0C TX first/middle/last
//   read status: 00/03/10/13 nothing new; bit7 + (bit6|bit5) end of frame
//                (data 0x30 = our own frame went out); anything else = data byte
//   the HC58 adds the CRC on transmit and echoes our own frames back.
//
// Portable C++: the sketch supplies an Hc58Port with the real SPI cycle.
#pragma once
#include "DpidManager.h"

class Hc58Port {
 public:
  virtual ~Hc58Port() {}
  // One CS-low exchange: send b1 then b2, return status and data. gapUs = settle time around CS.
  virtual void cycle(uint8_t b1, uint8_t b2, uint8_t& st, uint8_t& d, uint16_t gapUs) = 0;
  virtual uint32_t ms() = 0;
  virtual uint32_t us() = 0;
  virtual void log(const char* msg) = 0;
};

struct Hc58Config {
  uint8_t  node        = 0xF1;   // our source address (echoes from it are dropped)
  uint8_t  configData  = 0x12;   // init cycle: (configData, 0x18) as in the repo examples
  uint8_t  configCmd   = 0x18;
  uint16_t rxGapUs     = 50;     // CS settle for reads (your sniffer: 50 us)
  uint16_t txGapUs     = 1000;   // CS settle per TX byte (repo write example: 1 ms)
  uint32_t frameIdleUs = 5000;   // close a frame if no end marker within this gap
  uint8_t  maxReadsPerPump = 24; // SPI reads per pump() before returning to the loop
  bool     rxHasCrc    = false;  // true if the HC58 passes the CRC byte to us (see README)
  bool     rawDebug    = false;  // log every status/data pair that isn't "nothing new"
  bool     readDuringTx = true;  // read received bytes between transmitted bytes (see transmit())
};

class Hc58Host : public dpid::HostIo {
 public:
  Hc58Host(Hc58Port& port, const Hc58Config& cfg = Hc58Config());

  void begin();     // config cycle; call after the HC58 reset pulse
  void pump();      // read whatever the HC58 has; call every loop pass
  // Put a frame on the bus outside DpidManager (module polls). No ACK event is
  // generated, so DpidManager never sees it. Max 11 bytes (the HC58 adds the CRC).
  bool sendRaw(const uint8_t* b, uint8_t n) { if (n < 1 || n > 11) return false; transmit(b, n); return true; }

  // dpid::HostIo
  bool send(uint8_t cmd, const uint8_t* data, uint8_t len) override;
  bool read(uint8_t& cmd, uint8_t* data, uint8_t& len) override;
  uint32_t nowMs() override { return port_.ms(); }
  void log(const char* msg) override { port_.log(msg); }

  // Optional tap: every complete frame heard (CRC byte appended), echoes included.
  typedef void (*FrameFn)(void* ctx, const uint8_t* f, uint8_t n, bool ownEcho);
  void onFrame(FrameFn fn, void* ctx) { tap_ = fn; tapCtx_ = ctx; }

  struct Stats {
    uint32_t frames, echoes, txFrames, txOkMarkers, idleClosed, overlong, eventsDropped;
  } stats;

  static uint8_t crc8(const uint8_t* b, uint8_t n);   // SAE J1850 CRC

 private:
  struct Ev { uint8_t cmd, len; uint8_t d[20]; };
  static const uint8_t kQ = 32;

  void push(uint8_t cmd, const uint8_t* d, uint8_t n);
  void transmit(const uint8_t* b, uint8_t n);
  void frameDone();
  bool passesFilter(const uint8_t* f, uint8_t n) const;
  void checkRequest();

  Hc58Port& port_;
  Hc58Config cfg_;
  FrameFn tap_ = nullptr; void* tapCtx_ = nullptr;

  Ev q_[kQ]; uint8_t qHead_ = 0, qCount_ = 0;

  uint8_t frame_[24]; uint8_t frameLen_ = 0; uint32_t lastByteUs_ = 0;

  uint8_t rxMode_ = 0;
  uint8_t nFilt_ = 0; uint8_t filt_[4][6];

  bool reqActive_ = false;
  uint8_t reqTarget_ = 0, reqSrc_ = 0, reqMax_ = 0, reqCount_ = 0, reqMode_ = 0;
  bool reqFunctional_ = false;
  uint32_t reqDeadline_ = 0;
};
