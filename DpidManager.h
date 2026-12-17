// DpidManager: GM Class 2 DPID streaming ($2C define + $2A request) over the
// J1850 VPW coprocessor's host protocol v2.1 (firmware v3, SPI link).
//
// Portable C++ (no Arduino dependency) so it can be tested on a PC.
// The sketch supplies a HostIo that wraps J1850Link::sendCommand/readFrame.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace dpid {

// ---- host protocol v2.1 command / event codes (see firmware v2/v3 notes) ----
enum : uint8_t {
  CMD_RX_MODE    = 0x01,
  CMD_SEND       = 0x02,
  CMD_REQUEST    = 0x03,
  CMD_SET_CONFIG = 0x04,
  CMD_SET_FILTER = 0x08,
  CMD_IDENTIFY   = 0x49,

  EV_ACK         = 0x06,
  EV_NACK        = 0x15,  // ASSUMPTION: check the NACK code in protocol.h
  EV_RX          = 0x10,
  EV_RESPONSE    = 0x11,
  EV_REQ_DONE    = 0x12,
};

// $2A rate byte. Meanings vary by module; these are the common ones.
enum Rate : uint8_t {
  RATE_STOP   = 0x00,
  RATE_ONCE   = 0x01,
  RATE_SLOW   = 0x02,   // ~1 s
  RATE_MEDIUM = 0x03,   // ~200 ms
  RATE_FAST   = 0x04,   // ~50 ms (some PCMs: 0x14)
};

struct PidSlot {
  uint16_t pid;  // GM 2-byte PID (e.g. 0x000C RPM)
  uint8_t  len;  // bytes the PID occupies in the packet, 1..6
};

struct DpidDef {
  uint8_t id;          // DPID number, usually 0xF0..0xFE
  uint8_t nslots;
  PidSlot slots[6];    // packed in order from position 1; total len <= 6
};

struct Config {
  uint8_t  pcm            = 0x10;   // PCM physical address
  uint8_t  tester         = 0xF1;   // our node address (firmware default F1)
  uint8_t  rate           = RATE_FAST;
  uint16_t defineTimeoutMs = 200;   // REQUEST window for each $2C
  uint8_t  defineRetries  = 2;      // extra tries per $2C after a timeout
  uint16_t testerPresentMs = 2000;  // $3F period
  uint16_t staleMs        = 0;      // 0 = auto from rate (stream watchdog)
  uint16_t backoffMs      = 1000;   // wait before re-trying after a failure
  uint16_t cmdTimeoutMs   = 1500;   // ACK wait (> firmware 1 s arbitration timeout)
  bool     disableNormalComms = false; // send $28 before $2A (frees bus time)
  // true: a PID the PCM refuses in $2C (7F response) is skipped and remembered;
  // the rest still streams. Check slotOk() before using a value. A DPID with no
  // accepted PID is left out of $2A. false: a refusal restarts the sequence.
  bool     skipRejected = false;
  uint16_t refusedBackoffMs = 30000;  // wait this long when the PCM refused every PID
  uint16_t pollIntervalMs = 50;       // poll mode ($2A rate 01): ask again no sooner than this
  uint16_t pollTimeoutMs = 250;       // poll mode: ask again after this even if a reply is missing
  uint16_t refreshMs = 0;             // streaming: re-send $2A this often (0 = only when it stalls)
  uint8_t  firstFormat = 0;           // $2A format to try first (4 = poll mode); see the .cpp
};

class HostIo {
 public:
  virtual ~HostIo() {}
  // Queue one host-protocol command. false = link queue full (retried later).
  virtual bool send(uint8_t cmd, const uint8_t* data, uint8_t len) = 0;
  // Pop one device event. false = nothing waiting. data must hold 64 bytes.
  virtual bool read(uint8_t& cmd, uint8_t* data, uint8_t& len) = 0;
  virtual uint32_t nowMs() = 0;
  virtual void log(const char* msg) = 0;
};

// Called for every DPID packet. data is always 6 bytes (zero-padded).
typedef void (*PacketFn)(void* ctx, uint8_t index, uint8_t dpid,
                         const uint8_t* data, uint32_t tMs);

enum State : uint8_t {
  ST_IDENTIFY, ST_CONFIG, ST_DEFINE, ST_START, ST_RUN, ST_BACKOFF, ST_INVALID
};

struct Stats {
  uint32_t packets;      // 6A packets received
  uint32_t restarts;     // times the sequence started over
  uint32_t defineFails;  // $2C rejected or unanswered
  uint32_t nrcs;         // 7F negative responses seen
  uint8_t  lastNrcMode;
  uint8_t  lastNrc;
  uint32_t txFails;      // SEND NACKed / REQUEST not sent
  uint32_t rearms;       // stream went quiet and $2A was sent again
  uint16_t pollReplyMs;  // poll mode: $2A sent -> last DPID reply in (smoothed)
};

class Manager {
 public:
  static const uint8_t kMaxDefs = 6;   // $2A frame fits 6 DPIDs (12-byte limit)

  Manager(HostIo& io, const DpidDef* defs, uint8_t ndefs, const Config& cfg);

  // Checks the table. On error writes a message and returns false.
  bool validate(char* err, size_t errLen) const;

  void onPacket(PacketFn fn, void* ctx) { fn_ = fn; ctx_ = ctx; }
  void poll();                        // call every loop pass
  void restart(const char* why);      // drop everything and start over
  State state() const { return st_; }
  const char* stateName() const;
  uint32_t lastSeenMs(uint8_t index) const { return lastSeen_[index]; }
  // false if the PCM refused this PID (skipRejected only). Survives restarts.
  bool slotOk(uint8_t index, uint8_t slot) const { return !(rejected_[index] & (1u << slot)); }
  // true if at least one PID of this DPID is accepted, so the DPID is streamed.
  bool dpidActive(uint8_t index) const;
  // $2A format in use (0-4, see startRate() in the .cpp; 4 = poll mode). Fixed once packets arrive.
  static const uint8_t kFormats = 5;
  uint8_t startFormat() const { return startFmt_; }
  bool startFormatFound() const { return startLocked_; }
  void clearRejected() { for (uint8_t i = 0; i < kMaxDefs; i++) rejected_[i] = 0; }
  // Bus turn-taking with other requests on the same bus (ABS/cluster polls). While
  // holdTx(true), no $2A or tester present is sent. busy() is true while a command is
  // being sent or, in poll mode, the PCM's replies to the last $2A are still due:
  // nobody else should transmit then (a frame sent into the reply window costs replies).
  void holdTx(bool h) { hold_ = h; }
  bool busy(uint32_t now) const;
  // Poll mode running: the PCM is asked with $2A 01 each cycle. pollCount() goes up by
  // one with every $2A sent, so another bus user can take exactly one turn per cycle.
  bool pollMode() const { return st_ == ST_RUN && startLocked_ && startRate() == RATE_ONCE; }
  uint32_t pollCount() const { return pollCount_; }
  Stats stats;

  // Big-endian raw value of one slot from a received packet.
  static uint32_t slotRaw(const DpidDef& def, uint8_t slot, const uint8_t* data);

 private:
  enum Wait : uint8_t { W_NONE, W_ACK, W_REQ };

  bool issue(uint8_t cmd, const uint8_t* d, uint8_t n, Wait w, uint32_t tmo);
  void handleEvent(uint8_t cmd, const uint8_t* d, uint8_t n);
  void handleBusFrame(const uint8_t* f, uint8_t n);
  void advance();
  void fail(const char* why, uint32_t backoffMs = 0);   // 0 = cfg_.backoffMs
  uint16_t staleLimit() const;
  void logf(const char* fmt, ...);

  HostIo& io_;
  const DpidDef* defs_;
  uint8_t ndefs_;
  Config cfg_;
  PacketFn fn_ = nullptr;
  void* ctx_ = nullptr;

  State st_ = ST_IDENTIFY;
  uint8_t step_ = 0;         // sub-step within a state
  uint8_t defIdx_ = 0, slotIdx_ = 0, tries_ = 0;

  Wait wait_ = W_NONE;
  uint32_t waitStart_ = 0, waitTmo_ = 0;
  bool gotAck_ = false, gotNack_ = false, gotDone_ = false;
  uint8_t doneStatus_ = 0, ackData_ = 0;
  uint8_t resp_[16]; uint8_t respLen_ = 0;

  uint32_t stateStart_ = 0, lastTp_ = 0, runStart_ = 0;
  uint32_t lastSeen_[kMaxDefs] = {0};
  uint8_t rejected_[kMaxDefs] = {0};   // bit per slot refused by the PCM
  uint8_t rearms_ = 0;                 // $2A re-sends since the last packet
  uint32_t backoffNow_ = 1000;
  bool clearOnRetry_ = false;
  uint8_t startFmt_ = 0, startTries_ = 0;
  bool startLocked_ = false, startNrc_ = false;
  uint32_t startSentMs_ = 0, packetsAtStart_ = 0, lastPollMs_ = 0;
  uint8_t gotMask_ = 0;
  bool hold_ = false;
  uint32_t pollCount_ = 0;
  bool repliesDue(uint32_t now) const;               // DPIDs answered since the last poll request
  uint8_t startRate() const;
  uint8_t buildStart(uint8_t* c) const;
  bool startPadded() const;

  bool skipToAcceptedSlot();           // move defIdx_/slotIdx_ past refused slots; false = done
};

}  // namespace dpid
