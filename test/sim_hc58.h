// Fake XC68HC58 + fake C5 bus (PCM 0x10, ABS 0x28, cluster 0x60) for the PC tests.
#pragma once
#include "Hc58Host.h"
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <set>
#include <vector>
using namespace dpid;

struct RxByte { uint64_t at; uint8_t st, d; uint32_t fid; };

struct Sim : Hc58Port {
  uint64_t t = 0;                    // microseconds
  std::deque<RxByte> fifo;
  uint8_t lastD = 0;
  std::vector<uint8_t> txBuf;
  uint64_t busFree = 0;
  bool endMarkers = true;
  bool verbose = false;
  uint32_t cycles = 0, configSeen = 0, rxLost = 0;
  size_t rxCap = 0;                    // 0 = unlimited; real HC58 holds only a few bytes
  // collide: a frame we send while a reply is due (queued, not yet started) wipes that
  // reply out, as seen on the car when ABS polls went out during the PCM's $2A replies.
  bool collide = false; uint32_t collisions = 0, nextFid = 1;
  std::map<uint32_t, std::pair<uint64_t, bool>> frameStart;   // fid -> (start, own)

  // ---- PCM
  bool awake = true;
  uint16_t rejectPid = 0xFFFF;
  struct Slot { uint8_t pos, len; uint16_t pid; };
  std::map<uint8_t, std::vector<Slot>> defs;
  std::map<uint8_t, uint64_t> period;
  std::map<uint8_t, uint64_t> nextAt;
  uint64_t lastTp = 0;
  uint32_t tp = 0, defines = 0;

  // put one frame on the bus: bytes arrive ~0.8 ms apart, then the end marker
  void busFrame(const std::vector<uint8_t>& f, bool own, uint64_t earliest) {
    uint64_t s = earliest > busFree ? earliest : busFree;
    uint64_t at = s;
    uint32_t fid = nextFid++;
    frameStart[fid] = {s, own};
    for (size_t i = 0; i < f.size(); i++) {
      at += 800;
      uint8_t st = own ? 0x20 : ((i & 1) ? 0x50 : 0x40);
      fifo.push_back({at, st, f[i], fid});
    }
    at += 1000;                                   // CRC + EOD
    if (endMarkers) fifo.push_back({at, (uint8_t)(own ? 0xA0 : 0xC0), (uint8_t)(own ? 0x30 : 0x00), fid});
    busFree = at + (endMarkers ? 300 : 8000);     // without markers, leave idle gaps
  }

  uint32_t pidValue(uint16_t pid) {
    switch (pid) {
      case 0x000C: return 2500 * 4;
      case 0x000D: return 100;
      case 0x0011: return 51;
      case 0x0005: return 92 + 40;
      case 0x000F: return 30 + 40;
      case 0x1940: return 80 + 40;
      case 0x115C: return 100;
      case 0x1141: return 125;          // ignition voltage 12.5 V (raw / 10)
      case 0x002F: return 223;          // fuel level 87.5 %
      case 0x1155: return 107;          // fuel sender 2.10 V
      default: return 0;
    }
  }

  // ---- extra C5 behaviour for the gateway tests
  std::set<uint16_t> rejectSet;        // PIDs refused in $2C (NRC 31)
  bool refuseAll2C = false;            // 7F 2C 11 to every definition
  bool silent2C = false;               // no answer at all to $2C
  uint32_t nrc22Count = 0;             // answer the first N definitions with 7F 2C 22
  // $2A strictness: 0 = accept anything; otherwise only this rate, and (startPad) exactly 4 DPID slots padded with 00
  uint8_t startRate = 0; bool startPad = false;
  uint32_t mode01Req = 0, mode22Req = 0, moduleReq = 0, moduleMultiReq = 0;
  bool absFirstOnly = false;
  uint8_t wheels[4] = {10, 20, 30, 40};
  uint8_t brakeByteF = 0x40, oilByteB = 130;
  int16_t steer = -200;

  void pcmHears(const std::vector<uint8_t>& f) {
    if (!awake || f.size() < 4) return;
    uint64_t when = busFree + 2000;
    if (f[0] == 0x8C && f[1] == 0xFE && f[3] == 0x3F) { lastTp = t; tp++; return; }
    // Mode 01 functional: 68 6A F1 01 <pid>  ->  48 6B 10 41 <pid> <data>
    if (f[0] == 0x68 && f[1] == 0x6A && f[3] == 0x01 && f.size() >= 5) {
      mode01Req++;
      uint8_t pid = f[4]; uint32_t v = pidValue(pid);
      if (pid == 0x0C) busFrame({0x48, 0x6B, 0x10, 0x41, pid, (uint8_t)(v >> 8), (uint8_t)v}, false, when);
      else busFrame({0x48, 0x6B, 0x10, 0x41, pid, (uint8_t)v}, false, when);
      return;
    }
    // ABS / cluster one-shot DPIDs: 6C <mod> F1 2A 01 <dp>  ->  6C F1 <mod> 6A <dp> <6 bytes>
    // A list of DPIDs gets one reply each (absFirstOnly: only the first, like a module
    // that doesn't take lists).
    if ((f[1] == 0x28 || f[1] == 0x60) && f[3] == 0x2A && f.size() >= 6) {
      moduleReq++;
      if (f.size() > 6) moduleMultiReq++;
      uint8_t mod = f[1];
      for (size_t k = 5; k < f.size() && (k == 5 || !absFirstOnly); k++) {
        uint8_t dp = f[k];
        std::vector<uint8_t> r = {0x6C, 0xF1, mod, 0x6A, dp, 0, 0, 0, 0, 0, 0};
        if (mod == 0x28 && dp == 0x20) memcpy(&r[5], wheels, 4);
        else if (mod == 0x28 && dp == 0x41) r[10] = brakeByteF;
        else if (mod == 0x28 && dp == 0x40) { r[9] = (uint8_t)((uint16_t)steer >> 8); r[10] = (uint8_t)steer; }
        else if (mod == 0x60 && dp == 0x12) r[6] = oilByteB;
        else continue;
        busFrame(r, false, k == 5 ? when : busFree);
      }
      return;
    }
    if (f[1] != 0x10) return;
    // Mode 22: 6C 10 F1 22 hi lo 01  ->  6C F1 10 62 hi lo <value>
    if (f[3] == 0x22 && f.size() >= 6) {
      mode22Req++;
      busFrame({0x6C, 0xF1, 0x10, 0x62, f[4], f[5], (uint8_t)pidValue((f[4] << 8) | f[5])}, false, when);
      return;
    }
    if (f[3] == 0x2C) {
      if (silent2C) return;
      // LS1-style: 6C 10 F1 2C <dpid> <def> <pid1 hi lo> <pid2 hi lo | FF FF>, anything else = NRC 12
      if (f.size() != 10) { busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2C, f.size() > 4 ? f[4] : (uint8_t)0, 0x12}, false, when); return; }
      uint8_t id = f[4], def = f[5]; uint16_t pid = (f[6] << 8) | f[7];
      if (nrc22Count) { nrc22Count--; busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2C, id, def, f[6], f[7], 0x22}, false, when); return; }
      if (refuseAll2C) { busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2C, id, def, f[6], f[7], 0x11}, false, when); return; }
      if (pid == rejectPid || rejectSet.count(pid)) { busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2C, id, def, f[6], f[7], 0x31}, false, when); return; }
      uint8_t pos = (def >> 3) & 7, len = def & 7;
      auto& v = defs[id];
      for (auto it = v.begin(); it != v.end();) it = (it->pos == pos) ? v.erase(it) : it + 1;
      v.push_back({pos, len, pid});
      defines++;
      busFrame({0x6C, 0xF1, 0x10, 0x6C, id}, false, when);
    } else if (f[3] == 0x2A && f.size() >= 5) {
      if (f[4] == 0x00) { if (f.size() == 5) period.clear(); else for (size_t i = 5; i < f.size(); i++) period.erase(f[i]); return; }
      if (startRate && (f[4] != startRate || (startPad ? f.size() != 9 : false))) {
        busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2A, f[4], 0x12}, false, when); return;
      }
      if (startRate && !startPad && f.size() == 9 && f[8] == 0x00) {   // unpadded-only PCM rejects 00 slots
        busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2A, f[4], 0x12}, false, when); return;
      }
      uint64_t p = f[4] == 0x01 ? 1000000000000ULL : f[4] == 0x02 ? 1000000 : f[4] == 0x03 ? 200000 : 50000;   // 01 = once
      startReqs++; streamStart = t;
      for (size_t i = 5; i < f.size(); i++) {
        if (f[i] == 0x00) continue;                                       // padding
        if (!defs.count(f[i])) { busFrame({0x6C, 0xF1, 0x10, 0x7F, 0x2A, f[i], 0x31}, false, when); continue; }
        period[f[i]] = p; nextAt[f[i]] = when;
      }
      lastTp = t;
    }
  }

  bool broadcasts = false; uint64_t nextBc = 0;
  uint64_t streamStopUs = 0, streamStart = 0;   // >0: PCM stops streaming this long after each $2A
  uint32_t startReqs = 0;

  void tick() {
    if (!awake) return;
    if (broadcasts && t >= nextBc) {                 // battery 13.80 V and fuel 0x1234, every 500 ms
      nextBc = t + 500000;
      busFrame({0xA8, 0x73, 0x60, 0x08, 0x05, 0x64}, false, t);
      busFrame({0xA8, 0x83, 0x10, 0x13, 0x12, 0x34}, false, t);
    }
    if (!period.empty() && t - lastTp > 5000000) period.clear();   // no $3F for 5 s
    if (streamStopUs && !period.empty() && t - streamStart > streamStopUs) period.clear();
    for (auto& p : period) {
      if (t < nextAt[p.first]) continue;
      nextAt[p.first] = t + p.second;
      std::vector<uint8_t> f = {0x6C, 0xF1, 0x10, 0x6A, p.first, 0, 0, 0, 0, 0, 0};
      for (auto& s : defs[p.first]) {
        uint32_t v = pidValue(s.pid);
        for (int k = s.len - 1; k >= 0; k--) { f[5 + s.pos - 1 + k] = v & 0xFF; v >>= 8; }
      }
      busFrame(f, false, t);
    }
  }

  // ---- Hc58Port
  void cycle(uint8_t b1, uint8_t b2, uint8_t& st, uint8_t& d, uint16_t gapUs) override {
    cycles++;
    t += 2 * gapUs + 170;                       // 16 bits at 100 kHz + overhead
    tick();
    if (b2 == 0x18) { configSeen++; st = 0x10; d = lastD; return; }
    if (b2 == 0x14) { txBuf.assign(1, b1); st = 0x10; d = lastD; return; }
    if (b2 == 0x04) { txBuf.push_back(b1); st = 0x10; d = lastD; return; }
    if (b2 == 0x0C) {
      txBuf.push_back(b1);
      if (collide) {
        std::set<uint32_t> kill;
        for (auto& b : fifo) { auto& fs = frameStart[b.fid]; if (!fs.second && fs.first > t) kill.insert(b.fid); }
        if (!kill.empty()) {
          collisions += kill.size();
          std::deque<RxByte> keep;
          for (auto& b : fifo) if (!kill.count(b.fid)) keep.push_back(b);
          fifo.swap(keep);
          busFree = t;
          for (auto& b : fifo) if (b.at + 300 > busFree) busFree = b.at + 300;
        }
      }
      busFrame(txBuf, true, t);
      pcmHears(txBuf);
      st = 0x10; d = lastD; return;
    }
    // 0x02 read. A small receive buffer: if more than rxCap bytes have arrived
    // unread, the oldest are lost (as seen on the car: FE header + FD data).
    if (rxCap) {
      size_t avail = 0;
      for (auto& b : fifo) { if (b.at <= t) avail++; else break; }
      while (avail > rxCap) { fifo.pop_front(); avail--; rxLost++; }
    }
    if (!fifo.empty() && fifo.front().at <= t) {
      st = fifo.front().st; d = fifo.front().d; lastD = d; fifo.pop_front();
    } else { st = 0x10; d = lastD; }
  }
  uint32_t ms() override { return (uint32_t)(t / 1000); }
  uint32_t us() override { return (uint32_t)t; }
  void log(const char* m) override { if (verbose) printf("    [%7.1f ms] %s\n", t / 1000.0, m); }

  void keyOff() { awake = false; period.clear(); defs.clear(); }
};

