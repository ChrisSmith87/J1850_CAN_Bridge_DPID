// Gateway test: DpidManager + Hc58Host + C5Gateway on a fake C5 bus.
// Checks the three AIM frames byte for byte against canTask() in c5_vpw_sniff_poll.
// Build: g++ -std=c++11 -O2 -Wall -Wextra -I .. gateway_test.cpp ../C5Gateway.cpp ../Hc58Host.cpp ../DpidManager.cpp -o gt && ./gt
#include "sim_hc58.h"
#include "C5Gateway.h"

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } \
                           else { printf("  ok:   " __VA_ARGS__); printf("\n"); } } while (0)

static const DpidDef DEFS[] = {
  {0xFE, 5, {{0x000C, 2}, {0x000D, 1}, {0x0011, 1}, {0x0005, 1}, {0x000F, 1}}},
  {0xFD, 2, {{0x1940, 1}, {0x115C, 1}}},
};
static const c5::DpidMap MAP = {0, 0, 1, 2, 3, 4, 1, 0, 1, 0xFF, 0xFF, 0xFF};

struct Rig {
  Sim s;
  Hc58Host h;
  Manager m;
  c5::Gateway g;
  static Config cfg() { Config c; c.skipRejected = true; return c; }
  static bool send(void* ctx, const uint8_t* b, uint8_t n) { return ((Hc58Host*)ctx)->sendRaw(b, n); }
  static void pkt(void* ctx, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Rig*)ctx)->g.onDpid(i, d, t); }
  static void frm(void* ctx, const uint8_t* f, uint8_t n, bool echo) { Rig* r = (Rig*)ctx; if (!echo) r->g.onFrame(f, n, r->s.ms()); }
  Rig() : h(s), m(h, DEFS, 2, cfg()), g(m, DEFS, MAP, c5::Options(), send, &h) {
    s.broadcasts = true;
    s.t = 1000;                       // millis() starts above 0, as on the ESP32
    h.begin();
    m.onPacket(pkt, this);
    h.onFrame(frm, this);
  }
  void run(uint32_t untilMs) {
    while (s.ms() < untilMs) { h.pump(); m.poll(); g.pollTask(s.ms()); s.t += 200; s.tick(); }
  }
  c5::Frames frames() { c5::Frames f; g.build(s.ms(), f); return f; }
};

static void hex(const char* name, const uint8_t* d) {
  printf("    %s:", name); for (int i = 0; i < 8; i++) printf(" %02X", d[i]); printf("\n");
}

int main() {
  // Expected bytes, worked out with canTask()'s formulas:
  //   RPM 2500 -> 09 C4; speed 100 -> 64; TPS raw 51 = 20 % -> 40 = 28; coolant 92 C -> 132 = 84
  //   wheels 0A 14 1E 28; brake byte F 0x40 = 1.2549 V -> (1.2549-0.61)*90/1.78 = 32.6 % -> 65 = 41
  //   oil byte B 130 = 82; battery 13.80 V -> 138 = 8A
  //   trans 120 = 78; oil pressure 100 = 64; steering -200 = FF 38; fuel 12 34
  const uint8_t ENG[6]  = {0x09, 0xC4, 0x64, 0x28, 0x84, 0x0F};
  const uint8_t CHS[8]  = {0x0A, 0x14, 0x1E, 0x28, 0x41, 0x82, 0x8A, 0x0F};
  const uint8_t PT[8]   = {0x78, 0x64, 0x07, 0xFF, 0x38, 0x12, 0x34, 0x01};

  printf("1. normal: PCM streams both DPIDs, modules polled, broadcasts heard\n");
  {
    Rig r; r.run(4000);
    c5::Frames f = r.frames();
    hex("0x600", f.data[0]); hex("0x601", f.data[1]); hex("0x602", f.data[2]);
    CHECK(r.m.state() == ST_RUN && !r.g.fallback(), "DPID stream running (%s)", r.m.stateName());
    CHECK(f.id[0] == 0x600 && f.id[1] == 0x601 && f.id[2] == 0x602, "IDs 600/601/602");
    CHECK(memcmp(f.data[0], ENG, 6) == 0, "0x600 bytes 0-5 match canTask");
    CHECK(memcmp(f.data[1], CHS, 8) == 0, "0x601 matches canTask");
    CHECK(memcmp(f.data[2], PT, 8) == 0, "0x602 matches canTask");
    c5::Frames f2 = r.frames();
    uint16_t c1 = (f.data[0][6] << 8) | f.data[0][7], c2 = (f2.data[0][6] << 8) | f2.data[0][7];
    CHECK(c2 == (uint16_t)(c1 + 1), "frame counter increments (%u -> %u)", c1, c2);
    CHECK(r.s.mode01Req == 0 && r.s.mode22Req == 0, "no Mode 01/22 polling while the stream runs (%u/%u)",
          r.s.mode01Req, r.s.mode22Req);
    uint32_t before = r.s.moduleReq; r.run(14000);
    printf("    module polls: %.1f/s; DPID packets %u in 14 s\n", (r.s.moduleReq - before) / 10.0, r.m.stats.packets);
    CHECK(r.m.stats.restarts == 0 && r.g.pollTimeouts == 0, "no restarts, no poll timeouts");
    f = r.frames();
    CHECK(f.data[0][5] == 0x0F && f.data[1][7] == 0x0F && f.data[2][2] == 0x07, "all valid flags still set after 14 s");
  }

  printf("2. PCM refuses PID 1940 in a DPID: trans temp falls back to Mode 22\n");
  {
    Rig r; r.s.rejectSet.insert(0x1940); r.run(4000);
    c5::Frames f = r.frames();
    hex("0x602", f.data[2]);
    CHECK(r.m.state() == ST_RUN && !r.m.slotOk(1, 0) && r.m.slotOk(1, 1), "streams, slot 1940 marked refused");
    CHECK(r.s.mode22Req > 0 && r.s.mode01Req == 0, "Mode 22 polls %u, Mode 01 polls %u", r.s.mode22Req, r.s.mode01Req);
    CHECK(memcmp(f.data[2], PT, 8) == 0 && memcmp(f.data[0], ENG, 6) == 0, "0x600 and 0x602 bytes unchanged");
  }

  printf("3. PCM refuses $2C completely (NRC 11): everything polled\n");
  {
    Rig r; r.s.refuseAll2C = true; r.run(4000);
    c5::Frames f = r.frames();
    hex("0x600", f.data[0]);
    CHECK(r.m.state() != ST_RUN, "no DPID stream (%s)", r.m.stateName());
    CHECK(r.s.mode01Req > 0 && r.s.mode22Req > 0, "Mode 01 polls %u, Mode 22 polls %u", r.s.mode01Req, r.s.mode22Req);
    CHECK(memcmp(f.data[0], ENG, 6) == 0 && memcmp(f.data[2], PT, 8) == 0 && memcmp(f.data[1], CHS, 8) == 0,
          "all three frames still match canTask");
  }

  printf("4. PCM ignores $2C (no answer): fallback after 3 s, define replies not confused with Mode 22\n");
  {
    Rig r; r.s.silent2C = true; r.run(2800);
    CHECK(!r.g.fallback() && r.s.mode01Req == 0, "first 1.8 s: still trying DPIDs, no PCM polling");
    r.run(9000);
    c5::Frames f = r.frames();
    hex("0x600", f.data[0]);
    CHECK(r.g.fallback(), "fallback polling on");
    CHECK(r.m.stats.nrcs == 0 && r.m.state() != ST_RUN, "no false $2C answers taken from Mode 22 replies (%s)", r.m.stateName());
    CHECK(memcmp(f.data[0], ENG, 6) == 0 && memcmp(f.data[2], PT, 8) == 0, "0x600 and 0x602 match from polling");
  }

  printf("5. key off: values go stale, valid flags drop\n");
  {
    Rig r; r.run(3000);
    r.s.keyOff(); r.s.broadcasts = false;
    r.run(9000);
    c5::Frames f = r.frames();
    hex("0x600", f.data[0]);
    CHECK(f.data[0][0] == 0 && f.data[0][1] == 0 && (f.data[0][5] & 0x07) == 0, "RPM 0, RPM/speed/TPS invalid");
    CHECK((f.data[1][7] & 0x07) == 0 && f.data[1][7] & 0x08, "wheels/brake/oil invalid, battery held (5 min hold)");
  }

  printf("6. PCM stops streaming 4 s after each $2A: re-armed without redefining\n");
  {
    Rig r; r.s.streamStopUs = 4000000; r.run(3000);
    uint32_t defs = r.s.defines;
    r.run(23000);
    c5::Frames f = r.frames();
    printf("    $2A sent %u times, re-arms %u, full restarts %u, packets %u\n",
           r.s.startReqs, r.m.stats.rearms, r.m.stats.restarts, r.m.stats.packets);
    CHECK(r.m.stats.restarts == 0 && r.s.defines == defs, "no full redefine (%u $2C)", r.s.defines);
    CHECK(r.s.startReqs >= 5 && r.m.stats.packets > 700, "stream kept alive by $2A re-sends");
    CHECK(memcmp(f.data[0], ENG, 6) == 0 && !r.g.fallback(), "0x600 still valid, no polling fallback");
  }

  printf("7. $2C sent in the LS1 format (10 bytes, FF FF padding)\n");
  {
    Rig r; r.run(2000);
    CHECK(r.m.state() == ST_RUN && r.m.stats.nrcs == 0, "strict PCM accepts every definition (%s, nrc %u)",
          r.m.stateName(), r.m.stats.nrcs);
  }

  printf("8. temporary refusal (NRC 22) is retried, not remembered\n");
  {
    Rig r; r.s.nrc22Count = 3; r.run(6000);
    CHECK(r.m.state() == ST_RUN && r.m.slotOk(0, 0) && r.m.slotOk(1, 1), "streams with every PID after the PCM stops refusing (%s)", r.m.stateName());
  }

  printf("9. PCM wants $2A as rate 14 with 4 padded slots (Tech2 style)\n");
  {
    Rig r; r.s.startRate = 0x14; r.s.startPad = true; r.run(6000);
    uint32_t b = r.m.stats.packets; r.run(7000);
    printf("    $2A format %u, packets/s %u, restarts %u\n", r.m.startFormat(), r.m.stats.packets - b, r.m.stats.restarts);
    CHECK(r.m.state() == ST_RUN && r.m.stats.packets - b > 30, "found the format and streams");
  }

  printf("10. PCM wants rate 04 without padding\n");
  {
    Rig r; r.s.startRate = 0x04; r.s.startPad = false; r.run(6000);
    uint32_t b = r.m.stats.packets; r.run(7000);
    printf("    $2A format %u, packets/s %u\n", r.m.startFormat(), r.m.stats.packets - b);
    CHECK(r.m.state() == ST_RUN && r.m.stats.packets - b > 30, "found the format and streams");
  }

  printf("11. PCM rejects every $2A: PCM values still arrive by polling\n");
  {
    Rig r; r.s.startRate = 0x99; r.run(8000);
    c5::Frames f = r.frames();
    hex("0x600", f.data[0]); hex("0x602", f.data[2]);
    CHECK(r.g.fallback(), "polling fallback on (%s)", r.m.stateName());
    CHECK(memcmp(f.data[0], ENG, 6) == 0 && memcmp(f.data[2], PT, 8) == 0, "0x600 and 0x602 valid from polling");
  }

  printf("12. C5 PCM: rejects streaming rates, answers $2A 01 FE FD (poll mode)\n");
  {
    Rig r; r.s.startRate = 0x01; r.run(6000);
    uint32_t b = r.m.stats.packets; r.run(8000);
    c5::Frames f = r.frames();
    printf("    $2A format %u, packets/s %.0f, restarts %u, module polls %u\n", r.m.startFormat(),
           (r.m.stats.packets - b) / 2.0, r.m.stats.restarts, r.s.moduleReq);
    CHECK(r.m.startFormat() == 4 && r.m.state() == ST_RUN, "settled on poll mode");
    CHECK((r.m.stats.packets - b) / 2 >= 15, "both DPIDs at least 7-8 times a second (shared with the ABS)");
    CHECK(!r.g.fallback() && r.s.mode01Req == 0, "no per-value PCM polling");
    CHECK(memcmp(f.data[0], ENG, 6) == 0 && memcmp(f.data[1], CHS, 8) == 0 && memcmp(f.data[2], PT, 8) == 0,
          "all three AIM frames valid");
  }

  printf("13. C5 as seen on the car: streams with rate 14 padded, stops ~10 s after each $2A\n");
  {
    Rig r; r.s.startRate = 0x14; r.s.startPad = true; r.s.streamStopUs = 10000000;
    // same settings as the sketch
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.refreshMs = 4000; c.staleMs = 600;
    Manager m2(r.h, DEFS, 2, c);
    c5::Gateway g2(m2, DEFS, MAP, c5::Options(), Rig::send, &r.h);
    struct Ctx { Manager* m; c5::Gateway* g; Sim* s; } ctx{&m2, &g2, &r.s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    r.h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    uint32_t invalid = 0, frames = 0;
    while (r.s.ms() < 40000) {
      r.h.pump(); m2.poll(); g2.pollTask(r.s.ms()); r.s.t += 200; r.s.tick();
      static uint32_t last = 0;
      if (r.s.ms() > 5000 && r.s.ms() - last >= 50) {
        last = r.s.ms(); c5::Frames f; g2.build(r.s.ms(), f); frames++;
        if ((f.data[0][5] & 0x07) != 0x07) invalid++;
      }
    }
    printf("    format %u, $2A sent %u, re-arms %u, restarts %u, CAN frames with RPM/speed/TPS invalid: %u of %u\n",
           m2.startFormat(), r.s.startReqs, m2.stats.rearms, m2.stats.restarts, invalid, frames);
    CHECK(m2.startFormat() == 0 && m2.stats.rearms == 0 && m2.stats.restarts == 0, "kept streaming with no stalls");
    CHECK(invalid == 0, "no valid-flag dropouts on 0x600");
  }

  printf("14. poll mode with a 3-byte receive buffer (car: FE header fused with FD data)\n");
  {
    Rig r; r.s.startRate = 0x01; r.s.rxCap = 3;
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 80;
    Manager m2(r.h, DEFS, 2, c);
    c5::Gateway g2(m2, DEFS, MAP, c5::Options(), Rig::send, &r.h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &r.s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    r.h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    uint32_t bad = 0, samples = 0, p0 = 0; uint64_t t0 = 0;
    while (r.s.ms() < 30000) {
      r.h.pump(); m2.poll(); g2.pollTask(r.s.ms()); r.s.t += 200; r.s.tick();
      static uint32_t last = 0;
      if (r.s.ms() > 5000 && r.s.ms() - last >= 20) {
        if (!t0) { t0 = r.s.t; p0 = m2.stats.packets; }
        last = r.s.ms(); samples++;
        if (g2.cltC != 92 || g2.iatC != 30 || (g2.rpmMs && (g2.rpm < 2499 || g2.rpm > 2501))) bad++;
      }
    }
    double secs = (r.s.t - t0) / 1e6;
    printf("    bytes lost %u, DPID packets %.1f/s, module polls ok %u / sent %u, bad samples %u of %u\n",
           r.s.rxLost, (m2.stats.packets - p0) / secs, g2.pollsOk, g2.pollsSent, bad, samples);
    CHECK(bad == 0, "no fused packets (coolant/IAT never jump to -40)");
    CHECK((m2.stats.packets - p0) / secs > 15, "still more than 15 DPID packets/s in total");
    CHECK(g2.pollsSent > 0 && g2.pollsOk * 10 >= g2.pollsSent * 9, "module polls keep >= 90%% answered");
  }

  printf("15. poll mode, frames sent into a reply window wipe the reply out (car log 21:58)\n");
  for (int rdt = 0; rdt < 2; rdt++) {
    Sim s; s.startRate = 0x01; s.rxCap = 3; s.collide = true; s.broadcasts = true; s.t = 1000;
    Hc58Config hc; hc.readDuringTx = rdt;
    Hc58Host h(s, hc); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 80; c.staleMs = 600;
    Manager m2(h, DEFS, 2, c);
    c5::Gateway g2(m2, DEFS, MAP, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    uint32_t bad = 0, samples = 0, p0 = 0, iatStale = 0, s0 = 0, ok0 = 0; uint64_t t0 = 0;
    uint32_t last = 0;
    while (s.ms() < 30000) {
      h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick();
      if (s.ms() > 5000 && s.ms() - last >= 20) {
        if (!t0) { t0 = s.t; p0 = m2.stats.packets; s0 = g2.pollsSent; ok0 = g2.pollsOk; }
        last = s.ms(); samples++;
        if (g2.cltC != 92 || g2.iatC != 30 || (g2.rpmMs && (g2.rpm < 2499 || g2.rpm > 2501))) bad++;
        if (s.ms() - g2.iatMs > 1000) iatStale++;
      }
    }
    double secs = (s.t - t0) / 1e6;
    uint32_t sent = g2.pollsSent - s0, ok = g2.pollsOk - ok0;
    printf("    readDuringTx %d: collisions %u, bytes lost %u, DPID %.1f pkt/s, re-arms %u, module polls %u/%u, IAT stale %u, bad %u of %u\n",
           rdt, s.collisions, s.rxLost, (m2.stats.packets - p0) / secs, m2.stats.rearms, ok, sent, iatStale, bad, samples);
    CHECK(bad == 0 && iatStale == 0, "values steady, IAT never stale");
    CHECK(m2.stats.rearms == 0 && m2.stats.restarts == 0, "no re-arms or restarts");
    CHECK((m2.stats.packets - p0) / secs > 15, "more than 15 DPID packets/s in total");
    CHECK(sent > 0 && ok * 10 >= sent * 9, "module polls >= 90%% answered");
  }

  printf("16. re-define while fallback polling runs, collisions on (car log 22:04)\n");
  {
    Sim s; s.startRate = 0x01; s.rxCap = 3; s.collide = true; s.broadcasts = true; s.t = 1000;
    s.silent2C = true;                                   // first 6 s: no $2C answers -> fallback polling
    Hc58Host h(s); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 80; c.staleMs = 600;
    Manager m2(h, DEFS, 2, c);
    c5::Gateway g2(m2, DEFS, MAP, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    bool sawFallback = false; uint32_t restartsAt = 0, p0 = 0;
    while (s.ms() < 25000) {
      h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick();
      if (g2.fallback()) sawFallback = true;
      if (s.silent2C && s.ms() > 6000) { s.silent2C = false; restartsAt = m2.stats.restarts; }
      if (!p0 && s.ms() > 15000) p0 = m2.stats.packets ? m2.stats.packets : 1;
    }
    double pps = (m2.stats.packets - p0) / 10.0;
    printf("    fallback seen %d, restarts after $2C came back %u, state %s, DPID %.1f pkt/s, collisions %u, mode01 polls %u\n",
           sawFallback, m2.stats.restarts - restartsAt, m2.stateName(), pps, s.collisions, s.mode01Req);
    CHECK(sawFallback, "fallback polling ran while $2C was unanswered");
    CHECK(m2.state() == ST_RUN && m2.stats.restarts - restartsAt <= 1, "definitions went through next try, now RUN");
    CHECK(pps > 15 && !g2.fallback(), "streaming again, fallback off");
  }

  printf("17. update rate of every value, poll mode, car-like bus (collisions, 3-byte buffer)\n");
  for (int firstOnly = 0; firstOnly < 2; firstOnly++) {
    Sim s; s.startRate = 0x01; s.rxCap = 3; s.collide = true; s.broadcasts = true; s.t = 1000;
    s.absFirstOnly = firstOnly;
    Hc58Host h(s); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 40; c.staleMs = 600;
    Manager m2(h, DEFS, 2, c);
    c5::Gateway g2(m2, DEFS, MAP, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    uint32_t* ts[6] = {&g2.rpmMs, &g2.transMs, &g2.wheelMs, &g2.steerMs, &g2.brakeMs, &g2.oilMs};
    const char* nm[6] = {"FE (RPM..)", "FD (trans..)", "wheels", "steering", "brake", "oil temp"};
    uint32_t last[6] = {0}, cnt[6] = {0}, maxGap[6] = {0}, t0 = 10000, t1 = 30000;
    while (s.ms() < t1) {
      h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick();
      if (s.ms() < t0) { for (int i = 0; i < 6; i++) last[i] = *ts[i]; continue; }
      for (int i = 0; i < 6; i++) if (*ts[i] != last[i]) {
        if (last[i] && *ts[i] - last[i] > maxGap[i]) maxGap[i] = *ts[i] - last[i];
        last[i] = *ts[i]; cnt[i]++;
      }
    }
    double secs = (t1 - t0) / 1000.0;
    printf("    ABS %s: combined mode %s, rearms %u, PCM reply %u ms, ABS reply %u ms\n",
           firstOnly ? "answers only the first DPID of a list" : "answers lists",
           g2.absCombined() ? "on" : "off", m2.stats.rearms, m2.stats.pollReplyMs, g2.absReplyMs);
    for (int i = 0; i < 6; i++) printf("      %-13s %5.1f /s  (longest gap %u ms)\n", nm[i], cnt[i] / secs, maxGap[i]);
    bool ok = true;
    for (int i = 0; i < 5; i++) if (cnt[i] / secs < (firstOnly ? 3.0 : 8.0)) ok = false;
    if (!firstOnly) CHECK(ok && g2.absCombined(), "PCM and ABS values all at 8/s or more");
    else CHECK(ok && !g2.absCombined(), "switched to one DPID per request, every value still 3/s or more");
    CHECK(cnt[5] / secs >= 0.8, "oil temp about once a second");
    CHECK(m2.stats.rearms == 0 && m2.stats.restarts == 0, "no re-arms or restarts");
  }

  printf("18. battery broadcast once, then steady for 7 min with the bus active (car 18:02)\n");
  {
    Rig r; r.s.startRate = 0x01;
    r.run(3000);                       // battery + fuel broadcasts heard
    r.s.broadcasts = false;            // voltage steady: no more A8 73 60 08
    r.run(3000 + 7 * 60 * 1000);
    c5::Frames f = r.frames();
    hex("0x601", f.data[1]); hex("0x602", f.data[2]);
    CHECK(f.data[1][6] == 0x8A && (f.data[1][7] & 8), "battery 13.8 V still sent, valid flag set");
    CHECK(f.data[2][5] == 0x12 && f.data[2][6] == 0x34 && (f.data[2][7] & 1), "fuel level still sent, valid");
  }

  printf("19. battery from PCM PID 1141 in DPID FD; broadcast as fallback if refused\n");
  for (int refuse = 0; refuse < 2; refuse++) {
    static const DpidDef DEFS3[] = {
      {0xFE, 5, {{0x000C, 2}, {0x000D, 1}, {0x0011, 1}, {0x0005, 1}, {0x000F, 1}}},
      {0xFD, 3, {{0x1940, 1}, {0x115C, 1}, {0x1141, 1}}},
    };
    static const c5::DpidMap MAP3 = {0, 0, 1, 2, 3, 4, 1, 0, 1, 2, 0xFF, 0xFF};
    Sim s; s.startRate = 0x01; s.broadcasts = true; s.t = 1000;
    if (refuse) s.rejectSet.insert(0x1141);
    Hc58Host h(s); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 40;
    Manager m2(h, DEFS3, 2, c);
    c5::Gateway g2(m2, DEFS3, MAP3, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    while (s.ms() < 8000) { h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick(); }
    c5::Frames f; g2.build(s.ms(), f);
    hex("0x601", f.data[1]); hex("0x602", f.data[2]);
    if (!refuse) CHECK(f.data[1][6] == 125 && (f.data[1][7] & 8), "PCM accepts 1141: CAN battery 12.5 V from the PCM");
    else CHECK(f.data[1][6] == 0x8A && (f.data[1][7] & 8) && !m2.slotOk(1, 2), "PCM refuses 1141: CAN battery 13.8 V from the broadcast");
    CHECK(f.data[2][0] == 0x78 && f.data[2][1] == 0x64 && (f.data[2][2] & 3) == 3, "trans temp and oil pressure still valid");
  }

  printf("20. fuel level test PIDs 002F and 1155 in DPID FD (serial only; CAN fuel still from the broadcast)\n");
  for (int refuse = 0; refuse < 2; refuse++) {
    static const DpidDef DEFS5[] = {
      {0xFE, 5, {{0x000C, 2}, {0x000D, 1}, {0x0011, 1}, {0x0005, 1}, {0x000F, 1}}},
      {0xFD, 5, {{0x1940, 1}, {0x115C, 1}, {0x1141, 1}, {0x002F, 1}, {0x1155, 1}}},
    };
    static const c5::DpidMap MAP5 = {0, 0, 1, 2, 3, 4, 1, 0, 1, 2, 3, 4};
    Sim s; s.startRate = 0x01; s.broadcasts = true; s.t = 1000;
    if (refuse) s.rejectSet.insert(0x1155);
    Hc58Host h(s); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 40;
    Manager m2(h, DEFS5, 2, c);
    c5::Gateway g2(m2, DEFS5, MAP5, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    while (s.ms() < 8000) { h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick(); }
    c5::Frames f; g2.build(s.ms(), f);
    printf("    1155 %s: 002F %.1f%% (raw %u), 1155 %.2f V (raw %u, fresh %d)\n", refuse ? "refused" : "accepted",
           g2.pcmFuelPct, g2.pcmFuelPctRaw, g2.pcmFuelV, g2.pcmFuelVRaw, g2.pcmFuelVMs != 0);
    CHECK(g2.pcmFuelPctRaw == 223, "002F decoded from DPID FD byte 4");
    if (!refuse) CHECK(g2.pcmFuelVRaw == 107, "1155 decoded from DPID FD byte 5");
    else CHECK(g2.pcmFuelVMs == 0 && !m2.slotOk(1, 4), "1155 refused: left out, nothing shown");
    CHECK(f.data[2][0] == 0x78 && f.data[2][1] == 0x64 && f.data[1][6] == 125 && f.data[2][5] == 0x12 && f.data[2][6] == 0x34,
          "trans, oil pressure, PCM battery and broadcast fuel unchanged on CAN");
  }

  printf("21. sketch's FD table: 1940, 115C, 1141, 1155 (002F dropped)\n");
  {
    static const DpidDef DEFS4[] = {
      {0xFE, 5, {{0x000C, 2}, {0x000D, 1}, {0x0011, 1}, {0x0005, 1}, {0x000F, 1}}},
      {0xFD, 4, {{0x1940, 1}, {0x115C, 1}, {0x1141, 1}, {0x1155, 1}}},
    };
    static const c5::DpidMap MAP4 = {0, 0, 1, 2, 3, 4, 1, 0, 1, 2, 0xFF, 3};
    Sim s; s.startRate = 0x01; s.broadcasts = true; s.t = 1000;
    Hc58Host h(s); h.begin();
    dpid::Config c = Rig::cfg(); c.rate = 0x14; c.firstFormat = 4; c.pollIntervalMs = 40;
    Manager m2(h, DEFS4, 2, c);
    c5::Gateway g2(m2, DEFS4, MAP4, c5::Options(), Rig::send, &h);
    struct Ctx { c5::Gateway* g; Sim* s; } ctx{&g2, &s};
    m2.onPacket([](void* x, uint8_t i, uint8_t, const uint8_t* d, uint32_t t) { ((Ctx*)x)->g->onDpid(i, d, t); }, &ctx);
    h.onFrame([](void* x, const uint8_t* f, uint8_t n, bool e) { Ctx* k = (Ctx*)x; if (!e) k->g->onFrame(f, n, k->s->ms()); }, &ctx);
    while (s.ms() < 8000) { h.pump(); m2.poll(); g2.pollTask(s.ms()); s.t += 200; s.tick(); }
    c5::Frames f; g2.build(s.ms(), f);
    CHECK(g2.pcmFuelVRaw == 107 && g2.pcmFuelPctMs == 0 && m2.stats.nrcs == 0, "1155 read from FD byte 4, no refusals");
    CHECK(f.data[2][0] == 0x78 && f.data[2][1] == 0x64 && f.data[1][6] == 125 && f.data[2][5] == 0x12 && f.data[2][6] == 0x34,
          "trans, oil pressure, PCM battery and broadcast fuel on CAN as before");
  }

  printf(failures ? "\n%d FAILURE(S)\n" : "\nALL PASS\n", failures);
  return failures != 0;
}
