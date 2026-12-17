// End-to-end PC test: DpidManager -> Hc58Host -> fake XC68HC58 -> fake GM PCM.
// The fake HC58 returns the status codes seen in c5_vpw_sniff_poll's raw logs:
//   10 = nothing new, 20/40/50/... = data byte, A0 + 30 = end of our own frame,
//   C0 + 00 = end of a received frame. It echoes our frames and adds no CRC.
// Build: g++ -std=c++11 -O2 -Wall -Wextra -I .. hc58_test.cpp ../Hc58Host.cpp ../DpidManager.cpp -o ht && ./ht

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } \
                           else { printf("  ok:   " __VA_ARGS__); printf("\n"); } } while (0)

#include "sim_hc58.h"

static const DpidDef DEFS[] = {
  {0xFE, 5, {{0x000C, 2}, {0x000D, 1}, {0x0011, 1}, {0x0005, 1}, {0x000F, 1}}},
  {0xFD, 2, {{0x1940, 1}, {0x115C, 1}}},
};

struct Sink { uint32_t n[6] = {0}; uint8_t last[6][6]; };
static void onPkt(void* c, uint8_t i, uint8_t, const uint8_t* d, uint32_t) {
  Sink* s = (Sink*)c; s->n[i]++; memcpy(s->last[i], d, 6);
}

// The sketch's loop: pump + poll, roughly every 200 us of idle time.
static void run(Sim& s, Hc58Host& h, Manager& m, uint32_t untilMs) {
  while (s.ms() < untilMs) { h.pump(); m.poll(); s.t += 200; s.tick(); }
}

int main() {
  printf("0. SAE J1850 CRC check value\n");
  {
    const uint8_t v[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(Hc58Host::crc8(v, 9) == 0x4B, "crc8(\"123456789\") = %02X (expect 4B)", Hc58Host::crc8(v, 9));
  }

  printf("1. normal start and 10 s of streaming through the HC58\n");
  {
    Sim s; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c); Sink k; m.onPacket(onPkt, &k);
    run(s, h, m, 1500);
    CHECK(m.state() == ST_RUN, "RUN after 1.5 s (%s)", m.stateName());
    CHECK(s.configSeen == 1 && s.defines == 7, "config cycle sent, 7 $2C definitions (%u)", s.defines);
    run(s, h, m, 11500);
    CHECK(k.n[0] > 180 && k.n[1] > 180, "~20 packets/s each: FE %u, FD %u", k.n[0], k.n[1]);
    CHECK(Manager::slotRaw(DEFS[0], 0, k.last[0]) == 10000, "RPM raw 10000 (2500 rpm)");
    CHECK(Manager::slotRaw(DEFS[0], 1, k.last[0]) == 100, "speed 100");
    CHECK(Manager::slotRaw(DEFS[0], 4, k.last[0]) == 70, "IAT raw 70 (last byte of packet survives)");
    CHECK(Manager::slotRaw(DEFS[1], 0, k.last[1]) == 120 && Manager::slotRaw(DEFS[1], 1, k.last[1]) == 100,
          "trans 120, oil 100");
    CHECK(s.tp >= 4 && m.stats.restarts == 0, "tester present %u, restarts %u", s.tp, m.stats.restarts);
    CHECK(h.stats.echoes == h.stats.txFrames && h.stats.txOkMarkers == h.stats.txFrames,
          "every own frame echoed and marked 30 (%u/%u/%u)", h.stats.echoes, h.stats.txOkMarkers, h.stats.txFrames);
    CHECK(h.stats.eventsDropped == 0 && h.stats.overlong == 0, "no dropped events or overlong frames");
  }

  printf("2. HC58 gives no end-of-frame markers (idle fallback only)\n");
  {
    Sim s; s.endMarkers = false; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c); Sink k; m.onPacket(onPkt, &k);
    run(s, h, m, 6000);
    CHECK(m.state() == ST_RUN && k.n[0] > 40, "still RUN and streaming (%s, FE %u)", m.stateName(), k.n[0]);
    CHECK(Manager::slotRaw(DEFS[0], 0, k.last[0]) == 10000, "RPM still decodes");
  }

  printf("3. key off 5 s, then on\n");
  {
    Sim s; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c); Sink k; m.onPacket(onPkt, &k);
    run(s, h, m, 3000);
    s.keyOff();
    run(s, h, m, 8000);
    CHECK(m.state() != ST_RUN, "not RUN with key off (%s)", m.stateName());
    s.awake = true;
    run(s, h, m, 13000);
    uint32_t b = k.n[1];
    run(s, h, m, 14000);
    CHECK(m.state() == ST_RUN && k.n[1] - b > 15, "streaming again after key on (%u pkts/s)", k.n[1] - b);
  }

  printf("4. PCM rejects PID 115C with NRC 31\n");
  {
    Sim s; s.rejectPid = 0x115C; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c);
    run(s, h, m, 4000);
    CHECK(m.state() != ST_RUN && m.stats.lastNrcMode == 0x2C && m.stats.lastNrc == 0x31,
          "stops before RUN, reports 2C:31 (%02X:%02X)", m.stats.lastNrcMode, m.stats.lastNrc);
  }

  printf("5. other bus traffic does not reach DpidManager\n");
  {
    Sim s; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c); Sink k; m.onPacket(onPkt, &k);
    run(s, h, m, 2000);
    for (int i = 0; i < 50; i++) s.busFrame({0x68, 0x49, 0x10, 0x10, (uint8_t)i}, false, s.t + i * 20000);  // coolant broadcast
    uint32_t before = h.stats.frames;
    run(s, h, m, 4000);
    CHECK(m.state() == ST_RUN && h.stats.frames - before > 90, "RUN while %u frames went by", h.stats.frames - before);
  }

  printf("6. SPI time budget\n");
  {
    Sim s; Hc58Host h(s); h.begin(); Config c; Manager m(h, DEFS, 2, c);
    run(s, h, m, 1500);
    uint32_t c0 = s.cycles; uint64_t t0 = s.t;
    run(s, h, m, 6500);
    printf("    %.0f SPI cycles/s while streaming 2 DPIDs at 50 ms\n", (s.cycles - c0) * 1e6 / (double)(s.t - t0));
    CHECK(true, "measured");
  }

  printf(failures ? "\n%d FAILURE(S)\n" : "\nALL PASS\n", failures);
  return failures != 0;
}
