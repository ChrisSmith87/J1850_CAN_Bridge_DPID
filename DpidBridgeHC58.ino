// DpidBridgeHC58.ino: C5 Corvette J1850 VPW -> AIM CAN gateway, XC68HC58 over SPI.
//
// Sends the same three CAN frames as c5_vpw_sniff_poll (c5_engine.dbc, 20 Hz):
//   0x600 engine      RPM, speed, throttle, coolant, valid flags, counter
//   0x601 chassis     wheel speeds, brake pedal, oil temp, battery, valid flags
//   0x602 powertrain  trans temp, oil pressure, flags, steering, fuel level
// Nothing changes in Race Studio.
//
// What's different: the PCM values now come from a DPID stream instead of
// one-by-one polling. $2C defines them once, one $2A starts the stream, and the
// PCM sends RPM/speed/throttle/coolant/IAT (DPID FE) and trans temp/oil pressure
// (DPID FD) about every 50 ms on its own. The ABS and cluster DPIDs (wheels,
// steering, brake, oil temp) are still polled one-shot, as before.
// Fallbacks: a PID the PCM refuses in a DPID is polled instead (Mode 01 / 22);
// with no DPID stream for 5 s, all PCM values are polled like the old sketch.
//
// Files in this folder: DpidBridgeHC58.ino, DpidManager.h/.cpp, Hc58Host.h/.cpp,
//                       C5Gateway.h/.cpp

#include <Arduino.h>
#include <SPI.h>
#include "driver/twai.h"
#include "DpidManager.h"
#include "Hc58Host.h"
#include "C5Gateway.h"

// ---------------------------------------------------------------- wiring
// 0 = your DevKit + module wiring (same pins as c5_vpw_sniff_poll)
// 1 = rev A / rev B board (TXS0108E level shifter, RST on IO16, CAN on IO21/22)
#define BOARD_REV_AB   0

#if BOARD_REV_AB
  #define CS_PIN    5
  #define RST_PIN   16
  #define OE_PIN    33          // TXS0108E output enable: must go HIGH before SPI
  #define LED_J1850 27
  #define LED_CAN   32
  #define CAN_TX_PIN GPIO_NUM_21
  #define CAN_RX_PIN GPIO_NUM_22
#else
  #define CS_PIN    5
  #define RST_PIN   4
  #define OE_PIN    -1
  #define LED_J1850 -1
  #define LED_CAN   -1
  #define CAN_TX_PIN GPIO_NUM_17
  #define CAN_RX_PIN GPIO_NUM_16
#endif
#define SCK_PIN   18
#define MISO_PIN  19
#define MOSI_PIN  23

// ---------------------------------------------------------------- options (same names as the c5 sketch)
#define J1850_RPM      1     // 0 = RPM comes from the tach wire: RPM sent as 0, valid flag 0
#define CAN_1MBPS      0     // 0 = 500 kbit/s (as before), 1 = 1 Mbit/s
#define CAN_NO_ACK     0     // 1 = bench test with no other CAN node
static const uint32_t CAN_PERIOD_MS = 50;   // 20 Hz, as before
#define BATT_HOLD_MS   300000UL  // battery/fuel stay valid while the bus is active (they are only
                                 // broadcast when they change), then this long after the last one
#define BRAKE_V_REST   0.61f
#define BRAKE_V_MAX    2.39f
#define BRAKE_PCT_AT_MAX 90.0f
#define STATUS_PRINT   1     // decoded values every 250 ms
#define SNIFF          0     // 1 = print every frame heard (not our echoes)
#define RAW_DEBUG      0     // 1 = print every HC58 status/data pair
#define DPID_POLL_MODE 1     // 1 = poll both DPIDs ($2A 01 FE FD) as soon as both replied, max every 80 ms:
                             //     ~11-12 updates/s per DPID on the C5. 0 = let the PCM stream (rate 14,
                             //     padded): ~5-6 updates/s per DPID, least bus load.
#define HC58_READ_DURING_TX 0 // 1 = also read received bytes while loading a frame into the HC58. Not needed
                             //     now that the DPID and ABS/cluster polls take turns on the bus; 0 is the
                             //     behaviour proven on the car.

// ---------------------------------------------------------------- PCM DPIDs
// Each DPID holds up to 6 bytes, packed from position 1.
static const dpid::DpidDef DPIDS[] = {
  { 0xFE, 5, { {0x000C, 2},     // slot 0: RPM          raw / 4
               {0x000D, 1},     // slot 1: speed        km/h
               {0x0011, 1},     // slot 2: throttle     raw * 100 / 255 %
               {0x0005, 1},     // slot 3: coolant      raw - 40 C
               {0x000F, 1} } }, // slot 4: intake air   raw - 40 C (serial print only)
  { 0xFD, 4, { {0x1940, 1},     // slot 0: trans fluid  raw - 40 C (probable)
               {0x115C, 1},     // slot 1: oil pressure raw (kPa = raw * 4.326 - 110.313, unconfirmed)
               {0x1141, 1},     // slot 2: ignition voltage raw / 10 V (checked on the car; if the PCM
                                //         refuses it, the battery broadcast is used as before)
               {0x1155, 1} } }, // slot 3: fuel tank sender, raw byte (serial only until calibrated;
                                //         raw 128 = about 16.7 gal). 002F was refused (NRC 31).
};
static const uint8_t NUM_DPIDS = sizeof(DPIDS) / sizeof(DPIDS[0]);
static const c5::DpidMap DPID_MAP = { 0, 0, 1, 2, 3, 4,   1, 0, 1, 2, 0xFF, 3 };

// ---------------------------------------------------------------- HC58 SPI
class ArduinoHc58Port : public Hc58Port {
 public:
  void cycle(uint8_t b1, uint8_t b2, uint8_t& st, uint8_t& d, uint16_t gapUs) override {
    SPI.beginTransaction(SPISettings(100000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS_PIN, LOW);
    delayMicroseconds(gapUs);
    st = SPI.transfer(b1);
    d  = SPI.transfer(b2);
    delayMicroseconds(gapUs);
    digitalWrite(CS_PIN, HIGH);
    SPI.endTransaction();
  }
  uint32_t ms() override { return millis(); }
  uint32_t us() override { return micros(); }
  void log(const char* m) override { Serial.println(m); }
};

static ArduinoHc58Port port;
static Hc58Config hcfg() { Hc58Config c; c.rawDebug = RAW_DEBUG; c.readDuringTx = HC58_READ_DURING_TX; return c; }
static Hc58Host hc58(port, hcfg());

static dpid::Config dcfg() {
  dpid::Config c;
  c.rate = 0x14;                   // first $2A rate tried. The sketch then tries 04, and finally
                                   // poll mode ($2A 01 FE FD every 50 ms), which is what C5 PCMs answer.
  c.skipRejected = true;           // a refused PID is polled instead, the rest still streams
  c.refreshMs = 4000;              // re-send $2A every 4 s: the C5 stops streaming after ~10 s
  c.staleMs = 600;                 // notice a stalled stream after 600 ms (packets come every ~200 ms)
  c.firstFormat = DPID_POLL_MODE ? 4 : 0;
  c.pollIntervalMs = 40;           // poll mode: floor only; PCM and ABS requests take turns (~9-10/s each)
  c.disableNormalComms = false;    // keep false: $28 would silence the battery / fuel / RPM broadcasts
  return c;
}
static dpid::Manager mgr(hc58, DPIDS, NUM_DPIDS, dcfg());

static bool sendRaw(void*, const uint8_t* b, uint8_t n) { return hc58.sendRaw(b, n); }
static c5::Options gopt() {
  c5::Options o;
  o.useJ1850Rpm = J1850_RPM;
  o.brakeVRest = BRAKE_V_REST; o.brakeVMax = BRAKE_V_MAX; o.brakePctAtMax = BRAKE_PCT_AT_MAX;
  o.battHoldMs = BATT_HOLD_MS;
  return o;
}
static c5::Gateway gw(mgr, DPIDS, DPID_MAP, gopt(), sendRaw, nullptr);

// Battery voltage comes only from an event-driven broadcast (on change / key-on), so after an
// ESP32 reset (reflash, brownout) there'd be no value until it next changes. Keep the last value
// in RTC memory, which survives resets and brownouts but not a power-off.
RTC_NOINIT_ATTR static uint32_t rtcBattMagic;
RTC_NOINIT_ATTR static float rtcBattV;
static const uint32_t BATT_MAGIC = 0xBA770001;

static void restoreBattery() {
  esp_reset_reason_t why = esp_reset_reason();
  if (why != ESP_RST_POWERON && rtcBattMagic == BATT_MAGIC && rtcBattV >= 6.0f && rtcBattV <= 18.0f) {
    gw.bcBattV = rtcBattV;
    gw.battMs = millis() | 1;          // counts as heard now; held for BATT_HOLD_MS like a broadcast
    Serial.printf("Battery %.1f V restored from before the reset\n", rtcBattV);
  }
}

static void saveBattery() {
  static uint32_t savedMs = 0;
  if (gw.battMs && gw.battMs != savedMs) { savedMs = gw.battMs; rtcBattV = gw.bcBattV; rtcBattMagic = BATT_MAGIC; }
}

static void resetHc58() {
  digitalWrite(RST_PIN, LOW);  delay(100);      // same timing as your working sniffer
  digitalWrite(RST_PIN, HIGH); delay(100);
  hc58.begin();
}

static void led(int pin, bool on) { if (pin >= 0) digitalWrite(pin, on); }
static uint32_t ledJOff = 0, ledCOff = 0;

// ---------------------------------------------------------------- J1850 callbacks
static void onPacket(void*, uint8_t idx, uint8_t, const uint8_t* data, uint32_t t) {
  gw.onDpid(idx, data, t);
  led(LED_J1850, true); ledJOff = millis() + 20;
}

static void onFrame(void*, const uint8_t* f, uint8_t n, bool echo) {
  if (echo) return;
  gw.onFrame(f, n, millis());
#if SNIFF
  Serial.printf("%8lu RX ", (unsigned long)millis());
  for (uint8_t i = 0; i + 1 < n; i++) Serial.printf("%02X ", f[i]);   // CRC byte not printed
  Serial.println();
#endif
}

// ---------------------------------------------------------------- CAN
static bool canUp = false;
static uint32_t canSent = 0, canFail = 0;

static void canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN,
                                                        CAN_NO_ACK ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL);
  g.tx_queue_len = 8;
#if CAN_1MBPS
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
#else
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
#endif
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canUp = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  Serial.println(canUp ? "CAN started" : "CAN: driver start FAILED");
}

static void canTask() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (!canUp || now - last < CAN_PERIOD_MS) return;
  last = now;

  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    if (st.state == TWAI_STATE_BUS_OFF) { twai_initiate_recovery(); return; }
    if (st.state == TWAI_STATE_STOPPED) twai_start();
  }
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {}

  c5::Frames fr;
  gw.build(now, fr);
  for (uint8_t i = 0; i < 3; i++) {
    twai_message_t m = {};
    m.identifier = fr.id[i];
    m.data_length_code = 8;
    memcpy(m.data, fr.data[i], 8);
    if (twai_transmit(&m, 0) == ESP_OK) canSent++; else canFail++;   // never blocks the J1850 side
  }
  led(LED_CAN, true); ledCOff = now + 20;
}

static void printCanStatus() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) { Serial.println("CAN: could not read status"); return; }
  Serial.printf("CAN %s | queued %lu | tx err %lu | rx err %lu | bus err %lu | sent %lu fail %lu\n",
                st.state == TWAI_STATE_RUNNING ? "RUNNING" : st.state == TWAI_STATE_BUS_OFF ? "BUS-OFF" : "STOPPED/RECOVERING",
                (unsigned long)st.msgs_to_tx, (unsigned long)st.tx_error_counter,
                (unsigned long)st.rx_error_counter, (unsigned long)st.bus_error_count,
                (unsigned long)canSent, (unsigned long)canFail);
}

// 'f': the three CAN frames exactly as they are being sent now, with the battery decoded.
static void printFrames() {
  c5::Frames fr;
  gw.build(millis(), fr);
  for (uint8_t i = 0; i < 3; i++) {
    Serial.printf("  0x%03lX:", (unsigned long)fr.id[i]);
    for (uint8_t b = 0; b < 8; b++) Serial.printf(" %02X", fr.data[i][b]);
    Serial.println();
  }
  Serial.printf("  0x601 byte 6 = %u -> battery %.1f V, valid flag (byte 7 bit 3) = %u | last broadcast %lu ms ago\n",
                fr.data[1][6], fr.data[1][6] / 10.0f, (fr.data[1][7] >> 3) & 1,
                gw.battMs ? (unsigned long)(millis() - gw.battMs) : 0UL);
}

// ---------------------------------------------------------------- status
static void printStatus() {
#if STATUS_PRINT
  static uint32_t last = 0, lastPk = 0;
  uint32_t now = millis();
  if (now - last < 250) return;
  float pps = (mgr.stats.packets - lastPk) * 1000.0f / (now - last);
  last = now; lastPk = mgr.stats.packets;
  auto fresh = [&](uint32_t t, uint32_t lim) { return t && now - t < lim; };
  char iat[8];
  if (fresh(gw.iatMs, 1000)) snprintf(iat, sizeof iat, "%d", gw.iatC); else snprintf(iat, sizeof iat, "--");
  Serial.printf(">> DPID %s %.0f/s%s fmt %u%s nrc %02X:%02X rearm %lu | RPM %.0f  kph %u  TPS %.1f%%  ECT %d  IAT %s | trans %d  oilP %u%s\n",
                mgr.stateName(), pps, gw.fallback() ? " (POLLING FALLBACK)" : "",
                mgr.startFormat(), mgr.startFormatFound() ? (mgr.startFormat() == 4 ? " poll" : " stream") : "?",
                mgr.stats.lastNrcMode, mgr.stats.lastNrc, (unsigned long)mgr.stats.rearms,
                fresh(gw.rpmMs, 1000) ? gw.rpm : 0.0f, fresh(gw.spdMs, 1000) ? gw.speedKph : 0,
                fresh(gw.tpsMs, 1000) ? gw.tpsPct : 0.0f, gw.cltC, iat,
                (int)gw.transRaw - 40, gw.oilPRaw,
                (!mgr.slotOk(1, 0) || !mgr.slotOk(1, 1)) ? " (Mode 22)" : "");
  char pcmBatt[12];
  if (fresh(gw.pcmBattMs, 2000)) snprintf(pcmBatt, sizeof pcmBatt, "%.1f", gw.pcmBattV);
  else snprintf(pcmBatt, sizeof pcmBatt, "--");
  // Fuel tank sender, PCM PID 1155: raw byte (scaling to gallons not known yet).
  char pcmFuel[16];
  if (fresh(gw.pcmFuelVMs, 2000)) snprintf(pcmFuel, sizeof pcmFuel, "%u", gw.pcmFuelVRaw); else snprintf(pcmFuel, sizeof pcmFuel, "--");
  Serial.printf("   wheels %u %u %u %u  brake %.2fV  steer %d  oil %d  batt %.1fV (PCM %s bcast %.1f)  fuel %u (%.1f gal) 1155 raw %s | ABS %s polls %lu ok %lu t/o %lu | CAN %lu/%lu\n",
                gw.wheelRaw[0], gw.wheelRaw[1], gw.wheelRaw[2], gw.wheelRaw[3], gw.brakeV,
                gw.steerEF, (int)gw.oilB - 40, gw.battV, pcmBatt, gw.bcBattV, gw.fuelRaw, gw.fuelRaw * 0.002878f, pcmFuel, gw.absCombined() ? "comb" : "single",
                (unsigned long)gw.pollsSent, (unsigned long)gw.pollsOk, (unsigned long)gw.pollTimeouts,
                (unsigned long)canSent, (unsigned long)canFail);
  // Once a second: where the poll-mode cycle time goes (PCM $2A -> both replies,
  // ABS request -> all three replies, and the rest: loading frames into the HC58, gaps).
  static uint32_t lastT = 0, lastPc = 0;
  if (now - lastT >= 1000) {
    const float cps = (mgr.pollCount() - lastPc) * 1000.0f / (now - lastT);
    lastT = now; lastPc = mgr.pollCount();
    const int cyc = cps > 0.1f ? (int)(1000.0f / cps) : 0;
    Serial.printf("   timing: %.1f cycles/s = %d ms each | PCM reply %u ms  ABS reply %u ms  other %d ms\n",
                  cps, cyc, mgr.stats.pollReplyMs, gw.absReplyMs,
                  cyc ? cyc - (int)mgr.stats.pollReplyMs - (int)gw.absReplyMs : 0);
  }
#endif
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  pinMode(CS_PIN, OUTPUT);  digitalWrite(CS_PIN, HIGH);
  pinMode(RST_PIN, OUTPUT);
  if (OE_PIN >= 0)    { pinMode(OE_PIN, OUTPUT); digitalWrite(OE_PIN, HIGH); }
  if (LED_J1850 >= 0) pinMode(LED_J1850, OUTPUT);
  if (LED_CAN >= 0)   pinMode(LED_CAN, OUTPUT);

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  resetHc58();

  char err[64];
  if (!mgr.validate(err, sizeof err)) Serial.printf("DPID table error: %s\n", err);
  mgr.onPacket(onPacket, nullptr);
  hc58.onFrame(onFrame, nullptr);
  canBegin();
  restoreBattery();
  Serial.println("C5 DPID gateway started (CAN 0x600/0x601/0x602). Send 'c' for CAN status, 'f' for the CAN frames.");
}

void loop() {
  // mgr and gw take turns on the bus: gw.pollTask() sends no ABS/cluster poll while the
  // PCM's $2A replies are due, and holds mgr's next $2A while its own request is out.
  hc58.pump();
  mgr.poll();
  gw.pollTask(millis());

  // The HC58 may be stuck if a DPID restart happens and it has heard no frame at all since
  // the previous restart. Then reset it. (A PCM that just refuses DPIDs still produces
  // frames, so fallback polling isn't interrupted.)
  static uint32_t seenRestarts = 0, framesAtRestart = 0;
  if (mgr.stats.restarts != seenRestarts) {
    seenRestarts = mgr.stats.restarts;
    if (hc58.stats.frames == framesAtRestart) { Serial.println("HC58: no frames heard, reset"); resetHc58(); }
    framesAtRestart = hc58.stats.frames;
  }

  saveBattery();
  canTask();
  printStatus();
  if (Serial.available()) {
    const int ch = Serial.read();
    if (ch == 'c') printCanStatus();
    else if (ch == 'f') printFrames();
  }

  uint32_t now = millis();
  if ((int32_t)(now - ledJOff) >= 0) led(LED_J1850, false);
  if ((int32_t)(now - ledCOff) >= 0) led(LED_CAN, false);
}
