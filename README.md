# DpidBridgeHC58: C5 Corvette J1850 → AIM CAN gateway with PCM DPID streaming (XC68HC58, ESP32)

This sends **the same three CAN frames as `c5_vpw_sniff_poll`** (`c5_engine.dbc`, 20 Hz, 500 kbit/s), byte for byte, so nothing changes in Race Studio:

| ID | Bytes |
|---|---|
| 0x600 engine | RPM (16-bit), speed, throttle ×0.5, coolant −40, valid flags, counter |
| 0x601 chassis | wheel speeds ×4, brake pedal ×0.5, oil temp −40, battery ×0.1, valid flags |
| 0x602 powertrain | trans temp −40, oil pressure raw, flags, steering (signed 16-bit), fuel raw (16-bit), fuel flag |

**DBC note:** the `0x602` steering (bytes 3–4, ×0.25°) and fuel (bytes 5–6) signals are sent by `canTask()`, but `c5_engine.dbc` doesn't list them yet. This sketch sends them exactly as before.

## Where the values come from now
| Data | Source |
|---|---|
| RPM, speed, throttle, coolant, IAT | **PCM DPID FE**, streamed about every 50 ms after one `$2C`/`$2A` setup (was: Mode 01 polling) |
| Trans temp `1940`, oil pressure `115C` | **PCM DPID FD**, streamed (was: Mode 22 polling) |
| Wheel speeds, steering, brake | ABS 0x28 DPIDs 20 / 40 / 41, one-shot `$2A` polls (as before) |
| Oil temp | cluster 0x60 DPID 12, one-shot poll (as before) |
| Battery, fuel level, RPM, coolant | passive broadcasts (as before) |

The module polls no longer share bus time with PCM polling, so they now run at about 20 polls/s: each of the four comes round about every 200 ms.

**Fallbacks:**
- **The PCM refuses a PID inside a DPID** (7F 2C): that PID is skipped, the rest still streams, and the refused one is polled the old way (Mode 01 / Mode 22).
- **No DPID stream for 5 s** (the PCM ignores `$2C`, or keeps failing): all PCM values are polled like the old sketch until the stream comes up.
- **The HC58 hears nothing at all** between two DPID restarts (not even its own echoes): it is reset.

## Changes after the first car test (2026-12-15)
The first run on the C5 (ignition on, engine off) stayed in `POLLING FALLBACK`, with "PCM refused every PID" once a second. Polling kept every value coming, but no DPID stream started.
- **Cause:** the `$2C` frames were one field short. LS1-family PCMs expect the definition byte, a PID and a second PID field padded with `FF FF`: `6C 10 F1 2C FE 4A 00 0C FF FF`. Without it, the PCM answers with error code 12 (bad format). **Fixed.** The fake PCM in the tests now insists on that format.
- **Refusals no longer stick forever:**
  - Only error codes 11, 12 and 31 mark a PID as "can't go in a DPID".
  - Temporary errors (21 busy, 22 conditions not correct, ...) are retried.
  - If the PCM refuses every PID, the sketch keeps polling and tries DPIDs again after 30 s, instead of once a second forever.
- **Re-arm:** if a stream goes quiet, the sketch first re-sends `$2A` (plus the filter and receive-mode commands, which are cheap) up to twice, and only then defines everything again. It's reported that some LS1 PCMs stop streaming a few seconds after each `$2A`; with this, the stream keeps going.
- **Status line:** shows the PCM's last error code (`nrc 2C:12` = mode, code) and the re-arm count. IAT shows `--` when it has no fresh value.

What to look for on the next run: `>> DPID RUN 40/s nrc 00:00`. If it still falls back, the `nrc` value says why.

## Second car test and the C5 evidence (2026-12-15, evening)
- **`$2C` now accepted:** with the `FF FF` padding, the PCM confirmed every definition.
- **`$2A` rejected:** the PCM answered rate `04` with error 12, so no stream started. Two independent C5 setups (a RaceChrono forum thread and a shared spreadsheet) agree on two things:
  - They use the same `$2C` format.
  - They don't stream: they send `6C 10 F1 2A 01 FD FE` (rate 01 = one reply per DPID) for every update.
- **Format search:** the sketch now tries `$2A` formats in turn: rate 14 padded, 14 unpadded, 04 padded, 04 unpadded, then **poll mode**. In poll mode it sends `$2A 01 <dpids>` every 50 ms, getting both DPIDs about 20 times a second from one request.
  - Whether a format works is decided by packets arriving, not by error codes, because a PCM may stream while still complaining about the `00` padding.
  - The first format that produces packets is kept. A C5 should settle on poll mode within 1–2 s of the definitions being accepted.
- **Fallback bug fixed:** the PCM values are now polled whenever no DPID packet has arrived for 3 s. Before, a PCM that accepted `$2C` but rejected `$2A` passed through RUN once a second, which kept polling from ever starting, so RPM/TPS/coolant/trans/oil went out as 0.
- **Status line:** shows `fmt N poll` / `fmt N stream` once a format works, or `fmt N?` while it is still searching.
- **PID notes from the spreadsheet:**
  - It gives oil pressure as `11 1C`. This sketch keeps `11 5C`, which answered Mode 22 on this car.
  - Other PIDs it lists, if you want to add them:
    - knock retard `11 A6`
    - B1S2 / B2S2 O2 voltage `11 46` / `11 49` (×1.107/255 V)
    - accelerator pedal `12 B0`

## Third car test: streaming works (2026-12-15, 21:45)
- **Result:** the format search found **rate 14, padded** (`6C 10 F1 2A 14 FE FD 00 00`), and the PCM streams both DPIDs. IAT, coolant, trans temp and oil pressure now come from the DPIDs.
- **Rate:** about 10–12 packets/s in total, so roughly 5–6 updates a second per DPID.
- **Stops after ~10 s:** the PCM stops streaming about 10 s after each `$2A`. The re-arm brought it back each time (the PCM answered `7F 2A 23` but resumed), but only after a 1 s silence, which dropped the RPM/speed/TPS valid flags on 0x600 for that second.
- **Fix:**
  - `$2A` is now re-sent every 4 s while streaming (`refreshMs`).
  - A stall is noticed after 600 ms (`staleMs`).
  - Against a fake PCM that stops 10 s after each request, 35 s of CAN frames showed no dropouts. If the real PCM doesn't restart its timer on the refresh (it may answer `23` and carry on), the worst case is now a ~0.6 s gap every 10 s instead of 1 s.
- **Option `DPID_POLL_MODE 1`:** polls both DPIDs every 50 ms (`$2A 01 FE FD`) instead of streaming, as in the C5 RaceChrono thread. It may give a higher update rate than streaming's ~5/s. Compare the pkt/s on the status line.

## Fourth car test: poll mode (2026-12-15, 21:50)
- **Rate:** poll mode gave 28–40 DPID packets/s in total (vs ~10 streaming), but it was unstable.
- **Fused packets:** RPM jumped to 3654 while coolant and IAT dropped to −40 °C, a couple of times a second. These were fused packets: FE's header with FD's data (RPM `0x391A` = trans raw 57 + oil pressure raw 26).
  - Loading a frame into the HC58 blocks for about 15 ms. Polling every 50 ms meant transmitting while the replies were arriving, and the HC58 holds only a few received bytes, so the bytes in between were lost.
  - The same congestion starved the ABS/cluster polls: 18% timed out.
- **Battery 0 after a reflash/reset:** the battery broadcast only comes on change or key-on, so after an ESP32 reset there is no value until it next changes.
- **Fixes:**
  - **Pacing:** poll mode now asks again only after both DPIDs have answered (or after 250 ms), and no sooner than every 80 ms.
  - **Reading during transmit:** `Hc58Host` reads the receive buffer between the bytes of a frame it is loading (`HC58_READ_DURING_TX`). It also waits for a frame in progress to finish before it starts sending.
  - **Battery value kept:** the last battery voltage is kept in RTC memory across resets and brownouts (not across a power-off).
  - **Default:** `DPID_POLL_MODE 1` is now the default.
- **Tested:** the fake HC58 now has a 3-byte receive buffer, and at 50 ms it reproduces the car's fused packets and failed polls.
  - With the fixes at 80 ms: no fused packets, 10 bytes lost instead of 578, about 23 DPID packets/s (~11–12 per DPID), and 99% of ABS/cluster polls answered.
  - Pacing alone (read-during-transmit off) fixes the fused packets but leaves the module polls starved.
- **If** `$2C` definitions or ABS polls stop being answered after this update, set `HC58_READ_DURING_TX 0`: that would mean the real chip doesn't like reads between transmit bytes.

## Setup
1. Copy the `DpidBridgeHC58` folder into your Arduino folder and open `DpidBridgeHC58.ino`. All seven source files stay in that one folder; no libraries are needed.
2. `BOARD_REV_AB 0` = your DevKit + module wiring (CS 5, RST 4, CAN 17/16, the same as the c5 sketch). Use `1` for the rev A/B board.
3. The options use the same names as in the c5 sketch: `J1850_RPM`, `CAN_1MBPS`, `CAN_NO_ACK`, `BATT_HOLD_MS`, `BRAKE_V_*`.
4. **Serial (115200):** two status lines every 250 ms showing the DPID state and packets/s, all values, poll counts and CAN counts. Send `c` for CAN status.

## First run on the car (ignition on, then engine running)
1. Look for `>> DPID RUN 40/s`. That means both PCM DPIDs are streaming, about 20/s each.
2. `(Mode 22)` after oil pressure means the PCM refused `1940` or `115C` in the DPID, so they're polled instead. That's fine.
3. `(POLLING FALLBACK)` means the PCM isn't doing DPIDs. Set `SNIFF 1` and look for `7F 2C` or `7F 2A` replies.
4. **CRC check:** with `SNIFF 1`, a PCM `6A` line should show 11 bytes. If it shows 12, set `rxHasCrc = true` in `Hc58Config`.

## Files
- `DpidBridgeHC58.ino`: pins, options, DPID table, CAN output.
- `DpidManager.h/.cpp`: the DPID define/start/keep-alive logic, shared with the STM32 DpidBridge (LS1 `$2C` format, `skipRejected`, re-arm).
- `Hc58Host.h/.cpp`: the XC68HC58 SPI driver. Request replies must now match the request's mode.
- `C5Gateway.h/.cpp`: decoding, module polls, fallbacks and the three AIM frames (the same logic as `canTask()`).
- `test/`: PC tests.

## Tested (PC, fake HC58 + fake C5 bus): all pass
- **`gateway_test`:** the three frames match `canTask()`'s formulas byte for byte in four PCM scenarios:
  - normal streaming
  - PID `1940` refused in the DPID
  - `$2C` refused entirely
  - `$2C` ignored
  
  Also covered: the counter, valid flags going stale at key off, and Mode 22 replies not being mistaken for `$2C` answers.
- **`hc58_test`:** the HC58 driver (streaming, no end markers, key cycle, NRC, other traffic).
- **`dpid_test`** (in DpidBridge): the DPID logic.

The sketch has not been built with Arduino-ESP32 (only syntax-checked against stub headers) and has not run on the car.

```
cd test
g++ -std=c++11 -O2 -I .. gateway_test.cpp ../C5Gateway.cpp ../Hc58Host.cpp ../DpidManager.cpp -o gt && ./gt
g++ -std=c++11 -O2 -I .. hc58_test.cpp ../Hc58Host.cpp ../DpidManager.cpp -o ht && ./ht
```

## Not carried over from c5_vpw_sniff_poll
- The PID probe, the Mode 22 scan and the DPID probe (`p` / `s` / `d`)
- The NEW/UPD sniffer table. `SNIFF 1` prints every frame instead.

Keep the old sketch for exploring; use this one for logging.

## Car test 2026-12-15 21:58 (poll mode, v6) and fix (v7)

Log: FE (RPM/TPS/ECT/IAT) went silent every ~600 ms, re-arm count climbing, IAT "--",
TPS 0, about half the ABS/cluster polls timing out. Cause: the ABS/cluster polls and the
DPID `$2A 01` polls ran independently, so a module poll often went out just as the PCM
was about to answer the `$2A`, and one of the two replies was lost.

v7: the two take turns. `C5Gateway` sends no module poll while the PCM's `$2A` replies
are due (`Manager::busy()`), and holds the manager's next `$2A` (`Manager::holdTx()`)
while its own request is out. `HC58_READ_DURING_TX` is back to 0 (not needed now).
Expect ~12 updates/s per DPID and module polls answered almost every time.
New PC test 15 models the reply collisions.

## Car test 2026-12-15 22:04 (v7) and fix (v8)

Module polls fixed (283 of 289 answered), but DPID setup never finished: each try got a few
`$2C` answers, then one went unanswered ("no answer to $2C FE PID ..."), over and over, with
POLLING FALLBACK on. The turn-taking from v7 covered `$2A` but not `$2C`, so definitions went
out while a fallback/module poll was waiting for its reply.

v8: the `$2C` definitions and the `$2A 00` stop also wait while a gateway poll is out.
New PC test 16 (setup again while fallback polling runs).

## Car test 2026-12-15 22:07 (v8) and v9: everything at about the same rate

v8 on the car: poll mode stable (rearm 0, IAT steady, 147 of 148 module polls answered), about
9-10 updates/s per DPID, but the ABS/cluster polls only got ~4.5 requests/s between them
(each value about once a second).

v9 evens it out:
- ABS DPIDs 20/40/41 (wheels, steering, brake) asked in one request: `6C 28 F1 2A 01 20 40 41`.
  If the ABS only answers the first DPID of a list, after 5 tries it goes back to one DPID per
  request by itself (status line shows `ABS single` instead of `ABS comb`).
- In poll mode the PCM `$2A` and the ABS request take strict turns: one ABS turn per PCM poll.
- Cluster oil temp (DPID 12) once a second as an extra turn: it changes slowly.
- `pollIntervalMs` 80 -> 40 (now only a floor; the turn-taking sets the pace).

PC simulator (test 17): FE, FD, wheels, steering, brake each ~8.8/s, oil temp ~0.9/s.
With an ABS that refuses lists: PCM ~12/s, each ABS value ~4/s.

## Car test 2026-12-15 22:15 (v9) and v9.1 timing line

v9 on the car: combined ABS request works (`ABS comb`, brake voltage follows the pedal),
everything equal, but only ~5 updates/s each (ABS requests 11 -> 180 in 30 s; DPID ~9.5 pkt/s).
A PCM + ABS cycle takes ~190 ms on the car vs ~113 ms in the simulator.

v9.1 adds a once-a-second status line to find where the time goes:
`timing: X cycles/s = N ms each | PCM reply A ms  ABS reply B ms  other C ms`
(simulator: PCM reply ~46 ms, ABS reply ~59 ms).

## 2026-12-16: battery voltage missing on CAN (v9.2)

Battery (A8 73 60 08) and fuel (A8 83 10 13) are broadcast only at key-on and when the value
changes. With a steady voltage there was no new broadcast, so after BATT_HOLD_MS (5 min) 0x601
sent 0 with the battery-valid flag cleared, while the serial line kept printing the last value.
Now both stay valid as long as the bus is active (any frame in the last 3 s), and are still held
5 min after the bus goes quiet, as canTask did. PC test 18.

## 2026-12-16: battery voltage from the PCM (v9.3)

DPID FD gets a third PID: 1141, ignition voltage (GM enhanced PID list from a 1997 LS1 Camaro),
scaled raw / 10 V (UNVERIFIED). CAN 0x601 byte 6 uses the PCM value while it is fresh (< 2 s,
6-18 V) and the cluster broadcast otherwise, so a PCM that refuses 1141 changes nothing.
Serial status shows both: `batt 12.5V (PCM 12.5 bcast 12.4)`. PC test 19.

Car 2026-12-16 18:19: PCM accepted 1141 in DPID FD; raw / 10 matches the broadcast
(PCM 11.5 V, broadcast 11.5 V). Scaling confirmed.

## 2026-12-16: fuel level from the PCM, under test (v9.4)

DPID FD gets two test PIDs (FD now 5 of 6 bytes): 002F fuel level (raw x 100 / 255 %) and
1155 fuel sender (raw x 5 / 255 V, scaling guessed; from a GM truck PID list, may be refused).
Serial only: `fuel 5793 (16.7 gal) PCM 002F 87% (222) 1155 2.10V (107)`. CAN fuel still comes
from the broadcast until we know which PCM value tracks it. PC test 20.

Car 2026-12-16 19:00: PCM refused 002F in a DPID (NRC 31); 1155 accepted, steady raw 128 at
about 16.7 gal (broadcast 5793). 002F removed; FD is now 1940, 115C, 1141, 1155 (4 of 6 bytes).
1155 is shown as its raw byte on serial; CAN fuel stays on the broadcast until a second point
(different fuel level) gives the 1155 -> gallons scaling.
