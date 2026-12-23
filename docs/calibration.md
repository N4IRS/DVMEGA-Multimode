# MMDVMCal support (DMR calibration)

The host image answers MMDVMCal version 1 for the calibration states below:
DMR carrier / 1.2 kHz deviation pattern, DMR simplex 1031 Hz test pattern,
interrupt counter/debug output, and RSSI readback. Transmit on/off and TX
level / frequency / RF power changes while keyed are supported. Other
MMDVMCal modes are not implemented (list at the end).

Upstream MMDVM_HS carried `CCalDMR`/`CCalRSSI` and the calibration states; this
port had excluded them (`Globals.h` used to say "Calibration excluded in this
proof of concept" with a constant `m_calState = 0`). The pieces below are the
minimum that lets MMDVMCal calibrate one mode.

## Changes

| Where | Change |
| --- | --- |
| `modem.cpp` `version()` | Host description is now `MMDVM_HS-DVMEGA HR3.27-MM MULTIMODE HOST`. MMDVMCal picks its MMDVM_HS protocol path by comparing the description against a fixed prefix list (`MMDVMCal/MMDVMCal.cpp:661-666`: `ZUMspot`, `MMDVM_HS_Hat`, …, `MMDVM_HS-`, …). The old `MMDVM_HS DVMEGA …` (space) matched none and MMDVMCal exited with `Board not supported`. |
| `Globals.h` | `m_calState` is now a real `extern uint8_t`; `STATE_DSTARCAL` (99) added next to `STATE_DMRCAL` (98). |
| `modem.cpp` `config()` | Accepts `STATE_DSTARCAL` (init only; treated as idle, `select(0)`) and `STATE_DMRCAL` (sets `m_calState=98`, selects DMR) even with the simplex bit clear and mode-enable bits zero, which is what MMDVMCal sends. The simplex requirement (error 6), the `allowed()` check and the busy/decode-lock refusals are unchanged for every normal mode. |
| `modem.cpp` `freq()` | Same relaxation while `m_calState==STATE_DMRCAL`. |
| `modem.cpp` `calData()` + `dispatch()` | `MMDVM_CAL_DATA` (0x08) in `STATE_DMRCAL`: exactly one byte, `1` keys, `0` unkeys. Anything else → NAK 4. Outside DMRCAL → NAK 4. |
| `modem.cpp` deferral | A `SET_CONFIG`/`SET_FREQ` that arrives while a calibration burst is in flight (`txBusy() && transportBusy()`) is applied and deferred: the current burst is allowed to drain (1 frame max), completes normally (PA off, RX restored), and `modemTxAbort()` re-arms calibration with the new parameters. `calRekey`/`calTxOn` are the flags. No NAK 5 during a calibration session. |
| `DMRDMOTX.h` `pending()` | Includes `m_cal`, so the TX pipeline stays "producing" for the whole calibration transmission and ends only when unkeyed. `CDMRDMOTX::createCal()` (the upstream 0x5F pattern, "+3,+3,-3,-3" at DMR symbol rate = 1.2 kHz) is the generator; TX level scales deviation exactly as `DMRTXLevel` does in normal operation. |
| `physical_candidate.cpp` | `retune()` records the plan inputs (`planMode`,`planHz`,`planLow`). The COMPLETE branch acknowledges the post-burst generation bump only when `planCurrent()` still holds; a frequency change made during calibration is therefore retuned by `advanceRF()` instead of being swallowed. Normal (non-calibration) bursts are unaffected: inputs never change during them. |
| `modem.cpp` `modemTxAbort()`, `modemHostLost()`, `SET_MODE` | `modemTxAbort()` re-applies calibration if `calRekey` was set; host loss and `SET_MODE` clear `m_calState`/`calTxOn`. |

`SET_MODE` still refuses calibration state numbers; MMDVMCal does not use
`SET_MODE` (it changes state through `SET_CONFIG` byte 3).

## Use

```
MMDVMCal 115200 /dev/ttyAMA0
```

Keys that work with this firmware (MMDVMCal's MMDVM_HS help):

| Key | Effect |
| --- | --- |
| `e` | enter frequency (default 433.000 MHz; must land in 420–450 MHz and RX=TX) |
| `F` / `f`, `z` | step frequency / set step |
| `T` / `t` | TX level ±0.5 % (deviation) |
| `P` / `p` | RF power ±1 % |
| `D` / `d` | DMR deviation mode (`STATE_DMRCAL`, 1.2 kHz pattern at the current TX level) |
| `C` / `c` | carrier-only mode (same state; next frequency step sends TX level 0 → no deviation) |
| space | toggle transmit (`CAL_DATA` 1/0) |
| `H`/`h`, `Q`/`q`, `V` | help, quit, MMDVMCal version |

Workflow: `e` → frequency; `D`; space (keyed 1.2 kHz); measure with a receiver
or SDR; `T`/`t` adjusts the level — the change is applied by a short automatic
re-key (burst drains, PA off, retune if frequency moved, re-armed ≈ tens of
ms) because the firmware has no mid-burst R2 rewrite; then read the level
MMDVMCal prints and put it in `MMDVM.ini`:

- `[Modem] DMRTXLevel=<N>` (or `TXLevel=<N>` for all modes) — the TX level
  percentage MMDVMCal prints (it is the same scale the firmware uses in normal
  operation: `modemTxLevel()`, through `adfTxHostR2()`).
- `TXOffset=<Hz>` from the `F`/`f` result, `RFLevel=<N>` from `P`/`p`.

MMDVMCal polls `GET_STATUS` roughly once a second, which keeps the 2 s host
watchdog satisfied. If it stops, the watchdog drops the transmitter and the
modem returns to idle. An unkeyed calibration state persists until the host
changes mode or is lost.

## DMR BER test and frequency sweep

MMDVMCal's `b` (DMR BER FEC) and `S` (WPSD frequency sweep) work in normal
DMR state: the firmware forwards received DMR frames (`0x18`/`0x1A`) and
MMDVMCal computes BER from them. `SET_FREQ` (0x04) and a same-mode
`SET_CONFIG` are accepted while the receiver is decoding, so sweep steps
retune without NAK 5; `SET_MODE` and changing mode via `SET_CONFIG` still
return NAK 5 while decoded. A sweep at 433.000 MHz against a keyed DMR radio
completed with `Min offset = -750, Max offset = 50, Optimal offset = -350`.

## DMR simplex 1031 Hz (`STATE_DMRDMO1K`, 92; MMDVMCal `M`/`m`)

Accepted by `SET_CONFIG` alongside `STATE_DMRCAL`; `CAL_DATA` keys the
upstream DMR simplex 1031 Hz test pattern (CC1, ID1, TG9): `CDMRDMOTX` emits
VH, six `VOICE_1K` frames with the embedded LC/sync overrides from
`SYNCEMB_DMO1K`, repeated while keyed, and VT after unkey. The frame tables
are in PROGMEM (`VOICE_1K`, `VH_DMO1K`, `VT_DMO1K`, `SYNCEMB_DMO1K`) and are
the GPL-2.0-or-later patterns from `MMDVM_HS` `CalDMR.cpp`. Reconfiguration
while keyed uses the same deferred rekey path as `STATE_DMRCAL`.

## Interrupt counter (`STATE_INTCAL`, 100; MMDVMCal `i`) and debug output

Accepted by `SET_CONFIG`, selects DMR receive and counts RF clock interrupts
(`int1Edges`, incremented in the INT1 ISR). Every 32,000 `modemTick()` passes
it resets the counter and, when the `SET_CONFIG` debug bit (`0x10`, MMDVMCal
`w`) is set, emits `MMDVM_DEBUG3` (`0xF3`) with `Counter INT1/INT2:`, the
count/2 and `0`. `CAL_DATA` is ACKed and ignored in this state.

## RSSI calibration (`STATE_RSSICAL`, 96; MMDVMCal `s`)

Accepted by `SET_CONFIG`, selects DMR receive and every 32,000 `modemTick()`
passes reads ADF7021 register 7 (`0x0147`, RSSI readback), applies the
upstream gain-correction formula and emits `MMDVM_RSSI_DATA` (`0x09`, six
bytes: max/min/ave, currently all the sampled value — the 6-sample average
from 1.7.8 is not implemented to stay inside flash). `CAL_DATA` is ACKed and
ignored. The readback is wrapped in an atomic block and reuses the existing
`PB2` SDATA, `PD7` SCLK and `PB3` SLE lines. Hardware probing on the
HR3.27-MM board found ADF7021 `SREAD` routed to AVR `PD4` (Arduino D4):
raw RSSI words were read only on `PD4` (`0x032C`/`0x033F`, gain code 6),
while all other unused pins read `0xFFFF`. With `PD4` the RSSI calibration
returned varying values (81–108 dBm baseline; 47 dBm during a nearby
handheld transmission).

## Not supported

`g` (POCSAG) returns NAK 4 (`SET_CONFIG`/`SET_MODE` with POCSAG state numbers;
POCSAG TX and its calibration are excluded). `K k`, `B`, `J j n` are accepted
as normal mode switches but the other-mode BER generators/patterns are not
implemented or untested. `S` is WPSD's host-side sweep; `S`/`s` mapping
differs from upstream g4klx MMDVMCal. `MMDVM_SET_LIGHTS` / ` Lights` are
omitted because the HR3.27-MM board has no lights fitted; CW ID
(`MMDVM_SEND_CWID`, 0x0A) is not implemented. The EEPROM/INI write keys
(`X x v u E Z U W I`) act on the host side in MMDVMCal and do not involve the
firmware.

## Tests

`firmware/integration_test.cpp` (native target `integration-native`, now built
with `-DMULTIMODE_HOST` so it sees the shipped version string) covers: the
`MMDVM_HS-` prefix, the exact 24-byte `SET_CONFIG` payload MMDVMCal sends at
init (`STATE_DSTARCAL`, duplex flag, modes 0), the MMDVMCal `SET_FREQ` layout,
`STATE_DMRCAL` switching to DMR, `CAL_DATA` on/off and payload validation,
reconfiguration while keyed, `STATE_DMRDMO1K` pattern keying/unkeying,
`STATE_INTCAL` debug3 counter frames with debug on/off, `STATE_RSSICAL`
RSSI_DATA frames, and return to a normal simplex config.
`make -s integration-native` runs it; all other native targets still pass.

`multimode-host` builds with `-mrelax -finline-limit=10` to fit below the
verified HR3.26 application end `0x7369`; without those flags the same source
is about 400 B larger. Current build: 29,490 B flash (0x0000–0x7331, 56 B
below `0x7369`), 1,762 B static SRAM, corrected `stack_audit.py` bound 156 B
→ 130 B slack, 21/21 native tests, `-Wall -Wextra` clean. Hardware checks:
DMRDMO1K keyed/unkeyed at 441.900 MHz via MMDVMCal `M`/space; INTCAL emitted
`Counter INT1/INT2` debug frames; RSSICAL varied with RF input on `PD4`
(81–108 baseline, 47 near a keyed handheld); a 120 s log watch showed no
modem errors, protocol reconnects, or calibration failures.
