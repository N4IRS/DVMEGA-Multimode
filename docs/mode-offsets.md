# MMDVM_SET_OFFSETS (per-mode frequency offsets)

Added 2026-12-22. Implements the WPSD MMDVM_HS 1.7.8 command `0x0E`
(`artifacts/MMDVM_HS-1.7.8/SerialPort.cpp` `CSerialPort::setOffsets`) so
MMDVMHost can give each mode its own RX and TX frequency offset in Hz.

## Protocol

- Command `0x0E`, payload 24 bytes (longer payloads are accepted, extra bytes
  ignored; shorter → NAK 4).
- Six `(int16 LE rx, int16 LE tx)` pairs in order: **D-Star, DMR, YSF (System
  Fusion), P25, NXDN, M17**.
- Each value must be within ±10000 Hz (`OFFSET_MAX` in 1.7.8); any value
  outside → NAK 4 and nothing is stored.
- ACK on success. All zeros is the same as never sent.

## Behaviour on this port

- Stored in `modem.cpp` as `int16_t offRx[6]`, `offTx[6]` (payload order);
  the active mode picks its slot via `offSlot()` (1→0, 2→1, 3→2, 4→3, 5→4,
  7→5). Calibration states run with `mode == 2`, so they use the DMR slot,
  matching 1.7.8 where calibration runs with `m_modemState = STATE_DMR`.
- The SET_FREQ base frequency (`rxHz`/`txHz`) is unchanged. `modemRxHz()` and
  `modemTxHz()` return base + offset for the active mode; the RX plan is built
  from `modemRxHz()` and `prepareTX()` from `modemTxReg()` (effective), so RX
  and TX offsets are independent as the command specifies.
- If base + offset leaves 420–450 MHz the offset is ignored for that mode
  (base is used) — this port's `uhfReg0()` band check would otherwise reject
  it. 1.7.8 only range-checks each value against ±10000.
- When `configured && freqSet && !txBusy() && !decoded`, storing the offsets
  bumps `rfGeneration` so the foreground retunes to the new effective RX
  frequency on the next loop. While transmitting/decoding it applies at the
  next `select()`/mode change, as 1.7.8 describes ("takes effect when the
  radio is next set up").

## Host side

WPSD MMDVMHost has `CModem::setModeOffsets` and logs
`Per-mode offsets sent: D-Star %d/%d, DMR %d/%d, YSF %d/%d, P25 %d/%d, NXDN
%d/%d, M17 %d/%d Hz (RX/TX)`. It only sends `0x0E` when the version
description contains the capability token **` ModeOffsets`** (leading space);
otherwise it logs "using [Modem] RXOffset and TXOffset only". The host image
therefore reports:

```
MMDVM_HS-DVMEGA HR3.27-MM MULTIMODE HOST ModeOffsets
```

MMDVMCal's prefix check (`MMDVM_HS-`) and the MMDVMHost version line are
unchanged by the suffix. Where MMDVMHost takes its per-mode values from is
host-side configuration; `[Modem] RXOffset/TXOffset` remain the global
offsets.

## Memory budget

The offsets are 24 B of SRAM, so the change paid for them:

| Item | Bytes |
| --- | --- |
| `offRx[6]` + `offTx[6]` | +24 |
| Cached `rxReg`/`txReg` removed; `modemRxReg()`/`modemTxReg()` compute with `uhfReg0()` on demand | −8 |
| Dead `m_modeTimerCnt` removed (written in `DMRDMORX.cpp`, `DStarRX.cpp`, `select()`; never read) | −4 |
| `PR_FILL[39]` moved from RAM to `PROGMEM` (`DMRDMOTX.cpp`) | −39 |
| `modeFor()` rewritten without the 58-byte compiler switch table | −58 |

Current `multimode-host`: 29,490 B flash (0x0000–0x7331, 56 B below the
verified HR3.26 application end 0x7369), 1,762 B static SRAM, corrected
`stack_audit.py` bound 156 B → 130 B slack, `-Wall -Wextra` clean.
`planImpl()` reads profile fields with `pgm_read_*` instead of copying a
`Profile` to the stack (stack frame 36 → 22 B). Also:
`MMDVM_SERIAL_DATA` (0x80, Nextion pass-through) is ACKed and ignored instead
of NAKed, so MMDVMCal stops printing `Received a NAK to the SERIAL_DATA
command from the modem` on every key press (upstream MMDVM_HS without
`SERIAL_REPEATER` NAKs it; nothing else uses 0x80 here).

## Tests

`firmware/integration_test.cpp` covers: short payload → NAK 4, ±10001 → NAK 4
with old values kept, longer payload accepted, P25 slot (+300/−150) and DMR
slot (+10000/0) reflected in `modemRxHz()/modemTxHz()/modemRxReg()/modemTxReg()`
only while that mode is active, idle shows base, out-of-band effective
frequency falls back to base, zeroing restores base, and the version
description carries the ` ModeOffsets` token after `MMDVM_HS-`.

All 21 native targets pass; AVR `multimode-host` built warning clean.
