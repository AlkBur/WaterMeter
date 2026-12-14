# WaterMeter

A battery-powered, two-channel pulse water meter for **Home Assistant / ZHA**, built on a **TI CC2530** with **Z-Stack 3.0.2**.

The firmware exposes standard Zigbee **Simple Metering (`0x0702`)** on two endpoints, so ZHA creates native accumulating volume sensors — **no custom quirk is required**. The existing Analog Input (`0x000C`) interface is kept for the raw litre total and the pulse coefficient.

---

## Contents

- [Overview](#overview)
- [Repository layout](#repository-layout)
- [Hardware](#hardware)
- [Zigbee interface](#zigbee-interface)
- [Home Assistant / ZHA](#home-assistant--zha)
- [Initial meter readings](#initial-meter-readings)
- [Building the firmware](#building-the-firmware)
- [Flashing and preserving NV](#flashing-and-preserving-nv)
- [Firmware behaviour](#firmware-behaviour)
- [Troubleshooting](#troubleshooting)
- [Limitations](#limitations)
- [Russian documentation](#russian-documentation)

---

## Overview

- Two independent pulse inputs:
  - **Endpoint 8** — cold water;
  - **Endpoint 9** — hot water.
- Each endpoint provides:
  - **Analog Input (`0x000C`)** — `PresentValue` in litres, `Resolution` in litres per pulse;
  - **Simple Metering (`0x0702`)** — `CurrentSummationDelivered` in millilitres, unit “litres”, multiplier 1, divisor 1000.
- ZHA shows each channel as a `Summation delivered` sensor:
  - unit `L`, device class `volume`;
  - state class `total_increasing`;
  - three decimal places (`12.500 L`).
- Totals and pulse coefficients are stored in NV with an A/B record and CRC16, so they survive power loss.
- The device is a sleepy end device (`PM2`), polls its parent once per minute, and opens a fast-poll window for interviews.
- Battery voltage and percentage are reported through the standard Power Configuration cluster.

Design decisions:

- Metering is used instead of only Analog Input because ZHA maps `CurrentSummationDelivered` to `TOTAL_INCREASING`, which is the correct semantic for a utility meter. Analog Input would be a plain `MEASUREMENT`.
- `InstantaneousDemand` is intentionally **not implemented**: the meter only counts pulses and has no flow-rate information. ZHA correctly marks `0x0400` as unsupported after a successful read, so no extra entity is created.
- No `zcl_se.c` is required; generic ZCL attribute handling covers the Metering cluster.

---

## Repository layout

```
Source/
  zcl_genericapp.c          application logic, pulses, NV, reports, sleep
  zcl_genericapp.h          endpoints, constants, event bits
  zcl_genericapp_data.c     attribute tables, cluster lists, descriptors
  OSAL_GenericApp.c         OSAL task registration
CC2530DB/
  Water.ewp                 IAR project
  Water.eww                 IAR workspace
  Water.ewd                 IAR debugger settings
  f8wConfigWater.cfg        Z-Stack compile-time configuration
firmware/
  Water.hex                 prebuilt application image (no NV data)
tools/
  make_combined_hex.ps1     merges the application HEX with NV pages 121-126
patches/
  bdb_Reporting.c.patch     SDK fix for bdb_RepReport() (shared value buffer)
Connect.png                 CC Debugger / module wiring reference
README.md                   this file
README_RU.md                Russian documentation
```

Only the **CC2530 / EndDeviceEB** target is used. The `CC2531` and `CC2538` folders that come with the Z-Stack template are not part of this project and are ignored.

---

## Hardware

### Pulse inputs

| Channel | CC2530 pin | Active level |
|---|---|---|
| Cold water (EP8) | **P0.4** | low (contact to GND) |
| Hot water (EP9) | **P1.4** | low (contact to GND) |
| Pairing button | **P0.1** | low (button to GND) |

Both pulse inputs are configured as inputs with **internal pull-ups** and falling-edge interrupts:

```c
#define WATER_COLD_PIN_BV  BV(4)   /* P0.4 */
#define WATER_HOT_PIN_BV   BV(4)   /* P1.4 */
```

- Reed contacts are dry contacts: connect the contact between the pin and **GND**. Polarity does not matter.
- No external pull-up resistors are needed.
- Pulse inputs are debounced in software: a closure must stay low for 16 consecutive 2 ms samples (≈32 ms), a release must stay high for 5 consecutive 10 ms samples (≈50 ms). See [Contact filtering](#contact-filtering).
- For long cables, add a 1 kΩ series resistor at the pin and a 100 nF capacitor to GND.

### Battery and power

- Supply: **2×AA** in series (2.0–3.6 V; fresh alkaline ≈ 3.0–3.2 V).
- Do **not** use 3×AA / 4×AA (4.5–6 V).
- If a 3.7 V Li-ion cell is used, add a 3.0 V LDO.
- Put 100 nF on each VDD pin and a 10–100 µF bulk capacitor near the module to absorb transmit current bursts.
- Battery voltage is measured internally through the CC2530 **VDD/3** channel; no external divider is required.
  - ≈ 2.0 V → 0 %
  - ≈ 3.0 V → 100 % (ZCL value 200, i.e. 0.5 % units)

### Power consumption and battery life

Measured on the CC2530 module used by this project:

| State | Current |
|---|---|
| PM2 sleep (CPU and radio off) | ≈ 1.1 µA |
| Active, radio off | ≈ 8 mA |
| Transmit burst (a few ms) | ≈ 25–30 mA |

Average current depends on the wake schedule:

- MAC poll every 60 s, ~5–10 ms per wake;
- Metering heartbeat: two reports every 5 minutes;
- Battery measurement every 6 h: 200 ms settle + 4 × 4 ADC samples,
  ~0.35 s typical (2.4 s worst case);
- 180 s awake after reset or during commissioning.

That gives **≈ 5–10 µA average**.

With 2×AA alkaline (2000–2500 mAh usable down to 2.0 V):

```text
2000–2500 mAh / 5–10 µA ≈ 200 000–500 000 h ≈ 25–55 years
```

This is only the load budget. In practice the shelf life of the cells
dominates: alkaline self-discharge is 2–3 %/year (≈ 5–7 µA equivalent),
so expect **5–10 years at room temperature** and **3–6 years at
+35…+40 °C**. Cheap cells can leak after 2–4 years; replace them every
3–5 years or use branded leak-resistant AA cells.

Because the percentage is linear from 2.0 V (0 %) to 3.0 V (100 %), the
reported value stays around 50–60 % for most of an alkaline cell's life
and falls quickly near the end. This is expected, not a measurement fault.

### Battery measurement check

Battery attributes are exposed on **endpoint 8**, cluster **Power
Configuration (`0x0001`)**. Read `BatteryVoltage (0x0020)` and
`BatteryPercentageRemaining (0x0021)` there; the other endpoint carries no
battery data.

The measurement runs only after a **200 ms** settle following wake-up.
Four series of four ADC samples are taken, with 50 ms between series, and
the median of the four series averages is used. The measurement is
rejected when the median is 0 or ≥ 2047, when the result is outside
1500–3600 mV, or when the two middle series differ by more than **15 %**
(an application sanity rule, not a CC2530 datasheet limit). In that case
the previous trustworthy value is kept and no report is sent. A stable low
voltage is written as-is: the percentage is never clamped or rate-limited
to hide a supply problem.

A direct read returns the current device values (for example `0x0020 = 30`
(3.0 V) and `0x0021 = 199` (99.5 %)). Home Assistant updates after a report or
a ZHA read; `zha_toolkit` raw reads do not update the Zigpy cache. The old
firmware could report `0x0021 = 32` (16 %, ≈2.16 V) immediately after wake;
the settle-and-median path prevents such a transient from reaching the
attributes.

### Programmer connection

`Connect.png` shows the CC Debugger / SmartRF04EB 10-pin header wiring:

![CC Debugger / SmartRF04EB 10-pin header wiring](Connect.png)

- 3.3 V, GND, RESETn, **DC** (debug clock), **DD** (debug data);
- on CC2530, **DC = P2.2** and **DD = P2.1**.

Note: the debugger can power the target from its 3.3 V pin. When the board already has a battery, do not feed 3.3 V from both sources at the same time — either disconnect the battery while flashing, or leave the debugger’s 3.3 V pin unconnected.

---

## Zigbee interface

Device type: `ZCL_HA_DEVICEID_SIMPLE_SENSOR` (`0x000C`).
Profile: Home Automation (`0x0104`).

### Endpoints and clusters

| Endpoint | Purpose | Input clusters |
|---|---|---|
| 8 | Cold water | `0x0000` Basic, `0x0001` Power Configuration, `0x0003` Identify, `0x000C` Analog Input, `0x0702` Metering |
| 9 | Hot water | `0x0000` Basic, `0x0003` Identify, `0x000C` Analog Input, `0x0702` Metering |

Both endpoints have Basic (`0x0000`) in their output cluster list.

### Metering attributes (`0x0702`)

| Attribute | ID | Type | Value |
|---|---|---|---|
| `CurrentSummationDelivered` | `0x0000` | `uint48` | accumulated volume in **millilitres** (read/write) |
| `Status` | `0x0200` | `bitmap8` | `0` (`NO_ALARMS`) |
| `UnitOfMeasure` | `0x0300` | `enum8` | `0x07` (litres) |
| `Multiplier` | `0x0301` | `uint24` | `1` |
| `Divisor` | `0x0302` | `uint24` | `1000` |
| `SummationFormatting` | `0x0303` | `bitmap8` | `0xFB` |
| `MeteringDeviceType` | `0x0306` | `bitmap8` | `0x02` (water) |

With multiplier 1 and divisor 1000, ZHA displays `12500` as `12.500 L`.

### Analog Input attributes (`0x000C`)

| Attribute | ID | Type | Value |
|---|---|---|---|
| `PresentValue` | `0x0055` | `single` | accumulated volume in **litres** (read/write) |
| `Resolution` | `0x006A` | `single` | litres per pulse (read/write) |
| `EngineeringUnits` | `0x0075` | `enum16` | `82` (litres) |
| `ApplicationType` | `0x0100` | `uint32` | `12` |
| `StatusFlags` | `0x006F` | `map8` | `0` |
| `OutOfService` | `0x0051` | `bool` | `0` |

`Resolution` is handled by a per-endpoint read/write callback because it is stored in a variable rather than at a fixed `dataPtr`.

### Reporting

- **Metering**: sent by the application with `zcl_SendReportCmd()`, because the 48-bit value exceeds the `bdb_Reporting` analog buffer. Minimum interval 10 s; a suppressed change is flushed by the 60 s tick; heartbeat every **5 minutes** so ZHA can recover totals after an HA restart.
- **Analog Input `PresentValue`**: default reporting min 10 s, max 3600 s, change 0.5 L.
- **Battery**: voltage/percentage every 6 hours; firmware default reporting min 1 h, max 12 h (ZHA may configure 1 h / 3 h).

### Battery report value fix

The current firmware fixes a multi-attribute reporting bug in the Z-Stack BDB
reporting code (`Components/stack/bdb/bdb_Reporting.c`, `bdb_RepReport()`).
Previously `bdb_RepFindAttrEntry()` returned a pointer to the single shared
4-byte buffer `gAttrDataValue`; `bdb_RepReport()` stored that pointer for every
attribute and serialized the report after the loop, so the last processed
attribute overwrote all earlier values. The battery report therefore carried
the voltage value (30) for both `0x0020` and `0x0021`; a direct read still
returned the correct 199, while Home Assistant stayed at 15.0 % from the cached
value.

The fix gives every attribute its own value buffer in `bdb_RepReport()`, fills
`attrList` compactly with a separate `reportCount` index, sets
`numAttr = reportCount`, checks both allocations and frees both buffers on all
paths. The `lastValueReported` delta logic is unchanged. After the fix the
Battery entity follows the real percentage (for example 98 % at about 2.98 V
instead of 15 %); the periodic report carries independent values, for example
`21 00 20 C4` (0x0021 = 196) and `20 00 20 1E` (0x0020 = 30).

The same build removes the temporary diagnostic journal: cluster `0x0FF0`
(65 attributes: 1 HEAD plus 64 record attributes `0x0100–0x013F`), the 180 s
diagnostic ADC session and the diagnostic counters. Only the production
battery measurement (200 ms settle + 4 × 4 ADC samples every 6 h) and normal
reporting remain. `WATER_REPORT_CFG_VERSION` stays 4, so the reporting
configuration stored in NV is preserved; bindings were not changed and NV was
preserved during flashing (the five bindings to the current coordinator
remain).

The SDK patch is stored in
[`patches/bdb_Reporting.c.patch`](patches/bdb_Reporting.c.patch) and applies to
`Components/stack/bdb/bdb_Reporting.c` in a clean Z-Stack 3.0.2 tree.

---

## Home Assistant / ZHA

The device pairs as `TexasInstruments TI0001` with endpoints 8 and 9.

### First interview / re-interview

After a firmware update that changes descriptors, ZHA must read the simple descriptor again:

1. Press **P0.1**, or power-cycle the device. Either action opens a **180-second fast-poll window** (one poll per second).
2. Within three minutes open the device in ZHA → ⋮ → **Reconfigure device**.
3. If the new cluster still does not appear, repeat the reset and reconfigure. There is no need to remove the device from ZHA: the network and counters are kept in NV.

Outside this window the device polls once per 60 s, which is normal for a battery end device. A first read to a sleeping device can time out; that is why the fast-poll window exists.

### Expected entities

- **`Summation delivered`** — one per endpoint (8 cold, 9 hot):
  - unit `L`, device class `volume`, state class `total_increasing`;
  - suggested display precision 3;
  - attributes include `device_type: Water Metering`, `status: NO_ALARMS`, `zcl_unit_of_measurement: 7`.
- **Battery** — percentage and voltage (EP8).
- No `Instantaneous Demand` entity.

The old Analog Input `PresentValue` sensors may still exist; they can be disabled in HA if they duplicate the volume reading.

### Unit display

The summation entity reports litres. HA can display it in cubic metres: open the entity settings and change the unit to `m³`; HA performs the conversion.

---

## Initial meter readings

Both totals can be set once from ZHA so HA matches the mechanical meter. Open the fast-poll window first (press **P0.1** or power-cycle), otherwise the sleepy device may not answer the write before the coordinator times out.

### Option A — Analog Input `PresentValue` (litres)

1. **Manage Zigbee device** → endpoint **8** (cold) or **9** (hot).
2. Cluster **AnalogInput (`0x000C`)**.
3. Attribute **`present_value` (`0x0055`)**.
4. Enter the value in **litres**: `m³ × 1000`.
5. **Write attribute**, then **Get value** to verify.

| Meter shows | Enter |
|---|---|
| `0.030 m³` | `30` |
| `12.345 m³` | `12345` |
| `123.456 m³` | `123456` |

### Option B — Metering `CurrentSummationDelivered` (millilitres)

1. **Manage Zigbee device** → endpoint **8** or **9**.
2. Cluster **SmartEnergyMetering (`0x0702`)**.
3. Attribute **`current_summ_delivered` (`0x0000`)**.
4. Enter the value in **millilitres**: `m³ × 1 000 000`.
5. Write and read back.

| Meter shows | Enter |
|---|---|
| `0.030 m³` | `30000` |
| `12.345 m³` | `12345000` |
| `123.456 m³` | `123456000` |

Both paths set the accumulated volume, recompute the other representation, persist to NV immediately and queue a Metering report. The pulse counter is not reset.

With `zha_toolkit`, open the P0.1 window first and run one `attr_write` per endpoint (cold = 8, hot = 9), for example through a script:

```yaml
sequence:
  - service: zha_toolkit.attr_write
    data:
      ieee: 00:12:4b:00:07:de:fe:e1
      endpoint: 8          # cold; use 9 for hot
      cluster: 0x000C
      attribute: 0x0055
      attr_type: 0x39      # single (litres)
      attr_val: 12345.0    # m³ × 1000
  - service: zha_toolkit.attr_write
    data:
      ieee: 00:12:4b:00:07:de:fe:e1
      endpoint: 9
      cluster: 0x000C
      attribute: 0x0055
      attr_type: 0x39
      attr_val: 678.0
mode: single
```

Alternatively use cluster `0x0702`, attribute `0x0000`, `attr_type: 0x25` (uint48) and the value in millilitres (`m³ × 1 000 000`).

Limits: the sum is stored as a little-endian `uint48` in millilitres (up to `281 474 976 710 655` mL = `281 474 976.710655` m³). The mechanical register format is 5+3 digits with a step of 0.01 m³ (10 L), so its maximum is `99 999.99` m³ (`99 999 990 000` mL). `PresentValue` is a float32 in litres: above 16 777 m³ it cannot represent every litre (about 8 L steps near 99 999.99 m³), so use Metering `CurrentSummationDelivered` for exact readings. Negative values, NaN and infinity are rejected.

> **Statistics note:** `total_increasing` interprets a large upward change as consumption. If long-term statistics matter, set the reading before statistics accumulate, or adjust/clear the entity statistics afterwards in **Developer tools → Statistics**.

---

## Building the firmware

Requirements:

- **IAR Embedded Workbench for 8051 8.3**;
- **Z-Stack 3.0.2** installed at `C:\Texas Instruments\Z-Stack 3.0.2`.

Command line:

```powershell
& "C:\Program Files (x86)\IAR Systems\Embedded Workbench 8.3\common\bin\IarBuild.exe" `
  "C:\Texas Instruments\Z-Stack 3.0.2\Projects\zstack\HomeAutomation\Water\CC2530DB\Water.ewp" `
  -build EndDeviceEB
```

Output:

```
CC2530DB\EndDeviceEB\Exe\Water.hex
```

The build should report `0 errors`. Two `Warning[410]` messages from `OSAL_Math.s51` are expected and harmless.

The prebuilt image in `firmware/Water.hex` is the application only. It ends well below `0x3C800`, the start of the NV area, and contains no network keys or per-device data.

---

## Flashing and preserving NV

`SmartRF Flash Programmer` (CLI: `SmartRFProgConsole.exe`) behaviour:

- `PV` — **Program (append) and verify**: writes only into erased (`0xFF`) areas, so it cannot update an existing image;
- `EPV` — **Erase, program and verify**: performs a mass erase, including NV pages 121–126 (network, keys, counters).

To update the firmware and keep the Zigbee network and meter totals:

1. **Back up NV.** Read pages 121–126 (application NV) and page 127 (secondary IEEE):

   ```powershell
   & $exe S "RP=121" "F=nv121.bin"
   # ... up to RP=127
   ```

2. **Build a combined HEX** from the application image and NV pages 121–126, placed at `0x3C800–0x3F7FF`. Page 127 is deliberately not included:

   ```powershell
   .\tools\make_combined_hex.ps1 `
     -AppHex  .\firmware\Water.hex `
     -NvDir   .\nv_backup `
     -OutHex  .\Water_with_nv.hex
   ```

3. **Flash the combined image in one command**, so the CPU is halted for the whole erase/program cycle and the running firmware cannot rewrite NV:

   ```powershell
   & $exe S "EPV" "F=Water_with_nv.hex"
   ```

4. Read pages 121–127 back and verify the PAN ID, channel, short address, bindings, IEEE address and water totals.

Do **not** restore NV with separate `EWP=121…` commands after flashing: the application is already running and may compact/rewrite the pages while the commands are being sent.

> **Never publish NV dumps or combined images.** They contain network keys, PAN ID, addresses and counters. Only `firmware/Water.hex` (application only) belongs in the repository.

NV layout used by Z-Stack on CC2530:

| Item | Value |
|---|---|
| NV pages | 121–126 (`0x3C800–0x3F7FF`) |
| Page 127 | secondary IEEE address |
| Water record A2 (v2) | `0x0413` |
| Water record B2 (v2) | `0x0414` |
| Legacy v1 records (read only) | `0x0410` (A1), `0x0411` (B1) |
| Report configuration version | `0x0412` |

---

## Firmware behaviour

### Pulse accounting

- One confirmed pulse adds `round(Resolution × 1000)` millilitres to the channel's `uint48` millilitre sum (`waterMeter_*Summation`) and increments the pulse counter.
- The `uint48` Metering summation is the primary stored value; `PresentValue` is derived from it as float32 litres.
- The sum saturates only at the 48-bit limit (`0xFF FF FF FF FF FF` mL = `281 474 976.710655` m³), far above the register maximum `99 999.99` m³.

### Contact filtering

A pulse is a **confirmed close-open cycle**, not just an edge:

1. A falling edge wakes the CPU; the pin interrupt is disabled for that channel.
2. The contact level is sampled every **2 ms** for up to **250 ms**. A pulse is accepted after **16 consecutive LOW samples** (≈32 ms). A HIGH sample restarts the 16-sample run, so early contact bounce does not reject the pulse; a contact that never becomes stable is rejected.
3. After a confirmed pulse the channel waits for the contact to open: **5 consecutive HIGH samples** at **10 ms** (≈50 ms).
4. While the contact stays closed, the polling interval backs off to **100 ms** after 2 s and **1000 ms** after 30 s. The first HIGH sample immediately restores 10 ms polling, so a stuck contact does not drain the battery but a normal opening is still confirmed in ~50 ms.
5. Re-arming the interrupt runs in a short critical section: clear the pin flag, verify HIGH, enable, re-check. If the contact has already closed again, the channel goes straight back to confirmation instead of losing the pulse.

Each channel has its own state, shift register and next-check timestamp. The 2 ms and 10 ms timers are shared, but are started only when needed and never restart an already active channel.

A contact that is **already closed at boot is not counted**. There was no observed falling edge and the same closure may already have been counted before a reset. The channel waits in the release state and is armed only after a confirmed opening. This trades at most one lost pulse per reset for the guarantee that reboots never increase the reading.

### NV persistence

- NV v2 records: IDs `0x0413` (A2) and `0x0414` (B2), magic `WATR`, version 2, record size 40 bytes, CRC16 over the first 38 bytes. Each record stores both `uint48` millilitre sums, pulse counters and `Resolution` values.
- Legacy v1 records: IDs `0x0410` (A1) and `0x0411` (B1), version 1, 34 bytes; read only for migration when no valid v2 record exists. They are not deleted and are ignored as soon as a valid v2 record exists.
- The newest valid v2 sequence number wins (serial-number comparison); invalid length/version/CRC records are ignored. When only v1 exists, its legacy selection rule is used, the totals are converted to `uint48` millilitres and a v2 record is written immediately.
- Save at most every 15 minutes, or after 30 pulses. Writes triggered by configuration or initial-reading changes are saved immediately.

### Sleep and polling

- `POWER_SAVING` is enabled; the CC2530 enters `PM2` between polls.
- Normal poll rate: 60 s.
- Fast poll rate: 1 s for 180 s after reset, during commissioning, or after pressing **P0.1** while already joined.
- Pressing **P0.1** when the device is already on a network does not start steering; it only opens the fast-poll window for a re-interview.

### Metering reports

- Sent to the Zigbee coordinator (`0x0000`, endpoint 1) as unsolicited reports.
- Minimum interval 10 s; pending changes are flushed by the 60 s tick.
- Heartbeat every 5 minutes even without consumption.

---

## Troubleshooting

**A read returns `null` / times out during interview**
The device is sleepy. Press **P0.1** or power-cycle, then run **Reconfigure device** within the 180 s window.

**An extra `Instantaneous Demand` entity appears**
`0x0400` was not read successfully during the interview. Re-interview in the fast-poll window; a successful read marks the attribute unsupported. An already-created entity can be deleted in HA.

**Write shows a green check but the value does not change**
ZHA’s check mark only means the request was sent. Make sure you are writing the correct attribute:
- `present_value` — litres;
- `current_summ_delivered` — millilitres.
Open the P0.1 window first. Read the attribute back to confirm.

**`Error code 0xE0000004: HC Error: stall PID` / “Not able to reset SmartRF04EB”**
The debugger’s USB channel is stuck. Unplug/replug the debugger, press RESET on the board, or power-cycle the whole setup. Software disable/enable of the device may not be enough.

**The device is not reachable after flashing**
Check that the combined image included pages 121–126 and that page 127 was not overwritten. Verify the short address, PAN ID and channel from the NV dump.

**Firmware update erased the network**
`EPV` always performs a mass erase. Use the combined-HEX procedure above to restore the network in the same operation.

**Battery entity stuck at 15 % while a direct read returns 199**
This was the shared `gAttrDataValue` bug in `bdb_RepReport()` described under
"Reporting". Update the firmware (with NV preserved); `zha_toolkit` raw reads
do not refresh the Zigpy cache. The `0x0FF0` diagnostic cluster may remain in
the ZHA cache until the next re-interview and is harmless.

---

## Limitations

- Summation is stored as a little-endian `uint48` in millilitres (NV v2), so it saturates only at `281 474 976.710655` m³; there is no artificial 4 000 m³ limit.
- `PresentValue` (Analog Input) is a float32 in litres: precision is about 0.01 L at domestic values and degrades to about 2–8 L above 16 777 m³ (about 8 L near 99 999.99 m³). Use Metering `CurrentSummationDelivered` for exact readings.
- No `InstantaneousDemand`, tiers, or flow rate: the hardware only provides pulses.
- No OTA firmware update; flashing is done over the debug interface.
- The device is a Zigbee end device and requires a parent router/coordinator; it does not form a network.

---

## Russian documentation

A detailed Russian guide is available in [`README_RU.md`](README_RU.md). It covers the same firmware but includes more narrative about the ZHA behaviour and the NV flashing workflow.

---

## Disclaimer

This project is provided as-is, without warranty. Flashing erases the CC2530 flash; always back up NV before updating a device that is already commissioned.
