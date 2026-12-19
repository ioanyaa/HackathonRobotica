# HackathonRobotics - Maze Solving
# NXP Cup Maze Solver & Line Follower — Hardware Documentation

Technical documentation covering the **hardware architecture, completed assembly, and sensor wiring** of the autonomous **Maze Solver & Line Follower** robot built on the **NXP FRDM-MCXN947** development board and the **NXPCUP-Shield-FRDM-MCXN947**, upgraded with a **Pololu QTR-8A (`IRS02A` / `0J3761`)** infrared sensor array.

---

## Table of Contents

1. [Overview](#1-overview)
2. [Hardware Specifications & Bill of Materials (BOM)](#2-hardware-specifications--bill-of-materials-bom)
3. [Power & Signal Architecture](#3-power--signal-architecture)
4. [PCB Shield Assembly](#4-pcb-shield-assembly)
5. [Mechanical Assembly](#5-mechanical-assembly)
6. [Pololu QTR-8A Sensor Integration (`J8`)](#6-pololu-qtr-8a-sensor-integration-j8)
7. [Hardware Verification & Calibration](#7-hardware-verification--calibration)
8. [References](#8-references)

---

## 1. Overview

- **Platform:** NXP `FRDM-MCXN947` (ARM Cortex-M33 @ 150 MHz, 2 MB Flash, 512 KB RAM)
- **Expansion Board:** `NXPCUP-Shield-FRDM-MCXN947` (through-hole PCB shield)
- **Sensing:** 8-channel analog IR reflectance array (`Pololu QTR-8A`), converted to digital `3.3V` GPIO signals via onboard `LM339` comparators
- **Actuation:** Differential-drive rear wheels powered by two `25GA-370` DC geared motors controlled through dual `DRV8833` H-bridge drivers
- **Power:** 2S `7.4V` `2200mAh` LiPo battery with regulated `5.0V` logic rail (`MP1584EN`)
- **Status:** Hardware fully assembled and electrically verified

---

## 2. Hardware Specifications & Bill of Materials (BOM)

| Component | Qty | Role / Technical Details |
| :--- | :---: | :--- |
| **NXP FRDM-MCXN947** | 1 | Main microcontroller board (ARM Cortex-M33 @ 150 MHz, onboard `MCU-LINK` USB-C debug probe on `J17`) |
| **NXPCUP-Shield-FRDM-MCXN947** | 1 | Custom THT shield hosting motor drivers, comparators, power regulation, and sensor headers |
| **Pololu QTR-8A (`IRS02A` / `0J3761`)** | 1 | 8-channel analog IR reflectance sensor array (9.525 mm pitch; replaces the default `HY-S301` module) |
| **`LM339` Quad Comparators** (+ 14-pin sockets) | 4 | Convert analog sensor outputs into digital `0`/`1` signals for the MCU (`U4–U7`) |
| **`10 kΩ` Trimmer Potentiometers (`RV1`, `RV2`)** | 1–2 | Set the comparator reference voltage for black/white thresholding (`RV1` serves connector `J8`) |
| **`DRV8833` Motor Driver Modules (`U2`, `U3`)** | 2 | Dual H-bridge drivers providing PWM speed and direction control for the DC motors |
| **`25GA-370` DC Geared Motors** (6–12V) | 2 | Rear-wheel differential-drive actuators (no encoders) |
| **HEX Adapters + 65 mm Wheels** | 2 | Mechanical coupling onto D-shaft motor axles |
| **Ball Caster** (1/2" metal ball) | 1 | Front omnidirectional third support point |
| **`MP1584EN` DC-DC Converter (`U1`)** | 1 | Buck regulator stepping battery voltage down from `7.4V` to `5.0V` |
| **`1N5822` Schottky Diode (`D1`)** | 1 | Protection diode on the `+5V` rail feeding the FRDM board |
| **2S LiPo Battery `7.4V` `2200mAh`** | 1 | Main power source connected via `XT60` (`J10`) |
| **`10 kΩ` Resistors (`R1–R20`)** | 20 | Pull-up resistors for comparator outputs and DIP switch configuration |
| **`100 nF` Ceramic Capacitors (`C1–C6`)** | 6 | Power-rail decoupling and filtering |
| **Power Switch (`S1`) & 4-Pos. DIP Switch (`SW1`)** | 1 + 1 | Main power toggle (`S1`) and hardware configuration (`SW1`) |
| **3D-Printed Chassis & M3 Hardware** | 1 set | `M3 × 20 mm` standoffs (FRDM board) and `M3 × 10 mm` standoffs (sensor bar) |
| **Female-to-Female Dupont Jumper Wires** | 10 | Custom wire harness connecting the `Pololu QTR-8A` array to shield connector `J8` |

---

## 3. Power & Signal Architecture

```text
  2S LiPo Battery (7.4V, XT60 / J10)
                │
           [ Switch S1 ]
                │
                ├──► +BATT (7.4V) ──► DRV8833 (U2, U3) ──► DC Motors (J11, J12)
                │
                └──► MP1584EN (U1, regulated to 5.0V)
                           │
                           ├──► 1N5822 Diode (D1) ──► FRDM-MCXN947 (5V_Board)
                           ├──► LM339 Comparators (U4–U7)
                           └──► Pololu QTR-8A Supply (J8 Pin 10)

  Pololu QTR-8A (analog 0..5V) ──► J8 (Pins 2..9) ──► LM339 (RV1 threshold) ──► S10..S17 (3.3V GPIO, MCU)
```

The firmware reads channels **`S10–S17`**, which are routed through connector **`J8`** and use **`RV1`** as their shared comparator threshold reference.

---

## 4. PCB Shield Assembly

All components on the `NXPCUP-Shield-FRDM-MCXN947` are through-hole (THT) or pre-assembled modules. The shield assembly was completed in the following sequence:

1. **Passives & protection:** `10 kΩ` resistors (`R1–R20`), `100 nF` ceramic capacitors (`C1–C6`), and the `1N5822` Schottky diode (`D1`) soldered flush to the PCB.
2. **IC sockets:** Four 14-pin DIP sockets (`U4–U7`) soldered with their notches aligned to the silkscreen.
3. **Board & peripheral headers:** FRDM stacking headers (`J1`, `J2`, `J4` on Rev B, `J5`, `J6`), 2×5 JTAG-style connectors (`J7`, `J8`, `J9`, plus `J3` on Rev B), and auxiliary pin headers.
4. **Power & motor connectors:** `XT60` battery connector (`J10`) and outward-facing 2-pin screw terminals (`J11`, `J12`).
5. **Controls & trimmers:** Threshold potentiometers (`RV1`, `RV2`), main power switch (`S1`), and 4-position DIP switch (`SW1`, with **position 3 set to ON** as required by the shield schematic).
6. **Modules & ICs:** `MP1584EN` buck converter (`U1`) installed and trimmed to `5.0V` output prior to populating the four `LM339` comparator ICs into sockets `U4–U7`; dual `DRV8833` motor driver modules (`U2`, `U3`) soldered in place.

Electrical checks passed prior to stacking the shield onto the `FRDM-MCXN947`: visual inspection of all joints, continuity/resistance checks confirming no shorts on `XT60` or `5V–GND` (`> 1 kΩ`), forward/reverse verification of `D1`, and `5.0V` regulation check on `U1`.

![PCB Shield Close-Up](photos/pcb%20closeup.jpeg)

---

## 5. Mechanical Assembly

- **Drive train:** Two `25GA-370` DC motors mounted symmetrically and parallel on the 3D-printed chassis using M3 screws.
- **Wheels & adapters:** 65 mm wheels mounted via HEX adapters tightened onto the flat face of each D-shaft motor axle, spinning freely with no chassis clearance issues.
- **Front support:** 1/2" metal ball caster mounted centrally at the front to keep the chassis level.
- **Battery placement:** 2S LiPo battery centered on the chassis for balanced weight distribution and secured with zip ties; the 3-pin balance lead remains unconnected and stowed.
- **Electronics stack:** `FRDM-MCXN947` mounted on four `M3 × 20 mm` standoffs with the assembled `NXPCUP-Shield` seated firmly on its headers.
- **Sensor bar:** `Pololu QTR-8A` mounted at the front on two `M3 × 10 mm` standoffs, parallel to the track surface at the optimal **3–5 mm** sensing height.
- **Motor wiring:** Left and right motor leads terminated into screw blocks `J11` and `J12`, routed clear of the wheels. Motor polarity and left/right mapping can be adjusted in firmware (`SWAP_MOTORS`, `INVERT_LEFT`, `INVERT_RIGHT`).

| Assembled Robot | Top View |
| :---: | :---: |
| ![Assembled Robot](photos/montaj1.jpeg) | ![Top View](photos/montajdesus.jpeg) |

---

## 6. Pololu QTR-8A Sensor Integration (`J8`)

The robot uses the analog **Pololu QTR-8A (`IRS02A` / `0J3761`)** array (identifiable by the eight black `473` voltage-divider resistors on the sensor face) rather than the default `HY-S301` module. Because the two boards use different pinouts, the array is wired to shield connector **`J8`** using 10 individual female-to-female Dupont wires instead of a straight ribbon cable:

- **Default `HY-S301` order:** `[GND] [IR] [D1..D8] [VCC]` (power rails at opposite ends).
- **Pololu `QTR-8A` order:** `[8..1] [LEDON] [VCC] [GND]` (control and power rails grouped at one end).
- **`LEDON` (IR emitter control):** Left unconnected; an onboard pull-up keeps all IR LEDs continuously enabled.
- **`3.3V BYPASS` pads:** Left open because the array is supplied with `5.0V` from the shield.

### Pololu QTR-8A Pinout (11×1 header, viewed from the back)

```text
  [8]   [7]   [6]    [5]     [4]    [3]   [2]  [1]  [LEDON] [VCC] [GND■]
 Brown  Red  Orange Yellow  Green  Blue  Violet Grey  (NC)  White  Black
```
*(The six square pads on the secondary row are internally tied to `GND`.)*

### Shield Connector `J8` (`Conn_02x05`, top view)

Board oriented with components facing up, yellow `XT60` on the left, blue trimmer `RV1` immediately to the left of `J8`, and the `J8` keying notch facing down toward the bottom edge of the PCB:

```text
                 (toward U6 / U7 comparators — TOP row)
        ┌──────────────────────────────────────────────────────┐
        │   GREY      BLUE     YELLOW     RED      WHITE (+5V) │
(RV1) ← │  (S10)     (S12)     (S14)     (S16)      (Pin 10)   │ → (J7)
        │                                                      │
        │  BLACK     VIOLET    GREEN    ORANGE       BROWN     │
        │  (GND)     (S11)     (S13)     (S15)       (S17)     │
        └────────────────────  [notch]  ───────────────────────┘
                      (bottom edge of the PCB)
```

### Wiring Harness Table (QTR-8A → Shield `J8`)

| Pololu QTR-8A Pin | Wire Color | Shield `J8` Pin | Shield Net / Firmware Channel |
| :---: | :---: | :---: | :--- |
| **`GND`** (far-right square pad) | Black | **Pin 1** (bottom-left) | `GND` |
| **`VCC`** (second from right) | White | **Pin 10** (top-right) | `5V_Board` (`+5V`) |
| **`LEDON`** (next to sensor `1`) | — | Unconnected | IR emitters ON (internal pull-up) |
| **`1`** | Grey | **Pin 2** | `I10` → `raw_S10()` |
| **`2`** | Violet | **Pin 3** | `I11` → `raw_S11()` |
| **`3`** | Blue | **Pin 4** | `I12` → `raw_S12()` |
| **`4`** | Green | **Pin 5** | `I13` → `raw_S13()` |
| **`5`** | Yellow | **Pin 6** | `I14` → `raw_S14()` |
| **`6`** | Orange | **Pin 7** | `I15` → `raw_S15()` |
| **`7`** | Red | **Pin 8** | `I16` → `raw_S16()` |
| **`8`** | Brown | **Pin 9** | `I17` → `raw_S17()` |

*(Left/right sensor orientation in software is adjustable via `REVERSE_SENSORS` without rewiring.)*

---

## 7. Hardware Verification & Calibration

- **Power rails:** Battery connected via `J10` (`S1` ON) supplies `~7.4–8.4V` to `+BATT`, `5.0V ± 0.25V` on the regulated rail, and `3.3V ± 0.15V` on the `FRDM-MCXN947` logic rail.
- **Driver status:** Red power indicator LEDs on both `DRV8833` modules (`U2`, `U3`) illuminate on power-up with no abnormal heating.
- **IR array check:** All eight IR emitter pairs on the `Pololu QTR-8A` are confirmed active (visible via phone camera).
- **Threshold calibration:** With the sensor bar positioned at 3–5 mm over the track surface and USB-C connected to `J17` (`MCU-LINK`, `115200` baud), potentiometer **`RV1`** is tuned so the serial readout returns `00000000` over white background and `1` only for sensors directly over the black line.

---

## 8. References

- [NXP Cup Line Follower Documentation (GitFront)](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)
- [NXP FRDM-MCXN947 Product Page](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXN947)
- [Pololu QTR-8A and QTR-8RC User's Guide](https://www.pololu.com/docs/0J12/all)
- [Texas Instruments DRV8833 Datasheet](https://www.ti.com/product/DRV8833)
- [Texas Instruments LM339 Datasheet](https://www.ti.com/product/LM339)
