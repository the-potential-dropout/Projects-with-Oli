# Radio setup — RadioMaster Pocket (ELRS) on EdgeTX

The Pocket's internal ExpressLRS module talks directly to the receiver built into the flight controller. Nothing has to be wired.

## 1. One-time radio preparation
1. Insert **two 18650 Li-ion cells** (sold separately, BOM item 11), matching the + marks in the battery bay. Then charge the radio over USB-C and update it to the latest EdgeTX and ELRS versions using the RadioMaster/ExpressLRS instructions.
2. Pick a **binding phrase**, for example a random word pair that only you use. Enter it in the ExpressLRS Configurator when you flash or update the TX module. You'll use the same phrase on the receiver (section 3).

## 2. Create the model "DUCT92"
`MDL` → new model → name `DUCT92`, then:

| Setting | Value |
|---|---|
| Internal RF | **CRSF** (ExpressLRS) |
| Packet rate (ELRS Lua → Packet Rate) | 250 Hz (plenty for indoor flight) |
| TX power | 25 mW (indoor) with Dynamic power on |
| Channel order | AETR (Betaflight default) |
| Trims | disabled (Betaflight levels the drone itself) |

### Mixer (CH1–CH4 are the sticks, CH5–CH8 are switches)
| Channel | Source | Purpose |
|---|---|---|
| CH1 | Ail | Roll |
| CH2 | Ele | Pitch |
| CH3 | Thr | Throttle |
| CH4 | Rud | Yaw |
| CH5 | **SA** (2-position) | ARM |
| CH6 | **SB** (3-position) | Flight mode: up = ANGLE, mid = HORIZON, down = ACRO |
| CH7 | **SC** | TURTLE (flip over after a crash) |
| CH8 | **SD** | BEEPER (find the drone) |

If your Pocket's switch layout differs, use any switches. Just keep the channel numbers. The Betaflight `aux` lines in [`../betaflight/duct92_cli.txt`](../betaflight/duct92_cli.txt) rely on them.

> Flip SB the other way if "up" gives HORIZON. The Receiver tab in Betaflight shows which way each channel moves.

### Outputs
Every channel has to read 1000 µs at one end of its travel and 2000 µs at the other in Betaflight's Receiver tab. The EdgeTX defaults already do this for CRSF.

### Safety
- **Throttle cut**: Special Function `SF1: SA-down → Override CH3 = -100`. This holds the throttle at idle while disarmed.
- **Timer 1**: start when THR is above -95 %, count down from **2:30**, and beep each minute plus the last 10 s. About 3 minutes is the most a 300 mAh pack gives (see `docs/BUDGET.md`).
- **Telemetry alarm**: Telemetry → discover sensors, then Logical Switch `L1: RxBt < 3.35`, then Special Function `L1 → Play Value RxBt` every 10 s.

## 3. Bind the receiver
Option A, **binding phrase (recommended)**: in Betaflight CLI type `get expresslrs`. On boards with the SPI ELRS receiver, set the UID from your phrase with the Receiver tab's *Binding phrase* field (Betaflight 4.4+), then `save`.

Option B, **bind mode**: power the drone, hold the FC's BIND button or type `bind_rx` in the CLI, then on the radio run ELRS Lua → `[Bind]`.

To confirm: the Betaflight Receiver tab bars should move with the sticks, and the radio should show RSSI (`1RSS`) and link quality (`RQly`).

## 4. Optional on-radio telemetry screen
Copy [`duct92.lua`](duct92.lua) to `SCRIPTS/TELEMETRY/` on the radio's SD card. Then go to model → Telemetry → Screen 1 → *Script* → `duct92`. It shows battery voltage, link quality and an estimate of how much flight time is left.
