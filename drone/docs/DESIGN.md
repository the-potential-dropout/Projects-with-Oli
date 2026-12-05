# Duct92: design report

A small quadcopter that is safe to fly inside a room, piloted with a handheld radio. Every propeller sits in a duct with a finger guard on top. The airframe is one 3D-printed part, and the electronics are standard parts bought online.

![Assembly](../cad/views/assembly_iso.png)

## 1. Requirements

| # | Requirement | How it is met |
|---|---|---|
| R1 | Safe to fly indoors around people and furniture | 40 mm props in ducts (1.5 mm tip clearance) with a top grille. About 49 g total. Self-levelling ANGLE mode by default. Output capped at 85 %. Failsafe cuts the motors. |
| R2 | Remote controlled by the user with a handheld controller | ExpressLRS 2.4 GHz link from a RadioMaster Pocket to the receiver built into the flight controller |
| R3 | Off-the-shelf electronics, bought online | 6 purchased line items, all common FPV parts (see [BOM.csv](BOM.csv)) |
| R4 | Standard hardware | M1.4 screws only (12 come with the motors). No nuts, standoffs, straps or glue. |
| R5 | Fewest possible parts | 2 printed parts (frame, optional guard), 1 electronics board, 4 motors, 4 props, 16 screws, 1 battery |
| R6 | 3D-printable airframe | PETG, 0.4 mm nozzle, **no supports, no bridges**, both parts print flat-side down |
| R7 | Designed for manufacture and assembly (DFM/DFA) | See section 4 |
| R8 | Low cost | $102 drone, $222 complete kit with radio, charger and 8 batteries (section 6) |

## 2. Architecture

```
 RadioMaster Pocket ──2.4 GHz ELRS──▶ ┌──────────────────────────────┐
  (sticks + 4 switches)               │ BetaFPV F4 1S 12A AIO        │
                                      │  ├ ELRS receiver (SPI)       │
 BT2.0 1S 300 mAh ──BT2.0 plug──────▶ │  ├ F4 flight controller      │──▶ M1..M4  1102 21000KV
                                      │  └ 4-in-1 12 A ESC (Bluejay) │      Gemfan 1635-3 40 mm
                                      └──────────────────────────────┘
```

* **Flight software: Betaflight 4.5.** It runs on the AIO board and does the stabilization and the motor mixing. Self-levelling, failsafe, turtle mode and low-battery alarms come with it. Writing a custom flight stack would add cost and risk without making indoor flight any better. The project's own software is the configuration and the tools: [`software/`](../software).
* **ESC firmware:** Bluejay with bidirectional DShot. This gives RPM filtering and the `dyn_idle` setting for smooth flight at low throttle.
* **Radio firmware:** EdgeTX + ExpressLRS, plus a custom telemetry screen ([`duct92.lua`](../software/edgetx/duct92.lua)).

## 3. Key design decisions

| Decision | Alternatives considered | Why |
|---|---|---|
| **AIO board (FC + ESC + RX on one PCB)** | Separate FC, ESC and receiver; custom PCB | One part, one mounting pattern, no wiring between boards, $45. A custom PCB would cost more and need PCB assembly. |
| **1102 21000KV motors** (first choice was 0802) | 0802SE 19500KV | The 0802 is rated for about 22 g peak thrust, which gives T/W under 2 at this weight. The 1102 is rated for 40.6 g on this exact prop, giving T/W 3.3. |
| **12 A AIO** (first choice was 5 A) | F4 1S 5A AIO | The 1102 can draw up to 9.2 A per motor. The 5 A ESC would be overloaded. |
| **92 mm wheelbase** (first choice was 75 mm) | 75 mm whoop size | The 11.8 mm battery has to slide between the ducts in a channel built into the frame, so no strap is needed. That needs about 18 mm between ducts. The 32×32 mm board needs room too. |
| **Battery in an integrated channel with snap lips** | Rubber strap, separate printed canopy | Removes 1–2 parts. The battery slides in from the back, sits over the board and cannot reach the props. |
| **Separate snap-on guard** | Guard printed as part of the frame | A grille printed on top of the ducts would need 43 mm bridges or supports. Printed flat on its own it needs neither, and it can be left off. |
| **Props-out rotation** | Props-in | Standard for whoops. Pushes debris away from the frame and gives better yaw authority. |
| **Bought props** | Printing our own (the parametric prop from the first part of this session) | Moulded props are balanced and much stronger, and cost about $0.70 each. The printed model is kept for clearance checks only. |

## 4. Design for manufacture and assembly

**Printing**
* Each printed part prints in one go, flat face on the bed, with no supports. The battery-channel snap lips overhang 0.6 mm, which prints fine without support. The guard prints grille-down, so its first layer is the grille.
* Walls are 0.8 mm, two perimeters with a 0.4 mm nozzle, so the slicer doesn't need extra gap fill. The base is 1.0 mm (5 layers) and the motor pads are 1.6 mm, so an M1.4×3 screw gets 1.4 mm of thread into the motor.
* Holes are printed undersize: Ø1.1 pilots for self-tapping screws and Ø1.6 clearance holes for the motors. A drill bit cleans them up if needed.
* Every dimension comes from one parameter block in [`cad/build_drone.py`](../cad/build_drone.py). The CAD, STLs and drawings all regenerate from it.

**Assembly** (about 15 minutes, one screwdriver)
* Each step installs a single part, and everything assembles from the top:
  1. Motors: 3 screws each, leads laid between the spoke rails.
  2. Board: 4 screws.
  3. Plug in the 4 motor leads.
  4. Press on the props.
  5. Press on the guard.
  6. Slide in the battery.
* Parts that only fit one way: the battery only goes in from the back (there's a front stop), and the board's wire spoke always points at the frame centre.
* No soldering if you buy the board revision with motor plugs. Otherwise there are 12 solder joints, all on the board edge (drawing D92-004).
* Motor wire phase order doesn't matter, because spin direction is set in software.

**Counts:** 2 printed parts, 6 purchased line items, 16 screws, no adhesives.

## 5. Engineering budgets

These are calculated by [`software/tools/budget.py`](../software/tools/budget.py). Each input lists its source or is marked as an assumption. The full tables are in [BUDGET.md](BUDGET.md).

| Quantity | Value |
|---|---|
| All-up weight | **48.8 g** (45.2 g without guard) |
| Static thrust | 162 g, so T/W **3.3:1** (2.6:1 with the 85 % output cap) |
| Hover throttle | about 45 % |
| Hover current | about 4.4 A (15C from a 30C pack) |
| Flight time | **about 3 minutes** on a 300 mAh pack |
| Prop tip clearance to duct | 1.5 mm radial |
| Prop to guard clearance | 1.4 mm (prop hub top at Z = 16.6, grille at Z = 18.0) |
| Motor-lead slack | 10 mm (37 mm lead, 26.9 mm routed, measured in CAD) |
| CAD interference check | **none** (Fusion `analyzeInterference`, all components) |

## 6. Cost

| | USD |
|---|---|
| Drone: board, motors, props, screws, filament | **$102** |
| Plus 8 batteries, charger, radio and the radio's 18650 cells | **$235** total |

Prices are list prices from 2026-12-05, and sales often bring the total down by $20 or more. Lower-cost options:
* BetaFPV LiteRadio instead of the Pocket.
* Leave out the guard.
* Buy 4 batteries instead of 8.

### 6.1 Batteries: everything is rechargeable
Nothing in this build is disposable.

| Battery | Chemistry | Charged by | Notes |
|---|---|---|---|
| Drone: BT2.0 300 mAh 1S (item 8) | LiPo/LiHV, 4.35 V full | BetaFPV 6-port charger (item 9) | About 3 min per flight. Roughly 100–300 cycles. |
| Radio: 2 × 18650 3200 mAh (item 11) | Li-ion, 3.7 V | the Pocket's own USB-C port | **Not included with the Pocket; must be ordered.** Many hours of flying per charge. |

**Scenarios**

| Scenario | What you buy | Kit total | Flying per session |
|---|---|---|---|
| A. Reference (this BOM) | 8 drone packs, charger, Pocket and 18650 cells | **$235** | about 25 min back-to-back |
| B. Fewer packs | 4 drone packs, otherwise the same | about $220 | about 12 min, then a 30–45 min recharge |
| C. Radio already owned | Any ELRS 2.4 GHz radio with its own cells. Skip items 10 and 11. | about $152 | same as A |

### 6.2 What the 18650 cells change in the design and the plan
* **Drone design: no change.** The cells live only in the radio. Frame, wiring, mass, thrust and flight time are unaffected, so no CAD or drawing changes are needed.
* **Purchasing:**
  * Add item 11 to the order (+$12–17).
  * Lithium cells and LiPo packs often ship ground-only. GetFPV, for example, no longer air-ships LiPos. Order early and allow extra delivery time.
* **Setup, an added step before radio setup** (see [RADIO_SETUP.md](../software/edgetx/RADIO_SETUP.md) §1):
  1. Insert both cells, matching the + marks in the battery bay.
  2. Charge them in the radio over USB-C until the charge LED shows full.
  3. Then update the firmware.
* **Safety:**
  * Use matched, branded cells. Both cells must be the same model and charge level.
  * Keep cells with damaged wraps out of the radio.
  * Store the radio and drone packs away from heat.
* **If you ever change the *drone* battery (e.g. a larger pack):**
  1. Measure the new pack.
  2. Update `BAT_L`, `BAT_W` and `BAT_H` in `cad/build_drone.py`.
  3. Re-run the three Fusion scripts, so the battery channel, interference check, STLs and renders all regenerate.
  4. Then run `make_drawings.py`.
  5. Update the pack mass and capacity in `software/tools/budget.py`.
  6. Reprint the frame.
  7. Recheck the power budget: hover current must stay well under the pack's C-rating, and the center of gravity must stay at the frame center.

## 7. Safety

* **Ducts and grille:** the largest gap is about 6–7 mm, smaller than a fingertip, and props can't reach walls or curtains.
* **Low energy:** about 49 g and 40 mm props.
* **Output cap:** `motor_output_limit = 85`, plus gentle rates (70°/s at centre stick, 400°/s maximum) and a 40° angle limit.
* **Failsafe = DROP after 0.5 s:** the motors stop if the radio link is lost. The drone is light and ducted, so a drop indoors is the safe outcome.
* **Arming:** arms only on switch SA. Throttle cut on the radio. Betaflight's arming checks stop it arming with the throttle up.
* **Battery:** low-voltage warning at 3.3 V per cell, on both the drone's buzzer and the radio. Charge with the BetaFPV 1S charger on a non-flammable surface, and never leave the battery plugged in while stored.
* **Turtle mode (SC):** flips the drone back over after a crash so you don't have to walk over to it.

## 8. Verification status

| Check | Status |
|---|---|
| CAD rebuilds from script, all 178 timeline features healthy | ✅ done in Fusion |
| No interference between any components | ✅ checked in CAD |
| Wire lengths fit the supplied leads | ✅ checked in CAD |
| Mass, thrust and cost budgets | ✅ calculated (assumptions marked) |
| Print test: guard press-fit tolerance | ⏳ needs a test print. Adjust `COLLAR_IR` if needed. |
| Weigh the real parts and update `budget.py` | ⏳ after purchase |
| Bench test with props off: motor order and direction (Betaflight Motors tab) | ⏳ |
| Hover test, then tune if needed (stock PIDs are fine for whoops) | ⏳ |

## Sources (part data, 2026-12-05)
* [BetaFPV F4 1S 12A AIO](https://betafpv.com/products/f4-1s-12a-flight-controller-v2-0): 26×26 mm mounting, about 4.74 g, $44.99
* [BetaFPV 1102 motors (2026)](https://betafpv.com/products/1102-brushless-motors-2026): 3×M1.4 on Ø6.6, 1.5 mm shaft, 9.2 A max, JST1.25, 2.85 g, $39.99/4
* [BetaFPV 1102 motors (earlier listing)](https://betafpv.com/products/1102-13500kv-brushless-motors): 40.6 / 46.3 g thrust with GF-1635-3B
* [Gemfan 1635-3 40 mm props](https://www.getfpv.com/gemfan-1635-3-40mm-3-blade-whoop-propeller-1mm-shaft-set-of-8.html)
* [BetaFPV BT2.0 300 mAh 1S](https://betafpv.com/products/bt2-0-300mah-1s-30c-battery-8pcs): 67.3×11.8×6.1 mm, 8.28 g
* [BetaFPV 6-port 1S charger](https://betafpv.com/products/bt2-0-ph2-0-1s-lipo-charger-adapter)
* [RadioMaster Pocket ELRS](https://www.racedayquads.com/products/radiomaster-pocket-edgetx-rc-transmitter-choose-version)
* [0802SE thrust comparison](https://rcdrone.top/blogs/articles/best-0802-brushless-motors-for-1s-fpv-whoops-2025-buyers-guide): about 22 g peak (why the 0802 was rejected)
