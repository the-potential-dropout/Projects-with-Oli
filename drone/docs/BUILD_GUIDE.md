# Duct92 build guide

Allow about 1 hour of printing, 15 minutes of assembly and 20 minutes of setup.

**Tools you need:**
* a 3D printer with a 0.4 mm nozzle
* a #00 Phillips or 1.5 mm hex screwdriver (whichever fits your screws)
* a USB-C cable and a computer with [Betaflight Configurator](https://github.com/betaflight/betaflight-configurator/releases)
* only if your board has solder pads: a soldering iron

Drawings referenced below are in [`drawings/Duct92_drawings.pdf`](../drawings/Duct92_drawings.pdf).

## 1. Order the parts
Order everything in [BOM.csv](BOM.csv). Check two things:
* **Board revision:** the BetaFPV F4 1S 12A AIO has come in versions with JST1.25 motor plugs and versions with solder pads. The plug version means no soldering, so buy it if the listing shows it.
* **Radio cells:** the RadioMaster Pocket ships **without** its two 18650 cells. Order item 11 too.
* **Props:** get the **1.5 mm shaft** version of the Gemfan 1635-3. The 1102 motors have 1.5 mm shafts.

## 2. Print (D92-001, D92-002)
| Part | File | Orientation | Settings |
|---|---|---|---|
| Frame | `cad/export/Frame.stl` | as exported (flat base on bed) | PETG, 0.2 mm layers, 2 perimeters, 15 % gyroid infill, no supports, brim optional |
| Prop guard | `cad/export/Prop_Guard.stl` | **flip it so the grille is on the bed** | PETG, 0.2 mm layers, 2 perimeters, no supports |

After printing:
* Remove any stringing from inside the ducts.
* Test-fit the guard on the frame. It should press on with light thumb pressure and lift off without tools.
  * Too tight: reprint at 100.3 % in X/Y.
  * Too loose: reprint at 99.7 % in X/Y.

## 3. Motors (D92-000, D92-004)
Viewed from the top, with the front (+Y) facing away from you:

| Motor | Position | Prop spin (props-out) |
|---|---|---|
| M1 | rear-right | CCW |
| M2 | front-right | CW |
| M3 | rear-left | CW |
| M4 | front-left | CCW |

1. Place each motor on its pad. The leads should come out toward the wide spoke that points at the frame centre.
2. Fasten each motor with the 3 M1.4×3 screws that came with the motors. They go in from underneath. Snug only: the motor threads are short.
3. Press each lead down between the two spoke rails and pass it through the notch in the duct wall.

## 4. Flight controller
1. Set the board on the 4 bosses with the USB port facing a side (left or right) so it stays reachable. The arrow on the board must point **forward** (+Y, toward the closed end of the battery channel).
2. Fasten it with 4 M1.4×5 self-tapping screws. Stop as soon as they're snug.
3. Connect the motors:
   * **Plug version:** plug M1–M4 into the matching sockets.
   * **Pad version:** cut off the plugs, strip 1.5 mm, tin, and solder each motor's 3 wires to its pads in any order (drawing D92-004, note 4).
4. Route the BT2.0 power pigtail backward under the battery channel and out the back of the frame.

## 5. Install Betaflight settings (props OFF)
1. Connect USB and open Betaflight Configurator.
   * If it asks for a firmware update, flash the target named on BetaFPV's product page for your board revision.
2. In the CLI, type `diff all` and save the output as a backup.
3. Paste in [`software/betaflight/duct92_cli.txt`](../software/betaflight/duct92_cli.txt) and type `save`.

## 6. Radio, binding and checks (props OFF)
1. Set up the radio as described in [`software/edgetx/RADIO_SETUP.md`](../software/edgetx/RADIO_SETUP.md), then bind the receiver.
2. **Receiver tab:** each stick moves the right bar. Roll right gives a higher value, pitch up (stick forward) gives a higher value, and throttle runs from about 1000 to 2000. Each switch moves AUX1 to AUX4.
3. **Modes tab:** toggle each switch and watch its mode light up: ARM, ANGLE, HORIZON, TURTLE, BEEPER.
4. **Motors tab** (battery connected, *props off*):
   1. Tick the safety box.
   2. Spin each motor slowly on its own.
   3. Confirm the motor position matches the M1–M4 table and the spin direction matches the table.
   4. If a direction is wrong, click *Motor direction* (Bluejay) and reverse that motor. Don't swap wires.
5. **Setup tab:** tilt the drone and check the 3D model follows. If it doesn't, set the board alignment in Configuration.

## 7. Props, guard, battery
1. Press the props on. The leading edge must face the spin direction: CW props go on M2 and M3, CCW props on M1 and M4.
2. Press on the guard.
3. Slide the battery in from the back until it reaches the front stop and clicks under the lips.
4. Connect the BT2.0 plug behind the frame.

## 8. First flight (indoors, an open space at least 3 × 3 m)
1. Check: radio on first, then the battery. Throttle down, SB set to ANGLE, the radio timer is reset.
2. Arm with SA. Raise the throttle slowly until it lifts off (around 45 %), then hover at about 50 cm.
3. If the drone instantly flips or yaws hard, disarm immediately. Then recheck motor order, motor directions and prop placement (section 6.4 and section 7).
4. Land when the radio calls out about 3.35 V or the 2:30 timer finishes. Unplug the battery right away.
5. After a crash: flip SC (turtle), arm, and push the stick toward the side to roll over. Then disarm, flip SC back, and re-arm.

## 9. Maintenance
* Swap any prop with a chipped tip. The 1.5 mm tip clearance only holds if the props are true.
* Check the motor screws every 10 packs.
* Store batteries at about 3.8 V (the charger's storage setting, if it has one) and away from heat.
