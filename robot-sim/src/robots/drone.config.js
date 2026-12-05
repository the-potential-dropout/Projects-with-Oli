// Duct92 indoor drone: numbers taken from the real design in ../../drone
// (cad/build_drone.py, software/tools/budget.py, software/betaflight/duct92_cli.txt).
// SI units: metres, kilograms, newtons, seconds.
const G = 9.81;

export const DRONE = {
  name: 'Duct92',
  massKg: 0.0488, // all-up weight with guard + 300 mAh pack (budget.py)
  hitRadius: 0.06,
  bodyRadius: 0.056, // collision sphere around the frame centre
  centerY: 0.009, // collision/hit centre above the frame's underside
  motorOffset: 0.0325, // motor centres at (±32.5, ±32.5) mm
  duct: { ir: 0.0215, or: 0.0223, h: 0.018 },
  prop: { r: 0.02, y: 0.0144 }, // prop disc height above the frame underside
  guardY: 0.018,
  // thrust: 4 x 40.6 g (BetaFPV 1102 on Gemfan 1635-3), capped by motor_output_limit = 85
  thrustMaxN: 4 * 0.0406 * G * Math.pow(0.85, 1.5),
  dragNs: 0.12, // linear drag, N per m/s (gives about 3 m/s top speed at 40° tilt)
  attitudeTau: 0.06, // s, how fast the self-levelling follows the sticks
  // Betaflight settings from duct92_cli.txt
  angleLimitDeg: 40,
  horizonLimitDeg: 60,
  rates: { centerDeg: 70, maxDeg: 400, yawCenterDeg: 70, yawMaxDeg: 300, expo: 0.3 },
  idleThrottle: 0.05,
  // battery: BT2.0 300 mAh 1S LiHV; endurance tuned to the budget (about 3.2 min hover)
  battery: { capacityAh: 0.3, vFull: 4.35, vNominal: 3.8, vWarn: 3.3, vCutoff: 3.1, rInt: 0.06 },
  hoverPowerW: 0.0488 * 1000 / 3.0 + 0.6, // budget.py: AUW / (3 g/W) + FC/RX
  // play area: the arena is a 6 x 6 m room with a 2.4 m ceiling
  ceiling: 2.4,
  crashSpeed: 2.6, // m/s impact that flips it over (turtle mode to recover)
  breakSpeed: 5.0, // m/s impact that breaks it
};

DRONE.hoverThrottle = (DRONE.massKg * G) / DRONE.thrustMaxN;
export const GRAVITY = G;
