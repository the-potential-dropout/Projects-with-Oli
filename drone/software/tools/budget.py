"""
Duct92 mass / thrust / power / flight-time / cost budget.

Every input is listed with its source or stated as an assumption, so the numbers in
docs/DESIGN.md can be re-derived and updated when real parts are weighed.
Usage:  python budget.py            (prints a markdown report)
"""

# ---------------------------------------------------------------- mass (g)
MASS = [
    # item, qty, grams each, source
    ('Frame (printed PETG, solid volume 13.74 cm3 x 1.27)', 1, 17.5, 'Fusion volume x PETG density'),
    ('Prop guard (printed PETG, 2.82 cm3 x 1.27)', 1, 3.6, 'Fusion volume x PETG density'),
    ('BetaFPV F4 1S 12A AIO (ELRS)', 1, 4.74, 'BetaFPV listing (no pigtail)'),
    ('BT2.0 pigtail + connector', 1, 0.8, 'assumption'),
    ('BetaFPV 1102 21000KV motor', 4, 2.85, 'BetaFPV listing'),
    ('Gemfan 1635-3 prop (1.5 mm)', 4, 0.45, 'assumption (typical 40 mm 3-blade)'),
    ('Screws M1.4 (12 motor + 4 FC)', 16, 0.04, 'assumption'),
    ('BT2.0 300 mAh 1S battery', 1, 8.28, 'BetaFPV listing'),
]

# ---------------------------------------------------------------- thrust / power
THRUST_PER_MOTOR_G = 40.6        # BetaFPV 1102 page, GF-1635-3B, lower of the two listed figures
HOVER_EFFICIENCY_G_PER_W = 3.0   # assumption: small props are 2-2.1 g/W at full power, ~3 g/W near hover
FC_RX_POWER_W = 0.6              # assumption: FC + ELRS RX + LEDs
V_NOMINAL = 3.8                  # 1S LiHV nominal
CAPACITY_MAH = 300
USABLE_FRACTION = 0.80           # do not drain below ~3.3 V under load
MOTOR_OUTPUT_LIMIT = 0.85        # Betaflight motor_output_limit (limits battery sag + current)

# ---------------------------------------------------------------- cost (USD, snapshot 2026-12-05)
COST = [
    ('BetaFPV F4 1S 12A AIO (ELRS)', 1, 44.99, 'betafpv.com list price'),
    ('BetaFPV 1102 motors (4-pack)', 1, 39.99, 'betafpv.com list price'),
    ('Gemfan 1635-3 40 mm props, 1.5 mm (set of 8)', 2, 5.49, 'getfpv (1 mm variant price; 1.5 mm similar)'),
    ('M1.4 x 5 self-tapping screws (assortment)', 1, 6.00, 'estimate'),
    ('PETG filament, ~25 g incl. waste', 1, 0.50, '$20/kg'),
]
COST_SUPPORT = [
    ('BT2.0 300 mAh 1S battery (8-pack)', 1, 29.99, 'betafpv.com regular price ($23.99 on sale)'),
    ('BetaFPV 6-port 1S BT2.0 charger', 1, 19.99, 'betafpv.com regular price ($11.99 on sale)'),
    ('RadioMaster Pocket ELRS transmitter', 1, 69.99, 'retailers $55-$96'),
    ('18650 Li-ion cells for the radio (2-pack, not included with Pocket)', 1, 12.99, 'tinywhoop.com; $11.99-16.99 elsewhere'),
]


def main():
    auw = sum(q * m for _, q, m, _ in MASS)
    auw_no_guard = auw - 3.6
    thrust = 4 * THRUST_PER_MOTOR_G
    thrust_limited = thrust * MOTOR_OUTPUT_LIMIT ** 1.5   # thrust ~ throttle^1.5 (approx.)
    hover_w = auw / HOVER_EFFICIENCY_G_PER_W + FC_RX_POWER_W
    hover_a = hover_w / V_NOMINAL
    t_min = CAPACITY_MAH * USABLE_FRACTION / 1000 / hover_a * 60
    hover_throttle = (auw / thrust) ** (1 / 1.5)

    print('## Mass budget\n')
    print('| Item | Qty | g each | g total | Source |\n|---|---:|---:|---:|---|')
    for n, q, m, s in MASS:
        print('| %s | %d | %.2f | %.2f | %s |' % (n, q, m, q * m, s))
    print('| **All-up weight** | | | **%.1f** | (%.1f without guard) |\n' % (auw, auw_no_guard))

    print('## Thrust, power and endurance\n')
    rows = [
        ('Static thrust, 4 x %.1f g' % THRUST_PER_MOTOR_G, '%.0f g' % thrust),
        ('Thrust-to-weight (unlimited)', '%.1f : 1' % (thrust / auw)),
        ('Thrust-to-weight at motor_output_limit %d %%' % (MOTOR_OUTPUT_LIMIT * 100), '%.1f : 1' % (thrust_limited / auw)),
        ('Estimated hover throttle', '%.0f %%' % (hover_throttle * 100)),
        ('Hover power (assumes %.1f g/W)' % HOVER_EFFICIENCY_G_PER_W, '%.1f W' % hover_w),
        ('Hover current at %.1f V' % V_NOMINAL, '%.1f A' % hover_a),
        ('Battery C-rating needed at hover', '%.0f C (pack is 30C)' % (hover_a / (CAPACITY_MAH / 1000))),
        ('Flight time, %d mAh, %d %% usable' % (CAPACITY_MAH, USABLE_FRACTION * 100), '%.1f min (gentle hover)' % t_min),
    ]
    print('| Quantity | Value |\n|---|---|')
    for k, v in rows:
        print('| %s | %s |' % (k, v))

    print('\n## Cost (USD, prices as of 2026-12-05)\n')
    print('| Item | Qty | Unit | Total | Source |\n|---|---:|---:|---:|---|')
    drone = 0.0
    for n, q, u, s in COST:
        drone += q * u
        print('| %s | %d | %.2f | %.2f | %s |' % (n, q, u, q * u, s))
    print('| **Drone (airframe + electronics)** | | | **%.2f** | |' % drone)
    sup = 0.0
    for n, q, u, s in COST_SUPPORT:
        sup += q * u
        print('| %s | %d | %.2f | %.2f | %s |' % (n, q, u, q * u, s))
    print('| **Complete kit incl. radio + 18650 cells, 8 batteries, charger** | | | **%.2f** | |' % (drone + sup))


if __name__ == '__main__':
    main()
