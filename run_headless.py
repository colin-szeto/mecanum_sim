#!/usr/bin/env python3
"""
run_headless.py - Drive sim.py from Python with no browser.

Usage:
  python run_headless.py [seconds] [route] [preset] [out.csv]
  python run_headless.py 30 star aggr run.csv

routes:  star | perimeter | diamond | zigzag
presets: base | slick | aggr | heavy
"""
import sys

from sim import PRESETS, ROUTES, WHEELS, Sim


def main(argv):
    secs = argv[0] if len(argv) > 0 else "20"
    route = argv[1] if len(argv) > 1 else "star"
    preset = argv[2] if len(argv) > 2 else "base"
    out = argv[3] if len(argv) > 3 else "telemetry.csv"

    if route not in ROUTES:
        print(f'Unknown route "{route}". Options: {", ".join(ROUTES)}', file=sys.stderr)
        return 1
    if preset not in PRESETS:
        print(f'Unknown preset "{preset}". Options: {", ".join(PRESETS)}', file=sys.stderr)
        return 1

    sim = Sim(log_seconds=0)  # keep the full log
    sim.apply_preset(preset)
    sim.set_route(route)

    # Track slip statistics while stepping in 0.1 s chunks.
    T = float(secs)
    chunk = 0.1
    slip_time = [0.0] * 4
    max_slip = [0.0] * 4
    t = 0.0
    while t < T - 1e-9:
        sim.run(chunk)
        for i, w in enumerate(sim.telemetry()["wheels"]):
            if w["slipping"]:
                slip_time[i] += chunk
            max_slip[i] = max(max_slip[i], abs(w["slip"]))
        t += chunk

    tel = sim.telemetry()
    tr = sim.traction_summary()
    print(f"Route {route}, preset {preset}, {T:g} s simulated")
    verdict = "can slip" if tr["can_slip"] else "cannot overpower grip"
    print(f"Traction: motor push {tr['push_n']:.0f} N vs grip {tr['grip_n']:.0f} N per wheel -> {verdict}")
    print(f"Path length {tel['path_length']:.2f} m, net displacement {tel['net_displacement']:.2f} m, "
          f"odometry drift {tel['odom_drift_cm']:.1f} cm")
    print(f"Peak motor current {tel['peak_current']:.1f} A, energy {tel['energy_wh']:.3f} Wh, "
          f"bus {tel['bus_voltage']:.2f} V")
    print("Wheel  time slipping  max slip (m/s)")
    for i, name in enumerate(WHEELS):
        print(f"{name:<5}  {slip_time[i]:8.1f} s  {max_slip[i]:12.3f}")

    with open(out, "w", newline="\n") as f:
        f.write(sim.to_csv())
    print(f"Wrote {len(sim.log)} samples (100 Hz) to {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
