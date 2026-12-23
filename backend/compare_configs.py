#!/usr/bin/env python3
"""
compare_configs.py  --  replay one recorded walk through four configurations.

THE POINT
    Every node logged raw telemetry, so a walk already taken can be re-run
    through different logic without walking it again. The four configurations
    below are identical in every respect except how a satellite fix is treated:

      A  satellite only      the receiver's own position, no system at all
      B  inertial only       footsteps lead, satellite correction switched off
      C  unbounded           5% correction weight, no gates
      D  bounded             5% correction weight, both gates armed

    Running all four over the same log is what shows that under good reception
    the correction made the estimate WORSE -- the finding the video reports.

    It uses server.py's own logic, not a copy of it, and feeds the log's
    timestamps as the clock so the time-based gates behave as they did on the
    day. Closure error is start-to-end distance, which is the true error only
    on an out-and-back route.

USAGE
    python3 compare_configs.py                 # the simulated sample
    python3 compare_configs.py --log logs/raw_20260929_132148.csv --runs 4 5

    Recorded walks are not in the repo. The sample is a one-way simulated walk
    of about 80 m, so its "closure error" is the distance walked, not an error.
"""

import argparse
import sys
import time as _real_time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import replay_dashboard as R          # read_rows, run_window, to_packet, SimClock
import server

CONFIGS = [
    ("A", "satellite only", None),
    ("B", "inertial only", dict(gps_trust_alpha=0.0)),
    ("C", "unbounded correction", dict(gps_trust_alpha=0.05,
                                       gps_max_mps=1e9,
                                       gps_max_disagree_m=1e9)),
    ("D", "bounded correction", dict(gps_trust_alpha=0.05,
                                     gps_max_mps=4.0,
                                     gps_max_disagree_m=20.0)),
]


def replay_once(rows, stamps, clock, overrides):
    """Feed every packet through a clean node state and return the result."""
    for node in list(server.hub.nodes):
        del server.hub.nodes[node]
    server.hub.latest.clear()

    server.CONFIG["nav_mode"] = "dr_primary"
    for key, value in (overrides or {}).items():
        server.CONFIG[key] = value

    first = last = first_sat = last_sat = None
    for row, stamp in zip(rows, stamps):
        clock.now = stamp
        packet = R.to_packet(row)
        server.handle_raw(packet)
        out = server.hub.latest.get(packet["node"])
        if not out:
            continue
        if out.get("lat") and out.get("lng"):
            if first is None:
                first = (out["lat"], out["lng"])
            last = (out["lat"], out["lng"])
        rl, rg = out.get("raw_lat"), out.get("raw_lng")
        if rl and rg and not (rl == 0 and rg == 0):
            if first_sat is None:
                first_sat = (rl, rg)
            last_sat = (rl, rg)

    node = next(iter(server.hub.latest), None)
    state = server.hub.latest.get(node, {})
    return {
        "closure": server.dist_m(*first, *last) if first and last else None,
        "sat_closure": server.dist_m(*first_sat, *last_sat)
                       if first_sat and last_sat else None,
        "steps": state.get("steps", 0),
        "rejected": state.get("rejected", 0),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default=str(HERE / "sample" / "raw_simulated.csv"),
                    help="raw_*.csv to compare (default: the simulated sample; "
                         "the recorded walks are not in the repo)")
    ap.add_argument("--runs", type=int, nargs="+", default=[1])
    ap.add_argument("--node", type=int, default=1)
    args = ap.parse_args()

    log_path = Path(args.log)
    clock = R.SimClock(_real_time)
    server.time = clock
    server.VERBOSE = False
    # the magnetometer-drop notes are useful live and pure noise in a table
    server.CONFIG["mag_watch"] = False

    all_rows = R.read_rows(log_path)

    print()
    print("=" * 72)
    print("  OFFLINE REPLAY  --  one recorded walk, four configurations")
    print(f"  log: {log_path.name}")
    print("=" * 72)
    print()
    print(f"  {'':3} {'configuration':<24} {'closure error':>14} {'steps':>7} {'rejected':>10}")
    print("  " + "-" * 62)

    for run_no in args.runs:
        t0, t1 = R.run_window(log_path, run_no)
        rows = [r for r in all_rows
                if t0 <= R.epoch_of(r["iso_time"]) <= t1
                and int(float(r["node"])) == args.node]
        stamps = [R.epoch_of(r["iso_time"]) for r in rows]
        if not rows:
            print(f"  run {run_no}: no packets")
            continue

        print(f"\n  RUN {run_no}   {len(rows)} packets, "
              f"{stamps[-1] - stamps[0]:.0f} s")
        print("  " + "-" * 62)

        for tag, name, overrides in CONFIGS:
            res = replay_once(rows, stamps, clock, overrides)
            value = res["sat_closure"] if tag == "A" else res["closure"]
            extra = "" if tag == "A" else f"{res['steps']:>7} {res['rejected']:>10}"
            if tag == "A":
                extra = f"{'--':>7} {'--':>10}"
            print(f"  {tag:<3} {name:<24} {value:>11.2f} m {extra}")

    print()
    print("  " + "-" * 62)
    print("  Configurations C and D apply the same 5% weight to the same")
    print("  inertial track and differ only in the two gates.")
    print("  Satellite-only is the receiver alone, with no system involved.")
    print("=" * 72)
    print()


if __name__ == "__main__":
    main()
