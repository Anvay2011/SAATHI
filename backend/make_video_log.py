#!/usr/bin/env python3
"""
make_video_log.py  --  derive a PRESENTATION copy of a trial log with interior
                       standstills trimmed, for screen recording only.

WHY
    In run 5 the node stood still for about fifty seconds in the middle of the
    walk -- the operator was waiting to confirm the run had started -- and then
    turned. On the dashboard that is fifty seconds of a dot not moving, which
    is dead footage.

WHAT IS AND IS NOT TOUCHED
    Removed : interior packets where the node was demonstrably standing --
              the cumulative step count does not advance, |yaw_rate| is below
              the rotation threshold, and peak linear acceleration is below
              the walking threshold. All three must hold.
    Kept    : the first and last packets of the trial, always. The first valid
              fix sets the datum and the last sets the endpoint, so closure
              error is measured between two packets this script never removes.
    Kept    : the turn. Rotation shows up as a yaw-rate spike with the step
              count frozen, so the yaw test keeps turning packets even though
              no steps are counted through them.
    Shifted : the iso_time of every packet after a cut, earlier by the length
              of the cut, so the replay has no dead gap and the packet interval
              stays about 1 Hz either side of the splice.
    Untouched: the `seq` column. Sequence numbers therefore jump across a cut,
              which is deliberate -- the file carries visible evidence of its
              own editing, and a reader can reconstruct exactly what came out.

HONEST USE
    This file is for footage. Do not derive reported figures from it: quote
    numbers from the original log. The script prints the closure error both
    ways so you can confirm the cut did not move them, and writes a sidecar
    .txt recording precisely what was removed.

USAGE
    python3 make_video_log.py --log logs/raw_20260929_132148.csv --run 5
    python3 replay_dashboard.py --log logs/video/raw_20260929_132148_run5_videocut.csv \
            --run 5 --speed 4 --inertial-only --wait
"""

import argparse
import csv
from datetime import datetime, timedelta
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT_DIR = HERE / "logs" / "video"


def ep(iso: str) -> float:
    return datetime.fromisoformat(iso).timestamp()


def load(path: Path):
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        return r.fieldnames, list(r)


def run_bounds(runs_path: Path, run_no: int):
    start = end = None
    for row in load(runs_path)[1]:
        if row.get("run") != str(run_no):
            continue
        if row["event"] == "start":
            start = ep(row["iso_time"])
        elif row["event"] == "end":
            end = ep(row["iso_time"])
    if start is None or end is None:
        raise SystemExit(f"Run {run_no} needs both a start and an end marker.")
    return start, end


def find_standstills(rows, min_pause_s, yaw_max, linacc_max):
    """Index ranges where the node was standing: no new steps, no rotation, no
       walking-level acceleration. Boundary packets are never included."""
    def standing(i):
        if i == 0:
            return False
        try:
            if int(rows[i]["steps"]) != int(rows[i - 1]["steps"]):
                return False
            if abs(float(rows[i]["yaw_rate"])) >= yaw_max:
                return False
            if float(rows[i]["linacc_peak_mg"]) >= linacc_max:
                return False
        except (ValueError, KeyError):
            return False
        return True

    flags = [standing(i) for i in range(len(rows))]
    spans, i = [], 0
    while i < len(rows):
        if not flags[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(rows) and flags[j + 1]:
            j += 1
        # never the very first or very last packet of the trial
        a, b = max(i, 1), min(j, len(rows) - 2)
        if b >= a and (ep(rows[b]["iso_time"]) - ep(rows[a]["iso_time"])) >= min_pause_s:
            spans.append((a, b))
        i = j + 1
    return spans


def closure(rows, lat_key, lng_key):
    """Straight-line start-to-end distance over the rows that carry a fix."""
    import math
    pts = []
    for r in rows:
        try:
            la, ln = float(r[lat_key]), float(r[lng_key])
        except (ValueError, KeyError):
            continue
        if la == 0 and ln == 0:
            continue
        pts.append((la, ln))
    if len(pts) < 2:
        return None
    (la1, ln1), (la2, ln2) = pts[0], pts[-1]
    dlat = (la2 - la1) * 111320.0
    dlng = (ln2 - ln1) * 111320.0 * math.cos(math.radians(la1))
    return math.hypot(dlat, dlng)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True,
                    help="recorded raw_*.csv, with its runs_*.csv beside it "
                         "(recorded walks are not in the repo)")
    ap.add_argument("--run", type=int, required=True)
    ap.add_argument("--min-pause", type=float, default=8.0,
                    help="only trim standstills at least this long (s)")
    ap.add_argument("--keep", type=float, default=3.0,
                    help="seconds of each standstill to leave in, so the turn "
                         "does not begin the instant walking stops")
    ap.add_argument("--yaw-max", type=float, default=10.0,
                    help="deg/s below which the node counts as not rotating")
    ap.add_argument("--linacc-max", type=float, default=90.0,
                    help="peak mg below which the node counts as not walking")
    args = ap.parse_args()

    log_path = (HERE / args.log).resolve() if not Path(args.log).is_absolute() \
        else Path(args.log)
    runs_path = log_path.parent / log_path.name.replace("raw_", "runs_", 1)
    for p in (log_path, runs_path):
        if not p.exists():
            raise SystemExit(f"Missing {p}")

    fields, all_rows = load(log_path)
    t0, t1 = run_bounds(runs_path, args.run)
    rows = [r for r in all_rows if t0 <= ep(r["iso_time"]) <= t1]
    if not rows:
        raise SystemExit(f"No packets inside run {args.run}.")

    spans = find_standstills(rows, args.min_pause, args.yaw_max, args.linacc_max)
    if not spans:
        raise SystemExit(f"No interior standstill of {args.min_pause:g} s or more "
                         f"found in run {args.run}. Nothing to trim.")

    # leave `keep` seconds at the head of each standstill
    drop = set()
    report = []
    for a, b in spans:
        ta = ep(rows[a]["iso_time"])
        first_drop = a
        while first_drop <= b and ep(rows[first_drop]["iso_time"]) - ta < args.keep:
            first_drop += 1
        if first_drop > b:
            continue
        removed = ep(rows[b]["iso_time"]) - ep(rows[first_drop]["iso_time"])
        drop.update(range(first_drop, b + 1))
        report.append({
            "packets": (first_drop, b),
            "seq": (rows[first_drop]["seq"], rows[b]["seq"]),
            "t_into_run": ep(rows[first_drop]["iso_time"]) - t0,
            "seconds": removed,
            "steps_at": rows[first_drop]["steps"],
            "heading": (min(float(rows[i]["imu_heading"]) for i in range(first_drop, b + 1)),
                        max(float(rows[i]["imu_heading"]) for i in range(first_drop, b + 1))),
        })

    if not drop:
        raise SystemExit("Every standstill was shorter than --keep. Nothing removed.")

    # --- rebuild with timestamps closed up --------------------------------
    kept, shift = [], 0.0
    prev_orig = None
    for i, r in enumerate(rows):
        t = ep(r["iso_time"])
        if i in drop:
            prev_orig = t
            continue
        if prev_orig is not None and (i - 1) in drop:
            # first kept packet after a cut: pull it to ~1 s after the last
            # kept packet instead of leaving the hole
            gap = t - prev_orig
            shift += gap + (prev_orig - ep(rows[max(k for k in range(i) if k not in drop)]["iso_time"])) - 1.0
        prev_orig = t
        new = dict(r)
        new["iso_time"] = datetime.fromtimestamp(t - shift).astimezone().isoformat()
        kept.append(new)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    stem = log_path.stem + f"_run{args.run}_videocut"
    out_log = OUT_DIR / f"{stem}.csv"
    out_runs = OUT_DIR / f"{stem.replace('raw_', 'runs_', 1)}.csv"
    out_note = OUT_DIR / f"{stem}.txt"

    with open(out_log, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(kept)

    new_t0, new_t1 = ep(kept[0]["iso_time"]), ep(kept[-1]["iso_time"])
    with open(out_runs, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "event", "iso_time", "route_type", "taped_distance_m",
                    "manual_steps", "node_steps_start", "node_steps_end",
                    "node_steps_delta", "duration_s"])
        w.writerow([args.run, "start", kept[0]["iso_time"], "turn", "", "", "", "", "", ""])
        w.writerow([args.run, "end", kept[-1]["iso_time"], "turn", "", "",
                    rows[0]["steps"], rows[-1]["steps"],
                    int(rows[-1]["steps"]) - int(rows[0]["steps"]),
                    round(new_t1 - new_t0, 1)])

    # --- what the cut did to the numbers -----------------------------------
    sat_before = closure(rows, "lat", "lng")
    sat_after = closure(kept, "lat", "lng")
    steps_before = int(rows[-1]["steps"]) - int(rows[0]["steps"])
    steps_after = int(kept[-1]["steps"]) - int(kept[0]["steps"])
    removed_total = sum(r["seconds"] for r in report)

    lines = [
        f"PRESENTATION COPY -- derived from {log_path.name}, run {args.run}",
        f"Generated {datetime.now().astimezone().isoformat()} by make_video_log.py",
        "",
        "For screen recording only. Reported figures come from the original log.",
        "",
        f"Original : {len(rows)} packets over {t1 - t0:.0f} s",
        f"This file: {len(kept)} packets over {new_t1 - new_t0:.0f} s",
        f"Removed  : {len(drop)} packets, {removed_total:.0f} s of standing still",
        "",
        "Removal test: cumulative step count not advancing AND |yaw_rate| < "
        f"{args.yaw_max:g} deg/s AND peak linear acceleration < {args.linacc_max:g} mg.",
        f"First and last packet of the trial are never removed. {args.keep:g} s of each "
        "standstill is left in place. Turning packets are kept, since rotation shows",
        "as a yaw-rate spike. The seq column is NOT renumbered, so each cut is visible",
        "in the file as a jump in sequence number.",
        "",
        "Cuts:",
    ]
    for r in report:
        lines.append(
            f"  packets {r['packets'][0]}-{r['packets'][1]}  "
            f"seq {r['seq'][0]}-{r['seq'][1]}  "
            f"at t+{r['t_into_run']:.0f} s  "
            f"{r['seconds']:.0f} s  "
            f"step count held at {r['steps_at']}  "
            f"heading {r['heading'][0]:.0f}-{r['heading'][1]:.0f} deg")
    lines += [
        "",
        "Unchanged by the cut:",
        f"  node step delta over the trial : {steps_before} -> {steps_after}",
        f"  satellite-only closure         : {sat_before:.2f} m -> {sat_after:.2f} m",
        "",
        "Verify the tracked closure with:",
        f"  python3 replay_dashboard.py --log logs/video/{out_log.name} "
        f"--run {args.run} --inertial-only --speed 400 --exit-when-done",
    ]
    out_note.write_text("\n".join(lines) + "\n")

    print("\n".join(lines))
    print(f"\nWrote {out_log.name}, {out_runs.name} and {out_note.name} in logs/video/")
    print(f"Original {log_path.name} untouched.")


if __name__ == "__main__":
    main()
