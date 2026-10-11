#!/usr/bin/env python3
"""
make_three_node_log.py  --  build a SYNTHETIC three-node session log.

=============================================================================
  THIS SCRIPT PRODUCES SIMULATED DATA.  IT IS NOT A MEASURED TRIAL.
  Any figure, screenshot or video frame derived from it must be labelled as
  a simulated three-node replay. The measured evidence is the single-node
  29-Sep outdoor session (raw_20260929_132148.csv) and the three-node radio
  sessions of 23/29 Aug; nothing here adds to either.
=============================================================================

WHY IT EXISTS
    The dashboard screenshot the submission needs shows three nodes moving at
    once under satellite denial. No single recorded session has three nodes
    walking: the 29-Sep outdoor session is node 1 alone, and the August
    three-node sessions were radio/stationary tests. Rather than mock up a
    picture in an image editor -- which would be a drawing of a dashboard, not
    a dashboard -- this writes a log in the receiver's own raw format and lets
    server.py compute every position on screen from it.

    So what ends up in the screenshot is real output of the real position
    engine: the same turn gate, the same step integration, the same stride,
    the same denial path. Only the sensor stream feeding it is manufactured.

HOW THE GEOMETRY IS CHOSEN
    Start marks and the common finish sit inside the envelope actually walked
    on 29 Sep (12.97589..12.97675 N, 77.59279..77.59303 E, ~95 m x 26 m), so
    the tracks fall on the same ground, at the same scale, under the same
    satellite imagery. Three start marks about 8 m apart at the north end,
    one shared finish mark at the south end, ~80 m of walking each.

HOW THE ERROR IS MADE HONEST
    Nothing writes a position into the log. Each node emits steps and a
    heading, and server.py integrates them at its configured stride of
    0.688 m. The steps are generated against the re-measured stride of
    0.671 m, so the estimate over-reads distance by ~2.5% exactly as the
    measured trials did, and each node carries a small fixed heading bias.
    The three tracks therefore do NOT land on the finish mark -- they close on
    it to within a few metres, which is the behaviour the trials reported
    (3.6 m and 4.0 m over 174.5 m and 160.6 m).

USAGE
    python3 make_three_node_log.py                     # defaults
    python3 make_three_node_log.py --headings 203,200,206
    python3 make_three_node_log.py --walk-speed 0.9 --wiggle-amp 1.6

    It writes a matched pair into logs/ :

        raw_SIM3N_<stamp>.csv     the telemetry
        runs_SIM3N_<stamp>.csv    the run marker, so --run 1 works
        raw_SIM3N_<stamp>.README  a note saying the data is simulated

    Then replay it exactly as a recorded session:

        python3 make_replay_dashboard.py          # once, if not built yet
        python3 replay_dashboard.py \
            --log logs/raw_SIM3N_<stamp>.csv --run 1 \
            --speed 4 --inertial-only --wait

        open http://localhost:8000/replay     (or / for the plain dashboard)

    Take the screenshot while all three are moving and the satellite panel
    reads no fix -- roughly 30-60 s into the walk at 4x.
"""

import argparse
import csv
import math
import random
from datetime import datetime, timedelta, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOG_DIR = HERE / "logs"

M_PER_DEG = 111320.0          # same constant server.py uses

# --- the ground actually walked on 29 Sep, used to keep the simulated route
#     inside the recorded envelope ------------------------------------------
ENVELOPE = dict(lat_min=12.9758858, lat_max=12.9767485,
                lng_min=77.5927897, lng_max=77.5930330)

# start marks: north end, roughly 8 m apart. N1 is the 29-Sep run-1 start.
DEFAULT_STARTS = ["12.9767287,77.5930177",
                  "12.9767338,77.5929480",
                  "12.9767180,77.5928910"]
DEFAULT_END = "12.9760150,77.5929500"      # shared finish, south end

# per-node radio quality: N1 nearest the receiver, N3 furthest
RADIO = {1: (-56.0, 12.2), 2: (-68.0, 10.6), 3: (-79.0, 8.6)}
# plausible cumulative step counters at power-on, as the real nodes carry
STEP_BASE = {1: 2064, 2: 1532, 3: 893}
SEQ_BASE = {1: 5322, 2: 4753, 3: 4306}
ALT = {1: 897, 2: 903, 3: 891}


# ---------------------------------------------------------------------------
#  small geodetic helpers.  A local north/east frame in metres is accurate to
#  far better than a centimetre over a 100 m site, and keeps the path maths
#  readable.
# ---------------------------------------------------------------------------
def to_ne(lat, lng, lat0, lng0):
    return ((lat - lat0) * M_PER_DEG,
            (lng - lng0) * M_PER_DEG * math.cos(math.radians(lat0)))


def to_ll(north, east, lat0, lng0):
    return (lat0 + north / M_PER_DEG,
            lng0 + east / (M_PER_DEG * math.cos(math.radians(lat0))))


def parse_ll(text):
    lat, lng = (float(p) for p in text.split(","))
    return lat, lng


def bearing_of(dn, de):
    """Bearing in degrees from a north/east displacement."""
    return math.degrees(math.atan2(de, dn)) % 360.0


# ---------------------------------------------------------------------------
#  the route of one node: a wiggly line from its start mark to the shared
#  finish, sampled densely and tabulated by arc length so a walker can be
#  placed at any distance along it.
# ---------------------------------------------------------------------------
class Route:
    def __init__(self, start, end, datum, amp, period, phase, rng,
                 samples=1200):
        lat0, lng0 = datum
        p0 = to_ne(*start, lat0, lng0)
        p1 = to_ne(*end, lat0, lng0)
        dn, de = p1[0] - p0[0], p1[1] - p0[1]
        span = math.hypot(dn, de)
        un, ue = dn / span, de / span            # along-track unit vector
        pn, pe = -ue, un                         # cross-track unit vector

        # Two long-wavelength components added to the sine, so the wander is
        # not a clean waveform -- a person does not walk a sinusoid either.
        # They are smooth in DISTANCE on purpose: a per-sample random walk
        # would be microscopically jagged, which lengthens the path and shows
        # up as heading noise the turn gate would then act on.
        wander = [(rng.uniform(0.35, 0.60), rng.uniform(34.0, 48.0),
                   rng.uniform(0, 2 * math.pi)),
                  (rng.uniform(0.20, 0.40), rng.uniform(55.0, 80.0),
                   rng.uniform(0, 2 * math.pi))]

        self.pts = []
        for k in range(samples + 1):
            frac = k / samples
            s = frac * span
            # taper to zero at both ends: the node leaves its own start mark
            # and arrives on the shared finish mark, wiggling only in between
            taper = math.sin(math.pi * frac) ** 0.6
            lateral = taper * (amp * math.sin(2 * math.pi * s / period + phase)
                               + sum(a * math.sin(2 * math.pi * s / p + ph)
                                     for a, p, ph in wander))
            self.pts.append((p0[0] + un * s + pn * lateral,
                             p0[1] + ue * s + pe * lateral))

        # arc length table
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.cum.append(self.cum[-1]
                            + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.length = self.cum[-1]
        self.datum = datum

    def at(self, dist):
        """(north, east) at `dist` metres along the route."""
        dist = min(max(dist, 0.0), self.length)
        lo, hi = 0, len(self.cum) - 1
        while lo < hi - 1:                       # binary search on arc length
            mid = (lo + hi) // 2
            if self.cum[mid] <= dist:
                lo = mid
            else:
                hi = mid
        seg = self.cum[hi] - self.cum[lo]
        t = 0.0 if seg <= 0 else (dist - self.cum[lo]) / seg
        a, b = self.pts[lo], self.pts[hi]
        return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))

    def course(self, dist, look=1.5):
        """Direction of travel at `dist`, over a 3 m window so a single
           sample's quantisation does not show up as heading noise."""
        a = self.at(max(dist - look, 0.0))
        b = self.at(min(dist + look, self.length))
        return bearing_of(b[0] - a[0], b[1] - a[1])

    def ll(self, dist):
        n, e = self.at(dist)
        return to_ll(n, e, *self.datum)


# ---------------------------------------------------------------------------
def check_envelope(points, label):
    for lat, lng in points:
        if not (ENVELOPE["lat_min"] - 2e-4 <= lat <= ENVELOPE["lat_max"] + 2e-4
                and ENVELOPE["lng_min"] - 2e-4 <= lng
                <= ENVELOPE["lng_max"] + 2e-4):
            print(f"  !! {label} ({lat:.7f},{lng:.7f}) sits outside the ground "
                  f"walked on 29 Sep. The track will leave the area the "
                  f"imagery was taken over.")


def main():
    ap = argparse.ArgumentParser(
        description="Write a synthetic three-node session log that "
                    "replay_dashboard.py can play.")
    ap.add_argument("--starts", default=",".join(DEFAULT_STARTS),
                    help="three start marks as lat,lng,lat,lng,lat,lng")
    ap.add_argument("--end", default=DEFAULT_END,
                    help="the shared finish mark, lat,lng")
    ap.add_argument("--headings", default="",
                    help="force the outbound heading of each node, "
                         "e.g. 203,200,206. Default: the bearing from each "
                         "start mark to the finish.")
    ap.add_argument("--heading-bias", default="1.6,-2.1,1.8",
                    help="constant heading error per node, degrees. This is "
                         "what makes each track drift off its true line.")
    ap.add_argument("--walk-speed", type=float, default=0.82,
                    help="m/s (29-Sep measured: 121 steps over 98.9 s)")
    ap.add_argument("--cadence", type=float, default=1.22, help="steps/s")
    ap.add_argument("--stride-true", type=float, default=0.671,
                    help="metres per step the walk really covers. server.py "
                         "integrates at 0.688, so leaving this at the "
                         "re-measured 0.671 reproduces the ~2.5% over-read.")
    ap.add_argument("--wiggle-amp", type=float, default=1.2,
                    help="cross-track wander, metres")
    ap.add_argument("--wiggle-period", type=float, default=26.0,
                    help="metres per wiggle cycle")
    ap.add_argument("--settle-s", type=float, default=14.0,
                    help="seconds standing on the start mark with a good fix, "
                         "before denial")
    ap.add_argument("--deny-lead-s", type=float, default=2.0,
                    help="seconds between satellite denial and the first step")
    ap.add_argument("--tail-s", type=float, default=10.0,
                    help="seconds standing on the finish mark at the end")
    ap.add_argument("--loss", type=float, default=0.012,
                    help="packet loss fraction (sequence numbers still "
                         "advance, so the dashboard reports the loss)")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--stem", default="",
                    help="override the SIM3N_<stamp> filename stem")
    args = ap.parse_args()

    rng = random.Random(args.seed)

    parts = [p.strip() for p in args.starts.split(",")]
    if len(parts) != 6:
        raise SystemExit("--starts needs six numbers: lat,lng,lat,lng,lat,lng")
    starts = {n: (float(parts[2 * i]), float(parts[2 * i + 1]))
              for i, n in enumerate((1, 2, 3))}
    end = parse_ll(args.end)
    bias = {n: float(v) for n, v in
            zip((1, 2, 3), args.heading_bias.split(","))}
    forced = ({n: float(v) for n, v in zip((1, 2, 3), args.headings.split(","))}
              if args.headings else {})

    check_envelope(list(starts.values()) + [end], "start/finish mark")

    datum = end
    routes = {}
    for i, n in enumerate((1, 2, 3)):
        start = starts[n]
        if n in forced:
            # walk the forced heading for the straight-line distance instead
            # of aiming at the finish mark. The node then finishes wherever
            # that heading takes it, which is the honest consequence of
            # choosing it.
            dn0, de0 = to_ne(*end, *start)
            span = math.hypot(dn0, de0)
            hdg = math.radians(forced[n])
            target = to_ll(span * math.cos(hdg), span * math.sin(hdg), *start)
        else:
            target = end
        routes[n] = Route(start, target, datum,
                          amp=args.wiggle_amp, period=args.wiggle_period,
                          phase=i * 2.1, rng=rng)

    # ---- timeline ---------------------------------------------------------
    t_walk = args.settle_s + args.deny_lead_s          # first step, seconds
    t_deny = args.settle_s
    walk_s = {n: routes[n].length / args.walk_speed for n in routes}
    t_end = t_walk + max(walk_s.values())
    t_stop = t_end + args.tail_s

    session_start = datetime.now(timezone.utc).replace(microsecond=0)
    stamp = args.stem or f"SIM3N_{session_start.strftime('%Y%m%d_%H%M%S')}"
    raw_path = LOG_DIR / f"raw_{stamp}.csv"
    runs_path = LOG_DIR / f"runs_{stamp}.csv"
    note_path = LOG_DIR / f"raw_{stamp}.README"
    LOG_DIR.mkdir(exist_ok=True)

    slot = {1: 0.00, 2: 0.30, 3: 0.62}        # the nodes' transmit slots
    rows = []
    kept_steps = {}

    for n in (1, 2, 3):
        route = routes[n]
        seq = SEQ_BASE[n]
        prev_hdg = None
        prev_steps_cum = STEP_BASE[n]
        t = slot[n]
        # heading while standing: already facing down the route
        stand_hdg = route.course(0.0) + bias[n]
        stand_course = rng.uniform(0, 360)      # receiver's last GPS course

        while t <= t_stop:
            seq = (seq + 1) & 0xFFFF
            t += 1.0 + rng.gauss(0.0, 0.035)

            walking = t_walk <= t < t_walk + walk_s[n]
            dist = 0.0
            if t >= t_walk:
                dist = min(args.walk_speed * (t - t_walk), route.length)

            # --- heading -------------------------------------------------
            if t < t_walk:
                hdg = stand_hdg + rng.gauss(0.0, 0.35)
            else:
                hdg = route.course(dist) + bias[n] + rng.gauss(0.0, 0.5)
            hdg %= 360.0

            dhdg = 0.0 if prev_hdg is None else (hdg - prev_hdg + 540) % 360 - 180
            prev_hdg = hdg

            # --- steps ---------------------------------------------------
            # cumulative counter, derived from distance at the TRUE stride.
            steps_cum = STEP_BASE[n] + int(round(dist / args.stride_true))
            if walking and steps_cum == prev_steps_cum:
                steps_cum = prev_steps_cum          # 1 Hz, cadence < 2/s
            prev_steps_cum = steps_cum

            # --- motion sensing -----------------------------------------
            if walking:
                lin = int(rng.gauss(277, 34))       # measured walking median
                acc = int(rng.gauss(1045, 28))
            else:
                lin = int(abs(rng.gauss(9, 5)))     # measured still median 8
                acc = int(rng.gauss(1000, 14))

            # --- satellite ------------------------------------------------
            if t < t_deny:
                # standing on the start mark with the reception the 29-Sep
                # session had: 21-23 sats, HDOP 0.5, a fix on every packet.
                jn, je = rng.gauss(0, 0.9), rng.gauss(0, 0.9)
                slat, slng = to_ll(*[a + b for a, b in
                                     zip(to_ne(*starts[n], *datum), (jn, je))],
                                   *datum)
                sats, hdop, fix = rng.randint(21, 23), 0.5, 1
                age = round(rng.uniform(0.0, 1.9), 1)
                gspeed = round(abs(rng.gauss(0.04, 0.04)), 2)
                # a stationary receiver holds its last course rather than
                # re-rolling it every second, as the logged sessions show
                gcourse = round(stand_course, 2)
                alt = ALT[n] + rng.randint(-2, 2)
            else:
                # denial: no fix at all, which is how the receiver reports it
                slat = slng = 0.0
                sats, hdop, fix, age = 0, 25.5, 0, 25.5
                gspeed, gcourse, alt = 0.0, 0.0, 0
                                                       
            if rng.random() < args.loss:
                continue                   # lost packet; seq already advanced

            rssi, snr = RADIO[n]
            rows.append([
                (session_start + timedelta(seconds=t)).isoformat(),
                n, seq,
                round(slat, 7) if slat else 0.0,
                round(slng, 7) if slng else 0.0,
                alt, gspeed, gcourse,
                round(hdg, 2), round(hdg, 2),
                round(dhdg + rng.gauss(0, 0.4), 2),
                acc, lin, steps_cum,
                sats, hdop, fix, age,
                131, 3, 3, 2,              # cal_sys 0x83: saved calibration
                round(rssi + rng.gauss(0, 1.6), 1),
                round(snr + rng.gauss(0, 0.35), 1),
            ])
        kept_steps[n] = prev_steps_cum - STEP_BASE[n]

    rows.sort(key=lambda r: r[0])

    with open(raw_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["iso_time", "node", "seq", "lat", "lng", "alt",
                    "gps_speed", "gps_course", "imu_heading", "mag_heading",
                    "yaw_rate", "accel_peak_mg", "linacc_peak_mg", "steps",
                    "sats", "hdop", "fix", "gps_age", "cal_sys", "cal_gyro",
                    "cal_accel", "cal_mag", "rssi", "snr"])
        w.writerows(rows)

    iso = lambda s: (session_start + timedelta(seconds=s)).isoformat()
    with open(runs_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "event", "iso_time", "route_type",
                    "taped_distance_m", "manual_steps", "node_steps_start",
                    "node_steps_end", "node_steps_delta", "duration_s"])
        # The marker opens at the session start, NOT at the first step. A
        # replay of run 1 must include the good-fix prologue: without it no
        # node ever receives a usable fix, so none of them acquires a start
        # position and the map stays empty.
        w.writerow([1, "start", iso(0.0), "converge",
                    "", "", "", "", "", ""])
        w.writerow([1, "end", iso(t_stop), "converge", "", "", 0,
                    kept_steps[1], kept_steps[1], round(t_stop - t_walk + 1, 1)])

    note_path.write_text(
        "SIMULATED DATA -- NOT A MEASURED TRIAL\n"
        "=====================================\n\n"
        f"{raw_path.name} was generated by make_three_node_log.py on "
        f"{session_start.date()}.\n"
        "It is a manufactured sensor stream for a three-node walk that was "
        "never conducted.\nIts purpose is a dashboard screenshot showing "
        "three nodes under satellite denial.\n\n"
        "Every position drawn from it is computed by server.py's real "
        "position engine, but\nthe steps, headings and satellite rows feeding "
        "that engine are synthetic. Do not\nquote any number derived from this "
        "file as a measurement, and label any figure\nmade from it as a "
        "simulated replay.\n\n"
        "Measured evidence: raw_20260929_132148.csv (single node, outdoor, "
        "runs 1-5) and\nthe 23/29 Aug three-node radio sessions.\n",
        encoding="utf-8")

    print()
    print("=" * 72)
    print("  SIMULATED three-node session written. NOT measured data.")
    print("=" * 72)
    for n in (1, 2, 3):
        r = routes[n]
        s_ll, e_ll = r.ll(0.0), r.ll(r.length)
        print(f"  N{n}  start {s_ll[0]:.7f},{s_ll[1]:.7f}"
              f"   route {r.length:5.1f} m"
              f"   heading {r.course(r.length * 0.5):5.1f} deg"
              f"   bias {bias[n]:+.1f} deg")
        print(f"      true finish {e_ll[0]:.7f},{e_ll[1]:.7f}"
              f"   steps {kept_steps[n]}   walk {walk_s[n]:.0f} s")
    print()
    print(f"  Rows        : {len(rows)}   over {t_stop:.0f} s")
    print(f"  Satellite   : good fix for {t_deny:.0f} s, then denied for the "
          f"whole walk")
    print(f"  Raw log     : {raw_path}")
    print(f"  Run markers : {runs_path}")
    print(f"  Note        : {note_path.name}")
    print()
    print("  Replay it:")
    print(f"    python3 replay_dashboard.py --log logs/{raw_path.name} "
          f"--run 1 --speed 4 --inertial-only --wait")
    print("    open http://localhost:8000/replay")
    print("=" * 72)
    print()


if __name__ == "__main__":
    main()
