#!/usr/bin/env python3
"""
replay_dashboard.py  --  push a recorded raw log back through server.py's own
                         logic and watch it on the live dashboard.

WHY THIS EXISTS
    server.py --replay already re-runs a log, but it prints to the terminal and
    exits: there is nothing to look at and nothing to record. This driver runs
    the identical logic (it imports server.py rather than copying any of it)
    while the web dashboard is up, feeding packets at whatever pace you ask
    for, so the walk redraws itself on the map exactly as it did on the day.

    That makes the screen recording honest: the footage IS the logged run, so
    the numbers you quote over it are the numbers that run produced.

TIME IS SIMULATED, NOT WALL-CLOCK
    server.py's logic is full of time-based decisions -- the satellite speed
    gate divides a jump by the seconds since the previous fix, the turn gate
    has a dt guard, the cadence window is five seconds wide. If the replay ran
    8x faster against the real clock, every one of those would see an eighth
    of the elapsed time and behave differently from the day of the walk: a 1 m
    jump over 0.125 s reads as 8 m/s and gets rejected by a gate that passed it
    at the time.

    So server's view of the clock is replaced with the log's own timestamps.
    The logic always sees 1 Hz packets no matter how fast you play them, and
    --speed only changes how long you sit watching.

USAGE
    cd backend
    python3 make_replay_dashboard.py          # only after editing index.html
    python3 replay_dashboard.py --run 1 --speed 8 --wait

    Then open  http://localhost:8000/replay   (your normal dashboard, plus the
    raw satellite track drawn beside the tracked one -- index.html is left
    untouched).

    The default is the simulated sample. The recorded 29-Sep outdoor session
    (not in the repo; pass it with --log) is where the 3.6 m and 4.0 m
    closure figures come from: run 4 walked 174.5 m, run 5 walked 160.6 m.

CONFIGURATIONS
    --inertial-only   satellite correction switched off entirely
                      (gps_trust_alpha = 0). THIS is the configuration that
                      produced 3.6 m and 4.0 m. Use it for the video.
    --bounded         server.py's shipped defaults: 5% correction weight,
                      both gates armed.
    --ungated         5% weight, gates removed -- what an ordinary
                      implementation does.
    (no flag)         whatever server.py's CONFIG says right now.
"""

import argparse
import csv
import functools
import queue
import sys
import threading
import time as _real_time
from datetime import datetime
from pathlib import Path

print = functools.partial(print, flush=True)   # output must survive a kill

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

DEFAULT_LOG = HERE / "sample" / "raw_simulated.csv"
REPLAY_PAGE = HERE / "static" / "index_replay.html"


# ---------------------------------------------------------------------------
#  Simulated clock.  Everything server.py asks the time gets the log's time.
# ---------------------------------------------------------------------------
class SimClock:
    """Stands in for the `time` module inside server.py's namespace.

       time() returns the timestamp of the packet being processed; everything
       else (sleep, monotonic, strftime...) falls through to the real module."""

    def __init__(self, real):
        self._real = real
        self.now = real.time()

    def time(self):
        return self.now

    def __getattr__(self, name):
        return getattr(self._real, name)


# ---------------------------------------------------------------------------
#  Log reading
# ---------------------------------------------------------------------------
def epoch_of(iso: str) -> float:
    return datetime.fromisoformat(iso).timestamp()


def read_rows(path: Path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def run_window(log_path: Path, run_no: int):
    """Start and end epoch of one trial, from the session's runs_*.csv."""
    runs_path = log_path.parent / log_path.name.replace("raw_", "runs_", 1)
    if not runs_path.exists():
        sys.exit(f"No run-marker file beside the log: {runs_path}\n"
                 f"Drop --run to replay the whole session.")
    start = end = None
    for row in read_rows(runs_path):
        try:
            if int(row["run"]) != run_no:
                continue
        except (ValueError, KeyError):
            continue
        if row["event"] == "start":
            start = epoch_of(row["iso_time"])
        elif row["event"] == "end":
            end = epoch_of(row["iso_time"])
    if start is None:
        sys.exit(f"Run {run_no} has no start marker in {runs_path.name}.")
    if end is None:
        print(f"[replay] run {run_no} has no end marker -- playing to the end "
              f"of the session.")
    return start, end


def to_packet(row):
    """One CSV row -> the dict shape server.handle_raw expects. Same mapping
       as server.replay(), kept in step with the raw log header."""
    def num(key, default=0.0):
        try:
            return float(row[key])
        except (KeyError, ValueError, TypeError):
            return default

    return {
        "node": int(num("node", 1)),
        "seq": int(num("seq")),
        "lat": num("lat"),
        "lng": num("lng"),
        "alt": int(num("alt")),
        "gps_speed": num("gps_speed"),
        "gps_course": num("gps_course"),
        "imu_heading": num("imu_heading"),
        "mag_heading": num("mag_heading"),
        "yaw_rate": num("yaw_rate"),
        "accel_peak_mg": int(num("accel_peak_mg")),
        "linacc_peak_mg": int(num("linacc_peak_mg")),
        "steps": int(num("steps")),
        "sats": int(num("sats")),
        "hdop": num("hdop", 99.9),
        "fix": int(num("fix")),
        "gps_age": num("gps_age"),
        "cal": [int(num("cal_sys")), int(num("cal_gyro")),
                int(num("cal_accel")), int(num("cal_mag"))],
        "rssi": num("rssi"),
        "snr": num("snr"),
    }


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="Replay a raw log onto the live dashboard.")
    ap.add_argument("--log", default=str(DEFAULT_LOG),
                    help="raw_*.csv to replay (default: the simulated sample)")
    ap.add_argument("--run", type=int, default=None,
                    help="replay only this trial, using the session's runs_*.csv")
    ap.add_argument("--node", type=int, default=None,
                    help="replay only this node (default: every node in the log)")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="playback multiplier; 1.0 = the real duration of the walk")
    ap.add_argument("--compress-still", type=float, default=1.0,
                    metavar="N",
                    help="play stretches where the node reports NOT MOVING N times "
                         "faster than the walking stretches. Every packet is still "
                         "processed and every step still counted, so the closure "
                         "figure does not change -- only how long you watch the "
                         "pauses. Label the clip accordingly.")
    ap.add_argument("--loop", action="store_true",
                    help="restart the replay when it finishes")
    ap.add_argument("--arm", action="store_true",
                    help="feed one packet so the node appears, then HOLD. Set the "
                         "ground truth and heading with the usual commands (p, h, "
                         "f, o) or on the map, then type 'go' or press START "
                         "REPLAY on the page.")
    ap.add_argument("--wait", action="store_true",
                    help="hold until a browser connects, so recording catches packet 1")
    ap.add_argument("--countdown", type=float, default=3.0,
                    help="seconds between a viewer connecting and the first packet")
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--verbose", action="store_true",
                    help="one decision line per packet, as server.py --verbose")
    ap.add_argument("--exit-when-done", action="store_true",
                    help="print the numbers and quit instead of holding the page")

    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--inertial-only", action="store_true",
                      help="no satellite correction at all (the 3.6 m / 4.0 m config)")
    mode.add_argument("--bounded", action="store_true",
                      help="5%% correction weight with both gates armed")
    mode.add_argument("--ungated", action="store_true",
                      help="5%% correction weight, gates removed")
    args = ap.parse_args()

    log_path = Path(args.log).expanduser()
    if not log_path.is_absolute():
        log_path = (HERE / log_path).resolve()
    if not log_path.exists():
        sys.exit(f"No such log: {log_path}")

    if not REPLAY_PAGE.exists():
        print(f"[replay] {REPLAY_PAGE.name} is missing -- run "
              f"'python3 make_replay_dashboard.py' first to build it.\n"
              f"[replay] continuing; / will serve the normal dashboard, which "
              f"does not draw the satellite track.")

    # --- import the real server, then take over its clock ------------------
    import server

    clock = SimClock(_real_time)
    server.time = clock
    server.VERBOSE = args.verbose

    if args.inertial_only:
        server.CONFIG["nav_mode"] = "dr_primary"
        server.CONFIG["gps_trust_alpha"] = 0.0
        label = "inertial only (satellite correction off)"
    elif args.bounded:
        server.CONFIG["nav_mode"] = "dr_primary"
        server.CONFIG["gps_trust_alpha"] = 0.05
        server.CONFIG["gps_max_mps"] = 4.0
        server.CONFIG["gps_max_disagree_m"] = 20.0
        label = "bounded correction (5% weight, both gates)"
    elif args.ungated:
        server.CONFIG["nav_mode"] = "dr_primary"
        server.CONFIG["gps_trust_alpha"] = 0.05
        server.CONFIG["gps_max_mps"] = 1e9
        server.CONFIG["gps_max_disagree_m"] = 1e9
        label = "unbounded correction (5% weight, no gates)"
    else:
        label = (f"server.py defaults "
                 f"(alpha {server.CONFIG['gps_trust_alpha']}, "
                 f"speed gate {server.CONFIG['gps_max_mps']} m/s, "
                 f"disagree gate {server.CONFIG['gps_max_disagree_m']} m)")

    # --- serve the replay page beside the normal dashboard -----------------
    from fastapi.responses import FileResponse

    start_event = threading.Event()

    @server.app.get("/replay")
    async def replay_index():
        if REPLAY_PAGE.exists():
            return FileResponse(REPLAY_PAGE)
        return FileResponse(HERE / "static" / "index.html")

    @server.app.post("/replay/start")
    async def replay_start():
        """The START REPLAY button on the page. Same effect as typing 'go'."""
        armed = not start_event.is_set()
        start_event.set()
        return {"started": armed}

    @server.app.get("/replay/armed")
    async def replay_armed():
        return {"armed": bool(args.arm) and not start_event.is_set()}

    # --- select the packets ------------------------------------------------
    rows = read_rows(log_path)
    if not rows:
        sys.exit(f"{log_path.name} has no data rows.")

    if args.run is not None:
        t0, t1 = run_window(log_path, args.run)
        rows = [r for r in rows
                if t0 <= epoch_of(r["iso_time"]) <= (t1 if t1 else float("inf"))]
    if args.node is not None:
        rows = [r for r in rows if int(float(r["node"])) == args.node]
    if not rows:
        sys.exit("Nothing left to replay after filtering. Check --run / --node.")

    stamps = [epoch_of(r["iso_time"]) for r in rows]
    span = stamps[-1] - stamps[0]

    print(f"\nLog         : {log_path.name}")
    print(f"Trial       : {'run ' + str(args.run) if args.run else 'whole session'}")
    print(f"Packets     : {len(rows)}   spanning {span:.0f} s of walking")
    print(f"Playback    : {args.speed}x  ->  about {span / max(args.speed, 1e-6):.0f} s on screen")
    print(f"Mode        : {label}")
    print(f"Dashboard   : http://localhost:{args.http_port}/replay")
    print(f"New raw log : {server.hub.raw_path.name}  (this replay's own output)\n")

    # --- bring the web server up -------------------------------------------
    import uvicorn

    config = uvicorn.Config(server.app, host=args.host, port=args.http_port,
                            log_level="warning")
    uvicorn_server = uvicorn.Server(config)
    threading.Thread(target=uvicorn_server.run, daemon=True).start()

    for _ in range(200):                       # wait for the event loop
        if server.hub.loop is not None:
            break
        _real_time.sleep(0.05)
    server.hub.started = stamps[0]

    # server.keyboard_loop() reads with input(). Feeding it from a queue
    # instead of the real stdin lets every one of its commands keep working
    # while this driver watches the same keyboard for 'go'. Module globals are
    # consulted before builtins, so assigning server.input is enough.
    cmd_q: "queue.Queue[str]" = queue.Queue()
    server.input = lambda *a, **k: cmd_q.get()

    def stdin_reader():
        for line in sys.stdin:
            word = line.strip()
            if word.lower() in ("go", "start", "begin"):
                if start_event.is_set():
                    print("Already running.")
                else:
                    start_event.set()
            else:
                cmd_q.put(word)

    threading.Thread(target=stdin_reader, daemon=True).start()
    threading.Thread(target=server.keyboard_loop, daemon=True).start()

    if args.arm:
        # One packet, so the node exists on the map and has a position to
        # measure a click against. Nothing else is fed until you say go.
        clock.now = stamps[0]
        server.handle_raw(to_packet(rows[0]))
        print("=" * 68)
        print("ARMED -- one packet fed, nothing is moving yet.")
        print("=" * 68)
        print("Set the start position and heading, then start the replay:")
        print("  1. click your true start point on the map")
        print("  2. type  p        put the node on that point (also zeroes steps)")
        print("     or    o        keep the node where it is, shift GPS to the point")
        print("  3. type  h 90     heading for all nodes, in degrees")
        print("     or    f        take the heading from a second clicked point")
        print("  4. type  go       (or press START REPLAY on the page)")
        print()
        print("Every other command from the list above still works here.")
        print("NOTE 'r' is your reset-steps command, so the replay starts on 'go'.")
        print("=" * 68, flush=True)

        def preview_setup():
            """Mirror hand-set position and heading onto the page while armed.

               'p', 'o', 'h' and 'f' change the node state and the heading
               offset directly -- none of them sends a fix, so the marker would
               sit wherever the arming packet put it until the replay started,
               and you would be setting things blind. This re-sends the last
               record with the current position and heading patched in, at 4 Hz,
               so what you set is what you see before you press go. It runs only
               while armed and touches no logic: the replay itself overwrites
               these fields from the first packet onward."""
            seen = {}
            while not start_event.is_set():
                for node, st in list(server.hub.nodes.items()):
                    rec = server.hub.latest.get(node)
                    if rec is None or st.lat is None or st.lng is None:
                        continue
                    offset = server.heading_offset_for(node)
                    state = (round(st.lat, 7), round(st.lng, 7), round(offset, 1))
                    if seen.get(node) == state:
                        continue
                    moved = node in seen and seen[node][:2] != state[:2]
                    seen[node] = state

                    rec = dict(rec)
                    rec["lat"], rec["lng"] = state[0], state[1]
                    rec["heading_offset"] = state[2]
                    rec["heading_corrected"] = (
                        (rec.get("heading") or 0.0) + offset) % 360.0
                    rec["steps"] = st.rel_steps
                    server.hub.latest[node] = rec

                    if moved:
                        # otherwise the trail draws a line from the arming
                        # position to the point just set
                        server.hub.push({"type": "clear_trails"})
                    server.hub.push(rec)
                _real_time.sleep(0.25)

        threading.Thread(target=preview_setup, daemon=True).start()

        start_event.wait()
        print("\nStarting.\n")

    if args.wait:
        print("Waiting for a browser to connect "
              f"(http://localhost:{args.http_port}/replay) -- Ctrl-C to give up.")
        while not server.hub.clients:
            _real_time.sleep(0.2)
        print(f"Viewer connected. Starting in {args.countdown:.0f} s -- "
              f"start your screen recording now.")
        _real_time.sleep(args.countdown)

    # --- replay -------------------------------------------------------------
    try:
        while True:
            server.hub.push({"type": "clear_trails"})
            server.hub.push({"type": "status",
                             "msg": f"replay: {log_path.name}"
                                    f"{' run ' + str(args.run) if args.run else ''}"
                                    f" at {args.speed}x"
                                    f"{', pauses ' + format(args.compress_still, 'g') + 'x faster' if args.compress_still > 1.0 else ''}"
                                    f" -- {label}"})
            if not args.arm:
                # A fresh pass starts from nothing. When armed we must NOT do
                # this: the node state holds the start position and heading
                # offset that were just set by hand, and clearing it throws
                # them away.
                for node in list(server.hub.nodes):
                    del server.hub.nodes[node]
                server.hub.latest.clear()
            _real_time.sleep(0.3)

            first_tracked = {}
            last_tracked = {}
            first_sat = {}
            last_sat = {}
            wall_start = _real_time.monotonic()

            # Scheduling is incremental rather than absolute, so the still
            # stretches can be played faster than the walking ones. NOTE this
            # changes only the wall-clock wait between packets: clock.now is
            # always the packet's own logged timestamp, so every gate, the
            # cadence window and the step count see the walk exactly as it
            # happened. The result is identical with or without compression.
            due = 0.0
            prev_stamp = stamps[0]
            moving_now = True
            still_s = 0.0
            saved_s = 0.0

            play_rows, play_stamps = rows, stamps
            if args.arm:
                play_rows, play_stamps = rows[1:], stamps[1:]   # 0 fed at arming
                # The arming packet carried a real satellite fix, so count it
                # as the satellite track's start or that closure reads a few
                # centimetres off. The TRACKED start is deliberately NOT seeded
                # here: it must be wherever the start position was just set to,
                # which is the first replayed packet's output, not this one's.
                for n, armed_out in server.hub.latest.items():
                    rl0, rg0 = armed_out.get("raw_lat"), armed_out.get("raw_lng")
                    if rl0 and rg0 and not (rl0 == 0 and rg0 == 0):
                        first_sat.setdefault(n, (rl0, rg0))

            for row, stamp in zip(play_rows, play_stamps):
                gap = stamp - prev_stamp
                prev_stamp = stamp

                still = (not moving_now) and args.compress_still > 1.0
                factor = args.speed * (args.compress_still if still else 1.0)
                due += gap / max(factor, 1e-6)
                if still:
                    still_s += gap
                    saved_s += gap / max(args.speed, 1e-6) - gap / max(factor, 1e-6)

                lag = due - (_real_time.monotonic() - wall_start)
                if lag > 0:
                    _real_time.sleep(lag)

                clock.now = stamp                 # the logic's view of "now"
                packet = to_packet(row)
                server.handle_raw(packet)

                out = server.hub.latest.get(packet["node"])
                if out:
                    moving_now = bool(out.get("moving"))
                    n = packet["node"]
                    if out.get("lat") and out.get("lng"):
                        first_tracked.setdefault(n, (out["lat"], out["lng"]))
                        last_tracked[n] = (out["lat"], out["lng"])
                    rl, rg = out.get("raw_lat"), out.get("raw_lng")
                    if rl and rg and not (rl == 0 and rg == 0):
                        first_sat.setdefault(n, (rl, rg))
                        last_sat[n] = (rl, rg)

            # --- the numbers this pass produced -----------------------------
            print("\n" + "=" * 68)
            print(f"REPLAY COMPLETE  --  {label}")
            print("=" * 68)
            for n in sorted(last_tracked):
                line = f"N{n}  "
                if n in first_tracked:
                    d = server.dist_m(*first_tracked[n], *last_tracked[n])
                    line += f"tracked closure {d:6.2f} m"
                if n in first_sat and n in last_sat:
                    ds = server.dist_m(*first_sat[n], *last_sat[n])
                    line += f"   satellite-only closure {ds:6.2f} m"
                st = server.hub.latest.get(n, {})
                line += (f"   steps {st.get('steps', 0)}"
                         f"   fixes rejected {st.get('rejected', 0)}")
                print(line)
            if args.compress_still > 1.0:
                print(f"\nStationary stretches: {still_s:.0f} s of the walk, played "
                      f"{args.compress_still:g}x faster than the walking stretches "
                      f"({saved_s:.0f} s less screen time).")
                print("Every packet was processed and every step counted -- the "
                      "closure figures above are unchanged by this.")

            print("\nClosure is start-to-end straight-line distance, which is the")
            print("true error only on an out-and-back route (runs 4 and 5).")
            print("=" * 68 + "\n")

            if not args.loop or args.arm:
                break

        if args.exit_when_done:
            return

        print("Dashboard still serving -- the final frame stays on screen.")
        print("Ctrl-C when you have the footage.")
        while True:
            _real_time.sleep(1)

    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
