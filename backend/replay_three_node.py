#!/usr/bin/env python3
"""
replay_three_node.py  --  replay the recorded THREE-NODE walking leg on the
                          dashboard, with satellite correction switched off.

WHAT THIS IS
    On 23 August all three nodes were carried on one radio channel and walked
    together. That session is raw_20260823_094617.csv, and between t+10m30s and
    t+12m40s all three accumulate steps at once -- the concurrent three-node
    leg the trial report refers to.

    Only node 1 held a satellite fix that day; nodes 2 and 3 logged none at
    all. On the dashboard a node with no fix has no position to start from, so
    without a start mark two of the three would never appear on the map.

    The operator command for exactly this situation is 'p': it places every
    node on one marked point and zeroes their steps, after which each node's
    own steps and heading carry it away from that mark. This script does that
    same thing automatically, using node 1's own recorded satellite fix as the
    mark, so the figure can be produced without typing into the replay.

    NOTHING IS SYNTHESISED. Every step, heading and packet is the recorded
    telemetry of that walk. The one operator input is the shared start mark,
    which is node 1's own logged fix. The three tracks separate purely because
    the three nodes recorded different steps and different headings.

    State this in any caption: a replay of the recorded three-node leg, all
    three nodes started from one marked point, satellite correction off.

USAGE
    python3 replay_three_node.py --log logs/raw_20260823_094617.csv --speed 3 --wait
    open http://localhost:8001/replay
"""

import argparse
import functools
import sys
import threading
import time as _real_time
from pathlib import Path

print = functools.partial(print, flush=True)

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

REPLAY_PAGE = HERE / "static" / "index_replay.html"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True,
                    help="recorded three-node raw_*.csv (raw_20260823_094617.csv "
                         "is not in the repo)")
    ap.add_argument("--from-s", type=float, default=630.0,
                    help="seconds after the session start to begin (default: "
                         "the concurrent three-node leg)")
    ap.add_argument("--to-s", type=float, default=765.0)
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--wait", action="store_true",
                    help="hold until a browser connects")
    ap.add_argument("--countdown", type=float, default=2.0)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--http-port", type=int, default=8001)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()

    import replay_dashboard as R
    import server

    clock = R.SimClock(_real_time)
    server.time = clock
    server.VERBOSE = False
    server.CONFIG["mag_watch"] = False
    # satellite correction off: the configuration the trial figures come from
    server.CONFIG["nav_mode"] = "dr_primary"
    server.CONFIG["gps_trust_alpha"] = 0.0

    log_path = Path(args.log)
    rows = R.read_rows(log_path)
    t0 = R.epoch_of(rows[0]["iso_time"])
    rows = [r for r in rows
            if args.from_s <= R.epoch_of(r["iso_time"]) - t0 <= args.to_s]
    if not rows:
        sys.exit("No packets in that window.")
    stamps = [R.epoch_of(r["iso_time"]) for r in rows]

    # the shared start mark: node 1's own first valid fix inside the window
    mark = None
    for r in rows:
        if int(float(r["node"])) == 1 and float(r["lat"]):
            mark = (float(r["lat"]), float(r["lng"]))
            break
    if mark is None:
        sys.exit("No node-1 fix in this window to use as the start mark.")

    from fastapi.responses import FileResponse

    @server.app.get("/replay")
    async def replay_index():
        return FileResponse(REPLAY_PAGE if REPLAY_PAGE.exists()
                            else HERE / "static" / "index.html")

    @server.app.get("/replay/armed")
    async def replay_armed():
        return {"armed": False}

    steps_in = {}
    for r in rows:
        n = int(float(r["node"]))
        steps_in.setdefault(n, [0, 0])
        steps_in[n][1] = int(float(r["steps"]))
        if steps_in[n][0] == 0:
            steps_in[n][0] = int(float(r["steps"]))

    print()
    print("=" * 72)
    print("  RECORDED three-node leg  --  real telemetry, nothing synthesised")
    print("=" * 72)
    print(f"  Log        : {log_path.name}")
    print(f"  Window     : t+{args.from_s:.0f}s to t+{args.to_s:.0f}s "
          f"({len(rows)} packets, {stamps[-1] - stamps[0]:.0f} s of walking)")
    print(f"  Start mark : {mark[0]:.6f}, {mark[1]:.6f}  "
          f"(node 1's own logged fix; all three nodes start here, as 'p' does)")
    for n in sorted(steps_in):
        a, b = steps_in[n]
        print(f"  N{n} recorded steps over the leg: {b - a}")
    print(f"  Satellite  : correction off (gps_trust_alpha = 0)")
    print(f"  Dashboard  : http://localhost:{args.http_port}/replay")
    print("=" * 72)
    print()

    import uvicorn
    config = uvicorn.Config(server.app, host=args.host, port=args.http_port,
                            log_level="warning")
    threading.Thread(target=uvicorn.Server(config).run, daemon=True).start()
    for _ in range(200):
        if server.hub.loop is not None:
            break
        _real_time.sleep(0.05)
    server.hub.started = stamps[0]

    server.input = lambda *a, **k: _real_time.sleep(3600) or ""
    threading.Thread(target=server.keyboard_loop, daemon=True).start()

    if args.wait:
        print(f"Waiting for a browser "
              f"(http://localhost:{args.http_port}/replay) -- Ctrl-C to stop.")
        while not server.hub.clients:
            _real_time.sleep(0.2)
        print(f"Viewer connected. Starting in {args.countdown:.0f} s.")
        _real_time.sleep(args.countdown)

    try:
        while True:
            server.hub.push({"type": "clear_trails"})
            for node in list(server.hub.nodes):
                del server.hub.nodes[node]
            server.hub.latest.clear()
            _real_time.sleep(0.3)

            placed = set()
            wall = _real_time.monotonic()
            for row, stamp in zip(rows, stamps):
                lag = (stamp - stamps[0]) / max(args.speed, 1e-6) \
                      - (_real_time.monotonic() - wall)
                if lag > 0:
                    _real_time.sleep(lag)
                clock.now = stamp
                packet = R.to_packet(row)
                server.handle_raw(packet)

                # the 'p' action, applied once per node as it first appears:
                # a node with no satellite fix of its own starts on the mark
                st = server.hub.nodes.get(packet["node"])
                if st is not None and packet["node"] not in placed:
                    placed.add(packet["node"])
                    if st.lat is None:
                        st.lat, st.lng = mark
                        st.reset_steps()
                        print(f"  N{packet['node']}: no fix of its own -- "
                              f"started on the mark")

            print("\n" + "=" * 72)
            print("LEG COMPLETE")
            for n in sorted(server.hub.latest):
                o = server.hub.latest[n]
                print(f"  N{n}  steps {o['steps']:4}   "
                      f"dead-reckoned {o['dr_travelled']:6.1f} m   "
                      f"mode {o['src']}   rssi {o['rssi']}")
            print("=" * 72 + "\n")
            if not args.loop:
                break

        print("Dashboard still serving. Ctrl-C when you have the screenshot.")
        while True:
            _real_time.sleep(1)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
