#!/usr/bin/env python3
"""
============================================================================
 SQUAD TRACKER BACKEND  v5  --  IMU-gated, with a TURN GATE on step counting
============================================================================
 v5 adds an optional adaptive stride length (off by default, see CONFIG).

 WHAT CHANGED IN v4, and why. Both changes come out of the 23-Aug log
 (raw_20260823_100258.csv), reconstructed leg by leg from the heading trace.

 ------------------------------------------------------------------------
 1. TURN GATE ON STEPS  (the whole of the step over-count)
 ------------------------------------------------------------------------
 Node 1's walk in that log breaks down like this:

     straight leg 1   04:35:16-26   hdg 282 -> 235      17 steps
     TURN             04:35:27-30   hdg 235 -> 49       3 steps   <-- spurious
     straight leg 2   04:35:31-37   hdg  46 -> 91       11 steps
     TURN             04:35:38-39   hdg  91 -> 268      2 steps   <-- spurious
                                                        --------
                                                        33 counted

 The two walking legs total 28 steps, which is exactly what was actually
 walked. EVERY ONE of the 5 extra steps was produced by the two 180 turns.
 The detector is not over-counting gait at all.

 The node's STEP_MAX_YAW_DPS gate failed for two separate reasons:

   (a) It tested the INSTANTANEOUS yaw rate. A turn ramps 0 -> 90 -> 0, and
       the tail-off is genuinely below 45 deg/s for hundreds of milliseconds
       while the body is still rotating. Steps fired there.
         04:35:30  net rotation -37.6 deg/s, sampled yaw only -32.5  -> 2 steps
         04:35:39  net rotation -109.1 deg/s, sampled yaw only  -5.2 -> 1 step

   (b) Aborting an in-progress peak did not refresh the debounce, so a single
       sub-threshold sample in the middle of a fast turn was enough to open
       the gate and complete a step.
         04:35:38  sampled yaw -170.8 deg/s  -> 1 step counted anyway

 The fix here is a second, independent line of defence that needs no
 reflashing: reject the step delta on any packet where the heading moved more
 than turn_gate_deg since the previous packet. Packets arrive at 1 Hz, so
 that is rotation-per-second.

 THE SEPARATION IN THE MEASURED DATA IS CLEAN:
     largest heading change on any STRAIGHT-leg packet :  16.4 deg
     smallest heading change on any TURN packet        :  34.4 deg
 A 25 deg threshold sits with better than 1.5x margin on both sides.
 Simulated across all three nodes in that log:
     N1  33 -> 28   (5 removed)
     N2  36 -> 31   (5 removed)
     N3  56 -> 52   (4 removed)

 CAVEAT, stated plainly: this also suppresses genuine steps taken WHILE
 turning, so a continuously curved path will under-count. For the
 straight-turn-straight test protocol that is the right trade. The v20
 firmware carries the better version of this (hysteresis + hold-off, so only
 the rotation-dominated part is blanked). Set "turn_gate_enable": False if
 you are running v20 firmware and want the node's gate to be the only one.

 ------------------------------------------------------------------------
 2. MAGNETOMETER DISTURBANCE WATCH
 ------------------------------------------------------------------------
 In the same log, on all three nodes, cal_sys and cal_mag drop at the exact
 packet where linear acceleration crosses from ~40 mg to ~290 mg -- i.e. the
 moment walking starts, not after a fixed time and not at a particular place.

     N1  cal 3:3:1:3 for 126 packets, then at linacc 290 mg -> 1:3:1:3
         two packets later, at linacc 317 mg -> 2:3:1:2, and mag never
         returned to 3 for the rest of the run.

 A calibration status drop is the BNO055 saying the magnetic field it is
 measuring is no longer consistent with the field it was calibrated against.
 A field that changes when you START MOVING is coming from something on the
 rig, not from the environment. The backend now flags these transitions so
 they appear in the terminal instead of being buried in the CSV.

 NOTE ON cal_accel: it reads 1 on N1 and 0 on N2/N3 for every single packet.
 That is not a fault and not a drop -- it starts there. After restoring
 offsets from EEPROM the BNO055 only raises the accel status when it observes
 the device AT REST in several distinct orientations, which never happens
 during a walk. Bit 7 of cal_sys ("restored") is set on every packet, so the
 offsets are genuinely loaded. Ignore that digit.

 Run:     python3 server.py --port /dev/cu.usbserial-0001 --verbose
 Replay:  python3 server.py --replay sample/raw_simulated.csv
============================================================================
"""

import argparse
import asyncio
import csv
import json
import math
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Optional, Set

import serial
import serial.tools.list_ports
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse
import uvicorn

HERE = Path(__file__).parent
STATIC_DIR = HERE / "static"
LOG_DIR = HERE / "logs"
LOG_DIR.mkdir(exist_ok=True)
BAUD = 115200

# ===========================================================================
#  CONFIG -- every number here is justified by the measured log
# ===========================================================================
CONFIG = {
    # ---- MOTION: from IMU linear acceleration (gravity removed) --------
    # measured: still median 8 mg / walking median 277 mg  => 35x apart.
    # 3-packet smoothing + a 100 mg threshold gave ZERO false moves over
    # 166 stationary packets while still catching 95% of walking packets.
    "linacc_smooth_n":  3,      # packets in the moving average
    "linacc_go_mg":     100,    # smoothed linacc at/above this = moving
    "linacc_stop_mg":   45,     # smoothed linacc below this = stopped
    "go_confirm":       2,      # consecutive packets above go threshold (~2 s)
    "stop_confirm":     2,      # consecutive packets below stop (~2 s, was 4)

    # ---- TURN GATE ON STEPS  (new in v4) --------------------------------
    # Reject the step delta on any packet where the heading moved more than
    # turn_gate_deg since the previous packet. See the header for the full
    # derivation; the measured separation was 16.4 deg (worst straight-leg
    # packet) versus 34.4 deg (best turn packet), so 25 sits in the middle.
    #
    # Set turn_gate_enable False if you are running v20 firmware and want the
    # node-side gate (hysteresis + hold-off) to be the only one. Running both
    # is harmless -- the node removes the steps first and this finds nothing
    # left to remove -- but the node's version is gentler on curved walking.
    "turn_gate_enable":  True,
    "turn_gate_deg":     25.0,

    # A packet gap this long makes the heading delta meaningless (the node was
    # off air, so the "one second of rotation" assumption breaks). Skip the
    # gate rather than guess.
    "turn_gate_max_dt":  2.5,   # seconds between packets

    # ---- MAGNETOMETER DISTURBANCE WATCH (new in v4) ---------------------
    # Print a line when cal_mag or cal_sys changes, so a disturbance shows up
    # live instead of only in the CSV afterwards.
    "mag_watch":         True,

    # ---- GPS speed is ADVISORY ONLY -----------------------------------
    # This receiver reported 16.75 m/s while stationary, so speed can never
    # start motion on its own. It may only *support* the IMU.
    "use_gps_speed_hint": False,
    "speed_hint_mps":     1.0,

    # ---- stationary freeze --------------------------------------------
    "settle_fixes":    5,      # fixes averaged (median) after stopping, then FREEZE

    # ---- re-settle when the GPS fix gets materially better -------------
    "resettle_extra_sats": 2,     # +this many satellites vs at lock time
    "resettle_hdop_ratio": 0.75,  # or HDOP drops to this fraction of lock value

    # ---- moving smoothing ---------------------------------------------
    "ema_alpha":       0.60,
    "max_jump_m":      40.0,

    # ---- GPS quality ---------------------------------------------------
    "min_sats":        4,
    "max_hdop":        6.0,
    "gps_stale_s":     3.0,

    # ---- NAVIGATION MODE ------------------------------------------------
    #  "dr_primary"  : dead reckoning drives the position at all times. GPS is
    #                  only ever a slow correction, and only when it is
    #                  plausible.
    #  "gps_primary" : the older behaviour. GPS drives position when available,
    #                  DR only fills in when GPS is lost entirely.
    "nav_mode":        "dr_primary",

    # How hard GPS is allowed to pull the inertial estimate, per fix.
    "gps_trust_alpha": 0.05,

    # A fix implying movement faster than this since the previous fix is
    # physically impossible on foot and is discarded outright.
    "gps_max_mps":     4.0,

    # Even a plausible fix is ignored if it disagrees with the inertial
    # estimate by more than this.
    "gps_max_disagree_m": 20.0,

    # ---- dead reckoning -------------------------------------------------
    "dr_enable":       True,
    "dr_after_s":      3.0,    # GPS gone this long -> start dead reckoning
    "stride_m":        0.688,  # MEASURED: 5.5 m / 8 steps
    "dr_max_mps":      2.0,
    "dr_require_mag_cal": 2,   # cal_mag must be >= this (0-3) to dead reckon
    "dr_max_total_m":    500,  # cap per DR run

    # ---- ADAPTIVE STRIDE LENGTH  (new in v5) ----------------------------
    #  "fixed"    : every step is worth exactly stride_m. This is what v4 did
    #               and it stays the default, so upgrading changes nothing
    #               until you ask it to.
    #  "adaptive" : each step is worth stride_m scaled by how fast and how
    #               hard you are walking.
    #
    #  WHY. stride_m = 0.688 was measured on one walk at one pace. Real stride
    #  grows with cadence -- walk faster and each step covers more ground --
    #  and it grows with how hard the foot strikes. A fixed value is therefore
    #  right at exactly one speed and wrong everywhere else, and the error is
    #  systematic, so it accumulates instead of averaging out.
    #
    #  THE MODEL, and its honest limits. The literature model here is
    #  Weinberg's, stride ~ (a_max - a_min)^(1/4). We cannot run Weinberg,
    #  because the node reports only linAccPeakMg -- the peak -- and never the
    #  trough, so (a_max - a_min) is not available without a firmware change.
    #  What we use instead is a linear-in-cadence term (well supported for
    #  normal walking) plus a cube-root-of-peak-acceleration term (Kim's model,
    #  which normally uses mean |a|; peak is a monotonic stand-in, not the same
    #  quantity). Both terms are expressed as a RATIO against the reference
    #  walk, so with the defaults below and a walk at the reference pace the
    #  scale comes out at 1.000 and you get the old fixed behaviour back.
    #
    #  Expect this to help most when the pace varies during a run, and to do
    #  nothing at all if you always walk at the same speed you calibrated at.
    "stride_model":       "fixed",   # "fixed" | "adaptive"

    # The reference walk. cadence_ref is steps per second and peak_ref_mg is
    # the typical linacc_peak_mg, both measured on the SAME walk that gave
    # stride_m. The defaults are taken from this project's logs (walking
    # median linacc 277 mg; 450 ms debounce with a true rate near 1.4/s), but
    # they are estimates from separate sessions, not one paired measurement.
    # Press 'S' during a measured walk to set them properly.
    # Seconds of history used to measure cadence. Long enough that the 1 Hz
    # integer step count resolves the rate properly, short enough to follow a
    # real change of pace. 5 s covers about 7 steps at a normal walk.
    "stride_cadence_win_s": 5.0,

    "stride_cadence_ref":  1.40,     # steps/s on the reference walk
    "stride_peak_ref_mg":  280.0,    # linacc_peak_mg on the reference walk

    # How much of the scaling each term is allowed to contribute. Setting both
    # to 0.0 makes "adaptive" behave exactly like "fixed".
    "stride_k_cadence":    0.35,
    "stride_k_accel":      0.25,

    # Hard bounds on the scale factor. A human stride does not halve or double
    # between steps; these stop one noisy packet from throwing the position.
    "stride_min_ratio":    0.65,     # 0.45 m with stride_m = 0.688
    "stride_max_ratio":    1.45,     # 1.00 m with stride_m = 0.688
}

M_PER_DEG = 111320.0
VERBOSE = False

DENY_GPS = False

# ---------------------------------------------------------------------------
#  DATUM OFFSET  (single-point differential correction)
# ---------------------------------------------------------------------------
DATUM_OFFSET = None          # (dlat, dlng) subtracted from every GPS fix
LAST_CLICK   = None          # most recent ground-truth click
ORIGIN       = None          # (lat,lng) the node was pinned to
ORIGIN_BRG   = None          # true bearing set at that origin

# ---------------------------------------------------------------------------
#  HEADING OFFSET -- ONE PER NODE, NOT ONE FOR THE WHOLE SQUAD.
# ---------------------------------------------------------------------------
HEADING_OFFSETS: Dict[int, float] = {}


def heading_offset_for(node) -> float:
    """The heading correction for one node. Unset nodes get 0.0, meaning the
       raw IMU heading is used untouched -- never another node's offset."""
    try:
        return HEADING_OFFSETS.get(int(node), 0.0)
    except (TypeError, ValueError):
        return 0.0


def set_heading_offset(node, value) -> None:
    HEADING_OFFSETS[int(node)] = float(value) % 360.0


def wrap180(deg: float) -> float:
    """Signed shortest angular difference, -180..+180."""
    return (deg + 180.0) % 360.0 - 180.0


def bearing_deg(lat1, lng1, lat2, lng2) -> float:
    """Compass bearing from point 1 to point 2, degrees clockwise from north."""
    dlng = math.radians(lng2 - lng1)
    y = math.sin(dlng) * math.cos(math.radians(lat2))
    x = (math.cos(math.radians(lat1)) * math.sin(math.radians(lat2))
         - math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.cos(dlng))
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def dist_m(lat1, lng1, lat2, lng2) -> float:
    x = (lng2 - lng1) * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(x, lat2 - lat1) * M_PER_DEG


class NodeState:
    """Position engine for one node."""

    def __init__(self, node_id: int):
        self.node = node_id

        self.lat: Optional[float] = None
        self.lng: Optional[float] = None
        self.mode = "init"            # held | gps | dr

        self.moving = False
        self.go_votes = 0
        self.stop_votes = 0
        self.speed = 0.0

        # IMU motion detection (the reliable signal)
        self.linacc_buf = []          # recent linacc_peak_mg values
        self.linacc_sm = 0.0          # smoothed value

        # stationary freeze
        self.frozen: Optional[tuple] = None   # (lat,lng) once locked
        self.settle_buf: list = []
        self.lock_sats = 0                    # fix quality when we locked
        self.lock_hdop = 99.9
        self.resettles = 0

        # bookkeeping
        self.last_gps_ts = 0.0
        self.last_seq = None
        self.dropped = 0
        self.rejected = 0
        self.pkt_index = 0

        # ---- TURN GATE state (v4) ------------------------------------
        # prev_heading is the RAW IMU heading from the previous packet. The
        # gate is applied to the raw value deliberately: the per-node heading
        # offset is a constant, so it cancels in a difference, and using the
        # raw value means the gate works identically before and after
        # calibration.
        self.prev_heading: Optional[float] = None
        self.prev_hdg_ts = 0.0
        self.last_dhdg = 0.0          # signed rotation since the last packet
        self.steps_suppressed = 0     # steps thrown away by the turn gate
        self.turn_packets = 0         # packets classified as turning
        self._over_suppress_warned = False

        # step accounting. steps_kept is the gated count -- that is what the
        # dashboard shows and what dead reckoning integrates. The node's own
        # raw counter is passed through separately so the two can be compared.
        self.step_base = None
        self.steps_kept = 0
        self.rel_steps = 0

        # ---- magnetometer disturbance watch (v4) ---------------------
        self.prev_cal_mag: Optional[int] = None
        self.prev_cal_sys: Optional[int] = None
        self.mag_drops = 0

        self.gps_prev = None      # (lat,lng,ts) of the previous accepted fix

        # dr
        self.last_steps = None
        self.dr_steps = 0
        self.dr_travelled = 0.0
        self.dr_blocked = False

        # ---- ADAPTIVE STRIDE state (v5) ------------------------------
        # prev_step_ts is the time of the last packet that actually carried
        # steps, NOT the last packet. Cadence must be measured over the
        # interval that produced the steps; using every packet would divide
        # by the standing-still gaps and read the cadence far too low.
        self.prev_step_ts: Optional[float] = None
        self.cadence_win: list = []   # [(ts, dsteps)] over the rolling window
        self.last_cadence = 0.0       # steps/s over the rolling window
        self.last_stride = CONFIG["stride_m"]   # metres per step, last used
        # running mean of cadence and peak while stepping, for the 'S' command
        self._cal_cadence_sum = 0.0
        self._cal_peak_sum = 0.0
        self._cal_n = 0
        self._cal_steps = 0

    # ------------------------------------------------------------------
    def reset_steps(self):
        """Zero everything step-related. Used by 'r' and 'p'."""
        self.step_base = self.last_steps
        self.steps_kept = 0
        self.rel_steps = 0
        self.steps_suppressed = 0
        self.turn_packets = 0
        self._over_suppress_warned = False
        self.dr_steps = 0
        self.dr_travelled = 0.0
        # v5: 'sc' averages over the walk since the last reset, so 'r' and 'p'
        # must clear these or two different walks get mixed together.
        self.prev_step_ts = None
        self.cadence_win = []
        self._cal_cadence_sum = 0.0
        self._cal_peak_sum = 0.0
        self._cal_n = 0
        self._cal_steps = 0

    # ------------------------------------------------------------------
    def _stride_for(self, dsteps: int, now: float, lin_peak: float) -> float:
        """Metres per step for THIS packet.

        Returns CONFIG["stride_m"] unchanged when the model is "fixed", so the
        caller's arithmetic is identical to v4 unless adaptive is switched on.

        Called once per packet, and only when dsteps > 0. It has a side effect
        (it advances prev_step_ts and the calibration accumulators), so do not
        call it twice for the same packet.
        """
        base = CONFIG["stride_m"]

        # ---- CADENCE, measured over a ROLLING WINDOW, not one packet -----
        # Instantaneous cadence is unusable here. Packets arrive at 1 Hz and a
        # normal walking rate is around 1.4 steps/s, so dsteps is only ever 1
        # or 2 and the implied rate quantises to 1.0 or 2.0 -- a +/-40% error
        # on the very quantity the model depends on. Over a window of
        # stride_cadence_win_s seconds that same walk contributes 6-8 steps,
        # which resolves the rate to roughly +/-7%.
        self.cadence_win.append((now, dsteps))
        win = CONFIG["stride_cadence_win_s"]
        while len(self.cadence_win) > 1 and now - self.cadence_win[0][0] > win:
            self.cadence_win.pop(0)

        cadence = 0.0
        if len(self.cadence_win) >= 2:
            span = now - self.cadence_win[0][0]
            # Steps in the window EXCLUDING the oldest entry: that entry marks
            # the start of the interval, and its own steps were walked before
            # it, not during it.
            in_win = sum(d for _, d in self.cadence_win[1:])
            # Only trust the rate once the window has actually filled. A
            # half-full window reads low, and a cadence that reads low is
            # indistinguishable from genuinely walking slowly -- which would
            # shorten the stride for the first few seconds of every run.
            # Leaving it at 0.0 makes the model skip the term instead.
            if span >= 0.5 * win and span > 0.05:
                cadence = in_win / span
        self.last_cadence = cadence

        # Kept only so 'sc' can still tell whether stepping is continuous.
        self.prev_step_ts = now

        # Accumulate for the 'S' calibration command regardless of model, so
        # you can gather reference numbers while still running "fixed".
        if cadence > 0.0:
            self._cal_cadence_sum += cadence * dsteps
            self._cal_peak_sum += float(lin_peak) * dsteps
            self._cal_n += 1
            self._cal_steps += dsteps

        if CONFIG["stride_model"] != "adaptive":
            self.last_stride = base
            return base

        scale = 1.0

        # Cadence term. Skipped when cadence is unavailable (first stepping
        # packet of a run, or after a dropout) -- an unknown cadence must not
        # be treated as a slow one.
        c_ref = CONFIG["stride_cadence_ref"]
        if cadence > 0.0 and c_ref > 0.0:
            scale += CONFIG["stride_k_cadence"] * (cadence / c_ref - 1.0)

        # Acceleration term, cube root as in Kim's model.
        p_ref = CONFIG["stride_peak_ref_mg"]
        if lin_peak > 0.0 and p_ref > 0.0:
            scale += CONFIG["stride_k_accel"] * (
                (float(lin_peak) / p_ref) ** (1.0 / 3.0) - 1.0)

        scale = max(CONFIG["stride_min_ratio"],
                    min(CONFIG["stride_max_ratio"], scale))

        self.last_stride = base * scale
        return self.last_stride

    # ------------------------------------------------------------------
    def _turn_gate(self, raw_hdg, now, dsteps) -> int:
        """Return the step delta to actually use.

           Rotation between two consecutive packets is the discriminator. On
           the measured walk the worst straight-leg packet rotated 16.4 deg
           while the gentlest turn packet rotated 34.4 deg, so a threshold in
           between separates them with margin on both sides. Instantaneous
           gyro rate does NOT separate them -- that is precisely why the
           node's own gate leaked."""
        prev = self.prev_heading
        prev_ts = self.prev_hdg_ts
        self.prev_heading = raw_hdg
        self.prev_hdg_ts = now

        if prev is None or dsteps <= 0:
            self.last_dhdg = 0.0
            return dsteps

        dt = now - prev_ts
        self.last_dhdg = wrap180(raw_hdg - prev)

        if not CONFIG["turn_gate_enable"]:
            return dsteps
        if dt > CONFIG["turn_gate_max_dt"]:
            # The node was off air. One "packet interval" of rotation is not a
            # meaningful quantity here, so do not pretend it is.
            return dsteps

        if abs(self.last_dhdg) > CONFIG["turn_gate_deg"]:
            self.steps_suppressed += dsteps
            self.turn_packets += 1
            if VERBOSE:
                print(f"     N{self.node}: TURN GATE -- rotated "
                      f"{self.last_dhdg:+.1f} deg, dropped {dsteps} step(s)",
                      flush=True)
            # SANITY NET. A gate that is eating a large share of everything is
            # not gating, it is deleting. This is exactly what the v20 node-side
            # gate did -- 14 counted for 26 walked -- and it went unnoticed
            # until the walk was over, because nothing announced it. On a
            # normal straight-turn-straight route the turns are a small
            # minority of packets, so anything above a quarter means the
            # threshold is too tight for how this person walks.
            kept = self.steps_kept
            total = kept + self.steps_suppressed
            if total >= 12 and self.steps_suppressed > 0.25 * total:
                if not self._over_suppress_warned:
                    self._over_suppress_warned = True
                    print(f"\n  !! N{self.node}: the turn gate has rejected "
                          f"{self.steps_suppressed} of {total} steps "
                          f"({100.0*self.steps_suppressed/total:.0f}%).")
                    print(f"     That is too many to be turns. Raise the "
                          f"threshold with 'g 35', or 'g off' to stop gating,")
                    print(f"     then press 'r' and walk the leg again. "
                          f"Nothing is lost -- the raw counts are in the log "
                          f"and you can replay with --no-turn-gate.\n",
                          flush=True)
            return 0

        return dsteps

    # ------------------------------------------------------------------
    def _watch_mag(self, cal):
        """Notice calibration transitions as they happen.

           A drop that coincides with the onset of walking is a field that is
           changing WITH THE RIG -- a power bank swinging relative to the IMU,
           or the buck-boost converter's inductor field tracking its load current.
           A drop that happens while stationary is environmental."""
        if not CONFIG["mag_watch"]:
            return
        try:
            sys_c = int(cal[0]) & 0x03
            mag_c = int(cal[3])
        except (TypeError, ValueError, IndexError):
            return

        if self.prev_cal_mag is None:
            self.prev_cal_mag, self.prev_cal_sys = mag_c, sys_c
            return

        if mag_c != self.prev_cal_mag or sys_c != self.prev_cal_sys:
            arrow = "v" if (mag_c < self.prev_cal_mag
                            or sys_c < self.prev_cal_sys) else "^"
            if arrow == "v":
                self.mag_drops += 1
            state = "WALKING" if self.linacc_sm >= CONFIG["linacc_go_mg"] else "still"
            print(f"  {arrow}{arrow} N{self.node}: CAL sys {self.prev_cal_sys}->{sys_c} "
                  f"mag {self.prev_cal_mag}->{mag_c}   "
                  f"(linacc {self.linacc_sm:.0f} mg, {state})", flush=True)
            if arrow == "v" and state == "WALKING":
                print(f"     ^ drop coincides with motion. That points at "
                      f"something ON THE RIG whose field moves or changes with "
                      f"load -- see the power bank note in the README.",
                      flush=True)
            self.prev_cal_mag, self.prev_cal_sys = mag_c, sys_c

    # ------------------------------------------------------------------
    def _begin_settle(self, lat, lng):
        self.frozen = None
        self.settle_buf = [(lat, lng)]

    def _settle_position(self, lat, lng, sats=0, hdop=99.9):
        """Collect fixes; once we have enough, freeze at their MEDIAN."""
        if self.frozen is not None:
            better_sats = sats >= self.lock_sats + CONFIG["resettle_extra_sats"]
            better_hdop = hdop <= self.lock_hdop * CONFIG["resettle_hdop_ratio"]
            if better_sats or better_hdop:
                self.resettles += 1
                self.frozen = None
                self.settle_buf = []
            else:
                return self.frozen

        self.settle_buf.append((lat, lng))
        mlat = statistics.median([p[0] for p in self.settle_buf])
        mlng = statistics.median([p[1] for p in self.settle_buf])

        if len(self.settle_buf) >= CONFIG["settle_fixes"]:
            self.frozen = (mlat, mlng)
            self.lock_sats = sats
            self.lock_hdop = hdop
            return self.frozen

        return (mlat, mlng)

    # ------------------------------------------------------------------
    def update(self, r: dict, now: Optional[float] = None) -> dict:
        """now: when this packet arrived. Live packets leave it out and get the
           real clock; a replay passes the log's own timestamp."""
        if now is None:
            now = time.time()
        self.pkt_index += 1

        # dropped-packet accounting
        seq = r.get("seq")
        if self.last_seq is not None and seq is not None:
            gap = (seq - self.last_seq) & 0xFFFF
            if 1 < gap < 1000:
                self.dropped += gap - 1
        self.last_seq = seq

        # ---- raw step delta from the node's cumulative counter ----------
        steps = r.get("steps", 0)
        dsteps_raw = 0
        if self.last_steps is not None:
            dsteps_raw = steps - self.last_steps
            if dsteps_raw < 0:
                dsteps_raw += 65536
                if dsteps_raw > 1000:      # node rebooted, not a wrap
                    dsteps_raw = 0
        self.last_steps = steps
        if self.step_base is None:
            self.step_base = steps

        # ---- TURN GATE: this is where the over-count is removed ---------
        raw_hdg = r.get("imu_heading", 0.0) or 0.0
        dsteps = self._turn_gate(raw_hdg, now, dsteps_raw)

        self.steps_kept += dsteps
        self.rel_steps = self.steps_kept

        gps_ok = (
            r.get("fix") == 1
            and r.get("sats", 0) >= CONFIG["min_sats"]
            and r.get("hdop", 99) <= CONFIG["max_hdop"]
            and r.get("gps_age", 99) <= CONFIG["gps_stale_s"]
            and r.get("lat") not in (0, None)
        )
        if DENY_GPS:
            gps_ok = False        # operator-triggered GPS denial

        glat, glng = r.get("lat"), r.get("lng")

        # Apply the datum correction, if one has been set with 'o'.
        if DATUM_OFFSET is not None and glat and glng:
            glat = glat + DATUM_OFFSET[0]
            glng = glng + DATUM_OFFSET[1]

        self.speed = r.get("gps_speed", 0.0) or 0.0

        # smoothed linear acceleration -- the motion signal.
        lin = r.get("linacc_peak_mg", 0) or 0
        self.linacc_buf.append(lin)
        if len(self.linacc_buf) > CONFIG["linacc_smooth_n"]:
            self.linacc_buf.pop(0)
        self.linacc_sm = sum(self.linacc_buf) / len(self.linacc_buf)

        # calibration transitions -- printed after linacc_sm is current so the
        # message can say whether the drop happened while walking.
        self._watch_mag(r.get("cal", [0, 0, 0, 0]))

        # ---- METRES PER STEP for this packet ----------------------------
        # Computed here, once, and reused by whichever navigation branch runs
        # below. Three reasons it sits at exactly this point:
        #   - after the turn gate, so it sees the KEPT steps, not the raw ones
        #   - after the linacc smoothing, so it can use the 3-packet mean
        #     rather than a single noisy peak
        #   - outside the branches, because _stride_for has a side effect (it
        #     advances the cadence window). Calling it inside a branch would
        #     skip the packets that fail mag_ok and corrupt the cadence trace.
        stride_per_step = (self._stride_for(dsteps, now, self.linacc_sm)
                           if dsteps > 0 else self.last_stride)

        # ==================================================================
        #  DR-PRIMARY: the inertial estimate leads, GPS only corrects.
        # ==================================================================
        if CONFIG["nav_mode"] == "dr_primary":
            cal = r.get("cal", [0, 0, 0, 0])
            cal_restored = bool(len(cal) > 0 and (int(cal[0]) & 0x80))
            live_mag = int(cal[3]) if len(cal) > 3 else 0
            mag_ok = cal_restored or live_mag >= CONFIG["dr_require_mag_cal"]

            # 1. Advance the estimate on every detected step.
            if self.lat is not None and dsteps > 0 and mag_ok:
                stride = min(stride_per_step * dsteps,
                             CONFIG["dr_max_mps"] * 1.0)
                hdg = math.radians((raw_hdg + heading_offset_for(self.node)) % 360.0)
                self.lat += (stride * math.cos(hdg)) / M_PER_DEG
                self.lng += (stride * math.sin(hdg)) / (
                    M_PER_DEG * math.cos(math.radians(self.lat)))
                self.dr_steps += dsteps
                self.dr_travelled += stride

            # 2. Consider the GPS fix -- as a suggestion, not an instruction.
            if not gps_ok:
                self.mode = "dr"
                return self._out(r, gps_ok, dsteps, dsteps_raw)

            self.last_gps_ts = now

            if self.lat is None:                    # nothing yet: adopt it
                self.lat, self.lng = glat, glng
                self.gps_prev = (glat, glng, now)
                self.mode = "dr"
                return self._out(r, gps_ok, dsteps, dsteps_raw)

            # 2a. Reject fixes implying impossible movement.
            if self.gps_prev is not None:
                plat, plng, pts = self.gps_prev
                dt = max(now - pts, 0.2)
                jump = dist_m(plat, plng, glat, glng)
                if jump / dt > CONFIG["gps_max_mps"]:
                    self.rejected += 1
                    self.mode = "dr"
                    self.gps_prev = (glat, glng, now)
                    return self._out(r, gps_ok, dsteps, dsteps_raw)
            self.gps_prev = (glat, glng, now)

            # 2b. Reject fixes that disagree wildly with the inertial estimate.
            disagree = dist_m(self.lat, self.lng, glat, glng)
            if disagree > CONFIG["gps_max_disagree_m"]:
                self.rejected += 1
                self.mode = "dr"
                return self._out(r, gps_ok, dsteps, dsteps_raw)

            # 2c. Plausible: nudge the inertial estimate gently toward it.
            a = CONFIG["gps_trust_alpha"]
            self.lat += a * (glat - self.lat)
            self.lng += a * (glng - self.lng)
            self.mode = "dr"
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        # ============ NO GPS -> dead reckoning ============
        if not gps_ok:
            cal = r.get("cal", [0, 0, 0, 0])
            cal_restored = bool(len(cal) > 0 and (int(cal[0]) & 0x80))
            live_mag = int(cal[3]) if len(cal) > 3 else 0
            mag_ok = cal_restored or live_mag >= CONFIG["dr_require_mag_cal"]
            if (CONFIG["dr_enable"] and self.lat is not None
                    and (now - self.last_gps_ts) > CONFIG["dr_after_s"]):
                if not mag_ok:
                    if not self.dr_blocked:
                        print(f"  !! N{self.node}: GPS lost, cal_mag={live_mag} and no "
                              f"saved calibration. DR BLOCKED, holding position. "
                              f"Calibrate (figure-8 + 6 orientations), then press 's'.",
                              flush=True)
                    self.mode = "held"
                    self.dr_blocked = True
                    return self._out(r, gps_ok, dsteps, dsteps_raw)
                if self.mode != "dr":
                    print(f"  >> N{self.node}: GPS LOST -> dead reckoning from "
                          f"{self.lat:.6f},{self.lng:.6f}", flush=True)
                self.mode = "dr"
                if dsteps > 0 and self.dr_travelled < CONFIG["dr_max_total_m"]:
                    stride = min(stride_per_step * dsteps,
                                 CONFIG["dr_max_mps"] * 1.0)
                    hdg = math.radians((raw_hdg + heading_offset_for(self.node)) % 360.0)
                    self.lat += (stride * math.cos(hdg)) / M_PER_DEG
                    self.lng += (stride * math.sin(hdg)) / (
                        M_PER_DEG * math.cos(math.radians(self.lat)))
                    self.dr_steps += dsteps
                    self.dr_travelled += stride
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        self.last_gps_ts = now

        # ============ FIRST FIX ============
        if self.lat is None:
            self.lat, self.lng = glat, glng
            self._begin_settle(glat, glng)
            self.mode = "held"
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        # ============ RETURN FROM DR ============
        if self.mode == "dr":
            r["_dr_drift"] = round(dist_m(self.lat, self.lng, glat, glng), 1)
            print(f"  >> N{self.node}: GPS BACK. DR ran {self.dr_travelled:.1f} m "
                  f"over {self.dr_steps} steps, drift {r['_dr_drift']} m", flush=True)
            self.lat, self.lng = glat, glng
            self._begin_settle(glat, glng)
            self.moving = False
            self.go_votes = self.stop_votes = 0
            self.dr_steps = 0
            self.dr_travelled = 0.0
            self.mode = "held"
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        # ============ MOTION DECISION: IMU LINEAR ACCELERATION ============
        hint = False
        if CONFIG["use_gps_speed_hint"]:
            hint = self.speed >= CONFIG["speed_hint_mps"]

        if not self.moving:
            go = self.linacc_sm >= CONFIG["linacc_go_mg"]
            self.go_votes = self.go_votes + 1 if go else 0
            if self.go_votes >= CONFIG["go_confirm"]:
                self.moving = True
                self.stop_votes = 0
                self.frozen = None
                self.lat, self.lng = glat, glng     # jump to reality
        else:
            stop = self.linacc_sm <= CONFIG["linacc_stop_mg"] and not hint
            self.stop_votes = self.stop_votes + 1 if stop else 0
            if self.stop_votes >= CONFIG["stop_confirm"]:
                self.moving = False
                self.go_votes = 0
                self._begin_settle(glat, glng)

        # ============ STILL -> settle then FREEZE ============
        if not self.moving:
            self.mode = "held"
            self.lat, self.lng = self._settle_position(
                glat, glng, r.get("sats", 0), r.get("hdop", 99.9))
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        # ============ MOVING -> follow GPS ============
        jump = dist_m(self.lat, self.lng, glat, glng)
        if jump > CONFIG["max_jump_m"]:
            self.rejected += 1
            self.mode = "gps"
            return self._out(r, gps_ok, dsteps, dsteps_raw)

        a = CONFIG["ema_alpha"]
        self.lat += a * (glat - self.lat)
        self.lng += a * (glng - self.lng)
        self.mode = "gps"
        return self._out(r, gps_ok, dsteps, dsteps_raw)

    # ------------------------------------------------------------------
    def _out(self, r, gps_ok, dsteps, dsteps_raw=0) -> dict:
        return {
            "type": "fix",
            "node": self.node,
            "seq": r.get("seq"),
            "lat": round(self.lat, 7) if self.lat is not None else 0.0,
            "lng": round(self.lng, 7) if self.lng is not None else 0.0,
            "src": self.mode if self.mode != "init" else "held",
            "fix": 1 if gps_ok else 0,
            "moving": self.moving,
            "frozen": self.frozen is not None,
            "settle_n": len(self.settle_buf),
            "resettles": self.resettles,
            "dr_blocked": self.dr_blocked,
            "dr_travelled": round(self.dr_travelled, 1),
            "go_votes": self.go_votes,
            "stop_votes": self.stop_votes,
            "raw_lat": r.get("lat"), "raw_lng": r.get("lng"),
            "speed": round(self.speed, 2),
            "heading": r.get("imu_heading", 0.0),
            "heading_corrected": ((r.get("imu_heading", 0.0) or 0.0)
                                  + heading_offset_for(self.node)) % 360.0,
            "heading_offset": round(heading_offset_for(self.node), 1),
            "mag_heading": r.get("mag_heading", 0.0),
            "yaw_rate": r.get("yaw_rate", 0.0),
            "alt": r.get("alt", 0),
            "sats": r.get("sats", 0),
            "hdop": r.get("hdop", 99.9),
            "accel_pk": r.get("accel_peak_mg", 0),
            "linacc_pk": r.get("linacc_peak_mg", 0),
            "linacc_sm": round(self.linacc_sm, 1),
            "dsteps": dsteps,
            "dsteps_raw": dsteps_raw,
            "steps": self.rel_steps,             # GATED steps since last reset
            "steps_raw": r.get("steps", 0),      # node's own cumulative counter
            "steps_suppressed": self.steps_suppressed,
            "dhdg": round(self.last_dhdg, 1),    # rotation since last packet
            "turning": bool(abs(self.last_dhdg) > CONFIG["turn_gate_deg"]),
            "dr_steps": self.dr_steps,           # steps used by dead reckoning
            "stride_m": round(self.last_stride, 3),   # metres per step used
            "cadence": round(self.last_cadence, 2),   # steps/s, 0 if unknown
            "stride_model": CONFIG["stride_model"],
            "rssi": r.get("rssi", 0.0),
            "snr": r.get("snr", 0.0),
            "cal": [int(r.get("cal", [0,0,0,0])[0]) & 0x03] + list(r.get("cal", [0,0,0,0])[1:]),
            "cal_restored": bool(int(r.get("cal", [0,0,0,0])[0]) & 0x80),
            "mag_drops": self.mag_drops,
            "dropped": self.dropped,
            "rejected": self.rejected,
            "dr_drift": r.get("_dr_drift"),
        }


# ===========================================================================
class LinkStats:
    """Per-node radio link health."""

    def __init__(self, node_id):
        self.node = node_id
        self.received = 0
        self.lost = 0            # inferred from sequence gaps
        self.resets = 0          # seq went backwards -> the ESP32 rebooted
        self.last_seq = None
        self.first_beacon = None  # hub.beacons when this node first appeared
        self.rssi = []
        self.snr = []
        self.last_seen = 0.0

    def update(self, r, beacon_count):
        seq = int(r.get("seq", 0))
        self.received += 1
        self.last_seen = time.time()

        if self.first_beacon is None:
            self.first_beacon = beacon_count

        if self.last_seq is not None:
            gap = (seq - self.last_seq) & 0xFFFF
            if gap == 0:
                pass                       # duplicate, ignore
            elif gap < 1000:
                self.lost += gap - 1
            else:
                self.resets += 1           # counter restarted
        self.last_seq = seq

        rssi = r.get("rssi")
        snr = r.get("snr")
        if rssi is not None:
            self.rssi.append(float(rssi))
            del self.rssi[:-60]
        if snr is not None:
            self.snr.append(float(snr))
            del self.snr[:-60]

    def expected(self, beacon_count):
        if beacon_count <= 0 or self.first_beacon is None:
            return None
        return max(1, beacon_count - self.first_beacon + 1)

    def summary(self, beacon_count):
        exp = self.expected(beacon_count)
        if exp:
            delivery = 100.0 * self.received / exp
            basis = "beacons"
        elif self.received + self.lost > 0:
            delivery = 100.0 * self.received / (self.received + self.lost)
            basis = "seq"
        else:
            delivery = 0.0
            basis = "n/a"

        rssi = statistics.mean(self.rssi) if self.rssi else float("nan")
        snr = statistics.mean(self.snr) if self.snr else float("nan")
        age = time.time() - self.last_seen if self.last_seen else 999.0

        return {
            "node": self.node, "received": self.received, "lost": self.lost,
            "expected": exp, "delivery": delivery, "basis": basis,
            "rssi": rssi, "snr": snr, "age": age, "resets": self.resets,
        }


# ===========================================================================
class Hub:
    def __init__(self):
        self.nodes: Dict[int, NodeState] = {}
        self.latest: Dict[int, dict] = {}
        self.clients: Set[WebSocket] = set()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.total = 0
        self.errors = 0
        self.started = time.time()
        self.links: Dict[int, LinkStats] = {}
        self.beacons = 0            # TDMA cycles the receiver has announced
        self.err_kinds: Dict[str, int] = {}
        self.last_link_report = time.time()

        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.raw_path = LOG_DIR / f"raw_{ts}.csv"
        self.proc_path = LOG_DIR / f"processed_{ts}.csv"

        self._raw_f = open(self.raw_path, "w", newline="")
        self._raw_w = csv.writer(self._raw_f)
        self._raw_w.writerow([
            "iso_time", "node", "seq", "lat", "lng", "alt", "gps_speed",
            "gps_course", "imu_heading", "mag_heading", "yaw_rate",
            "accel_peak_mg", "linacc_peak_mg",
            "steps", "sats", "hdop", "fix", "gps_age",
            "cal_sys", "cal_gyro", "cal_accel", "cal_mag", "rssi", "snr",
        ])
        self._raw_f.flush()

        self._proc_f = open(self.proc_path, "w", newline="")
        self._proc_w = csv.writer(self._proc_f)
        # v4 adds dhdg / dsteps_raw / dsteps / steps_suppressed so the turn
        # gate's decisions can be audited offline rather than trusted.
        self._proc_w.writerow([
            "iso_time", "node", "seq", "mode", "moving", "frozen", "speed",
            "out_lat", "out_lng", "raw_lat", "raw_lng", "sats", "hdop",
            "imu_heading", "dhdg", "dsteps_raw", "dsteps", "steps",
            "steps_suppressed", "linacc_pk", "cal_sys", "cal_mag",
            # v5: the stride model's decision, one row per packet
            "cadence", "stride_m", "stride_model",
        ])
        self._proc_f.flush()

        self.truth_path = LOG_DIR / f"truth_{ts}.csv"
        self._truth_f = open(self.truth_path, "w", newline="")
        self._truth_w = csv.writer(self._truth_f)
        self._truth_w.writerow([
            "iso_time", "click_lat", "click_lng",
            "node", "node_lat", "node_lng", "error_m", "mode", "sats", "hdop",
        ])
        self._truth_f.flush()

        # ---- RUN MARKERS (new) -----------------------------------------
        # One file per SESSION, not per run, so all six trials land in the
        # same CSV with a run number distinguishing them -- exactly so you
        # do not have to restart the server, and therefore do not have to
        # re-open the serial port or re-sync the beacon, between trials.
        self.runs_path = LOG_DIR / f"runs_{ts}.csv"
        self._runs_f = open(self.runs_path, "w", newline="")
        self._runs_w = csv.writer(self._runs_f)
        self._runs_w.writerow([
            "run", "event", "iso_time", "route_type", "taped_distance_m",
            "manual_steps", "node_steps_start", "node_steps_end",
            "node_steps_delta", "duration_s",
        ])
        self._runs_f.flush()
        self.run_number = 0
        self.run_open = False           # True between 'n' and its matching 'e'
        self.run_route_type = ""
        self.run_taped_m: Optional[float] = None
        self.run_start_iso = ""
        self.run_start_time = 0.0
        self.run_steps_start: Dict[int, int] = {}   # node -> steps_kept at 'n'

    def log_truth(self, row):
        self._truth_w.writerow(row)
        self._truth_f.flush()

    def log_raw(self, r):
        cal = r.get("cal", [0, 0, 0, 0])
        self._raw_w.writerow([
            datetime.now(timezone.utc).isoformat(),
            r.get("node"), r.get("seq"), r.get("lat"), r.get("lng"),
            r.get("alt"), r.get("gps_speed"), r.get("gps_course"),
            r.get("imu_heading"), r.get("mag_heading"), r.get("yaw_rate"),
            r.get("accel_peak_mg"),
            r.get("linacc_peak_mg"), r.get("steps"), r.get("sats"),
            r.get("hdop"), r.get("fix"), r.get("gps_age"),
            cal[0], cal[1], cal[2], cal[3], r.get("rssi"), r.get("snr"),
        ])
        self._raw_f.flush()

    def log_proc(self, o):
        c = o.get("cal", [0, 0, 0, 0])
        self._proc_w.writerow([
            datetime.now(timezone.utc).isoformat(), o["node"], o["seq"],
            o["src"], o["moving"], o["frozen"], o["speed"],
            o["lat"], o["lng"], o["raw_lat"], o["raw_lng"],
            o["sats"], o["hdop"],
            o.get("heading"), o.get("dhdg"), o.get("dsteps_raw"),
            o.get("dsteps"), o.get("steps"), o.get("steps_suppressed"),
            o.get("linacc_pk"), c[0], c[3] if len(c) > 3 else 0,
            o.get("cadence"), o.get("stride_m"), o.get("stride_model"),
        ])
        self._proc_f.flush()

    async def broadcast(self, msg):
        dead = []
        text = json.dumps(msg)
        for ws in self.clients:
            try:
                await ws.send_text(text)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    def push(self, msg):
        if self.loop:
            asyncio.run_coroutine_threadsafe(self.broadcast(msg), self.loop)


hub = Hub()


def handle_raw(r):
    node = r.get("node")
    if node is None:
        return
    hub.total += 1
    hub.log_raw(r)
    hub.links.setdefault(node, LinkStats(node)).update(r, hub.beacons)
    st = hub.nodes.setdefault(node, NodeState(node))
    out = st.update(r)
    hub.latest[node] = out
    hub.log_proc(out)
    hub.push(out)

    if VERBOSE:
        mode = "DR " if out["src"] == "dr" else "GPS"
        dat = "*" if DATUM_OFFSET is not None else " "
        rej = out.get("rejected", 0)
        rejs = f" rej={rej}" if rej else ""
        ho = out.get("heading_offset", 0) or 0
        hoff = f" +{ho:.0f}d" if ho else ""
        c = out.get("cal", [0, 0, 0, 0])
        cal_str = f"{c[0]}:{c[1]}:{c[2]}:{c[3]}"
        restored = "R" if out.get("cal_restored") else " "
        sup = out.get("steps_suppressed", 0)
        sups = f" sup={sup}" if sup else ""
        turn = " TURN" if out.get("turning") else "     "
        print(f"N{out['node']} {mode}{dat} CAL {cal_str}{restored}  "
              f"steps={out.get('steps',0):<4}(raw {out.get('steps_raw',0):<5}){sups} "
              f"hdg={out.get('heading',0):5.1f}{hoff} "
              f"d={out.get('dhdg',0):+6.1f}{turn}{rejs} "
              f"{out['lat']:.6f}  {out['lng']:.6f}", flush=True)

    if time.time() - hub.last_link_report >= LINK_REPORT_S:
        hub.last_link_report = time.time()
        print_link_report(compact=True)


LINK_REPORT_S = 15.0     # seconds between automatic link summaries


def print_link_report(compact=False):
    """One line per node: delivery rate, signal margin, and staleness.

       WHAT GOOD LOOKS LIKE, with the v19/v20 + receiver v3 firmware:
         delivery  >95%      all three nodes fit in the second with room spare
         rssi      -60..-110 dBm   -120 is the SX1278 SF8 sensitivity floor
         snr       >-7 dB    below this, SF8 stops decoding reliably
         age       <2 s      a node is transmitting once per beacon
    """
    if not hub.links:
        print("   (no packets from any node yet)", flush=True)
        return

    if not compact:
        print("\n--- LINK ---------------------------------------------------")
    for n in sorted(hub.links):
        s = hub.links[n].summary(hub.beacons)
        flag = "  <-- LOW" if s["delivery"] < 80 else ""
        stale = "  STALE" if s["age"] > 3 else ""
        exp = s["expected"] if s["expected"] is not None else "?"
        print(f"   N{n}  {s['delivery']:5.1f}% delivered "
              f"({s['received']}/{exp})  "
              f"lost={s['lost']:<4} rssi={s['rssi']:6.1f} snr={s['snr']:5.1f} "
              f"age={s['age']:4.1f}s{flag}{stale}", flush=True)

    if not compact:
        errs = ", ".join(f"{k}={v}" for k, v in sorted(hub.err_kinds.items()))
        print(f"   beacons={hub.beacons}  packets={hub.total}  "
              f"radio errors={hub.errors}" + (f"  [{errs}]" if errs else ""))
        missing = [n for n in range(1, 4) if n not in hub.links]
        if missing:
            print(f"   NOT HEARD AT ALL: node(s) {missing}. Check power, "
                  f"NODE_ID, and that they are flashed with v19/v20.")
        print("------------------------------------------------------------\n",
              flush=True)


def print_step_report():
    """What the turn gate has actually done this session.

       This is the number to quote in the report: raw peaks detected, how many
       were rejected as rotation, and what is left. On the 23-Aug log the
       answer was 33 raw -> 28 kept on N1, which matched the walked truth."""
    if not hub.nodes:
        print("   (no nodes yet)", flush=True)
        return
    print("\n--- STEPS --------------------------------------------------")
    print(f"   turn gate: {'ON' if CONFIG['turn_gate_enable'] else 'OFF'}"
          f"   threshold {CONFIG['turn_gate_deg']:.0f} deg of rotation"
          f" per packet")
    for n, st in sorted(hub.nodes.items()):
        raw = st.steps_kept + st.steps_suppressed
        pct = (100.0 * st.steps_suppressed / raw) if raw else 0.0
        print(f"   N{n}  kept={st.steps_kept:<5} suppressed={st.steps_suppressed:<4}"
              f" ({pct:4.1f}%)  raw peaks={raw:<5}"
              f" turn packets={st.turn_packets:<4}"
              f" distance~{st.steps_kept * CONFIG['stride_m']:.1f} m")
        if st.mag_drops:
            print(f"        cal dropped {st.mag_drops}x this session"
                  f" -- see 'm' for what that means")
    print("------------------------------------------------------------\n",
          flush=True)


def print_stride_report():
    print("\n" + "=" * 62)
    print(f"  STRIDE MODEL: {CONFIG['stride_model'].upper()}")
    print(f"  base stride_m      {CONFIG['stride_m']:.3f} m")
    print(f"  cadence reference  {CONFIG['stride_cadence_ref']:.2f} steps/s")
    print(f"  peak reference     {CONFIG['stride_peak_ref_mg']:.0f} mg")
    print(f"  weights            cadence {CONFIG['stride_k_cadence']:.2f}"
          f"   accel {CONFIG['stride_k_accel']:.2f}")
    print(f"  scale clamped to   {CONFIG['stride_min_ratio']:.2f}"
          f" .. {CONFIG['stride_max_ratio']:.2f}")
    for n, st in sorted(hub.nodes.items()):
        if st._cal_steps:
            mean_cad = st._cal_cadence_sum / st._cal_steps
            mean_pk = st._cal_peak_sum / st._cal_steps
        else:
            mean_cad = mean_pk = 0.0
        print(f"   N{n}: last stride {st.last_stride:.3f} m"
              f"   last cadence {st.last_cadence:.2f}/s"
              f"   walk mean {mean_cad:.2f}/s, {mean_pk:.0f} mg"
              f"   over {st._cal_steps} steps")
    print("=" * 62 + "\n", flush=True)


def print_mag_note():
    """The power bank / buck-boost converter explanation, on demand."""
    print("""
--- WHY CALIBRATION DROPS WHEN YOU START WALKING -------------------

  A STATIC magnet does not break calibration.
    A power bank sitting at a fixed distance and fixed orientation adds a
    CONSTANT vector to the field. Hard-iron calibration exists precisely to
    absorb constant vectors. You would calibrate to 3 with it there and stay
    at 3. So "the power bank is nearby" is not by itself the fault.

  A CHANGING field does break it.
    NDOF continuously checks that the field magnitude and inclination stay
    consistent as the board rotates. When they stop being consistent it
    demotes cal_mag, and cal_sys follows. Anything whose field varies over
    seconds will do this.

  You have two sources that change exactly when you start walking:

    1. GEOMETRY. If the power bank or the 18650 is loose in a pocket or in
       the box, its distance and angle to the BNO055 change with every
       stride. A dipole field falls off as 1/r^3, so a source at 5 cm at
       rest and 3 cm mid-stride swings the field by roughly 4-5x.

    2. CURRENT. The TPS63020 is a switching regulator with a wound inductor,
       and its field scales with the current it is passing. Current jumps
       hard when the Ra-02 keys up at 17 dBm, and the duty cycle drifts as
       the 18650 sags. That is a variable field source bolted to the same
       plate as the magnetometer, much closer than the power bank.

  WHICH ONE IS IT? Test them one at a time, all while STATIONARY so that
  walking cannot confound the result. Watch cal_mag in the node's serial
  monitor, and watch the B= field-magnitude figure the v20 firmware prints.

    a) Laptop USB only. Buck-boost converter and battery DISCONNECTED. Board on
       a table. Figure-8 by hand. Does cal_mag reach 3 and hold?
    b) Same, but now powered from the 18650 through the TPS63020.
    c) Same, but with the power bank back in its usual place.
    d) Same as (c), but wave the power bank around near the board.

  Whichever step drops it is your culprit. Expect B to read about 40-45 uT
  in Bangalore with nothing interfering. A reading well above ~60 uT, or one
  that swings by more than a few uT while the board is still, is the
  disturbance showing itself directly.

  WORTH KNOWING: cal_mag dropping 3 -> 2 does NOT stop dead reckoning.
  dr_require_mag_cal is 2, and cal_restored was true on every packet of the
  23-Aug log, so DR was never blocked. The heading is degraded, not dead.

  ALSO: cal_accel reading 0 or 1 forever is NOT a fault. After restoring
  offsets from EEPROM the BNO055 only raises the accel status when it sees
  the device at rest in several distinct orientations, which never happens
  during a walk. The offsets are loaded regardless (that is what the R flag
  in the CAL readout means).
------------------------------------------------------------------
""", flush=True)


def handle_click(lat, lng):
    """A point clicked on the map: report it, and measure the error against
       whatever each node is currently reporting."""
    if lat is None or lng is None:
        return
    global LAST_CLICK
    LAST_CLICK = (lat, lng)
    stamp = datetime.now(timezone.utc).isoformat()
    print(f"\nCLICK  {lat:.6f}, {lng:.6f}", flush=True)

    if not hub.latest:
        print("   (no node data yet)\n", flush=True)
        hub.log_truth([stamp, lat, lng, "", "", "", "", "", "", ""])
        return

    for node, rec in sorted(hub.latest.items()):
        err = dist_m(lat, lng, rec["lat"], rec["lng"])
        print(f"   N{node} reports {rec['lat']:.6f}, {rec['lng']:.6f}"
              f"   error {err:6.1f} m   [{rec['src']}, sats {rec['sats']},"
              f" hdop {rec['hdop']}]", flush=True)
        hub.log_truth([stamp, lat, lng, node, rec["lat"], rec["lng"],
                       round(err, 1), rec["src"], rec["sats"], rec["hdop"]])
    print("   press 'o' to set this as the reference and zero the offset\n",
          flush=True)


def handle_set_heading(bearing, node=None):
    """A direction line drawn on the map: treat it as the true bearing the
       person carrying that node is facing, and derive ITS heading offset."""
    global ORIGIN_BRG
    if bearing is None or not hub.latest:
        return
    ORIGIN_BRG = float(bearing)

    targets = sorted(hub.latest) if node is None else [int(node)]
    applied = []
    for n in targets:
        rec = hub.latest.get(n)
        if rec is None:
            print(f"\n*** N{n} has not reported yet -- cannot calibrate it.\n",
                  flush=True)
            continue
        imu_h = rec.get("heading", 0.0) or 0.0
        set_heading_offset(n, float(bearing) - imu_h)
        applied.append((n, imu_h, heading_offset_for(n)))

    if not applied:
        return

    who = "all nodes" if node is None else f"N{int(node)}"
    print(f"\n*** DIRECTION DRAWN for {who}. True bearing {float(bearing):.0f} deg.")
    for n, imu_h, off in applied:
        print(f"    N{n}: IMU reads {imu_h:.0f} deg -> correction {off:.0f} deg")
    print("", flush=True)

    for n, _, off in applied:
        hub.push({"type": "heading_offset", "node": n, "offset": round(off, 1),
                  "bearing": round(float(bearing), 1)})


def handle_line(line: str):
    line = line.strip()
    if not line:
        return
    try:
        msg = json.loads(line)
    except json.JSONDecodeError:
        return
    t = msg.get("type")
    if t == "raw":
        handle_raw(msg)
    elif t == "beacon":
        hub.beacons += 1
    elif t == "error":
        hub.errors += 1
        m = str(msg.get("msg", "?"))
        kind = m.split()[0] if m.split() else "?"
        hub.err_kinds[kind] = hub.err_kinds.get(kind, 0) + 1
        hub.push(msg)
    elif t == "status":
        hub.push(msg)


# ===========================================================================
def keyboard_loop():
    """Read single-letter commands from the laptop terminal."""
    global DENY_GPS, DATUM_OFFSET
    print("\nCommands:")
    print("  p = move node to clicked ground truth    d = toggle dead reckoning")
    print("  h <deg> = heading for all nodes   h 3 90 = heading for node 3")
    print("  f = heading from clicked point    f 3 = same, node 3 only")
    print("  o = set datum from click    x = clear datum")
    print("  r = reset steps             s = step / turn-gate report")
    print("  g <deg> = change turn gate threshold    g off / g on")
    print("  m = why calibration drops when you walk (power bank note)")
    print("  t = clear trails            c = status")
    print("  sm = stride model fixed/adaptive   sr = stride report")
    print("  sc = set stride refs from this walk   sc 50 = also set stride_m")
    print("  n = start a new timed run (prompts for route type + taped distance)")
    print("  e = end the current run (prompts for your manually counted steps)")
    print("  l = radio link quality (use this to confirm all 3 nodes arrive)\n",
          flush=True)
    while True:
        try:
            cmd = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        if cmd == "d":
            DENY_GPS = not DENY_GPS
            if DENY_GPS:
                for st in hub.nodes.values():
                    st.last_gps_ts = 0.0
                    st.reset_steps()
                    st.mode = "dr"
                here = ""
                if hub.nodes:
                    st0 = hub.nodes[sorted(hub.nodes)[0]]
                    if st0.lat is not None:
                        here = f" from {st0.lat:.6f}, {st0.lng:.6f}"
                print(f"\n*** DEAD RECKONING ON{here}")
                print("    GPS ignored. Steps zeroed. 'd' again to restore.\n",
                      flush=True)
            else:
                print("\n*** GPS RESTORED -- expect snap-back and drift report.\n",
                      flush=True)
        elif cmd == "r":
            n = 0
            for st in hub.nodes.values():
                if st.last_steps is not None:
                    st.reset_steps()
                    n += 1
            print(f"\n*** STEP COUNT RESET on {n} node(s). Walk now.\n", flush=True)
        elif cmd == "n":
            if hub.run_open:
                print(f"\n!! Run {hub.run_number} is still open -- press 'e' "
                      f"to close it before starting another.\n", flush=True)
            else:
                hub.run_number += 1
                try:
                    route_type = input(
                        f"  Run {hub.run_number} -- route type (e.g. straight, "
                        f"turn, stairs): ").strip()
                except (EOFError, KeyboardInterrupt):
                    hub.run_number -= 1
                    continue
                taped_m = None
                try:
                    raw = input(f"  Run {hub.run_number} -- taped distance in "
                                f"metres (blank if unknown): ").strip()
                    if raw:
                        taped_m = float(raw)
                except ValueError:
                    print("  (not a number -- taped distance left blank)")
                except (EOFError, KeyboardInterrupt):
                    hub.run_number -= 1
                    continue

                # Reset every node's step count, same as 'r'. A run marker
                # against stale steps from the last trial would defeat the
                # entire point of running six trials back to back without
                # restarting the server.
                for st in hub.nodes.values():
                    st.reset_steps()

                hub.run_open = True
                hub.run_route_type = route_type
                hub.run_taped_m = taped_m
                hub.run_start_iso = datetime.now(timezone.utc).isoformat()
                hub.run_start_time = time.time()
                hub.run_steps_start = {n: st.steps_kept
                                       for n, st in hub.nodes.items()}
                hub._runs_w.writerow([
                    hub.run_number, "start", hub.run_start_iso, route_type,
                    taped_m if taped_m is not None else "",
                    "", "", "", "", "",
                ])
                hub._runs_f.flush()
                print(f"\n*** RUN {hub.run_number} STARTED -- {route_type or '(untyped)'}"
                      f"{f', taped {taped_m:.1f} m' if taped_m else ''}. "
                      f"Steps zeroed on all nodes. Walk it, then press 'e'.\n",
                      flush=True)
        elif cmd == "e":
            if not hub.run_open:
                print("\n!! No run is open. Press 'n' to start one first.\n",
                      flush=True)
            else:
                manual_steps = None
                try:
                    raw = input(f"  Run {hub.run_number} -- steps YOU counted "
                                f"by hand (blank if none): ").strip()
                    if raw:
                        manual_steps = int(raw)
                except ValueError:
                    print("  (not a whole number -- manual steps left blank)")
                except (EOFError, KeyboardInterrupt):
                    continue

                end_iso = datetime.now(timezone.utc).isoformat()
                duration = time.time() - hub.run_start_time
                for n, st in sorted(hub.nodes.items()):
                    start_steps = hub.run_steps_start.get(n, 0)
                    end_steps = st.steps_kept
                    hub._runs_w.writerow([
                        hub.run_number, "end", end_iso, hub.run_route_type,
                        hub.run_taped_m if hub.run_taped_m is not None else "",
                        manual_steps if manual_steps is not None else "",
                        start_steps, end_steps, end_steps - start_steps,
                        round(duration, 1),
                    ])
                hub._runs_f.flush()
                print(f"\n*** RUN {hub.run_number} ENDED after {duration:.1f}s.")
                for n, st in sorted(hub.nodes.items()):
                    delta = st.steps_kept - hub.run_steps_start.get(n, 0)
                    print(f"    N{n}: {delta} steps counted by the node"
                          + (f"  ({manual_steps} counted by hand, "
                             f"diff {delta - manual_steps:+d})"
                             if manual_steps is not None else ""))
                print(f"    Logged to {hub.runs_path.name}. Press 'n' for the "
                      f"next trial -- no restart needed.\n", flush=True)
                hub.run_open = False
        elif cmd == "s":
            print_step_report()
        elif cmd == "m":
            print_mag_note()
        elif cmd.startswith("g"):
            gparts = cmd.split()
            if len(gparts) < 2:
                print(f"\n  turn gate is "
                      f"{'ON' if CONFIG['turn_gate_enable'] else 'OFF'}"
                      f" at {CONFIG['turn_gate_deg']:.0f} deg/packet")
                print("  usage:  g 25    g off    g on\n", flush=True)
            elif gparts[1] == "off":
                CONFIG["turn_gate_enable"] = False
                print("\n*** TURN GATE OFF. Raw node step counts pass through.\n",
                      flush=True)
            elif gparts[1] == "on":
                CONFIG["turn_gate_enable"] = True
                print(f"\n*** TURN GATE ON at {CONFIG['turn_gate_deg']:.0f} deg.\n",
                      flush=True)
            else:
                try:
                    v = float(gparts[1])
                except ValueError:
                    print("\n  usage:  g 25    g off    g on\n", flush=True)
                    continue
                CONFIG["turn_gate_deg"] = v
                CONFIG["turn_gate_enable"] = True
                print(f"\n*** TURN GATE set to {v:.0f} deg of rotation per packet.")
                print("    Measured reference: straight-leg packets peaked at")
                print("    16.4 deg, turn packets started at 34.4 deg.\n",
                      flush=True)
        elif cmd == "o":
            if LAST_CLICK is None:
                print("\nClick your true position on the map first.\n", flush=True)
            elif not hub.latest:
                print("\nNo node data yet.\n", flush=True)
            else:
                rec = hub.latest[sorted(hub.latest)[0]]
                raw_lat = rec.get("raw_lat") or rec["lat"]
                raw_lng = rec.get("raw_lng") or rec["lng"]
                DATUM_OFFSET = (LAST_CLICK[0] - raw_lat, LAST_CLICK[1] - raw_lng)
                shift = dist_m(raw_lat, raw_lng, LAST_CLICK[0], LAST_CLICK[1])
                for st in hub.nodes.values():
                    st.frozen = None
                    st.settle_buf = []
                    st.lat = st.lat + DATUM_OFFSET[0] if st.lat else st.lat
                    st.lng = st.lng + DATUM_OFFSET[1] if st.lng else st.lng
                print(f"\n*** DATUM SET. Correcting GPS by {shift:.1f} m.")
                print(f"    reference: {LAST_CLICK[0]:.6f}, {LAST_CLICK[1]:.6f}")
                print(f"    valid near this spot; re-set if the error returns.\n",
                      flush=True)
        elif cmd == "x":
            if DATUM_OFFSET is not None:
                for st in hub.nodes.values():
                    st.frozen = None
                    st.settle_buf = []
            DATUM_OFFSET = None
            print("\n*** Datum offset cleared. Raw GPS positions again.\n",
                  flush=True)
        elif cmd == "p":
            if LAST_CLICK is None:
                print("\nClick your true position on the map first.\n", flush=True)
            else:
                for st in hub.nodes.values():
                    st.lat, st.lng = LAST_CLICK
                    st.frozen = None
                    st.settle_buf = []
                    st.reset_steps()
                global ORIGIN
                ORIGIN = LAST_CLICK
                hub.push({"type": "clear_trails"})
                hub.push({"type": "origin", "lat": ORIGIN[0], "lng": ORIGIN[1]})
                mode = "dead reckoning" if DENY_GPS else "GPS"
                print(f"\n*** MOVED TO GROUND TRUTH {LAST_CLICK[0]:.6f},"
                      f" {LAST_CLICK[1]:.6f}")
                print(f"    Steps zeroed. Still in {mode} mode"
                      f" -- press 'd' to toggle.")
                if not DENY_GPS:
                    print("    REMINDER: press 'd' NOW if you want the nodes to")
                    print("    stay together. With GPS correcting, each node")
                    print("    drifts toward its own fix and they separate.\n",
                          flush=True)
                else:
                    print("", flush=True)
        elif cmd.startswith("h"):
            parts = cmd.split()
            if len(parts) < 2:
                print("\nUsage:  h 90      set ALL nodes (only if they are")
                print("                   lined up facing the same way)")
                print("        h 3 90    set NODE 3 only\n", flush=True)
            else:
                target = None
                try:
                    if len(parts) >= 3:
                        target = int(parts[1])
                        true_h = float(parts[2]) % 360.0
                    else:
                        true_h = float(parts[1]) % 360.0
                except ValueError:
                    print("\nCould not read that. Try  h 90  or  h 3 90\n",
                          flush=True)
                    continue
                if not hub.latest:
                    print("\nNo node data yet.\n", flush=True)
                elif target is not None and target not in hub.latest:
                    print(f"\nN{target} has not reported yet.\n", flush=True)
                else:
                    targets = sorted(hub.latest) if target is None else [target]
                    print(f"\n*** HEADING SET. Facing {true_h:.0f} deg true.")
                    for n in targets:
                        imu_h = hub.latest[n].get("heading", 0.0) or 0.0
                        set_heading_offset(n, true_h - imu_h)
                        off = heading_offset_for(n)
                        print(f"    N{n}: IMU reads {imu_h:.0f} deg"
                              f" -> correction {off:.0f} deg")
                        hub.push({"type": "heading_offset", "node": n,
                                  "offset": round(off, 1),
                                  "bearing": round(true_h, 1)})
                    print("", flush=True)
        elif cmd == "f" or cmd.startswith("f "):
            fparts = cmd.split()
            ftarget = None
            if len(fparts) >= 2:
                try:
                    ftarget = int(fparts[1])
                except ValueError:
                    print("\nUsage:  f    or    f 3\n", flush=True)
                    continue
            if LAST_CLICK is None or not hub.nodes:
                print("\nPin a position first, then click the point you are"
                      " facing, then press f.\n", flush=True)
            elif ftarget is not None and ftarget not in hub.nodes:
                print(f"\nN{ftarget} has not reported yet.\n", flush=True)
            else:
                targets = sorted(hub.nodes) if ftarget is None else [ftarget]
                print("")
                for n in targets:
                    st = hub.nodes[n]
                    if st.lat is None or n not in hub.latest:
                        print(f"    N{n}: no position yet, skipped")
                        continue
                    true_h = bearing_deg(st.lat, st.lng, LAST_CLICK[0], LAST_CLICK[1])
                    imu_h = hub.latest[n].get("heading", 0.0) or 0.0
                    set_heading_offset(n, true_h - imu_h)
                    off = heading_offset_for(n)
                    d = dist_m(st.lat, st.lng, LAST_CLICK[0], LAST_CLICK[1])
                    print(f"    N{n}: bearing to point {true_h:.0f} deg"
                          f" ({d:.0f} m), IMU {imu_h:.0f} deg"
                          f" -> correction {off:.0f} deg")
                    hub.push({"type": "heading_offset", "node": n,
                              "offset": round(off, 1),
                              "bearing": round(true_h, 1)})
                print("", flush=True)
        elif cmd == "sm":
            CONFIG["stride_model"] = (
                "adaptive" if CONFIG["stride_model"] == "fixed" else "fixed")
            print(f"\n*** STRIDE MODEL: {CONFIG['stride_model'].upper()}"
                  f"   base {CONFIG['stride_m']:.3f} m"
                  f"   refs cadence {CONFIG['stride_cadence_ref']:.2f}/s,"
                  f" peak {CONFIG['stride_peak_ref_mg']:.0f} mg\n", flush=True)
        elif cmd == "sr":
            print_stride_report()
        elif cmd.startswith("sc"):
            # 'sc'          -> set cadence/peak references from the walk so far
            # 'sc <metres>' -> also set stride_m from a known walked distance
            parts = cmd.split()
            tot_steps = sum(st._cal_steps for st in hub.nodes.values())
            if tot_steps < 10:
                print("\n  Not enough stepping data yet -- walk at your normal "
                      "pace, then press 'sc'. Press 'r' first to start clean.\n",
                      flush=True)
            else:
                cad = (sum(st._cal_cadence_sum for st in hub.nodes.values())
                       / tot_steps)
                pk = (sum(st._cal_peak_sum for st in hub.nodes.values())
                      / tot_steps)
                CONFIG["stride_cadence_ref"] = cad
                CONFIG["stride_peak_ref_mg"] = pk
                msg = (f"\n*** STRIDE REFERENCES SET from {tot_steps} steps:"
                       f"  cadence {cad:.2f} steps/s,  peak {pk:.0f} mg")
                if len(parts) > 1:
                    try:
                        metres = float(parts[1])
                        if metres > 0:
                            CONFIG["stride_m"] = metres / tot_steps
                            msg += (f"\n    stride_m = {metres:.2f} m /"
                                    f" {tot_steps} steps ="
                                    f" {CONFIG['stride_m']:.3f} m")
                    except ValueError:
                        msg += "\n    (could not read a distance from that)"
                print(msg + "\n", flush=True)
        elif cmd == "t":
            hub.push({"type": "clear_trails"})
            print("\nTrails cleared.\n", flush=True)
        elif cmd == "l":
            print_link_report(compact=False)
        elif cmd == "c":
            if not hub.nodes:
                print("no nodes yet", flush=True)
            for n, st in sorted(hub.nodes.items()):
                off = heading_offset_for(n)
                offs = f"{off:.0f}d" if n in HEADING_OFFSETS else "UNSET"
                print(f"  N{n}: mode={st.mode} lat={st.lat} lng={st.lng} "
                      f"hdg_offset={offs} "
                      f"steps={st.steps_kept} (+{st.steps_suppressed} turn-gated) "
                      f"dr={st.dr_travelled:.1f} m over {st.dr_steps} steps",
                      flush=True)
            unset = [n for n in sorted(hub.nodes) if n not in HEADING_OFFSETS]
            if unset:
                print(f"  heading offset not set for node(s) {unset} -- their"
                      f" dead reckoning will walk along the raw IMU heading.",
                      flush=True)


def find_port():
    ports = list(serial.tools.list_ports.comports())
    for pat in ("usbserial", "usbmodem", "SLAB", "wchusb"):
        for p in ports:
            if pat.lower() in p.device.lower():
                return p.device
    return ports[0].device if ports else None


def serial_loop(port):
    while True:
        try:
            print(f"[serial] opening {port} @ {BAUD}")
            ser = serial.Serial(port, BAUD, timeout=1)
            hub.push({"type": "status", "msg": f"connected {port}"})
            buf = b""
            while True:
                chunk = ser.read(512)
                if chunk:
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        handle_line(line.decode("utf-8", "ignore"))
        except serial.SerialException as e:
            print(f"[serial] {e} — retry 2s")
            time.sleep(2)
        except Exception as e:
            print(f"[serial] {e}")
            time.sleep(2)


def replay(path):
    """Re-run a raw log through the current logic.

       This is how the turn gate was validated: replay the 23-Aug log with
       turn_gate_enable True and False and compare the step totals against
       what was actually walked."""
    print(f"Replaying {path}\n")
    n_still = n_move = 0
    last_when: Dict[int, float] = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            def num(k, d=0.0):
                try:
                    return float(row[k])
                except (KeyError, ValueError, TypeError):
                    return d
            r = {
                "node": int(num("node", 1)), "seq": int(num("seq")),
                "lat": num("lat"), "lng": num("lng"), "alt": int(num("alt")),
                "gps_speed": num("gps_speed"), "gps_course": num("gps_course"),
                "imu_heading": num("imu_heading"),
                "mag_heading": num("mag_heading"),
                "yaw_rate": num("yaw_rate"),
                "accel_peak_mg": int(num("accel_peak_mg")),
                "linacc_peak_mg": int(num("linacc_peak_mg")),
                "steps": int(num("steps")), "sats": int(num("sats")),
                "hdop": num("hdop", 99.9), "fix": int(num("fix")),
                "gps_age": num("gps_age"),
                "cal": [int(num("cal_sys")), int(num("cal_gyro")),
                        int(num("cal_accel")), int(num("cal_mag"))],
                "rssi": num("rssi"), "snr": num("snr"),
            }
            st = hub.nodes.setdefault(r["node"], NodeState(r["node"]))
            # Replay runs faster than real time, and the GPS speed check, the
            # turn gate and the cadence window all divide by elapsed time. So
            # they get the log's clock, not this computer's.
            try:
                when = datetime.fromisoformat(row["iso_time"]).timestamp()
            except (KeyError, TypeError, ValueError):
                # No usable timestamp: assume the nodes' normal 1 Hz.
                when = last_when.get(r["node"], 0.0) + 1.0
            last_when[r["node"]] = when
            o = st.update(r, when)
            # "moving" is only kept up to date in gps_primary mode. Counted
            # steps say the same thing in both modes.
            walking = o.get("dsteps", 0) > 0
            n_move += walking
            n_still += not walking
            turn = "TURN" if o.get("turning") else "    "
            print(f"N{o['node']} seq={o['seq']:<5} {o['src']:<5} "
                  f"{'MOVE' if walking else 'still':<5} "
                  f"hdg={o.get('heading',0):6.1f} d={o.get('dhdg',0):+7.1f} {turn} "
                  f"dst={o.get('dsteps_raw',0)}->{o.get('dsteps',0)} "
                  f"steps={o.get('steps',0):<5} "
                  f"out={o['lat']:.6f},{o['lng']:.6f}")

    print(f"\nmoving packets: {n_move}   still packets: {n_still}")
    print_step_report()


# ===========================================================================
app = FastAPI(title="Squad Tracker Backend v5")


@app.on_event("startup")
async def on_startup():
    hub.loop = asyncio.get_running_loop()


@app.get("/")
async def index():
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/api/state")
async def api_state():
    return {
        "nodes": list(hub.latest.values()),
        "packets_total": hub.total,
        "errors": hub.errors,
        "uptime_s": int(time.time() - hub.started),
        "raw_log": hub.raw_path.name,
        "config": CONFIG,
    }


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    hub.clients.add(ws)
    for rec in hub.latest.values():
        await ws.send_text(json.dumps(rec))
    try:
        while True:
            txt = await ws.receive_text()
            try:
                msg = json.loads(txt)
            except json.JSONDecodeError:
                continue
            if msg.get("type") == "click":
                handle_click(msg.get("lat"), msg.get("lng"))
            elif msg.get("type") == "set_heading":
                handle_set_heading(msg.get("bearing"), msg.get("node"))
    except WebSocketDisconnect:
        hub.clients.discard(ws)
    except Exception:
        hub.clients.discard(ws)


if STATIC_DIR.exists():
    app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--replay")
    ap.add_argument("--verbose", action="store_true",
                    help="print one decision line per packet (live diagnosis)")
    ap.add_argument("--no-turn-gate", action="store_true",
                    help="disable the step turn gate (raw node counts)")
    ap.add_argument("--turn-gate-deg", type=float,
                    help="rotation per packet above which steps are rejected")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--http-port", type=int, default=8000)
    args = ap.parse_args()

    global VERBOSE
    VERBOSE = args.verbose
    if args.no_turn_gate:
        CONFIG["turn_gate_enable"] = False
    if args.turn_gate_deg is not None:
        CONFIG["turn_gate_deg"] = args.turn_gate_deg

    if args.replay:
        replay(args.replay)
        return

    port = args.port or find_port()
    if not port:
        print("No serial port. Plug in the receiver or pass --port.")
        sys.exit(1)

    import threading
    threading.Thread(target=serial_loop, args=(port,), daemon=True).start()
    threading.Thread(target=keyboard_loop, daemon=True).start()
    print(f"Dashboard : http://localhost:{args.http_port}")
    print(f"Raw log   : {hub.raw_path}")
    print(f"Truth log : {hub.truth_path}   (click the map to add points)")
    print(f"Runs log  : {hub.runs_path}   ('n' to start a trial, 'e' to end it)")
    print(f"Turn gate : {'ON' if CONFIG['turn_gate_enable'] else 'OFF'} at "
          f"{CONFIG['turn_gate_deg']:.0f} deg/packet   (press 's' for the count)")
    uvicorn.run(app, host=args.host, port=args.http_port, log_level="warning")


if __name__ == "__main__":
    main()