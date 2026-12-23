# SAATHI: squad tracking that keeps working without GPS

![SAATHI tracker nodes and receiver](docs/images/hardware.jpg)

SAATHI is a low-cost wearable tracking system. Each soldier wears a tracker node, and a map at the command post shows where every member of the squad is, even when GPS is jammed, spoofed or blocked by buildings. Position comes from counting steps and heading (dead reckoning), not from satellites.

It answers **Problem Definition Statement 38 (GNSS-independent positioning)** in the Indian Army Design Bureau's *Compendium of Problem Definition Statements 2025*.

| | |
|---|---|
| **Accuracy** | 2.1–2.5% of distance walked, GPS correction off |
| **Nodes** | 3 wearable trackers + 1 receiver |
| **Cost** | ₹5,630 per node, ₹18,128 for the full system |
| **Recognition** | Certificate of Excellence and Letter of Recommendation, MCEME, Indian Army (17 Oct 2026) |

▶️ **[Watch the demo run](https://youtu.be/VYW4o7F-mZg)**

> Built August–October 2026. Published to GitHub in December 2026.

## The idea

Most trackers trust the satellite fix and fall back to inertial sensing only when the fix is lost. SAATHI does the opposite: **dead reckoning always owns the position.** A GPS fix is let in only if it passes two checks, and then only at 5% weight:

1. **Speed check:** the fix must not imply a jump faster than 4 m/s.
2. **Agreement check:** the fix must be within 20 m of the dead-reckoning estimate.

A sudden false fix is thrown out, and a jammed GPS changes nothing. A patient spoofer is harder: a fake position that drifts slowly passes both checks and pulls the estimate with it. For that case, GPS correction can be switched off completely, which is how the walks below were measured.

## Results

| Test | Result |
|---|---|
| Two outdoor out-and-back walks (174.5 m, 160.6 m), GPS correction off | Ended **3.6 m (2.1%)** and **4.0 m (2.5%)** from the start point |
| Same walks with plain GPS (21–23 satellites, HDOP 0.5) | 14.1 m and 10.5 m |
| Replay with a simulated 50 m GPS error, 12 directions | Mean error **50.7 m → 8.5 m** with the checks on |
| Indoor corridor (tape-measured) | 5.0 ± 1.1% of distance |
| Three nodes at once | 98–100% packet delivery |

9 trials in two sessions. Full method and limits: [docs/TESTING.md](docs/TESTING.md).

**Limits**

- Tested by one wearer. GPS faults were injected in software, not by real jamming.
- Slow spoofing is not caught. In simulation, a fake GPS drifting at 0.5 m/s moved the position 125 m in 5 minutes.
- Lost radio packets shorten the track. In simulation, losing 10% of packets left the distance 8.3 m short over 288 m.

## How it works

```
BNO055 + NEO-6M ─► ESP32 node ─► 433 MHz LoRa ─► receiver dongle ─► USB ─► laptop
                                                                     (position engine + live map)
```

- Each node sends **raw** sensor data once a second in its own time slot.
- All the logic (step detection, heading, GPS gating, fusion) runs in `backend/server.py`, so it can be retuned and recorded walks replayed without reflashing.

Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

<p align="center"><img src="docs/images/nodes_closeup.jpg" width="48%" alt="Two tracker nodes"> <img src="docs/images/node_wiring.jpg" width="30%" alt="Node wiring"></p>

<p align="center"><img src="docs/images/command_post_map.jpg" width="70%" alt="Command-post map during a trial"></p>
<p align="center"><sub>The command-post map during a trial.</sub></p>

## Hardware

Per node: ESP32, BNO055 9-axis IMU, NEO-6M GNSS, Ra-02 (SX1278) 433 MHz LoRa radio, 18650 cell with charger, buck-boost regulator and fuel gauge. Part-by-part costing, including production estimates at 10, 100 and 1,000 units: [docs/BOM.md](docs/BOM.md).

## What's in this repo

| Folder | Contents |
|---|---|
| `firmware/tracker/` | Tracker node firmware used in the trials (set `NODE_ID` 1–3) |
| `firmware/tracker_v24_display/` | Newer tracker with a peer display (not used in the trials) |
| `firmware/receiver/` | Receiver dongle firmware |
| `backend/` | Python position engine, live dashboard, replay tools and a simulated sample log |
| `docs/` | Architecture, testing, parts list and timeline |

## Run it

```bash
cd backend
python3 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
python3 server.py --replay sample/raw_simulated.csv   # try it without hardware
python3 server.py --port /dev/cu.usbserial-XXXX       # live, with the receiver plugged in
```

The sample is **simulated**, not a recorded walk: three nodes walk about 80 m with no satellite signal. The replay prints each position and a step report. To watch it on the map instead:

```bash
python3 replay_dashboard.py --log sample/raw_simulated.csv --run 1 --speed 4 --inertial-only --wait
```

Then open http://localhost:8000/replay. The live dashboard is at http://localhost:8000. The map needs your own Google Maps API key: copy `backend/static/config.example.js` to `backend/static/config.js` and add it. If you change `index.html`, run `python3 make_replay_dashboard.py` to rebuild the replay page.

The recorded walks are not in this repo. `make_video_log.py` and `replay_three_node.py` need one of those logs, passed with `--log`.

**Firmware:** Arduino IDE with ESP32 board package 3.x and **RadioLib 6.6 to 7.x**. The trackers also need **TinyGPSPlus-ESP32**, **Adafruit BNO055** and **Adafruit Unified Sensor** (and `tracker_v24_display` needs **GFX Library for Arduino**). The tracker and receiver do not compile with RadioLib 8. Both compile with core 3.3 and RadioLib 7.4.

## Recognition

- **Certificate of Excellence** and **Letter of Recommendation**, Military College of Electronics and Mechanical Engineering (MCEME), Indian Army, 17 October 2026, after a live demonstration.
<p align="center"><img src="docs/images/mceme_recognition.jpg" width="48%" alt="Receiving the Certificate of Excellence at MCEME"> <img src="docs/images/mceme_certificate.jpg" width="48%" alt="MCEME Certificate of Excellence"></p>

- Submitted to the MoD iDEX Open Challenge and IRIS National Fair 2026–27 (results pending).

## Project history

See [docs/TIMELINE.md](docs/TIMELINE.md).

## Author

**Anvay Varshney** ([@Anvay2011](https://github.com/Anvay2011)). Individual project: designed, built, programmed and tested.

## Licence

[MIT](LICENSE) © 2026 Anvay Varshney
