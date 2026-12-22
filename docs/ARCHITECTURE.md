# Architecture

## System

```
┌──────────── tracker node (×3) ────────────┐
│ BNO055 IMU ─┐                             │
│ NEO-6M GPS ─┼─► ESP32 ─► SX1278 LoRa ─────┼──► 433 MHz
│ 18650 cell ─┘                             │
└───────────────────────────────────────────┘
                     │
                     ▼
        receiver dongle (ESP32 + SX1278) ─► USB serial
                     │
                     ▼
   laptop: server.py (position engine + logger) ─► browser map
```

## Design choice: raw data on the node, logic on the laptop

The nodes only measure and transmit. Step detection, heading and fusion run in Python on the laptop. This means:

- the algorithm can be changed without reflashing three nodes;
- every walk is logged raw, so any change can be replayed against the same data (`server.py --replay`, `compare_configs.py`).

## Radio

- 433 MHz LoRa (SX1278).
- The receiver is the clock master: it broadcasts a short beacon once a second, and each node times its own transmit slot from that beacon (time-division). An earlier version timed slots from each board's own boot clock, so the slots drifted and packets collided; the beacon fixed this.
- Measured delivery: 98–100% of packets with three nodes running together.

## Position engine

1. **Step detection:** peaks in the acceleration signal from the BNO055.
   - **Turn gate:** steps are ignored on any packet where the heading moved more than 25° since the last one. On a measured walk this removed the 5 false steps caused by turning (33 counted, 28 walked). It also drops real steps taken while turning, so a curved path reads short.
2. **Heading:** BNO055 fused orientation.
3. **Dead reckoning:** each step moves the position by the stride length along the current heading. Stride is 0.688 m, measured (5.5 m in 8 steps). An optional adaptive mode scales it by cadence and step strength, within 0.65–1.45×.
4. **GPS gating:** a fix is accepted only if
   - it implies a speed of 4 m/s or less, and
   - it is within 20 m of the dead-reckoning position.
5. **Fusion:** an accepted fix pulls the position by 5% of the difference. Rejected fixes are logged but ignored.

### Known limits

- **Slow spoofing:** each fix is judged only against the previous fix and the current estimate. A false position that drifts slowly stays inside both limits and drags the estimate along. Setting `gps_trust_alpha` to 0 switches GPS correction off.
- **Lost packets:** steps are capped at 2 m of movement per packet. After a lost packet, the next one carries two seconds of steps, and part of that distance is cut.

## Firmware versions

| Folder | Version | Used in trials? |
|---|---|---|
| `firmware/tracker/` | v21 (no node gate) | Yes |
| `firmware/tracker_v24_display/` | v24 (v21 + peer display) | No |
| `firmware/receiver/` | receiver v3 (beacon master) | Yes |
