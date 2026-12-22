# Testing

9 trials in two sessions, on tape-measured indoor corridors and outdoor routes, one wearer.

## Outdoor out-and-back walks

The wearer walked a route and returned to the start. The error is how far the final position is from the start.

| Walk | Distance | SAATHI (GPS correction off) | Plain GPS |
|---|---|---|---|
| 1 | 174.5 m | 3.6 m (2.1%) | 14.1 m |
| 2 | 160.6 m | 4.0 m (2.5%) | 10.5 m |

GPS conditions: 21–23 satellites, HDOP 0.5 (good sky view).

## Fake-GPS test

A 50 m error was added to the recorded GPS in software, in 12 directions, and the walks were replayed.

| | Mean error |
|---|---|
| GPS trusted as-is | 50.7 m |
| With speed + agreement checks | 8.5 m |

## Indoor corridor

5.0 ± 1.1% of distance walked.

## Radio link

98–100% of packets delivered, three nodes tracked at the same time.

## Stress tests in simulation

A simulated walker (288 m in 5 minutes) was fed through the real position engine.

| Fault | Position error | Fixes rejected |
|---|---|---|
| Honest GPS | 0 m | 0 |
| Sudden 50 m jump | 0 m | all of them |
| Slow drift, 0.5 m/s | 125 m | 0 |
| Slow drift, 1.0 m/s | 250 m | 0 |
| No GPS, 10% of packets lost | 8.3 m short | not applicable |

The checks stop jumps, not slow drift.

## Limits and next steps

- One wearer only. Step length varies between people.
- GPS faults were injected in software, not by real jamming or spoofing.
- Next: checkpoint routes, a second wearer, and a foot-mounted zero-velocity update.
