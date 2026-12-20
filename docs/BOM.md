# Parts list and costing

Prices are in ₹ and come from my part-by-part costing sheet (prepared 15 Sep 2026). Retail prices include GST. "Verified" means taken from a real listing; "estimate" still needs a receipt or quote.

## One tracker node (prototype, as built)

| # | Item | Part | ₹ | Status |
|---|---|---|---|---|
| 1 | Microcontroller | ESP32 NodeMCU-32S dev board (38-pin) | 489 | Verified |
| 2 | IMU | GY-BNO055 breakout | 1,848 | Verified |
| 3 | GNSS | NEO-6M module with ceramic antenna | 624 | Verified |
| 4 | Radio | Ai-Thinker Ra-02 (SX1278) 433 MHz LoRa | 449 | Verified |
| 5 | Radio antenna | 433 MHz antenna + pigtail | 100 | Estimate |
| 6 | Display | GC9A01 1.28" round TFT (used by the v24 firmware) | 600 | Verified |
| 7 | Alert buttons | 4 × tactile push buttons | 20 | Estimate |
| 8 | Battery | 18650 Li-ion cell + holder | 230 | Estimate |
| 9 | Charger | TP4056 USB-C module | 40 | Estimate |
| 10 | Regulator | TPS63020 buck-boost module | 300 | Estimate |
| 11 | Fuel gauge | MAX17048 breakout | 450 | Estimate |
| 12 | Decoupling + switch | 470 µF + 10 µF at the Ra-02, power switch | 30 | Estimate |
| 13 | Build | Proto board, headers, wire, solder | 150 | Estimate |
| 14 | Enclosure + mount | 3D-printed case, strap | 300 | Estimate |
| | **Total per node** | | **5,630** | |

## Receiver dongle

| Item | Part | ₹ |
|---|---|---|
| Microcontroller | ESP32 NodeMCU-32S | 489 |
| Radio | Ai-Thinker Ra-02 (SX1278) | 449 |
| Antenna | 433 MHz antenna + pigtail | 100 |
| Cable | USB cable and wiring | 100 |
| Case | 3D-printed | 100 |
| **Total** | | **1,238** |

**Full prototype system** (3 nodes + 1 receiver, laptop not included): **₹18,128**.

## Production estimate (custom PCB)

| | 10 units | 100 units | 1,000 units |
|---|---|---|---|
| Cost per node, recurring | ₹8,729 | ₹6,529 | ₹5,589 |
| All-in per node (incl. one-time costs) | ₹15,029 | ₹10,659 | ₹6,302 |

Production swaps in a bare ESP32-WROOM-32E module, the u-blox MAX-M10S GNSS (multi-constellation, reports jamming and spoofing) and a 4-layer PCB. One-time costs (PCB spins, test jig, radio type approval, environmental testing, mould tooling) are placeholders until real quotes come in.

## Supply risks

- Bosch marks the BNO055 "not recommended for new designs".
- The NEO-6M listing used for the prototype price is a refurbished module.
- One distributor lists the Ra-02 as NRND (not recommended for new designs).
