/*
 * ============================================================================
 *  RAW TRACKER NODE  v21  -  ESP32 + NEO-6M + BNO055 + Ra-02
 *  THE TURN GATE IS GONE FROM THE NODE. It belongs on the laptop.
 * ============================================================================
 *
 *  THE WIRE FORMAT IS UNCHANGED -- RawPacket is still 39 bytes and the beacon
 *  is still 5 bytes, so receiver v3 does not need reflashing.
 *
 *  --------------------------------------------------------------------
 *  1. WHY v20's TURN GATE WAS REMOVED RATHER THAN RETUNED
 *  --------------------------------------------------------------------
 *  v20 blocked step counting whenever the instantaneous yaw rate exceeded
 *  45 deg/s, with hysteresis down to 20 deg/s and a 400 ms hold-off. Measured
 *  on the 23-Aug 10:55 walk: 14 raw peaks for 26 steps actually walked.
 *
 *      LEG 1   steps  9->14 = 5 in 10 s = 0.50 steps/s   linacc median 504 mg
 *      TURN    steps 14->14 = 0 in  5 s = 0.00 steps/s   linacc median 562 mg
 *      LEG 2   steps 15->21 = 6 in  5 s = 1.20 steps/s   linacc median 469 mg
 *
 *  Read the two legs together. Leg 1 was the MORE vigorous walking and it
 *  counted at less than half the rate of leg 2. Walking harder produced fewer
 *  steps. That inversion is the whole diagnosis: instantaneous yaw rate during
 *  normal gait routinely spikes past 45 deg/s from body and arm sway, and the
 *  harder you walk the more often it does. Every spike latched the gate for
 *  roughly 450 ms -- the 400 ms hold-off plus the refreshed step debounce --
 *  so at a couple of spikes per second the gate was latched almost
 *  continuously. The turn itself was correctly suppressed. So was half the
 *  walking.
 *
 *  THE UNDERLYING MISTAKE was already on the record and got ignored anyway.
 *  The v20 analysis established that instantaneous yaw rate does NOT separate
 *  turning from walking -- that is exactly why v19's version leaked steps
 *  through a turn's ramp-up and tail-off. v20 kept the same non-discriminating
 *  quantity and only made it stickier, which turned a gate that let a few
 *  extra steps in into one that deleted real ones. Making a bad discriminator
 *  more aggressive does not make it a good discriminator.
 *
 *  WHAT ACTUALLY SEPARATES THEM is net rotation over about a second:
 *        worst straight-leg packet : 16.4 deg   (23-Aug 10:02 log)
 *        gentlest turn packet      : 22.6 deg   (23-Aug 10:55 log)
 *  That test needs a one-second window, and one second is exactly one packet
 *  interval -- so the laptop can apply it directly to consecutive packets,
 *  with no extra state and no extra tuning knobs.
 *
 *  AND THE LAPTOP IS THE RIGHT PLACE ON PRINCIPLE. This sketch's own header
 *  has said since v14 that the node does no filtering and no decisions. That
 *  rule exists because a wrong threshold on the node costs a field test and a
 *  reflash, while a wrong threshold on the laptop costs one number and a
 *  replay of the log you already have. v20 broke the rule and immediately
 *  demonstrated why the rule is there.
 *
 *  So: this node counts every footstrike candidate it sees and reports it.
 *  server.py rejects the ones taken while rotating. rotWinDeg is still
 *  computed and printed as rot1s= so you can watch the quantity the laptop
 *  gates on, but NOTHING ON THE NODE READS IT.
 *
 *  --------------------------------------------------------------------
 *  2. MAGNETIC FIELD MAGNITUDE IS NOW REPORTED. Read this before blaming
 *     the power bank -- or exonerating it.
 *  --------------------------------------------------------------------
 *  In the same log, on all three nodes, cal_sys and cal_mag drop at the exact
 *  packet where linear acceleration crosses ~40 mg -> ~290 mg, i.e. the
 *  moment walking starts. N1 held 3:3:1:3 for 126 packets and then dropped
 *  within two packets of the first walking packet, and mag never recovered.
 *
 *  A calibration drop means the measured field stopped being consistent with
 *  the field the chip calibrated against. A STATIC magnet does not do that --
 *  hard-iron calibration exists precisely to absorb a constant vector, so a
 *  power bank at a FIXED distance and angle would calibrate to 3 and hold. A
 *  field that changes when you start moving is coming from something on the
 *  rig, and you have two candidates:
 *
 *    GEOMETRY  a loose power bank or 18650 changes its distance and angle to
 *              the BNO055 every stride. Dipole field falls off as 1/r^3, so
 *              5 cm at rest versus 3 cm mid-stride is a ~4-5x swing.
 *    CURRENT   the TPS63020 is a switching regulator with a wound inductor. Its
 *              field scales with the current it passes, which jumps when the
 *              Ra-02 keys up at 17 dBm and drifts as the 18650 sags. That is
 *              a variable source bolted to the same plate, much closer than
 *              the power bank.
 *
 *  So the log line now carries  B=44.1uT sw=1.2  -- field magnitude and how
 *  much it swung during the last second. Expect ~40-45 uT in Bangalore with
 *  nothing interfering. Well above ~60 uT, or a swing of more than a few uT
 *  while the board is STILL, is the disturbance showing itself directly.
 *
 *  Press 'm' in the serial monitor for a 30 s live magnetic survey at 5 Hz.
 *  Run it stationary, one power source at a time (see the README procedure).
 *
 *  NOTE ON cal_accel: it read 1 on N1 and 0 on N2/N3 for EVERY packet of that
 *  log. That is not a fault and not a drop -- it starts there. After
 *  restoring offsets from EEPROM the BNO055 only raises the accel status when
 *  it observes the device AT REST in several distinct orientations, which
 *  never happens during a walk. Bit 7 of calSys ("restored") was set on every
 *  packet, so the offsets were genuinely loaded. Ignore that digit -- or
 *  press 'a' for the guided six-orientation routine that will raise it.
 *
 *  --------------------------------------------------------------------
 *  3. CALIBRATION SAVING WAS A ONE-SHOT. Fixed.
 *  --------------------------------------------------------------------
 *  v19's maybeSaveCalibration() bailed out whenever the EEPROM flag was
 *  already 0x55, so after the very first successful save it never wrote
 *  again -- a later, better calibration could not replace an earlier, worse
 *  one except by pressing 's' manually. v20 saves once per session whenever
 *  the chip reports fully calibrated, which is both fresher and still gentle
 *  on the EEPROM.
 *
 *  ---- SERIAL COMMANDS ----
 *    s  force-save the BNO055 calibration to EEPROM
 *    a  guided accelerometer calibration (six orientations, live status)
 *    m  30 s magnetic field survey at 5 Hz -- the power bank test
 *    k  print calibration status and what each digit means
 *    z  zero the step counter and the turn-gate statistics
 *    g  toggle simulated GPS (only meaningful when GPS_SIMULATE is 1)
 *
 *
 *  THIS SKETCH DOES NO FILTERING, NO GATING, NO DECISIONS.
 *  It only reads sensors and broadcasts raw values. All the intelligence
 *  (moving/still detection, anchoring, dead reckoning, multipath rejection)
 *  now lives in the Python backend on the laptop, where it can be changed
 *  and re-tuned without reflashing anything.
 *
 *  WHAT IT SENDS (every TX_INTERVAL_MS):
 *    - raw GPS: lat, lng, alt, speed, course, sats, hdop, fix validity
 *    - raw IMU: heading, accel magnitude, linear accel magnitude, calibration
 *    - a step counter (raw peak count -- no cadence filtering, the laptop
 *      can apply whatever rules it wants)
 *    - packet sequence number so the laptop can spot dropped packets
 *
 *  >>> SET NODE_ID (1/2/3) PER BOARD. <<<
 *
 *  ---- BOARD ----  ESP32 Dev Module (esp32 core v3.x)
 *  ---- LIBS  ----  RadioLib 6.6.0+, TinyGPSPlus-ESP32,
 *                   Adafruit BNO055 + Adafruit Unified Sensor
 *  ---- WIRING ----
 *    NEO-6M : VCC->VIN(5V) GND->GND TX->GPIO16
 *    BNO055 : VIN->3V3 GND->GND SDA->GPIO21 SCL->GPIO22
 *    Ra-02  : VCC->3V3 GND->GND NSS->5 SCK->18 MISO->19 MOSI->23 RST->14 DIO0->2
 * ============================================================================
 */

#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <EEPROM.h>
#include <Arduino_GFX_Library.h>   // moononournation/Arduino_GFX -- GC9A01
#include <math.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// ---------------------------------------------------------------------------
//  Send one line to BOTH the USB serial monitor and the Bluetooth client.
//
//  Built with snprintf into a single buffer, then written verbatim to both,
//  rather than calling printf twice with the same format string. That removes
//  any chance of the two outputs drifting apart, and avoids relying on
//  SerialBT.printf, whose float handling is inconsistent across ESP32 core
//  versions -- the likely cause of every value arriving as 0 over Bluetooth
//  while the USB output was correct.
//
//  The hasClient() guard matters: without it SerialBT can block inside
//  sendPacket() when no phone is paired, disturbing the LoRa transmit timing.
// ---------------------------------------------------------------------------
char logLine[260];   // v20 lines carry field magnitude and turn state too

inline void emitLine(){
  Serial.println(logLine);
  if (SerialBT.hasClient()) SerialBT.println(logLine);
}
// ===========================================================================
#define NODE_ID          1
#define NUM_NODES        3
#define TX_INTERVAL_MS   1000     // 1 Hz

// ---------------------------------------------------------------------------
//  v19 -- BEACON-SYNCHRONISED TDMA
//
//  WHY THIS CHANGED. v18 staggered the three nodes using
//      phase = millis() % 1000;  slot = (NODE_ID-1) * 333;
//  but millis() is time-since-boot, and every board boots at a different
//  moment. Node 1 fired at ITS millis 0, node 2 at ITS millis 333 -- separated
//  in real time by an arbitrary constant set by the order the boards were
//  switched on. The offsets were decorative; the real phases were random.
//
//  Combined with the old airtime that was fatal, and worse than it looks.
//  RawPacket is 39 bytes -- not the 34 the old comment claimed; count the
//  fields. At SF9/CR4/7 a 39-byte packet occupies 341 ms of air. The slot was
//  333 ms, so EACH PACKET WAS LONGER THAN ITS OWN SLOT, and three of them
//  needed 1023 ms out of every 1000. The channel was oversubscribed by 2%
//  before any clock error was considered: three nodes could not fit, ever.
//
//  On top of that the SX1278 is a single half-duplex receiver -- while it
//  demodulates one packet it is deaf to the others. So one node captured the
//  channel and the other two effectively vanished. That is exactly the
//  "can't receive both packets at once" symptom.
//
//  THE FIX, in two parts:
//
//  (a) Less airtime. SF8 with CR4/5 cuts the packet from 341 ms to 154 ms.
//      With the beacon, three nodes now need 52% of the second instead of
//      102%. Costs about 5-6 dB of link budget versus SF9 -- fine at squad
//      separation, and both ends change together so nothing silently stops
//      decoding.
//
//  (b) A real shared clock. The RECEIVER now broadcasts a 5-byte beacon once
//      per second. Every node hears the same beacon at the same instant and
//      measures its slot from that, not from its own boot time. The clock is
//      common by construction, and it does not depend on GPS -- which is the
//      whole point of the project, since GPS is the thing being denied.
//
//  TIMELINE, from the start of each beacon (computed from Semtech AN1200.13,
//  not guessed):
//      0   -  62 ms  beacon on air        (5 bytes, SF8/CR4/5)
//      112 - 266 ms  node 1 packet        (39 bytes, 154 ms)
//      392 - 546 ms  node 2 packet
//      672 - 826 ms  node 3 packet
//      826 -1000 ms  quiet
//  Smallest gap between transmissions: 126 ms, and 174 ms spare before the
//  next beacon. The old design had a NEGATIVE margin.
//
//  IF THE BEACON IS LOST for BEACON_TIMEOUT_MS the node falls back to the old
//  free-running scheme so you still get data from a node out of beacon range.
//  The log marks this: "TX" = beacon-synced, "tx" = free-running.
// ---------------------------------------------------------------------------
#define BEACON_MAGIC       0xB7
#define BEACON_GUARD_MS    50     // wait after the beacon before node 1 talks
#define SLOT_SPACING_MS    280    // 154 ms packet + 126 ms guard
#define BEACON_TIMEOUT_MS  4000UL // no beacon this long -> free-run

// This node's transmit offset, measured from the end of each beacon.
#define SLOT_OFFSET_MS  (BEACON_GUARD_MS + (NODE_ID - 1) * SLOT_SPACING_MS)

// ---------------------------------------------------------------------------
//  GPS SIMULATION MODE
//  Set GPS_SIMULATE to 1 to inject a fixed position instead of reading the
//  real NEO-6M. This lets you test the ENTIRE pipeline -- LoRa link, dashboard,
//  motion detection, freeze/hold, and dead reckoning -- while the GPS module
//  is unavailable or has no sky view.
//
//  ONE-SHOT DROP: the simulated GPS is available for SIM_GPS_ON_MS after
//  boot, then goes LOST and STAYS LOST. No typing needed. This gives the
//  backend a clean origin to lock onto, then permanently hands over to dead
//  reckoning so you can walk and watch the estimate build.
//
//  To run it again, just press EN (reset) on the ESP32.
//
//  Serial commands if you want manual control:
//     g  -> force-toggle GPS now
//     s  -> force-save the BNO055 calibration to EEPROM
//
//  Set GPS_SIMULATE back to 0 once the real module works.
// ---------------------------------------------------------------------------
//  v18: SIMULATION OFF. The node now reads the real NEO-6M.
//  Set this back to 1 if you ever need to test indoors without sky view --
//  everything else (step detection, turn gate, heading, LoRa) is unchanged,
//  and the laptop's 'd' and 'r' commands work identically either way.
#define GPS_SIMULATE     0
#define SIM_LAT          28.612900      // example position (replace with your own)
#define SIM_LNG          77.229500
#define SIM_ALT          920            // metres
#define SIM_SATS         9
#define SIM_HDOP_X10     9              // 0.9

// AUTO-DROP DISABLED: the LAPTOP now decides when GPS is "lost" (press d
// in the server terminal). The node keeps sending a valid simulated fix
// so you can calibrate the IMU first, then start the test on demand.
#define SIM_AUTO_DROP    0              // 1 = drop GPS automatically after boot
#define SIM_GPS_ON_MS    5000UL         // GPS available for 5 s, then LOST forever

// ---------------------------------------------------------------------------
//  STEP DETECTION -- on LINEAR acceleration, not total.
//
//  The old version thresholded TOTAL accel at 11.6 m/s2 (1183 mg). Standing
//  still already reads ~1000 mg because of gravity, so the usable margin was
//  tiny and real walking peaks (1085-1242 mg) fell below the threshold.
//  Measured result: only 29-38% of steps were detected, which made the
//  implied stride 1.2-2.1 m instead of ~0.7 m.
//
//  LINEAR acceleration has gravity already removed by the BNO055 fusion
//  engine: 5-25 mg standing still, 185-1131 mg walking. A 120 mg threshold
//  sits ~7x above the noise floor and misses nothing.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
//  HEADING -- use the BNO055's OWN fusion output.
//
//  v9-v13 hand-rolled a complementary filter (gyro integrated, magnetometer
//  correcting drift). That was a mistake. The BNO055 in NDOF mode ALREADY
//  runs exactly that fusion internally, in Bosch's firmware, with correct
//  units, correct tilt compensation and correct gyro/mag weighting.
//
//  Reimplementing it introduced three bugs in succession:
//    v11 - used gyro.z (board axis) instead of rotation about true vertical,
//          so a 180 deg turn read 99 deg when the board was tilted ~57 deg
//    v13 - getEvent() returns gyro in RADIANS/s, integrated as deg/s,
//          scaling every rotation down by 57.3x (180 deg turn read 2.8 deg)
//    v10 - magnetometer weight tuned by guesswork
//
//  And the problem it was built to solve -- the magnetometer heading sweeping
//  62 deg during a straight walk -- turned out to be a POWER BANK sitting
//  beside the IMU. Once that was moved, cal_mag reached 3 and held.
//
//  Verified directly: a minimal sketch reading event.orientation.x reported
//  182 deg for a real 180 deg turn. So we simply use it.
//
//  KEEP THE MAGNETOMETER AWAY FROM: the power bank, the 18650, the buck-boost
//  converter and the LoRa module. That is the real fix.
// ---------------------------------------------------------------------------
#define HDG_UPDATE_MS    20       // rate limit for the yaw-rate telemetry only


//  TUNED IN v16 FROM A GROUND-TRUTHED WALK (15 steps + 180 turn + 15 steps):
//
//    walk 1 : 19 counted, 15 actual   (+4)
//    turn   :  2 counted,  0 actual   (+2)
//    walk 2 : 19 counted, 15 actual   (+4)
//    total  : 40 counted, 30 actual   (+10)
//
//  TWO DISTINCT CAUSES:
//
//  1. CADENCE SATURATION. True rate was 15 steps in ~11 s = 1.4 steps/s, but
//     the detector recorded 1.7-1.9 steps/s. At a 250 ms debounce it can fire
//     up to 4 steps/s, so a second peak within the same stride slips through.
//     450 ms caps it at 2.2 steps/s -- comfortably above real walking, below
//     where the spurious peaks land. Raise this further if you walk slowly.
//
//  2. TURNING COUNTED AS STEPS. During the 180 turn linacc peaked at 284 and
//     314 mg, inside the walking range of 201-527 mg, so acceleration alone
//     cannot separate them. The gyro can: rotation rate is high during a turn
//     and low while walking straight, so steps are suppressed above
//     STEP_MAX_YAW_DPS.
#define STEP_LIN_HI_MG   120.0f   // rise past this to begin a footstrike
#define STEP_PEAK_DROP   0.65f    // count the step once it falls to 65% of peak
#define STEP_DEBOUNCE_MS 450      // max ~2.2 steps/s (was 250 = 4.0/s)

// ---------------------------------------------------------------------------
//  v21: THERE IS NO TURN GATE ON THE NODE. This is deliberate, and it is a
//  reversal of v20.
//
//  v20 blocked steps whenever the instantaneous yaw rate exceeded 45 deg/s,
//  with hysteresis and a 400 ms hold-off. Measured result on the 23-Aug 10:55
//  walk: 14 raw peaks counted for 26 steps actually walked.
//
//    LEG 1  steps 9->14  = 5 in 10 s = 0.50 steps/s   linacc median 504 mg
//    TURN   steps 14->14 = 0 in  5 s = 0.00 steps/s   linacc median 562 mg
//    LEG 2  steps 15->21 = 6 in  5 s = 1.20 steps/s   linacc median 469 mg
//
//  Read those two legs together. Leg 1 was the MORE vigorous walking and it
//  counted at less than half the rate of leg 2. Walking harder produced fewer
//  steps. That inversion is the whole diagnosis: instantaneous yaw rate
//  during normal gait routinely spikes past 45 deg/s from body and arm sway,
//  and the harder you walk the more often it does. Each spike latched the
//  gate for ~450 ms (hold-off plus the refreshed debounce), so at a couple of
//  spikes per second the gate was latched essentially all the time.
//
//  THE UNDERLYING MISTAKE was already documented and then ignored. The v20
//  analysis established that instantaneous yaw rate does NOT separate turning
//  from walking -- that is precisely why v19's gate leaked. v20 kept the same
//  non-discriminating quantity and merely made it stickier, which converted a
//  gate that let a few extra steps through into one that deleted real ones.
//
//  What DOES separate them is net rotation over about a second:
//        worst straight-leg packet : 16.4 deg     (23-Aug 10:02 log)
//        gentlest turn packet      : 22.6 deg     (23-Aug 10:55 log)
//  That test needs a one-second window, which is exactly one packet interval,
//  so the laptop is the natural place for it -- and the laptop is where this
//  sketch's own header has said all decisions belong since v14.
//
//  So the node is a dumb peak counter again. It reports every footstrike
//  candidate it sees and lets server.py reject the ones that happened during
//  rotation. If the laptop's gate is wrong you change one number and replay
//  the log; if this sketch's gate is wrong you lose a field test, which is
//  what just happened.
//
//  rotWinDeg below is still computed, but it is TELEMETRY ONLY. It appears in
//  the serial log as rot1s= so you can watch the quantity the laptop gates
//  on. Nothing on the node reads it.
// ---------------------------------------------------------------------------
#define TURN_WIN_MS      1000     // window for the net-rotation telemetry
#define TURN_RING_MS     100
#define TURN_RING_N      (TURN_WIN_MS / TURN_RING_MS)

// ---------------------------------------------------------------------------
//  MAGNETIC DISTURBANCE DIAGNOSTICS
//
//  The BNO055's magnetometer output in NDOF is already hard-iron corrected,
//  so its MAGNITUDE should sit close to the local total field and stay there
//  as the board rotates. Bangalore is about 40-45 uT. A reading well above
//  that, or one that swings while the board is still, is interference from
//  something on the rig -- see the header.
// ---------------------------------------------------------------------------
#define MAG_EXPECT_UT    42.0f    // approximate local total field, Bangalore
#define MAG_SURVEY_MS    30000UL  // 'm' command runs this long
#define MAG_SURVEY_HZ    5

// ===========================================================================
#define LORA_FREQ 433.0
#define LORA_BW   125.0
#define LORA_SF   8
#define LORA_CR   5
#define LORA_SYNC 0x12
#define LORA_POWER 17
#define LORA_PREAMBLE 8
#define PIN_LORA_NSS 5
#define PIN_LORA_DIO0 2
#define PIN_LORA_RST 14
#define PIN_LORA_BUSY RADIOLIB_NC

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GPS_BAUD 9600

#define EEPROM_SIZE 64
#define CAL_FLAG_ADDR 0

// ===========================================================================
SX1278 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_BUSY);
TinyGPSPlus gps;
HardwareSerial GPSSerial(2);
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

bool bnoOk = false;
bool calRestored = false;   // true if offsets were loaded from EEPROM at boot
uint16_t seqCounter = 0;
bool     simGpsOn     = true;    // current simulated GPS state
bool     simAuto      = true;    // auto-cycle enabled
uint32_t simPhaseMs   = 0;       // millis() when the current phase began
uint32_t stepsAtDrop  = 0;       // step count at the moment GPS was dropped

// raw step counting (relative peak detector)
bool     inPeak = false;
float    peakMg = 0.0f;
uint32_t lastStepMs = 0;
uint32_t stepCount = 0;

// peak trackers, reset each transmit window
float peakAccel = 0;
float peakLinAccel = 0;

// heading telemetry (the BNO055 does the fusion; these are for the log only)
float    lastYawRate   = 0.0f;    // deg/s about true vertical, diagnostics
float    totalRotation = 0.0f;    // deg, |rotation| accumulated, sanity check
uint32_t lastHdgMs     = 0;

// ---- rotation telemetry (v21: TELEMETRY ONLY, nothing gates on it) ---------
float    rotWinDeg     = 0.0f;    // |net heading change| over TURN_WIN_MS
float    hdgRing[TURN_RING_N];    // heading history, TURN_RING_MS apart
uint8_t  hdgRingIdx    = 0;
bool     hdgRingFull   = false;
uint32_t lastRingMs    = 0;

// ---- v20 magnetic diagnostics ---------------------------------------------
float    magUt         = 0.0f;    // latest field magnitude, microtesla
float    magUtMin      = 1e9f;    // min/max over the current transmit window
float    magUtMax      = -1e9f;
float    magUtLast     = 0.0f;    // magnitude reported in the last packet
float    magSwingLast  = 0.0f;    // max-min over the last window
bool     magSurveyOn   = false;
uint32_t magSurveyEnd  = 0;
uint32_t magSurveyNext = 0;
float    magSurveyMin  = 1e9f, magSurveyMax = -1e9f;
uint32_t magSurveyN    = 0;
double   magSurveySum  = 0.0;

// ---- v20 calibration bookkeeping ------------------------------------------
bool     calSavedThisSession = false;
uint32_t lastCalHintMs = 0;

float getHeading();
float getMagHeading();
void  updateHeading();

// ---------------------------------------------------------------------------
//  RAW packet -- 39 bytes on the wire. No processed position, no decisions.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)
struct RawPacket {
  uint8_t  magic;         // 0xA6 (different from old 0xA5 to avoid confusion)
  uint8_t  nodeId;
  uint16_t seq;
  int32_t  lat;           // deg * 1e7  (extra precision for the laptop)
  int32_t  lng;           // deg * 1e7
  int16_t  altM;
  uint16_t speedCms;      // GPS doppler speed, cm/s
  uint16_t courseCdeg;    // GPS course over ground, centi-degrees
  uint16_t headingCdeg;   // gyro-fused heading (what DR uses), centi-degrees
  uint16_t magHdgCdeg;    // RAW magnetometer heading, for comparison
  int16_t  yawRateCdps;   // gyro yaw rate, centi-deg/s (sign shows turn dir)
  uint16_t accelPeakMg;   // peak |accel| this window, milli-g
  uint16_t linAccPeakMg;  // peak |linear accel| this window, milli-g
  uint16_t stepCount;     // cumulative raw step peaks
  uint8_t  sats;
  uint8_t  hdopX10;
  uint8_t  fixValid;      // 1 = GPS reports a valid fix
  uint8_t  gpsAgeDs;      // age of fix in deci-seconds (255 = very old/none)
  uint8_t  calSys;        // BNO calibration 0-3 each
  uint8_t  calGyro;
  uint8_t  calAccel;
  uint8_t  calMag;
  uint8_t  crc;
};
#pragma pack(pop)

// ---------------------------------------------------------------------------
//  BEACON -- 5 bytes, sent by the receiver dongle once per second.
//  Its only job is to give every node the same instant to count from.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)
struct BeaconPacket {
  uint8_t  magic;      // 0xB7
  uint16_t seq;        // beacon counter, lets the laptop measure cycle loss
  uint8_t  numNodes;   // how many slots the receiver expects
  uint8_t  crc;
};
#pragma pack(pop)

// ===========================================================================
//  ROUND DISPLAY  (GC9A01, 1.28" 240x240 IPS) + ON-NODE DEAD RECKONING
// ===========================================================================
//
//  WHAT THIS ADDS, AND WHAT IT DELIBERATELY DOES NOT.
//
//  The node now works out its OWN position so it can draw itself on a screen.
//  It does NOT send that position anywhere and it does NOT change the radio
//  packet by a single byte. RawPacket is still exactly 39 bytes and the v3
//  receiver works untouched. That was deliberate for this first build: putting
//  own-position on the wire costs 8 bytes and forces a coordinated reflash of
//  every node AND the dongle, and there is no reason to pay that while only
//  one screen exists to look at.
//
//  THE LAPTOP IS STILL THE AUTHORITY. server.py keeps computing position from
//  raw telemetry with the turn gate, the adaptive stride model, heading
//  offsets and GPS fusion. What runs here is a deliberately SIMPLER estimate:
//  fixed stride, fused heading straight off the BNO055, and a gentle GPS
//  nudge. It exists to put a dot on 240x240 pixels, not to be quoted in a
//  report. Expect the two to disagree, and trust the laptop.
//
//  Keeping it simple is the point. A second full copy of the server algorithm
//  on the ESP32 would be a second thing to debug, a second thing to retune,
//  and a second set of numbers that disagree with the first.
//
//  PEER SLOTS ARE BUILT BUT EMPTY. The radar can draw two other nodes. With
//  one node on the bench nothing appears, and that is correct, not a fault.
//  Nodes currently discard each other's packets (see serviceBeacon). Wiring
//  peers up is the next step and needs the 8-byte packet change above.
//
//  WIRING -- the display sits on the ESP32's SECOND SPI bus, not the Ra-02's.
//  Sharing one bus would let a ~23 ms screen refresh collide with a LoRa
//  transaction mid-slot. Two buses makes that impossible rather than unlikely.
//
//      TFT SCL/SCK  -> GPIO25       TFT CS  -> GPIO33
//      TFT SDA/MOSI -> GPIO26       TFT DC  -> GPIO27
//      TFT RES      -> GPIO32       TFT BLK -> not wired (see note below)
//      TFT VCC      -> 3.3V         TFT GND -> GND
//
//  The Ra-02 keeps VSPI on 18/19/23 with NSS 5, RST 14, DIO0 2. Untouched.
//  Checked against every pin already in use on this board before wiring
//  these in: Ra-02 (5,18,19,23,14,2), BNO055 I2C (21,22), GPS UART (16,17).
//  No collisions.
//
//  NO BACKLIGHT PIN IN THIS WIRING. Your table has five signals -- VCC, GND,
//  SCL, SDA, RES, DC, CS -- and no BLK. On many GC9A01 boards that means the
//  backlight LED is wired straight to VCC through a resistor: always on,
//  full brightness, no code control. TFT_BL is left defined below in case
//  your board turns out to have a separate pad, but tftSetBacklight() is
//  wrapped so it silently does nothing if TFT_BL is left disconnected --
//  it will not stop the display from working either way.
//
//  This matters beyond convenience: a screen that cannot dim is lit at full
//  brightness in the dark, which is the light-discipline problem raised
//  earlier for this project. If there is a BLK pad on the board, wire it and
//  set TFT_BL to that GPIO. If the backlight is hard-tied to VCC, the fix is
//  a small N-channel MOSFET between the LED and ground, gated from a spare
//  GPIO -- not a firmware change.
//
//  BEFORE YOU BLAME THE CODE. Cheap GC9A01 boards vary. Two things go wrong
//  often enough to check first:
//    - colours inverted or red/blue swapped -> flip TFT_IS_IPS below
//    - image rotated or mirrored            -> change TFT_ROTATION (0..3)
//  Neither is a software bug; they are panel variants.
// ---------------------------------------------------------------------------
#define TFT_ENABLE    1        // set 0 to build with no display attached

#define TFT_SCK   25
#define TFT_MOSI  26
#define TFT_CS    33
#define TFT_DC    27
#define TFT_RST   32
#define TFT_BL    -1   // no BLK pin in this wiring -- see the note above.
                       // Set to a real GPIO if your board has a BLK pad.

#define TFT_ROTATION  0        // 0..3 if the image is rotated
#define TFT_IS_IPS    true     // false if colours look inverted

#define CX    120              // centre of the round face
#define CY    120
#define R_OUT 116              // outer ring radius
// north-up now DEFAULT: the arrow itself rotates as you turn, which is
// immediately visible and checkable against a hand compass. Heading-up (the
// arrow fixed pointing up, the world rotating around it) needs something
// asymmetric to show that rotation -- with only concentric circles and no
// map, there was nothing to actually see turn, which is why the screen
// looked frozen. The N marker below now orbits properly in heading-up mode
// if you switch back once there are peers or a reference to rotate against.
#define HEADING_UP 0           // 0 = north-up, arrow rotates (default, use
                               //     this for solo bench testing)
                               // 1 = arrow fixed up, world rotates

// Backlight. Full brightness is a liability at night, so this is PWM from the
// start rather than bolted on later. 'b' cycles it in the serial monitor.
#define TFT_BL_CH      0
#define TFT_BL_FREQ 5000
#define TFT_BL_RES     8
const uint8_t BL_LEVELS[] = {255, 90, 25, 0};   // full, dim, night, blackout
uint8_t blIndex = 0;

// ---- on-node dead reckoning state ----------------------------------------
// STRIDE_M_NODE is intentionally its own constant and NOT the value tuned in
// server.py. This is a separate estimator; giving it its own name stops the
// two quietly drifting apart under one label.
#define STRIDE_M_NODE       0.688f
#define NODE_GPS_ALPHA      0.05f    // nudge 5% toward a plausible fix
#define NODE_GPS_MAX_JUMP_M 20.0f

double   drLat = 0.0, drLng = 0.0;
bool     drHasOrigin = false;
uint32_t drLastSteps = 0;
float    drTravelledM = 0.0f;
bool     drGpsFresh = false;
float    nodeHdgOffset = 0.0f;   // 'h' aligns the display like the laptop does

struct PeerDot { bool valid; double lat, lng; uint32_t lastMs; };
PeerDot peers[4];                // empty until peers are wired up

#if TFT_ENABLE
SPIClass tftSPI(HSPI);
Arduino_DataBus *tftBus = nullptr;
Arduino_GFX     *gfx    = nullptr;
#endif

// Previous dynamic-element state, so each frame erases only what moved.
// A full 240x240 clear is 115 kB over SPI every frame; this touches a few
// dozen pixels instead. That is the difference between a readable screen and
// a flickering one that eats the battery.
int16_t prevArrow[6] = {0, 0, 0, 0, 0, 0};
bool    prevArrowValid = false;
int16_t prevN[2] = {0, 0};
bool    prevNValid = false;
char    prevLine1[24] = "";
char    prevLine2[24] = "";

static inline double metresPerDegLng(double latDeg){
  return 111320.0 * cos(latDeg * DEG_TO_RAD);
}

static inline float wrap360(float d){
  while(d <    0.0f) d += 360.0f;
  while(d >= 360.0f) d -= 360.0f;
  return d;
}

// Advance the local estimate. Called once per detected step.
void nodeDrStep(float headingDeg){
  if(!drHasOrigin) return;
  double rad = wrap360(headingDeg + nodeHdgOffset) * DEG_TO_RAD;
  drLat += (STRIDE_M_NODE * cos(rad)) / 111320.0;
  double mpl = metresPerDegLng(drLat);
  if(fabs(mpl) > 1.0) drLng += (STRIDE_M_NODE * sin(rad)) / mpl;
  drTravelledM += STRIDE_M_NODE;
}

// Offer a GPS fix to the local estimate. Same shape as the server's rule:
// the fix is a suggestion, not a command.
void nodeDrGps(double glat, double glng){
  if(!drHasOrigin){
    drLat = glat; drLng = glng; drHasOrigin = true;
    return;
  }
  double dLat = (glat - drLat) * 111320.0;
  double dLng = (glng - drLng) * metresPerDegLng(drLat);
  double err  = sqrt(dLat * dLat + dLng * dLng);
  // A fix disagreeing with the inertial estimate by more than 20 m means the
  // receiver is wrong, not us -- the same 20 m rule the laptop uses, for the
  // same measured reason (a 57 m offset once dragged the position 35 m off
  // course when the limit was 60 m).
  if(err > NODE_GPS_MAX_JUMP_M) return;
  drLat += NODE_GPS_ALPHA * (glat - drLat);
  drLng += NODE_GPS_ALPHA * (glng - drLng);
}

#if TFT_ENABLE
void tftSetBacklight(uint8_t level){
#if TFT_BL >= 0
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(TFT_BL, level);        // core 3.x addresses the PIN
#else
  ledcWrite(TFT_BL_CH, level);     // core 2.x addresses the CHANNEL
#endif
#else
  (void)level;                     // no BLK pin wired -- nothing to drive
#endif
}

// Static furniture: rings, ticks, node label. Drawn once and never redrawn,
// so the per-frame cost is only the few things that actually move.
void tftDrawStatic(){
  gfx->fillScreen(RGB565_BLACK);
  gfx->drawCircle(CX, CY, R_OUT,       RGB565(40, 70, 45));
  gfx->drawCircle(CX, CY, R_OUT * 2/3, RGB565(28, 48, 32));
  gfx->drawCircle(CX, CY, R_OUT / 3,   RGB565(28, 48, 32));
  gfx->drawLine(CX, CY - R_OUT, CX, CY + R_OUT, RGB565(22, 36, 25));
  gfx->drawLine(CX - R_OUT, CY, CX + R_OUT, CY, RGB565(22, 36, 25));
  gfx->setTextSize(1);
  gfx->setTextColor(RGB565(120, 200, 130));
  gfx->setCursor(8, 8);
  gfx->printf("N%d", NODE_ID);
  // The "N" (true north) marker used to be drawn once, right here, at a
  // fixed position. That is correct for north-up (it never needs to move)
  // but WRONG for heading-up: in that mode you rotate under a fixed arrow,
  // so north has to swing around the ring to stay honest. A static label
  // was the actual reason the heading-up screen looked frozen -- the one
  // element that should have shown your turning wasn't being redrawn at
  // all. It is now drawn per-frame in tftDrawFrame() instead.
}

void tftEraseArrow(){
  if(!prevArrowValid) return;
  gfx->fillTriangle(prevArrow[0], prevArrow[1], prevArrow[2],
                    prevArrow[3], prevArrow[4], prevArrow[5], RGB565_BLACK);
  prevArrowValid = false;
}

void tftDrawFrame(float headingDeg, bool gpsOk, uint32_t steps){
  float h = wrap360(headingDeg + nodeHdgOffset);
#if HEADING_UP
  float arrowDeg = 0.0f;
#else
  float arrowDeg = h;
#endif

  tftEraseArrow();

  // The N marker: fixed at top in north-up (it never needs to move, since
  // the display itself doesn't rotate); orbiting the outer ring in
  // heading-up, at the bearing opposite your current heading -- that is
  // where true north actually sits relative to the direction you face.
  if(prevNValid){
    gfx->setTextColor(RGB565_BLACK);
    gfx->setCursor(prevN[0], prevN[1]);
    gfx->print("N");
  }
  float nBrgDeg = 0.0f;
#if HEADING_UP
  nBrgDeg = -h;
#endif
  float nRad = nBrgDeg * DEG_TO_RAD;
  int16_t nx = CX + (int16_t)((R_OUT - 10) * sin(nRad)) - 3;
  int16_t ny = CY - (int16_t)((R_OUT - 10) * cos(nRad)) - 4;
  gfx->setTextColor(RGB565(120, 200, 130));
  gfx->setCursor(nx, ny);
  gfx->print("N");
  prevN[0] = nx; prevN[1] = ny; prevNValid = true;

  float a  = arrowDeg * DEG_TO_RAD;
  float ca = cos(a), sa = sin(a);
  int16_t x0 = CX + (int16_t)( 16 * sa),        y0 = CY - (int16_t)( 16 * ca);
  int16_t x1 = CX + (int16_t)(-8 * sa + 7 * ca), y1 = CY - (int16_t)(-8 * ca - 7 * sa);
  int16_t x2 = CX + (int16_t)(-8 * sa - 7 * ca), y2 = CY - (int16_t)(-8 * ca + 7 * sa);
  uint16_t col = gpsOk ? RGB565(150, 230, 110) : RGB565(240, 190, 60);
  gfx->fillTriangle(x0, y0, x1, y1, x2, y2, col);
  prevArrow[0] = x0; prevArrow[1] = y0; prevArrow[2] = x1;
  prevArrow[3] = y1; prevArrow[4] = x2; prevArrow[5] = y2;
  prevArrowValid = true;

  // Text is erased by reprinting the OLD string in black, which touches only
  // the pixels the old glyphs occupied.
  char l1[24], l2[24];
  snprintf(l1, sizeof(l1), "%s %3d", gpsOk ? "GPS" : "DR ", (int)h);
  snprintf(l2, sizeof(l2), "%lu st %.0fm", (unsigned long)steps, drTravelledM);

  gfx->setTextSize(1);
  if(strcmp(l1, prevLine1) != 0){
    gfx->setTextColor(RGB565_BLACK); gfx->setCursor(CX - 30, CY + R_OUT - 34); gfx->print(prevLine1);
    gfx->setTextColor(col);   gfx->setCursor(CX - 30, CY + R_OUT - 34); gfx->print(l1);
    strncpy(prevLine1, l1, sizeof(prevLine1) - 1);
  }
  if(strcmp(l2, prevLine2) != 0){
    gfx->setTextColor(RGB565_BLACK); gfx->setCursor(CX - 36, CY + R_OUT - 22); gfx->print(prevLine2);
    gfx->setTextColor(RGB565(150, 230, 110));
    gfx->setCursor(CX - 36, CY + R_OUT - 22); gfx->print(l2);
    strncpy(prevLine2, l2, sizeof(prevLine2) - 1);
  }

  // Peer dots. Nothing to draw yet -- see the note at the top of this block.
  for(int i = 1; i <= 3; i++){
    if(i == NODE_ID || !peers[i].valid) continue;
    if(millis() - peers[i].lastMs > 10000UL){ peers[i].valid = false; continue; }
    double dN = (peers[i].lat - drLat) * 111320.0;
    double dE = (peers[i].lng - drLng) * metresPerDegLng(drLat);
    float rng = sqrt(dN * dN + dE * dE);
    float brg = atan2(dE, dN) * RAD_TO_DEG;
#if HEADING_UP
    brg -= h;
#endif
    float rr = (rng > 100.0f) ? (R_OUT - 10)
                              : (rng / 100.0f) * (R_OUT - 10);
    int16_t px = CX + (int16_t)(rr * sin(brg * DEG_TO_RAD));
    int16_t py = CY - (int16_t)(rr * cos(brg * DEG_TO_RAD));
    gfx->fillCircle(px, py, 6,
                    (i == 2) ? RGB565(133, 183, 235) : RGB565(175, 169, 236));
  }
}

void tftInit(){
#if TFT_BL >= 0
  pinMode(TFT_BL, OUTPUT);
  // ESP32 Arduino core 3.x replaced ledcSetup()/ledcAttachPin() with a single
  // ledcAttach(). Both spellings are here so this compiles on either core --
  // if you get "ledcSetup was not declared", you are on 3.x and this branch
  // is already handling it.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(TFT_BL, TFT_BL_FREQ, TFT_BL_RES);
#else
  ledcSetup(TFT_BL_CH, TFT_BL_FREQ, TFT_BL_RES);
  ledcAttachPin(TFT_BL, TFT_BL_CH);
#endif
  tftSetBacklight(BL_LEVELS[blIndex]);
#else
  Serial.println("!! No BLK pin wired (TFT_BL = -1). Backlight is whatever");
  Serial.println("!! the board wires it to -- usually always-on at full");
  Serial.println("!! brightness. 'b' will do nothing until a pin is set.");
#endif

  tftSPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tftBus = new Arduino_HWSPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI,
                             GFX_NOT_DEFINED, &tftSPI);
  gfx = new Arduino_GC9A01(tftBus, TFT_RST, TFT_ROTATION, TFT_IS_IPS);
  if(!gfx->begin()){
    Serial.println("!! GC9A01 begin() failed -- check wiring and the TFT_* pins");
    return;
  }
  tftDrawStatic();
  Serial.println(">>> GC9A01 ready. 'b' backlight, 'j' zero heading, 'o' clear DR origin.");
}

// Called from loop(). Rate-limited: the BNO055 updates at 100 Hz but a human
// cannot read faster than a few frames a second, and every frame costs SPI
// time and backlight-independent current.
void tftService(){
  static uint32_t lastMs = 0;
  if(gfx == nullptr) return;
  if(millis() - lastMs < 200) return;      // 5 Hz
  lastMs = millis();

  // Feed the local estimator from the same step counter the packet uses, so
  // the screen and the radio can never disagree about how many steps happened.
  if(stepCount != drLastSteps){
    uint32_t newSteps = stepCount - drLastSteps;
    drLastSteps = stepCount;
    float hdg = getHeading();
    for(uint32_t i = 0; i < newSteps && i < 20; i++) nodeDrStep(hdg);
  }

  bool haveFix = gps.location.isValid() && gps.location.age() < 3000;
  if(haveFix) nodeDrGps(gps.location.lat(), gps.location.lng());

  tftDrawFrame(getHeading(), haveFix, stepCount);
}
#endif  // TFT_ENABLE

// ---- beacon synchronisation state ----
volatile bool loraIrq   = false;   // DIO0 fired (RxDone, or our own TxDone)
volatile bool txBusy    = false;   // true while radio.transmit() is blocking
bool     beaconSynced   = false;   // have we heard a beacon recently?
uint32_t lastBeaconMs   = 0;       // millis() when the last beacon finished
uint32_t txDueMs        = 0;       // when this node should transmit next
bool     txArmed        = false;   // one transmission per beacon
uint16_t lastBeaconSeq  = 0;

void IRAM_ATTR onLoraIrq(){ loraIrq = true; }

uint8_t xorCrc(const uint8_t *b, size_t n){
  uint8_t c=0; for(size_t i=0;i<n;i++) c^=b[i]; return c;
}

void serviceGps(uint32_t ms){
  uint32_t t0=millis();
  while(millis()-t0<ms){ while(GPSSerial.available()) gps.encode(GPSSerial.read()); }
}

// ---------------------------------------------------------------------------
//  BNO055 calibration persistence (still worth keeping on the node)
// ---------------------------------------------------------------------------
void loadCalibration(){
  if(!bnoOk) return;
  if(EEPROM.read(CAL_FLAG_ADDR)!=0x55) return;
  adafruit_bno055_offsets_t off;
  uint8_t *pp=(uint8_t*)&off;
  for(uint16_t i=0;i<sizeof(off);i++) pp[i]=EEPROM.read(CAL_FLAG_ADDR+1+i);
  bno.setSensorOffsets(off);
  calRestored = true;
  Serial.println(">>> Loaded saved BNO055 calibration from EEPROM.");
  Serial.println(">>> (CAL will read 0 until the chip sees motion -- this is");
  Serial.println(">>>  normal BNO055 behaviour. The offsets ARE active.)");
}
// v20 FIX. v19 read:
//     if(EEPROM.read(CAL_FLAG_ADDR)==0x55) return;
// which meant that once ANY calibration had been saved, the auto-saver was
// permanently dead. A later and better calibration could never replace an
// earlier and worse one except by pressing 's' by hand -- so whatever went in
// first stayed in forever, and got restored at every boot.
//
// v20 saves once per session instead of once per lifetime: fresh enough to
// keep improving, rare enough that the EEPROM cell is in no danger.
void maybeSaveCalibration(){
  if(!bnoOk || calSavedThisSession) return;
  if(!bno.isFullyCalibrated()) return;
  adafruit_bno055_offsets_t off;
  // Note: the Adafruit library's getSensorOffsets() itself returns false
  // unless the chip reports fully calibrated, so this cannot capture a
  // half-done calibration even if the check above were removed.
  if(!bno.getSensorOffsets(off)) return;
  uint8_t *pp=(uint8_t*)&off;
  for(uint16_t i=0;i<sizeof(off);i++) EEPROM.write(CAL_FLAG_ADDR+1+i,pp[i]);
  EEPROM.write(CAL_FLAG_ADDR,0x55); EEPROM.commit();
  calSavedThisSession = true;
  Serial.println(">>> BNO055 fully calibrated -- saved to EEPROM (this session).");
}

// Periodic nudge if the accelerometer never comes up. It will not rise on its
// own during a walk, and a node running with accel=0 has a worse gravity
// vector, which feeds straight into the linear-acceleration figure that step
// detection depends on.
void maybeCalHint(){
  if(!bnoOk) return;
  uint32_t now = millis();
  if(now - lastCalHintMs < 60000UL) return;
  lastCalHintMs = now;
  uint8_t s=0,g=0,ac=0,m=0;
  bno.getCalibration(&s,&g,&ac,&m);
  if(ac < 3){
    Serial.printf("\n  (accel calibration is %d. It will not rise by itself --\n"
                  "   press 'a' for the guided six-orientation routine.)\n\n", ac);
  }
}

// ---------------------------------------------------------------------------
//  Poll IMU fast: track peaks and count raw step candidates.
//  NO cadence filtering here -- laptop decides what counts as a real step.
// ---------------------------------------------------------------------------
void pollImu(){
  if(!bnoOk) return;

  updateHeading();          // keep the gyro-fused heading current

  sensors_event_t a, la;
  bno.getEvent(&a,  Adafruit_BNO055::VECTOR_ACCELEROMETER);
  bno.getEvent(&la, Adafruit_BNO055::VECTOR_LINEARACCEL);

  float mag = sqrtf(a.acceleration.x*a.acceleration.x +
                    a.acceleration.y*a.acceleration.y +
                    a.acceleration.z*a.acceleration.z);
  float lmag = sqrtf(la.acceleration.x*la.acceleration.x +
                     la.acceleration.y*la.acceleration.y +
                     la.acceleration.z*la.acceleration.z);

  if(mag  > peakAccel)    peakAccel = mag;
  if(lmag > peakLinAccel) peakLinAccel = lmag;

  // Step detection now runs on LINEAR acceleration in milli-g.
  float lmag_mg = lmag / 9.80665f * 1000.0f;

  uint32_t now = millis();

  // ---- PLAIN RELATIVE PEAK DETECTION. NO TURN GATE. ------------------
  // Every footstrike candidate is counted and reported. Rejecting the ones
  // that happened during rotation is the laptop's job -- see the long note at
  // the top of the file for why the node is the wrong place for that test.
  //
  // The two rules that remain are both baseline-independent and both were
  // validated against ground-truthed walks:
  //   STEP_LIN_HI_MG   arm the detector once the signal rises past 120 mg,
  //                    which sits ~7x above the 5-25 mg standing-still floor.
  //   STEP_PEAK_DROP   count the step when the signal falls to 65% of ITS OWN
  //                    peak. Relative, so it still works while turning, when
  //                    the signal never returns to any fixed floor. An
  //                    absolute floor measured 26 steps on a straight walk
  //                    versus 7 on a turning walk of the same length.
  //   STEP_DEBOUNCE_MS caps the rate at ~2.2 steps/s against a true 1.4.
  if(!inPeak){
    if(lmag_mg > STEP_LIN_HI_MG && (now - lastStepMs) > STEP_DEBOUNCE_MS){
      inPeak = true;
      peakMg = lmag_mg;
    }
  } else {
    if(lmag_mg > peakMg) peakMg = lmag_mg;      // still rising
    if(lmag_mg < peakMg * STEP_PEAK_DROP){      // fallen off the peak
      inPeak = false;
      lastStepMs = now;
      stepCount++;
    }
  }
}

// ---------------------------------------------------------------------------
//  HEADING: read the BNO055's fused Euler yaw directly. The chip has already
//  combined gyro + accelerometer + magnetometer and tilt-compensated the
//  result, so nothing further is needed here.
// ---------------------------------------------------------------------------
float getHeading(){
  if(!bnoOk) return 0.0f;
  sensors_event_t ev;
  bno.getEvent(&ev, Adafruit_BNO055::VECTOR_EULER);
  float h = ev.orientation.x;
  while(h <   0.0f) h += 360.0f;
  while(h >= 360.0f) h -= 360.0f;
  return h;
}

// Same value; kept so the packet's mag_heading field stays populated and the
// two columns can still be compared in the logs.
float getMagHeading(){
  return getHeading();
}

// ---------------------------------------------------------------------------
//  Telemetry only: true yaw rate about vertical, and cumulative rotation.
//  These no longer drive the heading -- they exist so the log can show what
//  the gyro is doing. getVector() returns deg/s (getEvent returns rad/s).
// ---------------------------------------------------------------------------

// Signed shortest angular difference, -180..+180. Every heading comparison in
// this sketch goes through here; comparing raw 0-360 values directly is how
// you get a 359 -> 1 transition reported as a 358 degree turn.
static inline float wrap180(float d){
  while(d >  180.0f) d -= 360.0f;
  while(d < -180.0f) d += 360.0f;
  return d;
}

void updateHeading(){
  if(!bnoOk) return;
  uint32_t now = millis();
  if(now - lastHdgMs < HDG_UPDATE_MS) return;
  float dt = (now - lastHdgMs) / 1000.0f;
  lastHdgMs = now;

  imu::Vector<3> gyroDps = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  imu::Vector<3> gravVec = bno.getVector(Adafruit_BNO055::VECTOR_GRAVITY);

  float gx = gravVec.x(), gyv = gravVec.y(), gz = gravVec.z();
  float gmag = sqrtf(gx*gx + gyv*gyv + gz*gz);

  if (gmag > 1.0f) {
    lastYawRate = -(gyroDps.x()*gx + gyroDps.y()*gyv + gyroDps.z()*gz) / gmag;
  } else {
    lastYawRate = gyroDps.z();
  }
  totalRotation += fabsf(lastYawRate) * dt;

  // ---- magnetic field magnitude, for the disturbance diagnostic ------
  // In NDOF this vector is already hard-iron corrected, so its magnitude
  // should sit near the local total field (~42 uT here) and stay there as the
  // board rotates. It doing anything else is the whole diagnostic.
  {
    imu::Vector<3> mv = bno.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
    magUt = sqrtf(mv.x()*mv.x() + mv.y()*mv.y() + mv.z()*mv.z());
    if(magUt < magUtMin) magUtMin = magUt;
    if(magUt > magUtMax) magUtMax = magUt;
  }

  // ---- windowed net rotation -- TELEMETRY ONLY ------------------------
  // Sampled every TURN_RING_MS into a ring one second long. The quantity that
  // matters is the NET change across the window, not the sum of the steps in
  // it: summing accumulates gyro noise and body sway into a large number
  // during a perfectly straight walk.
  //
  // NOTHING ON THE NODE READS THIS. It is printed as rot1s= so you can watch
  // the exact quantity server.py gates on, and sanity-check the laptop's
  // threshold against a walk you can count yourself.
  if(now - lastRingMs >= TURN_RING_MS){
    lastRingMs = now;
    float h = getHeading();
    // Compare against the OLDEST entry, which is the one we are about to
    // overwrite -- that is the sample TURN_WIN_MS ago.
    if(hdgRingFull){
      rotWinDeg = fabsf(wrap180(h - hdgRing[hdgRingIdx]));
    }
    hdgRing[hdgRingIdx] = h;
    hdgRingIdx++;
    if(hdgRingIdx >= TURN_RING_N){ hdgRingIdx = 0; hdgRingFull = true; }
  }
}

// ---------------------------------------------------------------------------
//  'm' -- magnetic survey. Run this STATIONARY, one power source at a time.
//  The whole point is to separate "a power bank is nearby" (harmless, a
//  constant vector that calibration absorbs) from "the field is CHANGING"
//  (the thing that actually demotes cal_mag). See the header.
// ---------------------------------------------------------------------------
void startMagSurvey(){
  magSurveyOn   = true;
  magSurveyEnd  = millis() + MAG_SURVEY_MS;
  magSurveyNext = millis();
  magSurveyMin  = 1e9f; magSurveyMax = -1e9f;
  magSurveySum  = 0.0;  magSurveyN = 0;
  Serial.println("\n=== MAGNETIC SURVEY (30 s) ===============================");
  Serial.printf("Local total field should be about %.0f uT.\n", MAG_EXPECT_UT);
  Serial.println("KEEP THE BOARD STILL. Watch the magnitude, not the heading.");
  Serial.println("  steady near 42 uT      -> no interference");
  Serial.println("  steady but e.g. 90 uT  -> a CONSTANT nearby source.");
  Serial.println("                            Harmless once calibrated.");
  Serial.println("  swinging by >2-3 uT    -> a CHANGING source. THIS is what");
  Serial.println("                            drops cal_mag. Find it.");
  Serial.println("Now move the power bank / buck-boost converter and watch.\n");
}

void serviceMagSurvey(){
  if(!magSurveyOn) return;
  uint32_t now = millis();
  if((int32_t)(now - magSurveyEnd) >= 0){
    magSurveyOn = false;
    float mean = magSurveyN ? (float)(magSurveySum / magSurveyN) : 0.0f;
    float swing = magSurveyMax - magSurveyMin;
    Serial.println("\n--- SURVEY RESULT ---------------------------------------");
    Serial.printf("  mean %.1f uT   min %.1f   max %.1f   swing %.1f uT\n",
                  mean, magSurveyMin, magSurveyMax, swing);
    if(swing > 3.0f)
      Serial.println("  VERDICT: the field is CHANGING. Something on the rig is\n"
                     "           moving relative to the IMU, or its current is\n"
                     "           varying. This is what demotes cal_mag mid-walk.");
    else if(fabsf(mean - MAG_EXPECT_UT) > 15.0f)
      Serial.println("  VERDICT: field is STEADY but well off the local value.\n"
                     "           A constant nearby source. Calibration can\n"
                     "           absorb this -- recalibrate in place and it\n"
                     "           should hold at 3.");
    else
      Serial.println("  VERDICT: clean. This power configuration is not the\n"
                     "           source of the calibration drop.");
    Serial.println("---------------------------------------------------------\n");
    return;
  }
  if((int32_t)(now - magSurveyNext) < 0) return;
  magSurveyNext = now + (1000 / MAG_SURVEY_HZ);

  uint8_t s=0,g=0,ac=0,m=0;
  if(bnoOk) bno.getCalibration(&s,&g,&ac,&m);
  if(magUt < magSurveyMin) magSurveyMin = magUt;
  if(magUt > magSurveyMax) magSurveyMax = magUt;
  magSurveySum += magUt; magSurveyN++;

  snprintf(logLine, sizeof(logLine),
           "  B=%6.1f uT   hdg=%5.1f   CAL %d:%d:%d:%d   %lus left",
           magUt, getHeading(), s, g, ac, m,
           (unsigned long)((magSurveyEnd - now) / 1000));
  emitLine();
}

// ---------------------------------------------------------------------------
//  'a' -- guided accelerometer calibration.
//
//  This exists because cal_accel read 0 or 1 on every packet of the 23-Aug
//  log, on all three nodes, and it never moves on its own during a walk. The
//  BNO055 only raises it when it sees the device AT REST in several distinct
//  orientations, held for a few seconds each. Nothing in normal use provides
//  that, so it has to be done deliberately.
// ---------------------------------------------------------------------------
void guidedAccelCal(){
  if(!bnoOk){ Serial.println("!!! No BNO055."); return; }
  const char *poses[6] = {
    "1/6  FLAT on the table, component side up",
    "2/6  UPSIDE DOWN, flat",
    "3/6  on its LEFT edge",
    "4/6  on its RIGHT edge",
    "5/6  on its NEAR edge (USB port down)",
    "6/6  on its FAR edge (USB port up)",
  };
  Serial.println("\n=== GUIDED ACCELEROMETER CALIBRATION =====================");
  Serial.println("Hold each pose COMPLETELY STILL. Do not rush it -- the chip");
  Serial.println("is looking for a stationary gravity vector, and any wobble");
  Serial.println("resets its estimate. Press EN to abort.");
  Serial.println("NOTE: this blocks for up to 36 s, so the node stops");
  Serial.println("transmitting and will lose beacon sync. It re-acquires on");
  Serial.println("the next beacon; the laptop will show a gap. Do this BEFORE");
  Serial.println("you start a run, not during one.\n");

  for(int i = 0; i < 6; i++){
    Serial.printf(">>> %s\n", poses[i]);
    uint32_t hold = millis() + 6000;
    uint8_t s=0,g=0,ac=0,m=0;
    while((int32_t)(millis() - hold) < 0){
      bno.getCalibration(&s,&g,&ac,&m);
      Serial.printf("    CAL %d:%d:%d:%d   accel=%d %s\r",
                    s,g,ac,m, ac, ac >= 3 ? "DONE" : "hold still...");
      delay(250);
      if(ac >= 3) break;
    }
    Serial.printf("\n    -> accel now %d\n", ac);
    if(ac >= 3){ Serial.println("    Accelerometer calibrated."); break; }
  }

  uint8_t s=0,g=0,ac=0,m=0;
  bno.getCalibration(&s,&g,&ac,&m);
  Serial.printf("\nFinal CAL %d:%d:%d:%d\n", s,g,ac,m);
  if(ac >= 3 && m >= 3 && g >= 3){
    Serial.println("Fully calibrated. Press 's' to save it to EEPROM.");
  } else {
    Serial.println("Not fully calibrated yet:");
    if(g  < 3) Serial.println("  gyro < 3  : leave it still for a few seconds");
    if(ac < 3) Serial.println("  accel < 3 : run 'a' again, hold each pose longer");
    if(m  < 3) Serial.println("  mag < 3   : figure-8 in the air, away from the\n"
                              "              power bank, battery and buck-boost converter");
  }
  Serial.println("==========================================================\n");
}

// ---------------------------------------------------------------------------
//  'k' -- print calibration status and say what each digit actually means.
// ---------------------------------------------------------------------------
void printCalStatus(){
  uint8_t s=0,g=0,ac=0,m=0;
  if(bnoOk) bno.getCalibration(&s,&g,&ac,&m);
  Serial.println("\n=== CALIBRATION ==========================================");
  Serial.printf("  sys=%d  gyro=%d  accel=%d  mag=%d   offsets restored: %s\n",
                s, g, ac, m, calRestored ? "YES" : "no");
  Serial.printf("  field magnitude %.1f uT (expect ~%.0f), swing %.1f uT\n",
                magUt, MAG_EXPECT_UT, magSwingLast);
  Serial.println("  --");
  Serial.println("  gyro  : reaches 3 within seconds of sitting still. If it");
  Serial.println("          does not, the board is vibrating.");
  Serial.println("  accel : ONLY rises when held at rest in several distinct");
  Serial.println("          orientations. 0 or 1 during a walk is NORMAL and");
  Serial.println("          not a fault -- the restored offsets are still");
  Serial.println("          active. Press 'a' for the guided routine.");
  Serial.println("  mag   : drops when the measured field stops matching what");
  Serial.println("          it calibrated against. A drop that happens the");
  Serial.println("          moment you START WALKING means something on the");
  Serial.println("          rig is moving or changing current -- press 'm'.");
  Serial.println("  sys   : the fusion engine's overall confidence. It follows");
  Serial.println("          the others; it is not independently meaningful.");
  Serial.printf("  --\n  net rotation over the last second: %.1f deg\n", rotWinDeg);
  Serial.println("  (telemetry only -- the node counts every footstrike it");
  Serial.println("   sees. server.py rejects the ones taken while rotating.)");
  Serial.println("==========================================================\n");
}



// ===========================================================================
//  NEO-6M CONFIGURATION (UBX binary commands)
// ===========================================================================
//  Two settings that directly attack the "absolute position is 50 m off and
//  drifts" problem, both free and done once at boot:
//
//  1. DYNAMIC MODEL = PEDESTRIAN (+ STATIC HOLD 20 cm/s)
//     By default the receiver assumes an unknown/airborne platform and lets
//     the solution move freely. Pedestrian mode constrains it to walking
//     speeds and altitudes. Static hold makes the RECEIVER ITSELF freeze the
//     solution below 20 cm/s -- fighting the creep in hardware, using the raw
//     pseudoranges, which are better than anything we can see downstream.
//
//  2. SBAS ENABLED (auto-scan)
//     India broadcasts GAGAN, a satellite-based augmentation system that
//     transmits ionospheric and clock corrections. The NEO-6M supports SBAS
//     but often ships with it off. Enabling it typically cuts absolute
//     position error substantially. This is the single best free improvement
//     available for absolute accuracy.
// ===========================================================================
static const uint8_t UBX_CFG_NAV5_PED[] = {0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x05, 0x00, 0xFA, 0x00, 0xFA, 0x00, 0x64, 0x00, 0x2C, 0x01, 0x14, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x63, 0x9A};

static const uint8_t UBX_CFG_SBAS_ON[] = {0xB5, 0x62, 0x06, 0x16, 0x08, 0x00, 0x01, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2B, 0xB9};

void sendUbx(const uint8_t *msg, size_t len){
  GPSSerial.write(msg, len);
  GPSSerial.flush();
  delay(120);              // give the receiver time to apply it
}

void configureGps(){
  Serial.println("Configuring NEO-6M: pedestrian model + static hold + SBAS...");
  sendUbx(UBX_CFG_NAV5_PED, sizeof(UBX_CFG_NAV5_PED));
  sendUbx(UBX_CFG_SBAS_ON,  sizeof(UBX_CFG_SBAS_ON));
  Serial.println("GPS configured.");
}

// ---------------------------------------------------------------------------
void sendPacket(){
  uint8_t s=0,g=0,ac=0,m=0;
  if(bnoOk) bno.getCalibration(&s,&g,&ac,&m);

  bool haveLoc = gps.location.isValid();
  uint32_t ageMs = haveLoc ? gps.location.age() : 999999;

  RawPacket p;
  p.magic  = 0xA6;
  p.nodeId = NODE_ID;
  p.seq    = seqCounter++;

#if GPS_SIMULATE
  // ---- SIMULATED GPS -------------------------------------------------
  // Everything else in the packet (IMU, steps, calibration) is REAL, so
  // motion detection and step counting are genuinely being tested.
  if (simGpsOn) {
    p.lat        = (int32_t)(SIM_LAT * 1e7);
    p.lng        = (int32_t)(SIM_LNG * 1e7);
    p.altM       = SIM_ALT;
    p.speedCms   = 0;
    p.courseCdeg = 0;
    p.sats       = SIM_SATS;
    p.hdopX10    = SIM_HDOP_X10;
    p.fixValid   = 1;
    p.gpsAgeDs   = 1;
  } else {
    // simulated GPS LOSS -> backend will fall back to dead reckoning
    p.lat = 0; p.lng = 0; p.altM = 0;
    p.speedCms = 0; p.courseCdeg = 0;
    p.sats = 0; p.hdopX10 = 255;
    p.fixValid = 0; p.gpsAgeDs = 255;
  }
  p.headingCdeg = (uint16_t)(getHeading() * 100.0);
  p.magHdgCdeg  = (uint16_t)(getMagHeading() * 100.0);
  p.yawRateCdps = (int16_t)(lastYawRate * 100.0);
  {
    uint32_t apk2 = (uint32_t)(peakAccel    / 9.80665f * 1000.0f);
    uint32_t lpk2 = (uint32_t)(peakLinAccel / 9.80665f * 1000.0f);
    p.accelPeakMg  = apk2 > 65535 ? 65535 : (uint16_t)apk2;
    p.linAccPeakMg = lpk2 > 65535 ? 65535 : (uint16_t)lpk2;
  }
  p.stepCount = (uint16_t)(stepCount & 0xFFFF);
  // bit 7 of calSys carries "offsets restored from EEPROM"
  p.calSys = (s & 0x03) | (calRestored ? 0x80 : 0x00);
  p.calGyro = g; p.calAccel = ac; p.calMag = m;
  p.crc = xorCrc((uint8_t*)&p, sizeof(p) - 1);

  {
    txBusy = true;
    int st2 = radio.transmit((uint8_t*)&p, sizeof(p));
    loraIrq = false;          // discard our own TxDone
    txBusy = false;
    radio.startReceive();     // straight back to listening for the beacon
    // While GPS is "lost", also show the node's own idea of distance walked
    // (steps x stride) so you can sanity-check against the laptop.
    float nodeDist = (stepCount - stepsAtDrop) * 0.688f;
    magSwingLast = (magUtMax > magUtMin) ? (magUtMax - magUtMin) : 0.0f;
    magUtLast = magUt;
    snprintf(logLine, sizeof(logLine),
             "[N%d s%-5u] %s SIM%s hdg=%5.1f yaw=%+6.1f rot1s=%5.1f lpk=%4u "
             "steps=%-5lu dist~%.1fm B=%5.1f sw=%4.1f CAL %d:%d:%d:%d%s",
             NODE_ID, p.seq,
             st2 == RADIOLIB_ERR_NONE ? (beaconSynced ? "TX" : "tx") : "!!",
             simGpsOn ? "-GPS " : "-LOST",
             p.headingCdeg / 100.0,
             p.yawRateCdps / 100.0, rotWinDeg, p.linAccPeakMg,
             (unsigned long)stepCount,
             simGpsOn ? 0.0f : nodeDist,
             magUtLast, magSwingLast, s, g, ac, m,
             calRestored ? "R" : " ");
    emitLine();
  }
  peakAccel = 0; peakLinAccel = 0;
  magUtMin = 1e9f; magUtMax = -1e9f;
  return;
#endif

  // raw GPS, at 1e7 precision so the laptop loses nothing
  p.lat = haveLoc ? (int32_t)(gps.location.lat() * 1e7) : 0;
  p.lng = haveLoc ? (int32_t)(gps.location.lng() * 1e7) : 0;

  p.altM       = gps.altitude.isValid() ? (int16_t)gps.altitude.meters() : 0;
  p.speedCms   = gps.speed.isValid()    ? (uint16_t)(gps.speed.mps()*100.0) : 0;
  p.courseCdeg = gps.course.isValid()   ? (uint16_t)(gps.course.deg()*100.0) : 0;
  p.headingCdeg= (uint16_t)(getHeading()*100.0);
  p.magHdgCdeg = (uint16_t)(getMagHeading()*100.0);
  p.yawRateCdps= (int16_t)(lastYawRate*100.0);

  // peaks in milli-g (1 g = 9.80665 m/s^2)
  uint32_t apk = (uint32_t)(peakAccel    / 9.80665f * 1000.0f);
  uint32_t lpk = (uint32_t)(peakLinAccel / 9.80665f * 1000.0f);
  p.accelPeakMg  = apk>65535?65535:(uint16_t)apk;
  p.linAccPeakMg = lpk>65535?65535:(uint16_t)lpk;

  p.stepCount = (uint16_t)(stepCount & 0xFFFF);
  p.sats      = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;

  float hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99.9;
  int hd=(int)(hdop*10); p.hdopX10 = hd>255?255:(uint8_t)hd;

  p.fixValid = (haveLoc && ageMs < 3000) ? 1 : 0;
  uint32_t ds = ageMs/100; p.gpsAgeDs = ds>255?255:(uint8_t)ds;

  p.calSys = (s & 0x03) | (calRestored ? 0x80 : 0x00);
  p.calGyro=g; p.calAccel=ac; p.calMag=m;
  p.crc = xorCrc((uint8_t*)&p, sizeof(p)-1);

  txBusy = true;
  int st = radio.transmit((uint8_t*)&p, sizeof(p));
  loraIrq = false;            // discard our own TxDone
  txBusy = false;
  radio.startReceive();       // straight back to listening for the beacon

  // Field magnitude and how far it swung during this window. This is the
  // number that answers the power bank question: a CONSTANT offset is
  // harmless (calibration absorbs it), a SWINGING one is what demotes
  // cal_mag. sw= is the swing; anything over ~2-3 uT while you are standing
  // still is a source on the rig, not the environment.
  magSwingLast = (magUtMax > magUtMin) ? (magUtMax - magUtMin) : 0.0f;
  magUtLast = magUt;

  snprintf(logLine, sizeof(logLine),
           "[N%d s%-5u] %s lat=%.7f lng=%.7f hdg=%5.1f yaw=%+6.1f rot1s=%5.1f "
           "lpk=%4u steps=%-5lu B=%5.1f sw=%4.1f sats=%2d hdop=%4.1f fix=%d "
           "CAL %d:%d:%d:%d%s",
           NODE_ID, p.seq,
           st==RADIOLIB_ERR_NONE ? (beaconSynced ? "TX" : "tx") : "!!",
           p.lat/1e7, p.lng/1e7,
           p.headingCdeg/100.0, p.yawRateCdps/100.0, rotWinDeg,
           p.linAccPeakMg,
           (unsigned long)stepCount,
           magUtLast, magSwingLast,
           p.sats, hdop, p.fixValid, s,g,ac,m,
           calRestored ? "R" : " ");
  emitLine();

  // reset peak trackers for the next window
  peakAccel = 0;
  peakLinAccel = 0;
  magUtMin = 1e9f;
  magUtMax = -1e9f;
}

// ---------------------------------------------------------------------------
void setup(){
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n=== RAW Tracker Node %d (no filtering -- laptop decides) ===\n", NODE_ID);
  SerialBT.begin("ESP32_army_" + String(NODE_ID));    // pair with this name, e.g. ESP32_army_1
  delay(200);
  SerialBT.println("=== Tracker Bluetooth link up ===");

  EEPROM.begin(EEPROM_SIZE);
#if TFT_ENABLE
  tftInit();
#endif
  // 1024-byte RX FIFO, not the 256-byte default. radio.transmit() blocks for
  // 154 ms, during which serviceGps() cannot run. At 9600 baud that is ~130
  // bytes of NMEA arriving with nobody reading it -- the default buffer used
  // to overflow on every single transmit and silently drop sentences.
  // setRxBufferSize() has no effect after begin(), so it must come first.
  GPSSerial.setRxBufferSize(1024);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS UART @9600 (1 KB RX buffer)");
  delay(500);              // let the module boot before configuring
  configureGps();

  Wire.begin(21,22);
  if(bno.begin()){
    bnoOk=true; bno.setExtCrystalUse(true); loadCalibration();
    Serial.println("BNO055 OK");
  } else {
    Serial.println("BNO055 NOT FOUND (GPS-only data will still be sent)");
  }

  Serial.print("LoRa init ... ");
  int st=radio.begin(LORA_FREQ,LORA_BW,LORA_SF,LORA_CR,LORA_SYNC,LORA_POWER,LORA_PREAMBLE);
  if(st==RADIOLIB_ERR_NONE) Serial.println("OK");
  else { Serial.printf("FAILED %d -- halting.\n", st); while(true) delay(1000); }
  radio.setCRC(true);
  // Listen for the receiver's beacon. The node spends almost all of its time
  // in receive; it only transmits for 154 ms in its own slot.
  radio.setDio0Action(onLoraIrq, RISING);
  radio.startReceive();
  Serial.printf("Slot offset: %d ms after each beacon.\n", (int)SLOT_OFFSET_MS);
  Serial.println("Waiting for the receiver's beacon ...");

  lastStepMs  = millis();
  lastHdgMs   = millis();
  lastRingMs  = millis();
  lastCalHintMs = millis();
  for(int i = 0; i < TURN_RING_N; i++) hdgRing[i] = 0.0f;

  Serial.println("\n--- v21 -------------------------------------------------");
  Serial.println("NO TURN GATE ON THIS NODE. Every footstrike candidate is");
  Serial.println("counted and reported; server.py decides which ones to keep.");
  Serial.println("v20 gated on instantaneous yaw rate and deleted real steps:");
  Serial.println("  14 counted for 26 walked, worse on the more vigorous leg.");
  Serial.printf("rot1s= in the log is the net rotation over %d ms -- the\n",
                TURN_WIN_MS);
  Serial.println("quantity the laptop gates on. Watch it, nothing here uses it.");
  Serial.println("Serial:  a = guided accel cal   m = magnetic survey");
  Serial.println("         k = calibration status s = save cal   z = zero steps");
  Serial.println("The log line carries B=<field uT> sw=<swing uT>. Standing");
  Serial.printf("still it should read near %.0f uT with sw under ~1.\n",
                MAG_EXPECT_UT);
  Serial.println("---------------------------------------------------------");
#if GPS_SIMULATE
  simPhaseMs = millis();
#endif
#if GPS_SIMULATE
  Serial.println("*** GPS SIMULATION MODE ACTIVE ***");
  Serial.printf("    Fixed position: %.6f, %.6f\n", SIM_LAT, SIM_LNG);
  Serial.println("    IMU, steps and calibration are REAL.");
  Serial.printf("    Fix held for %lu s after boot, then DROPPED PERMANENTLY.\n",
                SIM_GPS_ON_MS/1000UL);
  Serial.println("    Then WALK a measured distance -- the laptop reports how");
  Serial.println("    far the IMU alone thinks you went. Press EN to restart.");
  Serial.println("    Set GPS_SIMULATE 0 when the real module works.\n");
#endif
  Serial.println("Broadcasting raw sensor data. All logic runs on the laptop.\n");
}

// ---------------------------------------------------------------------------
#if GPS_SIMULATE
// Drop the simulated GPS ONCE, SIM_GPS_ON_MS after boot, and leave it off.
// The backend gets a clean origin first, then switches to dead reckoning
// permanently -- so you can walk and watch the estimate accumulate.
void serviceSimDrop(){
  if(!simAuto || !simGpsOn) return;             // already dropped, nothing to do
  if(millis() - simPhaseMs >= SIM_GPS_ON_MS){
    simGpsOn = false;
    stepsAtDrop = stepCount;
    Serial.println("\n>>> SIM: GPS LOST (permanent). IMU-only from here.");
    Serial.printf(">>> Step count at drop: %lu. Walk a MEASURED distance now.\n",
                  (unsigned long)stepsAtDrop);
    Serial.println(">>> Press EN to reset and run again.\n");
  }
}
#endif

// ---------------------------------------------------------------------------
//  Handle anything the radio has received.
//
//  Two kinds of packet arrive: the receiver's 5-byte beacon (which we act on)
//  and the other nodes' 39-byte data packets (which we read and throw away --
//  we only read them to clear the FIFO and re-arm the receiver).
//
//  The txBusy guard matters. radio.transmit() is blocking, and it raises DIO0
//  on TxDone, which fires the same ISR. Without the guard the node would treat
//  its own transmission as a received packet.
// ---------------------------------------------------------------------------
void serviceBeacon(){
  if(!loraIrq) return;
  loraIrq = false;
  if(txBusy) return;

  int len = radio.getPacketLength();

  if(len == (int)sizeof(BeaconPacket)){
    uint8_t b[16];
    if(radio.readData(b, len) == RADIOLIB_ERR_NONE){
      BeaconPacket bp;
      memcpy(&bp, b, sizeof(bp));
      if(bp.magic == BEACON_MAGIC &&
         xorCrc((uint8_t*)&bp, sizeof(bp) - 1) == bp.crc){
        lastBeaconMs  = millis();
        lastBeaconSeq = bp.seq;
        txDueMs       = lastBeaconMs + SLOT_OFFSET_MS;
        txArmed       = true;          // exactly one transmission per beacon
        if(!beaconSynced){
          beaconSynced = true;
          Serial.printf(">>> Beacon acquired (seq %u). Slot locked at +%d ms.\n",
                        bp.seq, (int)SLOT_OFFSET_MS);
        }
      }
    }
  } else {
    // Another node's data packet. Not ours to interpret -- drain and move on.
    uint8_t junk[80];
    radio.readData(junk, len > 80 ? 80 : len);
  }

  radio.startReceive();
}

void loop(){
  serviceGps(5);
  pollImu();
  maybeSaveCalibration();
#if TFT_ENABLE
  tftService();
#endif
#if GPS_SIMULATE && SIM_AUTO_DROP
  serviceSimDrop();
#endif

  // ---- serial commands ----------------------------------------------
  if (Serial.available()) {
    char c = Serial.read();
#if TFT_ENABLE
    if (c == 'b') {
#if TFT_BL >= 0
      blIndex = (blIndex + 1) % (sizeof(BL_LEVELS) / sizeof(BL_LEVELS[0]));
      tftSetBacklight(BL_LEVELS[blIndex]);
      Serial.printf(">>> Backlight %u/255%s\n", BL_LEVELS[blIndex],
                    BL_LEVELS[blIndex] == 0 ? "  (BLACKOUT)" : "");
#else
      Serial.println(">>> No BLK pin wired -- backlight is not code-controlled.");
#endif
      return;
    } else if (c == 'j') {
      // 'z' was already taken by v21 for zeroing the step counter, and this
      // block runs first, so using 'z' here would have silently shadowed it.
      // Face a known direction, press 'j', and the display reads 0 there.
      nodeHdgOffset = -getHeading();
      Serial.printf(">>> Display heading zeroed (offset %.1f deg)\n",
                    nodeHdgOffset);
      return;
    } else if (c == 'o') {
      drLat = 0; drLng = 0; drHasOrigin = false;
      drTravelledM = 0; drLastSteps = stepCount;
      Serial.println(">>> On-node DR origin cleared.");
      return;
    }
#endif
    if (c == 'g') {
      simAuto = false;                  // manual override
      simGpsOn = !simGpsOn;
      Serial.printf(">>> MANUAL: simulated GPS %s\n",
                    simGpsOn ? "ON (fix valid)" : "OFF (GPS LOST -> dead reckoning)");
    } else if (c == 's') {
      adafruit_bno055_offsets_t off;
      if (bnoOk && bno.getSensorOffsets(off)) {
        uint8_t *pp = (uint8_t*)&off;
        for (uint16_t i = 0; i < sizeof(off); i++) EEPROM.write(CAL_FLAG_ADDR + 1 + i, pp[i]);
        EEPROM.write(CAL_FLAG_ADDR, 0x55);
        EEPROM.commit();
        calSavedThisSession = true;
        Serial.println(">>> Calibration force-saved to EEPROM.");
      } else {
        // getSensorOffsets() returns false unless the chip is fully
        // calibrated, so this branch means the calibration is incomplete --
        // not that the I2C read failed.
        uint8_t s=0,gy=0,ac=0,m=0;
        if(bnoOk) bno.getCalibration(&s,&gy,&ac,&m);
        Serial.printf("!!! Not fully calibrated (%d:%d:%d:%d) -- nothing saved.\n",
                      s,gy,ac,m);
        if(ac < 3) Serial.println("    accel is the usual holdout. Press 'a'.");
        if(m  < 3) Serial.println("    mag low: figure-8, away from the power bank.");
      }
    } else if (c == 'a') {
      guidedAccelCal();
    } else if (c == 'm') {
      startMagSurvey();
    } else if (c == 'k') {
      printCalStatus();
    } else if (c == 'z') {
      stepCount = 0; totalRotation = 0.0f; stepsAtDrop = 0;
      Serial.println(">>> Step counter zeroed.");
    }
  }

  serviceMagSurvey();
  maybeCalHint();

  serviceBeacon();

  uint32_t now = millis();

  // Beacon gone? Say so once, then fall back to free-running slots.
  if(beaconSynced && (now - lastBeaconMs) > BEACON_TIMEOUT_MS){
    beaconSynced = false;
    txArmed      = false;
    Serial.println("!!! Beacon lost -- free-running slots. Collisions possible.");
    Serial.println("    Check the receiver dongle is powered and in range.");
  }

  if(beaconSynced){
    // Synchronised: transmit once, SLOT_OFFSET_MS after the beacon.
    // The signed comparison handles millis() rollover correctly.
    if(txArmed && (int32_t)(now - txDueMs) >= 0){
      txArmed = false;
      sendPacket();
    }
  } else {
    // Degraded fallback -- the v18 scheme. Each node still gets a third of the
    // second, but the thirds are only aligned by luck. Better than silence.
    uint32_t slot  = TX_INTERVAL_MS / NUM_NODES;
    uint32_t off   = (NODE_ID - 1) * slot;
    uint32_t phase = now % TX_INTERVAL_MS;
    uint32_t cyc   = now / TX_INTERVAL_MS;
    static uint32_t lastCyc = 0xFFFFFFFF;
    if(phase >= off && phase < off + slot && cyc != lastCyc){
      sendPacket();
      lastCyc = cyc;
    }
  }
}
