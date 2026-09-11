/*
 * ============================================================================
 *  RECEIVER DONGLE  v3  -  ESP32 + Ra-02 (SX1278)
 *  BEACON MASTER + RAW PASS-THROUGH
 * ============================================================================
 *
 *  Two jobs:
 *
 *   1. CLOCK MASTER. Broadcasts a 5-byte beacon once per second. Every tracker
 *      node hears the same beacon at the same instant and measures its
 *      transmit slot from it. This is what makes the TDMA real.
 *
 *      v2 had no beacon. The nodes staggered themselves on millis(), which is
 *      time-since-boot -- a different zero on every board. The slot offsets
 *      were decorative and the actual phases were set by the order the boards
 *      were switched on.
 *
 *      The airtime was worse still. RawPacket is 39 bytes (not the 34 the old
 *      comment claimed). At SF9/CR4/7 that is 341 ms on air -- longer than the
 *      333 ms slot it was supposed to fit in. Three nodes needed 1023 ms of
 *      every 1000 ms: the channel was oversubscribed before any clock error.
 *      Being half-duplex, the receiver went deaf to everything but whichever
 *      node captured the preamble first. That is the "can't receive both
 *      packets at once" symptom.
 *
 *   2. PASS-THROUGH. Receives RawPacket from the nodes, validates CRC, and
 *      prints ONE JSON LINE PER PACKET to USB serial @115200. It makes NO
 *      decisions -- every field goes through untouched for server.py.
 *
 *  RADIO SETTINGS CHANGED FROM v2: SF9 -> SF8, CR 4/7 -> 4/5.
 *  This cuts the 39-byte packet from 341 ms of airtime to 154 ms, so beacon
 *  plus three nodes need 52% of the second rather than 102%. It costs roughly
 *  5-6 dB of link budget. BOTH ENDS MUST MATCH -- flash the nodes with v19 at
 *  the same time or nothing will decode.
 *
 *  CHANNEL TIMELINE (from the start of each beacon):
 *      0   -  62 ms   beacon on air
 *      112 - 266 ms   node 1
 *      392 - 546 ms   node 2
 *      672 - 826 ms   node 3
 *      826 -1000 ms   quiet
 *  Smallest gap between transmissions: 126 ms, 174 ms spare before the next
 *  beacon. v2 had a negative margin -- it could not fit.
 *
 *  ---- BOARD ----  ESP32 Dev Module (esp32 core v3.x)
 *  ---- LIB   ----  RadioLib 6.6.0+
 *  ---- WIRING ----
 *    Ra-02 : VCC->3V3 GND->GND NSS->5 SCK->18 MISO->19 MOSI->23 RST->14 DIO0->2
 *    Solder the antenna BEFORE powering the module.
 * ============================================================================
 */

#include <RadioLib.h>

// ---- radio ---------------------------------------------------------------
#define LORA_FREQ 433.0
#define LORA_BW   125.0
#define LORA_SF   8       // was 9. Halves symbol time.
#define LORA_CR   5       // was 7. 4/5 instead of 4/7.
#define LORA_SYNC 0x12
#define LORA_POWER 17
#define LORA_PREAMBLE 8

#define PIN_LORA_NSS  5
#define PIN_LORA_DIO0 2
#define PIN_LORA_RST  14
#define PIN_LORA_BUSY RADIOLIB_NC

// ---- beacon --------------------------------------------------------------
#define BEACON_MAGIC     0xB7
#define BEACON_PERIOD_MS 1000UL
#define NUM_NODES        3

SX1278 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_BUSY);

// ---------------------------------------------------------------------------
//  39-byte data packet. Byte-identical to the struct in the tracker sketch.
//  If you add a field, add it in BOTH files or every packet fails the length
//  check and you get {"type":"error","msg":"len ..."} forever.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)
struct RawPacket {
  uint8_t  magic;         // 0xA6
  uint8_t  nodeId;
  uint16_t seq;
  int32_t  lat;           // deg * 1e7
  int32_t  lng;
  int16_t  altM;
  uint16_t speedCms;
  uint16_t courseCdeg;
  uint16_t headingCdeg;   // gyro-fused heading (used for DR)
  uint16_t magHdgCdeg;    // raw magnetometer heading, for comparison
  int16_t  yawRateCdps;   // gyro yaw rate, centi-deg/s
  uint16_t accelPeakMg;
  uint16_t linAccPeakMg;
  uint16_t stepCount;
  uint8_t  sats;
  uint8_t  hdopX10;
  uint8_t  fixValid;
  uint8_t  gpsAgeDs;
  uint8_t  calSys;
  uint8_t  calGyro;
  uint8_t  calAccel;
  uint8_t  calMag;
  uint8_t  crc;
};
#pragma pack(pop)

// ---------------------------------------------------------------------------
//  5-byte beacon. Kept tiny on purpose: at SF8/CR4/5 it is 62 ms of airtime,
//  most of which is the fixed preamble. Adding fields costs almost nothing up
//  to about 10 bytes, but there is nothing useful to add -- the nodes only
//  need the INSTANT it arrives, not its contents.
// ---------------------------------------------------------------------------
#pragma pack(push, 1)
struct BeaconPacket {
  uint8_t  magic;      // 0xB7
  uint16_t seq;
  uint8_t  numNodes;
  uint8_t  crc;
};
#pragma pack(pop)

volatile bool loraIrq = false;
volatile bool txBusy  = false;

void IRAM_ATTR onLoraIrq(){ loraIrq = true; }

uint8_t xorCrc(const uint8_t *b, size_t n){
  uint8_t c = 0;
  for(size_t i = 0; i < n; i++) c ^= b[i];
  return c;
}

uint16_t beaconSeq   = 0;
uint32_t nextBeacon  = 0;

// ---------------------------------------------------------------------------
void sendBeacon(){
  BeaconPacket b;
  b.magic    = BEACON_MAGIC;
  b.seq      = beaconSeq++;
  b.numNodes = NUM_NODES;
  b.crc      = xorCrc((uint8_t*)&b, sizeof(b) - 1);

  txBusy = true;
  int st = radio.transmit((uint8_t*)&b, sizeof(b));
  loraIrq = false;            // that DIO0 edge was our own TxDone
  txBusy  = false;
  radio.startReceive();

  // The laptop counts these to work out how many packets it SHOULD have seen.
  // Without a denominator, "we received 1800 packets" tells you nothing about
  // whether any were lost.
  if(st == RADIOLIB_ERR_NONE){
    Serial.printf("{\"type\":\"beacon\",\"seq\":%u,\"nodes\":%d}\n",
                  b.seq, NUM_NODES);
  } else {
    Serial.printf("{\"type\":\"error\",\"msg\":\"beacon tx %d\"}\n", st);
  }
}

// ---------------------------------------------------------------------------
void servicePacket(){
  if(!loraIrq) return;
  loraIrq = false;
  if(txBusy) return;

  uint8_t buf[80];
  int len   = radio.getPacketLength();
  int state = radio.readData(buf, len > 80 ? 80 : len);

  // Read RSSI and SNR BEFORE re-arming the receiver.
  // v2 called startReceive() first, so these described the idle channel
  // rather than the packet that had just landed -- which made the link-margin
  // numbers in the logs meaningless.
  float rssi = radio.getRSSI();
  float snr  = radio.getSNR();

  radio.startReceive();

  if(state != RADIOLIB_ERR_NONE){
    Serial.printf("{\"type\":\"error\",\"msg\":\"read %d\"}\n", state);
    return;
  }
  if(len != sizeof(RawPacket)){
    Serial.printf("{\"type\":\"error\",\"msg\":\"len %d want %d\"}\n",
                  len, (int)sizeof(RawPacket));
    return;
  }

  RawPacket p;
  memcpy(&p, buf, sizeof(p));

  if(p.magic != 0xA6){
    Serial.println("{\"type\":\"error\",\"msg\":\"magic\"}");
    return;
  }
  if(xorCrc((uint8_t*)&p, sizeof(p) - 1) != p.crc){
    Serial.printf("{\"type\":\"error\",\"msg\":\"crc node %d\"}\n", p.nodeId);
    return;
  }

  // Everything raw. The backend decides what any of it means.
  Serial.printf(
    "{\"type\":\"raw\",\"node\":%d,\"seq\":%u,"
    "\"lat\":%.7f,\"lng\":%.7f,\"alt\":%d,"
    "\"gps_speed\":%.2f,\"gps_course\":%.2f,\"imu_heading\":%.2f,"
    "\"mag_heading\":%.2f,\"yaw_rate\":%.2f,"
    "\"accel_peak_mg\":%u,\"linacc_peak_mg\":%u,\"steps\":%u,"
    "\"sats\":%d,\"hdop\":%.1f,\"fix\":%d,\"gps_age\":%.1f,"
    "\"cal\":[%d,%d,%d,%d],\"rssi\":%.1f,\"snr\":%.1f}\n",
    p.nodeId, p.seq,
    p.lat / 1e7, p.lng / 1e7, p.altM,
    p.speedCms / 100.0, p.courseCdeg / 100.0, p.headingCdeg / 100.0,
    p.magHdgCdeg / 100.0, p.yawRateCdps / 100.0,
    p.accelPeakMg, p.linAccPeakMg, p.stepCount,
    p.sats, p.hdopX10 / 10.0, p.fixValid, p.gpsAgeDs / 10.0,
    p.calSys, p.calGyro, p.calAccel, p.calMag,
    rssi, snr
  );
}

// ---------------------------------------------------------------------------
void setup(){
  Serial.begin(115200);
  delay(300);

  int st = radio.begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR,
                       LORA_SYNC, LORA_POWER, LORA_PREAMBLE);
  if(st != RADIOLIB_ERR_NONE){
    Serial.printf("{\"type\":\"error\",\"msg\":\"LoRa init failed %d\"}\n", st);
    while(true) delay(1000);
  }
  radio.setCRC(true);
  radio.setDio0Action(onLoraIrq, RISING);
  radio.startReceive();

  nextBeacon = millis();

  Serial.println("{\"type\":\"status\",\"msg\":\"receiver v3 ready (beacon master, SF8 CR4/5)\"}");
}

void loop(){
  uint32_t now = millis();

  // Beacon first. Slight jitter here is harmless -- the nodes measure their
  // slots from whenever the beacon actually lands, not from a fixed schedule.
  if((int32_t)(now - nextBeacon) >= 0){
    sendBeacon();
    nextBeacon = millis() + BEACON_PERIOD_MS;
  }

  servicePacket();
}
