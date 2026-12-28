#include <Arduino.h>

// Pin mapping matching your XIAO-ESP32-C3-SMD schematic
static constexpr int PIN_VIB_IN     = D2;   // Grove vibration motor SIG/IN
static constexpr int PIN_RADAR_OUT  = D8;   // Optional LD2410 OUT pin (unused in UART mode)
static constexpr int PIN_RADAR_RX   = D6;   // XIAO TX -> LD2410 RX
static constexpr int PIN_RADAR_TX   = D7;   // XIAO RX <- LD2410 TX

static constexpr uint32_t RADAR_BAUD = 256000;

// Zone & approach tuning (adjust after hallway testing)
static constexpr uint16_t CLOSE_MAX_CM          = 225;   // ~2.25 m (Gates 0-3)
static constexpr uint8_t  CLOSE_MIN_ENERGY      = 35;
static constexpr uint16_t FAR_MIN_CM            = 375;   // ~3.75 m (Gate 5+)
static constexpr uint16_t FAR_MAX_CM            = 525;   // ~5.25 m (Gate 7)
static constexpr uint16_t FAR_APPROACH_CM_DELTA = 45;    // Fast inward drop between frames
static constexpr int16_t  FAR_ENERGY_SPIKE      = 25;    // Sudden jump in moving energy

static constexpr uint8_t  REQUIRED_HITS         = 2;     // Consecutive frames to confirm
static constexpr uint32_t PULSE_COOLDOWN_MS     = 450;   // Prevents non-stop buzzing

HardwareSerial RadarSerial(1);

struct RadarFrame {
  bool     valid = false;
  uint8_t  targetState = 0;      // 0=none, 1=moving, 2=stationary, 3=both
  uint16_t moveDistCm = 0;
  uint8_t  moveEnergy = 0;
  uint16_t statDistCm = 0;
  uint8_t  statEnergy = 0;
};

uint8_t  frameBuf[64];
size_t   frameLen = 0;

uint8_t  consecutiveHits = 0;
uint16_t prevMoveDistCm  = 0;
uint8_t  prevMoveEnergy  = 0;
bool     hasPrevSample   = false;

uint32_t pulseUntilMs    = 0;
uint32_t lastPulseMs     = 0;
uint8_t  lastPulseDuty   = 0;

void triggerHaptic(uint8_t duty, uint16_t durationMs) {
  uint32_t now = millis();
  if (now - lastPulseMs < PULSE_COOLDOWN_MS) return;
  lastPulseMs = now;
  pulseUntilMs = now + durationMs;
  lastPulseDuty = duty;
  analogWrite(PIN_VIB_IN, duty);
}

void updateHaptic() {
  if (pulseUntilMs != 0 && millis() >= pulseUntilMs) {
    pulseUntilMs = 0;
    lastPulseDuty = 0;
    analogWrite(PIN_VIB_IN, 0);
  }
}

RadarFrame parseRadarBytes() {
  RadarFrame out;

  while (RadarSerial.available() > 0) {
    uint8_t b = static_cast<uint8_t>(RadarSerial.read());

    if (frameLen < sizeof(frameBuf)) {
      frameBuf[frameLen++] = b;
    } else {
      memmove(frameBuf, frameBuf + 1, sizeof(frameBuf) - 1);
      frameBuf[sizeof(frameBuf) - 1] = b;
    }

    // Look for basic target report frame:
    // Header: F4 F3 F2 F1 | Length: 0D 00 | Type: 02 | Head: AA | Data(9B) | Tail: 55 00 | Footer: F8 F7 F6 F5
    if (frameLen >= 23) {
      size_t start = frameLen - 23;
      bool headerOk = frameBuf[start] == 0xF4 && frameBuf[start + 1] == 0xF3 &&
                        frameBuf[start + 2] == 0xF2 && frameBuf[start + 3] == 0xF1;
      bool footerOk = frameBuf[start + 19] == 0xF8 && frameBuf[start + 20] == 0xF7 &&
                        frameBuf[start + 21] == 0xF6 && frameBuf[start + 22] == 0xF5;
      bool typeOk   = frameBuf[start + 6] == 0x02 && frameBuf[start + 7] == 0xAA &&
                        frameBuf[start + 17] == 0x55 && frameBuf[start + 18] == 0x00;

      if (headerOk && footerOk && typeOk) {
        out.valid       = true;
        out.targetState = frameBuf[start + 8];
        out.moveDistCm  = frameBuf[start + 9] | (static_cast<uint16_t>(frameBuf[start + 10]) << 8);
        out.moveEnergy  = frameBuf[start + 11];
        out.statDistCm  = frameBuf[start + 12] | (static_cast<uint16_t>(frameBuf[start + 13]) << 8);
        out.statEnergy  = frameBuf[start + 14];
        frameLen = 0;
        return out;
      }
    }
  }
  return out;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_VIB_IN, OUTPUT);
  pinMode(PIN_RADAR_OUT, INPUT);
  analogWrite(PIN_VIB_IN, 0);

  // Keep radios off for battery headroom; UART1 mapped to XIAO D7 (RX) and D6 (TX)
  RadarSerial.begin(RADAR_BAUD, SERIAL_8N1, PIN_RADAR_TX, PIN_RADAR_RX);
}

void loop() {
  updateHaptic();

  RadarFrame f = parseRadarBytes();
  if (!f.valid) return;

  bool hasMoving = (f.targetState == 0x01 || f.targetState == 0x03);
  bool closeHit  = hasMoving && (f.moveDistCm <= CLOSE_MAX_CM) && (f.moveEnergy >= CLOSE_MIN_ENERGY);

  bool farFastHit = false;
  if (hasMoving && f.moveDistCm >= FAR_MIN_CM && f.moveDistCm <= FAR_MAX_CM && hasPrevSample) {
    int32_t distDelta   = static_cast<int32_t>(prevMoveDistCm) - static_cast<int32_t>(f.moveDistCm);
    int16_t energyDelta = static_cast<int16_t>(f.moveEnergy) - static_cast<int16_t>(prevMoveEnergy);
    if (distDelta >= static_cast<int32_t>(FAR_APPROACH_CM_DELTA) || energyDelta >= FAR_ENERGY_SPIKE) {
      farFastHit = true;
    }
  }

  if (hasMoving) {
    prevMoveDistCm = f.moveDistCm;
    prevMoveEnergy = f.moveEnergy;
    hasPrevSample  = true;
  } else {
    hasPrevSample  = false;
  }

  if (closeHit || farFastHit) {
    consecutiveHits++;
  } else {
    consecutiveHits = 0;
  }

  if (consecutiveHits >= REQUIRED_HITS) {
    consecutiveHits = 0;
    if (closeHit) {
      triggerHaptic(220, 180);  // Stronger pulse for close approach
    } else {
      triggerHaptic(140, 120);  // Lighter tap for fast far-zone event
    }
  }

  Serial.printf("state=%u move=%ucm(%u) stat=%ucm(%u) close=%d farFast=%d\n",
                f.targetState, f.moveDistCm, f.moveEnergy, f.statDistCm, f.statEnergy,
                closeHit ? 1 : 0, farFastHit ? 1 : 0);
}