// MPU6050 on Wire, address 0x68. No INT pin needed.
// Keep the board level (+Z up) and still until calibration finishes.
// Pair with the supplied imu_station.py. The old six-field reader is incompatible.
#include <Wire.h>

const uint8_t MPU = 0x68;
const uint16_t CAL_N = 500;
float offsets[6];
uint32_t sequenceNumber = 0;
uint32_t lastGood = 0;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool requestBytes(uint8_t reg, uint8_t n) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  return Wire.requestFrom(MPU, n) == n;
}

bool configureSensor() {
  if (!writeReg(0x6B, 0x80)) return false;  // reset
  delay(150);
  if (!writeReg(0x6B, 1)) return false;     // X gyro PLL
  delay(100);
  return writeReg(0x1A, 3) &&     // DLPF 44 Hz accel, 42 Hz gyro
         writeReg(0x19, 9) &&     // 1000 / (1 + 9) = 100 Hz
         writeReg(0x1B, 0x08) &&  // +/-500 degrees/s
         writeReg(0x1C, 0) &&     // +/-2 g
         writeReg(0x37, 0) &&     // clear status by reading INT_STATUS
         writeReg(0x38, 1);       // data ready
}

int16_t readWord() {
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool freshSample(int16_t *v, uint32_t &tick) {
  if (!requestBytes(0x3A, 1) || !(Wire.read() & 1)) return false;
  tick = micros();  // observed data-ready time, before the burst read
  if (!requestBytes(0x3B, 14)) return false;
  for (uint8_t i = 0; i < 3; ++i) v[i] = readWord();
  readWord();  // temperature
  for (uint8_t i = 3; i < 6; ++i) v[i] = readWord();
  return true;
}

bool calibrate() {
  int32_t sums[6] = {};
  uint32_t started = millis();
  for (uint16_t count = 0; count < CAL_N; ) {
    if ((uint32_t)(millis() - started) > 8500UL) return false;
    int16_t v[6];
    uint32_t tick;
    if (!freshSample(v, tick)) {
      delayMicroseconds(200);
      continue;
    }
    for (uint8_t i = 0; i < 6; ++i) sums[i] += v[i];
    ++count;
  }
  for (uint8_t i = 0; i < 6; ++i) offsets[i] = sums[i] / (float)CAL_N;
  offsets[2] -= 16384.0f;
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(5000, true);
#endif
  delay(250);
  for (;;) {
    if (configureSensor()) {
      delay(1200);
      if (calibrate()) break;
    }
    Serial.println("# Check MPU6050 wiring/address");
    delay(1000);
  }
  lastGood = millis();
}

void loop() {
  int16_t v[6];
  uint32_t tick;
  if (!freshSample(v, tick)) {
    delayMicroseconds(200);
    if ((uint32_t)(millis() - lastGood) > 500UL) {
      Serial.println("# Sensor stalled, retrying without recalibration");
      configureSensor();
      delay(100);
      lastGood = millis();
    }
    return;
  }
  lastGood = millis();
  uint8_t rails = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    if (v[i] >= 32760 || v[i] <= -32760) rails |= (1U << i);
  }
  // seq,us,near_rail_bits,ax,ay,az,gx,gy,gz. SI units.
  Serial.print((unsigned long)sequenceNumber++);
  Serial.print(',');
  Serial.print((unsigned long)tick);
  Serial.print(',');
  Serial.print((unsigned int)rails);
  for (uint8_t i = 0; i < 6; ++i) {
    Serial.print(',');
    float scale = i < 3 ? 9.80665f / 16384.0f : DEG_TO_RAD / 65.5f;
    Serial.print((v[i] - offsets[i]) * scale, i < 3 ? 3 : 4);
  }
  Serial.println();
}
