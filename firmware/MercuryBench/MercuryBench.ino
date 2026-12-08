#include <Arduino.h>
#include <Adafruit_BMP5xx.h>
#include <Wire.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C6) || !ARDUINO_USB_CDC_ON_BOOT || !ARDUINO_USB_MODE
#error "Select ESP32C6 Dev Module with USB CDC On Boot enabled."
#endif

#ifndef MERCURY_BENCH_PRESERVE_NVS
#error "Build MercuryBench with the documented NVS linker wrap."
#endif

// Arduino may erase NVS on an initialization error. This sketch uses no NVS.
extern "C" esp_err_t __wrap_nvs_flash_init() {
  return ESP_OK;
}

namespace {

constexpr int kUsbPresent = 1;
constexpr int kSensorPower = 20;
constexpr int kSda = 21;
constexpr int kScl = 22;
constexpr int kServoPin = 6;
constexpr uint32_t kServoHz = 50;
constexpr uint8_t kServoResolution = 14;
constexpr uint32_t kServoDurationMs = 750;
constexpr unsigned long kServoMinUs = 1000;
constexpr unsigned long kServoMaxUs = 2000;
constexpr uint8_t kBarometerAddress = 0x47;
constexpr uint8_t kImuAddress = 0x6b;
constexpr uint32_t kSamplePeriodMs = 100;
constexpr int kBaselineSamples = 20;

// LSM6DSO32 register map and sensitivities at ±4 g and ±250 deg/s.
constexpr uint8_t kWhoAmI = 0x0f;
constexpr uint8_t kAccelControl = 0x10;
constexpr uint8_t kGyroControl = 0x11;
constexpr uint8_t kInterfaceControl = 0x12;
constexpr uint8_t kStatus = 0x1e;
constexpr uint8_t kGyroXLow = 0x22;
constexpr uint8_t kRate52Hz = 0x30;
constexpr uint8_t kBlockUpdateAndIncrement = 0x44;
constexpr uint8_t kAccelAndGyroReady = 0x03;
constexpr float kAccelGPerCount = 0.000122f;
constexpr float kGyroDpsPerCount = 0.00875f;

Adafruit_BMP5xx barometer;
bool usbPresent = false;
bool busReady = false;
bool barometerReady = false;
bool imuReady = false;
uint32_t lastSample = 0;
int baselineCount = 0;
float baselinePressureSum = 0;
uint32_t servoStarted = 0;
unsigned long servoRequest = 0;  // Pending completion reply for a timed test.
bool servoAttached = false;
char commandLine[40] = {};
size_t commandLength = 0;
bool discardCommand = false;

void servoReply(unsigned long id, const char *status) {
  Serial.printf("{\"reply\":\"servo_gp6\",\"id\":%lu,\"status\":\"%s\"}\n", id, status);
}

bool stopServo() {
  ledcWrite(kServoPin, 0);
  const bool detached = ledcDetach(kServoPin);
  pinMode(kServoPin, INPUT);
  servoAttached = false;
  servoRequest = 0;
  return detached;
}

void handleCommand(uint32_t now) {
  char idText[10] = {};
  char pulseText[5] = {};
  int length = 0;
  const bool live = strncmp(commandLine, "LIVE ", 5) == 0;
  const char *format = live ? "LIVE %9[0-9] %4[0-9]%n" : "SERVO %9[0-9] %4[0-9]%n";
  if (sscanf(commandLine, format, idText, pulseText, &length) != 2 ||
      commandLine[length] != '\0') {
    return;
  }
  const unsigned long id = strtoul(idText, nullptr, 10);
  const unsigned long pulseUs = strtoul(pulseText, nullptr, 10);
  if (!id || servoRequest || pulseUs < kServoMinUs || pulseUs > kServoMaxUs) {
    servoReply(id, "rejected");
    return;
  }
  if (!servoAttached && !ledcAttach(kServoPin, kServoHz, kServoResolution)) {
    servoReply(id, "output_error");
    return;
  }
  const uint32_t periodUs = 1000000 / kServoHz;
  const uint32_t duty = (pulseUs * (1UL << kServoResolution) + periodUs / 2) / periodUs;
  if (!ledcWrite(kServoPin, duty)) {
    stopServo();
    servoReply(id, "output_error");
    return;
  }
  servoStarted = now;
  servoAttached = true;
  if (live) {
    servoReply(id, "ok");
  } else {
    servoRequest = id;
  }
}

void serviceServo(uint32_t now) {
  if (servoAttached && now - servoStarted >= kServoDurationMs) {
    const unsigned long id = servoRequest;
    const bool stopped = stopServo();
    if (id) servoReply(id, stopped ? "ok" : "output_error");
  }
  for (int remaining = 64; remaining > 0 && Serial.available(); --remaining) {
    const int byte = Serial.read();
    if (byte == '\n') {
      if (!discardCommand) {
        commandLine[commandLength] = '\0';
        handleCommand(now);
      }
      commandLength = 0;
      discardCommand = false;
    } else if (byte < ' ' || byte > '~' || commandLength == sizeof(commandLine) - 1) {
      discardCommand = true;
    } else if (!discardCommand) {
      commandLine[commandLength++] = byte;
    }
  }
}

bool readImuRegisters(uint8_t reg, uint8_t *data, size_t size) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kImuAddress, size) != size) {
    return false;
  }
  for (size_t index = 0; index < size; ++index) {
    data[index] = Wire.read();
  }
  return true;
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool startImu() {
  uint8_t chipId = 0;
  return readImuRegisters(kWhoAmI, &chipId, 1) && chipId == 0x6c &&
         writeImuRegister(kInterfaceControl, kBlockUpdateAndIncrement) &&
         writeImuRegister(kAccelControl, kRate52Hz) &&
         writeImuRegister(kGyroControl, kRate52Hz);
}

int16_t signedWord(const uint8_t *data) {
  return static_cast<int16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
}

bool readImu(float (&accel)[3], float (&gyro)[3]) {
  uint8_t status = 0;
  uint8_t data[12];
  if (!readImuRegisters(kStatus, &status, 1) ||
      (status & kAccelAndGyroReady) != kAccelAndGyroReady ||
      !readImuRegisters(kGyroXLow, data, sizeof(data))) {
    return false;
  }
  for (int axis = 0; axis < 3; ++axis) {
    gyro[axis] = signedWord(data + 2 * axis) * kGyroDpsPerCount;
    accel[axis] = signedWord(data + 6 + 2 * axis) * kAccelGPerCount;
  }
  return true;
}

void formatNumber(char *buffer, size_t size, float value) {
  if (isfinite(value)) {
    snprintf(buffer, size, "%.4f", value);
  } else {
    snprintf(buffer, size, "null");
  }
}

void formatVector(char *buffer, size_t size, const float (&values)[3], bool valid) {
  if (valid) {
    snprintf(buffer, size, "[%.4f,%.4f,%.4f]", values[0], values[1], values[2]);
  } else {
    snprintf(buffer, size, "null");
  }
}

void sendSample(uint32_t timeMs) {
  float pressure = NAN;
  float temperature = NAN;
  float altitude = NAN;
  if (barometerReady && barometer.performReading() &&
      barometer.pressure >= 300.0f && barometer.pressure <= 1250.0f &&
      isfinite(barometer.temperature)) {
    pressure = barometer.pressure;
    temperature = barometer.temperature;
    if (baselineCount < kBaselineSamples) {
      baselinePressureSum += pressure;
      ++baselineCount;
    }
    if (baselineCount == kBaselineSamples) {
      const float referencePressure = baselinePressureSum / kBaselineSamples;
      altitude = 44330.0f * (1.0f - powf(pressure / referencePressure, 0.1903f));
    }
  }

  float accel[3] = {};
  float gyro[3] = {};
  const bool validImu = imuReady && readImu(accel, gyro);
  char pressureText[20], temperatureText[20], altitudeText[20];
  char accelText[48], gyroText[48];
  formatNumber(pressureText, sizeof(pressureText), pressure);
  formatNumber(temperatureText, sizeof(temperatureText), temperature);
  formatNumber(altitudeText, sizeof(altitudeText), altitude);
  formatVector(accelText, sizeof(accelText), accel, validImu);
  formatVector(gyroText, sizeof(gyroText), gyro, validImu);

  Serial.printf(
      "{\"schema\":1,\"source\":\"bench\",\"t_ms\":%lu,\"pressure_hpa\":%s,"
      "\"temperature_c\":%s,\"relative_altitude_m\":%s,\"accel_g\":%s,\"gyro_dps\":%s,\"servo_gp6\":true,\"servo_live\":true}\n",
      static_cast<unsigned long>(timeMs), pressureText, temperatureText, altitudeText,
      accelText, gyroText);
}

}  // namespace

void setup() {
  pinMode(kUsbPresent, INPUT);
  pinMode(kServoPin, INPUT);
  pinMode(kSensorPower, OUTPUT);
  digitalWrite(kSensorPower, LOW);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(20);
}

void loop() {
  const bool cablePowered = digitalRead(kUsbPresent) == HIGH;
  if (!cablePowered) {
    if (usbPresent) {
      if (servoAttached) {
        stopServo();
      }
      commandLength = 0;
      discardCommand = false;
      if (busReady) {
        Wire.end();
      }
      digitalWrite(kSensorPower, LOW);
      usbPresent = false;
    }
    delay(20);
    return;
  }

  if (!usbPresent) {
    usbPresent = true;
    for (int staleBytes = Serial.available(); staleBytes > 0; --staleBytes) {
      Serial.read();
    }
    baselineCount = 0;
    baselinePressureSum = 0;
    digitalWrite(kSensorPower, HIGH);
    delay(100);
    busReady = Wire.begin(kSda, kScl, 100000);
    barometerReady = busReady && barometer.begin(kBarometerAddress, &Wire);
    imuReady = busReady && startImu();
    lastSample = millis();
  }

  const uint32_t now = millis();
  serviceServo(now);
  if (now - lastSample >= kSamplePeriodMs) {
    lastSample = now;
    sendSample(now);
  }
  delay(2);
}
