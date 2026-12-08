
 // ============================================================
// BOSS 1.2 — Standalone Chamber Control
// SHT31 + 3×SCD41
// No Wi-Fi, No ThingSpeak
// Sensor failure protection
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_SHT31.h"
#include <SensirionI2cScd4x.h>

#define TCA_ADDR 0x70

// ---------- Relay pins ----------
#define HEATPAD_PIN    25
#define HUMIDIFIER_PIN 27

const bool RELAY_ACTIVE_LOW = false;

inline void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, RELAY_ACTIVE_LOW
    ? (on ? LOW : HIGH)
    : (on ? HIGH : LOW));
}

// ---------- Temperature control ----------
const float TEMP_SETPOINT   = 30.0;
const float TEMP_HYSTERESIS = 0.5;

// ---------- Humidity control ----------
const float HUMID_ON_THRESHOLD  = 72.0;
const float HUMID_OFF_THRESHOLD = 77.0;

// ---------- Humidifier timing ----------
const unsigned long HUMID_MIN_ON_MS      = 45000;
const unsigned long HUMID_MIN_OFF_MS     = 90000;
const unsigned long HUMID_SETTLE_TIME_MS = 30000;

// ---------- Sensors ----------
SensirionI2cScd4x scd4x;
Adafruit_SHT31 sht31 = Adafruit_SHT31();

// ---------- Chamber values ----------
float ChamberTemp     = NAN;
float ChamberHumidity = NAN;
float ChamberCO2      = NAN;

// ---------- Relay states ----------
bool HeatPadState    = false;
bool HumidifierState = false;

unsigned long humidifierLastChange = 0;

// ---------- I2C multiplexer ----------
bool tcaSelect(uint8_t channel) {
  if (channel > 7) return false;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  bool success = (Wire.endTransmission() == 0);
  delay(3);

  return success;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);

  pinMode(HEATPAD_PIN, OUTPUT);
  pinMode(HUMIDIFIER_PIN, OUTPUT);

  relayWrite(HEATPAD_PIN, false);
  relayWrite(HUMIDIFIER_PIN, false);

  humidifierLastChange = millis();

  Wire.begin();
  delay(1000);

  Serial.println("=== BOSS 1.2 Offline Mode ===");

  // SHT31 (CH1)
  if (!tcaSelect(1) || !sht31.begin(0x44)) {
    Serial.println("SHT31 not found on CH1!");
  } else {
    Serial.println("SHT31 started on CH1.");
  }

  // SCD41 (CH2–CH4)
  for (uint8_t ch = 2; ch <= 4; ch++) {
    if (!tcaSelect(ch)) continue;

    scd4x.begin(Wire, 0x62);
    scd4x.stopPeriodicMeasurement();
    delay(500);

    uint16_t error = scd4x.startPeriodicMeasurement();

    if (error) {
      char msg[64];
      errorToString(error, msg, sizeof(msg));
      Serial.printf("CH%d SCD41 start error: %s\n", ch, msg);
    } else {
      Serial.printf("CH%d SCD41 started.\n", ch);
    }
  }

  delay(5000);
}

// ---------- Main loop ----------
void loop() {

  // Reset values to avoid using stale sensor data
  ChamberTemp     = NAN;
  ChamberHumidity = NAN;
  ChamberCO2      = NAN;

  float sumT = 0;
  float sumRH = 0;
  float sumCO2 = 0;

  int countTH = 0;
  int countCO2 = 0;

  // ---------- Read SHT31 ----------
  if (tcaSelect(1)) {
    float tSHT = sht31.readTemperature();
    float hSHT = sht31.readHumidity();

    if (isfinite(tSHT) && isfinite(hSHT)
        && hSHT >= 0 && hSHT <= 100) {

      sumT += tSHT;
      sumRH += hSHT;
      countTH++;

      Serial.printf("CH1 SHT31: %.2f C, %.2f %%RH\n",
                    tSHT, hSHT);
    } else {
      Serial.println("CH1 SHT31 read error");
    }
  }

  // ---------- Read SCD41 sensors ----------
  for (uint8_t ch = 2; ch <= 4; ch++) {
    if (!tcaSelect(ch)) continue;

    uint16_t co2 = 0;
    float t = NAN;
    float h = NAN;

    uint16_t err = scd4x.readMeasurement(co2, t, h);

    if (!err && co2 != 0) {

      sumCO2 += co2;
      countCO2++;

      if (isfinite(t) && isfinite(h)
          && h >= 0 && h <= 100) {
        sumT += t;
        sumRH += h;
        countTH++;
      }

      Serial.printf(
        "CH%d SCD41: %.2f C, %.2f %%RH, %u ppm\n",
        ch, t, h, co2);

    } else {
      Serial.printf("CH%d SCD41 not ready\n", ch);
    }
  }

  // ---------- Calculate averages ----------
  if (countTH > 0) {
    ChamberTemp = sumT / countTH;
    ChamberHumidity = sumRH / countTH;
  }

  if (countCO2 > 0) {
    ChamberCO2 = sumCO2 / countCO2;
  }

  Serial.println("=== Chamber Averages ===");
  Serial.printf("Temperature: %.2f C\n", ChamberTemp);
  Serial.printf("Humidity: %.2f %%RH\n", ChamberHumidity);
  Serial.printf("CO2: %.0f ppm\n", ChamberCO2);
  Serial.printf("Valid T/RH sensors: %d/4\n", countTH);

  // ---------- Sensor failure protection ----------
  if (countTH == 0) {

    HeatPadState = false;
    relayWrite(HEATPAD_PIN, false);

    if (HumidifierState) {
      humidifierLastChange = millis();
    }

    HumidifierState = false;
    relayWrite(HUMIDIFIER_PIN, false);

    Serial.println("WARNING: No valid T/RH sensors!");
    Serial.println("All relays switched OFF.");

    delay(5000);
    return;
  }

  // ---------- Heat pad control ----------
  if (!HeatPadState &&
      ChamberTemp < TEMP_SETPOINT - TEMP_HYSTERESIS) {

    HeatPadState = true;
    relayWrite(HEATPAD_PIN, true);

  } else if (HeatPadState &&
             ChamberTemp > TEMP_SETPOINT + TEMP_HYSTERESIS) {

    HeatPadState = false;
    relayWrite(HEATPAD_PIN, false);
  }

  // ---------- Humidifier control ----------
  unsigned long now = millis();
  unsigned long timeSinceChange =
    now - humidifierLastChange;

  bool allowTurnOn =
    !HumidifierState &&
    timeSinceChange >= HUMID_MIN_OFF_MS;

  bool allowTurnOff =
    HumidifierState &&
    timeSinceChange >= HUMID_MIN_ON_MS;

  bool settled =
    timeSinceChange >= HUMID_SETTLE_TIME_MS;

  if (settled) {

    if (allowTurnOn &&
        ChamberHumidity < HUMID_ON_THRESHOLD) {

      HumidifierState = true;
      relayWrite(HUMIDIFIER_PIN, true);
      humidifierLastChange = now;

    } else if (allowTurnOff &&
               ChamberHumidity > HUMID_OFF_THRESHOLD) {

      HumidifierState = false;
      relayWrite(HUMIDIFIER_PIN, false);
      humidifierLastChange = now;
    }
  }

  // ---------- Print relay status ----------
  Serial.printf("Heat pad: %s\n",
                HeatPadState ? "ON" : "OFF");

  Serial.printf("Humidifier: %s\n",
                HumidifierState ? "ON" : "OFF");

  Serial.println("========================");
  delay(5000);
}
