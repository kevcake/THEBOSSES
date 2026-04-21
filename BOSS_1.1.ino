// ============================================================
//  BOSS 1.1 — Chamber Control (SHT31 + 3×SCD41 + ThingSpeak)
//  Fan removed
//  Humidifier smoothed with minimum ON/OFF times
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_SHT31.h"
#include <SensirionI2cScd4x.h>
#include <WiFi.h>
#include <HTTPClient.h>

#define TCA_ADDR 0x70

// ---------- Wi-Fi & ThingSpeak ----------
const char* ssid     = "DTUdevice";
const char* password = "an051TCF";
const char* tsApiKey = "OWSFWGW0Y1QOLA05";

// ThingSpeak rate limit: <= 1 update / 15s. We'll use 20s.
unsigned long lastTS = 0;
const unsigned long TS_PERIOD_MS = 20000;

// Relay pins
#define HEATPAD_PIN    25
#define HUMIDIFIER_PIN 27

// Relay logic (your board is active-HIGH)
const bool RELAY_ACTIVE_LOW = false;

inline void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, RELAY_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}

// Temperature control
const float TEMP_SETPOINT   = 30.0; // °C
const float TEMP_HYSTERESIS = 0.5;  // °C

// Humidity control
// Smoothed control: turn ON below lower threshold, turn OFF above upper threshold
const float HUMID_SETPOINT     = 70.0; // %
const float HUMID_ON_THRESHOLD = 63.0; // turn humidifier on below this
const float HUMID_OFF_THRESHOLD = 69.0; // turn humidifier off above this

// Humidifier smoothing timers
const unsigned long HUMID_MIN_ON_MS      = 45000; // stay ON at least 45 s
const unsigned long HUMID_MIN_OFF_MS     = 90000; // stay OFF at least 90 s
const unsigned long HUMID_SETTLE_TIME_MS = 30000; // ignore switching for 30 s after a change

SensirionI2cScd4x scd4x;
Adafruit_SHT31   sht31 = Adafruit_SHT31();

// Chamber values
float ChamberTemp = NAN, ChamberHumidity = NAN, ChamberCO2 = NAN;

// Relay states
bool HeatPadState = false;
bool HumidifierState = false;

// Humidifier timing
unsigned long humidifierLastChange = 0;

// ---------- I2C multiplexer ----------
void tcaSelect(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
  delay(3);
}

// ---------- Wi-Fi connect ----------
void connectWiFi() {
  Serial.print("Connecting to Wi-Fi ");
  Serial.println(ssid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi connected!");
    Serial.print("IP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWi-Fi connect timeout.");
  }
}

// ---------- ThingSpeak sender ----------
void sendToThingSpeak(float tempUsed, float rhUsed, uint16_t co2ppm,
                      bool heat, bool humid) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi not connected (skip ThingSpeak).");
    return;
  }

  HTTPClient http;
  String url = "http://api.thingspeak.com/update?api_key=" + String(tsApiKey);
  url += "&field1=" + String(tempUsed, 1);
  url += "&field2=" + String(rhUsed, 1);
  url += "&field3=" + String(co2ppm);
  url += "&field4=" + String(heat ? 1 : 0);
  url += "&field5=" + String(humid ? 1 : 0);

  http.begin(url);
  int httpCode = http.GET();

  if (httpCode > 0) {
    Serial.print("ThingSpeak response: ");
    Serial.println(httpCode);
  } else {
    Serial.print("ThingSpeak send failed: ");
    Serial.println(httpCode);
  }
  http.end();
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);
  delay(1000);
  Wire.begin();

  pinMode(HEATPAD_PIN, OUTPUT);
  pinMode(HUMIDIFIER_PIN, OUTPUT);

  relayWrite(HEATPAD_PIN, false);
  relayWrite(HUMIDIFIER_PIN, false);

  humidifierLastChange = millis();

  Serial.println("=== BOSS 1.1 Init (SHT31 + SCD41 ×3 + ThingSpeak) ===");

  connectWiFi();

  // SHT31 (CH1)
  tcaSelect(1);
  if (!sht31.begin(0x44)) {
    Serial.println("SHT31 not found on CH1!");
  } else {
    Serial.println("SHT31 started on CH1.");
  }

  // SCD41 (CH2–CH4)
  for (uint8_t ch = 2; ch <= 4; ch++) {
    tcaSelect(ch);
    scd4x.begin(Wire, 0x62);
    uint16_t error = scd4x.stopPeriodicMeasurement();
    delay(20);
    error = scd4x.startPeriodicMeasurement();

    if (error) {
      char msg[64];
      errorToString(error, msg, sizeof(msg));
      Serial.printf("CH%d SCD41 start error: %s\n", ch, msg);
    } else {
      Serial.printf("CH%d SCD41 started.\n", ch);
    }
  }
}

// ---------- Loop ----------
void loop() {

  // --- Wi-Fi auto-reconnect + watchdog ---
  static unsigned long wifiFailStart = 0;

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi disconnected! Reconnecting...");
    WiFi.disconnect();
    WiFi.begin(ssid, password);

    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(500);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\nWi-Fi reconnected!");
      wifiFailStart = 0;
    } else {
      Serial.println("\nWi-Fi reconnect failed.");
      if (wifiFailStart == 0) wifiFailStart = millis();

      if (millis() - wifiFailStart > 300000) { // 5 min
        Serial.println("Wi-Fi down for 5 min — restarting...");
        ESP.restart();
      }
    }
  } else {
    wifiFailStart = 0;
  }

  // --- Read sensors ---
  float sumT = 0, sumRH = 0, sumCO2 = 0;
  int countTH = 0, countCO2 = 0;

  tcaSelect(1);
  float tSHT = sht31.readTemperature();
  float hSHT = sht31.readHumidity();

  if (!isnan(tSHT) && !isnan(hSHT)) {
    sumT += tSHT;
    sumRH += hSHT;
    countTH++;
    Serial.printf("CH1 SHT31: %.2f °C, %.2f %%\n", tSHT, hSHT);
  } else {
    Serial.println("CH1 SHT31 read error");
  }

  for (uint8_t ch = 2; ch <= 4; ch++) {
    tcaSelect(ch);
    uint16_t co2;
    float t, h;
    uint16_t err = scd4x.readMeasurement(co2, t, h);

    if (!err && co2 != 0) {
      sumT += t;
      sumRH += h;
      sumCO2 += co2;
      countTH++;
      countCO2++;
      Serial.printf("CH%d SCD41: %.2f °C, %.2f %%RH, %u ppm\n", ch, t, h, co2);
    } else {
      Serial.printf("CH%d SCD41 not ready\n", ch);
    }
  }

  if (countTH > 0) {
    ChamberTemp = sumT / countTH;
    ChamberHumidity = sumRH / countTH;
  }

  if (countCO2 > 0) {
    ChamberCO2 = sumCO2 / countCO2;
  }

  Serial.println("=== Chamber Averages ===");
  if (!isnan(ChamberTemp)) Serial.printf("Temp: %.2f °C\n", ChamberTemp);
  else Serial.println("Temp: NaN");

  if (!isnan(ChamberHumidity)) Serial.printf("Humidity: %.2f %%\n", ChamberHumidity);
  else Serial.println("Humidity: NaN");

  if (!isnan(ChamberCO2)) Serial.printf("CO₂: %.0f ppm\n", ChamberCO2);
  else Serial.println("CO₂: NaN");
  Serial.println("========================");

  // --- Heat pad control ---
  if (!isnan(ChamberTemp)) {
    if (!HeatPadState && ChamberTemp < (TEMP_SETPOINT - TEMP_HYSTERESIS)) {
      HeatPadState = true;
      relayWrite(HEATPAD_PIN, true);
      Serial.println("HeatPad ON");
    } else if (HeatPadState && ChamberTemp > (TEMP_SETPOINT + TEMP_HYSTERESIS)) {
      HeatPadState = false;
      relayWrite(HEATPAD_PIN, false);
      Serial.println("HeatPad OFF");
    } else {
      Serial.printf("HeatPad holds: %s\n", HeatPadState ? "ON" : "OFF");
    }
  }

  // --- Smoothed humidifier control ---
  if (!isnan(ChamberHumidity)) {
    unsigned long now = millis();
    unsigned long timeSinceChange = now - humidifierLastChange;

    bool allowTurnOn  = (!HumidifierState) && (timeSinceChange >= HUMID_MIN_OFF_MS);
    bool allowTurnOff = (HumidifierState) && (timeSinceChange >= HUMID_MIN_ON_MS);
    bool settled = (timeSinceChange >= HUMID_SETTLE_TIME_MS);

    if (!settled) {
      Serial.println("Humidifier settling after last switch...");
    } else if (allowTurnOn && ChamberHumidity < HUMID_ON_THRESHOLD) {
      HumidifierState = true;
      relayWrite(HUMIDIFIER_PIN, true);
      humidifierLastChange = now;
      Serial.println("Humidifier ON");
    } else if (allowTurnOff && ChamberHumidity > HUMID_OFF_THRESHOLD) {
      HumidifierState = false;
      relayWrite(HUMIDIFIER_PIN, false);
      humidifierLastChange = now;
      Serial.println("Humidifier OFF");
    } else {
      Serial.printf("Humidifier holds: %s | time since change: %lus\n",
                    HumidifierState ? "ON" : "OFF",
                    timeSinceChange / 1000);
    }
  }

  // --- ThingSpeak update ---
  if (millis() - lastTS > TS_PERIOD_MS) {
    lastTS = millis();

    if (!isnan(ChamberTemp) && !isnan(ChamberHumidity) && !isnan(ChamberCO2)) {
      sendToThingSpeak(ChamberTemp,
                       ChamberHumidity,
                       (uint16_t)ChamberCO2,
                       HeatPadState,
                       HumidifierState);
    } else {
      Serial.println("Skipping ThingSpeak (invalid data).");
    }
  }

  delay(5000); // matches SCD41 measurement interval
}