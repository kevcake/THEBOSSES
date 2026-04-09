// ============================================================
//  BOSS 5.1 — Chamber Control
//  3×SCD41 CH1–CH3 + ThingSpeak
//  HTTP upload version — Wi-Fi auto-reconnect + 5-min watchdog
//
//  Temperature control updated for:
//  - very strong ON/OFF heater
//  - delayed temperature sensor response
//  - overshoot reduction using time-proportioning
//
//  NOTE:
//  - No fan installed
//  - No active cooling
//  - No humidity vent control
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <SensirionI2cScd4x.h>
#include <math.h>

#define TCA_ADDR 0x70

// ---------- Wi-Fi + ThingSpeak ----------
const char* ssid     = "DTUdevice";
const char* password = "cz3ffPHC5Uf2";
const char* tsApiKey = "HI58K9GBMNC040NC";

unsigned long lastTS = 0;
const unsigned long TS_PERIOD_MS = 20000UL;  // >= 15 s rule

// ---------- Setpoints ----------
const float TEMP_SETPOINT   = 30.0f;
const float HUMID_SETPOINT  = 70.0f;

// ---------- Temperature control ----------
// Strong heater + delayed sensor -> use slow time-proportional control
float TempFilt = NAN;

// Heater output window
const unsigned long TEMP_WINDOW_MS = 10000UL;   // 10 s window
unsigned long temp_window_start_ms = 0;

// Temperature shaping
const float TEMP_FULL_ON_BELOW = 2.0f;   // if >=2.0 C below setpoint -> max duty
const float TEMP_APPROACH_BAND = 1.5f;   // taper more gently near setpoint
const float TEMP_MAX_DUTY      = 15.0f;  // max heater duty (%), conservative start
const float TEMP_NEAR_DUTY     = 6.0f;   // max duty inside approach band (%)

// Low-pass filter strength
// new = old*(1-alpha) + raw*alpha
const float TEMP_FILTER_ALPHA = 0.20f;

// Anti-overshoot lockout
const unsigned long HEATER_MIN_OFF_MS = 20000UL;  // stay off at least 20 s after OFF
unsigned long heater_last_off_ms = 0;

// ---------- PID (humidifier only) ----------
const float Kp = 3.0f;
const float Ki = 0.02f;
const float Kd = 0.0f;
const float HUMID_DEADBAND = 2.0f;
const unsigned long PID_WINDOW_MS = 30000UL;

float humid_int = 0.0f, last_err = 0.0f;
unsigned long last_pid_ms = 0, humid_window_start_ms = 0;

// ---------- Relays ----------
struct Relay {
  const char* name;
  uint8_t pin;
  bool activeLow;
};

Relay RELAY_HEATER      = {"Heater",     25, false};
Relay RELAY_HUMIDIFIER  = {"Humidifier", 26, false};

inline void relayWrite(const Relay& r, bool on) {
  digitalWrite(r.pin, r.activeLow ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}

bool HeaterState = false;
bool HumidifierState = false;

// ---------- Sensors ----------
SensirionI2cScd4x scd4x;
float ChamberTemp = NAN, ChamberHumidity = NAN, ChamberCO2 = NAN;

// ---------- I2C helper ----------
void tcaSelect(uint8_t ch) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
  delay(3);
}

// ---------- Wi-Fi ----------
void connectWiFi() {
  Serial.printf("Connecting to Wi-Fi %s\n", ssid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000UL) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi connected!");
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWi-Fi connect timeout.");
  }
}

// ---------- ThingSpeak uploader ----------
void sendToThingSpeak(float t, float rh, uint16_t co2,
                      bool heat, bool humid) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi not connected (skip ThingSpeak).");
    return;
  }

  HTTPClient http;
  String url = "http://api.thingspeak.com/update?api_key=" + String(tsApiKey);
  url += "&field1=" + String(t, 2);
  url += "&field2=" + String(rh, 2);
  url += "&field3=" + String(co2);
  url += "&field4=" + String(heat ? 1 : 0);
  url += "&field5=" + String(humid ? 1 : 0);

  http.begin(url);
  int code = http.GET();
  if (code > 0) {
    Serial.printf("ThingSpeak response: %d\n", code);
  } else {
    Serial.printf("ThingSpeak send failed: %d\n", code);
  }
  http.end();
}

// ---------- Temperature controller ----------
float computeHeaterDuty(float tempFiltered) {
  float err = TEMP_SETPOINT - tempFiltered;  // positive when too cold
  float duty = 0.0f;

  if (err <= 0.0f) {
    duty = 0.0f;
  }
  else if (err >= TEMP_FULL_ON_BELOW) {
    duty = TEMP_MAX_DUTY;
  }
  else if (err >= TEMP_APPROACH_BAND) {
    // interpolate from TEMP_NEAR_DUTY up to TEMP_MAX_DUTY
    float x = (err - TEMP_APPROACH_BAND) / (TEMP_FULL_ON_BELOW - TEMP_APPROACH_BAND);
    duty = TEMP_NEAR_DUTY + x * (TEMP_MAX_DUTY - TEMP_NEAR_DUTY);
  }
  else {
    // inside approach band: taper toward zero near setpoint
    float x = err / TEMP_APPROACH_BAND;   // 0..1
    duty = x * TEMP_NEAR_DUTY;
  }

  return constrain(duty, 0.0f, TEMP_MAX_DUTY);
}

void updateHeaterControl() {
  if (isnan(ChamberTemp)) {
    if (HeaterState) {
      HeaterState = false;
      relayWrite(RELAY_HEATER, false);
      heater_last_off_ms = millis();
      Serial.println("Heater OFF (NaN temperature)");
    }
    return;
  }

  // Low-pass filtered temp
  if (isnan(TempFilt)) {
    TempFilt = ChamberTemp;
  } else {
    TempFilt = (1.0f - TEMP_FILTER_ALPHA) * TempFilt + TEMP_FILTER_ALPHA * ChamberTemp;
  }

  unsigned long now = millis();

  // Start new output window
  if (now - temp_window_start_ms >= TEMP_WINDOW_MS) {
    temp_window_start_ms = now;
  }

  float duty = computeHeaterDuty(TempFilt);
  unsigned long onMs = (unsigned long)(TEMP_WINDOW_MS * duty / 100.0f);
  bool wantHeaterOn = ((now - temp_window_start_ms) < onMs);

  // Extra anti-overshoot rule:
  // once filtered temp is at/above setpoint, force OFF
  if (TempFilt >= TEMP_SETPOINT) {
    wantHeaterOn = false;
  }

  // Enforce minimum off time before allowing heater back on
  if (wantHeaterOn && (now - heater_last_off_ms < HEATER_MIN_OFF_MS)) {
    wantHeaterOn = false;
  }

  if (wantHeaterOn != HeaterState) {
    HeaterState = wantHeaterOn;
    relayWrite(RELAY_HEATER, HeaterState);

    if (!HeaterState) {
      heater_last_off_ms = now;
    }

    Serial.printf("Heater -> %s | Traw=%.2f C | Tfilt=%.2f C | duty=%.1f %% | onMs=%lu\n",
                  HeaterState ? "ON" : "OFF",
                  ChamberTemp,
                  TempFilt,
                  duty,
                  onMs);
  } else {
    Serial.printf("Heater hold %s | Traw=%.2f C | Tfilt=%.2f C | duty=%.1f %% | onMs=%lu\n",
                  HeaterState ? "ON" : "OFF",
                  ChamberTemp,
                  TempFilt,
                  duty,
                  onMs);
  }
}

// ---------- Humidifier controller ----------
void updateHumidifierControl() {
  if (isnan(ChamberHumidity)) {
    if (HumidifierState) {
      HumidifierState = false;
      relayWrite(RELAY_HUMIDIFIER, false);
      Serial.println("Humidifier OFF (NaN humidity)");
    }
    return;
  }

  unsigned long now = millis();
  float dt = (now - last_pid_ms) / 1000.0f;
  if (dt < 0.001f) dt = 0.001f;

  float rawErr = HUMID_SETPOINT - ChamberHumidity;
  float err = (fabs(rawErr) < HUMID_DEADBAND) ? 0.0f : rawErr;
  float der = (err - last_err) / dt;

  humid_int += err * dt;

  float imax = 100.0f / max(Ki, 0.0001f);
  humid_int = constrain(humid_int, -imax, imax);

  float out = constrain(Kp * err + Ki * humid_int + Kd * der, 0.0f, 100.0f);

  if (now - humid_window_start_ms >= PID_WINDOW_MS) {
    humid_window_start_ms = now;
  }

  unsigned long onMs = (unsigned long)((out / 100.0f) * PID_WINDOW_MS);
  bool humidOn = ((now - humid_window_start_ms) < onMs);

  if (humidOn != HumidifierState) {
    HumidifierState = humidOn;
    relayWrite(RELAY_HUMIDIFIER, HumidifierState);
    Serial.printf("Humidifier -> %s (%.1f %%)\n",
                  HumidifierState ? "ON" : "OFF", out);
  } else {
    Serial.printf("Humidifier hold %s (%.1f %%)\n",
                  HumidifierState ? "ON" : "OFF", out);
  }

  last_err = err;
  last_pid_ms = now;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);
  delay(400);
  Wire.begin();

  pinMode(RELAY_HEATER.pin, OUTPUT);
  pinMode(RELAY_HUMIDIFIER.pin, OUTPUT);

  relayWrite(RELAY_HEATER, false);
  relayWrite(RELAY_HUMIDIFIER, false);

  Serial.println("=== BOSS 5.2 Init (3xSCD41 CH1-CH3, no fan) ===");
  connectWiFi();

  // Initialize sensors
  for (uint8_t ch : {1, 2, 3}) {
    tcaSelect(ch);
    scd4x.begin(Wire, 0x62);
    scd4x.stopPeriodicMeasurement();
    delay(20);

    uint16_t err = scd4x.startPeriodicMeasurement();
    if (err) {
      char msg[64];
      errorToString(err, msg, sizeof(msg));
      Serial.printf("[CH%d] SCD41 start error: %s\n", ch, msg);
    } else {
      Serial.printf("[CH%d] SCD41 started.\n", ch);
    }
  }

  last_pid_ms = millis();
  humid_window_start_ms = last_pid_ms;
  temp_window_start_ms = millis();
  heater_last_off_ms = 0;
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
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000UL) {
      delay(500);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\nWi-Fi reconnected!");
      wifiFailStart = 0;
    } else {
      Serial.println("\nWi-Fi reconnect failed.");
      if (wifiFailStart == 0) wifiFailStart = millis();

      if (millis() - wifiFailStart > 300000UL) {
        Serial.println("Wi-Fi down > 5 min - restarting...");
        ESP.restart();
      }
    }
  } else {
    wifiFailStart = 0;
  }

  // --- Read 3xSCD41 sensors ---
  float sumT = 0, sumRH = 0, sumCO2 = 0;
  int n = 0;

  for (uint8_t ch : {1, 2, 3}) {
    tcaSelect(ch);

    uint16_t co2;
    float t, h;
    uint16_t err = scd4x.readMeasurement(co2, t, h);

    if (!err && co2 != 0) {
      sumT += t;
      sumRH += h;
      sumCO2 += co2;
      n++;
      Serial.printf("[CH%d] %.2f C, %.2f %%RH, %u ppm\n", ch, t, h, co2);
    } else {
      Serial.printf("[CH%d] Data not ready or error.\n", ch);
    }
  }

  if (n > 0) {
    ChamberTemp = sumT / n;
    ChamberHumidity = sumRH / n;
    ChamberCO2 = sumCO2 / n;
  } else {
    ChamberTemp = NAN;
    ChamberHumidity = NAN;
    ChamberCO2 = NAN;
  }

  Serial.println("=== Chamber (avg SCD41 CH1-CH3) ===");
  Serial.printf("Temp: %.2f C | RH: %.2f %% | CO2: %.0f ppm\n",
                ChamberTemp, ChamberHumidity, ChamberCO2);
  Serial.println("===================================");

  // --- Controls ---
  updateHeaterControl();
  updateHumidifierControl();

  // --- ThingSpeak upload ---
  if (millis() - lastTS > TS_PERIOD_MS) {
    lastTS = millis();
    if (!isnan(ChamberTemp) && !isnan(ChamberHumidity) && !isnan(ChamberCO2)) {
      sendToThingSpeak(ChamberTemp, ChamberHumidity, (uint16_t)ChamberCO2,
                       HeaterState, HumidifierState);
    } else {
      Serial.println("Skipping ThingSpeak (NaN data).");
    }
  }

  delay(5000);
}