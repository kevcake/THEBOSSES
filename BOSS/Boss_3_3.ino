// ============================================================
//  BOSS 3.3 — Chamber Control
//  SCD41 CH4 + SHT31 CH3 + ThingSpeak
//
//  Updates:
//  - NO FAN
//  - heater changed from hysteresis to time-proportioning control
//  - more conservative humidifier PID for no-fan system
//  - uploads Field1..5: T(avg), RH(avg), CO2(SCD41), Heater, Humidifier
//
//  API Key: ZWA5ARRURP1F9KNJ
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_SHT31.h>
#include <math.h>

#define TCA_ADDR 0x70

// ---------- Wi-Fi + ThingSpeak ----------
const char* ssid     = "DTUdevice";
const char* password = "an051TCF";
const char* tsApiKey = "ZWA5ARRURP1F9KNJ";
const unsigned long TS_PERIOD_MS = 20000UL; // >=15 s rule
unsigned long lastTS = 0;

// ---------- Setpoints ----------
const float TEMP_SETPOINT  = 30.0f;
const float HUMID_SETPOINT = 75.0f;

// ---------- Temperature control ----------
// Strong heater + delayed sensor -> use slow time-proportional control
float TempFilt = NAN;

// Heater output window
const unsigned long TEMP_WINDOW_MS = 10000UL;   // 10 s window
unsigned long temp_window_start_ms = 0;

// Temperature shaping
const float TEMP_FULL_ON_BELOW = 2.0f;   // if >=2.0 C below setpoint -> max duty
const float TEMP_APPROACH_BAND = 1.5f;   // taper more gently near setpoint
const float TEMP_MAX_DUTY      = 10.0f;  // conservative for strong heater
const float TEMP_NEAR_DUTY     = 4.0f;   // max duty inside approach band

// Low-pass filter strength
const float TEMP_FILTER_ALPHA = 0.20f;

// Anti-overshoot lockout
const unsigned long HEATER_MIN_OFF_MS = 30000UL; // stay off at least 30 s after OFF
unsigned long heater_last_off_ms = 0;

// ---------- PID (humidifier) ----------
const float Kp = 2.0f;
const float Ki = 0.01f;
const float Kd = 0.0f;
const float HUMID_DEADBAND = 2.0f;
const unsigned long PID_WINDOW_MS = 40000UL;

float humid_int = 0.0f;
unsigned long last_pid_ms = 0, humid_window_start_ms = 0;

// ---------- RH smoothing ----------
const float RH_EMA_ALPHA = 0.35f;   // slower/more stable than before
float RH_ema = NAN;

// ---------- Humidifier safety helpers ----------
const float HUMID_NEAR_BAND   = 2.0f;   // within 2 %RH of setpoint
const float HUMID_MAX_NEAR_DUTY = 25.0f; // cap duty near target
const float HUMID_RISE_CUTOFF = 0.12f;  // %RH/s considered rising fast
float last_RH_ema = NAN;

// ---------- Relays ----------
struct Relay { const char* name; uint8_t pin; bool activeLow; };
Relay RELAY_HEATER      = {"Heater",     25, false};
Relay RELAY_HUMIDIFIER  = {"Humidifier", 26, false};

inline void relayWrite(const Relay& r, bool on) {
  digitalWrite(r.pin, r.activeLow ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}
bool HeaterState = false, HumidifierState = false;

// ---------- Sensors ----------
SensirionI2cScd4x scd4x;
Adafruit_SHT31 sht31;
bool sht31_ok = false;

float SCD_T = NAN, SCD_RH = NAN, ChamberCO2 = NAN; // CH4
float SHT_T = NAN, SHT_RH = NAN;                   // CH3
float ChamberTemp = NAN, ChamberHumidity = NAN;    // averaged values

// ---------- Helper ----------
void tcaSelect(uint8_t ch) {
  if (ch > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
  delay(3);
}

float avg2(float a, float b) {
  bool va = !isnan(a), vb = !isnan(b);
  if (va && vb) return 0.5f * (a + b);
  if (va) return a;
  if (vb) return b;
  return NAN;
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
    Serial.println("Wi-Fi not connected (skip).");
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
  if (code > 0) Serial.printf("ThingSpeak response: %d\n", code);
  else Serial.printf("ThingSpeak send failed: %d\n", code);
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
    float x = (err - TEMP_APPROACH_BAND) / (TEMP_FULL_ON_BELOW - TEMP_APPROACH_BAND);
    duty = TEMP_NEAR_DUTY + x * (TEMP_MAX_DUTY - TEMP_NEAR_DUTY);
  }
  else {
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

  if (isnan(TempFilt)) {
    TempFilt = ChamberTemp;
  } else {
    TempFilt = (1.0f - TEMP_FILTER_ALPHA) * TempFilt + TEMP_FILTER_ALPHA * ChamberTemp;
  }

  unsigned long now = millis();

  if (now - temp_window_start_ms >= TEMP_WINDOW_MS) {
    temp_window_start_ms = now;
  }

  float duty = computeHeaterDuty(TempFilt);
  unsigned long onMs = (unsigned long)(TEMP_WINDOW_MS * duty / 100.0f);
  bool wantHeaterOn = ((now - temp_window_start_ms) < onMs);

  if (TempFilt >= TEMP_SETPOINT) {
    wantHeaterOn = false;
  }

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
                  ChamberTemp, TempFilt, duty, onMs);
  } else {
    Serial.printf("Heater hold %s | Traw=%.2f C | Tfilt=%.2f C | duty=%.1f %% | onMs=%lu\n",
                  HeaterState ? "ON" : "OFF",
                  ChamberTemp, TempFilt, duty, onMs);
  }
}

// ---------- Humidifier controller ----------
void updateHumidifierControl() {
  if (isnan(RH_ema)) {
    if (HumidifierState) {
      HumidifierState = false;
      relayWrite(RELAY_HUMIDIFIER, false);
      Serial.println("Humidifier OFF (NaN humidity)");
    }
    return;
  }

  unsigned long now_ms = millis();
  float dt = (now_ms - last_pid_ms) / 1000.0f;
  if (dt < 0.001f) dt = 0.001f;

  float rawErr = HUMID_SETPOINT - RH_ema;
  float err = (fabsf(rawErr) < HUMID_DEADBAND) ? 0.0f : rawErr;

  // derivative on measurement
  float der = 0.0f;
  if (!isnan(last_RH_ema)) der = (RH_ema - last_RH_ema) / dt;
  last_RH_ema = RH_ema;

  // integrate gently
  humid_int += err * dt;
  float imax = 100.0f / max(Ki, 0.0001f);
  humid_int = constrain(humid_int, -imax, imax);

  float out = Kp * err + Ki * humid_int - Kd * der;
  out = constrain(out, 0.0f, 100.0f);

  // anticipatory cut if RH already rising close to target
  if (der > HUMID_RISE_CUTOFF && RH_ema > (HUMID_SETPOINT - 0.8f)) {
    out = 0.0f;
  }

  // soft cap near target
  if (err > 0.0f && rawErr <= HUMID_NEAR_BAND) {
    if (out > HUMID_MAX_NEAR_DUTY) out = HUMID_MAX_NEAR_DUTY;
  }

  if (now_ms - humid_window_start_ms >= PID_WINDOW_MS) {
    humid_window_start_ms = now_ms;
  }

  unsigned long onMs = (unsigned long)((out / 100.0f) * PID_WINDOW_MS);
  bool humidOn = ((millis() - humid_window_start_ms) < onMs);

  if (humidOn != HumidifierState) {
    HumidifierState = humidOn;
    relayWrite(RELAY_HUMIDIFIER, HumidifierState);
    Serial.printf("Humidifier -> %s (duty=%.1f%%, err=%.2f, der=%.3f %%/s)\n",
                  HumidifierState ? "ON" : "OFF", out, err, der);
  } else {
    Serial.printf("Humidifier hold %s (duty=%.1f%%, err=%.2f, der=%.3f %%/s)\n",
                  HumidifierState ? "ON" : "OFF", out, err, der);
  }

  last_pid_ms = now_ms;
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

  Serial.println("=== BOSS 3.3 Init (SCD41 CH4 + SHT31 CH3, no fan) ===");
  connectWiFi();

  // Init SHT31 on CH3 (try 0x44 then 0x45)
  tcaSelect(3);
  sht31_ok = sht31.begin(0x44);
  if (!sht31_ok) {
    Serial.println("SHT31 0x44 not found, trying 0x45...");
    sht31_ok = sht31.begin(0x45);
  }
  Serial.println(sht31_ok ? "SHT31 started on CH3." : "SHT31 init failed on CH3.");

  // Init SCD41 on CH4
  tcaSelect(4);
  scd4x.begin(Wire, 0x62);
  scd4x.stopPeriodicMeasurement();
  delay(20);
  uint16_t err = scd4x.startPeriodicMeasurement();
  if (err) {
    char msg[64];
    errorToString(err, msg, sizeof(msg));
    Serial.printf("SCD41 start error: %s\n", msg);
  } else {
    Serial.println("SCD41 started on CH4.");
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
        Serial.println("Wi-Fi down >5 min - restarting...");
        ESP.restart();
      }
    }
  } else {
    wifiFailStart = 0;
  }

  // --- Read SHT31 (CH3) ---
  SHT_T = NAN;
  SHT_RH = NAN;
  if (sht31_ok) {
    tcaSelect(3);
    float t = sht31.readTemperature();
    float h = sht31.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      SHT_T = t;
      SHT_RH = h;
      Serial.printf("SHT31 CH3: %.2f C, %.2f %%RH\n", t, h);
    } else {
      Serial.println("SHT31 CH3 read failed.");
    }
  }

  // --- Read SCD41 (CH4) ---
  tcaSelect(4);
  uint16_t co2;
  float t4, h4;
  uint16_t readErr = scd4x.readMeasurement(co2, t4, h4);
  if (!readErr && co2 != 0) {
    SCD_T = t4;
    SCD_RH = h4;
    ChamberCO2 = co2;
    Serial.printf("SCD41 CH4: %.2f C, %.2f %%RH, %u ppm\n", t4, h4, co2);
  } else {
    Serial.println("SCD41 CH4 not ready.");
    SCD_T = NAN;
    SCD_RH = NAN;
    ChamberCO2 = NAN;
  }

  // --- Average T/RH across SHT31 (CH3) and SCD41 (CH4) ---
  ChamberTemp     = avg2(SHT_T, SCD_T);
  ChamberHumidity = avg2(SHT_RH, SCD_RH);

  // --- Update RH EMA ---
  if (!isnan(ChamberHumidity)) {
    if (isnan(RH_ema)) RH_ema = ChamberHumidity;
    else RH_ema = RH_EMA_ALPHA * ChamberHumidity + (1.0f - RH_EMA_ALPHA) * RH_ema;
  }

  // --- Console summary ---
  Serial.println("=== Chamber (Averaged) ===");
  if (!isnan(ChamberTemp))
    Serial.printf("Temp(avg): %.2f C  (SHT:%.2f, SCD:%.2f)\n", ChamberTemp, SHT_T, SCD_T);
  else
    Serial.println("Temp(avg): NaN");

  if (!isnan(ChamberHumidity))
    Serial.printf("RH(avg):   %.2f %%RH (SHT:%.2f, SCD:%.2f)  EMA: %.2f\n", ChamberHumidity, SHT_RH, SCD_RH, RH_ema);
  else
    Serial.println("RH(avg):   NaN");

  if (!isnan(ChamberCO2))
    Serial.printf("CO2:       %.0f ppm\n", ChamberCO2);
  else
    Serial.println("CO2:       NaN");

  Serial.println("==========================");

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