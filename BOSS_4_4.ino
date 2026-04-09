// ============================================================
//  BOSS 4.6 — Chamber Control (SHT31 CH2 + Dual SCD41 CH3/CH4 + Wi-Fi)
//  Overshoot-tamed PID (anti-windup + derivative + 10 s window)
//  Intake fan ONLY vents on high humidity
//  Averages Temp/RH across SHT31 (CH2) + SCD41s (CH3 & CH4)
//  Uploads Field7 = Temp(avg, °C), Field8 = CO₂(avg, ppm)
//  API Key: HI58K9GBMNC040NC
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <SensirionI2cScd4x.h>
#include <Adafruit_SHT31.h>
#include <math.h>

#define TCA_ADDR 0x70

// ---------- Wi-Fi & ThingSpeak ----------
const char* ssid     = "DTUdevice";
const char* password = "an051TCF";
const char* tsApiKey = "HI58K9GBMNC040NC";

unsigned long lastTS = 0;
const unsigned long TS_PERIOD_MS = 20000UL;  // ≥15 s per TS rules

// ---------- Relay pins ----------
#define FAN_PIN        27
#define HEATER_PIN     25
#define HUMIDIFIER_PIN 26
const bool RELAY_ACTIVE_LOW = false;

inline void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, RELAY_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}

// ---------- Setpoints ----------
const float TEMP_SETPOINT    = 30.0f;
const float TEMP_HYSTERESIS  = 0.5f;
const float HUMID_SETPOINT   = 75.0f;
const float HUMID_HYSTERESIS = 5.0f;   // Fan ON above set+hyst; OFF below set

// ---------- Fan anti-chatter ----------
const float RH_EMA_ALPHA = 0.65f;      // faster response (less lag)
const unsigned long FAN_MIN_ON_MS  = 30000UL;
const unsigned long FAN_MIN_OFF_MS = 30000UL;
unsigned long fanLastChangeMs = 0;

// ---------- PID (humidifier) ----------
const float Kp = 1.8f;
const float Ki = 0.010f;
const float Kd = 0.60f;
const float HUMID_DEADBAND = 2.0f;     // ±2 %RH (no action)
const unsigned long PID_WINDOW_MS = 10000UL;

float humid_int = 0.0f;
unsigned long last_pid_ms = 0, window_start_ms = 0;
float last_RH_ema = NAN;

// Near-target helpers
const float NEAR_BAND = 2.0f;          // within 2 %RH of setpoint
const float MAX_NEAR_DUTY = 35.0f;     // cap duty when close
const float DERIV_CUTOFF = 0.25f;      // %RH/s considered "rising fast"

// ---------- Sensors ----------
SensirionI2cScd4x scd4x;
Adafruit_SHT31 sht31;
bool sht31_ok = false;

float ChamberTemp = NAN, ChamberHumidity = NAN, ChamberCO2 = NAN, RH_ema = NAN;

// ---------- Relay states ----------
bool FanState = false, HeaterState = false, HumidifierState = false;

// ---------- I2C mux ----------
void tcaSelect(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
  delay(3);
}

// ---------- Wi-Fi ----------
void connectWiFi() {
  Serial.print("Connecting to Wi-Fi "); Serial.println(ssid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi connected!");
    Serial.print("IP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWi-Fi connect timeout.");
  }
}

// ---------- ThingSpeak ----------
void sendToThingSpeak(float tempC, float co2ppm) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi not connected (skip ThingSpeak).");
    return;
  }
  HTTPClient http;
  String url = "http://api.thingspeak.com/update?api_key=" + String(tsApiKey);
  url += "&field7=" + String(tempC, 2);
  url += "&field8=" + String(co2ppm, 0);
  http.begin(url);
  int code = http.GET();
  Serial.print("ThingSpeak response: "); Serial.println(code);
  http.end();
}

// ---------- Helpers ----------
static inline float avg_list(const float* vals, int n) {
  float s = 0.0f; int c = 0;
  for (int i=0;i<n;i++) if (!isnan(vals[i])) { s += vals[i]; c++; }
  return (c>0) ? (s / c) : NAN;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);
  delay(600);
  Wire.begin();

  pinMode(FAN_PIN, OUTPUT);
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(HUMIDIFIER_PIN, OUTPUT);
  relayWrite(FAN_PIN, false);
  relayWrite(HEATER_PIN, false);
  relayWrite(HUMIDIFIER_PIN, false);

  Serial.println("=== BOSS 4.6 Init (SHT31 CH2 + Dual SCD41 CH3/4 + Wi-Fi) ===");
  Serial.println("Overshoot control: shorter window, anti-windup, derivative, anticipatory cut.");

  connectWiFi();

  // Init SHT31 on CH2 (try 0x44 then 0x45)
  tcaSelect(2);
  sht31_ok = sht31.begin(0x44);
  if (!sht31_ok) {
    Serial.println("SHT31 0x44 not found, trying 0x45...");
    sht31_ok = sht31.begin(0x45);
  }
  Serial.println(sht31_ok ? "SHT31 started on CH2." : "SHT31 init failed on CH2.");

  // Start SCD41 on CH3 & CH4
  for (uint8_t ch : {3, 4}) {
    tcaSelect(ch);
    scd4x.begin(Wire, 0x62);
    scd4x.stopPeriodicMeasurement();
    delay(20);
    uint16_t error = scd4x.startPeriodicMeasurement();
    if (error) {
      char msg[64]; errorToString(error, msg, sizeof(msg));
      Serial.printf("CH%d SCD41 start error: %s\n", ch, msg);
    } else {
      Serial.printf("CH%d SCD41 started.\n", ch);
    }
  }

  last_pid_ms = millis();
  window_start_ms = last_pid_ms;
  fanLastChangeMs = last_pid_ms;
}

// ---------- Loop ----------
void loop() {
  // Wi-Fi autoreconnect + 5-min watchdog
  static unsigned long wifiFailStart = 0;
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi disconnected! Reconnecting...");
    WiFi.disconnect(); WiFi.begin(ssid, password);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) { delay(500); Serial.print("."); }
    if (WiFi.status() == WL_CONNECTED) { Serial.println("\nWi-Fi reconnected!"); wifiFailStart = 0; }
    else {
      Serial.println("\nWi-Fi reconnect failed.");
      if (wifiFailStart == 0) wifiFailStart = millis();
      if (millis() - wifiFailStart > 300000UL) { Serial.println("Wi-Fi down 5 min — restarting..."); ESP.restart(); }
    }
  } else wifiFailStart = 0;

  // Read SHT31 on CH2
  float shtT = NAN, shtRH = NAN;
  if (sht31_ok) {
    tcaSelect(2);
    float t = sht31.readTemperature();
    float h = sht31.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      shtT = t; shtRH = h;
      Serial.printf("SHT31 CH2: %.2f°C, %.2f%%RH\n", t, h);
    } else {
      Serial.println("SHT31 CH2 read failed.");
    }
  }

  // Read both SCD41s (CH3, CH4)
  float scdT3 = NAN, scdRH3 = NAN, scdCO23 = NAN;
  float scdT4 = NAN, scdRH4 = NAN, scdCO24 = NAN;

  for (uint8_t ch : {3,4}) {
    tcaSelect(ch);
    uint16_t co2; float t,h;
    uint16_t err = scd4x.readMeasurement(co2,t,h);
    if(!err && co2!=0){
      if (ch==3) { scdT3=t; scdRH3=h; scdCO23=co2; }
      else       { scdT4=t; scdRH4=h; scdCO24=co2; }
      Serial.printf("SCD41 CH%u: %.2f°C, %.2f%%RH, %u ppm\n", ch, t, h, co2);
    } else {
      Serial.printf("SCD41 CH%u not ready\n", ch);
    }
  }

  // Average across sensors
  const float T_list[]  = {shtT, scdT3, scdT4};
  const float RH_list[] = {shtRH, scdRH3, scdRH4};
  const float CO2_list[] = {scdCO23, scdCO24};

  ChamberTemp     = avg_list(T_list, 3);
  ChamberHumidity = avg_list(RH_list, 3);
  ChamberCO2      = avg_list(CO2_list, 2);  // CO₂ only from SCD41s

  // Update RH EMA
  if (!isnan(ChamberHumidity)) {
    if (isnan(RH_ema)) RH_ema = ChamberHumidity;
    else RH_ema = RH_EMA_ALPHA*ChamberHumidity + (1.0f-RH_EMA_ALPHA)*RH_ema;
  }

  // Console summary
  Serial.println("=== Chamber (Averaged) ===");
  if (!isnan(ChamberTemp))     Serial.printf("Temp(avg): %.2f°C  [SHT2:%.2f  SCD3:%.2f  SCD4:%.2f]\n", ChamberTemp, shtT, scdT3, scdT4);
  else                         Serial.println("Temp(avg): NaN");
  if (!isnan(ChamberHumidity)) Serial.printf("RH(avg):   %.2f%%  [SHT2:%.2f  SCD3:%.2f  SCD4:%.2f]  EMA:%.2f\n", ChamberHumidity, shtRH, scdRH3, scdRH4, RH_ema);
  else                         Serial.println("RH(avg):   NaN");
  if (!isnan(ChamberCO2))      Serial.printf("CO₂(avg):  %.0f ppm  [SCD3:%.0f  SCD4:%.0f]\n", ChamberCO2, scdCO23, scdCO24);
  else                         Serial.println("CO₂(avg):  NaN");
  Serial.println("==========================");

  // Heater (hysteresis)
  if(!isnan(ChamberTemp)){
    if(!HeaterState && ChamberTemp < (TEMP_SETPOINT - TEMP_HYSTERESIS)){ HeaterState=true; relayWrite(HEATER_PIN,true);  Serial.println("Heater ON"); }
    else if(HeaterState && ChamberTemp > (TEMP_SETPOINT + TEMP_HYSTERESIS)){ HeaterState=false; relayWrite(HEATER_PIN,false); Serial.println("Heater OFF"); }
  }

  // Humidifier PID (anti-overshoot) using averaged RH_ema
  if(!isnan(RH_ema)){
    unsigned long now_ms = millis();
    float dt = (now_ms - last_pid_ms)/1000.0f; if(dt < 0.001f) dt = 0.001f;

    float rawErr = HUMID_SETPOINT - RH_ema;
    float err = (fabsf(rawErr) < HUMID_DEADBAND) ? 0.0f : rawErr;

    // derivative on measurement (positive when RH rising)
    float der = 0.0f;
    if (!isnan(last_RH_ema)) der = (RH_ema - last_RH_ema) / dt;
    last_RH_ema = RH_ema;

    // Conditional anti-windup
    float proposed_int = humid_int + err * dt;
    float out_pre = Kp*err + Ki*proposed_int - Kd*der;
    float out = out_pre;
    if (out < 0.0f) out = 0.0f; else if (out > 100.0f) out = 100.0f;
    bool blockInt = (out <= 0.0f  && err < 0.0f) || (out >= 100.0f && err > 0.0f);
    if (!blockInt) humid_int = proposed_int;

    // Recompute with accepted integral
    out_pre = Kp*err + Ki*humid_int - Kd*der;
    out = out_pre;
    if (out < 0.0f) out = 0.0f; else if (out > 100.0f) out = 100.0f;

    // Anticipatory cut near setpoint if rising fast
    if (der > DERIV_CUTOFF && RH_ema > (HUMID_SETPOINT - 0.8f)) out = 0.0f;

    // Soft cap when near target
    if (err > 0.0f && rawErr <= NEAR_BAND) if (out > MAX_NEAR_DUTY) out = MAX_NEAR_DUTY;

    // Time-proportioning window
    if (now_ms - window_start_ms >= PID_WINDOW_MS) window_start_ms = now_ms;
    unsigned long onMs = (unsigned long)((out/100.0f)*PID_WINDOW_MS);
    bool humidOn = (millis() - window_start_ms) < onMs;

    if (humidOn != HumidifierState){
      HumidifierState = humidOn;
      relayWrite(HUMIDIFIER_PIN, humidOn);
      Serial.printf("Humidifier → %s (duty=%.1f%%, err=%.2f, der=%.3f %%/s)\n",
                    humidOn ? "ON" : "OFF", out, err, der);
    }

    last_pid_ms = now_ms;
  }

  // Intake Fan — ONLY for venting (based on averaged RH_ema)
  {
    unsigned long now = millis();
    if (!isnan(RH_ema)) {
      bool wantFan = FanState;
      if (!FanState && RH_ema > (HUMID_SETPOINT + HUMID_HYSTERESIS)) wantFan = true;
      else if (FanState && RH_ema < HUMID_SETPOINT)                 wantFan = false;

      if (wantFan != FanState) {
        bool canChange = false;
        if (wantFan)  canChange = (now - fanLastChangeMs) >= FAN_MIN_OFF_MS; // OFF→ON
        else          canChange = (now - fanLastChangeMs) >= FAN_MIN_ON_MS;  // ON→OFF

        if (canChange) {
          FanState = wantFan; relayWrite(FAN_PIN, FanState); fanLastChangeMs = now;
          Serial.printf("Fan → %s (RH_ema(avg)=%.1f, set=%.1f, hyst=%.1f)\n",
                        FanState?"ON":"OFF", RH_ema, HUMID_SETPOINT, HUMID_HYSTERESIS);
        }
      }
    } else {
      if (FanState) { FanState=false; relayWrite(FAN_PIN,false); fanLastChangeMs=now; Serial.println("Fan → OFF (no RH)"); }
    }
  }

  // ThingSpeak (Fields 7 & 8) — Temp(avg) & CO₂(avg)
  if (millis() - lastTS > TS_PERIOD_MS) {
    lastTS = millis();
    if (!isnan(ChamberTemp) && !isnan(ChamberCO2)) sendToThingSpeak(ChamberTemp, ChamberCO2);
    else Serial.println("Skipping ThingSpeak (NaN data).");
  }

  delay(5000); // sensor cadence
}
