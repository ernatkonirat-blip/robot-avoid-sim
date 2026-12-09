/*
  СӨЖ №3, 15-нұсқа — толық робот: APF, VFH, Bug2 автоматты режимде
  ESP32 + L298N + 4 DC мотор (4WD) + MPU-6050 + 2 × LM393 + 2 × HC-SR04 (бүйірде) + VL53L0X лазер (SG90 радарда) + RGB LED + зуммер
  Ернат Маратұлы, РиРС 23-11

  Басқару жолдары (бәрі бір JSON командаларын қолданады):
    1) GitHub сайты:  https://ernatkonirat-blip.github.io/robot-avoid-sim/#live
         - Bluetooth (BLE, әдепкі режим): Chrome/Edge — компьютерде немесе Android-та, интернетсіз.
           Байланыс үзілсе, робот қайта көрінеді, сайт өзі қайта қосылады.
         - Wi-Fi арқылы (MQTT, интернет керек): баптаудан «Wi-Fi» режимін таңда
         - USB кабель арқылы (Web Serial, Chrome/Edge)
    2) Wi-Fi режимінде роботтың өз беті:  ROBOT-V15 желісі → http://192.168.4.1

  USE_WIFI = 0 (әдепкі): тек Bluetooth + USB. Кез келген ESP32 тақтасында әдепкі жад бөлімінде сыяды,
                       қосымша кітапхана керек емес.
  USE_WIFI = 1: Bluetooth + Wi-Fi (MQTT, өз беті). Онда:
       Tools → Board → «ESP32 Dev Module», Tools → Partition Scheme → «Huge APP (3MB No OTA)»,
       Library Manager → PubSubClient (Nick O'Leary).

  Пиндер:
    L298N  сол ENA 25, IN1 26, IN2 27 | оң ENB 32, IN3 33, IN4 4
    LM393  сол DO 14, оң DO 5           | MPU-6050 SDA 21, SCL 22
    HC-SR04 (ECHO-ға 1 кОм + 2 кОм бөлгіш):
       оң бүйір (−90°)  TRIG 16, ECHO 34      сол бүйір (+90°) TRIG 23, ECHO 13
    VL53L0X лазер (алдыңғы радар, SG90 үстінде): SDA 21, SCL 22 (MPU-6050-пен ортақ I2C), VIN 3,3 В, GND
       Кітапхана: Library Manager → «VL53L0X» (Pololu)
    Артқы датчик жоқ (GPIO 18, 35, 36 бос)
    SG90 серво (радар) сигнал 17, қорек LM2596 5 В | Зуммер 19 (транзистор не 100 Ом арқылы)
    RGB LED (ортақ катод, 220 Ом) R 15, G 2, B 12
*/
#define USE_WIFI 0          // 1 — Wi-Fi режимін де қосу (үлкен жад бөлімі керек, жоғарыны қара)

#include <Wire.h>
#include <Preferences.h>
#include <VL53L0X.h>
#if USE_WIFI
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <PubSubClient.h>
#endif
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ================== Баптаулар ==================
const char* AP_SSID   = "ROBOT-V15";
const char* AP_PASS   = "12345678";
const char* MQTT_HOST = "broker.hivemq.com";   // сайттағы брокермен бірдей болуы керек
const int   MQTT_PORT = 1883;
const bool  LED_COMMON_ANODE = false;          // ортақ анодты RGB LED болса — true

// ================== Пиндер ==================
const int ENA = 25, IN1 = 26, IN2 = 27, ENB = 32, IN3 = 33, IN4 = 4;
const int ENC_L = 14, ENC_R = 5, SDA_PIN = 21, SCL_PIN = 22;
const int LED_R = 15, LED_G = 2, LED_B = 12;
const int NS = 5;                                   // алгоритмдер көретін 5 «виртуал» датчик
const float SONAR_ANG[NS] = {-90, -45, 0, 45, 90};  // −45, 0, +45 — радар секторларынан құралады
// Физикалық датчиктер: 0 оң бүйір (HC-SR04), 1 сол бүйір (HC-SR04), 2 артқы (жоқ, әрқашан −1), 3 радар (VL53L0X лазер)
const int NP = 4;
const int P_TRIG[NP] = {16, 23, -1, -1};             // тек 0, 1 — ультрадыбыстық
const int P_ECHO[NP] = {34, 13, -1, -1};
const int NUS = 2;                                  // HC-SR04 саны
const int SERVO_PIN = 17, BUZ_PIN = 19;
const int NRB = 9;                                  // радар бағыттары: −60…+60°, қадам 15°
const float RAD_ANG[NRB] = {-60, -45, -30, -15, 0, 15, 30, 45, 60};

// ================== Робот геометриясы ==================
const float ROBOT_R = 0.17;      // қоршаушы радиус, м
const float TRACK_B = 0.17;      // сол/оң жұп арасы, м
const float SONAR_OFF = 0.11;    // датчиктің центрден қашықтығы, м
const float SONAR_MAX = 4.0;

// ================== Сақталатын баптаулар (NVS) ==================
struct Cfg {
  uint8_t swapLR = 0, invL = 0, invR = 0, gyroRev = 0, guard = 1;
  float wheelR = 0.0325; int slots = 20;
  int pwmMin = 38;               // моторлар қозғала бастайтын ең аз PWM, %
  float vReal = 0.45;            // 100 % PWM кезіндегі нақты жылдамдық, м/с
  uint8_t link = 0;              // 0 — Bluetooth (әдепкі), 1 — Wi-Fi
};
struct Par {
  float vmax = 0.20;             // автоматты режимдегі ең үлкен жылдамдық, м/с
  float katt = 1.0, krep = 0.15, d0 = 0.40; uint8_t escape = 0;   // APF
  float tau = 3.0, win = 1.4; int smax = 16; float safety = 0.08; // VFH
  float dw = 0.25, dhit = 0.40;                                  // Bug2
};
struct Cfg2 {                    // жаңа баптаулар бөлек сақталады — ескі cfg өшпесін
  int srvC = 0;                  // серво центрін түзету, °
  uint8_t srvRev = 0;            // серво кері орнатылса — 1
  uint8_t radar = 1;             // 0 — радар тұрақты алға қарайды
  uint8_t buz = 1;               // 0 — зуммер өшік
};
Cfg cfg; Par par; Cfg2 cfg2;
uint8_t parTangent = 1;           // Bug: 1 — TangentBug (жақсартылған), 0 — классикалық Bug2 (NVS-те бөлек кілтпен)
Preferences prefs;
String staSsid = "", staPass = "";
String robotId;

void saveAll() {
  prefs.begin("v15", false);
  prefs.putBytes("cfg", &cfg, sizeof cfg); prefs.putBytes("par", &par, sizeof par); prefs.putBytes("cfg2", &cfg2, sizeof cfg2); prefs.putUChar("tg", parTangent);
  prefs.putString("ss", staSsid); prefs.putString("sp", staPass);
  prefs.end();
}
void loadAll() {
  prefs.begin("v15", true);
  if (prefs.getBytesLength("cfg") == sizeof cfg) prefs.getBytes("cfg", &cfg, sizeof cfg);
  if (prefs.getBytesLength("par") == sizeof par) prefs.getBytes("par", &par, sizeof par);
  if (prefs.getBytesLength("cfg2") == sizeof cfg2) prefs.getBytes("cfg2", &cfg2, sizeof cfg2);
  parTangent = prefs.getUChar("tg", 1);
  staSsid = prefs.getString("ss", ""); staPass = prefs.getString("sp", "");
  prefs.end();
}

// ================== RGB LED ==================
char ledCode = 'o';
void ledSet(char c) {
  ledCode = c;
  bool r = (c == 'r' || c == 'y' || c == 'w' || c == 'm'), g = (c == 'g' || c == 'y' || c == 'w' || c == 'c'), b = (c == 'b' || c == 'w' || c == 'c' || c == 'm');
  digitalWrite(LED_R, r ^ LED_COMMON_ANODE); digitalWrite(LED_G, g ^ LED_COMMON_ANODE); digitalWrite(LED_B, b ^ LED_COMMON_ANODE);
}

// ================== PWM және моторлар ==================
const int PWM_FREQ = 1000, PWM_BITS = 8;
void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_BITS); ledcAttach(ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS); ledcAttachPin(ENB, 1);
#endif
}
void pwmWrite(int pin, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == ENA ? 0 : 1, duty);
#endif
}
volatile int dirL = 0, dirR = 0;
volatile uint8_t encSwap = 0;               // энкодерлерді моторлармен бірге ауыстыру (cfg.swapLR)
int cmdL = 0, cmdR = 0;
void channel(bool chanA, int p) {
  int en = chanA ? ENA : ENB, a = chanA ? IN1 : IN3, b = chanA ? IN2 : IN4;
  p = constrain(p, -100, 100);
  digitalWrite(a, p > 0); digitalWrite(b, p < 0);
  pwmWrite(en, map(abs(p), 0, 100, 0, 255));
}
void drive(int l, int r) {                 // l, r: −100…100 %, логикалық сол/оң
  cmdL = constrain(l, -100, 100); cmdR = constrain(r, -100, 100);
  dirL = (cmdL > 0) - (cmdL < 0); dirR = (cmdR > 0) - (cmdR < 0);
  int pl = cfg.invL ? -cmdL : cmdL, pr = cfg.invR ? -cmdR : cmdR;
  encSwap = cfg.swapLR;
  if (cfg.swapLR) { channel(true, pr); channel(false, pl); } else { channel(true, pl); channel(false, pr); }
}
void stopAll() { drive(0, 0); }
int speedToPct(float v) {                  // м/с → PWM %, өлі аймақты өтеу
  if (fabs(v) < 0.01) return 0;
  float u = min(1.0f, (float)(fabs(v) / cfg.vReal));
  int p = cfg.pwmMin + (int)((100 - cfg.pwmMin) * u);
  return v > 0 ? p : -p;
}
void driveVW(float v, float w) {           // (4)–(5): v, ω → сол/оң жылдамдықтар
  drive(speedToPct(v - w * TRACK_B / 2), speedToPct(v + w * TRACK_B / 2));
}

// ================== Энкодерлер ==================
volatile long ticksL = 0, ticksR = 0;
volatile uint32_t lastL = 0, lastR = 0;
const uint32_t DEBOUNCE_US = 1500;
// swapLR = 1 болса, моторлармен бірге энкодерлер де ауысады: 14-пин физикалық оң жақты, 5-пин сол жақты санайды
void IRAM_ATTR encTick(bool pinL) {
  bool left = pinL != (bool)encSwap;
  if (left) ticksL += (dirL >= 0 ? 1 : -1); else ticksR += (dirR >= 0 ? 1 : -1);
}
void IRAM_ATTR isrL() { uint32_t t = micros(); if (t - lastL > DEBOUNCE_US) { lastL = t; encTick(true); } }
void IRAM_ATTR isrR() { uint32_t t = micros(); if (t - lastR > DEBOUNCE_US) { lastR = t; encTick(false); } }
void readTicks(long &l, long &r) { noInterrupts(); l = ticksL; r = ticksR; interrupts(); }
float mPerTick() { return 2.0 * PI * cfg.wheelR / cfg.slots; }

// ================== MPU-6050 ==================
uint8_t MPU = 0x68;                         // AD0 бос/GND — 0x68, AD0 = 3,3 В — 0x69 (екеуін де тексереміз)
bool imuOk = false;
float gzBias = 0, yawDeg = 0, ax = 0, ay = 0, az = 0, gz = 0, tempC = 0;
uint32_t lastImuUs = 0;
void mpuWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
bool mpuInit() {
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Serial.print("I2C құрылғылары:");
  int nI2c = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); nI2c++; } }
  Serial.println(nI2c ? "   (0x68/0x69 — MPU-6050, 0x29 — VL53L0X)" : " ЖОҚ — SDA 21 / SCL 22 сымдарын тексер");
  bool found = false;
  for (uint8_t a : {0x68, 0x69}) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { MPU = a; found = true; break; } }
  if (!found) return false;
  mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x00); mpuWrite(0x1C, 0x00);
  delay(100); return true;
}
void mpuRead() {
  Wire.beginTransmission(MPU); Wire.write(0x3B); Wire.endTransmission(false);
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int hi = Wire.read(); int lo = Wire.read(); v[i] = (int16_t)((hi << 8) | lo); }
  ax = v[0] / 16384.0; ay = v[1] / 16384.0; az = v[2] / 16384.0; tempC = v[3] / 340.0 + 36.53;
  gz = (v[6] / 131.0 - gzBias) * (cfg.gyroRev ? -1 : 1);
}
void calibrateGyro() {
  if (!imuOk) return;
  stopAll(); delay(300);
  double s = 0; int n = 0; gzBias = 0; uint8_t rev = cfg.gyroRev; cfg.gyroRev = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) { mpuRead(); s += gz; n++; delay(5); }
  cfg.gyroRev = rev; gzBias = s / n; lastImuUs = micros();
}
void updateImu() {
  if (!imuOk) return;
  uint32_t t = micros(); float dt = (t - lastImuUs) * 1e-6; lastImuUs = t;
  mpuRead(); if (fabs(gz) < 0.3) gz = 0;
  yawDeg += gz * dt;
}

// ================== Одометрия (Dead Reckoning) ==================
float px = 0, py = 0, vL = 0, vR = 0, vLin = 0, wAng = 0;
long odoL = 0, odoR = 0, spdL = 0, spdR = 0; uint32_t lastSpd = 0;
float theta() { return yawDeg * DEG_TO_RAD; }
void updateOdometry() {
  long l, r; readTicks(l, r);
  float d = ((l - odoL) + (r - odoR)) * 0.5 * mPerTick();
  odoL = l; odoR = r;
  px += d * cos(theta()); py += d * sin(theta());     // (1)–(3)
  if (millis() - lastSpd >= 200) {
    float dt = (millis() - lastSpd) / 1000.0; lastSpd = millis();
    vL = (l - spdL) * mPerTick() / dt; vR = (r - spdR) * mPerTick() / dt; spdL = l; spdR = r;
    vLin = (vL + vR) / 2; wAng = gz * DEG_TO_RAD;
  }
}

// ================== HIMM сенімділік торы (8 × 8 м, ұяшық 0,1 м, старт центрде) ==================
const int GN = 80; const float GS = 0.1, GO = 4.0;
uint8_t grid[GN * GN];
uint8_t seenB[GN * GN / 8];                                               // датчик көрген ұяшықтар (бит)
inline void markSeen(int k) { seenB[k >> 3] |= (1 << (k & 7)); }
inline bool isSeen(int k) { return seenB[k >> 3] & (1 << (k & 7)); }
int seenCount = 0;
int cellIdx(float x, float y) { int cx = (int)floor((x + GO) / GS), cy = (int)floor((y + GO) / GS); return (cx < 0 || cy < 0 || cx >= GN || cy >= GN) ? -1 : cy * GN + cx; }
void himmUpdate(float angDeg, float d, bool hit, float maxR = 2.5f) {   // d < 0: шағылу жоқ; hit = false: сенімсіз өлшеу — тек бос жолды тазалау
  float a = theta() + angDeg * DEG_TO_RAD, sx = px + SONAR_OFF * cos(a), sy = py + SONAR_OFF * sin(a);
  float dd = d < 0 ? SONAR_MAX : (hit ? d : max(0.0f, d - 0.15f)), lim = min(dd, maxR);
  for (float t = 0.05; t < lim - 0.06; t += GS * 0.9) { int k = cellIdx(sx + t * cos(a), sy + t * sin(a)); if (k >= 0) { if (!isSeen(k)) { markSeen(k); seenCount++; } if (grid[k] > 0) grid[k]--; } }
  if (hit && d > 0 && d < 2.5) { int k = cellIdx(sx + d * cos(a), sy + d * sin(a)); if (k >= 0) { if (!isSeen(k)) { markSeen(k); seenCount++; } grid[k] = min(15, grid[k] + 3); } }
}

// ================== 2 × HC-SR04 (бүйір) + VL53L0X лазер SG90 радарда ==================
// HC-SR04: кезек оң → сол (әрқайсысы өз TRIG-і). Лазер өз бетімен үздіксіз өлшейді, оны бөлек tofStep() оқиды.
const uint32_t SONAR_TIMEOUT_US = 25000, SONAR_GAP_MS = 10;
const uint32_t TOF_BUDGET_MS = 33;                     // VL53L0X бір өлшеу уақыты
const uint32_t SERVO_SETTLE_MS = 30;                   // SG90 15°-қа бұрылу уақыты
const float TOF_MAX = 1.8;                             // лазердің сенімді қашықтығы, м (ұзақ режим)
volatile uint32_t eRise[NP], eFall[NP]; volatile bool eDone[NP];
float sonarD[NS]; uint32_t sonarT[NS];                 // виртуал датчиктер (алгоритмдер үшін)
float physD[NP]; uint32_t physT[NP];                   // физикалық өлшеулер
float radD[NRB]; uint32_t radMs[NRB];                  // радар секторлары
float radPx[NRB], radPy[NRB]; bool radOk[NRB];          // радар нүктелері әлемдік координатта
const uint32_t RAD_STALE = 1500;                       // осыдан ескі радар нүктесі есепке алынбайды, мс
inline float wrapRad(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }
int radIdx = 4, radDir = 1; uint32_t servoMovedMs = 0;
int radHold = -999;                                    // тексеру: радарды бір бұрышта ұстау (−999 — сканер)
float rearD = -1;                                      // артқы датчик жоқ
uint32_t sonarTrigUs = 0, sonarNextMs = 0; bool sonarWaiting = false; int slot = 0;
VL53L0X tof; bool tofOk = false; uint32_t tofPollMs = 0;
void IRAM_ATTR echoIsr(void* arg) {
  int k = (int)(intptr_t)arg; uint32_t t = micros();
  if (digitalRead(P_ECHO[k])) eRise[k] = t; else if (eRise[k] && !eDone[k]) { eFall[k] = t; eDone[k] = true; }
}
// ---- SG90 серво: 50 Гц, 0,5–2,5 мс ----
void servoInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, 50, 16);
#else
  ledcSetup(3, 50, 16); ledcAttachPin(SERVO_PIN, 3);
#endif
}
void servoDeg(float a) {                               // a: робот жүйесінде, + солға
  float d = 90 + (cfg2.srvRev ? -a : a) + cfg2.srvC; d = constrain(d, 0, 180);
  uint32_t duty = (uint32_t)((500 + d / 180.0 * 2000) / 20000.0 * 65535);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(3, duty);
#endif
  servoMovedMs = millis();
}
float radarAng() { return radHold != -999 ? radHold : cfg2.radar ? RAD_ANG[radIdx] : 0; }
void radarHold(int a) {                                // a = −999 — сканерге қайту
  radHold = a == -999 ? -999 : constrain(a, -90, 90);
  if (radHold != -999) { int bi = 0; for (int b = 1; b < NRB; b++) if (fabs(RAD_ANG[b] - radHold) < fabs(RAD_ANG[bi] - radHold)) bi = b; radIdx = bi; servoDeg(radHold); }
  else servoDeg(cfg2.radar ? RAD_ANG[radIdx] : 0);
}
void sonarInit() {
  for (int k = 0; k < NP; k++) { physD[k] = -1; physT[k] = 0; }
  for (int k = 0; k < NUS; k++) {
    pinMode(P_TRIG[k], OUTPUT); digitalWrite(P_TRIG[k], LOW); pinMode(P_ECHO[k], INPUT);
    attachInterruptArg(digitalPinToInterrupt(P_ECHO[k]), echoIsr, (void*)(intptr_t)k, CHANGE);
  }
  for (int i = 0; i < NS; i++) { sonarD[i] = -1; sonarT[i] = 0; }
  for (int b = 0; b < NRB; b++) { radD[b] = -1; radMs[b] = 0; radOk[b] = false; }
  servoInit(); radIdx = 4; servoDeg(0);
}
// Лазерді қосу: I2C шинасы mpuInit()-те ашылады, сондықтан одан кейін шақырылады
bool tofInit() {
  tof.setBus(&Wire); tof.setTimeout(500);              // init ішіндегі калибрлеу 60 мс-тан ұзақ, сондықтан 500 мс
  bool ok = false;
  for (int k = 0; k < 3 && !ok; k++) { ok = tof.init(); if (!ok) { Serial.printf("VL53L0X: %d-әрекет сәтсіз, қайталаймын\n", k + 1); delay(100); } }
  if (!ok) return false;
  tof.setSignalRateLimit(0.1);                         // ұзақ режим: ~2 м-ге дейін
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  tof.setMeasurementTimingBudget(TOF_BUDGET_MS * 1000);
  tof.startContinuous(0);                              // үздіксіз өлшеу, нәтижені блоктамай оқимыз
  return true;
}
void sonarFire(int k) {
  eRise[k] = 0; eFall[k] = 0; eDone[k] = false;
  digitalWrite(P_TRIG[k], LOW); delayMicroseconds(2); digitalWrite(P_TRIG[k], HIGH); delayMicroseconds(10); digitalWrite(P_TRIG[k], LOW);
  sonarTrigUs = micros(); sonarWaiting = true;
}
// Радар нүктелері роботтың ағымдағы орнына қайта есептеледі: робот бұрылса немесе жылжыса,
// ескі өлшеу оның жаңа бағытына «көшеді», сондықтан бағыт қатесі болмайды.
float zoneMin(float a0, float a1, uint32_t& te) {
  float m = -1, th = theta(); te = 0;
  for (int b = 0; b < NRB; b++) {
    if (!radOk[b] || millis() - radMs[b] > RAD_STALE) continue;
    float dx = radPx[b] - px, dy = radPy[b] - py, rel = wrapRad(atan2(dy, dx) - th) * RAD_TO_DEG;
    if (rel >= a0 - 7.5 && rel <= a1 + 7.5) { float d = max(0.02f, (float)hypot(dx, dy) - SONAR_OFF); if (m < 0 || d < m) m = d; }
  }
  if (m > 0) te = (uint32_t)(m * 2 / 343.0e-6);        // сайттағы «мкс» бағаны үшін баламалы уақыт
  return m;
}
void updateVirtual() {
  sonarD[0] = physD[0]; sonarT[0] = physT[0];
  sonarD[4] = physD[1]; sonarT[4] = physT[1];
  if (cfg2.radar) {
    sonarD[1] = zoneMin(-60, -30, sonarT[1]);
    sonarD[2] = zoneMin(-15, 15, sonarT[2]);
    sonarD[3] = zoneMin(30, 60, sonarT[3]);
  } else { sonarD[1] = sonarD[3] = -1; sonarT[1] = sonarT[3] = 0; sonarD[2] = physD[3]; sonarT[2] = physT[3]; }
  rearD = -1;
}
static float prevP[NP] = {-1, -1, -1, -1};
// ---- HC-SR04: оң → сол ----
void sonarStep() {
  int k = slot;
  if (sonarWaiting) {
    if (eDone[k] || micros() - sonarTrigUs > SONAR_TIMEOUT_US + 2000) {
      bool calm = fabs(gz) < 60;                       // тез бұрылғанда картаға жазбау
      uint32_t te = eDone[k] ? eFall[k] - eRise[k] : 0;
      float d = (eDone[k] && te > 100 && te < SONAR_TIMEOUT_US) ? te * 343.0e-6 / 2.0 : -1;
      physD[k] = d; physT[k] = d > 0 ? te : 0;
      float a = k == 0 ? -90 : 90;
      bool ok = d > 0 && prevP[k] > 0 && fabs(d - prevP[k]) < 0.10;
      if (calm) himmUpdate(a, d, ok);
      prevP[k] = d;
      updateVirtual();
      sonarWaiting = false; sonarNextMs = millis() + SONAR_GAP_MS; slot = (slot + 1) % NUS;
    }
  } else if ((int32_t)(millis() - sonarNextMs) >= 0) sonarFire(k);
}
// ---- VL53L0X радар: серво бұрылып болғаннан кейін басталған өлшеуді ғана қабылдаймыз ----
void tofStep() {
  if (!tofOk || millis() - tofPollMs < 4) return;
  tofPollMs = millis();
  if ((tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;   // жаңа нәтиже әлі жоқ
  uint16_t mm = tof.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  uint32_t now = millis();
  bool scan = cfg2.radar && radHold == -999;
  if (scan && now - servoMovedMs < SERVO_SETTLE_MS + TOF_BUDGET_MS) return;    // өлшеу серво қозғалып тұрғанда басталды
  float d = (mm > 20 && mm < 8000 && mm / 1000.0f <= TOF_MAX) ? mm / 1000.0f : -1;   // 8190/8191 — шағылу жоқ
  physD[3] = d; physT[3] = d > 0 ? (uint32_t)(d * 2 / 343.0e-6) : 0;
  float a = radarAng();
  bool calm = fabs(gz) < 60;
  if (cfg2.radar) {
    radD[radIdx] = d; radMs[radIdx] = now;
    float aw = theta() + a * DEG_TO_RAD;
    radOk[radIdx] = d > 0;
    if (radOk[radIdx]) { radPx[radIdx] = px + (SONAR_OFF + d) * cos(aw); radPy[radIdx] = py + (SONAR_OFF + d) * sin(aw); }
  }
  if (calm) himmUpdate(a, d, d > 0, TOF_MAX);         // лазер дәл: бір өлшеу жеткілікті
  if (scan) {                                          // келесі радар бағытына бұру
    radIdx += radDir; if (radIdx >= NRB - 1 || radIdx <= 0) radDir = -radDir;
    servoDeg(RAD_ANG[radIdx]);
  }
  updateVirtual();
}
void radarSet(bool on) { cfg2.radar = on; if (!on) { radIdx = 4; servoDeg(0); } }

// ================== Зуммер: кедергіге жақындаған сайын жиі шиқылдайды ==================
void buzInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(BUZ_PIN, 2700, 8);
#else
  ledcSetup(2, 2700, 8); ledcAttachPin(BUZ_PIN, 2);
#endif
}
bool buzOnNow = false;
void buzOut(bool on) {
  if (on == buzOnNow) return; buzOnNow = on;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(BUZ_PIN, on ? 128 : 0);
#else
  ledcWrite(2, on ? 128 : 0);
#endif
}
uint32_t buzBeepUntil = 0, buzNextMs = 0; int buzQueue = 0;
void beep(int n) { buzQueue = n; buzNextMs = 0; }       // оқиғаға қысқа дыбыс (n рет)
float rd(int i) { return sonarD[i] < 0 ? SONAR_MAX : sonarD[i]; }
float frontMin() { return min(rd(2), min(rd(1), rd(3)) * 0.8f); }

// ================== Оқиғалар ==================
uint16_t evN = 0; String evK = ""; float evA = 0, evB = 0;
void event(const char* k, float a = 0, float b = 0) {
  evN++; evK = k; evA = a; evB = b; Serial.printf("[оқиға] %s %.2f %.2f\n", k, a, b);
  if (!strcmp(k, "done") || !strcmp(k, "map_done")) beep(2);
  else if (!strcmp(k, "stuck") || !strcmp(k, "nopath") || !strcmp(k, "timeout")) beep(3);
}

// ================== Режимдер ==================
enum Mode { MANUAL, AUTO, DIST, TURN, EXPLORE, PROBE };
char probeK = 0; uint32_t probeT0 = 0; long probeL0, probeR0; float probeY0;
uint32_t exploreEnd = 0;
Mode mode = MANUAL;
enum Algo { APF, VFH, BUG };
enum Sit { S_FREE, S_SMALL, S_WALL, S_GAP, S_GAPX, S_TRAP, S_MOVE };      // робот анықтаған жағдай (situation())
const char* SIT_NAME[] = {"free", "small", "wall", "gap", "gapX", "trap", "move"};
Sit sit = S_FREE; float sitGap = -1, sitD0 = -1, sitSafety = -1;
Algo algo = APF;
int speedPct = 50;
uint32_t lastCmdMs = 0, guardMs = 0;
const uint32_t LINK_TIMEOUT = 450;
// тест нәтижесі: [түрі, a, b, c]  1 — 1 м (сол м, оң м, ауытқу °), 2 — бұрылыс (бұрыш, мақсат, қате)
float tst[4] = {0, 0, 0, 0}; uint16_t tstN = 0;
long dL0, dR0; float yaw0, tgt; uint32_t modeT0;

// ---- маршрут нүктелері ----
const int MAXWP = 20;
float wpx[MAXWP], wpy[MAXWP]; int nwp = 0, iwp = 0;
uint32_t autoT0 = 0;

// ---- алгоритм күйлері ----
float Ffx = 0, Ffy = 0; bool Fhas = false; int turnSign = 0; bool lmFlag = false;
struct { bool on = false; int sign = 1; float dTrap = 0; uint32_t t0 = 0; } esc;
float FaX, FaY, FrX, FrY, Fx, Fy;                   // телеметрияға
int prevK = -1, ksOut = -1, ktOut = -1;              // VFH
struct { bool follow = false; float m0x, m0y, hx, hy, dHit, travelled; int hits, leaves, retries; float lostT; float sPrev; bool hasPrev; float hMin = 1e9, dFol = 1e9; uint32_t hT = 0; } bug;
float hist[72];
const int POSEN = 80; float poseX[POSEN], poseY[POSEN]; int poseI = 0, poseCnt = 0; uint32_t poseMs = 0;   // 4 с, 50 мс сайын
const int STKN = 30; float stkX[STKN], stkY[STKN]; int stkI = 0, stkCnt = 0; uint32_t stkMs = 0;      // 15 с, 0,5 с сайын

float wrapA(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }

extern bool egOk;
void resetSegment() {
  Fhas = false; turnSign = 0; lmFlag = false; esc.on = false; prevK = -1;
  bug.follow = false; bug.m0x = px; bug.m0y = py; bug.travelled = 0; bug.lostT = 0; bug.retries = 0; bug.hMin = 1e9; bug.dFol = 1e9; bug.hT = millis();
  poseCnt = 0; stkCnt = 0;
}
void startAuto() {
  if (nwp == 0) return;
  iwp = 0; mode = AUTO; autoT0 = millis(); bug.hits = bug.leaves = 0; resetSegment();
  event("start", nwp, algo);                                                // b: таңдалған әдіс (0 APF, 1 VFH, 2 Bug)
}
void stopAuto(const char* why) { if (mode == EXPLORE) { egOk = false; return; } stopAll(); mode = MANUAL; event(why, iwp); }

// ---------- APF ----------
void ctrlAPF(float gx, float gy, float &v, float &w) {
  float th = theta(), dx = gx - px, dy = gy - py, dg = hypot(dx, dy), sat = min(dg, 1.5f);
  FaX = par.katt * sat * dx / max(dg, 1e-3f); FaY = par.katt * sat * dy / max(dg, 1e-3f);
  FrX = FrY = 0;
  // Ge & Cui (2000) түзетуі (GNRON): тебілу ρ̂_g^n көбейткішімен әлсірейді, екінші құраушы мақсатқа тартады; ρ̂_g = min(d_g / 1 м, 1), n = 2
  const float RG = 1.0, NG = 2; float rg = min(dg / RG, 1.0f), fg = powf(rg, NG), fg2 = dg < RG ? NG / 2 * powf(rg, NG - 1) / RG : 0;
  float gux = dx / max(dg, 1e-3f), guy = dy / max(dg, 1e-3f);
  float D0 = sitD0 > 0 ? sitD0 : par.d0;                         // тар өткелде әсер радиусы кішірейеді
  float rad = D0 + ROBOT_R;
  int c0 = (int)floor((px - rad + GO) / GS), c1 = (int)floor((px + rad + GO) / GS), r0 = (int)floor((py - rad + GO) / GS), r1 = (int)floor((py + rad + GO) / GS);
  for (int cy = max(0, r0); cy <= min(GN - 1, r1); cy++) for (int cx = max(0, c0); cx <= min(GN - 1, c1); cx++) {
    int c = grid[cy * GN + cx]; if (c < 3) continue;
    float ox = (cx + 0.5) * GS - GO, oy = (cy + 0.5) * GS - GO, dc = hypot(px - ox, py - oy);
    float d = max(dc - ROBOT_R, 0.04f); if (d >= D0 || dc < 1e-3) continue;
    float q = par.krep * (c / 15.0) * GS, mag = q * (1 / d - 1 / D0) / (d * d) * fg, mag2 = q * (1 / d - 1 / D0) * (1 / d - 1 / D0) * fg2;   // Хатиб + Ge & Cui
    FrX += mag * (px - ox) / dc + mag2 * gux; FrY += mag * (py - oy) / dc + mag2 * guy;
  }
  float fx = FaX + FrX, fy = FaY + FrY;
  if (Fhas) { fx = 0.7 * Ffx + 0.3 * fx; fy = 0.7 * Ffy + 0.3 * fy; }
  Ffx = fx; Ffy = fy; Fhas = true;
  // жергілікті минимум: 4 с ішінде 0,3 м-ден аз жылжу
  bool trapped = false;
  if (poseCnt >= POSEN) { int o = poseI % POSEN; trapped = hypot(px - poseX[o], py - poseY[o]) < 0.3 && dg > 0.3; }
  if (trapped && !lmFlag) { lmFlag = true; event("lm"); }
  if (!trapped) lmFlag = false;
  float frm = hypot(FrX, FrY);
  if ((par.escape || sit == S_TRAP) && trapped && !esc.on) {   // U-тұзақ анықталса — қашу режимі әрқашан
    esc.on = true; esc.dTrap = dg; esc.t0 = millis(); esc.sign = (FrX * dy - FrY * dx) >= 0 ? 1 : -1; event("esc"); }
  if (esc.on) {
    float nx = frm > 1e-3 ? FrX / frm : -dx / dg, ny = frm > 1e-3 ? FrY / frm : -dy / dg, k = constrain((frm - 0.5) * 1.5, -0.7, 0.7);
    fx = esc.sign * -ny + nx * k; fy = esc.sign * nx + ny * k;
    bool freeDir = (FaX * nx + FaY * ny) > -0.1 * hypot(FaX, FaY);
    if ((dg < esc.dTrap - 0.5 && freeDir) || millis() - esc.t0 > 40000) { esc.on = false; Fhas = false; event("esc_end"); }
  }
  Fx = fx; Fy = fy;
  float psi = atan2(fy, fx), e = wrapA(psi - th), Fm = hypot(fx, fy), front = min(rd(2), min(rd(1), rd(3)));
  v = par.vmax * max(0.0f, cosf(e)) * constrain(Fm / 0.8, 0.2, 1.0) * constrain((front - 0.1) / 0.5, 0.0, 1.0);
  if (fabs(e) > 1.2) v = 0;
  if (fabs(e) > 2.3) { if (!turnSign) turnSign = e >= 0 ? 1 : -1; w = 1.6 * turnSign; } else { turnSign = 0; w = 3.0 * e; }
}

// ---------- VFH ----------
void ctrlVFH(float gx, float gy, float &v, float &w) {
  const int n = 72; const float al = 2 * PI / n;
  float th = theta(), dgoal = hypot(gx - px, gy - py), ws = par.win;
  float h[n]; for (int k = 0; k < n; k++) h[k] = 0;
  int c0 = (int)floor((px - ws + GO) / GS), c1 = (int)floor((px + ws + GO) / GS), r0 = (int)floor((py - ws + GO) / GS), r1 = (int)floor((py + ws + GO) / GS);
  for (int cy = max(0, r0); cy <= min(GN - 1, r1); cy++) for (int cx = max(0, c0); cx <= min(GN - 1, c1); cx++) {
    int c = grid[cy * GN + cx]; if (!c) continue;
    float x = (cx + 0.5) * GS - GO - px, y = (cy + 0.5) * GS - GO - py, d = hypot(x, y);
    if (d > ws || d < 0.05 || d > dgoal + 0.25) continue;
    float m = (c / 15.0) * (c / 15.0) * (1 - d / ws);                 // m = c²(a − b·d)
    float beta = atan2(y, x), gam = asin(min(1.0f, (ROBOT_R + (sitSafety > 0 ? sitSafety : par.safety)) / d));   // VFH+ кеңейту
    int k0 = (int)floor((beta - gam) / al), k1 = (int)floor((beta + gam) / al);
    for (int k = k0; k <= k1; k++) h[((k % n) + n) % n] += m;
  }
  const int l = 2;
  for (int k = 0; k < n; k++) { float s = 0; for (int i = -l; i <= l; i++) s += (l + 1 - abs(i)) * h[(k + i + n) % n]; hist[k] = s / (2 * l + 1); }
  auto sec = [&](float a) { int k = (int)lround(a / al); return ((k % n) + n) % n; };
  int kt = sec(atan2(gy - py, gx - px)), kh = sec(th);
  // VFH+ (Ulrich, Borenstein 1998): екі шекті бинарлық гистограмма (τ_low = 0,6·τ, τ_high = τ) және маскаланған гистограмма
  static bool binPrev[n]; static bool binHas = false;
  bool fr[n]; float tl = 0.6 * par.tau;
  for (int k = 0; k < n; k++) { fr[k] = hist[k] > par.tau ? false : hist[k] < tl ? true : (binHas ? binPrev[k] : hist[k] < par.tau); binPrev[k] = fr[k]; }
  binHas = true;
  float rr = fabs(vLin) / 2.6, Rs = ROBOT_R + par.safety, ct = cos(th), stt = sin(th), eR = -PI, eL = PI;
  float xr = rr * stt, yr = -rr * ct, xl = -rr * stt, yl = rr * ct;
  for (int cy = max(0, r0); cy <= min(GN - 1, r1); cy++) for (int cx = max(0, c0); cx <= min(GN - 1, c1); cx++) {
    if (grid[cy * GN + cx] < 3) continue;
    float x = (cx + 0.5) * GS - GO - px, y = (cy + 0.5) * GS - GO - py; if (hypot(x, y) > ws) continue;
    float e = wrapA(atan2(y, x) - th);
    if (e < 0 && e > eR && hypot(xr - x, yr - y) < rr + Rs) eR = e;   // оң бұрылу шеңбері жабық
    if (e > 0 && e < eL && hypot(xl - x, yl - y) < rr + Rs) eL = e;   // сол бұрылу шеңбері жабық
  }
  int nfree = 0; for (int k = 0; k < n; k++) { float e = wrapA(k * al - th); fr[k] = fr[k] && e >= eR && e <= eL; nfree += fr[k]; }
  int cand[60]; int nc = 0;
  if (nfree == n) cand[nc++] = kt;
  else if (nfree > 0) {
    int st = 0; while (fr[st]) st++;
    for (int i = 1; i <= n && nc < 57; i++) {
      int k = (st + i) % n;
      if (fr[k] && !fr[(k - 1 + n) % n]) {
        int len = 0; while (fr[(k + len) % n] && len < n) len++;
        int kl = k, kr = (k + len - 1) % n;
        if (len >= par.smax) {
          cand[nc++] = (kl + par.smax / 2) % n; cand[nc++] = (kr - par.smax / 2 + n) % n;
          int off = (kt - kl + n) % n; if (off >= par.smax / 2 && off <= len - 1 - par.smax / 2) cand[nc++] = kt;
        } else cand[nc++] = (kl + len / 2) % n;
      }
    }
  }
  auto dk = [&](int a, int b) { int d = abs(a - b) % n; return min(d, n - d); };
  int best = -1; float bc = 1e9;
  for (int i = 0; i < nc; i++) { float c = 5 * dk(cand[i], kt) + 2 * dk(cand[i], kh) + 2 * (prevK < 0 ? 0 : dk(cand[i], prevK)); if (c < bc) { bc = c; best = cand[i]; } }
  ktOut = kt * 5; ksOut = best < 0 ? -1 : best * 5;
  if (best < 0) { prevK = -1; v = 0; w = 1.6; return; }                 // бос сектор жоқ: орнында бұрылу
  prevK = best;
  float e = wrapA(best * al - th), hc = min(hist[kh], par.tau * 2);
  v = par.vmax * (1 - hc / (par.tau * 2.2)) * max(0.0f, cosf(e));
  if (fabs(e) > 1.0) v = 0;
  float front = min(rd(2), min(rd(1), rd(3)));
  v *= constrain((front - 0.08) / 0.4, 0.0, 1.0);
  w = 3.0 * e;
}

// ---------- Bug2 ----------
const char* bugSt = "GOAL";
bool bypass(float gx, float gy, float &sx, float &sy, bool heur = false, float *hOut = nullptr);   // төменде анықталған
extern int bypId; extern float subX, subY; extern bool subOk;
// Робот құрған картада a бағыты бойынша L қашықтыққа дейін кедергі жоқ па (ені ±0,15 м)
bool gridClear(float a, float L) {
  float ca = cos(a), sa = sin(a);
  for (float t = ROBOT_R; t <= L; t += GS * 0.5) for (int j = -1; j <= 1; j++) {
    float o = j * 0.15, x = px + t * ca - o * sa, y = py + t * sa + o * ca; int k = cellIdx(x, y);
    if (k < 0 || grid[k] >= 3) return false;
  }
  return true;
}
void ctrlBug(float gx, float gy, float &v, float &w) {
  float th = theta(), dg = hypot(gx - px, gy - py), ag = atan2(gy - py, gx - px);
  float R0 = rd(0), R1 = rd(1), R2 = rd(2), R3 = rd(3);
  float ahead = min(R2, min(R1, R3) * 1.45f);
  // ---------- TangentBug (жақсартылған): радар көрген кедергі шетіне қысқа жол, тұзақта шекара бойымен ----------
  if (parTangent && !bug.follow) {
    float ox, oy, h = 0; bool blk = bypass(gx, gy, ox, oy, true, &h);
    subOk = blk; subX = ox; subY = oy;
    if (!blk) bug.hMin = 1e9;
    else if (h < bug.hMin - 0.03) { bug.hMin = h; bug.hT = millis(); }
    else if (millis() - bug.hT > 1500) {                                     // эвристика азаймай қалды — шекара бойымен жүру
      bug.follow = true; bug.hx = px; bug.hy = py; bug.dHit = dg; bug.dFol = min(bug.dFol, dg); bug.travelled = 0; bug.hits++; bug.lostT = 0; bug.hasPrev = false; subOk = false;
      event("hit", bug.hits);
    }
    if (!bug.follow) {
      float tx = blk ? ox : gx, ty = blk ? oy : gy, e = wrapA(atan2(ty - py, tx - px) - th), front = min(R2, min(R1, R3) * 1.1f);
      v = par.vmax * max(0.0f, cosf(e)) * constrain((front - 0.1) / 0.5, 0.15, 1.0); if (fabs(e) > 1.0) v = 0;
      w = 3.0 * e; bugSt = blk ? "TANGENT" : "GOAL"; return;
    }
  }
  if (!parTangent) subOk = false;
  if (!bug.follow) {
    float e = wrapA(ag - th);
    if (ahead < par.dhit && fabs(e) < 0.6) {
      bug.follow = true; bug.hx = px; bug.hy = py; bug.dHit = dg; bug.travelled = 0; bug.hits++; bug.lostT = 0; bug.hasPrev = false;
      event("hit", bug.hits);
    } else {
      float front = min(R2, min(R1, R3) * 1.1f);
      v = par.vmax * max(0.0f, cosf(e)) * constrain((front - 0.1) / 0.5, 0.15, 1.0); if (fabs(e) > 1.0) v = 0;
      w = 3.0 * e; bugSt = "GOAL"; return;
    }
  }
  float mx = gx - bug.m0x, my = gy - bug.m0y, ml = max((float)hypot(mx, my), 1e-3f);
  float sLine = ((px - bug.m0x) * my - (py - bug.m0y) * mx) / ml, dLine = fabs(sLine);
  bool crossed = bug.hasPrev && ((sLine > 0) != (bug.sPrev > 0));            // m-сызықты кесіп өтті
  bug.sPrev = sLine; bug.hasPrev = true;
  bug.travelled += fabs(vLin) * 0.05;
  if (parTangent) {                                                          // TangentBug шығу шарты: d_reach = d_g − L_бос < d_followed
    bug.dFol = min(bug.dFol, dg);
    float Lf = 0; for (float L = 0.3; L <= min(dg, 1.5f) + 1e-4; L += 0.1) { if (gridClear(ag, L)) Lf = L; else break; }
    if (bug.travelled > 0.3 && Lf >= min(dg, 0.6f) && dg - Lf < bug.dFol - 0.1) {
      bug.follow = false; bug.hMin = 1e9; bug.leaves++; event("leave", bug.leaves);
      v = 0; w = 3 * wrapA(ag - th); bugSt = "LEAVE"; return;
    }
  } else if (bug.travelled > 0.4 && (dLine < 0.12 || crossed) && dg < bug.dHit - 0.15) {
    if (gridClear(ag, min(dg, par.dhit + 0.4f))) {                            // робот құрған карта бойынша мақсат бағыты бос
      bug.follow = false; bug.leaves++; event("leave", bug.leaves);
      v = 0; w = 3 * wrapA(ag - th); bugSt = "LEAVE"; return;
    }
  }
  if (bug.travelled > 1.5 && hypot(px - bug.hx, py - bug.hy) < 0.3) {
    if (bug.retries >= 1) { stopAuto("nopath"); v = w = 0; return; }
    bug.retries++; bug.follow = false; bug.m0x = px; bug.m0y = py; event("retH"); v = w = 0; return;
  }
  float right = min(R0, R1 * 0.7071f);
  bool corner = R2 < par.dw + 0.15 || R3 < par.dw * 0.85 || R1 < par.dw * 0.75;
  if (!(right > par.dw * 1.7)) bug.lostT = 0;
  if (corner) { v = 0; w = 1.7; bugSt = "CORNER"; }
  else if (right > par.dw * 1.7) {
    v = par.vmax * 0.45; w = -1.25; bugSt = "LOST"; bug.lostT += 0.05;
    if (bug.lostT > 3.5) { bug.follow = false; bug.m0x = px; bug.m0y = py; bug.lostT = 0; event("lost"); }
  } else { float e = par.dw - right; w = constrain(4.5 * e, -1.5, 1.5); v = par.vmax * constrain((R2 - par.dw) / 0.6, 0.35, 0.85); bugSt = "FOLLOW"; }
}

// ---------- Соқтығысудан қорғау қабаты: картаға емес, тікелей датчик нүктелеріне сүйенеді ----------
// Роботтың алдындағы «дәлізге» (ені 2 × 0,18 м) түскен нүктелер ғана кедергі деп саналады,
// сондықтан бүйірдегі бұрыштар бекер тоқтатпайды. Симуляциядағы safety() функциясымен бірдей.
int avoidSide = 0; uint32_t avoidUntil = 0, backUntil = 0;
float safeGap = 9;
template <typename F> void forLocalPts(F use) {           // датчик нүктелері робот жүйесінде: x — алға, y — солға
  float th = theta(), c = cos(th), sn = sin(th);
  for (int b = 0; b < NRB; b++) {
    if (!radOk[b] || millis() - radMs[b] > RAD_STALE) continue;
    float dx = radPx[b] - px, dy = radPy[b] - py; use(dx * c + dy * sn, -dx * sn + dy * c);
  }
  auto own = [&](float relDeg, float d) { if (d > 0 && d < 3.9) { float o = SONAR_OFF + d, a = relDeg * DEG_TO_RAD; use(o * cos(a), o * sin(a)); } };
  own(-90, physD[0]); own(90, physD[1]); own(180, physD[2]); if (!cfg2.radar) own(0, physD[3]);
}
float corridorGap() {                                    // алдыңғы дәліздегі ең жақын нүктеге дейінгі бос жол, м
  float g = 9; forLocalPts([&](float x, float y) { if (x > 0 && fabs(y) < 0.18) g = min(g, x - 0.13f); }); return g;
}
void safetyLayer(float &v, float &w) {
  const float HW = 0.18, FR = 0.13;
  float gap = 9, gapB = 9, lOpen = 9, rOpen = 9, sideL = 9, sideR = 9;
  forLocalPts([&](float x, float y) {
    if (x > 0 && fabs(y) < HW) gap = min(gap, x - FR);
    if (x < 0 && fabs(y) < HW) gapB = min(gapB, -x - FR);
    if (x > -0.05) { float d = hypot(x, y); if (y > 0) lOpen = min(lOpen, d); else rOpen = min(rOpen, d); }
    if (fabs(x) < 0.16) { if (y > 0) sideL = min(sideL, y); else sideR = min(sideR, -y); }
  });
  safeGap = gap;
  bool rearBlocked = gapB < 0.06; int open = lOpen >= rOpen ? 1 : -1;   // артқы датчик жоқ: артқа тек қысқа (0,3 с ≈ 2 см) шегінеміз
  if (millis() < backUntil) { if (rearBlocked) { v = 0; w = avoidSide * 1.2; } else { v = -0.08; w = avoidSide * 0.6; } return; }   // кері шегіну
  if (gap < 0.05) {                                                           // өте жақын
    backUntil = millis() + 300; if (!avoidSide) avoidSide = open;
    v = rearBlocked ? 0 : -0.08; w = rearBlocked ? avoidSide * 1.2 : 0;
    static uint32_t aMs = 0; if (millis() - aMs > 1500) { aMs = millis(); event("avoid", gap); }
    return;
  }
  float stopD = 0.12 + max(0.0f, vLin) * 0.4;
  if (gap < stopD) {                                                          // алдыңғы дәліз бос емес: алға жүрмей, бұрылу
    if (v > 0) v = 0;
    if (!avoidSide || millis() > avoidUntil) avoidSide = open;
    avoidUntil = millis() + 800;
    if (fabs(w) < 0.6) w = 1.3 * avoidSide;
  } else {
    if (millis() > avoidUntil) avoidSide = 0;
    if (gap < 0.40 && v > 0) v *= constrain((gap - stopD) / (0.40 - stopD), 0.3, 1.0);   // жақындағанда баяулау
  }
  if (sideL < 0.24) w -= 0.6; if (sideR < 0.24) w += 0.6;                     // бүйірден тым жақын
}

// ---------- 3 қорғау аймағы (роботтың шетінен): 1 — қауіп 15 см, 2 — сақтық 35 см, 3 — байқау 60 см ----------
const float ZONE_D[3] = {0.15, 0.35, 0.60};
int zoneNow = 0; float zoneDist = 9;
void zoneStep() {
  float m = 9; bool back = cmdL < 0 && cmdR < 0;
  forLocalPts([&](float x, float y) { if (x > -0.05 || back) m = min(m, (float)hypot(x, y) - ROBOT_R); });
  zoneDist = m; zoneNow = m < ZONE_D[0] ? 1 : m < ZONE_D[1] ? 2 : m < ZONE_D[2] ? 3 : 0;
}

// ---------- Кедергілерді анықтау: карта ұяшықтарын объектілерге біріктіру (0,2 м радиуста), PCA бойынша өлшемі ----------
const int OW = 15, OWN = (2 * OW + 1) * (2 * OW + 1), MAXOBJ = 12;
struct Obj { int id; float x, y, len, wid, ang, d; int c0, n; int8_t side; float sp, near, bear; };
Obj objs[MAXOBJ]; int nObj = 0, objSeq = 0;
int16_t objCells[OWN]; uint8_t objLab[OWN];
uint32_t objMs = 0;
void detectObjects() {
  int rcx = (int)floor((px + GO) / GS), rcy = (int)floor((py + GO) / GS);
  memset(objLab, 0, sizeof objLab);
  Obj prev[MAXOBJ]; int nPrev = nObj; memcpy(prev, objs, sizeof(Obj) * nObj); bool used[MAXOBJ] = {false};
  nObj = 0; int nc = 0;
  for (int j = -OW; j <= OW && nObj < MAXOBJ; j++) for (int i = -OW; i <= OW && nObj < MAXOBJ; i++) {
    int cx = rcx + i, cy = rcy + j; if (cx < 0 || cy < 0 || cx >= GN || cy >= GN) continue;
    int li = (j + OW) * (2 * OW + 1) + (i + OW); if (objLab[li] || grid[cy * GN + cx] < 3) continue;
    int c0 = nc; objLab[li] = 1; objCells[nc++] = li;
    for (int q = c0; q < nc; q++) {                                  // кеңдік бойынша іздеу (BFS)
      int qi = objCells[q] % (2 * OW + 1) - OW, qj = objCells[q] / (2 * OW + 1) - OW;
      for (int dj = -2; dj <= 2; dj++) for (int di = -2; di <= 2; di++) {
        int ni = qi + di, nj = qj + dj; if (ni < -OW || nj < -OW || ni > OW || nj > OW) continue;
        int nx = rcx + ni, ny = rcy + nj; if (nx < 0 || ny < 0 || nx >= GN || ny >= GN) continue;
        int nl = (nj + OW) * (2 * OW + 1) + (ni + OW);
        if (!objLab[nl] && grid[ny * GN + nx] >= 3) { objLab[nl] = 1; objCells[nc++] = nl; }
      }
    }
    int n = nc - c0; if (n < 3) { nc = c0; continue; }               // жалғыз ұяшық — шу
    float mx = 0, my = 0, dmin = 9;
    for (int q = c0; q < nc; q++) { float wx = (rcx + objCells[q] % (2 * OW + 1) - OW + 0.5) * GS - GO, wy = (rcy + objCells[q] / (2 * OW + 1) - OW + 0.5) * GS - GO; mx += wx; my += wy; dmin = min(dmin, (float)hypot(wx - px, wy - py)); }
    mx /= n; my /= n;
    float cxx = 0, cyy = 0, cxy = 0;
    for (int q = c0; q < nc; q++) { float dx = (rcx + objCells[q] % (2 * OW + 1) - OW + 0.5) * GS - GO - mx, dy = (rcy + objCells[q] / (2 * OW + 1) - OW + 0.5) * GS - GO - my; cxx += dx * dx; cyy += dy * dy; cxy += dx * dy; }
    float pa = 0.5 * atan2(2 * cxy, cxx - cyy), pc = cos(pa), ps = sin(pa), l0 = 9, l1 = -9, q0 = 9, q1 = -9;
    for (int q = c0; q < nc; q++) { float dx = (rcx + objCells[q] % (2 * OW + 1) - OW + 0.5) * GS - GO - mx, dy = (rcy + objCells[q] / (2 * OW + 1) - OW + 0.5) * GS - GO - my, l = dx * pc + dy * ps, w = -dx * ps + dy * pc; l0 = min(l0, l); l1 = max(l1, l); q0 = min(q0, w); q1 = max(q1, w); }
    Obj &o = objs[nObj];
    o.x = mx + (l0 + l1) / 2 * pc - (q0 + q1) / 2 * ps; o.y = my + (l0 + l1) / 2 * ps + (q0 + q1) / 2 * pc; o.ang = pa;
    o.len = l1 - l0 + GS; o.wid = q1 - q0 + GS; o.d = max(0.0f, dmin - ROBOT_R - GS / 2); o.c0 = c0; o.n = n; o.side = 0; o.id = 0;
    o.sp = 0;
    for (int k = 0; k < nPrev; k++) if (!used[k] && hypot(prev[k].x - o.x, prev[k].y - o.y) < 0.35) { used[k] = true; o.id = prev[k].id; o.side = prev[k].side; o.sp = 0.6 * prev[k].sp + 0.4 * hypot(prev[k].x - o.x, prev[k].y - o.y) / 0.25; break; }   // есте сақтау, жылдамдығы
    if (!o.id) { o.id = ++objSeq; event("obj_new", o.wid, o.len); }
    nObj++;
  }
}
inline void objCellXY(int li, float &x, float &y) { int rcx = (int)floor((px + GO) / GS), rcy = (int)floor((py + GO) / GS); x = (rcx + li % (2 * OW + 1) - OW + 0.5) * GS - GO; y = (rcy + li / (2 * OW + 1) - OW + 0.5) * GS - GO; }

// ---------- Жағдайды тану: кіші кедергі, ұзын қабырға, тар өткел, өтпейтін саңылау, U-тұзақ, қозғалатын ----------
void situation() {
  float th = theta(); int ah[MAXOBJ], na = 0;
  for (int k = 0; k < nObj; k++) {
    Obj &o = objs[k]; float best = 9, bx = 0, by = 0;
    for (int q = o.c0; q < o.c0 + o.n; q++) { float x, y; objCellXY(objCells[q], x, y); float d = hypot(x - px, y - py); if (d < best) { best = d; bx = x; by = y; } }
    o.near = best - ROBOT_R; o.bear = wrapA(atan2(by - py, bx - px) - th);
    if (o.near < 0.9 && fabs(o.bear) < 1.05) ah[na++] = k;
  }
  Sit s = S_FREE; sitGap = -1;
  bool mv = false; for (int i = 0; i < na; i++) if (objs[ah[i]].sp > 0.12 && objs[ah[i]].n < 40) mv = true;
  if (mv) s = S_MOVE;
  else {
    bool oF = false, oL = false, oR = false;
    forLocalPts([&](float x, float y) { float a = atan2(y, x), d = hypot(x, y) - ROBOT_R; if (d < 0.35) { if (a >= -0.5 && a <= 0.5) oF = true; else if (a > 0.5 && a <= 1.75) oL = true; else if (a < -0.5 && a >= -1.75) oR = true; } });
    if (oF && oL && oR) s = S_TRAP;
    else if (na) {
      float g = 9; bool hasL = false, hasR = false;
      for (int i = 0; i < na; i++) { if (objs[ah[i]].bear > 0) hasL = true; else hasR = true; }
      if (hasL && hasR) {
        for (int i = 0; i < na; i++) for (int j = 0; j < na; j++) {
          Obj &a = objs[ah[i]], &b = objs[ah[j]]; if (!(a.bear > 0 && b.bear <= 0)) continue;
          for (int q = a.c0; q < a.c0 + a.n; q++) for (int r = b.c0; r < b.c0 + b.n; r++) { float x1, y1, x2, y2; objCellXY(objCells[q], x1, y1); objCellXY(objCells[r], x2, y2); g = min(g, (float)hypot(x1 - x2, y1 - y2) - GS); }
        }
        sitGap = g; s = g < 2 * ROBOT_R + 0.10 ? S_GAPX : g < 0.8 ? S_GAP : S_FREE;
      }
      if (s == S_FREE) { int bi = ah[0]; for (int i = 1; i < na; i++) if (objs[ah[i]].near < objs[bi].near) bi = ah[i]; if (fabs(objs[bi].bear) < 0.6) s = objs[bi].len > 0.8 ? S_WALL : S_SMALL; }
    }
  }
  if (s != sit) { sit = s; if (s != S_FREE) event("sit", s, sitGap); }
  float c = sitGap > 0 ? (sitGap - 2 * ROBOT_R) / 2 : 0;       // әдіс параметрлерін бейімдеу: тар өткелде d0 мен қор азаяды
  sitD0 = sit == S_GAP ? max(0.12f, min(par.d0, c + 0.04f)) : -1;
  sitSafety = sit == S_GAP ? max(0.01f, min(par.safety, c - 0.02f)) : -1;
}

// ---------- Енін ескеріп айналып өту (VFH): жолды жапқан кедергінің жақын шетіне аралық мақсат ----------
int bypId = 0; float subX = 0, subY = 0; bool subOk = false;
bool bypass(float gx, float gy, float &sx, float &sy, bool heur, float *hOut) {   // heur: TangentBug эвристикасы d(x,O) + d(O,g)
  float dg = hypot(gx - px, gy - py), ag = atan2(gy - py, gx - px), L = min(dg, 1.6f), inf = ROBOT_R + 0.15, ca = cos(ag), sa = sin(ag);
  int bi = -1; float blo = 0, bhi = 0, brl = 0, brh = 0;
  for (int k = 0; k < nObj; k++) {
    Obj &o = objs[k]; if (o.d > L) continue;
    bool block = false; float lo = 9, hi = -9, rl = 0, rh = 0;
    for (int q = o.c0; q < o.c0 + o.n; q++) {
      float x, y; objCellXY(objCells[q], x, y); float dx = x - px, dy = y - py, rr = hypot(dx, dy);
      float along = dx * ca + dy * sa, across = -dx * sa + dy * ca;
      if (along > 0 && along < L + 0.2 && fabs(across) < inf) block = true;
      float phi = wrapA(atan2(dy, dx) - ag), del = asin(min(1.0f, inf / max(rr, inf)));
      if (phi + del > hi) { hi = phi + del; rh = rr; } if (phi - del < lo) { lo = phi - del; rl = rr; }
    }
    if (block && (bi < 0 || o.d < objs[bi].d)) { bi = k; blo = lo; bhi = hi; brl = rl; brh = rh; }
  }
  if (bi < 0) { bypId = 0; return false; }
  Obj &o = objs[bi];
  auto pt = [&](int sd, float &x, float &y) { float a = ag + (sd > 0 ? bhi : blo) + sd * 0.08, d = min(min(max(sd > 0 ? brh : brl, 0.4f) + 0.1f, 1.6f), dg); x = px + d * cos(a); y = py + d * sin(a); return d; };
  float lx, ly, rx, ry, dl = pt(1, lx, ly), dr = pt(-1, rx, ry);
  float cL = heur ? dl + hypot(gx - lx, gy - ly) : fabs(bhi), cR = heur ? dr + hypot(gx - rx, gy - ry) : fabs(blo);
  if (!o.side) o.side = cL <= cR ? 1 : -1;
  else if ((o.side > 0 ? cL : cR) > (heur ? 1.15f : 1.6f) * (o.side > 0 ? cR : cL)) o.side = -o.side;   // гистерезис
  sx = o.side > 0 ? lx : rx; sy = o.side > 0 ? ly : ry; if (hOut) *hOut = o.side > 0 ? cL : cR;
  if (hOut && !heur) *hOut = hypot(sx - px, sy - py) + hypot(gx - sx, gy - sy);
  bypId = o.id; return true;
}
float tpUs = 0;                                                   // алгоритмнің бір қадамының орташа уақыты, мкс (t_p, C_CPU)
void ctrlStep(float gx, float gy, float &v, float &w) {           // таңдалған әдіс; VFH — кедергінің енін ескеретін аралық мақсатпен
  uint32_t t0 = micros();
  if (algo == VFH) { subOk = bypass(gx, gy, subX, subY); if (subOk) { gx = subX; gy = subY; } } else { subOk = false; bypId = 0; }
  if (algo == APF) ctrlAPF(gx, gy, v, w); else if (algo == VFH) ctrlVFH(gx, gy, v, w); else ctrlBug(gx, gy, v, w);
  tpUs = 0.9 * tpUs + 0.1 * (micros() - t0);
}

// ---------- Автоматты режим: 20 Гц ----------
uint32_t ctrlMs = 0;
void autoStep() {
  if (millis() - poseMs >= 50) { poseMs = millis(); poseX[poseI % POSEN] = px; poseY[poseI % POSEN] = py; poseI++; if (poseCnt < POSEN) poseCnt++; }
  float gx = wpx[iwp], gy = wpy[iwp], dg = hypot(gx - px, gy - py);
  if (dg < 0.15) {
    event("wp", iwp + 1);
    if (++iwp >= nwp) { stopAll(); mode = MANUAL; event("done", (millis() - autoT0) / 1000.0); return; }
    resetSegment(); return;
  }
  if (millis() - stkMs >= 500) {                                     // 15 с бойы 0,25 м-ден аз жылжыса — тұрып қалды
    stkMs = millis(); stkX[stkI % STKN] = px; stkY[stkI % STKN] = py; stkI++; if (stkCnt < STKN) stkCnt++;
    if (stkCnt >= STKN) { float mx = 0; int o = stkI % STKN; for (int k = 0; k < STKN; k++) mx = max(mx, (float)hypot(stkX[k] - stkX[o], stkY[k] - stkY[o])); if (mx < 0.25) { stopAuto("stuck"); return; } }
  }
  if (millis() - autoT0 > 180000) { stopAuto("timeout"); return; }
  float v = 0, w = 0;
  ctrlStep(gx, gy, v, w);
  if (mode != AUTO) return;
  safetyLayer(v, w);                                                 // соқтығысудан қорғау қабаты
  driveVW(v, constrain(w, -2.0, 2.0));
}

// ---------- Карта құру режимі (зерттеу): робот өзі жүріп, кедергіні айналып, картаны толтырады ----------
float egx = 0, egy = 0; bool egOk = false; uint32_t egT0 = 0, spinUntil = 0; int egCount = 0;
bool chooseExploreGoal() {                         // зерттелмеген аймаққа қарай бос бағытты таңдау
  float th = theta(), bestS = -1e9, bx = 0, by = 0;
  for (int k = 0; k < 16; k++) {
    float a = k * PI / 8, ca = cos(a), sa = sin(a), rFree = 0; int unseen = 0;
    for (float r = 0.2; r <= 1.8; r += GS) {
      int c = cellIdx(px + r * ca, py + r * sa); if (c < 0) break;
      if (grid[c] >= 3) break;
      rFree = r; if (!isSeen(c)) unseen++;
    }
    if (rFree < 0.6) continue;
    for (int dx = -2; dx <= 2; dx++) for (int dy = -2; dy <= 2; dy++) { int c = cellIdx(px + rFree * ca + dx * GS, py + rFree * sa + dy * GS); if (c >= 0 && !isSeen(c)) unseen++; }
    float turn = fabs(wrapA(a - th));
    float sc = unseen * 1.0 + rFree * 4.0 - turn * 3.0 + (float)(esp_random() % 100) / 100.0;   // кішкене кездейсоқтық — тұйықтан шығу үшін
    if (sc > bestS) { bestS = sc; float d = min(rFree - 0.3f, 1.4f); bx = px + d * ca; by = py + d * sa; }
  }
  if (bestS < -1e8) return false;
  egx = bx; egy = by; egOk = true; egT0 = millis(); egCount++; resetSegment(); bug.m0x = px; bug.m0y = py;
  return true;
}
void startExplore(int sec) {
  mode = EXPLORE; exploreEnd = millis() + (uint32_t)constrain(sec, 20, 600) * 1000; egOk = false; egCount = 0; autoT0 = millis();
  bug.hits = bug.leaves = 0; resetSegment(); event("map_start", sec);
}
void exploreStep() {
  if (millis() - poseMs >= 50) { poseMs = millis(); poseX[poseI % POSEN] = px; poseY[poseI % POSEN] = py; poseI++; if (poseCnt < POSEN) poseCnt++; }
  if ((int32_t)(millis() - exploreEnd) >= 0) { stopAll(); mode = MANUAL; event("map_done", seenCount * GS * GS, (millis() - autoT0) / 1000.0); return; }
  if (millis() < spinUntil) { driveVW(0, 1.3); return; }
  bool stuck = false;
  if (millis() - stkMs >= 500) {
    stkMs = millis(); stkX[stkI % STKN] = px; stkY[stkI % STKN] = py; stkI++; if (stkCnt < STKN) stkCnt++;
    if (stkCnt >= 16) { float mx = 0; int o = (stkI - 16 + STKN) % STKN; for (int k = 0; k < 16; k++) { int q = (o + k) % STKN; mx = max(mx, (float)hypot(stkX[q] - stkX[o], stkY[q] - stkY[o])); } stuck = mx < 0.15; }   // 8 с
  }
  if (!egOk || hypot(egx - px, egy - py) < 0.25 || millis() - egT0 > 12000 || stuck) {
    if (stuck) stkCnt = 0;
    if (!chooseExploreGoal()) { spinUntil = millis() + 1200; return; }    // бос бағыт жоқ: орнында бұрылып, қайта қарау
  }
  float v = 0, w = 0;
  ctrlStep(egx, egy, v, w);
  if (mode != EXPLORE) { mode = EXPLORE; }                           // Bug2 «жол жоқ» десе де, жаңа мақсат таңдаймыз
  safetyLayer(v, w);
  driveVW(v, constrain(w, -2.0, 2.0));
}

// ---------- Кедергіні анықтау оқиғасы ----------
uint32_t obsMs = 0; int obsLastS = -1;
void obstacleWatch() {
  int bi = -1; float bd = 9;
  for (int i = 0; i < NS; i++) if (sonarD[i] > 0 && sonarD[i] < bd) { bd = sonarD[i]; bi = i; }
  if (rearD > 0 && rearD < bd) { bd = rearD; bi = 5; }                          // 5 — артқы датчик
  if (bi >= 0 && bd < 0.5 && (millis() - obsMs > 3000 || (bi != obsLastS && millis() - obsMs > 1000))) { obsMs = millis(); obsLastS = bi; event("obs", bi, bd); }
}

// ---------- Бағыттарды тексеру шебері: f — алға, l — солға бұрылу, g — гироскоп таңбасын автоматты түзету ----------
// ---------- Зуммер ----------
void buzStep() {
  uint32_t now = millis();
  if (buzQueue > 0) {                                                  // оқиға дыбысы: қысқа «пип» × n
    if (now >= buzNextMs) { if (buzOnNow) { buzOut(false); buzQueue--; } else buzOut(true); buzNextMs = now + 90; }
    return;
  }
  if (!cfg2.buz || !(cmdL || cmdR)) { buzOut(false); return; }        // тек қозғалыс кезінде
  if (zoneNow == 1) { buzOut(true); return; }                         // қауіп аймағы: үздіксіз
  if (zoneNow != 2) { buzOut(false); return; }                         // байқау аймағында дыбыс жоқ
  float d = zoneDist;
  uint32_t period = 70 + (uint32_t)(constrain((d - ZONE_D[0]) / (ZONE_D[1] - ZONE_D[0]), 0.0f, 1.0f) * 530);   // сақтық: жақындаған сайын жиі
  if (buzOnNow) { if (now >= buzBeepUntil) buzOut(false); }
  else if (now >= buzNextMs) { buzOut(true); buzBeepUntil = now + 50; buzNextMs = now + period; }
}

void startProbe(char k) { probeK = k; probeT0 = millis(); readTicks(probeL0, probeR0); probeY0 = yawDeg; mode = PROBE; }
void probeStep() {
  uint32_t dt = millis() - probeT0;
  if (probeK == 'f') {
    if (dt < 600) drive(55, 55);
    else { stopAll(); mode = MANUAL; long l, r; readTicks(l, r); event("pf", labs(l - probeL0), labs(r - probeR0)); }
  } else {
    if (dt < 700) drive(-60, 60);                                       // сол жақ артқа, оң жақ алға = солға (сағат тіліне қарсы)
    else if (dt < 1000) stopAll();
    else {
      mode = MANUAL; float dy = yawDeg - probeY0;
      if (probeK == 'g') {
        bool flip = dy < 0;                                             // солға бұрылғанда θ өсуі керек
        if (flip) { cfg.gyroRev = !cfg.gyroRev; saveAll(); yawDeg = probeY0 - dy; }
        event("pg", flip ? -dy : dy, flip);
      } else event("pl", dy, 0);
    }
  }
}

// ---------- Сынақтар ----------
void startDist(float m) { readTicks(dL0, dR0); yaw0 = yawDeg; tgt = m; modeT0 = millis(); mode = DIST; }
void startTurn(float deg) { yaw0 = yawDeg; tgt = yawDeg + deg; modeT0 = millis(); mode = TURN; }
void testStep() {
  if (mode == DIST) {
    long l, r; readTicks(l, r); float d = ((l - dL0) + (r - dR0)) * 0.5 * mPerTick();
    if (d >= tgt || millis() - modeT0 > 10000) { stopAll(); mode = MANUAL; tst[0] = 1; tst[1] = (l - dL0) * mPerTick(); tst[2] = (r - dR0) * mPerTick(); tst[3] = yawDeg - yaw0; tstN++; }
    else { float c = constrain((yawDeg - yaw0) * 2.0, -15.0, 15.0); drive(speedPct + c, speedPct - c); }
  } else if (mode == TURN) {
    float e = tgt - yawDeg;
    if (fabs(e) < 2.0 || millis() - modeT0 > 6000) { stopAll(); mode = MANUAL; tst[0] = 2; tst[1] = yawDeg - yaw0; tst[2] = tgt - yaw0; tst[3] = e; tstN++; }
    else { int p = constrain((int)(fabs(e) * 1.2) + 35, 35, speedPct + 20); if (e > 0) drive(-p, p); else drive(p, -p); }
  }
}

void resetPose() { noInterrupts(); ticksL = ticksR = 0; interrupts(); odoL = odoR = spdL = spdR = 0; px = py = 0; yawDeg = 0; memset(grid, 0, sizeof grid); memset(seenB, 0, sizeof seenB); seenCount = 0; }

uint32_t linkRestartMs = 0;   // байланыс түрі ауысқанда қайта іске қосу

// ================== Командалар (JSON) ==================
// {"c":"drive","l":50,"r":50} {"c":"stop"} {"c":"speed","v":60} {"c":"act","a":"f|g|h|r|c"}
// {"c":"algo","a":"apf|vfh|bug"} {"c":"go","pts":[[1.5,0],[2,1]]} {"c":"set","k":"swapLR","v":1}
// {"c":"par","k":"krep","v":0.2} {"c":"wifi","s":"SSID","p":"PASS"}
bool jstr(const char* j, const char* key, char* out, int n) {
  char pat[24]; snprintf(pat, sizeof pat, "\"%s\"", key);
  const char* p = strstr(j, pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false; p++;
  while (*p == ' ') p++; if (*p != '"') return false; p++;
  int i = 0; while (*p && *p != '"' && i < n - 1) { if (*p == '\\' && p[1]) p++; out[i++] = *p++; } out[i] = 0; return true;
}
bool jnum(const char* j, const char* key, float &v) {
  char pat[24]; snprintf(pat, sizeof pat, "\"%s\"", key);
  const char* p = strstr(j, pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  v = atof(p + 1); return true;
}
void handleCmd(const char* j) {
  char c[16] = "", a[40] = ""; float v = 0;
  if (!jstr(j, "c", c, sizeof c)) return;
  if (!strcmp(c, "drive")) {
    if (mode != MANUAL) return;
    float l = 0, r = 0; jnum(j, "l", l); jnum(j, "r", r);
    if (cfg.guard && l > 0 && r > 0 && corridorGap() < 0.10) { l = r = 0; if (millis() - guardMs > 1000) event("guard"); guardMs = millis(); }
    drive((int)l, (int)r); lastCmdMs = millis();
  } else if (!strcmp(c, "stop")) { stopAll(); if (mode != MANUAL) event("stopped", iwp); mode = MANUAL; }
  else if (!strcmp(c, "speed") && jnum(j, "v", v)) speedPct = constrain((int)v, 20, 100);
  else if (!strcmp(c, "act") && jstr(j, "a", a, sizeof a)) {
    if (!strcmp(a, "f")) startDist(1.0); else if (!strcmp(a, "g")) startTurn(90); else if (!strcmp(a, "h")) startTurn(-90);
    else if (!strcmp(a, "r")) { resetPose(); event("reset"); } else if (!strcmp(a, "c")) { calibrateGyro(); event("calib"); }
  } else if (!strcmp(c, "algo") && jstr(j, "a", a, sizeof a)) {
    Algo na = !strcmp(a, "vfh") ? VFH : !strcmp(a, "bug") ? BUG : APF;
    if (na != algo) { algo = na; if (mode == AUTO || mode == EXPLORE) { resetSegment(); event("algo", algo); } }
  } else if (!strcmp(c, "probe") && jstr(j, "k", a, sizeof a)) {
    if (mode == MANUAL) startProbe(a[0]);
  } else if (!strcmp(c, "explore")) {
    float sec = 120; jnum(j, "t", sec);
    if (jstr(j, "a", a, sizeof a)) algo = !strcmp(a, "vfh") ? VFH : !strcmp(a, "bug") ? BUG : APF;
    startExplore((int)sec);
  } else if (!strcmp(c, "go")) {
    const char* p = strstr(j, "\"pts\""); nwp = 0;
    if (p) { p = strchr(p, '['); if (p) p++;
      while (p && nwp < MAXWP) { const char* q = strchr(p, '['); if (!q) break; char* e; float x = strtof(q + 1, &e); const char* cm = strchr(e, ','); if (!cm) break; float y = strtof(cm + 1, &e); wpx[nwp] = x; wpy[nwp] = y; nwp++; p = strchr(e, ']'); if (p) p++; } }
    float al = -1; if (jstr(j, "a", a, sizeof a)) algo = !strcmp(a, "vfh") ? VFH : !strcmp(a, "bug") ? BUG : APF; (void)al;
    startAuto();
  } else if (!strcmp(c, "set") && jstr(j, "k", a, sizeof a) && jnum(j, "v", v)) {
    uint8_t b = v != 0;
    if (!strcmp(a, "swapLR")) cfg.swapLR = b; else if (!strcmp(a, "invL")) cfg.invL = b; else if (!strcmp(a, "invR")) cfg.invR = b;
    else if (!strcmp(a, "gyroRev")) cfg.gyroRev = b; else if (!strcmp(a, "guard")) cfg.guard = b;
    else if (!strcmp(a, "wheelR")) cfg.wheelR = v; else if (!strcmp(a, "slots")) cfg.slots = max(1, (int)v);
    else if (!strcmp(a, "srvC")) { cfg2.srvC = constrain((int)v, -40, 40); if (!cfg2.radar) servoDeg(0); }
    else if (!strcmp(a, "srvRev")) cfg2.srvRev = b; else if (!strcmp(a, "radar")) radarSet(b); else if (!strcmp(a, "buz")) { cfg2.buz = b; if (b) beep(1); }
    else if (!strcmp(a, "pwmMin")) cfg.pwmMin = constrain((int)v, 0, 90); else if (!strcmp(a, "vReal")) cfg.vReal = max(0.05f, v);
    else if (!strcmp(a, "link")) { if (!USE_WIFI) { event("nowifi"); return; } cfg.link = b; stopAll(); saveAll(); event("relink"); linkRestartMs = millis() + 800; return; }
    stopAll(); saveAll(); event("saved");
  } else if (!strcmp(c, "par") && jstr(j, "k", a, sizeof a) && jnum(j, "v", v)) {
    if (!strcmp(a, "vmax")) par.vmax = v; else if (!strcmp(a, "katt")) par.katt = v; else if (!strcmp(a, "krep")) par.krep = v;
    else if (!strcmp(a, "d0")) par.d0 = v; else if (!strcmp(a, "escape")) par.escape = v != 0; else if (!strcmp(a, "tau")) par.tau = v;
    else if (!strcmp(a, "win")) par.win = v; else if (!strcmp(a, "smax")) par.smax = (int)v; else if (!strcmp(a, "safety")) par.safety = v;
    else if (!strcmp(a, "dw")) par.dw = v; else if (!strcmp(a, "dhit")) par.dhit = v; else if (!strcmp(a, "tangent")) parTangent = v != 0;
    saveAll();
  } else if (!strcmp(c, "srv")) {                       // {"c":"srv","a":30} — радарды ұстау, «a» жоқ болса — сканер
    radarHold(jnum(j, "a", v) ? (int)v : -999);
  } else if (!strcmp(c, "beep")) {                      // {"c":"beep","n":3}
    float n = 1; jnum(j, "n", n); beep(constrain((int)n, 1, 10));
  } else if (!strcmp(c, "wifi")) {
    char s[40] = "", p[64] = ""; jstr(j, "s", s, sizeof s); jstr(j, "p", p, sizeof p);
    staSsid = s; staPass = p; saveAll(); event("wifi"); delay(300); ESP.restart();
  }
}

// ================== Телеметрия ==================
bool mqttOk = false; bool apMode = false;
String tCmd, tTel, tSt;
uint32_t telMs = 0;
int buildTel(char* b, int n, bool full) {
  long l, r; readTicks(l, r);
  const char* md = mode == PROBE ? "TEST" : mode == AUTO ? "AUTO" : mode == EXPLORE ? "MAP" : mode == DIST ? "DIST" : mode == TURN ? "TURN" : "MAN";
  const char* al = algo == VFH ? "vfh" : algo == BUG ? "bug" : "apf";
  float gx = nwp ? wpx[min(iwp, nwp - 1)] : 0, gy = nwp ? wpy[min(iwp, nwp - 1)] : 0;
  int k = snprintf(b, n,
    "{\"id\":\"%s\",\"t\":%lu,\"mode\":\"%s\",\"algo\":\"%s\",\"st\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"th\":%.1f,\"v\":%.2f,\"w\":%.2f,"
    "\"wp\":%d,\"nwp\":%d,\"gx\":%.2f,\"gy\":%.2f,\"s\":[%.3f,%.3f,%.3f,%.3f,%.3f],\"te\":[%lu,%lu,%lu,%lu,%lu],"
    "\"tl\":%ld,\"tr\":%ld,\"dl\":%.3f,\"dr\":%.3f,\"vl\":%.2f,\"vr\":%.2f,\"gz\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"tc\":%.0f,"
    "\"cl\":%d,\"cr\":%d,\"led\":\"%c\",\"f\":[%.2f,%.2f],\"ks\":%d,\"kt\":%d,\"bh\":%d,\"bl\":%d,"
    "\"ev\":{\"n\":%u,\"k\":\"%s\",\"a\":%.2f,\"b\":%.2f},\"area\":%.2f,\"et\":%d,\"tst\":[%u,%.0f,%.3f,%.3f,%.1f],\"spd\":%d,\"imu\":%d,\"link\":\"%s\","
    "\"rr\":%.3f,\"ra\":%.0f,\"rb\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f]",
    robotId.c_str(), (unsigned long)millis(), md, al, algo == BUG && mode == AUTO ? bugSt : "", px, py, yawDeg, vLin, wAng,
    iwp, nwp, gx, gy, sonarD[0], sonarD[1], sonarD[2], sonarD[3], sonarD[4],
    (unsigned long)sonarT[0], (unsigned long)sonarT[1], (unsigned long)sonarT[2], (unsigned long)sonarT[3], (unsigned long)sonarT[4],
    l, r, l * mPerTick(), r * mPerTick(), vL, vR, gz, ax, ay, az, tempC,
    cmdL, cmdR, ledCode, Fx, Fy, algo == VFH && mode == AUTO ? ksOut : -1, algo == VFH && mode == AUTO ? ktOut : -1, bug.hits, bug.leaves,
    evN, evK.c_str(), evA, evB, seenCount * GS * GS, mode == EXPLORE ? (int)((exploreEnd - millis()) / 1000) : -1, tstN, tst[0], tst[1], tst[2], tst[3], speedPct, imuOk, cfg.link ? "wifi" : "ble",
    rearD, radarAng(), radD[0], radD[1], radD[2], radD[3], radD[4], radD[5], radD[6], radD[7], radD[8]);
  if (k < n)                                                                 // есептеу жүктемесі: t_p, C_CPU = t_p / 50 мс, бос жад, алгоритм жады (M)
    k += snprintf(b + k, n - k, ",\"tp\":%.2f,\"cpu\":%.1f,\"heap\":%u,\"mem\":%u", tpUs / 1000.0, tpUs / 50000.0 * 100, (unsigned)ESP.getFreeHeap(),
      (unsigned)(sizeof grid + sizeof seenB + sizeof objCells + sizeof objLab + sizeof objs + sizeof radPx * 2));
  if (k < n) {                                                               // қорғау аймағы, кедергілер (ең жақын 5), айналып өту
    k += snprintf(b + k, n - k, ",\"sit\":\"%s\",\"sgap\":%.2f,\"zn\":%d,\"zd\":%.2f,\"byp\":%d,\"sg\":[%.2f,%.2f],\"ob\":[", SIT_NAME[sit], sitGap, zoneNow, min(zoneDist, 9.0f), bypId, subOk ? subX : 0, subOk ? subY : 0);
    bool taken[MAXOBJ] = {false};
    for (int c = 0; c < 5 && k < n; c++) {
      int bi = -1; for (int q = 0; q < nObj; q++) if (!taken[q] && (bi < 0 || objs[q].d < objs[bi].d)) bi = q;
      if (bi < 0 || objs[bi].d > 2.0) break; taken[bi] = true; Obj &o = objs[bi];
      k += snprintf(b + k, n - k, "%s[%d,%.2f,%.2f,%.2f,%.2f,%.0f,%.2f]", c ? "," : "", o.id, o.x, o.y, o.len, o.wid, o.ang * RAD_TO_DEG, o.d);
    }
    if (k < n) k += snprintf(b + k, n - k, "]");
  }
  if (full && k < n)
    k += snprintf(b + k, n - k,
      ",\"cfg\":{\"swapLR\":%d,\"invL\":%d,\"invR\":%d,\"gyroRev\":%d,\"guard\":%d,\"wheelR\":%.4f,\"slots\":%d,\"pwmMin\":%d,\"vReal\":%.2f,\"link\":%d,\"srvC\":%d,\"srvRev\":%d,\"radar\":%d,\"buz\":%d},"
      "\"par\":{\"vmax\":%.2f,\"katt\":%.2f,\"krep\":%.2f,\"d0\":%.2f,\"escape\":%d,\"tau\":%.1f,\"win\":%.1f,\"smax\":%d,\"safety\":%.2f,\"dw\":%.2f,\"dhit\":%.2f,\"tangent\":%d}",
      cfg.swapLR, cfg.invL, cfg.invR, cfg.gyroRev, cfg.guard, cfg.wheelR, cfg.slots, cfg.pwmMin, cfg.vReal, cfg.link, cfg2.srvC, cfg2.srvRev, cfg2.radar, cfg2.buz,
      par.vmax, par.katt, par.krep, par.d0, par.escape, par.tau, par.win, par.smax, par.safety, par.dw, par.dhit, parTangent);
#if USE_WIFI
  if (cfg.link && k < n)
    k += snprintf(b + k, n - k, ",\"net\":\"%s\",\"ip\":\"%s\",\"mq\":%d,\"rs\":%d",
      apMode ? "ap" : "sta", (apMode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(), mqttOk, apMode ? 0 : (int)WiFi.RSSI());
#endif
  if (k < n - 1) { b[k++] = '}'; b[k] = 0; }
  return k;
}

// Карта: 80 × 80, әр ұяшыққа 2 бит (0 — зерттелмеген, 1 — бос, 2 — әлсіз, 3 — кедергі), base64
int buildMap(char* b, int n) {
  static const char* B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  int k = snprintf(b, n, "{\"map\":\"");
  uint8_t tri[3]; int ti = 0;
  for (int i = 0; i < GN * GN; i += 4) {
    uint8_t by = 0;
    for (int j = 0; j < 4; j++) { int c = i + j; uint8_t v = !isSeen(c) ? 0 : grid[c] >= 3 ? 3 : grid[c] > 0 ? 2 : 1; by |= v << (6 - 2 * j); }
    tri[ti++] = by;
    if (ti == 3) { if (k + 5 >= n) return 0; b[k++] = B64[tri[0] >> 2]; b[k++] = B64[((tri[0] & 3) << 4) | (tri[1] >> 4)]; b[k++] = B64[((tri[1] & 15) << 2) | (tri[2] >> 6)]; b[k++] = B64[tri[2] & 63]; ti = 0; }
  }
  if (ti) { tri[ti] = 0; if (ti == 1) tri[1] = 0, tri[2] = 0; else tri[2] = 0;
    b[k++] = B64[tri[0] >> 2]; b[k++] = B64[((tri[0] & 3) << 4) | (tri[1] >> 4)]; b[k++] = ti == 2 ? B64[(tri[1] & 15) << 2] : '='; b[k++] = '='; }
  k += snprintf(b + k, n - k, "\",\"n\":%d,\"gs\":%.2f,\"o\":%.1f}", GN, GS, GO);
  return k;
}
char mapBuf[2400];

// ================== Bluetooth LE (Nordic UART Service) ==================
#define NUS_SVC "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_RX  "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   // сайт → робот (write)
#define NUS_TX  "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   // робот → сайт (notify)
BLEServer* bleSrv = nullptr; BLECharacteristic* bleTx = nullptr;
volatile bool bleConn = false, bleReAdv = false; volatile uint16_t bleConnId = 0;
uint32_t bleDiscMs = 0;
const int BQN = 6; char bleQ[BQN][520]; volatile int bqHead = 0, bqTail = 0;   // командалар кезегі
class BleSrvCB : public BLEServerCallbacks {
  void onConnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override { bleConn = true; bleConnId = p->connect.conn_id; }
  void onDisconnect(BLEServer* s) override { bleConn = false; bleReAdv = true; bleDiscMs = millis(); }
};
class BleRxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    String v = c->getValue(); const char* d = v.c_str(); size_t len = v.length();
#else
    std::string v = c->getValue(); const char* d = v.c_str(); size_t len = v.length();
#endif
    int nh = (bqHead + 1) % BQN; if (nh == bqTail) return;                 // кезек толы
    len = min(len, (size_t)519); memcpy(bleQ[bqHead], d, len); bleQ[bqHead][len] = 0; bqHead = nh;
  }
};
void bleInit() {
  String name = "ROBOT-" + robotId;                                        // мысалы ROBOT-V15-3FA2C1
  BLEDevice::init(name.c_str());
  BLEDevice::setMTU(517);
  bleSrv = BLEDevice::createServer(); bleSrv->setCallbacks(new BleSrvCB());
  BLEService* svc = bleSrv->createService(NUS_SVC);
  bleTx = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY); bleTx->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new BleRxCB());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising(); adv->setScanResponse(true); adv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Serial.printf("Bluetooth: %s атымен көрінеді\n", name.c_str());
}
int bleChunk() { int m = bleSrv ? bleSrv->getPeerMTU(bleConnId) : 23; return constrain(m - 3, 20, 500); }
void bleSend(const char* s, int n) {                                      // ұзын хабарды MTU бөліктеріне бөлу
  if (!bleConn || !bleTx) return;
  int ch = bleChunk();
  for (int i = 0; i < n && bleConn; i += ch) {
    int m = min(ch, n - i);
    bleTx->setValue((uint8_t*)(s + i), m); bleTx->notify();
    if (ch < 100) delay(4); else delay(1);
  }
}
void bleStep() {
  while (bqTail != bqHead) { handleCmd(bleQ[bqTail]); bqTail = (bqTail + 1) % BQN; }
  if (bleReAdv && millis() - bleDiscMs > 300) { bleReAdv = false; BLEDevice::startAdvertising(); Serial.println("Bluetooth: байланыс үзілді, қайта күтуде"); }
}

#if USE_WIFI
// ================== MQTT ==================
WiFiClient net; PubSubClient mqtt(net);
uint32_t mqttTry = 0;
void onMqtt(char* topic, byte* payload, unsigned int len) {
  static char buf[700]; len = min(len, (unsigned int)sizeof buf - 1); memcpy(buf, payload, len); buf[len] = 0; handleCmd(buf);
}
void mqttStep() {
  if (!cfg.link || apMode) { mqttOk = false; return; }
  if (!mqtt.connected()) {
    mqttOk = false;
    if (millis() - mqttTry > 3000 && WiFi.status() == WL_CONNECTED) {
      mqttTry = millis();
      String cid = robotId + "-" + String((uint32_t)esp_random(), HEX);
      if (mqtt.connect(cid.c_str(), tSt.c_str(), 0, true, "off")) { mqtt.subscribe(tCmd.c_str()); mqtt.publish(tSt.c_str(), "on", true); Serial.println("MQTT қосылды"); }
    }
  } else { mqttOk = true; mqtt.loop(); }
}

#endif

// ================== Serial (Web Serial) ==================
char sbuf[700]; int slen = 0; uint32_t serialLinkMs = 0;
void serialStep() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (slen) { sbuf[slen] = 0; if (sbuf[0] == '{') { serialLinkMs = millis(); handleCmd(sbuf); } slen = 0; } }
    else if (slen < (int)sizeof sbuf - 1) sbuf[slen++] = ch;
  }
}

char telBuf[1800];
#if USE_WIFI
// ================== Жергілікті веб-бет ==================
WebServer server(80);
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="kk"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>ROBOT-V15</title>
<style>
:root{--bg:#111315;--pan:#1a1d20;--line:#2d3136;--ink:#eceef1;--mut:#9ca3ae;--sig:#ff6a13}
*{box-sizing:border-box;min-width:0}body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.45 system-ui,sans-serif}
header{background:var(--sig);color:#1a1206;padding:12px 16px;display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap;align-items:center}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px;padding:12px;max-width:1200px;margin:0 auto}
.p{background:var(--pan);border:1px solid var(--line);border-radius:12px;padding:12px}h3{margin:0 0 10px;font-size:16px}
button,select,input{font:600 15px system-ui,sans-serif;min-height:44px;border-radius:9px;border:1px solid var(--line);background:#22262b;color:var(--ink);padding:0 12px}
button{cursor:pointer}button:active{background:var(--sig);color:#1a1206}.go{background:var(--sig);color:#1a1206;border-color:var(--sig)}.st{background:#e5484d;border-color:#e5484d;color:#fff}
.row{display:flex;flex-wrap:wrap;gap:8px;margin-top:8px}.row>*{flex:1 1 auto}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:280px;margin:0 auto}.pad button{min-height:60px;font-size:20px}
.k{display:flex;justify-content:space-between;border-bottom:1px solid var(--line);padding:5px 0;font-size:15px}.k b{font-variant-numeric:tabular-nums}
.led{display:inline-block;width:18px;height:18px;border-radius:50%;background:#333;vertical-align:-3px;border:2px solid #fff}
label.c{display:flex;gap:8px;align-items:center;margin:6px 0}label.c input{width:20px;min-height:20px}
.m{color:var(--mut);font-size:14px}
</style></head><body>
<header><b>ROBOT-V15 · ID <span id="id">…</span></b><span><span class="led" id="led"></span> <span id="mode">…</span></span></header>
<main>
<section class="p"><h3>Қолмен басқару</h3>
<div class="pad"><span></span><button data-d="1,1">&#8593;</button><span></span><button data-d="-1,1">&#8630;</button><button class="st" id="stop">&#9632;</button><button data-d="1,-1">&#8631;</button><span></span><button data-d="-1,-1">&#8595;</button><span></span></div>
<div class="row"><label class="m">Жылдамдық <b id="spv">50</b> %</label><input type="range" id="spd" min="20" max="100" step="5" value="50"></div>
<div class="row"><button data-a="f">1 м алға</button><button data-a="g">90° солға</button><button data-a="h">90° оңға</button></div>
<div class="row"><button data-a="r">Нөлдеу</button><button data-a="c">Калибрлеу</button></div>
<p class="m" id="tst"></p></section>
<section class="p"><h3>Автоматты режим</h3>
<div class="row"><select id="alg"><option value="apf">APF (көк)</option><option value="vfh">VFH (жасыл)</option><option value="bug">Bug2 (сары)</option></select></div>
<div class="row"><input id="gx" type="number" step="0.1" value="2" aria-label="x"><input id="gy" type="number" step="0.1" value="0" aria-label="y"></div>
<p class="m">Мақсат x, y (м). Робот қазір тұрған жер — (0; 0), алды — x осі.</p>
<div class="row"><button class="go" id="go">Мақсатқа бару</button><button class="st" id="stop2">Тоқтату</button></div>
<p class="m" id="ev"></p>
<p class="m">Толық басқару (маршрут, карта, параметрлер): ernatkonirat-blip.github.io/robot-avoid-sim/#live</p></section>
<section class="p"><h3>Датчиктер</h3><div id="sens"></div></section>
<section class="p"><h3>Баптау</h3>
<label class="c"><input type="checkbox" data-k="swapLR">Сол мен оң моторды ауыстыру</label>
<label class="c"><input type="checkbox" data-k="invL">Сол жақты кері айналдыру</label>
<label class="c"><input type="checkbox" data-k="invR">Оң жақты кері айналдыру</label>
<label class="c"><input type="checkbox" data-k="gyroRev">Гироскоп бағытын ауыстыру</label>
<label class="c"><input type="checkbox" data-k="guard">Алдыңғы кедергіде тоқтау</label>
<h3 style="margin-top:12px">Үй Wi-Fi / хотспот (сайттан Wi-Fi арқылы басқару үшін)</h3>
<div class="row"><input id="ws" placeholder="Wi-Fi аты"><input id="wp" placeholder="Құпиясөз" type="password"></div>
<div class="row"><button id="wsave">Сақтап, қайта қосу</button></div><p class="m" id="net"></p></section>
</main>
<script>
{
const $=id=>document.getElementById(id),f=(v,d=2)=>Number(v).toFixed(d).replace('.',',');
const cmd=o=>fetch('/cmd',{method:'POST',body:JSON.stringify(o)}).catch(()=>{});
let held=null;
document.querySelectorAll('[data-d]').forEach(b=>{const [l,r]=b.dataset.d.split(',').map(Number);
 const go=e=>{e.preventDefault();held=setInterval(()=>{const s=+$('spd').value;cmd({c:'drive',l:l*s,r:r*s});},100);const s=+$('spd').value;cmd({c:'drive',l:l*s,r:r*s});};
 const end=()=>{clearInterval(held);held=null;cmd({c:'stop'});};
 b.addEventListener('pointerdown',go);b.addEventListener('pointerup',end);b.addEventListener('pointerleave',()=>{if(held)end();});});
$('stop').onclick=$('stop2').onclick=()=>cmd({c:'stop'});
$('spd').oninput=e=>{$('spv').textContent=e.target.value;cmd({c:'speed',v:+e.target.value});};
document.querySelectorAll('[data-a]').forEach(b=>b.onclick=()=>cmd({c:'act',a:b.dataset.a}));
$('go').onclick=()=>cmd({c:'go',a:$('alg').value,pts:[[+$('gx').value,+$('gy').value]]});
$('alg').onchange=e=>cmd({c:'algo',a:e.target.value});
document.querySelectorAll('[data-k]').forEach(c=>c.onchange=()=>cmd({c:'set',k:c.dataset.k,v:c.checked?1:0}));
$('wsave').onclick=()=>cmd({c:'wifi',s:$('ws').value,p:$('wp').value});
const LED={o:'#333',b:'#3b82f6',g:'#22c55e',y:'#facc15',r:'#ef4444',w:'#fff',c:'#22d3ee',m:'#d946ef'};
const SN=['Оң −90°','Оң-алдыңғы −45°','Алдыңғы 0°','Сол-алдыңғы +45°','Сол +90°'];
const EV={start:'Маршрут басталды',wp:'Нүктеге жетті №',done:'Мақсатқа жетті, уақыт с: ',stuck:'Тұрып қалды',timeout:'Уақыт бітті',lm:'APF: жергілікті минимум',esc:'APF: қашу режимі',esc_end:'APF: қашу аяқталды',hit:'Bug2: кедергі H',leave:'Bug2: m-сызыққа шықты L',lost:'Bug2: кедергі жоғалды',retH:'Bug2: H нүктесіне оралды',nopath:'Bug2: жол жоқ',guard:'Алдында кедергі: тоқтадым',stopped:'Тоқтатылды',saved:'Баптау сақталды',reset:'Нөлденді',calib:'Калибрленді',wifi:'Wi-Fi сақталды, қайта қосылуда'};
async function poll(){try{const d=await (await fetch('/data',{cache:'no-store'})).json();
 $('id').textContent=d.id;$('led').style.background=LED[d.led]||'#333';$('mode').textContent=d.mode+' · '+d.algo.toUpperCase()+(d.st?' · '+d.st:'');
 $('sens').innerHTML=d.s.map((v,i)=>`<div class="k"><span>${SN[i]}</span><b>${v<0?'> 4 м':f(v)+' м'}</b></div>`).join('')+
  `<div class="k"><span>Энкодер сол / оң</span><b>${d.tl} / ${d.tr}</b></div><div class="k"><span>x, y</span><b>${f(d.x)}; ${f(d.y)} м</b></div><div class="k"><span>θ, ω</span><b>${f(d.th,1)}°, ${f(d.gz,1)} °/с</b></div><div class="k"><span>Мотор сол / оң</span><b>${d.cl} / ${d.cr} %</b></div>`;
 $('ev').textContent=d.ev.n?(EV[d.ev.k]||d.ev.k)+(['wp','hit','leave','done'].includes(d.ev.k)?f(d.ev.a,d.ev.k==='done'?1:0):''):'';
 const t=d.tst;$('tst').textContent=t[0]===0?'':t[1]==1?`1 м: сол ${f(t[2],3)} м, оң ${f(t[3],3)} м, ауытқу ${f(t[4],1)}°`:`Бұрылыс: ${f(t[2],1)}° (мақсат ${f(t[3],0)}°, қате ${f(t[4],1)}°)`;
 document.querySelectorAll('[data-k]').forEach(c=>{if(document.activeElement!==c)c.checked=!!d.cfg[c.dataset.k];});
 $('net').textContent=(d.net==='ap'?'Өз желісі (интернетсіз): ':'Үй желісі: ')+d.ip+(d.mq?' · MQTT қосулы, сайттан басқаруға болады':' · MQTT қосылмаған');
}catch(e){$('mode').textContent='байланыс жоқ';}setTimeout(poll,250);}
poll();
}
</script></body></html>)rawliteral";

void setupWeb() {
  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/data", []() { buildTel(telBuf, sizeof telBuf, true); server.send(200, "application/json", telBuf); });
  server.on("/cmd", HTTP_POST, []() { String b = server.arg("plain"); server.send(200, "text/plain", "ok"); handleCmd(b.c_str()); });
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

// ================== Wi-Fi ==================
void setupWifi() {
  apMode = true;
  if (staSsid.length()) {
    WiFi.mode(WIFI_STA); WiFi.begin(staSsid.c_str(), staPass.c_str());
    Serial.printf("Wi-Fi: %s қосылуда", staSsid.c_str());
    uint32_t t0 = millis(); while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) { delay(300); Serial.print("."); }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) { apMode = false; Serial.printf("Қосылды: http://%s\n", WiFi.localIP().toString().c_str()); }
  }
  if (apMode) { WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); Serial.printf("Өз желісі %s / %s → http://%s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str()); }
  WiFi.setSleep(false);
  MDNS.begin("robot15");
}

#endif

// ================== LED логикасы ==================
uint32_t doneMs = 0;
void ledStep() {
  char c = 'o';
  if (mode == AUTO || mode == EXPLORE) c = zoneNow == 1 ? 'r' : (algo == APF ? 'b' : algo == VFH ? 'g' : 'y');
  else if (mode == DIST || mode == TURN || mode == PROBE) c = 'w';
  else if (millis() - guardMs < 600) c = 'r';
  else if (evK == "done" && millis() - doneMs < 3000) c = ((millis() / 250) % 2) ? (algo == APF ? 'b' : algo == VFH ? 'g' : 'y') : 'o';
  if (c != ledCode) ledSet(c);
}

// ================== setup / loop ==================
void setup() {
  Serial.begin(115200); delay(300);
  loadAll();
  uint64_t mac = ESP.getEfuseMac();                                         // MAC байттары: кіші байт бірінші
  char id[16]; snprintf(id, sizeof id, "V15-%02X%02X%02X", (int)((mac >> 24) & 0xFF), (int)((mac >> 32) & 0xFF), (int)((mac >> 40) & 0xFF)); robotId = id;
  tCmd = "atu-v15/" + robotId + "/cmd"; tTel = "atu-v15/" + robotId + "/tel"; tSt = "atu-v15/" + robotId + "/st";
  Serial.printf("\nСӨЖ №3, 15-нұсқа. Робот ID: %s\n", robotId.c_str());

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_R, OUTPUT); pinMode(LED_G, OUTPUT); pinMode(LED_B, OUTPUT);
  pwmInit(); stopAll(); ledSet('w');
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);
  sonarInit(); buzInit();
  imuOk = mpuInit();
  if (imuOk) { Serial.println("MPU-6050: калибрлеу 2 с, қозғалтпа"); calibrateGyro(); } else Serial.println("ҚАТЕ: MPU-6050 табылмады");
  tofOk = tofInit();
  Serial.println(tofOk ? "VL53L0X лазер: дайын" : "ҚАТЕ: VL53L0X табылмады (SDA 21, SCL 22, VIN 3,3 В тексер)");
#if USE_WIFI
  if (cfg.link) {                                                          // Wi-Fi режимі
    setupWifi(); setupWeb();
    mqtt.setServer(MQTT_HOST, MQTT_PORT); mqtt.setCallback(onMqtt); mqtt.setBufferSize(3000);
  } else { WiFi.mode(WIFI_OFF); bleInit(); }                               // Bluetooth режимі (әдепкі)
#else
  cfg.link = 0; bleInit();                                                 // тек Bluetooth
#endif
  ledSet('o'); lastSpd = millis(); beep(1);
}

void loop() {
#if USE_WIFI
  if (cfg.link) { server.handleClient(); mqttStep(); } else bleStep();
#else
  bleStep();
#endif
  serialStep();
  if (linkRestartMs && millis() > linkRestartMs) ESP.restart();
  updateImu();
  updateOdometry();
  sonarStep(); tofStep();
  if (millis() - ctrlMs >= 50) {                                    // басқару циклі 20 Гц
    ctrlMs = millis();
    obstacleWatch();
    zoneStep();
    if (millis() - objMs >= 250) { objMs = millis(); detectObjects(); situation(); }
    if (mode == AUTO) autoStep();
    else if (mode == EXPLORE) exploreStep();
    else if (mode == DIST || mode == TURN) testStep();
    else if (mode == PROBE) probeStep();
    else {
      if ((cmdL || cmdR) && millis() - lastCmdMs > LINK_TIMEOUT) stopAll();
      if (cfg.guard && cmdL > 0 && cmdR > 0 && corridorGap() < 0.10) { stopAll(); if (millis() - guardMs > 1000) event("guard"); guardMs = millis(); }
      if (cfg.guard && cmdL < 0 && cmdR < 0 && rearD > 0 && rearD < 0.15) { stopAll(); if (millis() - guardMs > 1000) event("guard", 1); guardMs = millis(); }
    }
  }
  if (evK == "done") { if (doneMs == 0) doneMs = millis(); } else doneMs = 0;
  ledStep();
  buzStep();
  static uint8_t telCnt = 0;
  uint32_t telPeriod = (!cfg.link && bleConn && bleChunk() < 100) ? 500 : 200;   // кіші MTU болса 2 Гц
  if (millis() - telMs >= telPeriod) {                                     // телеметрия 5 Гц
    telMs = millis();
    bool ser = millis() - serialLinkMs < 10000;
    if (mqttOk || ser || bleConn) {
      bool full = (telCnt++ % 5) == 0;                                     // баптаулар 1 с сайын
      int n = buildTel(telBuf, sizeof telBuf - 2, full || ser || mqttOk);
#if USE_WIFI
      if (mqttOk) mqtt.publish(tTel.c_str(), (const uint8_t*)telBuf, n, false);
#endif
      if (ser) { Serial.print('@'); Serial.println(telBuf); }
      if (bleConn) { telBuf[n] = '\n'; bleSend(telBuf, n + 1); telBuf[n] = 0; }
    }
  }
  static uint32_t mapMs = 0;
  uint32_t mapPeriod = (mode == EXPLORE || mode == AUTO) ? 1000 : 2500;
  if (!cfg.link && bleConn && bleChunk() < 100) mapPeriod = 5000;
  if (millis() - mapMs >= mapPeriod) {                                     // карта 1 с сайын
    mapMs = millis();
    bool ser = millis() - serialLinkMs < 10000;
    if (mqttOk || ser || bleConn) {
      int n = buildMap(mapBuf, sizeof mapBuf - 2);
      if (n > 0) {
#if USE_WIFI
        if (mqttOk) mqtt.publish(("atu-v15/" + robotId + "/map").c_str(), (const uint8_t*)mapBuf, n, false);
#endif
        if (ser) { Serial.print('@'); Serial.println(mapBuf); }
        if (bleConn) { mapBuf[n] = '\n'; bleSend(mapBuf, n + 1); mapBuf[n] = 0; }
      }
    }
  }
  delay(1);
}
