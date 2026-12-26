/*
 * EE 423 - Tek ESP32 DevKit V1 Motor + RGB Lazer Projeksiyon (Wi-Fi'siz Surum)
 * Pinler   : Ortak EN=D4 | X: STEP=D22, DIR=D23 (1/2 adim: sadece M0 takili)
 *            Y: STEP=RX2(16), DIR=TX2(17) (1/32 adim: M0+M1+M2 takili)
 *            Lazerler: R=D18, G=D19, B=D21 (2N2222A low-side, 150 ohm baz direnci)
 * Besleme  : Motorlar 20V DC | Lojik ESP32 3.3V | Lazerler Harici 5V (>=2-3A) | Ortak GND
 * Seri Port: 115200 baud | Line Ending: Newline (veya Both NL & CR)
 * Uyum     : Arduino-ESP32 2.x, 3.x ve 4.x (harici kutuphane gerektirmez)
 */

#include <Arduino.h>
#include "soc/gpio_struct.h"

#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define ESP32_CORE_V3 1
#else
  #define ESP32_CORE_V3 0
#endif

// ===================== PIN TANIMLARI (ESP32 DevKit V1) =====================
const int EN_PIN     = 4;   // D4  -> Ortak EN (LOW = aktif/kilitli, HIGH = serbest)
const int X_STEP_PIN = 22;  // D22 -> X-DRV8825 STEP (Poligon ayna)
const int X_DIR_PIN  = 23;  // D23 -> X-DRV8825 DIR
const int Y_STEP_PIN = 16;  // RX2 -> Y-DRV8825 STEP (Salinim aynasi)
const int Y_DIR_PIN  = 17;  // TX2 -> Y-DRV8825 DIR

const int PIN_R      = 18;  // D18 -> Kirmizi lazer (Q1)
const int PIN_G      = 19;  // D19 -> Yesil lazer   (Q2)
const int PIN_B      = 21;  // D21 -> Mavi lazer    (Q3)

// ===================== X EKSENI AYARLARI (1/2 Adim: Sadece M0 Takili) =====================
const uint16_t X_MICROSTEP   = 2;
const uint16_t X_TOGGLE_TUR  = 400 * X_MICROSTEP; // 400 adim/tur = 800 toggle/tur
const uint16_t X_MIN_RPM_X10 = 200;               // 20.0 RPM yumusak kalkis
const uint16_t X_MAX_RPM_X10 = 35000;             // 3500.0 RPM tavan

volatile uint16_t xHedefRpmX10  = 19000;          // Varsayilan 1900 RPM (20V icin)
volatile uint16_t xMevcutRpmX10 = X_MIN_RPM_X10;
volatile bool     xCalisiyor    = false;
bool              xYavasRampa   = false;
bool              xHedefBildi   = false;
unsigned long     sonRampaMs    = 0;

uint16_t          AYNA_TETIK[6];
volatile uint16_t xToggleSayac  = 0;
volatile uint8_t  aynaNo        = 0;
volatile bool     xStepState    = false;

// ===================== Y EKSENI AYARLARI (1/32 Adim, 40 kHz Sabit Tick) =====================
const uint16_t Y_MAX_RAMPA = 32;
volatile uint16_t yRampaTablo[Y_MAX_RAMPA];
volatile uint16_t yRampaLen    = 20;
volatile uint16_t yNormalTicks = 8;
volatile uint16_t yAktifTicks  = 8;
volatile uint16_t yTickKalan   = 8;
volatile uint16_t yHedefAdim   = 120;
volatile uint16_t yKonum       = 0;
volatile bool     yYon         = false;
volatile bool     yStepState   = false;
volatile bool     yYumusak     = true;
volatile bool     yCalisiyor   = false;
uint16_t          yAdimHz      = 2500;

// ===================== DAHILI SENKRON DEGISKENLERI =====================
volatile bool     vsyncActive   = false;
volatile bool     hsyncPending  = false;
volatile uint32_t lastHsyncUs   = 0;
volatile int      lineCounter   = 0;
volatile int      currentLine   = 0;
volatile int      linesPerFrame = 7;
volatile uint32_t frameCounter  = 0;

hw_timer_t* xTimer = nullptr;
hw_timer_t* yTimer = nullptr;

// ===================== LAZER PWM & 6 KADEMELI GUC AYARI (0..5) =====================
uint32_t laserPwmFreq = 40000; // 40 kHz (25 us periyot -> 45 us pikselde titreme yapmaz)
const uint8_t LASER_PWM_RES = 8;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 4)
  const uint32_t PWM_FULL = (1UL << LASER_PWM_RES);       // 256 (Core 4.x)
#else
  const uint32_t PWM_FULL = (1UL << LASER_PWM_RES) - 1UL; // 255 (Core 2.x / 3.x)
#endif

// 0=Kapali, 1=%20, 2=%40, 3=%60, 4=%80, 5=%100 (6 ayar)
const uint8_t POWER_LUT[6] = {0, 51, 102, 153, 204, 255};

uint8_t lvlR    = 5;    // 0..5
uint8_t lvlG    = 5;    // 0..5
uint8_t lvlB    = 0;    // Guvenlik icin acilista kapali (komutla 1..5 ver)
uint8_t maxPwmR = 255;  // Optik guc esitleme tavani (0..255)
uint8_t maxPwmG = 255;
uint8_t maxPwmB = 255;

uint32_t lastDutyR = 9999;
uint32_t lastDutyG = 9999;
uint32_t lastDutyB = 9999;

enum LaserMode {
  MODE_OFF = 0,
  MODE_BEAM,      // Sabit lazer (hizalama, guc olcumu veya kesintisiz tarama kutusu)
  MODE_TEXT,      // Yazi projeksiyonu (X + Y senkron)
  MODE_PATTERN    // Cerceve + X test deseni (X + Y senkron)
};
LaserMode laserMode = MODE_TEXT;

// ===================== YAZI & PROJEKSIYON AYARLARI =====================
String metin       = "EE 423";
int    xOffsetUs   = 1000;
int    pixelUs     = 45;
int    visibleCols = 42;
bool   scrollOn    = false;
bool   mirrorX     = false;
bool   flipY       = false;

const int MAX_COLS = 240;
uint8_t frameBuf[7][MAX_COLS];
int     totalCols = 6;

// ===================== 30 SN TEST & DEMO PRATIGI DURUMLARI =====================
enum RunState {
  RUN_MANUAL = 0,
  RUN_TEST30,
  RUN_DEMO
};
RunState      runState     = RUN_MANUAL;
unsigned long modeStartMs  = 0;
int           lastStageId  = -1;
int           lastSecPrint = -1;
String        savedMetin   = "EE 423";
bool          savedScroll  = false;
String        rxBuf        = "";

// ===================== 5x7 FONT TABLOSU =====================
struct Glyph { char ch; uint8_t col[5]; };
const Glyph FONT[] = {
  {' ', {0x00,0x00,0x00,0x00,0x00}}, {'!', {0x00,0x00,0x5F,0x00,0x00}},
  {'-', {0x08,0x08,0x08,0x08,0x08}}, {'.', {0x00,0x60,0x60,0x00,0x00}},
  {'0', {0x3E,0x51,0x49,0x45,0x3E}}, {'1', {0x00,0x42,0x7F,0x40,0x00}},
  {'2', {0x42,0x61,0x51,0x49,0x46}}, {'3', {0x21,0x41,0x45,0x4B,0x31}},
  {'4', {0x18,0x14,0x12,0x7F,0x10}}, {'5', {0x27,0x45,0x45,0x45,0x39}},
  {'6', {0x3C,0x4A,0x49,0x49,0x30}}, {'7', {0x01,0x71,0x09,0x05,0x03}},
  {'8', {0x36,0x49,0x49,0x49,0x36}}, {'9', {0x06,0x49,0x49,0x29,0x1E}},
  {'A', {0x7C,0x12,0x11,0x12,0x7C}}, {'B', {0x7F,0x49,0x49,0x49,0x36}},
  {'C', {0x3E,0x41,0x41,0x41,0x22}}, {'D', {0x7F,0x41,0x41,0x22,0x1C}},
  {'E', {0x7F,0x49,0x49,0x49,0x41}}, {'F', {0x7F,0x09,0x09,0x09,0x01}},
  {'G', {0x3E,0x41,0x49,0x49,0x7A}}, {'H', {0x7F,0x08,0x08,0x08,0x7F}},
  {'I', {0x00,0x41,0x7F,0x41,0x00}}, {'J', {0x20,0x40,0x41,0x3F,0x01}},
  {'K', {0x7F,0x08,0x14,0x22,0x41}}, {'L', {0x7F,0x40,0x40,0x40,0x40}},
  {'M', {0x7F,0x02,0x0C,0x02,0x7F}}, {'N', {0x7F,0x04,0x08,0x10,0x7F}},
  {'O', {0x3E,0x41,0x41,0x41,0x3E}}, {'P', {0x7F,0x09,0x09,0x09,0x06}},
  {'Q', {0x3E,0x41,0x51,0x21,0x5E}}, {'R', {0x7F,0x09,0x19,0x29,0x46}},
  {'S', {0x46,0x49,0x49,0x49,0x31}}, {'T', {0x01,0x01,0x7F,0x01,0x01}},
  {'U', {0x3F,0x40,0x40,0x40,0x3F}}, {'V', {0x1F,0x20,0x40,0x20,0x1F}},
  {'W', {0x3F,0x40,0x38,0x40,0x3F}}, {'X', {0x63,0x14,0x08,0x14,0x63}},
  {'Y', {0x07,0x08,0x70,0x08,0x07}}, {'Z', {0x61,0x51,0x49,0x45,0x43}}
};
const int FONT_COUNT = sizeof(FONT) / sizeof(FONT[0]);

// ===================== HIZLI MOTOR PIN KONTROLU (IRAM-GUVENLI) =====================
IRAM_ATTR inline void fastPin(int pin, bool high) {
  if (high) GPIO.out_w1ts = (1UL << pin);
  else      GPIO.out_w1tc = (1UL << pin);
}

void enGuncelle() {
  digitalWrite(EN_PIN, (xCalisiyor || yCalisiyor) ? LOW : HIGH);
}

// ===================== LAZER DONANIMSAL PWM KONTROLU =====================
uint32_t calcDuty(uint8_t level, uint8_t maxPwm) {
  if (level == 0 || maxPwm == 0) return 0;
  if (level > 5) level = 5;
  uint32_t scaled255 = ((uint32_t)POWER_LUT[level] * (uint32_t)maxPwm) / 255UL;
  if (scaled255 >= 255UL) return PWM_FULL;
  return (scaled255 * PWM_FULL) / 255UL;
}

void writeLaserDuty(uint8_t pin, uint8_t ch, uint32_t duty, uint32_t& cached) {
  if (duty == cached) return;
  cached = duty;
#if ESP32_CORE_V3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void initLaserPwm(uint32_t freqHz) {
  laserPwmFreq = constrain(freqHz, 1000UL, 150000UL);
#if ESP32_CORE_V3
  ledcDetach(PIN_R); ledcDetach(PIN_G); ledcDetach(PIN_B);
  ledcAttach(PIN_R, laserPwmFreq, LASER_PWM_RES);
  ledcAttach(PIN_G, laserPwmFreq, LASER_PWM_RES);
  ledcAttach(PIN_B, laserPwmFreq, LASER_PWM_RES);
#else
  ledcSetup(0, laserPwmFreq, LASER_PWM_RES); ledcAttachPin(PIN_R, 0);
  ledcSetup(1, laserPwmFreq, LASER_PWM_RES); ledcAttachPin(PIN_G, 1);
  ledcSetup(2, laserPwmFreq, LASER_PWM_RES); ledcAttachPin(PIN_B, 2);
#endif
  lastDutyR = lastDutyG = lastDutyB = 9999;
  writeLaserDuty(PIN_R, 0, 0, lastDutyR);
  writeLaserDuty(PIN_G, 1, 0, lastDutyG);
  writeLaserDuty(PIN_B, 2, 0, lastDutyB);
}

inline void lasersOff() {
  writeLaserDuty(PIN_R, 0, 0, lastDutyR);
  writeLaserDuty(PIN_G, 1, 0, lastDutyG);
  writeLaserDuty(PIN_B, 2, 0, lastDutyB);
}

inline void lasersSet(bool on) {
  if (!on) {
    lasersOff();
    return;
  }
  writeLaserDuty(PIN_R, 0, calcDuty(lvlR, maxPwmR), lastDutyR);
  writeLaserDuty(PIN_G, 1, calcDuty(lvlG, maxPwmG), lastDutyG);
  writeLaserDuty(PIN_B, 2, calcDuty(lvlB, maxPwmB), lastDutyB);
}

// ===================== X TIMER ISR (4 MHz Saat + Dahili HSYNC) =====================
void IRAM_ATTR onXTimer() {
  if (!xCalisiyor) return;

  xStepState = !xStepState;
  fastPin(X_STEP_PIN, xStepState);

  if (xToggleSayac == AYNA_TETIK[aynaNo]) {
    lastHsyncUs = micros();
    if (vsyncActive) {
      currentLine = lineCounter;
      lineCounter++;
      hsyncPending = true;
    }
    aynaNo++;
    if (aynaNo >= 6) aynaNo = 0;
  }

  xToggleSayac++;
  if (xToggleSayac >= X_TOGGLE_TUR) xToggleSayac = 0;
}

// ===================== Y TIMER ISR (25 us Sabit Tick + Yumusak Donus + VSYNC) =====================
void IRAM_ATTR onYTimer() {
  if (!yCalisiyor) return;

  if (yTickKalan > 1) {
    yTickKalan--;
    return;
  }

  yStepState = !yStepState;
  fastPin(Y_STEP_PIN, yStepState);

  if (!yStepState) {
    yKonum++;
    if (yKonum >= yHedefAdim) {
      yKonum = 0;
      yYon = !yYon;
      fastPin(Y_DIR_PIN, yYon);
      if (yYon) {
        vsyncActive  = false;
        hsyncPending = false;
      } else {
        if (lineCounter >= 4) linesPerFrame = lineCounter;
        lineCounter  = 0;
        hsyncPending = false;
        vsyncActive  = true;
        frameCounter++;
      }
    }

    if (yYumusak) {
      uint16_t kalan = yHedefAdim - yKonum;
      uint16_t d = (yKonum < kalan) ? yKonum : kalan;
      yAktifTicks = (d < yRampaLen) ? yRampaTablo[d] : yNormalTicks;
    } else {
      yAktifTicks = yNormalTicks;
    }
  }

  yTickKalan = yAktifTicks;
}

// ===================== MOTOR KONTROL FONKSIYONLARI =====================
uint64_t rpmX10ToTicks(uint16_t rpmX10) {
  if (rpmX10 < X_MIN_RPM_X10) rpmX10 = X_MIN_RPM_X10;
  uint64_t ticks = 6000000ULL / ((uint64_t)rpmX10 * (uint64_t)X_MICROSTEP);
  if (ticks < 16) ticks = 16; // Min 4 us yarim periyot (DRV8825 guvenli sinir)
  return ticks;
}

void xTimerSetTicks(uint64_t ticks) {
#if ESP32_CORE_V3
  timerAlarm(xTimer, ticks, true, 0);
  if (timerRead(xTimer) >= ticks) timerWrite(xTimer, 0);
#else
  timerAlarmWrite(xTimer, ticks, true);
  if (timerRead(xTimer) >= ticks) timerWrite(xTimer, 0);
#endif
}

void xBaslat() {
  if (xCalisiyor) return;
  xMevcutRpmX10 = X_MIN_RPM_X10;
  xHedefBildi   = false;
  xToggleSayac  = 0;
  aynaNo        = 0;
  xStepState    = false;
  fastPin(X_STEP_PIN, false);
  fastPin(X_DIR_PIN, true);

  digitalWrite(EN_PIN, LOW);
  delay(250); // Bobinler kilitlensin

  timerWrite(xTimer, 0);
  xTimerSetTicks(rpmX10ToTicks(xMevcutRpmX10));
  xCalisiyor = true;
#if ESP32_CORE_V3
  timerStart(xTimer);
#else
  timerAlarmEnable(xTimer);
#endif
  sonRampaMs = millis();
  Serial.printf("[X] Basladi (20 -> %u RPM)\n", xHedefRpmX10 / 10);
}

void xDurdur() {
  xCalisiyor = false;
#if ESP32_CORE_V3
  timerStop(xTimer);
#else
  timerAlarmDisable(xTimer);
#endif
  fastPin(X_STEP_PIN, false);
  lasersOff();
  enGuncelle();
  Serial.println("[X] Durdu");
}

void yTabloGuncelle() {
  uint16_t len = yHedefAdim / 4;
  if (len > Y_MAX_RAMPA) len = Y_MAX_RAMPA;
  if (len < 4) len = 4;

  uint16_t normalT = 20000UL / yAdimHz;
  if (normalT < 2) normalT = 2;

  uint16_t minHz = yAdimHz / 3;
  if (minHz < 400) minHz = 400;
  if (minHz > yAdimHz) minHz = yAdimHz;

  uint16_t temp[Y_MAX_RAMPA];
  for (uint16_t i = 0; i < len; i++) {
    uint32_t hz = minHz + ((uint32_t)(yAdimHz - minHz) * (i + 1)) / len;
    uint16_t t = 20000UL / hz;
    if (t < normalT) t = normalT;
    temp[i] = t;
  }

  yNormalTicks = normalT;
  yRampaLen    = len;
  for (uint16_t i = 0; i < len; i++) yRampaTablo[i] = temp[i];
}

void yBaslat() {
  if (yCalisiyor) return;
  yTabloGuncelle();
  digitalWrite(EN_PIN, LOW);
  yKonum      = 0;
  yYon        = false;
  yStepState  = false;
  yAktifTicks = yYumusak ? yRampaTablo[0] : yNormalTicks;
  yTickKalan  = yAktifTicks;
  lineCounter = 0;
  vsyncActive = true;
  fastPin(Y_STEP_PIN, false);
  fastPin(Y_DIR_PIN, false);
  yCalisiyor  = true;
  Serial.printf("[Y] Basladi (%u Hz, aci=%u)\n", yAdimHz, yHedefAdim);
}

void yDurdur() {
  yCalisiyor   = false;
  vsyncActive  = false;
  hsyncPending = false;
  fastPin(Y_STEP_PIN, false);
  lasersOff();
  enGuncelle();
  Serial.println("[Y] Durdu");
}

void xHedefVer(uint16_t rpm) {
  uint32_t yeni = (uint32_t)rpm * 10UL;
  if (yeni < X_MIN_RPM_X10) yeni = X_MIN_RPM_X10;
  if (yeni > X_MAX_RPM_X10) yeni = X_MAX_RPM_X10;
  xHedefRpmX10 = (uint16_t)yeni;
  xHedefBildi  = false;
  Serial.printf("[X] Hedef RPM -> %u\n", xHedefRpmX10 / 10);
}

void xRampaGuncelle() {
  if (!xCalisiyor) return;
  if (xMevcutRpmX10 == xHedefRpmX10) {
    if (!xHedefBildi) {
      xHedefBildi = true;
      Serial.printf("[X] Hedef hiza ulasti: %u RPM\n", xMevcutRpmX10 / 10);
    }
    return;
  }
  unsigned long simdi = millis();
  if ((simdi - sonRampaMs) < 5) return;
  sonRampaMs = simdi;

  uint16_t adimX10;
  if (xMevcutRpmX10 < 2500)       adimX10 = xYavasRampa ? 3 : 6;
  else if (xMevcutRpmX10 < 9000)  adimX10 = xYavasRampa ? 6 : 12;
  else if (xMevcutRpmX10 < 15000) adimX10 = xYavasRampa ? 4 : 8;
  else if (xMevcutRpmX10 < 18000) adimX10 = xYavasRampa ? 2 : 4;
  else                            adimX10 = xYavasRampa ? 1 : 2;

  if (xMevcutRpmX10 < xHedefRpmX10) {
    uint32_t sonraki = (uint32_t)xMevcutRpmX10 + adimX10;
    xMevcutRpmX10 = (sonraki > xHedefRpmX10) ? xHedefRpmX10 : (uint16_t)sonraki;
  } else {
    uint16_t inis = adimX10 * 2;
    xMevcutRpmX10 = (xMevcutRpmX10 > xHedefRpmX10 + inis) ? (xMevcutRpmX10 - inis) : xHedefRpmX10;
  }

  xTimerSetTicks(rpmX10ToTicks(xMevcutRpmX10));
}

// ===================== METIN VE DESEN OLUSTURMA =====================
String temizle(String s) {
  s.replace("ç", "C"); s.replace("Ç", "C");
  s.replace("ğ", "G"); s.replace("Ğ", "G");
  s.replace("ı", "I"); s.replace("İ", "I");
  s.replace("ö", "O"); s.replace("Ö", "O");
  s.replace("ş", "S"); s.replace("Ş", "S");
  s.replace("ü", "U"); s.replace("Ü", "U");
  s.toUpperCase();
  return s;
}

void metniCizimBellegineYaz(String raw) {
  String s = temizle(raw);
  if (s.length() == 0) s = "A";
  memset(frameBuf, 0, sizeof(frameBuf));

  int colIdx = 0;
  for (int i = 0; i < (int)s.length() && colIdx + 6 <= MAX_COLS; i++) {
    char c = s[i];
    int gIdx = 0;
    for (int j = 0; j < FONT_COUNT; j++) {
      if (FONT[j].ch == c) { gIdx = j; break; }
    }
    for (int x = 0; x < 5; x++) {
      uint8_t bits = FONT[gIdx].col[x];
      for (int y = 0; y < 7; y++) {
        frameBuf[y][colIdx] = (bits & (1 << y)) ? 1 : 0;
      }
      colIdx++;
    }
    colIdx++;
  }
  totalCols = colIdx;
}

// Cerceve + X test deseni (7 satir x visibleCols sutun)
inline bool patternPixel(int row, int col, int cols) {
  if (row == 0 || row == 6 || col == 0 || col == cols - 1) return true;
  int d1 = (row * (cols - 1)) / 6;
  int d2 = (cols - 1) - d1;
  return (abs(col - d1) <= 1) || (abs(col - d2) <= 1);
}

// ===================== 30 SN TEST & DEMO PRATIGI =====================
void acilDurdur() {
  runState  = RUN_MANUAL;
  laserMode = MODE_OFF;
  lasersOff();
  xDurdur();
  yDurdur();
  Serial.println("!!! ACIL DURDURMA: Motorlar ve lazerler kapatildi !!!");
}

void test30Baslat() {
  savedMetin   = metin;
  savedScroll  = scrollOn;
  runState     = RUN_TEST30;
  modeStartMs  = millis();
  lastStageId  = -1;
  lastSecPrint = -1;
  Serial.println("\n==========================================");
  Serial.println("[TEST30] 30 saniyelik tam sistem testi basladi!");
  Serial.println("  0-15 sn : R, G, B 1->5 guc kademeleri + X/Y tarama");
  Serial.println(" 15-22 sn : RGB renk karisimlari + desen");
  Serial.println(" 22-30 sn : Yazi projeksiyonu | Durdurmak icin: 's'");
  Serial.println("==========================================");
  xBaslat();
  yBaslat();
}

void demoBaslat() {
  savedMetin  = metin;
  savedScroll = scrollOn;
  runState    = RUN_DEMO;
  modeStartMs = millis();
  lastStageId = -1;
  Serial.println("\n==========================================");
  Serial.println("[DEMO] Demo pratigi basladi (durdurmak icin 's' veya 'demo')");
  Serial.println("==========================================");
  xBaslat();
  yBaslat();
}

void otomatikModGuncelle() {
  if (runState == RUN_MANUAL) return;

  unsigned long elapsedMs = millis() - modeStartMs;

  if (runState == RUN_TEST30) {
    if (elapsedMs >= 30000UL) {
      metin    = savedMetin;
      scrollOn = savedScroll;
      metniCizimBellegineYaz(metin);
      acilDurdur();
      Serial.println("[TEST30] 30 sn tamamlandi, sistem guvenli sekilde durduruldu.");
      return;
    }

    int sec = (int)(elapsedMs / 1000UL);
    int stage = sec; // Her saniye 1 adim (0..29)

    if (stage != lastStageId) {
      lastStageId = stage;

      if (sec < 5) {
        // 0..4 sn: Kirmizi 1 -> 5
        laserMode = MODE_BEAM;
        lvlR = (uint8_t)(sec + 1); lvlG = 0; lvlB = 0;
        Serial.printf("[TEST30 %02d/30s] KIRMIZI guc %u/5 (X=%u RPM)\n", sec + 1, lvlR, xMevcutRpmX10 / 10);
      } else if (sec < 10) {
        // 5..9 sn: Yesil 1 -> 5
        laserMode = MODE_BEAM;
        lvlR = 0; lvlG = (uint8_t)(sec - 4); lvlB = 0;
        Serial.printf("[TEST30 %02d/30s] YESIL guc %u/5 (X=%u RPM)\n", sec + 1, lvlG, xMevcutRpmX10 / 10);
      } else if (sec < 15) {
        // 10..14 sn: Mavi 1 -> 5
        laserMode = MODE_BEAM;
        lvlR = 0; lvlG = 0; lvlB = (uint8_t)(sec - 9);
        Serial.printf("[TEST30 %02d/30s] MAVI guc %u/5 (X=%u RPM)\n", sec + 1, lvlB, xMevcutRpmX10 / 10);
      } else if (sec < 22) {
        // 15..21 sn: Renk karisimlari + cerceve/X deseni
        const uint8_t mixes[7][3] = {
          {5, 5, 0}, // Sari
          {0, 5, 5}, // Cyan
          {5, 0, 5}, // Magenta
          {5, 5, 5}, // Beyaz
          {5, 2, 0}, // Turuncu
          {3, 0, 5}, // Mor
          {5, 5, 5}  // Beyaz
        };
        const char* mixNames[7] = {"SARI", "CYAN", "MAGENTA", "BEYAZ", "TURUNCU", "MOR", "BEYAZ"};
        int m = sec - 15;
        laserMode = (m >= 4) ? MODE_PATTERN : MODE_BEAM;
        lvlR = mixes[m][0]; lvlG = mixes[m][1]; lvlB = mixes[m][2];
        Serial.printf("[TEST30 %02d/30s] KARISIM: %s (%u,%u,%u) %s\n",
                      sec + 1, mixNames[m], lvlR, lvlG, lvlB,
                      (laserMode == MODE_PATTERN) ? "[DESEN]" : "[KUTU]");
      } else {
        // 22..29 sn: Yazi projeksiyonu + renk gecisi
        const uint8_t txtColors[4][3] = {
          {5, 0, 0}, {0, 5, 0}, {5, 5, 0}, {5, 5, 5}
        };
        int idx = ((sec - 22) / 2) % 4;
        if (sec == 22) {
          scrollOn = false;
          metniCizimBellegineYaz(metin);
        }
        laserMode = MODE_TEXT;
        lvlR = txtColors[idx][0]; lvlG = txtColors[idx][1]; lvlB = txtColors[idx][2];
        if ((sec - 22) % 2 == 0) {
          Serial.printf("[TEST30 %02d/30s] YAZI '%s' RGB=(%u,%u,%u)\n",
                        sec + 1, metin.c_str(), lvlR, lvlG, lvlB);
        }
      }
    }
    return;
  }

  // --- RUN_DEMO: 26 saniyelik kesintisiz sunum dongusu ---
  unsigned long cycleSec = (elapsedMs / 1000UL) % 26UL;
  int stage = (int)cycleSec;
  if (stage == lastStageId) return;
  lastStageId = stage;

  if (cycleSec < 6) {
    // 0..5 sn: R, G, B, Beyaz kademeli parlaklik
    const uint8_t c[6][3] = {
      {2,0,0}, {5,0,0}, {0,2,0}, {0,5,0}, {0,0,5}, {5,5,5}
    };
    laserMode = MODE_BEAM;
    lvlR = c[cycleSec][0]; lvlG = c[cycleSec][1]; lvlB = c[cycleSec][2];
    if (cycleSec == 0) Serial.println("[DEMO Sahne 1] RGB + Beyaz Parlaklik Kademeleri");
  } else if (cycleSec < 12) {
    // 6..11 sn: Sabit metin projeksiyonu
    if (cycleSec == 6) {
      scrollOn = false;
      metniCizimBellegineYaz(savedMetin);
      Serial.printf("[DEMO Sahne 2] Sabit Yazi: '%s'\n", savedMetin.c_str());
    }
    const uint8_t c[3][3] = {{5,5,0}, {0,5,5}, {5,5,5}};
    int k = ((int)(cycleSec - 6) / 2) % 3;
    laserMode = MODE_TEXT;
    lvlR = c[k][0]; lvlG = c[k][1]; lvlB = c[k][2];
  } else if (cycleSec < 20) {
    // 12..19 sn: Kayan yazi + renk degisimi
    if (cycleSec == 12) {
      scrollOn = true;
      metniCizimBellegineYaz("MERHABA " + savedMetin);
      Serial.println("[DEMO Sahne 3] Kayan Yazi (RGB Dongu)");
    }
    const uint8_t c[4][3] = {{5,0,0}, {0,5,0}, {5,0,5}, {5,5,5}};
    int k = ((int)(cycleSec - 12) / 2) % 4;
    laserMode = MODE_TEXT;
    lvlR = c[k][0]; lvlG = c[k][1]; lvlB = c[k][2];
  } else {
    // 20..25 sn: Cerceve + X test deseni
    if (cycleSec == 20) Serial.println("[DEMO Sahne 4] Cerceve + X Desen Tarama");
    const uint8_t c[3][3] = {{0,5,0}, {5,0,5}, {5,5,5}};
    int k = ((int)(cycleSec - 20) / 2) % 3;
    laserMode = MODE_PATTERN;
    lvlR = c[k][0]; lvlG = c[k][1]; lvlB = c[k][2];
  }
}

// ===================== SERI PORT ARAYUZU =====================
const char* modeName(LaserMode m) {
  switch (m) {
    case MODE_OFF:     return "KAPALI";
    case MODE_BEAM:    return "SABIT (BEAM)";
    case MODE_TEXT:    return "YAZI (TEXT)";
    case MODE_PATTERN: return "DESEN (PAT)";
    default:           return "?";
  }
}

void durumYazdir() {
  Serial.println("\n========== SISTEM DURUMU ==========");
  Serial.printf("  Durum  : %s | Lazer Modu: %s\n",
                (runState == RUN_TEST30) ? "TEST30" : (runState == RUN_DEMO ? "DEMO" : "MANUEL"),
                modeName(laserMode));
  Serial.printf("  X Motor: %s | %u / %u RPM | Rampa: %s\n",
                xCalisiyor ? "AKTIF" : "DURDU", xMevcutRpmX10 / 10, xHedefRpmX10 / 10,
                xYavasRampa ? "YAVAS" : "NORMAL");
  Serial.printf("  Y Motor: %s | %u Hz | Aci: %u | Yumusak: %s | Cizgi/Kare: %d\n",
                yCalisiyor ? "AKTIF" : "DURDU", yAdimHz, yHedefAdim,
                yYumusak ? "ACIK" : "KAPALI", linesPerFrame);
  Serial.printf("  Lazer  : R=%u/5  G=%u/5  B=%u/5  | MaxPWM=(%u,%u,%u) | PWM=%lu Hz\n",
                lvlR, lvlG, lvlB, maxPwmR, maxPwmG, maxPwmB, (unsigned long)laserPwmFreq);
  Serial.printf("  Yazi   : '%s' | Offset=%d us | Piksel=%d us | Kayan=%d | mx=%d fy=%d\n",
                metin.c_str(), xOffsetUs, pixelUs, scrollOn, mirrorX, flipY);
  Serial.println("===================================");
}

void yardimYazdir() {
  Serial.println("\n================ KOMUTLAR (115200 + Newline) ================");
  Serial.println("  go / s          -> X+Y baslat / ACIL DURDUR (her seyi kapatir)");
  Serial.println("  test30          -> 30 sn tam sistem testi (motor + RGB 1..5 + yazi)");
  Serial.println("  demo            -> Demo pratigi ac/kapa (surekli sunum dongusu)");
  Serial.println("  x / y           -> X veya Y motorunu tek tek ac/kapa");
  Serial.println("  rpm N           -> X hedef RPM (orn: 'rpm 1900', 'rpm 2200') | rampa");
  Serial.println("  yhz N / yaci N  -> Y hiz (400..8000) / Y aci (20..600) | yyum");
  Serial.println("  r N / g N / b N -> Lazer guc ayari 0..5 (0=kapali, 5=%100)");
  Serial.println("  rgb R G B       -> 3 lazeri tek seferde ayarla (orn: 'rgb 5 3 0')");
  Serial.println("  max R G B       -> Kanal ust PWM tavani 0..255 (guc esitleme)");
  Serial.println("  pwmfreq N       -> PWM frekansi Hz (varsayilan 40000)");
  Serial.println("  beam/text/pat/loff -> Sabit lazer / Yazi / Desen / Lazer kapat");
  Serial.println("  txt METIN       -> Yazi degistir (orn: 'txt EE 423') | scroll");
  Serial.println("  off N / pw N    -> Yatay ofset us (1000) / piksel genisligi us (45)");
  Serial.println("  mx / fy         -> X aynala / Y tersle | st -> Durum | h -> Yardim");
  Serial.println("=============================================================");
}

void komutIsle(String raw) {
  raw.trim();
  if (raw.length() == 0) return;

  String cmd = raw;
  cmd.toLowerCase();

  int a = 0, b = 0, c = 0;
  long lv = 0;

  if (cmd == "s" || cmd == "stop") {
    acilDurdur();
  } else if (cmd == "h" || cmd == "help") {
    yardimYazdir();
  } else if (cmd == "st" || cmd == "p") {
    durumYazdir();
  } else if (cmd == "go") {
    runState = RUN_MANUAL;
    xBaslat();
    yBaslat();
    if (laserMode == MODE_OFF) laserMode = MODE_TEXT;
  } else if (cmd == "test30") {
    test30Baslat();
  } else if (cmd == "demo") {
    if (runState == RUN_DEMO) {
      metin    = savedMetin;
      scrollOn = savedScroll;
      metniCizimBellegineYaz(metin);
      acilDurdur();
    } else {
      demoBaslat();
    }
  } else if (cmd == "x") {
    if (xCalisiyor) xDurdur(); else xBaslat();
  } else if (cmd == "y") {
    if (yCalisiyor) yDurdur(); else yBaslat();
  } else if (cmd.startsWith("rpm ") && sscanf(cmd.c_str(), "rpm %d", &a) == 1) {
    xHedefVer((uint16_t)constrain(a, 20, 3500));
  } else if (cmd == "rampa") {
    xYavasRampa = !xYavasRampa;
    Serial.printf("[X] Rampa: %s\n", xYavasRampa ? "YAVAS" : "NORMAL");
  } else if (cmd.startsWith("yhz ") && sscanf(cmd.c_str(), "yhz %d", &a) == 1) {
    yAdimHz = (uint16_t)constrain(a, 400, 8000);
    yTabloGuncelle();
    Serial.printf("[Y] Hiz -> %u Hz\n", yAdimHz);
  } else if (cmd.startsWith("yaci ") && sscanf(cmd.c_str(), "yaci %d", &a) == 1) {
    yHedefAdim = (uint16_t)constrain(a, 20, 600);
    yTabloGuncelle();
    Serial.printf("[Y] Aci -> %u adim\n", yHedefAdim);
  } else if (cmd == "yyum") {
    yYumusak = !yYumusak;
    Serial.printf("[Y] Yumusak donus: %s\n", yYumusak ? "ACIK" : "KAPALI");
  } else if (cmd.startsWith("r ") && sscanf(cmd.c_str(), "r %d", &a) == 1) {
    runState = RUN_MANUAL;
    lvlR = (uint8_t)constrain(a, 0, 5);
    Serial.printf("[LAZER] R=%u/5 (G=%u, B=%u)\n", lvlR, lvlG, lvlB);
  } else if (cmd.startsWith("g ") && sscanf(cmd.c_str(), "g %d", &a) == 1) {
    runState = RUN_MANUAL;
    lvlG = (uint8_t)constrain(a, 0, 5);
    Serial.printf("[LAZER] G=%u/5 (R=%u, B=%u)\n", lvlG, lvlR, lvlB);
  } else if (cmd.startsWith("b ") && sscanf(cmd.c_str(), "b %d", &a) == 1) {
    runState = RUN_MANUAL;
    lvlB = (uint8_t)constrain(a, 0, 5);
    Serial.printf("[LAZER] B=%u/5 (R=%u, G=%u)\n", lvlB, lvlR, lvlG);
  } else if (cmd.startsWith("rgb ") && sscanf(cmd.c_str(), "rgb %d %d %d", &a, &b, &c) == 3) {
    runState = RUN_MANUAL;
    lvlR = (uint8_t)constrain(a, 0, 5);
    lvlG = (uint8_t)constrain(b, 0, 5);
    lvlB = (uint8_t)constrain(c, 0, 5);
    Serial.printf("[LAZER] RGB=(%u, %u, %u) / 5\n", lvlR, lvlG, lvlB);
  } else if (cmd.startsWith("max ") && sscanf(cmd.c_str(), "max %d %d %d", &a, &b, &c) == 3) {
    maxPwmR = (uint8_t)constrain(a, 0, 255);
    maxPwmG = (uint8_t)constrain(b, 0, 255);
    maxPwmB = (uint8_t)constrain(c, 0, 255);
    lastDutyR = lastDutyG = lastDutyB = 9999;
    Serial.printf("[LAZER] MaxPWM=(%u, %u, %u)\n", maxPwmR, maxPwmG, maxPwmB);
  } else if (cmd.startsWith("pwmfreq ") && sscanf(cmd.c_str(), "pwmfreq %ld", &lv) == 1) {
    initLaserPwm((uint32_t)lv);
    Serial.printf("[LAZER] PWM Frekansi -> %lu Hz\n", (unsigned long)laserPwmFreq);
  } else if (cmd == "beam") {
    runState  = RUN_MANUAL;
    laserMode = MODE_BEAM;
    Serial.println("[MOD] SABIT LAZER (BEAM)");
  } else if (cmd == "text") {
    runState  = RUN_MANUAL;
    laserMode = MODE_TEXT;
    Serial.println("[MOD] YAZI PROJEKSIYONU (TEXT)");
  } else if (cmd == "pat") {
    runState  = RUN_MANUAL;
    laserMode = MODE_PATTERN;
    Serial.println("[MOD] CERCEVE + X DESENI (PAT)");
  } else if (cmd == "loff") {
    runState  = RUN_MANUAL;
    laserMode = MODE_OFF;
    lasersOff();
    Serial.println("[MOD] LAZERLER KAPALI (Motorlar bagimsiz)");
  } else if (cmd.startsWith("txt ")) {
    metin = raw.substring(4);
    metin.trim();
    if (metin.length() == 0) metin = "EE 423";
    savedMetin = metin;
    metniCizimBellegineYaz(metin);
    Serial.printf("[YAZI] '%s' (%d sutun)\n", metin.c_str(), totalCols);
  } else if (cmd == "scroll") {
    scrollOn = !scrollOn;
    savedScroll = scrollOn;
    Serial.printf("[YAZI] Kayan yazi: %s\n", scrollOn ? "ACIK" : "KAPALI");
  } else if (cmd.startsWith("off ") && sscanf(cmd.c_str(), "off %d", &a) == 1) {
    xOffsetUs = constrain(a, 50, 8000);
    Serial.printf("[AYAR] xOffset -> %d us\n", xOffsetUs);
  } else if (cmd.startsWith("pw ") && sscanf(cmd.c_str(), "pw %d", &a) == 1) {
    pixelUs = constrain(a, 10, 300);
    Serial.printf("[AYAR] pixelUs -> %d us\n", pixelUs);
  } else if (cmd == "mx") {
    mirrorX = !mirrorX;
    Serial.printf("[AYAR] X Aynala: %s\n", mirrorX ? "ACIK" : "KAPALI");
  } else if (cmd == "fy") {
    flipY = !flipY;
    Serial.printf("[AYAR] Y Tersle: %s\n", flipY ? "ACIK" : "KAPALI");
  } else {
    Serial.println("Bilinmeyen komut. Liste icin 'h' yaz.");
  }
}

void komutOku() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      String line = rxBuf;
      rxBuf = "";
      komutIsle(line);
    } else if (rxBuf.length() < 120) {
      rxBuf += c;
    }
  }
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  rxBuf.reserve(128);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH); // Acilista motorlar guvenli kapali
  pinMode(X_STEP_PIN, OUTPUT); pinMode(X_DIR_PIN, OUTPUT);
  pinMode(Y_STEP_PIN, OUTPUT); pinMode(Y_DIR_PIN, OUTPUT);
  fastPin(X_STEP_PIN, false);  fastPin(X_DIR_PIN, false);
  fastPin(Y_STEP_PIN, false);  fastPin(Y_DIR_PIN, false);

  initLaserPwm(laserPwmFreq);

  for (int i = 0; i < 6; i++) {
    AYNA_TETIK[i] = (uint16_t)(((uint32_t)i * X_TOGGLE_TUR + 3) / 6);
  }
  yTabloGuncelle();
  metniCizimBellegineYaz(metin);

#if ESP32_CORE_V3
  xTimer = timerBegin(4000000);
  timerAttachInterrupt(xTimer, &onXTimer);
  timerStop(xTimer);

  yTimer = timerBegin(1000000);
  timerAttachInterrupt(yTimer, &onYTimer);
  timerAlarm(yTimer, 25, true, 0);
#else
  xTimer = timerBegin(0, 20, true);
  timerAttachInterrupt(xTimer, &onXTimer, true);
  timerAlarmDisable(xTimer);

  yTimer = timerBegin(1, 80, true);
  timerAttachInterrupt(yTimer, &onYTimer, true);
  timerAlarmWrite(yTimer, 25, true);
  timerAlarmEnable(yTimer);
#endif

  delay(400);
  Serial.println("\n=== EE 423 RGB LAZER PROJEKTOR HAZIR (Wi-Fi'siz) ===");
  Serial.println("Hizli baslat: 'test30' (30 sn test) | 'demo' (sunum) | 'go' (X+Y) | 's' (DURDUR)");
  durumYazdir();
  yardimYazdir();
}

void loop() {
  komutOku();
  xRampaGuncelle();
  otomatikModGuncelle();

  if (laserMode == MODE_OFF) {
    lasersOff();
    return;
  }

  if (laserMode == MODE_BEAM) {
    lasersSet(true);
    return;
  }

  // MODE_TEXT veya MODE_PATTERN (X + Y senkron tarama)
  if (!xCalisiyor || !yCalisiyor || !vsyncActive) {
    lasersOff();
    return;
  }

  if (!hsyncPending) return;
  hsyncPending = false;

  uint32_t lineStart = lastHsyncUs;
  int ln    = currentLine;
  int totLn = (linesPerFrame < 7) ? 7 : linesPerFrame;

  int row = (ln * 7) / totLn;
  if (row >= 7) return;
  if (flipY) row = 6 - row;

  while ((uint32_t)(micros() - lineStart) < (uint32_t)xOffsetUs) {
    if (!vsyncActive) { lasersOff(); return; }
  }

  int drawCols  = (laserMode == MODE_PATTERN)
                    ? visibleCols
                    : (scrollOn ? visibleCols : ((totalCols < visibleCols) ? totalCols : visibleCols));
  int scrollLen = totalCols + 12;
  int startCol  = scrollOn ? ((int)((frameCounter / 2) % (uint32_t)scrollLen)) : 0;

  uint32_t pixelEnd = (uint32_t)xOffsetUs;
  for (int i = 0; i < drawCols; i++) {
    int c = mirrorX ? (drawCols - 1 - i) : i;
    bool on = false;

    if (laserMode == MODE_PATTERN) {
      on = patternPixel(row, c, drawCols);
    } else {
      int idx = scrollOn ? ((startCol + c) % scrollLen) : c;
      on = (idx < totalCols) && (frameBuf[row][idx] == 1);
    }

    lasersSet(on);
    pixelEnd += (uint32_t)pixelUs;
    while ((uint32_t)(micros() - lineStart) < pixelEnd) {
      if (!vsyncActive) { lasersOff(); return; }
    }
  }

  lasersOff();
}
