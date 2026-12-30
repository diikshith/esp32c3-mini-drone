// ============================================================================
//  TX1 ULTRA LR — MAX RANGE ESP-NOW TRANSMITTER + CLEAN HUD (for esp-fc)
//  Target: ESP32 (Arduino Core 2.x / 3.x)
//
//  IMPORTANT:
//  - USE_ESP_LR_MODE true  -> Requires custom LR build of esp-fc on the drone.
//  - USE_ESP_LR_MODE false -> Works with stock esp-fc (802.11b 1Mbps).
//
//  Controls:
//  - Hold ARM on Boot        : Stick Calibration Wizard (saved to flash)
//  - Tap ARM                 : Arm (throttle-safe) / Instant Disarm
//  - Hold ARM (when SAFE)    : Cycle HUD -> Flight / Channels / RF Diag
//  - Tap MODE                : Cycle Flight Mode -> ANGL / HORZ / ACRO
//  - Hold MODE (when SAFE)   : Cycle Rate Profile -> LO / MD / HI
//  - Hold ARM + MODE (SAFE)  : Reset Flight Timer
// ============================================================================

#include <Arduino.h>
#include <math.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <WifiEspNow.h>
#include "src/EspNowRcLink/Transmitter.h"

// -------------------- 1. RADIO & HARDWARE CONFIG ----------------------------
#define USE_ESP_LR_MODE      true    // true = WIFI_PROTOCOL_LR | false = 802.11b (stock esp-fc)
#define LINK_RATE_HZ         50      // 50 = Ultra Max Range | 100 = Fast Freestyle
#define FULL_STICK_THROTTLE  false   // false = spring-centered throttle (half stick)

#define USE_BUZZER           false
const int PIN_BUZZER       = 25;

const bool INVERT_THR      = false;
const bool INVERT_YAW      = false;
const bool INVERT_PIT      = false;
const bool INVERT_ROL      = false;

const int TRIM_ROLL_US     = 0;
const int TRIM_PITCH_US    = 0;
const int TRIM_YAW_US      = 0;

// Stick filtering & deadband
const int   ADC_OVERSAMPLE     = 4;
const int   CENTER_DEADBAND_MV = 22;
const int   THR_DEADBAND_MV    = 20;
const float ALPHA_SLOW         = 0.28f;
const float ALPHA_FAST         = 0.78f;
const float FAST_MOVE_MV       = 55.0f;

// Timing
const uint32_t RADIO_INTERVAL_MS = (1000 / LINK_RATE_HZ);
const uint32_t OLED_INTERVAL_MS  = 75;   // ~13 FPS (low I2C overhead)
const uint32_t DEBOUNCE_MS       = 35;
const uint32_t LONG_PRESS_MS     = 600;

// Pinout (ESP32 Transmitter)
const int PIN_THR          = 35;
const int PIN_YAW          = 34;
const int PIN_PIT          = 33;
const int PIN_ROL          = 32;

const int PIN_BTN_ARM      = 18;
const int PIN_BTN_MODE     = 19;

const int OLED_SDA         = 21;
const int OLED_SCL         = 22;
const uint8_t OLED_ADDR    = 0x3C;

// -------------------- 2. STRUCTS & STATE ------------------------------------
struct AxisCal {
  int minVal;
  int midVal;
  int maxVal;
};

struct RateProfile {
  const char* tag;
  float maxRate;
  float stickExpo;
  float thrExpo;
};

const RateProfile RATES[3] = {
  { "LO", 0.60f, 0.70f, 0.45f },
  { "MD", 0.80f, 0.55f, 0.35f },
  { "HI", 1.00f, 0.40f, 0.25f }
};

const char*    MODE_NAMES[3] = { "ANGL", "HORZ", "ACRO" };
const uint16_t MODE_US[3]    = { 1000,   1500,   2000   };

struct BtnState {
  bool rawLast;
  bool stable;
  uint32_t bounceMs;
  uint32_t pressStartMs;
  bool longHandled;
};

Adafruit_SSD1306 display(128, 64, &Wire, -1);
EspNowRcLink::Transmitter tx;
Preferences prefs;

AxisCal calThr = { 140, 1380, 2680 };
AxisCal calYaw = { 140, 1380, 2680 };
AxisCal calPit = { 140, 1380, 2680 };
AxisCal calRol = { 140, 1380, 2680 };

bool     calLoaded     = false;
bool     isArmed       = false;
uint8_t  flightMode    = 0;
uint8_t  rateIdx       = 1;
uint8_t  hudPage       = 0;

// Confirmed RF telemetry read back from ESP-IDF
float    actualTxDbm   = 0.0f;
uint8_t  activeChan    = 1;
bool     rfProtoLocked = false;

char     bannerText[22] = "";
uint32_t bannerEnd      = 0;

uint32_t flightSec      = 0;
uint32_t lastSecTick    = 0;
uint16_t pktCounter     = 0;
uint16_t measuredHz     = LINK_RATE_HZ;
uint8_t  rfAnimTick     = 0;

float filtThr = 1380.0f;
float filtYaw = 1380.0f;
float filtPit = 1380.0f;
float filtRol = 1380.0f;

int lastMvThr = 1380;
int lastMvYaw = 1380;
int lastMvPit = 1380;
int lastMvRol = 1380;

uint16_t rcRoll  = 1500;
uint16_t rcPitch = 1500;
uint16_t rcThr   = 1000;
uint16_t rcYaw   = 1500;

BtnState btnArm  = { HIGH, HIGH, 0, 0, false };
BtnState btnMode = { HIGH, HIGH, 0, 0, false };

uint32_t beepEndMs   = 0;
uint32_t nextRadioMs = 0;
uint32_t nextOledMs  = 0;

// -------------------- 3. AUDIO & BANNER HELPERS -----------------------------
void initBuzzer() {
#if USE_BUZZER
  ledcSetup(0, 2000, 8);
  ledcAttachPin(PIN_BUZZER, 0);
  ledcWriteTone(0, 0);
#endif
}

void beep(uint16_t freq, uint16_t durMs) {
#if USE_BUZZER
  ledcWriteTone(0, freq);
  beepEndMs = millis() + durMs;
#else
  (void)freq; (void)durMs;
#endif
}

void updateBuzzer(uint32_t now) {
#if USE_BUZZER
  if (beepEndMs > 0 && now >= beepEndMs) {
    ledcWriteTone(0, 0);
    beepEndMs = 0;
  }
#else
  (void)now;
#endif
}

void playBootChime() {
#if USE_BUZZER
  ledcWriteTone(0, 1200); delay(50);
  ledcWriteTone(0, 1800); delay(50);
  ledcWriteTone(0, 2400); delay(70);
  ledcWriteTone(0, 0);
#endif
}

void showBanner(const char* msg, uint16_t durMs) {
  strncpy(bannerText, msg, sizeof(bannerText) - 1);
  bannerText[sizeof(bannerText) - 1] = '\0';
  bannerEnd = millis() + durMs;
}

// -------------------- 4. FLASH PREFERENCES ----------------------------------
void loadSettings() {
  prefs.begin("tx1", true);
  if (prefs.getBool("cal1kMv", false)) {
    calThr = { prefs.getInt("tMinMv", 140), prefs.getInt("tMidMv", 1380), prefs.getInt("tMaxMv", 2680) };
    calYaw = { prefs.getInt("yMinMv", 140), prefs.getInt("yMidMv", 1380), prefs.getInt("yMaxMv", 2680) };
    calPit = { prefs.getInt("pMinMv", 140), prefs.getInt("pMidMv", 1380), prefs.getInt("pMaxMv", 2680) };
    calRol = { prefs.getInt("rMinMv", 140), prefs.getInt("rMidMv", 1380), prefs.getInt("rMaxMv", 2680) };
    calLoaded = true;
  }
  rateIdx = prefs.getUChar("rateIdx", 1);
  if (rateIdx > 2) rateIdx = 1;
  prefs.end();
}

void saveCalibration() {
  prefs.begin("tx1", false);
  prefs.putBool("cal1kMv", true);
  prefs.putInt("tMinMv", calThr.minVal); prefs.putInt("tMidMv", calThr.midVal); prefs.putInt("tMaxMv", calThr.maxVal);
  prefs.putInt("yMinMv", calYaw.minVal); prefs.putInt("yMidMv", calYaw.midVal); prefs.putInt("yMaxMv", calYaw.maxVal);
  prefs.putInt("pMinMv", calPit.minVal); prefs.putInt("pMidMv", calPit.midVal); prefs.putInt("pMaxMv", calPit.maxVal);
  prefs.putInt("rMinMv", calRol.minVal); prefs.putInt("rMidMv", calRol.midVal); prefs.putInt("rMaxMv", calRol.maxVal);
  prefs.end();
  calLoaded = true;
}

void saveRateProfile() {
  prefs.begin("tx1", false);
  prefs.putUChar("rateIdx", rateIdx);
  prefs.end();
}

// -------------------- 5. ULTRA MAX RANGE RF SETUP ---------------------------
void configureUltraMaxRangeRF() {
  // 1. Let EspNowRcLink initialize its hidden SoftAP + ESP-NOW peer first
  tx.begin(true);

  // 2. Disable Wi-Fi modem sleep so radio stays at full sensitivity 100% of the time
  esp_wifi_set_ps(WIFI_PS_NONE);

  // 3. Apply Espressif Long Range (LR) or 802.11b + 20 MHz bandwidth
  const uint8_t targetProto = USE_ESP_LR_MODE ? WIFI_PROTOCOL_LR : WIFI_PROTOCOL_11B;
  wifi_mode_t mode;
  if (esp_wifi_get_mode(&mode) == ESP_OK) {
    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) {
      if (esp_wifi_set_protocol(WIFI_IF_AP, targetProto) == ESP_OK) {
        rfProtoLocked = true;
      }
      esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
    }
    if (mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA) {
      if (esp_wifi_set_protocol(WIFI_IF_STA, targetProto) == ESP_OK) {
        rfProtoLocked = true;
      }
      esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    }
  }

  // 4. Pin TX power to absolute hardware ceiling (84 * 0.25 dBm = 20 dBm max)
  esp_wifi_set_max_tx_power(84);

  // 5. Read back confirmed RF power and active channel for HUD verification
  int8_t rawPwr = 0;
  if (esp_wifi_get_max_tx_power(&rawPwr) == ESP_OK) {
    actualTxDbm = rawPwr * 0.25f;
  }
  wifi_second_chan_t secondChan;
  esp_wifi_get_channel(&activeChan, &secondChan);
}

// -------------------- 6. STICK PROCESSING -----------------------------------
int readSmoothMv(int pin, bool invert) {
  long sum = 0;
  for (int i = 0; i < ADC_OVERSAMPLE; i++) {
    sum += analogReadMilliVolts(pin);
  }
  int mv = constrain((int)(sum / ADC_OVERSAMPLE), 0, 3300);
  return invert ? (3300 - mv) : mv;
}

float applyAdaptiveEma(float current, float target) {
  float diff = fabsf(target - current);
  float alpha = (diff >= FAST_MOVE_MV)
                  ? ALPHA_FAST
                  : (ALPHA_SLOW + (diff / FAST_MOVE_MV) * (ALPHA_FAST - ALPHA_SLOW));
  return current + alpha * (target - current);
}

void seedFilters() {
  filtThr = (float)readSmoothMv(PIN_THR, INVERT_THR);
  filtYaw = (float)readSmoothMv(PIN_YAW, INVERT_YAW);
  filtPit = (float)readSmoothMv(PIN_PIT, INVERT_PIT);
  filtRol = (float)readSmoothMv(PIN_ROL, INVERT_ROL);
}

float applyExpo(float x, float expo) {
  return x * (1.0f - expo) + (x * x * x) * expo;
}

uint16_t processCenterAxis(int mv, const AxisCal& c, int trimUs) {
  const RateProfile& rp = RATES[rateIdx];
  if (abs(mv - c.midVal) <= CENTER_DEADBAND_MV) {
    return (uint16_t)constrain(1500 + trimUs, 1000, 2000);
  }
  float norm = 0.0f;
  if (mv > c.midVal) {
    int start = c.midVal + CENTER_DEADBAND_MV;
    int span  = max(1, c.maxVal - start);
    norm = (float)(mv - start) / (float)span;
  } else {
    int start = c.midVal - CENTER_DEADBAND_MV;
    int span  = max(1, start - c.minVal);
    norm = -(float)(start - mv) / (float)span;
  }
  norm = constrain(norm, -1.0f, 1.0f);
  norm = applyExpo(norm, rp.stickExpo) * rp.maxRate;
  return (uint16_t)constrain((int)lroundf(1500.0f + norm * 500.0f) + trimUs, 1000, 2000);
}

uint16_t processThrottle(int mv, const AxisCal& c) {
  const RateProfile& rp = RATES[rateIdx];
  int lowerBound = (FULL_STICK_THROTTLE ? c.minVal : c.midVal) + THR_DEADBAND_MV;
  if (mv <= lowerBound) return 1000;
  int span = max(1, c.maxVal - lowerBound);
  float norm = constrain((float)(mv - lowerBound) / (float)span, 0.0f, 1.0f);
  float centered = (norm - 0.5f) * 2.0f;
  float curved   = applyExpo(centered, rp.thrExpo);
  float finalThr = (curved * 0.5f) + 0.5f;
  return (uint16_t)constrain((int)lroundf(1000.0f + finalThr * 1000.0f), 1000, 2000);
}

void readSticks() {
  filtThr = applyAdaptiveEma(filtThr, (float)readSmoothMv(PIN_THR, INVERT_THR));
  filtYaw = applyAdaptiveEma(filtYaw, (float)readSmoothMv(PIN_YAW, INVERT_YAW));
  filtPit = applyAdaptiveEma(filtPit, (float)readSmoothMv(PIN_PIT, INVERT_PIT));
  filtRol = applyAdaptiveEma(filtRol, (float)readSmoothMv(PIN_ROL, INVERT_ROL));

  lastMvThr = (int)lroundf(filtThr);
  lastMvYaw = (int)lroundf(filtYaw);
  lastMvPit = (int)lroundf(filtPit);
  lastMvRol = (int)lroundf(filtRol);

  rcThr   = processThrottle(lastMvThr, calThr);
  rcYaw   = processCenterAxis(lastMvYaw, calYaw, TRIM_YAW_US);
  rcPitch = processCenterAxis(lastMvPit, calPit, TRIM_PITCH_US);
  rcRoll  = processCenterAxis(lastMvRol, calRol, TRIM_ROLL_US);
}

// -------------------- 7. CALIBRATION WIZARD ---------------------------------
void waitArmTap() {
  while (digitalRead(PIN_BTN_ARM) == LOW) delay(10);
  delay(80);
  while (digitalRead(PIN_BTN_ARM) == HIGH) delay(10);
  beep(1800, 60);
  delay(80);
  while (digitalRead(PIN_BTN_ARM) == LOW) delay(10);
}

void sanitizeAxisCal(AxisCal& c) {
  if (c.maxVal - c.midVal > 80) c.maxVal -= 15;
  else                          c.maxVal  = c.midVal + 100;
  if (c.midVal - c.minVal > 80) c.minVal += 15;
  else                          c.minVal  = max(0, c.midVal - 100);
}

void runCalibrationWizard() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(12, 18); display.print("STICK CALIBRATION");
  display.setCursor(14, 36); display.print("Release ARM button");
  display.display();
  while (digitalRead(PIN_BTN_ARM) == LOW) delay(15);
  delay(150);

  display.clearDisplay();
  display.setCursor(4, 3);  display.print("STEP 1: CENTER");
  display.drawFastHLine(0, 15, 128, SSD1306_WHITE);
  display.setCursor(4, 24); display.print("Leave sticks neutral");
  display.drawRoundRect(16, 44, 96, 15, 3, SSD1306_WHITE);
  display.setCursor(32, 48); display.print("TAP ARM NOW");
  display.display();
  waitArmTap();

  long sT = 0, sY = 0, sP = 0, sR = 0;
  for (int i = 0; i < 40; i++) {
    sT += readSmoothMv(PIN_THR, INVERT_THR);
    sY += readSmoothMv(PIN_YAW, INVERT_YAW);
    sP += readSmoothMv(PIN_PIT, INVERT_PIT);
    sR += readSmoothMv(PIN_ROL, INVERT_ROL);
    delay(4);
  }
  calThr.midVal = sT / 40;
  calYaw.midVal = sY / 40;
  calPit.midVal = sP / 40;
  calRol.midVal = sR / 40;

  calThr.minVal = 3300; calThr.maxVal = 0;
  calYaw.minVal = 3300; calYaw.maxVal = 0;
  calPit.minVal = 3300; calPit.maxVal = 0;
  calRol.minVal = 3300; calRol.maxVal = 0;

  uint32_t nextDraw = 0;
  while (true) {
    int rT = readSmoothMv(PIN_THR, INVERT_THR);
    int rY = readSmoothMv(PIN_YAW, INVERT_YAW);
    int rP = readSmoothMv(PIN_PIT, INVERT_PIT);
    int rR = readSmoothMv(PIN_ROL, INVERT_ROL);

    if (rT < calThr.minVal) calThr.minVal = rT;
    if (rT > calThr.maxVal) calThr.maxVal = rT;
    if (rY < calYaw.minVal) calYaw.minVal = rY;
    if (rY > calYaw.maxVal) calYaw.maxVal = rY;
    if (rP < calPit.minVal) calPit.minVal = rP;
    if (rP > calPit.maxVal) calPit.maxVal = rP;
    if (rR < calRol.minVal) calRol.minVal = rR;
    if (rR > calRol.maxVal) calRol.maxVal = rR;

    if (millis() >= nextDraw) {
      nextDraw = millis() + 65;
      display.clearDisplay();
      display.setCursor(4, 3);  display.print("STEP 2: MOVE ALL");
      display.drawFastHLine(0, 15, 128, SSD1306_WHITE);
      display.setCursor(4, 20); display.printf("T %4d-%4d", calThr.minVal, calThr.maxVal);
      display.setCursor(4, 30); display.printf("Y %4d-%4d", calYaw.minVal, calYaw.maxVal);
      display.setCursor(4, 40); display.printf("P %4d-%4d", calPit.minVal, calPit.maxVal);
      display.setCursor(4, 50); display.printf("R %4d-%4d", calRol.minVal, calRol.maxVal);
      display.setCursor(82, 50); display.print("ARM:OK");
      display.display();
    }
    if (digitalRead(PIN_BTN_ARM) == LOW) {
      delay(50);
      if (digitalRead(PIN_BTN_ARM) == LOW) break;
    }
    delay(5);
  }

  while (digitalRead(PIN_BTN_ARM) == LOW) delay(10);
  sanitizeAxisCal(calThr);
  sanitizeAxisCal(calYaw);
  sanitizeAxisCal(calPit);
  sanitizeAxisCal(calRol);
  saveCalibration();
  beep(2400, 120);

  display.clearDisplay();
  display.setCursor(22, 28);
  display.print("CAL SAVED OK!");
  display.display();
  delay(650);
}

// -------------------- 8. BUTTON STATE MACHINE -------------------------------
void handleButtons(uint32_t now) {
  bool rArm = digitalRead(PIN_BTN_ARM);
  if (rArm != btnArm.rawLast) {
    btnArm.rawLast = rArm;
    btnArm.bounceMs = now;
  }
  if ((now - btnArm.bounceMs) > DEBOUNCE_MS && rArm != btnArm.stable) {
    btnArm.stable = rArm;
    if (btnArm.stable == LOW) {
      btnArm.pressStartMs = now;
      btnArm.longHandled  = false;
      if (isArmed) {
        isArmed = false;
        btnArm.longHandled = true;
        showBanner("DISARMED", 800);
        beep(900, 80);
      }
    } else if (!btnArm.longHandled) {
      if (rcThr > 1050) {
        showBanner("LOWER THROTTLE!", 1300);
        beep(500, 140);
      } else {
        isArmed = true;
        showBanner("ARMED", 750);
        beep(2100, 90);
      }
    }
  }

  bool rMode = digitalRead(PIN_BTN_MODE);
  if (rMode != btnMode.rawLast) {
    btnMode.rawLast = rMode;
    btnMode.bounceMs = now;
  }
  if ((now - btnMode.bounceMs) > DEBOUNCE_MS && rMode != btnMode.stable) {
    btnMode.stable = rMode;
    if (btnMode.stable == LOW) {
      btnMode.pressStartMs = now;
      btnMode.longHandled  = false;
    } else if (!btnMode.longHandled) {
      flightMode = (flightMode + 1) % 3;
      char msg[22];
      snprintf(msg, sizeof(msg), "MODE: %s", MODE_NAMES[flightMode]);
      showBanner(msg, 850);
      beep(1400 + flightMode * 250, 45);
    }
  }

  // Hold ARM + MODE together (SAFE) -> Reset flight timer
  if (!isArmed && btnArm.stable == LOW && btnMode.stable == LOW &&
      (!btnArm.longHandled || !btnMode.longHandled)) {
    if ((now - max(btnArm.pressStartMs, btnMode.pressStartMs)) >= 450) {
      btnArm.longHandled  = true;
      btnMode.longHandled = true;
      flightSec = 0;
      showBanner("TIMER RESET", 900);
      beep(1700, 50);
    }
    return;
  }

  // Hold ARM (SAFE) -> Cycle HUD Page
  if (!isArmed && btnArm.stable == LOW && !btnArm.longHandled &&
      (now - btnArm.pressStartMs) >= LONG_PRESS_MS) {
    btnArm.longHandled = true;
    hudPage = (hudPage + 1) % 3;
    beep(1500, 45);
  }

  // Hold MODE (SAFE) -> Cycle Rate Profile
  if (!isArmed && btnMode.stable == LOW && !btnMode.longHandled &&
      (now - btnMode.pressStartMs) >= LONG_PRESS_MS) {
    btnMode.longHandled = true;
    rateIdx = (rateIdx + 1) % 3;
    saveRateProfile();
    char msg[22];
    snprintf(msg, sizeof(msg), "RATE: %s (%d%%)", RATES[rateIdx].tag, (int)(RATES[rateIdx].maxRate * 100));
    showBanner(msg, 1100);
    beep(1900, 60);
  }
}

// -------------------- 9. CLEAN AVIATION HUD RENDERING -----------------------
void drawSignalBars(int x, int y, uint8_t phase) {
  display.fillRect(x,     y + 6, 2, 3, SSD1306_WHITE);
  display.fillRect(x + 3, y + 3, 2, 6, SSD1306_WHITE);
  if ((phase & 0x03) != 0) {
    display.fillRect(x + 6, y, 2, 9, SSD1306_WHITE);
  } else {
    display.drawRect(x + 6, y, 2, 9, SSD1306_WHITE);
  }
}

void drawHeaderBar(uint32_t now, const char* pageTitle) {
  display.setTextSize(1);
  if (now < bannerEnd) {
    display.fillRoundRect(0, 1, 128, 12, 2, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    int tw = (int)strlen(bannerText) * 6;
    display.setCursor(max(2, (128 - tw) / 2), 3);
    display.print(bannerText);
    display.setTextColor(SSD1306_WHITE);
  } else if (pageTitle != nullptr) {
    display.setCursor(2, 3);
    display.print(pageTitle);
    display.setCursor(80, 3);
    display.printf("CH%u %2udB", activeChan, (int)roundf(actualTxDbm));
  } else {
    // Status pill (ARMED inverted / SAFE outlined)
    if (isArmed) {
      display.fillRoundRect(0, 1, 38, 12, 2, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(4, 3);
      display.print("ARMED");
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.drawRoundRect(0, 1, 38, 12, 2, SSD1306_WHITE);
      display.setCursor(7, 3);
      display.print("SAFE");
    }

    display.setCursor(43, 3);
    display.print(MODE_NAMES[flightMode]);

    display.setCursor(72, 3);
    display.print(RATES[rateIdx].tag);

    display.setCursor(90, 3);
    display.printf("%2udB", (int)roundf(actualTxDbm));

    drawSignalBars(119, 2, rfAnimTick);
  }
  display.drawFastHLine(0, 15, 128, SSD1306_WHITE);
}

void drawBootSplash() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.drawRoundRect(10, 10, 108, 44, 4, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(22, 18);
  display.print("TX1 LR");
  display.setTextSize(1);
  display.setCursor(19, 40);
  display.printf("%s %2.0fdBm %dHz", USE_ESP_LR_MODE ? "LR " : "11B", actualTxDbm, LINK_RATE_HZ);
  display.display();
  delay(850);
}

// Page 0: Clean Flight HUD (Throttle %, Timer, 2D Gimbal Crosshair, Slim Bar)
void drawFlightHUD(uint32_t now) {
  display.clearDisplay();
  drawHeaderBar(now, nullptr);

  int thrPct = map(constrain(rcThr, 1000, 2000), 1000, 2000, 0, 100);

  // Left block: Big Throttle %
  display.setTextSize(1);
  display.setCursor(2, 20);
  display.print("THR");
  display.setTextSize(2);
  display.setCursor(26, 19);
  display.printf("%3d%%", thrPct);

  // Left lower row: Flight Timer + Packet Rate
  display.setTextSize(1);
  display.setCursor(2, 41);
  display.printf("%02lu:%02lu", (unsigned long)(flightSec / 60), (unsigned long)(flightSec % 60));
  display.setCursor(44, 41);
  display.printf("%3uHz", measuredHz);

  // Right block: Clean 32x32 2D Roll/Pitch Gimbal Crosshair
  const int gx = 94, gy = 18, gs = 32;
  const int cx = gx + gs / 2;
  const int cy = gy + gs / 2;
  display.drawRoundRect(gx, gy, gs, gs, 3, SSD1306_WHITE);

  // Subtle dotted center axes
  for (int i = 4; i < gs - 3; i += 4) {
    display.drawPixel(gx + i, cy, SSD1306_WHITE);
    display.drawPixel(cx, gy + i, SSD1306_WHITE);
  }
  int dotX = map(constrain(rcRoll,  1000, 2000), 1000, 2000, gx + 3, gx + gs - 4);
  int dotY = map(constrain(rcPitch, 1000, 2000), 2000, 1000, gy + 3, gy + gs - 4);
  display.fillCircle(dotX, dotY, 2, SSD1306_WHITE);

  // Bottom: Sleek Throttle Bar with 25/50/75% ticks
  display.drawRect(2, 55, 124, 7, SSD1306_WHITE);
  display.drawPixel(33, 54, SSD1306_WHITE);
  display.drawPixel(64, 54, SSD1306_WHITE);
  display.drawPixel(95, 54, SSD1306_WHITE);
  int fillW = map(thrPct, 0, 100, 0, 120);
  if (fillW > 0) {
    display.fillRect(4, 57, fillW, 3, SSD1306_WHITE);
  }

  display.display();
}

// Page 1: Clean Channel Monitor
void drawChannelHUD(uint32_t now) {
  display.clearDisplay();
  drawHeaderBar(now, "CHANNELS");

  const char* labels[4] = { "R", "P", "T", "Y" };
  uint16_t vals[4]      = { rcRoll, rcPitch, rcThr, rcYaw };

  for (int i = 0; i < 4; i++) {
    int y = 19 + i * 11;
    display.setCursor(2, y);
    display.print(labels[i]);

    display.drawRect(12, y + 1, 82, 6, SSD1306_WHITE);

    if (i == 2) {
      // Throttle fills left-to-right
      int w = map(constrain(vals[i], 1000, 2000), 1000, 2000, 0, 78);
      if (w > 0) display.fillRect(14, y + 3, w, 2, SSD1306_WHITE);
    } else {
      // Roll/Pitch/Yaw fill outward from center
      int midX = 53;
      display.drawFastVLine(midX, y, 8, SSD1306_WHITE);
      int posX = map(constrain(vals[i], 1000, 2000), 1000, 2000, 14, 92);
      if (posX >= midX) display.fillRect(midX, y + 3, posX - midX, 2, SSD1306_WHITE);
      else              display.fillRect(posX, y + 3, midX - posX, 2, SSD1306_WHITE);
    }

    display.setCursor(98, y);
    display.printf("%4u", vals[i]);
  }
  display.display();
}

// Page 2: Clean RF Link Diagnostics
void drawDiagHUD(uint32_t now) {
  display.clearDisplay();
  drawHeaderBar(now, "RF DIAG");

  const char* phyTag = USE_ESP_LR_MODE
                         ? (rfProtoLocked ? "ESP-LR" : "LR-ERR")
                         : (rfProtoLocked ? "11B-1M" : "AUTO  ");

  display.setCursor(2, 20);
  display.printf("TX PWR : %.1f dBm", actualTxDbm);

  display.setCursor(2, 31);
  display.printf("PHY    : %s 20M", phyTag);

  display.setCursor(2, 42);
  display.printf("LINK   : %3uHz  CH:%u", measuredHz, activeChan);

  display.setCursor(2, 53);
  display.printf("CAL:%s  PS:OFF", calLoaded ? "OK " : "DEF");

  display.display();
}

// -------------------- 10. SETUP & MAIN LOOP ---------------------------------
void setup() {
  Serial.begin(115200);
  delay(120);

  pinMode(PIN_BTN_ARM, INPUT_PULLUP);
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  initBuzzer();
  loadSettings();

  bool holdArm = (digitalRead(PIN_BTN_ARM) == LOW);

  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);

  if (holdArm) {
    runCalibrationWizard();
  }

  // Initialize ultra max range RF stack BEFORE splash so splash displays confirmed dBm
  configureUltraMaxRangeRF();

  drawBootSplash();
  playBootChime();

  seedFilters();
  readSticks();

  // Throttle safety interlock on boot
  uint32_t warnBeep = 0;
  while (rcThr > 1060) {
    readSticks();
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(16, 20); display.print("LOWER THROTTLE!");
    display.setCursor(34, 36); display.printf("THR: %4u", rcThr);
    display.display();
    if (millis() >= warnBeep) {
      warnBeep = millis() + 600;
      beep(650, 90);
    }
    updateBuzzer(millis());
    delay(20);
  }

  if (!calLoaded) {
    showBanner("HOLD ARM ON BOOT:CAL", 2200);
  }

  uint32_t now = millis();
  nextRadioMs = now;
  nextOledMs  = now;
  lastSecTick = now;
}

void loop() {
  uint32_t now = millis();

  updateBuzzer(now);
  handleButtons(now);

  if (now - lastSecTick >= 1000) {
    lastSecTick += 1000;
    measuredHz = pktCounter;
    pktCounter = 0;
    if (isArmed && rcThr > 1060) flightSec++;
  }

  if (now >= nextRadioMs) {
    nextRadioMs += RADIO_INTERVAL_MS;
    if (now > nextRadioMs + 50) nextRadioMs = now + RADIO_INTERVAL_MS;

    readSticks();

    tx.setChannel(0, rcRoll);
    tx.setChannel(1, rcPitch);
    tx.setChannel(2, rcThr);
    tx.setChannel(3, rcYaw);
    tx.setChannel(4, isArmed ? 2000 : 1000);
    tx.setChannel(5, MODE_US[flightMode]);
    tx.setChannel(6, 1500);
    tx.setChannel(7, 1500);
    tx.commit();
    pktCounter++;
  }

  tx.update();

  if (now >= nextOledMs) {
    nextOledMs = now + OLED_INTERVAL_MS;
    rfAnimTick++;
    if (hudPage == 0)      drawFlightHUD(now);
    else if (hudPage == 1) drawChannelHUD(now);
    else                   drawDiagHUD(now);
  }
}