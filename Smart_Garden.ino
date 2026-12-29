/*
 * Smart Garden v1.0
 * ESP32 controller for a three-zone automated plant-growing prototype.
 * ST7789 display, soil moisture monitoring, climate sensing,
 * sequential irrigation and adjustable lighting height.
 */

#include <SPI.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>
#include <AccelStepper.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_AHTX0.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>

// --- Display ---

#define TFT_SCLK 23
#define TFT_MOSI 22
#define TFT_RST  18
#define TFT_DC   19
#define TFT_CS   -1

// GMT130-V1.0 display: ST7789, 240 x 240, SPI without CS.
Adafruit_ST7789 tft(&SPI, TFT_CS, TFT_DC, TFT_RST);
constexpr int TFT_WIDTH = 240;
constexpr int TFT_HEIGHT = 240;
constexpr uint32_t TFT_SPEED = 16000000;
Preferences preferences;

// --- Soil Sensors ---

const int soilPins[3] = {35, 39, 34};

const int soilDry[3] = {2700, 2700, 2700};
const int soilWet[3] = {1500, 1500, 1500};

int soilRaw[3] = {0, 0, 0};
int soilPercent[3] = {0, 0, 0};
int oldSoil[3] = {-1, -1, -1};

// --- Encoder ---

#define ENCODER_A    25
#define ENCODER_B    26
#define ENCODER_PUSH 27
#define BUTTON_K0    3  // RX0: requires verified electrical isolation from USB-UART

// Quadrature decoder: ISR only captures transitions; UI stays in loop().
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t encoderPrevious = 0;
volatile int8_t encoderPartial = 0;
volatile int32_t encoderPending = 0;
// Typical encoder: four transitions per detent. Set to 2 if needed.
constexpr int ENCODER_EDGES_PER_STEP = 4;
DRAM_ATTR static const int8_t encoderTable[16] = {
  0, 1, -1, 0, -1, 0, 0, 1,
  1, 0, 0, -1, 0, -1, 1, 0
};
static inline uint8_t IRAM_ATTR encoderState() {
  uint32_t pins = REG_READ(GPIO_IN_REG);
  return (((pins >> ENCODER_A) & 1U) << 1) |
          ((pins >> ENCODER_B) & 1U);
}
void IRAM_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  uint8_t next = encoderState();
  uint8_t previous = encoderPrevious;
  encoderPrevious = next;
  if ((previous ^ next) == 3) encoderPartial = 0;
  else encoderPartial += encoderTable[(previous << 2) | next];
  if (encoderPartial >= ENCODER_EDGES_PER_STEP) {
    if (encoderPending < 32) ++encoderPending;
    encoderPartial = 0;
  } else if (encoderPartial <= -ENCODER_EDGES_PER_STEP) {
    if (encoderPending > -32) --encoderPending;
    encoderPartial = 0;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}
bool lastPush = HIGH;
bool lastK0 = HIGH;

unsigned long lastPushTime = 0;

// --- System Status ---

float temperature = 0;
float airHumidity = 0;

bool climateAvailable = false;

bool ledConnected = true;
bool pumpConnected = true;

bool ledOn = false;
bool pumpOn = false;

// --- Settings ---

int soilTarget = 50;
int lightDistance = 11;
int lightDuration = 14;
int lightStart = 420;
bool clockReady = false;
bool clockDraft = false;
const int SETTING_COUNT = 7;

struct tm clockFields() {
  struct tm t = {};
  if (clockReady || clockDraft) {
    time_t now = time(nullptr);
    gmtime_r(&now, &t);
  } else {
    t.tm_year = 126;
    t.tm_mon = 0;
    t.tm_mday = 1;
  }
  return t;
}

int daysInMonth(int year, int month) {
  const int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return days[month - 1] + (month == 2 && year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
}

void applyClock(struct tm t) {
  t.tm_mday = constrain(t.tm_mday, 1, daysInMonth(t.tm_year + 1900, t.tm_mon + 1));
  t.tm_isdst = 0;
  time_t stamp = mktime(&t);
  struct timeval tv = {stamp, 0};
  if (settimeofday(&tv, nullptr) == 0) clockDraft = true;
}

bool autoMode = true;

// 0 = Navigation
// 1 = Select setting
// 2 = Edit value

int settingsMode = 0;
int selectedSetting = 0;
int editValue = 0;
int editPart = 0;
struct tm editClock;
int editStart = 0;
bool dateConfirmed = false, timeConfirmed = false;

// --- Climate And Distance ---

Adafruit_AHTX0 aht;
bool ahtReady = false;
const unsigned long RAISE_DELAY = 10000UL;
const long RAISE_STEPS = 150; // measured: 400 steps = 27 mm
const unsigned long SETTLE_DELAY = 2000UL;

const int TRIG_PIN = 4, ECHO_PIN = 36;
float samples[5], plantDistance = -1;
int sampleCount = 0, sampleIndex = 0;
unsigned long lastPing = 0, lastValid = 0, directionSince = 0;
int pendingDirection = 0, previousTarget = -1;
const char* heightStatus = "NO SIGNAL";

void readClimate() {
  static unsigned long retry = 0;
  if (!ahtReady && millis() - retry >= 5000) {
    retry = millis();
    ahtReady = aht.begin(&Wire);
    Serial.println(ahtReady ? "AHT20 recovered" : "AHT20 missing at 0x38");
  }
  sensors_event_t h, t;
  climateAvailable = ahtReady && aht.getEvent(&h, &t)
      && isfinite(t.temperature) && isfinite(h.relative_humidity);
  if (climateAvailable) {
    temperature = t.temperature;
    airHumidity = h.relative_humidity;
  }
}

void readDistance() {
  unsigned long now = millis();
  if (now - lastPing < 200) return;
  lastPing = now;
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 5000);
  float cm = us * 0.0343f / 2;
  if (us && cm >= 2 && cm <= 80) {
    if (now - lastValid >= 3000) sampleCount = sampleIndex = 0;
    lastValid = now;
    samples[sampleIndex] = cm;
    sampleIndex = (sampleIndex + 1) % 5;
    if (sampleCount < 5) sampleCount++;
    if (sampleCount == 5) {
      float sorted[5];
      for (int i = 0; i < 5; i++) sorted[i] = samples[i];
      for (int i = 1; i < 5; i++) for (int j = i; j > 0 && sorted[j] < sorted[j - 1]; j--) {
        float tmp = sorted[j];
        sorted[j] = sorted[j - 1];
        sorted[j - 1] = tmp;
      }
      plantDistance = sorted[2];
    }
  } else {
    // Never issue a motion request from a missed echo.
    pendingDirection = 0;
    sampleCount = sampleIndex = 0;
    plantDistance = -1;
    heightStatus = "NO SIGNAL";
    if (now - lastValid >= 3000) {
      sampleCount = sampleIndex = 0;
      plantDistance = -1;
    }
    return;
  }
  if (previousTarget != lightDistance) {
    previousTarget = lightDistance;
    pendingDirection = 0;
  }
  if (plantDistance < 0) {
    pendingDirection = 0;
    heightStatus = "NO SIGNAL";
    return;
  }
  int direction = (cm < lightDistance - 1 && plantDistance < lightDistance - 1) ? 1 : 0;
  if (direction != pendingDirection) {
    pendingDirection = direction;
    directionSince = now;
  }
}

// --- Timing ---

unsigned long lastSensorUpdate = 0;
const unsigned long sensorInterval = 1000;

// --- Colors ---

#define BG_COLOR     0x0863
#define CARD_COLOR   0x1947
#define BAR_COLOR    0x322A
#define SELECT_COLOR 0x2AC9

#define GREEN_COLOR  0x6F34
#define YELLOW_COLOR 0xFE6A
#define RED_COLOR    0xFB2C
#define GRAY_COLOR   0x94B5
#define BLUE_COLOR   0x65DF

// --- Screens ---

enum Screen {
  HOME,
  SOIL,
  WATERING,
  LIGHTING,
  SETTINGS
};

const int SCREEN_COUNT = 5;
int currentScreen = HOME;

// --- Actuator control ---

const int LED_PIN = 2, PUMP_PIN = 12, UPPER_LIMIT = 21;
const int valvePins[3] = {0, 32, 33};
AccelStepper motor(AccelStepper::HALF4WIRE, 15, 14, 13, 5);
bool systemEnabled = false; // Explicit enable after every reboot
bool manualHeld = false, downTiming = false;
unsigned long downSince = 0;
int motion = 0;
unsigned long motionStart = 0, settleStart = 0;
bool settling = false;
long raiseStartPosition = 0;
unsigned long waterTime = 0, lastWater[3] = {0, 0, 0};
bool watered[3] = {false, false, false};
int doses[3] = {0, 0, 0};
int waterPlant = -1, waterPhase = 0, nextPlant = 0;

void stopMotor() {
  motor.disableOutputs();
  motion = 0;
}

void stopWater() {
  digitalWrite(PUMP_PIN, LOW);
  pumpOn = false;
  for (int i = 0; i < 3; i++) digitalWrite(valvePins[i], LOW);
  waterPlant = -1;
  waterPhase = 0;
}

void startMotion(int dir) {
  motion = dir;
  motionStart = millis();
  raiseStartPosition = motor.currentPosition();
  motor.enableOutputs();
  motor.setSpeed(dir * 400);
}

void resetHeightWait() {
  pendingDirection = 0;
  directionSince = millis();
}

void finishHeightMotion() {
  stopMotor();
  settling = true;
  settleStart = millis();
  resetHeightWait();
  sampleCount = sampleIndex = 0;
  plantDistance = -1;
}

void controlHeight() {
  unsigned long now = millis();
  bool push = digitalRead(ENCODER_PUSH) == LOW;
  bool upper = digitalRead(UPPER_LIMIT) == HIGH; // NC to GND; open = stop
  if (!push) {
    manualHeld = false;
    downTiming = false;
  }
  if (!systemEnabled) {
    stopMotor();
    resetHeightWait();
    downTiming = false;
    manualHeld = push;
    heightStatus = "DISABLED";
    return;
  }
  if (motion == 1 && upper) {
    finishHeightMotion();
    heightStatus = "UPPER LIMIT";
    return;
  }
  // Manual lowering must be supervised: there is no lower limit switch.
  if (push && currentScreen == LIGHTING) {
    if (motion == 1) finishHeightMotion();
    resetHeightWait();
    if (!downTiming) {
      downTiming = true;
      downSince = now;
    }
    if (!manualHeld && now - downSince >= 10000UL) {
      manualHeld = true;
      startMotion(-1);
    }
    if (motion == -1 && now - motionStart >= 2000UL) finishHeightMotion();
    heightStatus = motion == -1 ? "LOWERING" : manualHeld ? "RELEASE PUSH" : "HOLD 10s";
    if (motion == -1) motor.runSpeed();
    return;
  }
  if (motion == -1) finishHeightMotion();
  if (push) {
    resetHeightWait();
    if (motion == 1) finishHeightMotion();
    return;
  }
  if (upper) {
    resetHeightWait();
    heightStatus = "UPPER LIMIT";
    return;
  }
  bool valid = plantDistance >= 0 && now - lastValid < 500 && sampleCount == 5;
  if (motion == 1) {
    if (!valid || plantDistance >= lightDistance - 1 || now - motionStart >= 2000UL || motor.currentPosition() - raiseStartPosition >= RAISE_STEPS) {
      finishHeightMotion();
      heightStatus = "SETTLING";
      return;
    }
    heightStatus = "RAISING";
    if (digitalRead(UPPER_LIMIT) == LOW) motor.runSpeed();
    else finishHeightMotion();
    return;
  }
  if (settling) {
    if (now - settleStart < SETTLE_DELAY) {
      heightStatus = "SETTLING";
      return;
    }
    settling = false;
    resetHeightWait();
    sampleCount = sampleIndex = 0;
    plantDistance = -1;
    valid = false;
  }
  if (!valid) {
    resetHeightWait();
    heightStatus = "NO SIGNAL";
  } else if (plantDistance >= lightDistance - 1) {
    resetHeightWait();
    heightStatus = "STABLE";
  } else if (pendingDirection == 1 && now - directionSince >= RAISE_DELAY) {
    if (digitalRead(UPPER_LIMIT) == LOW) {
      startMotion(1);
      heightStatus = "RAISING";
    }
  } else heightStatus = "WAIT 10s";
}

void controlWater() {
  unsigned long now = millis();
  if (!systemEnabled || !autoMode) {
    if (waterPhase == 1 || waterPhase == 2) {
      digitalWrite(PUMP_PIN, LOW);
      pumpOn = false;
      waterPhase = 3;
      waterTime = now;
    }
    if (waterPhase == 3 && now - waterTime >= 200) {
      lastWater[waterPlant] = now;
      watered[waterPlant] = true;
      stopWater();
    }
    return;
  }
  if (waterPhase == 1 && now - waterTime >= 200) {
    digitalWrite(PUMP_PIN, HIGH);
    pumpOn = true;
    waterPhase = 2;
    waterTime = now;
  } else if (waterPhase == 2 && now - waterTime >= 3000) {
    digitalWrite(PUMP_PIN, LOW);
    pumpOn = false;
    waterPhase = 3;
    waterTime = now;
  } else if (waterPhase == 3 && now - waterTime >= 200) {
    lastWater[waterPlant] = now;
    watered[waterPlant] = true;
    stopWater();
  }
  if (waterPhase) return;
  for (int j = 0; j < 3; j++) {
    int i = (nextPlant + j) % 3;
    if (soilRaw[i] < 100 || soilRaw[i] > 4000) continue;
    if (soilPercent[i] >= soilTarget) {
      doses[i] = 0;
      continue;
    }
    if (doses[i] >= 3 || (watered[i] && now - lastWater[i] < 120000)) continue;
    waterPlant = i;
    nextPlant = (i + 1) % 3;
    doses[i]++;
    lastWater[i] = now;
    watered[i] = true;
    digitalWrite(valvePins[i], HIGH);
    waterPhase = 1;
    waterTime = now;
    break;
  }
}

void controlLight() {
  struct tm t = clockFields();
  int minute = t.tm_hour * 60 + t.tm_min;
  int elapsed = (minute - lightStart + 1440) % 1440;
  ledOn = systemEnabled && clockReady && elapsed < lightDuration * 60;
  digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
}

// --- Save And Load Settings ---

void loadSettings() {
  if (!preferences.begin("smartgarden", true)) {
    return;
  }

  soilTarget = constrain(
    preferences.getInt("soilTarget", 50), 0, 100
  );

  lightDistance = constrain(
    preferences.getInt("lightDist", 11), 5, 30
  );

  lightDuration = constrain(
    preferences.getInt("lightHours", 14), 1, 24
  );

  lightStart = constrain(preferences.getInt("lightStart", 420), 0, 1439);
  autoMode = preferences.getBool("autoMode", true);

  preferences.end();
}

void saveSettings() {
  if (!preferences.begin("smartgarden", false)) {
    Serial.println("Storage error");
    return;
  }

  preferences.putInt("soilTarget", soilTarget);
  preferences.putInt("lightDist", lightDistance);
  preferences.putInt("lightHours", lightDuration);
  preferences.putInt("lightStart", lightStart);
  preferences.putBool("autoMode", autoMode);

  preferences.end();

  Serial.println("Settings saved");
}

// --- Read Sensors ---

void readSoilSensors() {
  for (int i = 0; i < 3; i++) {
    soilRaw[i] = analogRead(soilPins[i]);

    soilPercent[i] = constrain(
      map(soilRaw[i], soilDry[i], soilWet[i], 0, 100),
      0, 100
    );
  }
}

// --- Display helpers (ST7789, 240 x 240) ---

// Service active watering between display operations to limit timing delays.
void serviceWaterDuringUI() {
  if (waterPhase) controlWater();
}

void clearUI(int x, int y, int w, int h) {
  // Clear in strips so active watering can be serviced.
  while (h > 0) {
    int lines = min(h, 12);
    tft.fillRect(x, y, w, lines, BG_COLOR);
    serviceWaterDuringUI();
    y += lines;
    h -= lines;
  }
}

void clearScreen() {
  clearUI(0, 0, TFT_WIDTH, TFT_HEIGHT);
}

void drawText(int x, int y, const char* text,
  uint16_t color, int size = 1) {
  tft.setCursor(x, y);
  tft.setTextSize(size);
  tft.setTextColor(color);
  tft.print(text);
  serviceWaterDuringUI();
}

int textWidth(const char* text, int size) {
  return int(strlen(text)) * 6 * size;
}

void centeredText(int x, int w, int y, const char* text,
  uint16_t color, int size) {
  drawText(x + (w - textWidth(text, size)) / 2, y, text, color, size);
}

uint16_t moistureColor(int moisture) {
  if (moisture < 30) return RED_COLOR;
  if (moisture < 50) return YELLOW_COLOR;
  return GREEN_COLOR;
}

void drawHeader(const char* title) {
  drawText(8, 8, title, GREEN_COLOR, 2);
  drawText(190, 12, systemEnabled ? "ON" : "OFF",
    systemEnabled ? GREEN_COLOR : RED_COLOR);
  tft.fillCircle(230, 15, 4, systemEnabled ? GREEN_COLOR : RED_COLOR);
  tft.drawFastHLine(8, 28, 224, BAR_COLOR);
}

void drawFooter(const char* text) {
  clearUI(0, 218, TFT_WIDTH, 22);
  tft.drawFastHLine(8, 218, 224, BAR_COLOR);
  drawText(8, 226, text, GRAY_COLOR);
}

constexpr int STATUS_START = 37;
constexpr int STATUS_STEP = 44;

void drawStatusRow(int y, const char* label,
  const char* value, uint16_t color) {
  tft.fillRoundRect(8, y, 224, 37, 5, CARD_COLOR);
  serviceWaterDuringUI();
  drawText(16, y + 15, label, ST77XX_WHITE);
  int size = 2;
  if (textWidth(label, 1) + textWidth(value, size) + 16 > 208) size = 1;
  drawText(224 - textWidth(value, size), y + (37 - size * 8) / 2,
    value, color, size);
}

// --- Home Screen ---

void drawHomePlant(int plant) {
  const int w = 72;
  int x = 8 + plant * 76;
  int moisture = soilPercent[plant];
  uint16_t color = moistureColor(moisture);
  tft.fillRoundRect(x, 130, w, 51, 5, CARD_COLOR);
  serviceWaterDuringUI();
  char label[10], value[8];
  snprintf(label, sizeof(label), "PLANT %d", plant + 1);
  snprintf(value, sizeof(value), "%d%%", moisture);
  centeredText(x, w, 137, label, GRAY_COLOR, 1);
  centeredText(x, w, 153, value, color, 2);
  oldSoil[plant] = moisture;
}

void drawClimateCards(bool force) {
  static char oldT[16] = "", oldH[16] = "";
  char t[16], h[16];
  if (climateAvailable) {
    snprintf(t, sizeof(t), "%.1fC", temperature);
    snprintf(h, sizeof(h), "%.0f%%", airHumidity);
  } else {
    strcpy(t, "-- C");
    strcpy(h, "--%");
  }
  if (force || strcmp(t, oldT)) {
    tft.fillRoundRect(8, 53, 110, 53, 5, CARD_COLOR);
    serviceWaterDuringUI();
    drawText(16, 61, "TEMPERATURE", GRAY_COLOR);
    centeredText(8, 110, 78, t, YELLOW_COLOR, strlen(t) > 8 ? 1 : 2);
    strcpy(oldT, t);
  }
  if (force || strcmp(h, oldH)) {
    tft.fillRoundRect(122, 53, 110, 53, 5, CARD_COLOR);
    serviceWaterDuringUI();
    drawText(130, 61, "AIR HUMIDITY", GRAY_COLOR);
    centeredText(122, 110, 78, h, BLUE_COLOR, strlen(h) > 8 ? 1 : 2);
    strcpy(oldH, h);
  }
}

void updateHomeOutputs(bool force) {
  static int oldLed = -1, oldPump = -1;
  int l = ledConnected ? (ledOn ? 1 : 0) : 2, p = pumpConnected ? (pumpOn ? 1 : 0) : 2;
  if (force || oldLed != l) {
    tft.fillRoundRect(8, 188, 110, 24, 4, CARD_COLOR);
    drawText(16, 196, "LED", GRAY_COLOR);
    const char* v = l == 2 ? "N/A" : l == 1 ? "ON" : "OFF";
    drawText(110 - textWidth(v, 1), 196, v, l == 1 ? YELLOW_COLOR : GRAY_COLOR);
    oldLed = l;
  }
  if (force || oldPump != p) {
    tft.fillRoundRect(122, 188, 110, 24, 4, CARD_COLOR);
    drawText(130, 196, "PUMP", GRAY_COLOR);
    const char* v = p == 2 ? "N/A" : p == 1 ? "ON" : "OFF";
    drawText(224 - textWidth(v, 1), 196, v, p == 1 ? BLUE_COLOR : GRAY_COLOR);
    oldPump = p;
  }
}

void updateHomeClock(bool force) {
  static char previous[24] = "";
  char value[24];
  struct tm t = clockFields();
  if (clockReady) snprintf(value, sizeof(value), "%02d.%02d.%04d %02d:%02d",
    t.tm_mday, t.tm_mon + 1, t.tm_year + 1900, t.tm_hour, t.tm_min);
  else strcpy(value, "SET DATE/TIME");
  if (force || strcmp(previous, value)) {
    clearUI(8, 32, 224, 18);
    centeredText(8, 224, 33, value, ST77XX_WHITE, 2);
    strcpy(previous, value);
  }
}

void drawHomeScreen() {
  clearScreen();
  drawHeader("HOME");
  updateHomeClock(true);
  drawClimateCards(true);
  drawText(8, 115, "SOIL MOISTURE", GRAY_COLOR);
  for (int i = 0; i < 3; i++) drawHomePlant(i);
  updateHomeOutputs(true);
  drawFooter("TalTech | Home");
}

// --- Soil Moisture Screen ---

constexpr int SOIL_START = 37;
constexpr int SOIL_STEP = 58;

void drawPlant(int plant, int moisture, int y) {
  uint16_t color = moistureColor(moisture);
  const char* status = moisture < 30 ? "DRY" : moisture < 50 ? "LOW" : "OK";
  tft.fillRoundRect(8, y, 224, 50, 5, CARD_COLOR);
  serviceWaterDuringUI();
  char label[10], value[8];
  snprintf(label, sizeof(label), "PLANT %d", plant);
  snprintf(value, sizeof(value), "%d%%", moisture);
  drawText(16, y + 7, label, ST77XX_WHITE);
  drawText(16, y + 21, status, color);
  drawText(224 - textWidth(value, 2), y + 12, value, color, 2);
  tft.fillRoundRect(16, y + 35, 208, 7, 3, BAR_COLOR);
  int barWidth = map(moisture, 0, 100, 0, 208);
  if (barWidth > 0) tft.fillRoundRect(16, y + 35, barWidth, 7, min(3, barWidth / 2), color);
  serviceWaterDuringUI();
}

void drawSoilScreen() {
  clearScreen();
  drawHeader("SOIL MONITOR");
  for (int i = 0; i < 3; i++) {
    drawPlant(i + 1, soilPercent[i], SOIL_START + i * SOIL_STEP);
    oldSoil[i] = soilPercent[i];
  }
  drawFooter("TalTech | Soil monitor");
}

// --- Watering Screen ---

void updateWatering(bool force) {
  static int old[4] = {-1, -1, -1, -1};
  const char* labels[] = {"Plant 1", "Plant 2", "Plant 3", "Pump"};
  const char* states[] = {"READY", "ACTIVE", "LIMIT", "SOAK", "MANUAL", "OFF", "ON", "NO SENSOR"};
  for (int i = 0; i < 4; i++) {
    int v;
    if (i == 3) v = pumpOn ? 6 : 5;
    else if (waterPlant == i) v = 1;
    else if (!systemEnabled) v = 5;
    else if (!autoMode) v = 4;
    else if (soilRaw[i] < 100 || soilRaw[i] > 4000) v = 7;
    else if (doses[i] >= 3) v = 2;
    else if (watered[i] && millis() - lastWater[i] < 120000) v = 3;
    else v = 0;
    if (force || old[i] != v) {
      drawStatusRow(STATUS_START + i * STATUS_STEP, labels[i], states[v], (v == 1 || v == 6) ? BLUE_COLOR : GRAY_COLOR);
      old[i] = v;
    }
  }
}

void drawWateringScreen() {
  clearScreen();
  drawHeader("WATERING");
  updateWatering(true);
  drawFooter("TalTech | Watering");
}

// --- Lighting Screen ---

void updateLighting(bool force) {
  static char oldDistance[16] = "", oldStatus[16] = "";
  static int oldTarget = -1, oldLed = -1;
  if (force || oldLed != int(ledOn)) {
    drawStatusRow(STATUS_START, "LED", ledOn ? "ON" : "OFF", ledOn ? YELLOW_COLOR : GRAY_COLOR);
    oldLed = ledOn;
  }
  char distance[16], target[16];
  if (plantDistance < 0) strcpy(distance, "N/A");
  else if (plantDistance > 35) strcpy(distance, ">35 cm");
  else snprintf(distance, sizeof(distance), "%.1f cm", plantDistance);
  if (force || strcmp(distance, oldDistance)) {
    drawStatusRow(STATUS_START + STATUS_STEP, "Distance", distance, plantDistance < 0 ? GRAY_COLOR : GREEN_COLOR);
    strcpy(oldDistance, distance);
  }
  if (force || oldTarget != lightDistance) {
    snprintf(target, sizeof(target), "%d cm", lightDistance);
    drawStatusRow(STATUS_START + 2 * STATUS_STEP, "Target", target, GREEN_COLOR);
    oldTarget = lightDistance;
  }
  if (force || strcmp(oldStatus, heightStatus)) {
    drawStatusRow(STATUS_START + 3 * STATUS_STEP, "Control", heightStatus,
      !strcmp(heightStatus, "NO SIGNAL") ? RED_COLOR :
      !strcmp(heightStatus, "STABLE") ? GREEN_COLOR : YELLOW_COLOR);
    strcpy(oldStatus, heightStatus);
  }
}

void drawLightingScreen() {
  clearScreen();
  drawHeader("LIGHTING");
  updateLighting(true);
  drawFooter("Hold PUSH 10s: Down");
}

// --- Settings Logic ---

int getSettingValue(int setting) {
  switch (setting) {
    case 0:
      return soilTarget;
    case 1:
      return lightDistance;
    case 2:
      return lightDuration;
    case 3:
      return autoMode;
    default:
      return 0;
  }
}

void changeSettingValue(int d) {
  switch (selectedSetting) {
    case 0:
      editValue = constrain(editValue + d * 5, 0, 100);
      break;
    case 1:
      editValue = constrain(editValue + d, 5, 30);
      break;
    case 2:
      editValue = constrain(editValue + d, 1, 24);
      break;
    case 3:
      editValue = !editValue;
      break;
    case 4:
      if (editPart == 0) {
        int n = daysInMonth(editClock.tm_year + 1900, editClock.tm_mon + 1);
        editClock.tm_mday = (editClock.tm_mday - 1 + d + n) % n + 1;
      }
      if (editPart == 1) editClock.tm_mon = (editClock.tm_mon + d + 12) % 12;
      if (editPart == 2) editClock.tm_year = constrain(editClock.tm_year + d, 120, 199);
      editClock.tm_mday = constrain(editClock.tm_mday, 1, daysInMonth(editClock.tm_year + 1900, editClock.tm_mon + 1));
      break;
    case 5:
      if (editPart == 0) editClock.tm_hour = (editClock.tm_hour + d + 24) % 24;
      else editClock.tm_min = (editClock.tm_min + d + 60) % 60;
      break;
    case 6:
      if (editPart == 0) editStart = ((editStart / 60 + d + 24) % 24) * 60 + editStart % 60;
      else editStart = editStart / 60 * 60 + (editStart % 60 + d + 60) % 60;
      break;
  }
}

void confirmSetting() {
  switch (selectedSetting) {
    case 0:
      soilTarget = editValue;
      break;
    case 1:
      lightDistance = editValue;
      break;
    case 2:
      lightDuration = editValue;
      break;
    case 3:
      autoMode = editValue;
      break;
    case 4: {
      struct tm t = clockFields();
      t.tm_year = editClock.tm_year;
      t.tm_mon = editClock.tm_mon;
      t.tm_mday = editClock.tm_mday;
      applyClock(t);
      dateConfirmed = clockDraft;
      break;
    }
    case 5: {
      struct tm t = clockFields();
      t.tm_hour = editClock.tm_hour;
      t.tm_min = editClock.tm_min;
      t.tm_sec = 0;
      applyClock(t);
      timeConfirmed = clockDraft;
      break;
    }
    case 6:
      lightStart = editStart;
      break;
  }
  if (dateConfirmed && timeConfirmed) clockReady = true;
  controlWater();
  if (selectedSetting < 4 || selectedSetting == 6) saveSettings();
  controlLight();
}
// All seven editable settings plus the calculated Light end fit on one page.
void drawSettingsScreen(bool force) {
  const char* labels[] = {"Soil target", "Light distance", "Light duration", "Mode", "Date", "Time", "Light start", "Light end"};
  static char oldText[8][20] = {};
  static int oldFlags[8] = {};
  static int oldMode = -1;
  for (int i = 0; i < 8; i++) {
    int y = 34 + i * 22;
    bool selected = settingsMode > 0 && selectedSetting == i, editing = settingsMode == 2 && selected;
    int v = editing ? editValue : getSettingValue(i);
    char text[20] = {};
    struct tm t = editing ? editClock : clockFields();
    int m = editing ? editStart : lightStart;
    switch (i) {
      case 0:
        snprintf(text, sizeof(text), "%d%%", v);
        break;
      case 1:
        snprintf(text, sizeof(text), "%d cm", v);
        break;
      case 2:
        snprintf(text, sizeof(text), "%d h", v);
        break;
      case 3:
        snprintf(text, sizeof(text), "%s", v ? "AUTO" : "MANUAL");
        break;
      case 4:
        snprintf(text, sizeof(text), "%02d.%02d.%04d", t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
        break;
      case 5:
        snprintf(text, sizeof(text), "%02d:%02d", t.tm_hour, t.tm_min);
        break;
      case 7:
        m = (lightStart + lightDuration * 60) % 1440; // fall through
      case 6:
        snprintf(text, sizeof(text), "%02d:%02d", m / 60, m % 60);
        break;
    }
    int flags = (selected ? 1 : 0) + (editing ? 2 + 4 * editPart : 0);
    if (!force && flags == oldFlags[i] && !strcmp(text, oldText[i])) continue;
    uint16_t color = editing ? YELLOW_COLOR : GREEN_COLOR;
    tft.fillRoundRect(8, y, 224, 20, 4, selected ? SELECT_COLOR : CARD_COLOR);
    serviceWaterDuringUI();
    if (selected) tft.drawRoundRect(8, y, 224, 20, 4, color);
    drawText(14, y + 6, labels[i], i == 7 ? GRAY_COLOR : ST77XX_WHITE);
    int size = 2;
    if (textWidth(labels[i], 1) + textWidth(text, size) + 16 > 210) size = 1;
    int x = 224 - textWidth(text, size), ty = y + (20 - 8 * size) / 2;
    drawText(x, ty, text, editing && i >= 4 ? GREEN_COLOR : i == 7 ? GRAY_COLOR : color, size);
    if (editing && i >= 4) {
      int offset = editPart * 3, len = (i == 4 && editPart == 2) ? 4 : 2;
      char part[5] = {0};
      memcpy(part, text + offset, len);
      drawText(x + offset * 6 * size, ty, part, YELLOW_COLOR, size);
    }
    strcpy(oldText[i], text);
    oldFlags[i] = flags;
  }
  if (force || oldMode != settingsMode) {
    drawFooter(settingsMode == 0 ? "PUSH: Select" : settingsMode == 1 ? "PUSH: Edit | K0: Back" : "PUSH: Next | K0: Cancel");
    oldMode = settingsMode;
  }
}

// --- Screen Manager ---

void drawCurrentScreen() {
  switch (currentScreen) {
    case HOME:
      drawHomeScreen();
      break;

    case SOIL:
      drawSoilScreen();
      break;

    case WATERING:
      drawWateringScreen();
      break;

    case LIGHTING:
      drawLightingScreen();
      break;

    case SETTINGS:
      clearScreen();
      drawHeader("SETTINGS");
      drawSettingsScreen(true);
      break;
  }
}

// --- Encoder Rotation ---

void handleRotation(int direction) {
  if (motion) finishHeightMotion();
  resetHeightWait();
  manualHeld = true;
  downTiming = false;

  if (currentScreen == SETTINGS && settingsMode > 0) {
    if (settingsMode == 1) {
      selectedSetting =
          (selectedSetting + direction + SETTING_COUNT) % SETTING_COUNT;
    } else {
      changeSettingValue(direction);
    }

    drawSettingsScreen(false);
  } else {
    currentScreen =
        (currentScreen + direction + SCREEN_COUNT) % SCREEN_COUNT;

    settingsMode = 0;
    selectedSetting = 0;

    drawCurrentScreen();
  }
}

// --- Push Button ---

void handlePush() {
  if (currentScreen != SETTINGS) {
    return;
  }

  if (settingsMode == 0) {
    settingsMode = 1;
    selectedSetting = 0;
  } else if (settingsMode == 1) {
    editValue = getSettingValue(selectedSetting);
    editPart = 0;
    editClock = clockFields();
    editStart = lightStart;
    settingsMode = 2;
  } else {
    int lastPart = selectedSetting == 4 ? 2 : selectedSetting >= 5 ? 1 : 0;
    if (editPart < lastPart) editPart++;
    else {
      confirmSetting();
      settingsMode = 1;
    }
  }

  drawSettingsScreen(false);
}

// --- Back Button ---

void handleBack() {
  if (motion) finishHeightMotion();
  resetHeightWait();

  if (currentScreen == SETTINGS && settingsMode > 0) {
    settingsMode--;

    drawSettingsScreen(false);
  } else {
    settingsMode = 0;
    currentScreen = HOME;

    drawCurrentScreen();
  }
}

// --- Read Encoder And Buttons ---

void handleEncoder() {
  unsigned long now = millis();

  int direction = 0;
  portENTER_CRITICAL(&encoderMux);
  if (encoderPending > 0) {
    direction = 1;
    --encoderPending;
  } else if (encoderPending < 0) {
    direction = -1;
    ++encoderPending;
  }
  portEXIT_CRITICAL(&encoderMux);
  if (direction) handleRotation(-direction);

  // PUSH

  bool currentPush = digitalRead(ENCODER_PUSH);

  if (currentPush == LOW && lastPush == HIGH) {
    if (now - lastPushTime >= 50) {
      lastPushTime = now;

      handlePush();
    }
  }

  lastPush = currentPush;

  // K0: short back, long enable/disable
  static unsigned long kStart = 0;
  static bool longDone = false;
  bool currentK0 = digitalRead(BUTTON_K0);
  if (currentK0 == LOW && lastK0 == HIGH) {
    kStart = now;
    longDone = false;
  }
  if (currentK0 == LOW && !longDone && now - kStart >= 1000) {
    longDone = true;
    systemEnabled = !systemEnabled;
    if (motion) finishHeightMotion();
    resetHeightWait();
    controlWater();
    controlLight();
    drawCurrentScreen();
  }
  if (currentK0 == HIGH && lastK0 == LOW && !longDone && now - kStart >= 30) handleBack();
  lastK0 = currentK0;
}

// --- Update Display ---

void updateDisplay() {
  for (int i = 0; i < 3; i++) {
    if (soilPercent[i] == oldSoil[i]) {
      continue;
    }

    if (currentScreen == HOME) {
      drawHomePlant(i);
    } else if (currentScreen == SOIL) {
      drawPlant(i + 1, soilPercent[i], SOIL_START + i * SOIL_STEP);

      oldSoil[i] = soilPercent[i];
    }
  }
}

// --- Serial Monitor ---

void printSensorData() {
  Serial.printf(
    "P1: %d (%d%%) | P2: %d (%d%%) | P3: %d (%d%%)\n",
    soilRaw[0], soilPercent[0],
    soilRaw[1], soilPercent[1],
    soilRaw[2], soilPercent[2]
  );
}

// --- Setup ---

void bootRow(int row, const char* name, const char* status, uint16_t color) {
  int y = 52 + row * 27;
  tft.fillRoundRect(8, y, 224, 23, 4, CARD_COLOR);
  drawText(15, y + 8, name, ST77XX_WHITE);
  drawText(224 - textWidth(status, 1), y + 8, status, color);
  tft.fillRect(8, 193, (row + 1) * 224 / 5, 7, GREEN_COLOR);
}

void setup() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(valvePins[i], LOW);
    pinMode(valvePins[i], OUTPUT);
  }
  digitalWrite(PUMP_PIN, LOW);
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  motor.setMaxSpeed(500);
  motor.disableOutputs();

  setenv("TZ", "UTC0", 1);
  tzset();
  Serial.begin(115200, SERIAL_8N1, -1, 1);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(TFT_WIDTH, TFT_HEIGHT, SPI_MODE3);
  tft.setSPISpeed(TFT_SPEED);
  tft.setRotation(3);
  tft.setTextWrap(false);
  tft.fillScreen(BG_COLOR);
  // Startup logo.
  tft.drawFastVLine(118, 90, 50, GREEN_COLOR);
  tft.drawFastVLine(120, 90, 50, GREEN_COLOR);
  tft.fillTriangle(120, 108, 112, 108, 104, 106, GREEN_COLOR);
  tft.fillTriangle(120, 108, 104, 106, 98, 106, GREEN_COLOR);
  tft.fillTriangle(120, 108, 98, 106, 92, 102, GREEN_COLOR);
  tft.fillTriangle(120, 108, 92, 102, 88, 100, GREEN_COLOR);
  tft.fillTriangle(120, 108, 88, 100, 84, 96, GREEN_COLOR);
  tft.fillTriangle(120, 108, 84, 96, 80, 92, GREEN_COLOR);
  tft.fillTriangle(120, 108, 80, 92, 78, 86, GREEN_COLOR);
  tft.fillTriangle(120, 108, 78, 86, 76, 82, GREEN_COLOR);
  tft.fillTriangle(120, 108, 76, 82, 74, 74, GREEN_COLOR);
  tft.fillTriangle(120, 108, 74, 74, 74, 68, GREEN_COLOR);
  tft.fillTriangle(120, 108, 74, 68, 74, 60, GREEN_COLOR);
  tft.fillTriangle(120, 108, 74, 60, 82, 60, GREEN_COLOR);
  tft.fillTriangle(120, 108, 82, 60, 88, 62, GREEN_COLOR);
  tft.fillTriangle(120, 108, 88, 62, 94, 64, GREEN_COLOR);
  tft.fillTriangle(120, 108, 94, 64, 100, 66, GREEN_COLOR);
  tft.fillTriangle(120, 108, 100, 66, 106, 70, GREEN_COLOR);
  tft.fillTriangle(120, 108, 106, 70, 110, 74, GREEN_COLOR);
  tft.fillTriangle(120, 108, 110, 74, 112, 78, GREEN_COLOR);
  tft.fillTriangle(120, 108, 112, 78, 116, 82, GREEN_COLOR);
  tft.fillTriangle(120, 108, 116, 82, 118, 88, GREEN_COLOR);
  tft.fillTriangle(120, 108, 118, 88, 120, 94, GREEN_COLOR);
  tft.fillTriangle(120, 108, 120, 94, 120, 100, GREEN_COLOR);
  tft.fillTriangle(120, 108, 120, 100, 120, 108, GREEN_COLOR);
  tft.fillTriangle(120, 96, 120, 88, 122, 82, GREEN_COLOR);
  tft.fillTriangle(120, 96, 122, 82, 124, 76, GREEN_COLOR);
  tft.fillTriangle(120, 96, 124, 76, 126, 70, GREEN_COLOR);
  tft.fillTriangle(120, 96, 126, 70, 128, 64, GREEN_COLOR);
  tft.fillTriangle(120, 96, 128, 64, 132, 60, GREEN_COLOR);
  tft.fillTriangle(120, 96, 132, 60, 136, 58, GREEN_COLOR);
  tft.fillTriangle(120, 96, 136, 58, 142, 54, GREEN_COLOR);
  tft.fillTriangle(120, 96, 142, 54, 148, 52, GREEN_COLOR);
  tft.fillTriangle(120, 96, 148, 52, 154, 50, GREEN_COLOR);
  tft.fillTriangle(120, 96, 154, 50, 160, 50, GREEN_COLOR);
  tft.fillTriangle(120, 96, 160, 50, 168, 50, GREEN_COLOR);
  tft.fillTriangle(120, 96, 168, 50, 168, 58, GREEN_COLOR);
  tft.fillTriangle(120, 96, 168, 58, 168, 64, GREEN_COLOR);
  tft.fillTriangle(120, 96, 168, 64, 166, 70, GREEN_COLOR);
  tft.fillTriangle(120, 96, 166, 70, 164, 76, GREEN_COLOR);
  tft.fillTriangle(120, 96, 164, 76, 160, 80, GREEN_COLOR);
  tft.fillTriangle(120, 96, 160, 80, 156, 84, GREEN_COLOR);
  tft.fillTriangle(120, 96, 156, 84, 152, 88, GREEN_COLOR);
  tft.fillTriangle(120, 96, 152, 88, 148, 90, GREEN_COLOR);
  tft.fillTriangle(120, 96, 148, 90, 142, 94, GREEN_COLOR);
  tft.fillTriangle(120, 96, 142, 94, 136, 94, GREEN_COLOR);
  tft.fillTriangle(120, 96, 136, 94, 128, 96, GREEN_COLOR);
  tft.fillTriangle(120, 96, 128, 96, 120, 96, GREEN_COLOR);
  tft.drawLine(92, 78, 118, 106, BG_COLOR);
  tft.drawLine(150, 68, 122, 94, BG_COLOR);
  centeredText(0, TFT_WIDTH, 153, "Smart Garden", GREEN_COLOR, 3);
  centeredText(0, TFT_WIDTH, 188, "AUTOMATED GROWING SYSTEM", ST77XX_WHITE, 1);
  centeredText(0, TFT_WIDTH, 209, "v1.0", GRAY_COLOR, 1);
  delay(3000);
  clearScreen();
  centeredText(0, TFT_WIDTH, 13, "INITIALIZING", GREEN_COLOR, 2);
  tft.fillRect(8, 193, 224, 7, BAR_COLOR);
  loadSettings();
  bootRow(0, "Settings", "LOADED", GREEN_COLOR);
  Wire.begin(16, 17, 100000);
  ahtReady = aht.begin(&Wire);
  if (!ahtReady) Serial.println("AHT20 not found");
  Serial.println("I2C scan SDA=16 SCL=17:");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) Serial.printf("I2C found 0x%02X\n", addr);
  }
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  readClimate();
  bootRow(1, "Climate", climateAvailable ? "OK" : "ERROR", climateAvailable ? GREEN_COLOR : RED_COLOR);

  // Soil sensors

  for (int i = 0; i < 3; i++) {
    pinMode(soilPins[i], INPUT);
  }

  analogReadResolution(12);

  // Encoder

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  pinMode(ENCODER_PUSH, INPUT_PULLUP);
  pinMode(BUTTON_K0, INPUT_PULLUP);
  pinMode(UPPER_LIMIT, INPUT_PULLUP);

  encoderPrevious = encoderState();
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);
  lastPush = digitalRead(ENCODER_PUSH);
  lastK0 = digitalRead(BUTTON_K0);

  // Initial readings

  readSoilSensors();
  bool soilOK = true;
  for (int i = 0; i < 3; i++) if (soilRaw[i] < 100 || soilRaw[i] > 4000) soilOK = false;
  bootRow(2, "Soil inputs", soilOK ? "READ" : "CHECK", soilOK ? GREEN_COLOR : YELLOW_COLOR);
  for (int i = 0; i < 5; i++) {
    delay(200);
    readDistance();
  }
  bool distanceOK = sampleCount == 5 && plantDistance >= 0;
  bootRow(3, "Distance", distanceOK ? "OK" : "CHECK", distanceOK ? GREEN_COLOR : YELLOW_COLOR);
  bootRow(4, "Outputs", "OFF", GRAY_COLOR);
  delay(3000);
  centeredText(0, TFT_WIDTH, 216, "READY - HOLD K0", GREEN_COLOR, 1);
  delay(2000);
  currentScreen = HOME;

  drawCurrentScreen();

  Serial.println("Smart Garden v1.0 ST7789 started");
}

// --- Main Loop ---

void loop() {
  handleEncoder();
  readDistance();
  controlHeight();
  controlWater();
  controlLight();
  // Keep the motor serviced; defer slow I2C and display work during motion.
  if (motion) return;
  if (millis() - lastSensorUpdate >= sensorInterval) {
    lastSensorUpdate = millis();
    readSoilSensors();
    // Avoid slow AHT transactions during the timed watering sequence.
    if (!waterPhase) readClimate();
    Serial.printf("Climate: %.1f C / %.1f %% (valid=%d) | Distance: %.1f cm | %s\n",
      temperature, airHumidity, climateAvailable, plantDistance, heightStatus);
    printSensorData();
  }
  static unsigned long uiTick = 0;
  if (millis() - uiTick >= 250) {
    uiTick = millis();
    if (currentScreen == HOME) {
      updateHomeClock(false);
      drawClimateCards(false);
      updateHomeOutputs(false);
    }
    if (currentScreen == WATERING) updateWatering(false);
    if (currentScreen == LIGHTING) updateLighting(false);
    updateDisplay();
  }
}
