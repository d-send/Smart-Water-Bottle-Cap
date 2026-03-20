#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Adafruit_VL53L0X.h"
#include <Preferences.h>  // ✅ Added for non-volatile memory

// --- CONSTANTS & CONFIGURATION ---

#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
const int TOUCH_PIN = 3;  
const int LED_PIN   = 2;  
#define MPU6050_ADDR 0x69

const unsigned long DEBOUNCE_MS = 40;
const unsigned long MULTI_GAP_MS = 300;
const unsigned long DISPLAY_TIMEOUT_MS = 15000;
const unsigned long SETTING_IDLE_TIMEOUT_MS = 3000;
const unsigned long MPU_READ_INTERVAL_MS = 200; 

const int SAMPLE_INTERVAL = 500;  
const int AVG_PERIOD = 10000;     
const int MAX_DEVIATION = 10;     
const float crossArea_dm2 = 0.385;
const float TILT_THRESHOLD_DEGREES = 10.0; 
const float STABILITY_CHANGE_THRESHOLD = 5; 
#define MAX_SAMPLES (AVG_PERIOD / SAMPLE_INTERVAL)
int samples[MAX_SAMPLES];

const unsigned long STABILITY_WAIT_MS = 15000; 

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
Preferences prefs;   // ✅ Create preferences object

// --- GLOBAL STATE VARIABLES ---
float initialdistance = 0;
float lastdistance = 0;
float initialVolume_dm3 = 0;
float consumedVolume_dm3 = 0.0; 

float lastAngleX = 0.0; 
float lastAngleY = 0.0; 
bool prev_unstable = false;
unsigned long lastSensorReadTime = 0; 
unsigned long stabilityCheckStartTime = 0; 
bool waitingForStability = false;

float volumeLimitLiters = 0.0;   
float consumedVolume = 0.0; 
int settingValue = 0;
unsigned long lastvolumesettime = 0;
float lastdayremaing = 0;

volatile int touchCount = 0;
unsigned long lastTouchTime = 0;
unsigned long lastDebounceTime = 0;
int lastStableState = LOW;
bool waitingForMore = false;

bool displayAwake = false;
bool inSettingMode = false;
bool alreadyreset = false;

// --- FUNCTION DECLARATIONS ---
void setupI2C();
void initOLED();
void initMPU6050();
void readMPU6050Angles(float&, float&);
bool isTilted(float, float);
bool isStable(float, float);
float getAverageDistanceDM();
void updatevolume();
void handleVolumeSensing(unsigned long);
void handleTouch();
void classifyTouch(int);
void displaySleep();
void displayStatus();
void displayLimitSetting();
void handleDisplayTimeout();
void dayreset();

// --- SETUP ---
void setup() {
  Serial.begin(115200);
  pinMode(TOUCH_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  
  setupI2C();
  initOLED();
  displaySleep();

  if (!lox.begin()) {
    Serial.println("❌ Failed to find VL53L0X sensor!");
    while (1);
  }
  Serial.println("✅ VL53L0X sensor initialized!");
  initMPU6050();
  Serial.println("MPU6050 Ready.");

  // ✅ Load saved data from Preferences
  prefs.begin("bottleData", false);
  volumeLimitLiters = prefs.getFloat("volLimit", 0.0);
  consumedVolume = prefs.getFloat("consumed", 0.0);
  lastdayremaing = prefs.getFloat("lastRemain", 0.0);
  alreadyreset = prefs.getBool("alreadyReset", false);
  prefs.end();

  Serial.printf("🔹 Loaded from memory -> Limit: %.1f L | Used: %.1f L | Remain: %.1f L | Reset: %d\n",
                volumeLimitLiters, consumedVolume, lastdayremaing, alreadyreset);

  delay(500);
  initialdistance = getAverageDistanceDM();
  lastdistance = initialdistance;
  Serial.printf("Initial distance: %.2f dm\n", initialdistance);

  Serial.println("✅ System Ready (Sleep Mode)");
  lastTouchTime = millis();
}

// --- LOOP ---
void loop() {
  unsigned long now = millis();
  handleVolumeSensing(now);
  handleTouch();
  if (displayAwake && !inSettingMode) displayStatus();
  handleDisplayTimeout();
  dayreset();
  delay(10);
}

// --- MEMORY SAVE HELPER ---
void saveToPreferences() {
  prefs.begin("bottleData", false);
  prefs.putFloat("volLimit", volumeLimitLiters);
  prefs.putFloat("consumed", consumedVolume);
  prefs.putFloat("lastRemain", lastdayremaing);
  prefs.putBool("alreadyReset", alreadyreset);
  prefs.end();
  Serial.println("💾 Data saved to flash memory.");
}

// --- MPU/VL53L0X HANDLING ---
void handleVolumeSensing(unsigned long now) {
  float currentAngleX, currentAngleY;

  if (now - lastSensorReadTime >= MPU_READ_INTERVAL_MS) {
    readMPU6050Angles(currentAngleX, currentAngleY);
    lastSensorReadTime = now;
    
    bool tilted = isTilted(currentAngleX, currentAngleY);
    bool stable = isStable(currentAngleX, currentAngleY);

    if (stable && !tilted) {
      lastAngleX = currentAngleX;
      lastAngleY = currentAngleY;
    }

    if (!stable || tilted) {
      prev_unstable = true;
      waitingForStability = false;
    } 
    
    if (stable && !tilted && prev_unstable && !waitingForStability) {
      stabilityCheckStartTime = now;
      waitingForStability = true;
    }
  }

  if (waitingForStability && (now - stabilityCheckStartTime >= STABILITY_WAIT_MS)) {
    float newAngleX, newAngleY;
    readMPU6050Angles(newAngleX, newAngleY);

    if (isStable(newAngleX, newAngleY) && !isTilted(newAngleX, newAngleY)) {
        updatevolume();
        prev_unstable = false;
    }
    waitingForStability = false;
  }
}

// --- TOUCH HANDLING ---
void handleTouch() {
  int raw = digitalRead(TOUCH_PIN);
  unsigned long now = millis();

  if (raw != lastStableState && now - lastDebounceTime >= DEBOUNCE_MS) {
    lastStableState = raw;
    lastDebounceTime = now;
    if (raw == HIGH) {
      touchCount++;
      waitingForMore = true;
      lastTouchTime = now;
      Serial.printf("Tap #%d detected\n", touchCount);
    }
  }

  if (waitingForMore && (now - lastTouchTime >= MULTI_GAP_MS)) {
    classifyTouch(touchCount); 
    touchCount = 0;
    waitingForMore = false;
  }
}

// --- CLASSIFY TOUCH ---
void classifyTouch(int count) {
  if (count == 1) {
    Serial.println("➡ Single Touch");
  } else if (count == 2) {
    Serial.println("➡ Double Touch - Wake Display");
    displayAwake = true;
    inSettingMode = false;
    lastTouchTime = millis();
  } else if (count == 3 && displayAwake) {
    Serial.println("➡ Triple Touch - Enter Setting Mode");
    displayAwake = true;
    inSettingMode = true;
    displayLimitSetting();
  }
}

// --- DISPLAY TIMEOUT ---
void handleDisplayTimeout() {
  if (displayAwake && !inSettingMode && millis() - lastTouchTime > DISPLAY_TIMEOUT_MS) {
    displaySleep();
    displayAwake = false;
  }
}

// --- OLED INIT ---
void setupI2C() { Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN); }

void initOLED() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 init failed!"));
  }
  display.clearDisplay();
  display.display();
}

// --- DAY RESET ---
void dayreset() {
  if (millis() - lastvolumesettime >= 60*60*24*1000 && !alreadyreset) { 
    lastdayremaing = volumeLimitLiters - consumedVolume;
    if (lastdayremaing < 0) lastdayremaing = 0;
    consumedVolume = 0;
    alreadyreset = true;
    saveToPreferences();   // ✅ Save after reset
    Serial.println("✅ Daily consumption reset & saved.");
  }
}

// --- DISPLAY FUNCTIONS ---
void displaySleep() {
  display.clearDisplay();
  display.display();
}

void displayStatus() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("  10:30   |   11/04  ");
  display.drawFastHLine(0, 10, SCREEN_WIDTH, SSD1306_WHITE);

  float remaining = volumeLimitLiters - consumedVolume;
  if (remaining < 0) remaining = 0;

  display.setTextSize(2);
  display.setCursor(0, 18);
  display.printf("Goal:%.1f", volumeLimitLiters);

  display.setCursor(0, 34);
  display.printf("Used:%.1f", consumedVolume);

  display.setTextSize(1);
  display.setCursor(0, 52);
  display.printf("Remain: %.1f L", remaining);
  display.display();
}

// --- LIMIT SETTING ---
void displayLimitSetting() {
  unsigned long lastInputTime = millis();
  bool confirmed = false;
  int settingTouchCount = 0;
  unsigned long touchStart = 0;
  const unsigned long doubleTouchGap = 200;

  Serial.println("⚙️ Entering Limit Setting Mode");

  while (inSettingMode) { 
    unsigned long now = millis();
    int raw = digitalRead(TOUCH_PIN);

    static int lastState = LOW;
    static unsigned long lastDebounce = 0;
    if (raw != lastState && now - lastDebounce > 50) {
      lastState = raw;
      lastDebounce = now;
      if (raw == HIGH) {
        settingTouchCount++;
        touchStart = now;
        lastInputTime = now;
      }
    }

    if (settingTouchCount == 2 && (now - touchStart < doubleTouchGap)) {
      volumeLimitLiters = (float)settingValue;
      lastdayremaing = volumeLimitLiters - consumedVolume;
      if (lastdayremaing < 0) lastdayremaing = 0;
      consumedVolume = 0;
      lastvolumesettime = millis();
      confirmed = true;
      alreadyreset = false;
      saveToPreferences();   // ✅ Save new settings
      break;
    }

    if (settingTouchCount == 1 && (now - touchStart > doubleTouchGap)) {
      settingValue++;
      if (settingValue > 15) settingValue = 0;
      settingTouchCount = 0;
    }

    if (now - lastInputTime > SETTING_IDLE_TIMEOUT_MS) {
      confirmed = false;
      break;
    }

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("  SET DAILY GOAL (L) ");
    display.drawFastHLine(0, 10, SCREEN_WIDTH, SSD1306_WHITE);
    display.setCursor(0, 14);
    display.println("1 Tap: +1L");
    display.println("2 Taps: Save");
    display.setTextSize(4);
    display.setCursor(30, 38);
    display.printf("%2d", settingValue);
    display.display();
    delay(10);
  }

  display.clearDisplay();
  display.setTextSize(2);
  if (confirmed) display.printf("Saved: %dL", settingValue);
  else display.println("Cancelled");
  display.display();
  delay(1200);
  inSettingMode = false;
  displayAwake = true;
  lastTouchTime = millis();
  displayStatus();
}

// --- VOLUME UPDATE ---
void updatevolume() {
  float current_distance = getAverageDistanceDM();
  float delta_distance = current_distance - lastdistance;
  float delta_volume = delta_distance * crossArea_dm2;

  if (delta_distance > 0.05) { 
    consumedVolume += delta_volume;
    saveToPreferences();   // ✅ Save after change
  } 
  else if (delta_distance < -0.2) {
    Serial.println("🔄 Bottle refilled.");
  }
  lastdistance = current_distance;
}

// --- SENSOR FUNCTIONS ---
float getAverageDistanceDM() {
  unsigned long startTime = millis();
  int sampleCount = 0;
  while (millis() - startTime < AVG_PERIOD) {
    VL53L0X_RangingMeasurementData_t measure;
    lox.rangingTest(&measure, false);
    if (measure.RangeStatus != 4 && sampleCount < MAX_SAMPLES) {
      samples[sampleCount++] = measure.RangeMilliMeter;
    }
    delay(SAMPLE_INTERVAL);
  }

  if (sampleCount == 0) return lastdistance;
  long sum = 0;
  for (int i = 0; i < sampleCount; i++) sum += samples[i];
  float mean = (float)sum / sampleCount;
  long filteredSum = 0; int filteredCount = 0;
  for (int i = 0; i < sampleCount; i++) {
    if (abs(samples[i] - mean) <= MAX_DEVIATION) {
      filteredSum += samples[i]; filteredCount++;
    }
  }
  float avg_mm = (filteredCount > 0) ? (float)filteredSum / filteredCount : mean;
  return avg_mm / 100.0;
}

void initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission(true);
}

void readMPU6050Angles(float& angleX, float& angleY) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);   
  Wire.endTransmission(false); 
  Wire.requestFrom(MPU6050_ADDR, 6, true);
  int16_t Ax = Wire.read() << 8 | Wire.read();
  int16_t Ay = Wire.read() << 8 | Wire.read();
  int16_t Az = Wire.read() << 8 | Wire.read();
  float accX = (float)Ax / 16384.0;
  float accY = (float)Ay / 16384.0;
  float accZ = (float)Az / 16384.0;
  angleX = atan2(accY, sqrt(accX*accX + accZ*accZ)) * 180.0 / PI; 
  angleY = atan2(-accX, sqrt(accY*accY + accZ*accZ)) * 180.0 / PI; 
}

bool isTilted(float angleX, float angleY) {
  return (abs(angleX) > TILT_THRESHOLD_DEGREES) || (abs(angleY) > TILT_THRESHOLD_DEGREES);
}

bool isStable(float currentAngleX, float currentAngleY) {
  float deltaX = abs(currentAngleX - lastAngleX);
  float deltaY = abs(currentAngleY - lastAngleY);
  return !(deltaX > STABILITY_CHANGE_THRESHOLD || deltaY > STABILITY_CHANGE_THRESHOLD);
}
