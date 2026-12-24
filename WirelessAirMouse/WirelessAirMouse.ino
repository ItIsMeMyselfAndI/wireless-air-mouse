#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_mac.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <driver/gpio.h>
#define USE_NIMBLE
#include <NimBLEDevice.h>
#include <BleMouse.h>

// ============================================================================
// Board Selection & Pin Mapping (Default: Seeed Studio XIAO ESP32-S3)
// To switch boards: comment out BOARD_XIAO_ESP32_S3 and uncomment another
// ============================================================================
#define BOARD_XIAO_ESP32_S3
// #define BOARD_ESP32_C3
// #define BOARD_ESP32_S3

#if !defined(BOARD_XIAO_ESP32_S3) && !defined(BOARD_ESP32_C3) && !defined(BOARD_ESP32_S3)
  #if defined(ARDUINO_XIAO_ESP32S3)
    #define BOARD_XIAO_ESP32_S3
  #elif defined(CONFIG_IDF_TARGET_ESP32S3) || defined(ARDUINO_ESP32S3_DEV)
    #define BOARD_ESP32_S3
  #else
    #define BOARD_ESP32_C3 // Default fallback
  #endif
#endif

#if defined(BOARD_XIAO_ESP32_S3)
  #define BOARD_NAME     "Seeed Studio XIAO ESP32-S3"
  #define DEVICE_NAME    "XIAO ESP32-S3 Air Mouse"
  #define PIN_SDA        5    // MPU-6050 SDA -> D4 / GPIO 5
  #define PIN_SCL        6    // MPU-6050 SCL -> D5 / GPIO 6
  #define BTN_LEFT       3    // Left click -> D2 / GPIO 3
  #define BTN_SCROLL     44   // Scroll button -> D7 / GPIO 44
  #define BTN_RIGHT      4    // Right click -> D3 / GPIO 4
  #define PIN_LED_CALIB  7    // Calibrated LED (D1) -> D8 / GPIO 7
  #define PIN_LED_BTN    8    // Button Activity LED (D2) -> D9 / GPIO 8
  #define LED_PIN        21   // Onboard User LED (Active-LOW) -> GPIO 21
  #define HAS_RGB_LED    0
#elif defined(BOARD_ESP32_S3)
  #define BOARD_NAME     "ESP32-S3 Super Mini"
  #define DEVICE_NAME    "ESP32-S3 Air Mouse"
  #define PIN_SDA        11   // MPU-6050 SDA -> GPIO 11
  #define PIN_SCL        12   // MPU-6050 SCL -> GPIO 12
  #define BTN_SCROLL     5    // Scroll button -> GPIO 5
  #define BTN_LEFT       6    // Left click -> GPIO 6
  #define BTN_RIGHT      7    // Right click -> GPIO 7
  #define PIN_LED_CALIB  1    // Calibrated Green LED -> GPIO 1
  #define PIN_LED_BTN    2    // Button Activity LED -> GPIO 2
  #define LED_PIN        48   // Onboard WS2812 RGB LED -> GPIO 48
  #define HAS_RGB_LED    1
#elif defined(BOARD_ESP32_C3)
  #define BOARD_NAME     "ESP32-C3 Super Mini"
  #define DEVICE_NAME    "ESP32-C3 Air Mouse"
  #define PIN_SDA        2    // MPU-6050 SDA -> GPIO 2
  #define PIN_SCL        3    // MPU-6050 SCL -> GPIO 3
  #define BTN_SCROLL     10   // Scroll button -> GPIO 10
  #define BTN_LEFT       20   // Left click -> GPIO 20
  #define BTN_RIGHT      21   // Right click -> GPIO 21
  #define PIN_LED_CALIB  5    // Calibrated Green LED -> GPIO 5
  #define PIN_LED_BTN    6    // Button Activity LED -> GPIO 6
  #define LED_PIN        8    // Onboard Blue LED (Active-LOW) -> GPIO 8
  #define HAS_RGB_LED    0
#endif

#define MPU_ADDR         0x68

// --- BLE Mouse Instance & NVS Storage ---
BleMouse bleMouse(DEVICE_NAME, "Espressif", 100);
Preferences prefs;
bool forceRecalib = false;

// --- Sensor Calibration Offsets ---
float gy_offset = 0.0f;
float gz_offset = 0.0f;
float ax_offset = 0.0f;
float ay_offset = 0.0f;
float az_offset = 0.0f;

// Preserved across wake-from-sleep software reset so picking up the mouse
// doesn't require holding it flat to recalibrate every time
RTC_DATA_ATTR uint32_t rtcCalibMagic = 0;
RTC_DATA_ATTR float    rtcGyOffset   = 0.0f;
RTC_DATA_ATTR float    rtcGzOffset   = 0.0f;
RTC_DATA_ATTR uint32_t rtcWakeMagic  = 0;
const uint32_t CALIB_MAGIC = 0xA1B2C3D4;
const uint32_t WAKE_MAGIC  = 0xCAFE1234;

// --- 3-Stage Power Management Parameters ---
// Stage 1 (Rest):     10s idle -> 20Hz poll, 80MHz CPU, BLE connected (instant motion wake)
// Stage 2 (Standby):  2m idle  -> MPU 5Hz accel-only (~20uA), LEDs off, BLE connected (nudge wake)
// Stage 3 (Deep):    10m idle (or 2m disconnected) -> MPU off + ESP32 Deep Sleep (~20uA, click wake)
const unsigned long REST_TIMEOUT_MS       = 10000;   // 10 seconds -> Stage 1 (Light Sleep / Rest)
const unsigned long STANDBY_TIMEOUT_MS    = 120000;  // 2 minutes  -> Stage 2 (Standby / Idle)
const unsigned long DEEP_SLEEP_TIMEOUT_MS = 600000;  // 10 minutes -> Stage 3 (Deep Sleep)
const unsigned long DISCONN_SLEEP_MS      = 120000;  // 2 minutes disconnected -> Stage 3 (Deep Sleep)
const long          WAKE_ACCEL_DELTA      = 550;     // ~0.13g delta at +/-8g to wake from Standby

enum PowerState {
  POWER_ACTIVE,
  POWER_REST,
  POWER_STANDBY
};

uint32_t      activeCpuMhz     = 240;
unsigned long lastActivityTime = 0;
PowerState    powerState       = POWER_ACTIVE;
int16_t       standbyRefAx     = 0;
int16_t       standbyRefAy     = 0;
int16_t       standbyRefAz     = 0;
bool          hasStandbyRef       = false;
bool          wokeFromSleep       = false;
bool          isEnteringDeepSleep = false;

// --- Motion & Filter Parameters ---
const float Y_DEADZONE       = 2.0f;  // Deg/s deadband to filter pitch tremor
const float X_DEADZONE       = 1.8f;  // Deg/s deadband to filter yaw tremor
const float ALPHA            = 0.22f; // Low-pass filter smoothing factor
const float SENSITIVITY      = 0.40f; // Cursor sensitivity multiplier
const float SCROLL_THRESHOLD = 8.0f;  // Pitch accumulator threshold per wheel notch

// --- Motion / Scroll State ---
float smoothX = 0.0f;
float smoothY = 0.0f;
float scrollAccumulator = 0.0f;
bool isCalibrated = false;

// --- Shake-to-Sleep Gesture (Hold Left + Right + Scroll & Shake Left/Right 3x) ---
const float         SHAKE_GYRO_THRESHOLD     = 100.0f; // Deg/s yaw rate per shake swing
const int           SHAKE_REVERSALS_REQUIRED = 5;      // 3 back-and-forth cycles (L-R-L-R-L-R)
const unsigned long SHAKE_TIMEOUT_MS         = 1200;   // Max gap between swings before reset
const unsigned long DEEP_SLEEP_LOCKOUT_MS    = 3000;   // 3s input ignore before arming wake interrupt
const unsigned long HOLD_RECALIB_MS          = 3000;   // Hold all 3 buttons still for 3s to recalibrate

int           shakeDir       = 0;
int           shakeReversals = 0;
unsigned long lastShakeTime  = 0;
unsigned long allHeldStartMs = 0;
bool          recalibDoneInHold = false;

// --- Button Debounce Structure & Instances ---
const unsigned long DEBOUNCE_DELAY_MS = 30;

struct Button {
  const uint8_t pin;
  int lastReading;
  int stableState;
  unsigned long lastChangeTime;
};

Button btnLeft   = { BTN_LEFT,   HIGH, HIGH, 0 };
Button btnRight  = { BTN_RIGHT,  HIGH, HIGH, 0 };
Button btnScroll = { BTN_SCROLL, HIGH, HIGH, 0 };

// --- Onboard LED Helpers (WS2812 RGB on S3 vs Active-LOW Blue on C3) ---
static inline void setBoardLedOff() {
#if HAS_RGB_LED
  rgbLedWrite(LED_PIN, 0, 0, 0);
#else
  digitalWrite(LED_PIN, HIGH);
#endif
}

static inline void initBoardLed() {
#if HAS_RGB_LED
  rgbLedWrite(LED_PIN, 0, 0, 0);
#else
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
#endif
}

static inline void setBoardLedCalibrating() {
#if HAS_RGB_LED
  rgbLedWrite(LED_PIN, 60, 0, 0); // Red
#else
  digitalWrite(LED_PIN, LOW);     // ON (Active-LOW)
#endif
}

static inline void setBoardLedCalibrated() {
#if HAS_RGB_LED
  rgbLedWrite(LED_PIN, 0, 60, 0); // Green flash
  delay(500);
  rgbLedWrite(LED_PIN, 0, 0, 0);
#else
  digitalWrite(LED_PIN, HIGH);    // OFF
#endif
}

static inline void updateBoardLedActivity(bool anyPressed) {
#if HAS_RGB_LED
  if (btnLeft.stableState == LOW) {
    rgbLedWrite(LED_PIN, 0, 0, 50);   // Blue: Left click / drag
  } else if (btnRight.stableState == LOW) {
    rgbLedWrite(LED_PIN, 0, 50, 0);   // Green: Right click
  } else if (btnScroll.stableState == LOW) {
    rgbLedWrite(LED_PIN, 50, 25, 0);  // Amber: Scroll mode
  } else {
    rgbLedWrite(LED_PIN, 0, 0, 0);    // OFF
  }
#else
  digitalWrite(LED_PIN, anyPressed ? LOW : HIGH);
#endif
}

// ============================================================================
// Hardware & Sensor Initialization
// ============================================================================

void calibrateSensors() {
  Serial.println("Calibrating... Keep the sensor stationary and level.");

  setBoardLedCalibrating();
  delay(500); // Wait for hand placement/vibration to settle

  const int samples = 250;
  long rawAx = 0, rawAy = 0, rawAz = 0;
  long rawGy = 0, rawGz = 0;

  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);

    if (Wire.available() >= 14) {
      rawAx += (int16_t)((Wire.read() << 8) | Wire.read());
      rawAy += (int16_t)((Wire.read() << 8) | Wire.read());
      rawAz += (int16_t)((Wire.read() << 8) | Wire.read());
      Wire.read(); Wire.read(); // Skip temp
      Wire.read(); Wire.read(); // Skip Gyro X
      rawGy += (int16_t)((Wire.read() << 8) | Wire.read());
      rawGz += (int16_t)((Wire.read() << 8) | Wire.read());
    }
    delay(4);
  }

  // +/- 8g range (4096 LSB/g)
  ax_offset = ((float)rawAx / samples) / 4096.0f;
  ay_offset = ((float)rawAy / samples) / 4096.0f;
  az_offset = (((float)rawAz / samples) - 4096.0f) / 4096.0f; // 1g on Z-axis

  // +/- 500 deg/s range (65.5 LSB/(deg/s))
  gy_offset = ((float)rawGy / samples) / 65.5f;
  gz_offset = ((float)rawGz / samples) / 65.5f;

  // Save offsets in RTC memory and NVS flash so calibration persists across
  // disconnects, sleep, and battery unplug/power-off
  rtcGyOffset   = gy_offset;
  rtcGzOffset   = gz_offset;
  rtcCalibMagic = CALIB_MAGIC;

  prefs.begin("airmouse", false);
  prefs.putUInt("magic", CALIB_MAGIC);
  prefs.putFloat("gy_off", gy_offset);
  prefs.putFloat("gz_off", gz_offset);
  prefs.end();

  Serial.println("[SUCCESS] Calibration complete (saved to flash).");

  // Permanently turn ON Calibrated LED
  digitalWrite(PIN_LED_CALIB, HIGH);

  setBoardLedCalibrated();
}

bool loadCalibration() {
  if (rtcCalibMagic == CALIB_MAGIC) {
    gy_offset = rtcGyOffset;
    gz_offset = rtcGzOffset;
    return true;
  }

  prefs.begin("airmouse", true);
  uint32_t magic = prefs.getUInt("magic", 0);
  if (magic == CALIB_MAGIC) {
    gy_offset = prefs.getFloat("gy_off", 0.0f);
    gz_offset = prefs.getFloat("gz_off", 0.0f);
    prefs.end();

    rtcGyOffset   = gy_offset;
    rtcGzOffset   = gz_offset;
    rtcCalibMagic = CALIB_MAGIC;
    return true;
  }
  prefs.end();
  return false;
}

void sleepMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x40); // Set SLEEP bit in PWR_MGMT_1
  Wire.endTransmission();
}

void wakeMPU() {
  // Re-enable all accel + gyro axes (clears standby bits from low-power cycle mode)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6C);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00); // Clear SLEEP / CYCLE / TEMP_DIS in PWR_MGMT_1
  Wire.endTransmission();
  delay(30);
}

bool readRawAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6);
  if (Wire.available() < 6) return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void enterMPULowPowerMotionMode() {
  // Wake and ensure +/-8g accel range, then switch to 5 Hz Accel-Only Cycle Mode (~20 uA)
  wakeMPU();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x10); // Accel +/-8g
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6C);
  Wire.write(0x47); // LP_WAKE_CTRL = 5 Hz (0x40) | STBY_XG,YG,ZG (0x07)
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x28); // CYCLE=1, TEMP_DIS=1, SLEEP=0, CLKSEL=0 (internal 8MHz)
  Wire.endTransmission();
}

bool isLinkEncrypted() {
  NimBLEServer* pServer = NimBLEDevice::getServer();
  if (!pServer || pServer->getConnectedCount() == 0) return false;
  return pServer->getPeerInfo(0).isEncrypted();
}

void updateSleepBlink() {
  bool pulseOn = (millis() % 1000) < 200; // 200ms blink every 1s
  if (powerState == POWER_REST) {
    // Stage 1: Left LED (D1 / PIN_LED_CALIB) blinks, Right LED off
    digitalWrite(PIN_LED_CALIB, pulseOn ? HIGH : LOW);
    digitalWrite(PIN_LED_BTN, LOW);
  } else if (powerState == POWER_STANDBY) {
    // Stage 2: Right LED (D2 / PIN_LED_BTN) blinks, Left LED off
    digitalWrite(PIN_LED_CALIB, LOW);
    digitalWrite(PIN_LED_BTN, pulseOn ? HIGH : LOW);
  }
}

void wakeToActive() {
  lastActivityTime = millis();
  if (powerState == POWER_ACTIVE) return;

  PowerState prev = powerState;
  powerState = POWER_ACTIVE;

  if (prev == POWER_STANDBY) {
    wakeMPU();
    smoothX = 0.0f;
    smoothY = 0.0f;
    scrollAccumulator = 0.0f;
    Serial.println("[POWER] Woke from Standby -> Active.");
  } else {
    Serial.println("[POWER] Woke from Rest -> Active.");
  }

  if (isCalibrated) {
    digitalWrite(PIN_LED_CALIB, HIGH);
  }
  updateLEDStatus();
}

void enterRestMode() {
  if (powerState != POWER_ACTIVE) return;
  powerState = POWER_REST;
  digitalWrite(PIN_LED_BTN, LOW);
  setBoardLedOff();
  Serial.println("[POWER] Stage 1: Rest mode (20Hz scan, Left LED blinking).");
}

void enterStandbyMode() {
  if (powerState == POWER_STANDBY) return;
  powerState = POWER_STANDBY;
  digitalWrite(PIN_LED_CALIB, LOW);
  digitalWrite(PIN_LED_BTN, LOW);
  setBoardLedOff();

  // Switch MPU-6050 to 5 Hz accel-only cycle mode (gyros off, ~20 uA)
  enterMPULowPowerMotionMode();
  delay(220); // Wait for first cycle sample
  hasStandbyRef = readRawAccel(standbyRefAx, standbyRefAy, standbyRefAz);
  Serial.println("[POWER] Stage 2: Standby mode (MPU 5Hz accel-only, Right LED blinking).");
}

void waitForButtonWake(bool waitCooldown) {
  if (waitCooldown) {
    // Ignore inputs for 3s so lingering shakes/holds don't immediately re-wake the mouse
    delay(DEEP_SLEEP_LOCKOUT_MS);
  }

  // Wait until all 3 buttons are released before arming wake
  while (digitalRead(BTN_LEFT) == LOW ||
         digitalRead(BTN_RIGHT) == LOW ||
         digitalRead(BTN_SCROLL) == LOW) {
    delay(20);
  }
  delay(50); // Debounce release

  const uint8_t wakePins[3] = { BTN_LEFT, BTN_RIGHT, BTN_SCROLL };
  for (int i = 0; i < 3; i++) {
    gpio_wakeup_enable((gpio_num_t)wakePins[i], GPIO_INTR_LOW_LEVEL);
  }
  esp_sleep_enable_gpio_wakeup();

  // Stay asleep with BLE OFF until Left, Right, or Scroll is clicked.
  // Keep USB Serial alive when plugged into a host; use light sleep + 150ms fallback on battery.
  unsigned long lastWaitLog = 0;
  while (true) {
    if (Serial) {
      if (millis() - lastWaitLog >= 2000) {
        lastWaitLog = millis();
        Serial.printf("[POWER] Waiting for click to start BLE (L=%d R=%d S=%d)...\n",
                      digitalRead(BTN_LEFT), digitalRead(BTN_RIGHT), digitalRead(BTN_SCROLL));
      }
      delay(30);
    } else {
      esp_sleep_enable_timer_wakeup(150000); // 150ms safety fallback so it can never hang
      esp_light_sleep_start();
    }
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO ||
        digitalRead(BTN_LEFT) == LOW ||
        digitalRead(BTN_RIGHT) == LOW ||
        digitalRead(BTN_SCROLL) == LOW) {
      break;
    }
  }

  for (int i = 0; i < 3; i++) {
    gpio_wakeup_disable((gpio_num_t)wakePins[i]);
  }
  delay(50); // Debounce wake click
}

void enterDeepSleep(bool waitCooldown = false) {
  isEnteringDeepSleep = true;
  Serial.println("[POWER] Stage 3: Sleep (both LEDs blink 3x, BLE OFF, click Left/Right/Scroll to wake)...");
  Serial.flush();

  // Stage 3 indicator: blink both Left (D1) and Right (D2) LEDs 3 times before powering down
  setBoardLedOff();
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_CALIB, HIGH);
    digitalWrite(PIN_LED_BTN, HIGH);
    delay(150);
    digitalWrite(PIN_LED_CALIB, LOW);
    digitalWrite(PIN_LED_BTN, LOW);
    delay(150);
  }

  // Cleanly disconnect BLE host, stop advertising, and shut down NimBLE (clearAll=false
  // avoids calling delete on BleMouse's static callback object)
  sleepMPU();
  NimBLEDevice::stopAdvertising();
  NimBLEServer* pServer = NimBLEDevice::getServer();
  if (pServer) {
    std::vector<uint16_t> peers = pServer->getPeerDevices();
    for (uint16_t connHandle : peers) {
      pServer->disconnect(connHandle);
    }
  }
  delay(150); // Allow host to receive clean disconnect packet
  NimBLEDevice::stopAdvertising();
  NimBLEDevice::deinit(false);
  delay(20);

  waitForButtonWake(waitCooldown);

  // Restart cleanly so NimBLE initializes fresh when woken by a button click
  rtcWakeMagic = WAKE_MAGIC;
  ESP.restart();
}

void initMPU() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(100); // Prevent I2C bus hang if sensor is disconnected

  // Wake up MPU-6050 to configure registers
  wakeMPU();

  // Configure Accelerometer to +/- 8g (0x1C = 0x10)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();

  // Configure Gyroscope to +/- 500 deg/s (0x1B = 0x08)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  // Put sensor to sleep until a host connects
  sleepMPU();
}

void updateLEDStatus() {
  bool anyButtonPressed = (btnLeft.stableState == LOW) ||
                          (btnRight.stableState == LOW) ||
                          (btnScroll.stableState == LOW);

  // External button indicator LED
  digitalWrite(PIN_LED_BTN, anyButtonPressed ? HIGH : LOW);

  // Onboard status LED (WS2812 RGB on S3 vs Active-LOW Blue on C3)
  updateBoardLedActivity(anyButtonPressed);
}

// ============================================================================
// Handlers
// ============================================================================

bool readMotion(float &pitchRate, float &yawRate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);

  if (Wire.available() < 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temp
  Wire.read(); Wire.read(); // Skip Gyro X
  int16_t rawGy = (Wire.read() << 8) | Wire.read();
  int16_t rawGz = (Wire.read() << 8) | Wire.read();

  // Convert raw gyro to deg/s and remove calibrated offset
  // MPU rotated 90 deg CW (VCC North -> East): old +X is now +Y, +Z unchanged
  pitchRate = ((float)rawGy / 65.5f) - gy_offset; // Vertical (Pitch)
  yawRate   = ((float)rawGz / 65.5f) - gz_offset; // Horizontal (Yaw)

  // Deadzone suppression
  if (fabs(pitchRate) < Y_DEADZONE) pitchRate = 0.0f;
  if (fabs(yawRate)   < X_DEADZONE) yawRate   = 0.0f;

  // EMA smoothing
  smoothX = (smoothX * (1.0f - ALPHA)) + (yawRate * ALPHA);
  smoothY = (smoothY * (1.0f - ALPHA)) + (pitchRate * ALPHA);

  return true;
}

void handleScrollMode() {
  scrollAccumulator += smoothY;

  if (scrollAccumulator >= SCROLL_THRESHOLD) {
    bleMouse.move(0, 0, 1); // Scroll Up
    Serial.println("[SCROLL] Up");
    scrollAccumulator -= SCROLL_THRESHOLD;
  } else if (scrollAccumulator <= -SCROLL_THRESHOLD) {
    bleMouse.move(0, 0, -1); // Scroll Down
    Serial.println("[SCROLL] Down");
    scrollAccumulator += SCROLL_THRESHOLD;
  }
}

void handleCursorMovement() {
  scrollAccumulator = 0.0f;

  int moveX = (int)(-smoothX * SENSITIVITY);
  int moveY = (int)(-smoothY * SENSITIVITY);

  if (moveX != 0 || moveY != 0) {
    bleMouse.move(moveX, moveY);
  }
}

void triggerGestureDeepSleep() {
  Serial.println("[GESTURE] Left+Right+Scroll + 3x shake detected. Entering Deep Sleep (3s lockout)...");
  shakeDir = 0;
  shakeReversals = 0;

  // Release held buttons cleanly so host isn't stuck holding them
  bleMouse.release(MOUSE_LEFT);
  bleMouse.release(MOUSE_RIGHT);

  enterDeepSleep(true);
}

bool checkSleepGesture(float pitchRate, float yawRate) {
  bool allThreeHeld = (btnLeft.stableState == LOW) &&
                      (btnRight.stableState == LOW) &&
                      (btnScroll.stableState == LOW);
  unsigned long now = millis();

  if (!allThreeHeld) {
    shakeDir = 0;
    shakeReversals = 0;
    allHeldStartMs = 0;
    recalibDoneInHold = false;
    return false;
  }

  // Require the mouse to be steady (< 25 deg/s, allowing for uncalibrated drift) for 3s
  if (fabs(pitchRate) > 25.0f || fabs(yawRate) > 25.0f) {
    allHeldStartMs = now;
  } else if (!recalibDoneInHold && shakeReversals == 0 && (now - allHeldStartMs) >= HOLD_RECALIB_MS) {
    recalibDoneInHold = true;
    bleMouse.release(MOUSE_LEFT);
    bleMouse.release(MOUSE_RIGHT);
    Serial.println("[CALIB] 3-button still hold detected. Recalibrating...");
    calibrateSensors();
    smoothX = 0.0f;
    smoothY = 0.0f;
    scrollAccumulator = 0.0f;
    return true;
  }

  if (allHeldStartMs == 0) {
    allHeldStartMs = now;
  }

  if (shakeDir != 0 && (now - lastShakeTime) > SHAKE_TIMEOUT_MS) {
    shakeDir = 0;
    shakeReversals = 0;
    return false;
  }

  int newDir = 0;
  if (yawRate >= SHAKE_GYRO_THRESHOLD) {
    newDir = 1;
  } else if (yawRate <= -SHAKE_GYRO_THRESHOLD) {
    newDir = -1;
  }

  if (newDir != 0 && newDir != shakeDir) {
    if (shakeDir != 0) {
      shakeReversals++;
      Serial.printf("[GESTURE] Shake %d/%d\n", shakeReversals, SHAKE_REVERSALS_REQUIRED);
    }
    shakeDir = newDir;
    lastShakeTime = now;

    if (shakeReversals >= SHAKE_REVERSALS_REQUIRED) {
      triggerGestureDeepSleep();
      return true;
    }
  }
  return false;
}

void handleMotion(bool isScrollMode) {
  float pitch = 0.0f, yaw = 0.0f;
  if (!readMotion(pitch, yaw)) return;

  if (checkSleepGesture(pitch, yaw)) return;

  if (fabs(pitch) > 0.0f || fabs(yaw) > 0.0f) {
    wakeToActive();
  }

  if (isScrollMode) {
    handleScrollMode();
  } else {
    handleCursorMovement();
  }
}

void handleButtons() {
  unsigned long now = millis();

  // --- Left Button (Click & Drag / Pin 6) ---
  int readingLeft = digitalRead(btnLeft.pin);
  if (readingLeft != btnLeft.lastReading) {
    btnLeft.lastChangeTime = now;
  }
  if ((now - btnLeft.lastChangeTime) > DEBOUNCE_DELAY_MS) {
    if (readingLeft != btnLeft.stableState) {
      btnLeft.stableState = readingLeft;
      wakeToActive();
      if (btnLeft.stableState == LOW) {
        bleMouse.press(MOUSE_LEFT);
        Serial.println("[CLICK] Left Button Pressed");
      } else {
        bleMouse.release(MOUSE_LEFT);
        Serial.println("[RELEASE] Left Button Released");
      }
      updateLEDStatus();
    }
  }
  btnLeft.lastReading = readingLeft;

  // --- Right Button (Click / Pin 7) ---
  int readingRight = digitalRead(btnRight.pin);
  if (readingRight != btnRight.lastReading) {
    btnRight.lastChangeTime = now;
  }
  if ((now - btnRight.lastChangeTime) > DEBOUNCE_DELAY_MS) {
    if (readingRight != btnRight.stableState) {
      btnRight.stableState = readingRight;
      wakeToActive();
      if (btnRight.stableState == LOW) {
        bleMouse.press(MOUSE_RIGHT);
        Serial.println("[CLICK] Right Button Pressed");
      } else {
        bleMouse.release(MOUSE_RIGHT);
        Serial.println("[RELEASE] Right Button Released");
      }
      updateLEDStatus();
    }
  }
  btnRight.lastReading = readingRight;

  // --- Scroll Button / Button 2 (Pin 5) ---
  int readingScroll = digitalRead(btnScroll.pin);
  if (readingScroll != btnScroll.lastReading) {
    btnScroll.lastChangeTime = now;
  }
  if ((now - btnScroll.lastChangeTime) > DEBOUNCE_DELAY_MS) {
    if (readingScroll != btnScroll.stableState) {
      btnScroll.stableState = readingScroll;
      wakeToActive();
      if (btnScroll.stableState == LOW) {
        Serial.println("[CLICK] Scroll Button (Button 2) Pressed");
      } else {
        Serial.println("[RELEASE] Scroll Button (Button 2) Released");
      }
      updateLEDStatus();
    }
  }
  btnScroll.lastReading = readingScroll;
}

// ============================================================================
// Setup & Loop
// ============================================================================

void setup() {
  // Visual proof-of-boot: quick 2x flash on Left LED (D1) before Serial/BLE init
  pinMode(PIN_LED_CALIB, OUTPUT);
  for (int i = 0; i < 2; i++) {
    digitalWrite(PIN_LED_CALIB, HIGH);
    delay(60);
    digitalWrite(PIN_LED_CALIB, LOW);
    delay(60);
  }

  activeCpuMhz = getCpuFrequencyMhz();
  wokeFromSleep = (esp_reset_reason() == ESP_RST_SW && rtcWakeMagic == WAKE_MAGIC);
  rtcWakeMagic = 0; // Consume flag so next power-on/reset starts with BLE off

  Serial.begin(115200);
  // Skip USB wait when waking from sleep for fast BLE reconnect
  if (!wokeFromSleep) {
    while (!Serial && millis() < 3000) delay(10); // Wait up to 3s for USB CDC monitor
  }
  Serial.println(wokeFromSleep ? "Waking from sleep..." : "Booting...");

  // Initialize Onboard LED
  initBoardLed();

  // External LEDs
  pinMode(PIN_LED_CALIB, OUTPUT);
  digitalWrite(PIN_LED_CALIB, LOW);
  pinMode(PIN_LED_BTN, OUTPUT);
  digitalWrite(PIN_LED_BTN, LOW);

  // Buttons with internal pull-ups
  pinMode(btnLeft.pin, INPUT_PULLUP);
  pinMode(btnRight.pin, INPUT_PULLUP);
  pinMode(btnScroll.pin, INPUT_PULLUP);

  initMPU();

  // On cold boot / power-on, keep BLE OFF until user clicks Left, Right, or Scroll
  if (!wokeFromSleep) {
    Serial.printf("[POWER] Boot buttons (1=HIGH, 0=LOW): L=%d R=%d S=%d\n",
                  digitalRead(BTN_LEFT), digitalRead(BTN_RIGHT), digitalRead(BTN_SCROLL));
    Serial.println("[POWER] Powered on with BLE OFF. Click Left, Right, or Scroll to turn on Bluetooth.");
    Serial.flush();
    waitForButtonWake(false);
    Serial.println("[POWER] Button clicked! Turning on Bluetooth...");
  }

  // Holding Scroll + Left together on wake/boot forces a fresh calibration
  if (digitalRead(BTN_SCROLL) == LOW && digitalRead(BTN_LEFT) == LOW) {
    forceRecalib = true;
    Serial.println("[CALIB] Force recalibration requested.");
  }

  btnLeft.lastReading   = btnLeft.stableState   = digitalRead(btnLeft.pin);
  btnRight.lastReading  = btnRight.stableState  = digitalRead(btnRight.pin);
  btnScroll.lastReading = btnScroll.stableState = digitalRead(btnScroll.pin);

  bleMouse.begin();
  NimBLEDevice::setPower(ESP_PWR_LVL_P9); // Max TX power (+9 dBm) for stable BLE link

  // Explicitly configure advertising payload for Windows 11 & Android discovery
  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->stop();
  pAdv->setName(DEVICE_NAME);
  pAdv->setAppearance(0x03C2); // HID Mouse appearance
  pAdv->addServiceUUID(NimBLEUUID((uint16_t)0x1812)); // HID Service
  pAdv->addServiceUUID(NimBLEUUID((uint16_t)0x180F)); // Battery Service
  pAdv->enableScanResponse(true);
  pAdv->start();

  bleMouse.onConnect([]() {
    Serial.println("[BLE] Host connected!");
  });

  bleMouse.onDisconnect([]() {
    if (!isEnteringDeepSleep) {
      NimBLEDevice::startAdvertising();
      Serial.println("[BLE] Disconnected. Restarted advertising...");
    } else {
      Serial.println("[BLE] Disconnected for Deep Sleep.");
    }
  });

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  Serial.printf("BLE MAC Address: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.print("Target Board: ");
  Serial.println(BOARD_NAME);
  Serial.print("BLE Mouse ready. Advertising as '");
  Serial.print(DEVICE_NAME);
  Serial.println("'...");
  lastActivityTime = millis();
}

void loop() {
  if (bleMouse.isConnected()) {
    if (!isCalibrated) {
      // Wait for host (especially Windows 10/11) to finish BLE encryption/pairing
      // before sending HID reports or lighting D1 solid
      if (!isLinkEncrypted()) {
        digitalWrite(PIN_LED_CALIB, (millis() % 400) < 200 ? HIGH : LOW);
        delay(20);
        return;
      }

      wakeMPU();
      if (!forceRecalib && loadCalibration()) {
        digitalWrite(PIN_LED_CALIB, HIGH);
        Serial.println("[CALIB] Restored saved calibration offsets from flash.");
      } else {
        forceRecalib = false;
        Serial.println("[BLE] Host connected. Waking sensor and calibrating...");
        calibrateSensors();
      }
      smoothX = 0.0f;
      smoothY = 0.0f;
      scrollAccumulator = 0.0f;
      isCalibrated = true;
      powerState = POWER_ACTIVE;
      lastActivityTime = millis();
    }

    handleButtons();

    bool isScrollMode = (btnScroll.stableState == LOW);
    if (btnLeft.stableState == LOW || btnRight.stableState == LOW || isScrollMode) {
      wakeToActive();
    }

    if (powerState == POWER_STANDBY) {
      // Stage 2: poll MPU-6050 5 Hz accel-only for a nudge to wake instantly
      int16_t ax = 0, ay = 0, az = 0;
      if (readRawAccel(ax, ay, az)) {
        if (!hasStandbyRef) {
          standbyRefAx = ax; standbyRefAy = ay; standbyRefAz = az;
          hasStandbyRef = true;
        } else {
          long delta = labs((long)ax - standbyRefAx) +
                       labs((long)ay - standbyRefAy) +
                       labs((long)az - standbyRefAz);
          if (delta > WAKE_ACCEL_DELTA) {
            wakeToActive();
          }
        }
      }
    } else {
      handleMotion(isScrollMode);
    }

    unsigned long idleMs = millis() - lastActivityTime;
    if (idleMs >= DEEP_SLEEP_TIMEOUT_MS) {
      enterDeepSleep();
    } else if (idleMs >= STANDBY_TIMEOUT_MS && powerState != POWER_STANDBY) {
      enterStandbyMode();
    } else if (idleMs >= REST_TIMEOUT_MS && powerState == POWER_ACTIVE) {
      enterRestMode();
    }

    if (powerState == POWER_STANDBY) {
      updateSleepBlink();
      delay(200); // 5 Hz accel nudge polling
    } else if (powerState == POWER_REST) {
      updateSleepBlink();
      delay(50);  // 20 Hz light rest polling
    } else {
      delay(10);  // 100 Hz active polling
    }
  } else {
    if (isCalibrated) {
      // Host disconnected: put sensor to sleep and turn off indicators
      isCalibrated = false;
      powerState = POWER_ACTIVE;
      digitalWrite(PIN_LED_CALIB, LOW);
      digitalWrite(PIN_LED_BTN, LOW);
      setBoardLedOff();
      sleepMPU();
      lastActivityTime = millis();
      Serial.println("[POWER] Host disconnected. Sensor in sleep mode.");
    }

    if (millis() - lastActivityTime >= DISCONN_SLEEP_MS) {
      enterDeepSleep();
    }

    static unsigned long lastAdvPrint = 0;
    if (millis() - lastAdvPrint >= 5000) {
      lastAdvPrint = millis();
      uint8_t mac[6];
      esp_read_mac(mac, ESP_MAC_BT);
      Serial.printf("[BLE] Advertising as '%s' (MAC: %02X:%02X:%02X:%02X:%02X:%02X)\n",
                    DEVICE_NAME, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    delay(50); // Low-power idle delay while awaiting connection
  }
}
