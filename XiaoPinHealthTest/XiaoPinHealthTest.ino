#include <Arduino.h>

struct PinInfo {
  const char* label;
  uint8_t gpio;
  bool hasAdc;
};

// All 11 header GPIO pins on Seeed Studio XIAO ESP32-S3
const PinInfo XIAO_PINS[] = {
  { "D0",  1,  true  },
  { "D1",  2,  true  },
  { "D2",  3,  true  },
  { "D3",  4,  true  },
  { "D4",  5,  true  },
  { "D5",  6,  true  },
  { "D6",  43, false }, // U0TXD
  { "D7",  44, false }, // U0RXD
  { "D8",  7,  true  },
  { "D9",  8,  true  },
  { "D10", 9,  true  },
};

const size_t NUM_PINS = sizeof(XIAO_PINS) / sizeof(XIAO_PINS[0]);
int lastState[NUM_PINS];

void runHealthCheck() {
  Serial.println("\n==============================================================");
  Serial.println("  Seeed Studio XIAO ESP32-S3 — Pin Health Diagnostic");
  Serial.println("  (Best run with wires/peripherals disconnected from pins)");
  Serial.println("==============================================================");
  Serial.println("Pin | GPIO | Pull-Up | Pull-Down | Pull-Up mV | Status");
  Serial.println("----+------+---------+-----------+------------+---------------");

  for (size_t i = 0; i < NUM_PINS; i++) {
    uint8_t pin = XIAO_PINS[i].gpio;

    // 1. Test internal pull-up (~45k to 3.3V)
    pinMode(pin, INPUT_PULLUP);
    delay(10);
    int puRead = digitalRead(pin);
    int puMv = -1;
    if (XIAO_PINS[i].hasAdc) {
      puMv = analogReadMilliVolts(pin);
      pinMode(pin, INPUT_PULLUP); // Restore digital mode after ADC read
    }

    // 2. Test internal pull-down (~45k to GND)
    pinMode(pin, INPUT_PULLDOWN);
    delay(10);
    int pdRead = digitalRead(pin);

    // Leave in INPUT_PULLUP for live button/jumper monitoring
    pinMode(pin, INPUT_PULLUP);
    delay(5);
    lastState[i] = digitalRead(pin);

    const char* status = "OK";
    if (puRead == LOW && pdRead == LOW) {
      status = "FAIL: STUCK LOW";
    } else if (puRead == HIGH && pdRead == HIGH) {
      status = "FAIL: STUCK HIGH";
    } else if (puRead == LOW || pdRead == HIGH) {
      status = "FAIL: INVERTED";
    } else if (puMv >= 0 && puMv < 2500) {
      status = "WARN: WEAK PU";
    }

    char mvBuf[12];
    if (puMv >= 0) {
      snprintf(mvBuf, sizeof(mvBuf), "%4d mV", puMv);
    } else {
      snprintf(mvBuf, sizeof(mvBuf), "  N/A  ");
    }

    Serial.printf("%-3s | %4d | %-7s | %-9s | %-10s | %s\n",
                  XIAO_PINS[i].label,
                  pin,
                  puRead ? "HIGH" : "LOW",
                  pdRead ? "HIGH" : "LOW",
                  mvBuf,
                  status);
  }

  Serial.println("==============================================================");
  Serial.println("Live monitor active (INPUT_PULLUP): touch any pin to GND to test.");
  Serial.println("Send 'r' + Enter to re-run the health table.\n");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) delay(10);

  // Blink onboard User LED (GPIO 21, Active-LOW) to confirm board is alive
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
  }

  runHealthCheck();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      runHealthCheck();
    }
  }

  for (size_t i = 0; i < NUM_PINS; i++) {
    int current = digitalRead(XIAO_PINS[i].gpio);
    if (current != lastState[i]) {
      lastState[i] = current;
      Serial.printf("[CHANGE] %-3s (GPIO %2d) -> %s\n",
                    XIAO_PINS[i].label,
                    XIAO_PINS[i].gpio,
                    current == LOW ? "LOW (grounded)" : "HIGH (open)");
    }
  }

  delay(20);
}
