#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>

// ======================== LCD ====================================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ======================== PIN ASSIGNMENTS ========================
const uint8_t PIN_DIR      = 7;
const uint8_t PIN_PWM      = 6;
const uint8_t PIN_ENC_A    = 3;
const uint8_t PIN_ENC_B    = 2;

const uint8_t PIN_KNOB_CLK = 8;
const uint8_t PIN_KNOB_DT  = 9;
const uint8_t PIN_KNOB_SW  = 10;
const uint8_t PIN_PANIC    = 11;

// ======================== ENCODER CONSTANTS ======================
const float COUNTS_PER_REV = 228.0f;
const float RAD_PER_COUNT  = (2.0f * PI) / COUNTS_PER_REV;
const float SPEED_ALPHA    = 0.30f;

// ======================== TARGET / CONTROL =======================
volatile float targetSpeed = 0.0f;   // r[k]
volatile float speedRaw    = 0.0f;
volatile float speedFilt   = 0.0f;   // y[k]
volatile float controlCmd  = 0.0f;   // controller output before final PWM handling
volatile float errorNow    = 0.0f;   // e[k]
volatile int   pwmApplied  = 0;      // actual PWM sent to motor

// Original tuned gains from your working code
float Kp = 1.58f;
float Ki = 3.3f;
float Kd = 0.0f;

// Original PI state
float integral  = 0.0f;
float prevError = 0.0f;

volatile bool cruiseActive = false;

// ======================== LIMITS =================================
const float TARGET_MIN      = 0.0f;
const float TARGET_MAX      = 30.0f;
const float STEP_PER_CLICK  = 2.0f;

const int   PWM_MAX         = 255;
const int   PWM_MIN_MOVING  = 35;
const float CTRL_DT         = 0.02f;   // 20 ms

// ======================== ROTARY KNOB STATE ======================
uint8_t knobPrevCLK = HIGH;

// ======================== BUTTONS ================================
struct Button {
  uint8_t pin;
  bool lastRaw;
  bool stable;
  uint32_t changeMs;
};

Button btnKnob  = { PIN_KNOB_SW, HIGH, HIGH, 0 };
Button btnPanic = { PIN_PANIC,   HIGH, HIGH, 0 };
const uint32_t BTN_DEBOUNCE_MS = 30;

// ======================== MOTOR SENSING ==========================
volatile long encoderCount = 0;
long prevCount = 0;

// ======================== ENCODER ISR ============================
void isrEncA() {
  bool a = digitalRead(PIN_ENC_A);
  bool b = digitalRead(PIN_ENC_B);

  if (a == b) encoderCount++;
  else        encoderCount--;
}

// ======================== BUTTON UPDATE ==========================
int updateButton(Button &b) {
  int event = 0;
  bool raw = digitalRead(b.pin);
  uint32_t now = millis();

  if (raw != b.lastRaw) {
    b.changeMs = now;
    b.lastRaw = raw;
  }

  if ((now - b.changeMs) > BTN_DEBOUNCE_MS && raw != b.stable) {
    b.stable = raw;
    event = (b.stable == LOW) ? 1 : -1;
  }

  return event;
}

// ======================== FULL RESET =============================
void doFullReset() {
  cruiseActive = false;
  targetSpeed  = 0.0f;
  integral     = 0.0f;
  prevError    = 0.0f;
  controlCmd   = 0.0f;
  errorNow     = 0.0f;
  pwmApplied   = 0;
  speedRaw     = 0.0f;
  speedFilt    = 0.0f;

  noInterrupts();
  encoderCount = 0;
  interrupts();

  prevCount = 0;

  digitalWrite(PIN_DIR, HIGH);
  analogWrite(PIN_PWM, 0);
}

// ======================== INPUT TASK =============================
void InputTask(void *pvParameters) {
  (void) pvParameters;

  knobPrevCLK = digitalRead(PIN_KNOB_CLK);

  for (;;) {
    uint8_t clkNow = digitalRead(PIN_KNOB_CLK);

    // Rotary decode on falling edge of CLK
    if (knobPrevCLK == HIGH && clkNow == LOW) {
      uint8_t dtNow = digitalRead(PIN_KNOB_DT);

      if (dtNow == HIGH) targetSpeed += STEP_PER_CLICK;
      else               targetSpeed -= STEP_PER_CLICK;

      if (targetSpeed > TARGET_MAX) targetSpeed = TARGET_MAX;
      if (targetSpeed < TARGET_MIN) targetSpeed = TARGET_MIN;
    }

    knobPrevCLK = clkNow;

    int knobEvent = updateButton(btnKnob);
    if (knobEvent == 1) {
      cruiseActive = !cruiseActive;

      // Reset PI states when toggling cruise
      integral = 0.0f;
      prevError = 0.0f;
      controlCmd = 0.0f;
      errorNow = 0.0f;
    }

    int panicEvent = updateButton(btnPanic);
    if (panicEvent == 1) {
      doFullReset();
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================== CONTROL TASK ===========================
// Original forward-only PI control with anti-windup
void ControlTask(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    if (!cruiseActive) {
      controlCmd = 0.0f;
      errorNow   = 0.0f;
      integral   = 0.0f;
      prevError  = 0.0f;

      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    float measuredSpeed = speedFilt;
    if (measuredSpeed < 0.0f) measuredSpeed = -measuredSpeed;

    float error = targetSpeed - measuredSpeed;
    float newIntegral = integral + error * CTRL_DT;

    float u = Kp * error + Ki * newIntegral;

    // Conditional integration anti-windup:
    // only accept integral growth when unsaturated
    if (u >= 0.0f && u <= PWM_MAX) {
      integral = newIntegral;
    }

    if (u < 0.0f) u = 0.0f;
    if (u > PWM_MAX) u = PWM_MAX;

    controlCmd = u;
    errorNow   = error;
    prevError  = error;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================== ACTUATION TASK =========================
void ActuationTask(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    int pwmCmd = (int)controlCmd;

    if (!cruiseActive) {
      pwmCmd = 0;
    } else if (pwmCmd > 0 && pwmCmd < PWM_MIN_MOVING) {
      pwmCmd = PWM_MIN_MOVING;
    }

    digitalWrite(PIN_DIR, HIGH);   // forward only
    analogWrite(PIN_PWM, pwmCmd);

    pwmApplied = pwmCmd;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================== SENSING TASK ===========================
void SensingTask(void *pvParameters) {
  (void) pvParameters;

  noInterrupts();
  prevCount = encoderCount;
  interrupts();

  for (;;) {
    long countNow;

    noInterrupts();
    countNow = encoderCount;
    interrupts();

    long deltaCount = countNow - prevCount;
    prevCount = countNow;

    speedRaw  = (deltaCount * RAD_PER_COUNT) / CTRL_DT;
    speedFilt = (1.0f - SPEED_ALPHA) * speedFilt + SPEED_ALPHA * speedRaw;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================== DISPLAY TASK ===========================
  void DisplayTask(void *pvParameters) {
  (void) pvParameters;

  char line1[17];
  char line2[17];
  char tbuf[8];
  char sbuf[8];

  for (;;) {
    float shownSpeed = speedFilt;
    if (shownSpeed < 0.0f) shownSpeed = -shownSpeed;

    dtostrf(targetSpeed, 4, 1, tbuf);
    dtostrf(shownSpeed,  4, 1, sbuf);

    const char *status = cruiseActive ? "ON " : "OFF";

    snprintf(line1, sizeof(line1), "TGT:%s %s", tbuf, status);
    snprintf(line2, sizeof(line2), "SPD:%s    ", sbuf);

    lcd.setCursor(0, 0);
    lcd.print("                ");
    lcd.setCursor(0, 0);
    lcd.print(line1);

    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);
    lcd.print(line2);

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ======================== TELEMETRY TASK =========================
// Logs data for slide 7:
// time_ms,rk,yk,ek,ck
void TelemetryTask(void *pvParameters) {
  (void) pvParameters;

  TickType_t lastWake = xTaskGetTickCount();

  // CSV header (prints once)
  Serial.println("time_s,rk,yk,ek,ck");

  for (;;) {
    float t = millis() / 1000.0f;   // time in seconds

    float rk = targetSpeed;         // reference
    float yk = speedFilt;           // measured
    if (yk < 0.0f) yk = -yk;

    float ek = errorNow;            // error
    float ck = controlCmd;          // controller output

    // CSV line
    Serial.print(t, 3);
    Serial.print(",");
    Serial.print(rk, 3);
    Serial.print(",");
    Serial.print(yk, 3);
    Serial.print(",");
    Serial.print(ek, 3);
    Serial.print(",");
    Serial.println(ck, 3);

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20)); // 50 Hz
  }
}

// ======================== SETUP =================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_PWM, OUTPUT);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  pinMode(PIN_KNOB_CLK, INPUT_PULLUP);
  pinMode(PIN_KNOB_DT,  INPUT_PULLUP);
  pinMode(PIN_KNOB_SW,  INPUT_PULLUP);
  pinMode(PIN_PANIC,    INPUT_PULLUP);

  digitalWrite(PIN_DIR, HIGH);
  analogWrite(PIN_PWM, 0);

  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Starting...");
  lcd.setCursor(0, 1);
  lcd.print("Cruise RTOS");

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncA, CHANGE);

  // Priority 2 tasks
  xTaskCreate(InputTask,     "Input",     160, NULL, 2, NULL);
  xTaskCreate(ControlTask,   "Control",   192, NULL, 2, NULL);
  xTaskCreate(ActuationTask, "Actuate",   128, NULL, 2, NULL);
  xTaskCreate(SensingTask,   "Sensing",   160, NULL, 2, NULL);

  // Priority 1 tasks
  xTaskCreate(DisplayTask,   "Display",   192, NULL, 1, NULL);
  xTaskCreate(TelemetryTask, "Telemetry", 192, NULL, 1, NULL);

  vTaskStartScheduler();
}

void loop() {
}