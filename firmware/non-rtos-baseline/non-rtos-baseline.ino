/*
 * ESET 462 - Cruise Control Project
 * Arduino Mega 2560 + PmodHB5 + I2C LCD
 *   + KY-040 Rotary Encoder (target speed + engage toggle)
 *   + Standalone Panic Button (emergency stop / reset)
 *
 * Task structure:
 *   Sensing    @ 100 Hz  - motor encoder, speed calc + filter
 *   Input      @ 200 Hz  - knob, knob button, panic button
 *   Control    @  50 Hz  - PI controller
 *   Actuation  @  50 Hz  - PWM + direction to driver
 *   Display    @  10 Hz  - LCD
 *   Telemetry  @  10 Hz  - CSV over Serial
 *
 * Wiring:
 *   PmodHB5 J1-1 (DIR) -> D7
 *   PmodHB5 J1-2 (EN)  -> D6
 *   PmodHB5 J1-3 (SA)  -> D3 (motor encoder A, INT1)
 *   PmodHB5 J1-4 (SB)  -> D2 (motor encoder B, INT0)
 *   PmodHB5 J1-5 (GND) -> GND
 *   PmodHB5 J1-6 (VCC) -> 5V  <<< keep tight!
 *   Motor on J2-5 (M+), J2-6 (M-)
 *
 *   I2C LCD:
 *     SDA -> D20, SCL -> D21, VCC -> 5V, GND -> GND
 *
 *   Rotary encoder (KY-040):
 *     CLK -> D8, DT -> D9, SW -> D10, + -> 5V, GND -> GND
 *
 *   Panic button:
 *     One leg -> D11, other leg -> GND
 *
 * User actions:
 *   Turn knob right  -> target speed +2 rad/s
 *   Turn knob left   -> target speed -2 rad/s
 *   Press knob       -> toggle cruise ON/OFF
 *   Press panic btn  -> full reset (cruise OFF, target 0, integrator 0, count 0)
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ======================== LCD ====================================
// If screen is blank, change 0x27 to 0x3F.
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ======================== PIN ASSIGNMENTS ========================
const uint8_t PIN_DIR       = 7;
const uint8_t PIN_PWM       = 6;
const uint8_t PIN_ENC_A     = 3;
const uint8_t PIN_ENC_B     = 2;

const uint8_t PIN_KNOB_CLK  = 8;
const uint8_t PIN_KNOB_DT   = 9;
const uint8_t PIN_KNOB_SW   = 10;
const uint8_t PIN_PANIC     = 11;

// ======================== MOTOR ENCODER ==========================
const float COUNTS_PER_REV = 228.0f;
const float RAD_PER_COUNT  = (2.0f * PI) / COUNTS_PER_REV;

volatile long encoderCount = 0;

void isrEncA() {
  bool a = digitalRead(PIN_ENC_A);
  bool b = digitalRead(PIN_ENC_B);
  if (a == b) encoderCount++;
  else        encoderCount--;
}

// ======================== TASK SCHEDULING ========================
const uint32_t SENSE_PERIOD_MS = 10;
const uint32_t INPUT_PERIOD_MS = 5;
const uint32_t CTRL_PERIOD_MS  = 20;
const uint32_t LCD_PERIOD_MS   = 100;
const uint32_t TELEM_PERIOD_MS = 100;

uint32_t lastSenseMs = 0;
uint32_t lastInputMs = 0;
uint32_t lastCtrlMs  = 0;
uint32_t lastLcdMs   = 0;
uint32_t lastTelemMs = 0;

// ======================== SPEED ESTIMATION =======================
long  prevCount  = 0;
float speedRaw   = 0.0f;
float speedFilt  = 0.0f;
const float SPEED_ALPHA = 0.30f;

// ======================== CONTROLLER =============================
float targetSpeed = 0.0f;

float Kp = 1.58f;
float Ki = 63.0f;
float Kd = 0.00f;

float integral   = 0.0f;
float prevError  = 0.0f;
float controlCmd = 0.0f;

// ======================== CRUISE STATE ===========================
bool cruiseActive = false;

// ======================== TARGET SPEED BOUNDS ====================
const float TARGET_MIN = 0.0f;
const float TARGET_MAX = 30.0f;
const float STEP_PER_CLICK = 2.0f;

// ======================== ROTARY KNOB STATE ======================
uint8_t knobPrevCLK = HIGH;

// ======================== BUTTON STATES (debounced) ==============
struct Button {
  uint8_t pin;
  bool    lastRaw;
  bool    stable;
  uint32_t changeMs;
};

Button btnKnob  = { PIN_KNOB_SW, HIGH, HIGH, 0 };
Button btnPanic = { PIN_PANIC,   HIGH, HIGH, 0 };
const uint32_t BTN_DEBOUNCE_MS = 30;

// Forward declaration so Arduino IDE's auto-prototype doesn't break on the Button struct
int updateButton(Button &b);

// Returns +1 on freshly-registered press, -1 on release, 0 otherwise.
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

// ======================== MODE (sys-ID) ==========================
bool openLoop        = false;
int  openLoopPwmCmd  = 0;

// ======================== ACTUATOR LIMITS ========================
const int   PWM_MAX        = 255;
const int   PWM_MIN_MOVING = 35;
const float CTRL_DT        = CTRL_PERIOD_MS / 1000.0f;

// ======================== MOTOR DRIVE ============================
void driveMotor(int signedPwm) {
  signedPwm = constrain(signedPwm, -PWM_MAX, PWM_MAX);
  if (signedPwm >= 0) {
    digitalWrite(PIN_DIR, HIGH);
    analogWrite(PIN_PWM, signedPwm);
  } else {
    digitalWrite(PIN_DIR, LOW);
    analogWrite(PIN_PWM, -signedPwm);
  }
}

// ======================== FULL RESET =============================
void doFullReset() {
  cruiseActive = false;
  targetSpeed  = 0.0f;
  integral     = 0.0f;
  prevError    = 0.0f;
  controlCmd   = 0.0f;
  noInterrupts(); encoderCount = 0; interrupts();
  prevCount = 0;
  driveMotor(0);
}

// ======================== TASK: SENSING ==========================
void taskSensing(uint32_t dtMs) {
  long countNow;
  noInterrupts();
  countNow = encoderCount;
  interrupts();

  long deltaCount = countNow - prevCount;
  prevCount = countNow;

  float dt = dtMs / 1000.0f;
  if (dt > 0.0f) {
    speedRaw  = (deltaCount * RAD_PER_COUNT) / dt;
    speedFilt = (1.0f - SPEED_ALPHA) * speedFilt + SPEED_ALPHA * speedRaw;
  }
}

// ======================== TASK: INPUT ============================
void taskInput() {
  // Rotary knob: falling edge on CLK -> one click; DT tells direction.
  uint8_t clkNow = digitalRead(PIN_KNOB_CLK);
  if (knobPrevCLK == HIGH && clkNow == LOW) {
    uint8_t dtNow = digitalRead(PIN_KNOB_DT);
    if (dtNow == HIGH) {
      targetSpeed += STEP_PER_CLICK;   // CW -> faster
    } else {
      targetSpeed -= STEP_PER_CLICK;   // CCW -> slower
    }
    if (targetSpeed > TARGET_MAX) targetSpeed = TARGET_MAX;
    if (targetSpeed < TARGET_MIN) targetSpeed = TARGET_MIN;
  }
  knobPrevCLK = clkNow;

  // Knob pushbutton: toggle cruise
  int knobEvent = updateButton(btnKnob);
  if (knobEvent == 1) {
    cruiseActive = !cruiseActive;
    integral = 0.0f;
    prevError = 0.0f;
  }

  // Panic button: full reset
  int panicEvent = updateButton(btnPanic);
  if (panicEvent == 1) {
    doFullReset();
  }
}

// ======================== TASK: CONTROL ==========================
void taskControl() {
  if (openLoop) {
    controlCmd = openLoopPwmCmd;
    return;
  }

  if (!cruiseActive) {
    controlCmd = 0.0f;
    integral = 0.0f;
    prevError = 0.0f;
    return;
  }

  float error = targetSpeed - speedFilt;

  float dError = (error - prevError) / CTRL_DT;
  prevError = error;

  float newIntegral = integral + error * CTRL_DT;

  float u = Kp * error + Ki * newIntegral + Kd * dError;

  // Anti-windup: conditional integration
  bool saturatedHigh = (u >  PWM_MAX) && (error > 0);
  bool saturatedLow  = (u < -PWM_MAX) && (error < 0);
  if (!saturatedHigh && !saturatedLow) {
    integral = newIntegral;
  }

  // Hard integrator cap
  if (Ki > 0.001f) {
    const float INTEGRAL_MAX = PWM_MAX / Ki;
    if (integral >  INTEGRAL_MAX) integral =  INTEGRAL_MAX;
    if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;
  }

  if (u >  PWM_MAX) u =  PWM_MAX;
  if (u < -PWM_MAX) u = -PWM_MAX;

  controlCmd = u;
}

// ======================== TASK: ACTUATION ========================
void taskActuation() {
  int pwmCmd = (int)controlCmd;
  if (!openLoop && cruiseActive) {
    if (pwmCmd > 0 && pwmCmd <  PWM_MIN_MOVING) pwmCmd =  PWM_MIN_MOVING;
    if (pwmCmd < 0 && pwmCmd > -PWM_MIN_MOVING) pwmCmd = -PWM_MIN_MOVING;
  }
  driveMotor(pwmCmd);
}

// ======================== TASK: LCD ==============================
void taskLcd() {
  char line1[17];
  char line2[17];
  char tbuf[6];
  char sbuf[6];

  dtostrf(targetSpeed, 4, 1, tbuf);
  dtostrf(speedFilt,   4, 1, sbuf);

  const char *status = cruiseActive ? "ON " : "OFF";
  if (openLoop) status = "O-L";

  snprintf(line1, sizeof(line1), "TGT:%s   %s", tbuf, status);
  snprintf(line2, sizeof(line2), "SPD:%s       ", sbuf);

  lcd.setCursor(0, 0); lcd.print(line1);
  lcd.setCursor(0, 1); lcd.print(line2);
}

// ======================== TASK: TELEMETRY ========================
void taskTelemetry() {
  Serial.print(millis());            Serial.print(',');
  Serial.print(targetSpeed, 3);      Serial.print(',');
  Serial.print(speedRaw,    3);      Serial.print(',');
  Serial.print(speedFilt,   3);      Serial.print(',');
  Serial.print(targetSpeed - speedFilt, 3); Serial.print(',');
  Serial.print(controlCmd,  2);      Serial.print(',');
  Serial.print(integral,    3);      Serial.print(',');
  noInterrupts();
  long c = encoderCount;
  interrupts();
  Serial.print(c); Serial.print(',');
  Serial.print(openLoop ? "OL" : "CL"); Serial.print(',');
  Serial.println(cruiseActive ? "ENG" : "OFF");
}

// ======================== SERIAL COMMANDS ========================
void handleSerial() {
  static char buf[32];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      buf[idx] = '\0';
      if (idx > 0) {
        float v = atof(&buf[1]);
        switch (buf[0]) {
          case 's':
            targetSpeed = constrain(v, TARGET_MIN, TARGET_MAX);
            integral = 0.0f; prevError = 0.0f;
            break;
          case 'p': Kp = v; break;
          case 'i': Ki = v; break;
          case 'd': Kd = v; break;
          case 'e':
            cruiseActive = true;
            integral = 0.0f; prevError = 0.0f;
            break;
          case 'x':
            cruiseActive = false;
            integral = 0.0f; prevError = 0.0f;
            break;
          case 'o':
            openLoop = true;
            openLoopPwmCmd = (int)v;
            integral = 0.0f;
            break;
          case 'c':
            openLoop = false;
            integral = 0.0f; prevError = 0.0f;
            break;
          case 'r':
            doFullReset();
            break;
        }
      }
      idx = 0;
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    }
  }
}

// ======================== SETUP ==================================
void setup() {
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_PWM, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  pinMode(PIN_KNOB_CLK, INPUT_PULLUP);
  pinMode(PIN_KNOB_DT,  INPUT_PULLUP);
  pinMode(PIN_KNOB_SW,  INPUT_PULLUP);
  pinMode(PIN_PANIC,    INPUT_PULLUP);

  driveMotor(0);

  Serial.begin(115200);

  // LCD init
  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Cruise Control");
  lcd.setCursor(0, 1); lcd.print("ESET 462");
  delay(800);
  lcd.clear();

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncA, CHANGE);

  noInterrupts();
  prevCount = encoderCount;
  interrupts();

  knobPrevCLK = digitalRead(PIN_KNOB_CLK);

  uint32_t now = millis();
  lastSenseMs = now;
  lastInputMs = now;
  lastCtrlMs  = now;
  lastLcdMs   = now;
  lastTelemMs = now;

  Serial.println(F("# ESET462 Cruise Control - CSV telemetry"));
  Serial.println(F("time_ms,target,speed_raw,speed_filt,error,control,integral,count,mode,cruise"));
}

// ======================== LOOP ===================================
void loop() {
  uint32_t now = millis();

  if ((uint32_t)(now - lastSenseMs) >= SENSE_PERIOD_MS) {
    uint32_t dt = now - lastSenseMs;
    lastSenseMs = now;
    taskSensing(dt);
  }

  if ((uint32_t)(now - lastInputMs) >= INPUT_PERIOD_MS) {
    lastInputMs = now;
    taskInput();
  }

  if ((uint32_t)(now - lastCtrlMs) >= CTRL_PERIOD_MS) {
    lastCtrlMs = now;
    taskControl();
    taskActuation();
  }

  if ((uint32_t)(now - lastLcdMs) >= LCD_PERIOD_MS) {
    lastLcdMs = now;
    taskLcd();
  }

  if ((uint32_t)(now - lastTelemMs) >= TELEM_PERIOD_MS) {
    lastTelemMs = now;
    taskTelemetry();
  }

  handleSerial();
}