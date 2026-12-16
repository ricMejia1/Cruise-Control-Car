#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>

// ================================================================
// LCD SETUP
// This creates the LCD object.
// 0x27 is the LCD address, and 16x2 means 16 columns and 2 rows.
// ================================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ================================================================
// PIN ASSIGNMENTS
// These pins connect the Arduino to the motor driver, encoder,
// knob, and panic button.
// ================================================================
const uint8_t PIN_DIR      = 7;   // sets motor direction
const uint8_t PIN_PWM      = 6;   // sets motor speed using PWM

const uint8_t PIN_ENC_A    = 3;   // encoder channel A
const uint8_t PIN_ENC_B    = 2;   // encoder channel B

const uint8_t PIN_KNOB_CLK = 8;   // rotary knob clock pin
const uint8_t PIN_KNOB_DT  = 9;   // rotary knob direction pin
const uint8_t PIN_KNOB_SW  = 10;  // rotary knob push button
const uint8_t PIN_PANIC    = 11;  // panic/reset button

// ================================================================
// ENCODER CONSTANTS
// These values help convert encoder counts into angular speed.
// ================================================================
const float COUNTS_PER_REV = 228.0f;                 // pulses per full motor rotation
const float RAD_PER_COUNT  = (2.0f * PI) / COUNTS_PER_REV;  // radians per encoder count
const float SPEED_ALPHA    = 0.30f;                  // smoothing factor for EMA filter

// ================================================================
// MAIN CONTROL VARIABLES
// These are shared between different RTOS tasks.
// "volatile" tells the compiler these values can change at any time.
// ================================================================
volatile float targetSpeed = 0.0f;   // r[k] = desired speed set by the user
volatile float speedRaw    = 0.0f;   // raw speed from encoder
volatile float speedFilt   = 0.0f;   // y[k] = filtered/smoothed speed
volatile float controlCmd  = 0.0f;   // controller output before final PWM handling
volatile float errorNow    = 0.0f;   // e[k] = target speed - measured speed
volatile int   pwmApplied  = 0;      // actual PWM sent to the motor

// ================================================================
// PI CONTROLLER GAINS
// Kp reacts to the current error.
// Ki reacts to error over time.
// Kd is not used here, so it stays 0.
// ================================================================
float Kp = 1.58f;
float Ki = 3.3f;
float Kd = 0.0f;

// These store controller memory
float integral  = 0.0f;   // sum of error over time
float prevError = 0.0f;   // previous error value

volatile bool cruiseActive = false;  // tells if cruise control is ON or OFF

// ================================================================
// LIMITS
// These keep the target speed and motor command in safe ranges.
// ================================================================
const float TARGET_MIN      = 0.0f;    // lowest allowed target speed
const float TARGET_MAX      = 30.0f;   // highest allowed target speed
const float STEP_PER_CLICK  = 2.0f;    // speed change each knob click

const int   PWM_MAX         = 255;     // max PWM value Arduino can output
const int   PWM_MIN_MOVING  = 35;      // minimum PWM needed to overcome deadband
const float CTRL_DT         = 0.02f;   // 20 ms control loop time

// ================================================================
// KNOB STATE
// This stores the previous CLK state of the knob so we can detect turns.
// ================================================================
uint8_t knobPrevCLK = HIGH;

// ================================================================
// BUTTON STRUCTURE
// This helps us debounce button presses.
// Debouncing prevents one press from being read many times.
// ================================================================
struct Button {
  uint8_t pin;        // button pin number
  bool lastRaw;       // last instant reading
  bool stable;        // stable debounced reading
  uint32_t changeMs;  // time when the signal last changed
};

Button btnKnob  = { PIN_KNOB_SW, HIGH, HIGH, 0 };
Button btnPanic = { PIN_PANIC,   HIGH, HIGH, 0 };
const uint32_t BTN_DEBOUNCE_MS = 30;   // debounce time in milliseconds

// ================================================================
// MOTOR SENSING
// encoderCount keeps track of motor movement.
// prevCount is used to find how much the motor moved in one sample.
// ================================================================
volatile long encoderCount = 0;
long prevCount = 0;

// ================================================================
// ENCODER INTERRUPT SERVICE ROUTINE
// This runs automatically whenever encoder channel A changes.
// It counts motor movement and direction.
// ================================================================
void isrEncA() {
  bool a = digitalRead(PIN_ENC_A);
  bool b = digitalRead(PIN_ENC_B);

  // If A and B match, count up. Otherwise, count down.
  if (a == b) encoderCount++;
  else        encoderCount--;
}

// ================================================================
// BUTTON UPDATE FUNCTION
// This checks if a button was really pressed or released,
// while ignoring bouncing noise.
// Returns:
//   1  -> button pressed
//  -1  -> button released
//   0  -> no new event
// ================================================================
int updateButton(Button &b) {
  int event = 0;
  bool raw = digitalRead(b.pin);
  uint32_t now = millis();

  // If the raw reading changed, remember when it happened
  if (raw != b.lastRaw) {
    b.changeMs = now;
    b.lastRaw = raw;
  }

  // If the signal stayed changed long enough, accept it as real
  if ((now - b.changeMs) > BTN_DEBOUNCE_MS && raw != b.stable) {
    b.stable = raw;
    event = (b.stable == LOW) ? 1 : -1;
  }

  return event;
}

// ================================================================
// FULL RESET
// This turns cruise off, clears controller values,
// resets speed values, and stops the motor.
// ================================================================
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

  // Reset encoder count safely
  noInterrupts();
  encoderCount = 0;
  interrupts();

  prevCount = 0;

  // Stop motor
  digitalWrite(PIN_DIR, HIGH);
  analogWrite(PIN_PWM, 0);
}

// ================================================================
// INPUT TASK
// This task reads the rotary knob and buttons.
// - Turning the knob changes the target speed
// - Pressing the knob turns cruise on/off
// - Pressing panic resets the whole system
// ================================================================
void InputTask(void *pvParameters) {
  (void) pvParameters;

  knobPrevCLK = digitalRead(PIN_KNOB_CLK);

  for (;;) {
    uint8_t clkNow = digitalRead(PIN_KNOB_CLK);

    // Detect knob turn on the falling edge of CLK
    if (knobPrevCLK == HIGH && clkNow == LOW) {
      uint8_t dtNow = digitalRead(PIN_KNOB_DT);

      // One direction increases speed, the other decreases speed
      if (dtNow == HIGH) targetSpeed += STEP_PER_CLICK;
      else               targetSpeed -= STEP_PER_CLICK;

      // Keep target speed inside allowed range
      if (targetSpeed > TARGET_MAX) targetSpeed = TARGET_MAX;
      if (targetSpeed < TARGET_MIN) targetSpeed = TARGET_MIN;
    }

    knobPrevCLK = clkNow;

    // Check knob push button
    int knobEvent = updateButton(btnKnob);
    if (knobEvent == 1) {
      cruiseActive = !cruiseActive;

      // Reset controller memory when cruise changes
      integral = 0.0f;
      prevError = 0.0f;
      controlCmd = 0.0f;
      errorNow = 0.0f;
    }

    // Check panic button
    int panicEvent = updateButton(btnPanic);
    if (panicEvent == 1) {
      doFullReset();
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================
// CONTROL TASK
// This is the main "brain" of the controller.
// It compares target speed and measured speed,
// then calculates how much power to send to the motor.
// This uses PI control with anti-windup.
// ================================================================
void ControlTask(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    // If cruise is OFF, stop control action
    if (!cruiseActive) {
      controlCmd = 0.0f;
      errorNow   = 0.0f;
      integral   = 0.0f;
      prevError  = 0.0f;

      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    // Use absolute value of speed so speed stays positive
    float measuredSpeed = speedFilt;
    if (measuredSpeed < 0.0f) measuredSpeed = -measuredSpeed;

    // Error = target - actual
    float error = targetSpeed - measuredSpeed;

    // Update the integral part
    float newIntegral = integral + error * CTRL_DT;

    // PI control equation
    float u = Kp * error + Ki * newIntegral;

    // Anti-windup:
    // Only save the new integral if output is in normal range
    // This prevents the integral from growing too much
    if (u >= 0.0f && u <= PWM_MAX) {
      integral = newIntegral;
    }

    // Limit the output
    if (u < 0.0f) u = 0.0f;
    if (u > PWM_MAX) u = PWM_MAX;

    // Save results
    controlCmd = u;
    errorNow   = error;
    prevError  = error;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================
// ACTUATION TASK
// This sends the controller command to the motor driver.
// It also handles deadband, meaning the motor needs a minimum
// PWM before it will actually start moving.
// ================================================================
void ActuationTask(void *pvParameters) {
  (void) pvParameters;

  for (;;) {
    int pwmCmd = (int)controlCmd;

    // If cruise is OFF, stop motor
    if (!cruiseActive) {
      pwmCmd = 0;
    }
    // If PWM is too small to move the motor, jump up to minimum
    else if (pwmCmd > 0 && pwmCmd < PWM_MIN_MOVING) {
      pwmCmd = PWM_MIN_MOVING;
    }

    // Set motor direction and speed
    digitalWrite(PIN_DIR, HIGH);   // forward only
    analogWrite(PIN_PWM, pwmCmd);

    pwmApplied = pwmCmd;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================
// SENSING TASK
// This reads encoder movement and turns it into motor speed.
// It also smooths the raw speed using EMA filtering.
// EMA acts like a simple low-pass filter, which reduces noise.
// ================================================================
void SensingTask(void *pvParameters) {
  (void) pvParameters;

  // Start with the current encoder count
  noInterrupts();
  prevCount = encoderCount;
  interrupts();

  for (;;) {
    long countNow;

    // Read encoder safely
    noInterrupts();
    countNow = encoderCount;
    interrupts();

    // Find how much the encoder changed
    long deltaCount = countNow - prevCount;
    prevCount = countNow;

    // Convert encoder counts into angular speed
    speedRaw  = (deltaCount * RAD_PER_COUNT) / CTRL_DT;

    // EMA filter:
    // Combines the old filtered value and the new raw value
    // This smooths out noise but still keeps the signal responsive
    speedFilt = (1.0f - SPEED_ALPHA) * speedFilt + SPEED_ALPHA * speedRaw;

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================================================================
// DISPLAY TASK
// This updates the LCD screen.
// It shows:
// - target speed
// - measured speed
// - whether cruise is ON or OFF
// ================================================================
void DisplayTask(void *pvParameters) {
  (void) pvParameters;

  char line1[17];
  char line2[17];
  char tbuf[8];
  char sbuf[8];

  for (;;) {
    float shownSpeed = speedFilt;
    if (shownSpeed < 0.0f) shownSpeed = -shownSpeed;

    // Convert numbers to strings for LCD display
    dtostrf(targetSpeed, 4, 1, tbuf);
    dtostrf(shownSpeed,  4, 1, sbuf);

    const char *status = cruiseActive ? "ON " : "OFF";

    // Create the two LCD lines
    snprintf(line1, sizeof(line1), "TGT:%s %s", tbuf, status);
    snprintf(line2, sizeof(line2), "SPD:%s    ", sbuf);

    // Clear and update first row
    lcd.setCursor(0, 0);
    lcd.print("                ");
    lcd.setCursor(0, 0);
    lcd.print(line1);

    // Clear and update second row
    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);
    lcd.print(line2);

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// ================================================================
// TELEMETRY TASK
// This sends system data to the computer in CSV format.
// That lets you copy the data into Excel or MATLAB for graphs.
// Data sent:
// - time
// - target speed
// - measured speed
// - error
// - control effort
// ================================================================
void TelemetryTask(void *pvParameters) {
  (void) pvParameters;

  TickType_t lastWake = xTaskGetTickCount();

  // Print CSV column titles once
  Serial.println("time_s,rk,yk,ek,ck");

  for (;;) {
    float t = millis() / 1000.0f;   // time in seconds

    float rk = targetSpeed;         // reference signal
    float yk = speedFilt;           // measured speed
    if (yk < 0.0f) yk = -yk;

    float ek = errorNow;            // error
    float ck = controlCmd;          // controller output

    // Print one line of CSV data
    Serial.print(t, 3);
    Serial.print(",");
    Serial.print(rk, 3);
    Serial.print(",");
    Serial.print(yk, 3);
    Serial.print(",");
    Serial.print(ek, 3);
    Serial.print(",");
    Serial.println(ck, 3);

    // Keep task running at 50 Hz
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20));
  }
}

// ================================================================
// SETUP
// This runs once when the Arduino starts.
// It sets up pins, LCD, serial monitor, interrupts, and RTOS tasks.
// ================================================================
void setup() {
  Serial.begin(115200);

  // Set motor driver pins
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_PWM, OUTPUT);

  // Set encoder pins
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  // Set user input pins
  pinMode(PIN_KNOB_CLK, INPUT_PULLUP);
  pinMode(PIN_KNOB_DT,  INPUT_PULLUP);
  pinMode(PIN_KNOB_SW,  INPUT_PULLUP);
  pinMode(PIN_PANIC,    INPUT_PULLUP);

  // Start with motor off
  digitalWrite(PIN_DIR, HIGH);
  analogWrite(PIN_PWM, 0);

  // Set up LCD
  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Starting...");
  lcd.setCursor(0, 1);
  lcd.print("Cruise RTOS");

  // Start encoder interrupt
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncA, CHANGE);

  // Create high-priority control tasks
  xTaskCreate(InputTask,     "Input",     160, NULL, 2, NULL);
  xTaskCreate(ControlTask,   "Control",   192, NULL, 2, NULL);
  xTaskCreate(ActuationTask, "Actuate",   128, NULL, 2, NULL);
  xTaskCreate(SensingTask,   "Sensing",   160, NULL, 2, NULL);

  // Create lower-priority support tasks
  xTaskCreate(DisplayTask,   "Display",   192, NULL, 1, NULL);
  xTaskCreate(TelemetryTask, "Telemetry", 192, NULL, 1, NULL);

  // Start the RTOS scheduler
  vTaskStartScheduler();
}

// ================================================================
// LOOP
// Not used because FreeRTOS tasks are running instead.
// ================================================================
void loop() {
}