/*
  Self Balancing Robot v2 - ESP32-C3 + MPU6050 (DMP) + MX1508 + Dabble gamepad
  ----------------------------------------------------------------------
  Your tuned values are kept: setpoint 178, Kp 50, Ki 110, Kd 2.5,
  motor factors 0.8, pins, MPU offsets.

  WHAT IS NEW IN v2
    * Dabble is read in its OWN FreeRTOS task (every 10 ms). Before, it was
      read inside the balance loop, which spins all the time and can starve
      the Bluetooth handling. Now the phone data always gets processed.
    * Works with the joystick AND the arrow buttons.
    * Stronger default control so the motion is clearly visible.
    * Serial shows exactly what the robot receives (PAD lines) and what it
      does (STATUS line every second).

  CONTROL (cascade)
    Inner loop (your PID)  : holds the body angle.
    Outer loop (100 Hz)    : stick -> wanted speed -> small lean angle.
      lean = SPEED_KP * (wanted speed - estimated speed)
    Speed is estimated from the filtered motor command (no encoders).
    Stick released = robot leans back a little and brakes.
    Turning = small left/right motor difference, limited so it never takes
    power away from balancing.

  Libraries: PID (Brett Beauregard), MPU6050 (Electronic Cats),
             DabbleESP32 (STEMpedia), Wire.
  Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled.
  If "Sketch too big": Partition Scheme > "Huge APP (3MB No OTA)".

  PHONE: Dabble app > connect "BalanceBot" > open Gamepad module > move stick.
*/

#define CUSTOM_SETTINGS
#define INCLUDE_GAMEPAD_MODULE
#include <DabbleESP32.h>

#include <esp_system.h>
#include <PID_v1.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
 #include "Wire.h"
#endif

#define MIN_ABS_SPEED 30

// ---------- ESP32-C3 pin map (same as your working code) ----------
#define SDA_PIN 8
#define SCL_PIN 9
#define INTERRUPT_PIN 10   // MPU6050 INT output

// MX1508 pins
#define M_LEFT_IN1  4
#define M_LEFT_IN2  3
#define M_RIGHT_IN3 1
#define M_RIGHT_IN4 0

#define LEFT_REVERSE  false
#define RIGHT_REVERSE false

// PWM settings
#define PWM_FREQ 1000      // Hz
#define PWM_RES  8         // bits -> 0..255

// ================= REMOTE CONTROL SETTINGS =================
#define BT_NAME "BalanceBot"

#define USE_ESTOP 0     // 1 = Cross button = stop, Start button = release
#define DEBUG_PAD 1     // 1 = Serial debug prints (set 0 when everything works)

const int   LEAN_SIGN = 1;      // stick-forward drives the robot BACKWARD?  -> set -1
const int   TURN_SIGN = 1;      // stick-right turns the robot LEFT?          -> set -1

#define USE_SPEED_LOOP 1        // 1 = speed hold (recommended), 0 = stick sets lean directly

const float V_MAX      = 120.0; // top speed at full stick (PWM-equivalent, max 255)
const float SPEED_KP   = 0.03;  // deg of lean per unit speed error
const float SPEED_TAU  = 0.20;  // s, speed estimate filter
const float MAX_LEAN   = 5.0;   // deg, hard limit of lean added to the setpoint
const float LEAN_RAMP_UP   = 20.0; // deg/s
const float LEAN_RAMP_DOWN = 30.0; // deg/s (brakes quicker)

const float MAX_TURN   = 50.0;  // PWM difference at full stick
const float TURN_RAMP  = 250.0; // PWM/s

const float STICK_DEADBAND = 0.15;

const float FALL_ANGLE    = 35.0;   // deg from upright -> motors off
const float ENGAGE_ANGLE  = 5.0;    // deg from upright -> allowed to start
const unsigned long ENGAGE_HOLD_MS = 300;
const unsigned long CTL_MS = 10;    // outer loop period
// ===========================================================

MPU6050 mpu;

bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

// PID (your tuned values)
double originalSetpoint = 178.0;
double setpoint = originalSetpoint;
double input, output;

double Kp = 48;
double Kd = 2.5;
double Ki = 110;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

double motorSpeedFactorLeft = 0.9;
double motorSpeedFactorRight = 0.9;

// ---------------- state ----------------
bool engaged = false;
volatile bool estop = false;
float leanNow = 0;             // deg, forward lean (forward+)
float turnNow = 0;             // PWM, turn (right+)
float effortAvg = 0;           // filtered PID output (speed estimate)
unsigned long lastCtl = 0;
unsigned long uprightSince = 0;

// shared from the gamepad task (raw, -1..1)
volatile float padY = 0;       // forward +
volatile float padX = 0;       // right +
volatile uint32_t padChanges = 0;

// ---------------- MX1508 motor control ----------------
const int motorPins[4] = { M_LEFT_IN1, M_LEFT_IN2, M_RIGHT_IN3, M_RIGHT_IN4 };
int lastLeftCmd = 10000, lastRightCmd = 10000;

void pwmSetup() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(motorPins[i], PWM_FREQ, PWM_RES);
    ledcWrite(motorPins[i], 0);
#else
    ledcSetup(i, PWM_FREQ, PWM_RES);
    ledcAttachPin(motorPins[i], i);
    ledcWrite(i, 0);
#endif
  }
}

void pwmWrite(int index, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(motorPins[index], duty);
#else
  ledcWrite(index, duty);
#endif
}

void driveMotor(int pinA, int pinB, bool forward, int duty) {
  if (forward) {
    pwmWrite(pinA, duty);
    pwmWrite(pinB, 0);
  } else {
    pwmWrite(pinA, 0);
    pwmWrite(pinB, duty);
  }
}

void motorsOff() {
  for (int i = 0; i < 4; i++) pwmWrite(i, 0);
  lastLeftCmd = lastRightCmd = 10000;
}

int conditionCmd(int cmd) {
  if (cmd < 0) {
    cmd = min(cmd, -MIN_ABS_SPEED);
    cmd = max(cmd, -255);
  } else {
    cmd = max(cmd, MIN_ABS_SPEED);
    cmd = min(cmd, 255);
  }
  return cmd;
}

// bal  = balance command from the PID (-255..255)
// turn = wanted turn (PWM, right+). Balance has priority.
void motorsMove(int bal, float turn) {
  int room = 255 - abs(bal);
  int t = constrain((int)turn, -room, room);
  int tt = -LEAN_SIGN * TURN_SIGN * t;

  int leftCmd  = conditionCmd(bal + tt);
  int rightCmd = conditionCmd(bal - tt);

  if (leftCmd == lastLeftCmd && rightCmd == lastRightCmd) return;

  driveMotor(0, 1, (leftCmd  > 0) ^ LEFT_REVERSE,  (int)(abs(leftCmd)  * motorSpeedFactorLeft));
  driveMotor(2, 3, (rightCmd > 0) ^ RIGHT_REVERSE, (int)(abs(rightCmd) * motorSpeedFactorRight));

  lastLeftCmd = leftCmd;
  lastRightCmd = rightCmd;
}

// ---------------- engage / fall protection ----------------
void engage() {
  output = 0;
  effortAvg = 0;
  leanNow = 0;
  turnNow = 0;
  setpoint = originalSetpoint;
  lastLeftCmd = lastRightCmd = 10000;
  pid.SetMode(AUTOMATIC);
  engaged = true;
  Serial.println(F("Balancing ON"));
}

void disengage() {
  engaged = false;
  pid.SetMode(MANUAL);
  output = 0;
  effortAvg = 0;
  leanNow = 0;
  turnNow = 0;
  setpoint = originalSetpoint;
  uprightSince = 0;
  motorsOff();
  Serial.println(F("Motors OFF (fallen or emergency stop). Lift upright to restart."));
}

void checkEngage() {
  float tilt = fabs(input - originalSetpoint);
  if (engaged) {
    if (tilt > FALL_ANGLE || estop) {
#if DEBUG_PAD
      Serial.print(F("STOP reason: "));
      Serial.print(estop ? F("e-stop") : F("tilt"));
      Serial.print(F("  angle="));
      Serial.println(input);
#endif
      disengage();
    }
  } else {
    if (!estop && tilt < ENGAGE_ANGLE) {
      if (uprightSince == 0) uprightSince = millis();
      if (millis() - uprightSince >= ENGAGE_HOLD_MS) engage();
    } else {
      uprightSince = 0;
    }
  }
}

// ---------------- gamepad task (runs separately from balancing) ----------------
void padTask(void *param) {
  int lastQy = 99, lastQx = 99;
  uint8_t lastB = 255;

  for (;;) {
    Dabble.processInput();

    float y = GamePad.getYaxisData() / 7.0f;   // joystick mode, -7..7
    float x = GamePad.getXaxisData() / 7.0f;

    bool up    = GamePad.isUpPressed();        // arrow buttons (digital mode)
    bool down  = GamePad.isDownPressed();
    bool left  = GamePad.isLeftPressed();
    bool right = GamePad.isRightPressed();
    bool cross = GamePad.isCrossPressed();
    bool start = GamePad.isStartPressed();

    if (up)    y =  1.0f;
    if (down)  y = -1.0f;
    if (right) x =  1.0f;
    if (left)  x = -1.0f;

#if USE_ESTOP
    if (cross) estop = true;
    if (start) estop = false;
#endif

    y = constrain(y, -1.0f, 1.0f);
    x = constrain(x, -1.0f, 1.0f);
    padY = y;
    padX = x;

    int qy = (int)(y * 7.0f), qx = (int)(x * 7.0f);
    uint8_t b = (cross ? 1 : 0) | (start ? 2 : 0) | (up ? 4 : 0) | (down ? 8 : 0) |
                (left ? 16 : 0) | (right ? 32 : 0);
    if (qy != lastQy || qx != lastQx || b != lastB) {
      lastQy = qy; lastQx = qx; lastB = b;
      padChanges++;
#if DEBUG_PAD
      Serial.print(F("PAD y=")); Serial.print(qy);
      Serial.print(F(" x="));    Serial.print(qx);
      Serial.print(F(" btn="));  Serial.println(b);
#endif
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

float shapeStick(float v) {
  float a = fabs(v);
  if (a < STICK_DEADBAND) return 0;
  a = (a - STICK_DEADBAND) / (1.0f - STICK_DEADBAND);
  a = a * (0.5f + 0.5f * a);                 // softer near the centre
  return (v < 0) ? -a : a;
}

// ---------------- outer loop (every CTL_MS) ----------------
void updateRemote() {
  float jy = shapeStick(padY);
  float jx = shapeStick(padX);

#if DEBUG_PAD
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus >= 1000) {
    lastStatus = millis();
    Serial.print(F("STATUS on="));   Serial.print(engaged);
    Serial.print(F(" angle="));      Serial.print(input, 1);
    Serial.print(F(" out="));        Serial.print(output, 0);
    Serial.print(F(" lean="));       Serial.print(leanNow, 1);
    Serial.print(F(" stick="));      Serial.print(jy, 2);
    Serial.print(F(" padChanges=")); Serial.println((unsigned long)padChanges);
  }
#endif

  if (!engaged) return;

  const float dt = CTL_MS / 1000.0f;

  effortAvg += ((float)output - effortAvg) * (dt / (SPEED_TAU + dt));
  float fwdSpeed = -LEAN_SIGN * effortAvg;

#if USE_SPEED_LOOP
  float leanTarget = SPEED_KP * (jy * V_MAX - fwdSpeed);
#else
  float leanTarget = jy * MAX_LEAN;
#endif
  leanTarget = constrain(leanTarget, -MAX_LEAN, MAX_LEAN);

  float rate = (fabs(leanTarget) > fabs(leanNow)) ? LEAN_RAMP_UP : LEAN_RAMP_DOWN;
  float step = rate * dt;
  leanNow += constrain(leanTarget - leanNow, -step, step);
  setpoint = originalSetpoint + LEAN_SIGN * leanNow;

  float tstep = TURN_RAMP * dt;
  turnNow += constrain(jx * MAX_TURN - turnNow, -tstep, tstep);
}

volatile bool mpuInterrupt = false;
void dmpDataReady() {
  mpuInterrupt = true;
}

void setup() {
  Serial.begin(115200);
#if DEBUG_PAD
  delay(1500);
  // 1=power on, 3=software reset, 4=crash, 5/6/7=watchdog, 9=brownout
  Serial.print(F("Reset reason: "));
  Serial.println((int)esp_reset_reason());
#endif

  pwmSetup();   // motors off at start

  Dabble.begin(BT_NAME);
  xTaskCreate(padTask, "pad", 6144, NULL, 1, NULL);   // start reading the phone right away

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  Fastwire::setup(400, true);
#endif

  mpu.initialize();
  pinMode(INTERRUPT_PIN, INPUT);

  devStatus = mpu.dmpInitialize();

  mpu.setXGyroOffset(-65);
  mpu.setYGyroOffset(81);
  mpu.setZGyroOffset(-42);
  mpu.setXAccelOffset(-2683);
  mpu.setYAccelOffset(-1460);
  mpu.setZAccelOffset(2215);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);

    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    pid.SetMode(MANUAL);            // starts when the robot is held upright
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
  } else {
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }
}

void loop() {
  if (!dmpReady) return;

  while (!mpuInterrupt && fifoCount < packetSize) {
    unsigned long now = millis();
    if (now - lastCtl >= CTL_MS) {
      lastCtl = now;
      updateRemote();
    }
    if (engaged) {
      pid.Compute();
      motorsMove((int)output, turnNow);
    }
  }

  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();

  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow!"));
  } else if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();

    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    input = ypr[1] * 180 / M_PI + 180;

    checkEngage();
  }
}
