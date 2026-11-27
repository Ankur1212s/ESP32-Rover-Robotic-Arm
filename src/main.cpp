#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ==========================================
// WIFI ACCESS POINT
// ==========================================
const char *AP_SSID = "Robotic_Arm_ESP32";
const char *AP_PASS = "12345678";

WebServer server(80);

// ==========================================
// PIN CONFIGURATION (PER ATTACHED DIAGRAM)
// ==========================================
// PCA9685 I2C Pins
#define I2C_SDA 21
#define I2C_SCL 22

// L298N Motor Driver Pins
#define PIN_ENA 25  // Speed control Left Motors (PWM)
#define PIN_IN1 26  // Direction Left
#define PIN_IN2 27  // Direction Left

#define PIN_IN3 14  // Direction Right
#define PIN_IN4 32  // Direction Right
#define PIN_ENB 33  // Speed control Right Motors (PWM)

// PCA9685 Servo Channels
const uint8_t CH_SHOULDER = 10; // MG996R (0° - 180°) - Anti-Jerk Enabled
const uint8_t CH_BASE     = 11; // MG996R (0° - 180°) - Shoulder-style Anti-Jerk
const uint8_t CH_ELBOW    = 12; // MG996R (0° - 270°) - Direct 5° Steps
const uint8_t CH_GRIPPER  = 13; // SG90 (0° - 160°) Claw

#define LED_PIN 2

// PWM Channels for L298N (LEDC on ESP32)
#define LEDC_CH_LEFT   0
#define LEDC_CH_RIGHT  1
#define LEDC_FREQ      1000  // 1 kHz
#define LEDC_RES       8     // 8-bit (0 - 255)

// FULL SPEED (Zero speed restrictions, full 255 PWM capability)
#define MAX_CAR_PWM    255

// Servo Timing (50Hz = 20ms period)
#define SERVO_FREQ       50
#define US_MIN           550
#define US_MAX           2450

#define MAX_DEG_SHOULDER 180.0f
#define MAX_DEG_BASE     180.0f
#define MAX_DEG_ELBOW    270.0f
#define MAX_DEG_GRIPPER  160.0f

#define STEP_DEG         5.0f

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ==========================================
// STATE VARIABLES
// ==========================================
bool isEmergencyStopped = false;

// Motor direction invert flags (Defaults to false for correct forward/reverse and turning)
bool invertLeftMotor     = false;
bool invertRightMotor    = false;
bool swapSteering        = false;
bool swapForwardReverse  = false;

// Arm Engagement Flags (Standby at start until user commands)
bool shoulderEngaged = false;
bool baseEngaged     = false;
bool elbowEngaged    = false;
bool gripperEngaged  = false;

// Arm Angles & Speeds (Centered at 90° so both UP/DOWN and LEFT/RIGHT work immediately!)
float angleElbow       = 90.0f;
float targetShoulder   = 90.0f;
float currentShoulder  = 90.0f;
float shoulderJogSpeed = 0.0f;

float targetBase       = 90.0f;
float currentBase      = 90.0f;
float baseJogSpeed     = 0.0f;

float angleGripper     = 30.0f;

// Car Control State (Joystick X and Y: -1.0 to +1.0)
float carX = 0.0f;
float carY = 0.0f;
unsigned long lastCarCmdTime = 0;
const unsigned long CAR_WATCHDOG_MS = 600;

// Convert angle to PCA9685 12-bit tick (0 - 4095)
uint16_t angleToPulse(float angle, float maxAngle) {
  angle = constrain(angle, 0.0f, maxAngle);
  float us = US_MIN + (angle / maxAngle) * (US_MAX - US_MIN);
  return (uint16_t)round((us * 4096.0f) / 20000.0f);
}

// Arm PWM functions
void updateElbowPWM() {
  if (elbowEngaged && !isEmergencyStopped) {
    pwm.setPWM(CH_ELBOW, 0, angleToPulse(angleElbow, MAX_DEG_ELBOW));
  } else {
    pwm.setPin(CH_ELBOW, 0, false);
  }
}

void updateShoulderPWM() {
  if (shoulderEngaged && !isEmergencyStopped) {
    pwm.setPWM(CH_SHOULDER, 0, angleToPulse(currentShoulder, MAX_DEG_SHOULDER));
  } else {
    pwm.setPin(CH_SHOULDER, 0, false);
  }
}

void updateBasePWM() {
  if (baseEngaged && !isEmergencyStopped) {
    pwm.setPWM(CH_BASE, 0, angleToPulse(currentBase, MAX_DEG_BASE));
  } else {
    pwm.setPin(CH_BASE, 0, false);
  }
}

void updateGripperPWM() {
  if (gripperEngaged && !isEmergencyStopped) {
    pwm.setPWM(CH_GRIPPER, 0, angleToPulse(angleGripper, 180.0f));
  } else {
    pwm.setPin(CH_GRIPPER, 0, false);
  }
}

// ==========================================
// CAR MOTOR DRIVE ENGINE (L298N)
// ==========================================
void stopCar() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  ledcWrite(LEDC_CH_LEFT, 0);

  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  ledcWrite(LEDC_CH_RIGHT, 0);

  carX = 0.0f;
  carY = 0.0f;
}

void applyCarMotion(float x, float y) {
  if (isEmergencyStopped) {
    stopCar();
    return;
  }

  // Deadband
  if (fabs(x) < 0.08f && fabs(y) < 0.08f) {
    stopCar();
    return;
  }

  if (swapForwardReverse) y = -y;
  if (swapSteering)       x = -x;

  // Differential drive mixing:
  // y = +1 (Forward), -1 (Reverse)
  // x = +1 (Turn Right), -1 (Turn Left)
  float leftSpeed  = y + x;
  float rightSpeed = y - x;

  // Normalize so maximum magnitude stays <= 1.0
  float maxMag = max(fabs(leftSpeed), fabs(rightSpeed));
  if (maxMag > 1.0f) {
    leftSpeed  /= maxMag;
    rightSpeed /= maxMag;
  }

  // Full dynamic speed (0 to MAX_CAR_PWM 255, zero restrictions)
  int leftPWM  = (int)(fabs(leftSpeed)  * MAX_CAR_PWM);
  int rightPWM = (int)(fabs(rightSpeed) * MAX_CAR_PWM);

  // Direction flags
  bool leftFwd  = (leftSpeed > 0.05f);
  bool leftRev  = (leftSpeed < -0.05f);
  if (invertLeftMotor) {
    bool temp = leftFwd; leftFwd = leftRev; leftRev = temp;
  }

  bool rightFwd = (rightSpeed > 0.05f);
  bool rightRev = (rightSpeed < -0.05f);
  if (invertRightMotor) {
    bool temp = rightFwd; rightFwd = rightRev; rightRev = temp;
  }

  // Left Motor (IN1, IN2, ENA)
  if (leftFwd) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else if (leftRev) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    leftPWM = 0;
  }
  ledcWrite(LEDC_CH_LEFT, constrain(leftPWM, 0, 255));

  // Right Motor (IN3, IN4, ENB)
  if (rightFwd) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else if (rightRev) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
    rightPWM = 0;
  }
  ledcWrite(LEDC_CH_RIGHT, constrain(rightPWM, 0, 255));
}

// Emergency stop routine: completely cuts all PWM to servos and stops car
void triggerEmergencyStop() {
  isEmergencyStopped = true;
  shoulderEngaged    = false;
  baseEngaged        = false;
  elbowEngaged       = false;
  gripperEngaged     = false;
  shoulderJogSpeed   = 0.0f;
  baseJogSpeed       = 0.0f;

  stopCar();

  pwm.setPin(CH_SHOULDER, 0, false);
  pwm.setPin(CH_BASE,     0, false);
  pwm.setPin(CH_ELBOW,    0, false);
  pwm.setPin(CH_GRIPPER,  0, false);

  Serial.println("\n[EMERGENCY STOP] All servos detached & car stopped!");
}

// ==========================================
// ULTRA-CLEAN MOBILE WEB INTERFACE
// ==========================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <title>Rover & Arm Studio</title>
  <style>
    * {
      box-sizing: border-box;
      margin: 0;
      padding: 0;
      -webkit-tap-highlight-color: transparent;
      user-select: none;
    }
    body {
      background: #090d16;
      color: #f8fafc;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      min-height: 100vh;
      display: flex;
      flex-direction: column;
      align-items: center;
      padding: 12px;
    }
    .top-bar {
      width: 100%;
      max-width: 440px;
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 10px 16px;
      background: #131b2e;
      border-radius: 14px;
      border: 1px solid #1e293b;
      margin-bottom: 10px;
    }
    .top-bar h1 {
      font-size: 1.05rem;
      font-weight: 800;
      color: #38bdf8;
      display: flex;
      align-items: center;
      gap: 6px;
    }
    .badge {
      font-size: 0.72rem;
      font-weight: 700;
      background: rgba(34, 197, 94, 0.2);
      color: #4ade80;
      border: 1px solid #22c55e;
      padding: 3px 8px;
      border-radius: 16px;
      transition: all 0.3s ease;
    }
    .badge.standby {
      background: rgba(234, 179, 8, 0.2);
      color: #facc15;
      border-color: #eab308;
    }
    .badge.estop {
      background: rgba(239, 68, 68, 0.2);
      color: #f87171;
      border-color: #ef4444;
      animation: pulseBadge 1s infinite alternate;
    }
    @keyframes pulseBadge {
      from { opacity: 0.7; }
      to { opacity: 1; filter: drop-shadow(0 0 6px #ef4444); }
    }

    .container {
      width: 100%;
      max-width: 440px;
      display: flex;
      flex-direction: column;
      gap: 12px;
    }

    /* EMERGENCY STOP BUTTON */
    .btn-estop {
      width: 100%;
      height: 54px;
      background: linear-gradient(135deg, #b91c1c, #ef4444);
      color: #ffffff;
      border: 2px solid #f87171;
      border-radius: 14px;
      font-size: 1.15rem;
      font-weight: 900;
      cursor: pointer;
      box-shadow: 0 4px 18px rgba(239, 68, 68, 0.35);
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      transition: all 0.15s ease;
    }
    .btn-estop:active { transform: scale(0.97); }
    .btn-estop.stopped {
      background: linear-gradient(135deg, #450a0a, #991b1b);
      border-color: #fca5a5;
      animation: pulseEstop 1.2s infinite;
    }
    @keyframes pulseEstop {
      0% { box-shadow: 0 0 10px rgba(239, 68, 68, 0.4); }
      50% { box-shadow: 0 0 25px rgba(239, 68, 68, 0.9); }
      100% { box-shadow: 0 0 10px rgba(239, 68, 68, 0.4); }
    }
    .estop-sub { font-size: 0.70rem; font-weight: 600; opacity: 0.85; margin-top: 1px; }

    /* TAB BAR */
    .tab-bar {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      background: #131b2e;
      padding: 4px;
      border-radius: 12px;
      border: 1px solid #1e293b;
    }
    .tab-btn {
      padding: 10px 0;
      background: transparent;
      border: none;
      color: #94a3b8;
      font-size: 0.95rem;
      font-weight: 700;
      border-radius: 8px;
      cursor: pointer;
      transition: all 0.2s;
    }
    .tab-btn.active {
      background: #0284c7;
      color: #ffffff;
      box-shadow: 0 2px 8px rgba(2, 132, 199, 0.4);
    }

    /* CARD DESIGN */
    .card {
      background: #131b2e;
      border: 1px solid #1e293b;
      border-radius: 16px;
      padding: 14px 16px;
      box-shadow: 0 4px 20px rgba(0, 0, 0, 0.25);
    }

    /* ROVER JOYSTICK STYLES */
    .joy-container {
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 12px;
    }
    .joy-zone {
      width: 190px;
      height: 190px;
      background: radial-gradient(circle, #1e293b 0%, #0b1120 75%);
      border: 2px solid #334155;
      border-radius: 50%;
      position: relative;
      touch-action: none;
      display: flex;
      align-items: center;
      justify-content: center;
      box-shadow: inset 0 0 20px rgba(0, 0, 0, 0.7);
    }
    .joy-crosshair {
      position: absolute;
      width: 100%;
      height: 100%;
      pointer-events: none;
    }
    .joy-crosshair::before, .joy-crosshair::after {
      content: '';
      position: absolute;
      background: rgba(148, 163, 184, 0.15);
    }
    .joy-crosshair::before { width: 1px; height: 100%; left: 50%; }
    .joy-crosshair::after { height: 1px; width: 100%; top: 50%; }
    .joy-stick {
      width: 66px;
      height: 66px;
      border-radius: 50%;
      background: radial-gradient(circle at 35% 35%, #38bdf8, #0284c7);
      border: 2px solid #e0f2fe;
      position: absolute;
      top: calc(50% - 33px);
      left: calc(50% - 33px);
      pointer-events: none;
      box-shadow: 0 4px 15px rgba(56, 189, 248, 0.6);
      transform: translate(0px, 0px);
      transition: transform 0.05s ease-out;
    }
    .car-readout {
      font-size: 0.88rem;
      font-weight: 700;
      color: #38bdf8;
      background: #090d16;
      border: 1px solid #1e293b;
      padding: 6px 14px;
      border-radius: 8px;
      text-align: center;
      width: 100%;
    }
    .dpad-grid {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 6px;
      width: 100%;
      max-width: 260px;
    }
    .btn-dpad {
      height: 52px;
      border-radius: 10px;
      border: 1px solid #334155;
      background: #1e293b;
      color: #f1f5f9;
      font-size: 1.25rem;
      font-weight: 900;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
      transition: all 0.08s;
    }
    .btn-dpad:active { background: #0284c7; color: #fff; transform: scale(0.95); }

    .invert-bar {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      width: 100%;
      background: #090d16;
      border: 1px solid #1e293b;
      padding: 8px 10px;
      border-radius: 8px;
      font-size: 0.72rem;
      color: #94a3b8;
    }
    .invert-bar label { display: flex; align-items: center; gap: 6px; cursor: pointer; }

    /* ROBOTIC ARM STYLES (KEPT EXACTLY AS BEFORE) */
    .joint-title {
      display: flex;
      justify-content: space-between;
      align-items: baseline;
      margin-bottom: 12px;
    }
    .joint-name {
      font-size: 1.1rem;
      font-weight: 800;
      color: #f1f5f9;
    }
    .joint-tag {
      font-size: 0.68rem;
      font-weight: 700;
      padding: 2px 7px;
      border-radius: 10px;
      background: rgba(56, 189, 248, 0.15);
      color: #38bdf8;
      border: 1px solid rgba(56, 189, 248, 0.3);
      margin-left: 5px;
    }
    .joint-deg {
      font-size: 1.8rem;
      font-weight: 800;
      color: #38bdf8;
      font-variant-numeric: tabular-nums;
    }

    .btn-row {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
    }
    .btn-step {
      height: 60px;
      border-radius: 12px;
      border: none;
      font-size: 1.15rem;
      font-weight: 800;
      cursor: pointer;
      display: flex;
      flex-direction: column;
      justify-content: center;
      align-items: center;
      gap: 2px;
      transition: transform 0.08s ease, filter 0.08s ease;
    }
    .btn-step:active { transform: scale(0.96); filter: brightness(1.2); }
    .btn-up {
      background: linear-gradient(135deg, #0284c7, #38bdf8);
      color: #ffffff;
      box-shadow: 0 4px 12px rgba(56, 189, 248, 0.3);
    }
    .btn-down {
      background: linear-gradient(135deg, #334155, #475569);
      color: #f1f5f9;
      border: 1px solid #64748b;
    }
    .sub-lbl { font-size: 0.68rem; font-weight: 600; opacity: 0.85; }

    /* JOYSTICK SLIDERS FOR ARM */
    .joystick-box {
      margin-top: 12px;
      padding-top: 12px;
      border-top: 1px solid #334155;
      display: flex;
      flex-direction: column;
      gap: 6px;
    }
    .joy-label-row {
      display: flex;
      justify-content: space-between;
      font-size: 0.72rem;
      font-weight: 700;
      color: #94a3b8;
    }
    .joy-slider {
      -webkit-appearance: none;
      width: 100%;
      height: 26px;
      border-radius: 13px;
      background: #090d16;
      border: 1px solid #334155;
      outline: none;
      padding: 0 4px;
    }
    .joy-slider::-webkit-slider-thumb {
      -webkit-appearance: none;
      width: 40px;
      height: 20px;
      border-radius: 10px;
      background: #38bdf8;
      box-shadow: 0 0 10px rgba(56, 189, 248, 0.5);
      cursor: pointer;
    }
    .joy-hint { text-align: center; font-size: 0.68rem; color: #64748b; }

    /* GRIPPER POSITION SLIDER */
    .gripper-slider {
      -webkit-appearance: none;
      width: 100%;
      height: 36px;
      border-radius: 18px;
      background: #090d16;
      border: 1px solid #38bdf8;
      outline: none;
      padding: 0 6px;
      box-shadow: inset 0 2px 6px rgba(0, 0, 0, 0.6);
    }
    .gripper-slider::-webkit-slider-thumb {
      -webkit-appearance: none;
      width: 50px;
      height: 26px;
      border-radius: 13px;
      background: linear-gradient(135deg, #0284c7, #38bdf8);
      box-shadow: 0 0 12px rgba(56, 189, 248, 0.8);
      cursor: pointer;
    }

    .quick-bar {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
      margin-top: 4px;
    }
    .btn-quick {
      height: 44px;
      border-radius: 10px;
      border: 1px solid #334155;
      background: #090d16;
      color: #cbd5e1;
      font-size: 0.82rem;
      font-weight: 700;
      cursor: pointer;
    }
    .btn-quick:active { background: #1e293b; color: #38bdf8; border-color: #38bdf8; }
    .btn-lock { background: #0369a1; border-color: #0284c7; color: #fff; }

    .footer { text-align: center; font-size: 0.72rem; color: #64748b; margin-top: 4px; }
  </style>
</head>
<body>

  <div class="top-bar">
    <h1>🚗 Rover & 🦾 Arm</h1>
    <span id="badgeStatus" class="badge standby">STANDBY (AT REST)</span>
  </div>

  <div class="container">

    <!-- MASTER EMERGENCY STOP BUTTON -->
    <button id="btnEstop" class="btn-estop" onclick="toggleEstop()">
      <span id="estopTxt">🛑 EMERGENCY STOP</span>
      <span id="estopSub" class="estop-sub">Instantly Cut Power to Arm & Car</span>
    </button>

    <!-- SECTION TABS -->
    <div class="tab-bar">
      <button id="tabRover" class="tab-btn active" onclick="switchTab('rover')">🚗 Rover Car</button>
      <button id="tabArm" class="tab-btn" onclick="switchTab('arm')">🦾 Robotic Arm</button>
    </div>

    <!-- ===================================== -->
    <!-- TAB 1: ROVER CAR CONTROLLER           -->
    <!-- ===================================== -->
    <div id="sectionRover" class="card joy-container">
      <div class="joint-title" style="width:100%;">
        <span class="joint-name">Rover Car Controls</span>
        <span class="joint-tag">100% UNRESTRICTED SPEED</span>
      </div>

      <!-- 2D VIRTUAL JOYSTICK -->
      <div id="joyZone" class="joy-zone">
        <div class="joy-crosshair"></div>
        <div id="joyStick" class="joy-stick"></div>
      </div>
      <div id="carStatus" class="car-readout">Car Stopped (0, 0)</div>

      <!-- D-PAD QUICK BUTTONS -->
      <div class="dpad-grid">
        <div></div>
        <button class="btn-dpad" onpointerdown="sendDpad(0, 1)" onpointerup="sendDpad(0, 0)">▲</button>
        <div></div>
        <button class="btn-dpad" onpointerdown="sendDpad(-1, 0)" onpointerup="sendDpad(0, 0)">◀</button>
        <button class="btn-dpad" style="background:#ef4444;color:#fff;" onclick="sendDpad(0,0)">⏹</button>
        <button class="btn-dpad" onpointerdown="sendDpad(1, 0)" onpointerup="sendDpad(0, 0)">▶</button>
        <div></div>
        <button class="btn-dpad" onpointerdown="sendDpad(0, -1)" onpointerup="sendDpad(0, 0)">▼</button>
        <div></div>
      </div>

      <!-- MOTOR DIRECTION INVERT TOGGLES -->
      <div class="invert-bar">
        <label>
          <input type="checkbox" id="chkInvLeft" onchange="setInverts()"> Invert Left
        </label>
        <label>
          <input type="checkbox" id="chkInvRight" onchange="setInverts()"> Invert Right
        </label>
        <label>
          <input type="checkbox" id="chkSwapSteer" onchange="setInverts()"> Swap Left/Right
        </label>
        <label>
          <input type="checkbox" id="chkSwapDir" onchange="setInverts()"> Swap Fwd/Rev
        </label>
      </div>

      <div class="joy-hint">▲ Up = Forward &bull; ▼ Down = Reverse &bull; ◀ Left &bull; ▶ Right</div>

      <!-- DEDICATED CAR STOP -->
      <button class="btn-estop" style="height:46px;font-size:0.92rem;margin-top:4px;background:linear-gradient(135deg, #7f1d1d, #b91c1c);border-color:#f87171;" onclick="stopCarQuick()">
        🛑 STOP CAR MOTORS
      </button>
    </div>

    <!-- ===================================== -->
    <!-- TAB 2: ROBOTIC ARM CONTROLLER         -->
    <!-- (KEPT 100% AS YOU HAD IT BEFORE)      -->
    <!-- ===================================== -->
    <div id="sectionArm" style="display:none; flex-direction:column; gap:12px;">

      <!-- SHOULDER (CH 10) - ANTI-JERK & JOYSTICK SLIDE -->
      <div class="card">
        <div class="joint-title">
          <div>
            <span class="joint-name">Shoulder</span>
            <span class="joint-tag">ANTI-JERK</span>
          </div>
          <div id="dispS" class="joint-deg">90°</div>
        </div>
        <div class="btn-row">
          <button class="btn-step btn-down" onclick="step('s', 'down')">
            ▼ DOWN
            <span class="sub-lbl">-5° Smooth Step</span>
          </button>
          <button class="btn-step btn-up" onclick="step('s', 'up')">
            ▲ UP
            <span class="sub-lbl">+5° Smooth Step</span>
          </button>
        </div>
        <div class="joystick-box">
          <div class="joy-label-row">
            <span>◀ Slight Down</span>
            <span>Center: OFF</span>
            <span>Slight Up ▶</span>
          </div>
          <input type="range" class="joy-slider" id="joyShoulder" min="-100" max="100" value="0"
                 oninput="onJoyInput('s', this.value)"
                 onmouseup="resetJoy('s')"
                 ontouchend="resetJoy('s')">
          <div class="joy-hint">Slide for gentle slight movement &bull; Releases to snap off</div>
        </div>
      </div>

      <!-- BASE TURNTABLE (CH 11) - SHOULDER-STYLE ANTI-JERK & JOYSTICK SLIDE -->
      <div class="card">
        <div class="joint-title">
          <div>
            <span class="joint-name">Base Turntable</span>
            <span class="joint-tag">ANTI-JERK</span>
          </div>
          <div id="dispB" class="joint-deg">90°</div>
        </div>
        <div class="btn-row">
          <button class="btn-step btn-down" onclick="step('b', 'down')">
            ◀ LEFT
            <span class="sub-lbl">-5° Smooth Step</span>
          </button>
          <button class="btn-step btn-up" onclick="step('b', 'up')">
            ▶ RIGHT
            <span class="sub-lbl">+5° Smooth Step</span>
          </button>
        </div>
        <div class="joystick-box">
          <div class="joy-label-row">
            <span>◀ Slight Left</span>
            <span>Center: OFF</span>
            <span>Slight Right ▶</span>
          </div>
          <input type="range" class="joy-slider" id="joyBase" min="-100" max="100" value="0"
                 oninput="onJoyInput('b', this.value)"
                 onmouseup="resetJoy('b')"
                 ontouchend="resetJoy('b')">
          <div class="joy-hint">Slide for gentle slight movement &bull; Releases to snap off</div>
        </div>
      </div>

      <!-- ELBOW (CH 12) - DIRECT 5° STEP BUTTONS -->
      <div class="card">
        <div class="joint-title">
          <div>
            <span class="joint-name">Elbow</span>
            <span style="font-size:0.75rem;color:#64748b;margin-left:4px;">CH 12</span>
          </div>
          <div id="dispE" class="joint-deg">90°</div>
        </div>
        <div class="btn-row">
          <button class="btn-step btn-down" onclick="step('e', 'down')">
            ▼ DOWN
            <span class="sub-lbl">-5° Step</span>
          </button>
          <button class="btn-step btn-up" onclick="step('e', 'up')">
            ▲ UP
            <span class="sub-lbl">+5° Step</span>
          </button>
        </div>
      </div>

      <!-- GRIPPER CLAW (CH 13) - SLIDE ONLY (0° TO 160°) -->
      <div class="card">
        <div class="joint-title">
          <div>
            <span class="joint-name">Gripper Claw</span>
            <span class="joint-tag" style="background:rgba(34,197,94,0.15);color:#4ade80;border-color:rgba(34,197,94,0.3);">SLIDE ONLY</span>
          </div>
          <div id="dispG" class="joint-deg">30°</div>
        </div>
        <div style="display:flex; flex-direction:column; gap:8px;">
          <div class="joy-label-row">
            <span>0° (Open)</span>
            <span>Slide to Position</span>
            <span>160° (Closed)</span>
          </div>
          <input type="range" class="gripper-slider" id="gripperSlider" min="0" max="160" value="30"
                 oninput="onGripperInput(this.value)">
        </div>
      </div>

      <!-- QUICK PRESETS -->
      <div class="card">
        <span class="joint-name" style="font-size:0.95rem;margin-bottom:8px;display:block;">⚡ Quick Presets</span>
        <div class="quick-bar">
          <button class="btn-quick" onclick="setPreset(90, 90)">🏠 Center (90° / 90°)</button>
          <button class="btn-quick btn-lock" onclick="setPreset(180, 230)">🔒 Lock (180° / 230°)</button>
        </div>
      </div>

    </div>

    <div class="footer">
      L298N Full Speed Car + PCA9685 Arm &bull; ESP32 Unified Host
    </div>

  </div>

  <script>
    let isBusy = false;
    let isEstop = false;
    let joyTimers = {};
    let gripTimer = null;
    let carTimer = null;

    function switchTab(tab) {
      const isRover = (tab === 'rover');
      document.getElementById('sectionRover').style.display = isRover ? 'flex' : 'none';
      document.getElementById('sectionArm').style.display   = isRover ? 'none' : 'flex';
      document.getElementById('tabRover').classList.toggle('active', isRover);
      document.getElementById('tabArm').classList.toggle('active', !isRover);
    }

    function setInverts() {
      const l = document.getElementById('chkInvLeft').checked ? 1 : 0;
      const r = document.getElementById('chkInvRight').checked ? 1 : 0;
      const s = document.getElementById('chkSwapSteer').checked ? 1 : 0;
      const d = document.getElementById('chkSwapDir').checked ? 1 : 0;
      fetch(`/set_inverts?l=${l}&r=${r}&s=${s}&d=${d}`);
    }

    function updateEstopUI(stopped) {
      isEstop = stopped;
      const b = document.getElementById('badgeStatus');
      const btn = document.getElementById('btnEstop');
      const txt = document.getElementById('estopTxt');
      const sub = document.getElementById('estopSub');

      if (stopped) {
        b.innerText = '🚨 EMERGENCY STOPPED';
        b.className = 'badge estop';
        btn.classList.add('stopped');
        txt.innerText = '⚠️ SYSTEM STOPPED';
        sub.innerText = 'Tap to Reset & Resume Controls';
      } else {
        btn.classList.remove('stopped');
        txt.innerText = '🛑 EMERGENCY STOP';
        sub.innerText = 'Instantly Cut Power to Arm & Car';
      }
    }

    function toggleEstop() {
      if (!isEstop) {
        fetch('/estop')
          .then(r => r.json())
          .then(d => updateEstopUI(d.estop));
      } else {
        fetch('/resume_estop')
          .then(r => r.json())
          .then(d => {
            updateEstopUI(false);
            const b = document.getElementById('badgeStatus');
            b.innerText = 'STANDBY (AT REST)';
            b.className = 'badge standby';
          });
      }
    }

    function markActive() {
      if (isEstop) return;
      const b = document.getElementById('badgeStatus');
      b.innerText = 'ACTIVE';
      b.className = 'badge';
    }

    // ==========================================
    // 2D TOUCH JOYSTICK FOR CAR
    // ==========================================
    const joyZone = document.getElementById('joyZone');
    const joyStick = document.getElementById('joyStick');
    const carStatus = document.getElementById('carStatus');
    let joyActive = false;
    const maxRadius = 56;

    function handleJoy(e) {
      if (!joyActive || isEstop) return;
      const rect = joyZone.getBoundingClientRect();
      const centerX = rect.left + rect.width / 2;
      const centerY = rect.top + rect.height / 2;

      const clientX = e.touches ? e.touches[0].clientX : e.clientX;
      const clientY = e.touches ? e.touches[0].clientY : e.clientY;

      let dx = clientX - centerX;
      let dy = clientY - centerY;
      let dist = Math.sqrt(dx * dx + dy * dy);

      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }

      joyStick.style.transform = `translate(${dx}px, ${dy}px)`;

      // Map: X (-1.0 to +1.0, right is positive), Y (-1.0 to +1.0, forward/up is positive)
      let normX = +(dx / maxRadius).toFixed(2);
      let normY = +(-dy / maxRadius).toFixed(2);

      updateCarMotion(normX, normY);
    }

    function stopJoy() {
      if (!joyActive) return;
      joyActive = false;
      joyStick.style.transform = 'translate(0px, 0px)';
      updateCarMotion(0, 0);
    }

    joyZone.addEventListener('pointerdown', (e) => {
      joyActive = true;
      markActive();
      handleJoy(e);
      window.addEventListener('pointermove', handleJoy);
      window.addEventListener('pointerup', stopJoy);
    });

    function updateCarMotion(x, y) {
      if (x === 0 && y === 0) {
        carStatus.innerText = 'Car Stopped (0, 0)';
      } else {
        let dir = y > 0 ? 'FORWARD' : (y < 0 ? 'REVERSE' : '');
        let turn = x > 0 ? 'RIGHT' : (x < 0 ? 'LEFT' : '');
        carStatus.innerText = `Driving: ${dir} ${turn} [X:${x}, Y:${y}]`;
      }

      clearTimeout(carTimer);
      carTimer = setTimeout(() => {
        fetch(`/car?x=${x}&y=${y}`);
      }, 35);
    }

    function sendDpad(x, y) {
      markActive();
      updateCarMotion(x, y);
    }

    function stopCarQuick() {
      fetch('/car_stop');
      stopJoy();
      const st = document.getElementById('carStatus');
      if (st) st.innerText = 'Car Stopped (0, 0)';
    }

    // ==========================================
    // ROBOTIC ARM CONTROLS (EXACTLY AS BEFORE)
    // ==========================================
    function step(joint, dir) {
      if (isBusy || isEstop) return;
      isBusy = true;
      markActive();

      fetch('/step?j=' + joint + '&dir=' + dir)
        .then(r => r.json())
        .then(d => {
          document.getElementById('dispS').innerText = Math.round(d.s) + '°';
          document.getElementById('dispB').innerText = Math.round(d.b) + '°';
          document.getElementById('dispE').innerText = Math.round(d.e) + '°';
          isBusy = false;
        })
        .catch(() => { isBusy = false; });
    }

    function setPreset(sVal, eVal) {
      if (isEstop) return;
      markActive();
      fetch('/set?s=' + sVal + '&e=' + eVal)
        .then(r => r.json())
        .then(d => {
          document.getElementById('dispS').innerText = Math.round(d.s) + '°';
          document.getElementById('dispE').innerText = Math.round(d.e) + '°';
        });
    }

    function onJoyInput(joint, val) {
      if (isEstop) return;
      markActive();
      let speed = parseFloat(val) / 100.0;
      clearTimeout(joyTimers[joint]);
      joyTimers[joint] = setTimeout(() => {
        let ep = (joint === 's') ? '/joyshoulder?val=' : '/joybase?val=';
        fetch(ep + speed);
      }, 40);
    }

    function resetJoy(joint) {
      const slider = document.getElementById(joint === 's' ? 'joyShoulder' : 'joyBase');
      slider.value = 0;
      clearTimeout(joyTimers[joint]);
      if (!isEstop) {
        let ep = (joint === 's') ? '/joyshoulder?val=0' : '/joybase?val=0';
        fetch(ep)
          .then(r => r.json())
          .then(d => {
            if (joint === 's') {
              document.getElementById('dispS').innerText = Math.round(d.s) + '°';
            } else {
              document.getElementById('dispB').innerText = Math.round(d.b) + '°';
            }
          });
      }
    }

    function onGripperInput(val) {
      if (isEstop) return;
      markActive();
      document.getElementById('dispG').innerText = val + '°';
      clearTimeout(gripTimer);
      gripTimer = setTimeout(() => {
        fetch('/setgripper?val=' + val);
      }, 40);
    }

    // Periodic state sync
    setInterval(() => {
      fetch('/status')
        .then(r => r.json())
        .then(d => {
          document.getElementById('dispS').innerText = Math.round(d.s) + '°';
          document.getElementById('dispB').innerText = Math.round(d.b) + '°';
          document.getElementById('dispE').innerText = Math.round(d.e) + '°';
          document.getElementById('dispG').innerText = Math.round(d.g) + '°';
          if (d.estop) {
            updateEstopUI(true);
          } else if (d.active && !isEstop) {
            markActive();
          }
        })
        .catch(() => {});
    }, 1500);
  </script>
</body>
</html>
)rawliteral";

// ==========================================
// HTTP HANDLERS
// ==========================================
void sendJson() {
  bool anyActive = shoulderEngaged || baseEngaged || elbowEngaged || gripperEngaged;
  String json = "{\"s\":" + String(targetShoulder, 1) + 
                ",\"b\":" + String(targetBase, 1) + 
                ",\"e\":" + String(angleElbow, 1) + 
                ",\"g\":" + String(angleGripper, 1) + 
                ",\"active\":" + String(anyActive ? "true" : "false") + 
                ",\"estop\":" + String(isEmergencyStopped ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  sendJson();
}

void handleEstop() {
  triggerEmergencyStop();
  sendJson();
}

void handleResumeEstop() {
  isEmergencyStopped = false;
  Serial.println("[EMERGENCY STOP CLEARED] Ready for commands.");
  sendJson();
}

void handleSetInverts() {
  if (server.hasArg("l")) {
    invertLeftMotor = (server.arg("l").toInt() == 1);
  }
  if (server.hasArg("r")) {
    invertRightMotor = (server.arg("r").toInt() == 1);
  }
  if (server.hasArg("s")) {
    swapSteering = (server.arg("s").toInt() == 1);
  }
  if (server.hasArg("d")) {
    swapForwardReverse = (server.arg("d").toInt() == 1);
  }
  Serial.printf("[Car Config] InvL: %d | InvR: %d | SwapS: %d | SwapD: %d\n", 
                invertLeftMotor, invertRightMotor, swapSteering, swapForwardReverse);
  server.send(200, "text/plain", "OK");
}

void handleCar() {
  if (isEmergencyStopped) {
    stopCar();
    server.send(200, "text/plain", "STOPPED");
    return;
  }

  if (server.hasArg("x") && server.hasArg("y")) {
    carX = constrain(server.arg("x").toFloat(), -1.0f, 1.0f);
    carY = constrain(server.arg("y").toFloat(), -1.0f, 1.0f);
    lastCarCmdTime = millis();
    applyCarMotion(carX, carY);
  }
  server.send(200, "text/plain", "OK");
}

void handleCarStop() {
  stopCar();
  server.send(200, "text/plain", "CAR_STOPPED");
}

void handleStep() {
  if (isEmergencyStopped) {
    sendJson();
    return;
  }

  String joint = server.arg("j");
  String dir   = server.arg("dir");

  float delta = (dir == "up" || dir == "right") ? STEP_DEG : -STEP_DEG;

  if (joint == "s") {
    shoulderEngaged = true;
    targetShoulder  = constrain(targetShoulder + delta, 0.0f, MAX_DEG_SHOULDER);
    updateShoulderPWM();
  } else if (joint == "b") {
    baseEngaged = true;
    targetBase  = constrain(targetBase + delta, 0.0f, MAX_DEG_BASE);
    updateBasePWM();
  } else if (joint == "e") {
    elbowEngaged = true;
    angleElbow   = constrain(angleElbow + delta, 0.0f, MAX_DEG_ELBOW);
    updateElbowPWM();
  } else if (joint == "both") {
    shoulderEngaged = true;
    elbowEngaged    = true;
    targetShoulder  = constrain(targetShoulder + delta, 0.0f, MAX_DEG_SHOULDER);
    angleElbow      = constrain(angleElbow + delta,    0.0f, MAX_DEG_ELBOW);
    updateShoulderPWM();
    updateElbowPWM();
  }

  sendJson();
}

void handleJoyShoulder() {
  if (isEmergencyStopped) { sendJson(); return; }
  shoulderEngaged = true;
  if (server.hasArg("val")) {
    shoulderJogSpeed = constrain(server.arg("val").toFloat(), -1.0f, 1.0f);
  }
  sendJson();
}

void handleJoyBase() {
  if (isEmergencyStopped) { sendJson(); return; }
  baseEngaged = true;
  if (server.hasArg("val")) {
    baseJogSpeed = constrain(server.arg("val").toFloat(), -1.0f, 1.0f);
  }
  sendJson();
}

void handleSetGripper() {
  if (isEmergencyStopped) { sendJson(); return; }
  gripperEngaged = true;
  if (server.hasArg("val")) {
    angleGripper = constrain(server.arg("val").toFloat(), 0.0f, MAX_DEG_GRIPPER);
    updateGripperPWM();
  }
  sendJson();
}

void handleSet() {
  if (isEmergencyStopped) { sendJson(); return; }
  if (server.hasArg("s")) {
    shoulderEngaged = true;
    targetShoulder  = constrain(server.arg("s").toFloat(), 0.0f, MAX_DEG_SHOULDER);
    updateShoulderPWM();
  }
  if (server.hasArg("b")) {
    baseEngaged = true;
    targetBase  = constrain(server.arg("b").toFloat(), 0.0f, MAX_DEG_BASE);
    updateBasePWM();
  }
  if (server.hasArg("e")) {
    elbowEngaged = true;
    angleElbow   = constrain(server.arg("e").toFloat(), 0.0f, MAX_DEG_ELBOW);
    updateElbowPWM();
  }
  sendJson();
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.println("\n=============================================");
  Serial.println("  ESP32 Unified: Full-Speed Rover Car + Arm");
  Serial.println("=============================================");

  // Initialize L298N Motor Direction Pins
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);

  // Initialize L298N Motor Speed Pins via ESP32 LEDC PWM
  ledcSetup(LEDC_CH_LEFT,  LEDC_FREQ, LEDC_RES);
  ledcSetup(LEDC_CH_RIGHT, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(PIN_ENA, LEDC_CH_LEFT);
  ledcAttachPin(PIN_ENB, LEDC_CH_RIGHT);

  ledcWrite(LEDC_CH_LEFT,  0);
  ledcWrite(LEDC_CH_RIGHT, 0);

  Serial.println("[Car] L298N motors initialized (Full 100% Speed Enabled).");

  // Initialize I2C & PCA9685
  Wire.begin(I2C_SDA, I2C_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(100);

  // Initial target states centered at 90°
  targetShoulder   = 90.0f;
  currentShoulder  = 90.0f;
  targetBase       = 90.0f;
  currentBase      = 90.0f;
  angleElbow       = 90.0f;
  angleGripper     = 30.0f;
  shoulderJogSpeed = 0.0f;
  baseJogSpeed     = 0.0f;

  // Standby at start (detaches all motors completely until commanded)
  triggerEmergencyStop();
  isEmergencyStopped = false; // Standby (ready for first command from website)

  Serial.println("[Arm] Servos in STANDBY (Zero pulse, staying at current position).");

  // Start WiFi SoftAP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress IP = WiFi.softAPIP();

  Serial.printf("[WiFi] AP: %s | Pass: %s\n", AP_SSID, AP_PASS);
  Serial.print("[Web] Connect mobile to http://");
  Serial.println(IP);

  // Server Routes
  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/estop", handleEstop);
  server.on("/resume_estop", handleResumeEstop);
  server.on("/set_inverts", handleSetInverts);
  server.on("/car", handleCar);
  server.on("/car_stop", handleCarStop);
  server.on("/step", handleStep);
  server.on("/joyshoulder", handleJoyShoulder);
  server.on("/joybase", handleJoyBase);
  server.on("/setgripper", handleSetGripper);
  server.on("/set", handleSet);
  server.begin();

  Serial.println("[Web] HTTP Server Ready.");
}

// ==========================================
// LOOP: MOTION ENGINE & WEB HANDLING
// ==========================================
void loop() {
  server.handleClient();

  if (isEmergencyStopped) {
    stopCar();
    pwm.setPin(CH_SHOULDER, 0, false);
    pwm.setPin(CH_BASE,     0, false);
    pwm.setPin(CH_ELBOW,    0, false);
    pwm.setPin(CH_GRIPPER,  0, false);
    return;
  }

  unsigned long now = millis();

  // Car Safety Watchdog: If no joystick ping in CAR_WATCHDOG_MS while moving, auto-stop car
  if ((fabs(carX) > 0.05f || fabs(carY) > 0.05f) && (now - lastCarCmdTime > CAR_WATCHDOG_MS)) {
    stopCar();
  }

  // Robotic Arm Motion Loop every 20ms (50Hz)
  static unsigned long lastLoopUpdate = 0;
  if (now - lastLoopUpdate >= 20) {
    lastLoopUpdate = now;

    // 1. Shoulder Joystick Slew
    if (shoulderEngaged && fabs(shoulderJogSpeed) > 0.05f) {
      targetShoulder += (shoulderJogSpeed * 0.5f);
      targetShoulder = constrain(targetShoulder, 0.0f, MAX_DEG_SHOULDER);
    }

    // 2. Shoulder Anti-Jerk Exponential Smoothing
    if (shoulderEngaged) {
      if (fabs(targetShoulder - currentShoulder) > 0.02f) {
        currentShoulder = (currentShoulder * 0.82f) + (targetShoulder * 0.18f);
        if (fabs(targetShoulder - currentShoulder) < 0.08f) {
          currentShoulder = targetShoulder;
        }
        updateShoulderPWM();
      } else {
        updateShoulderPWM();
      }
    }

    // 3. Base Joystick Slew
    if (baseEngaged && fabs(baseJogSpeed) > 0.05f) {
      targetBase += (baseJogSpeed * 0.5f);
      targetBase = constrain(targetBase, 0.0f, MAX_DEG_BASE);
    }

    // 4. Base Anti-Jerk Exponential Smoothing
    if (baseEngaged) {
      if (fabs(targetBase - currentBase) > 0.02f) {
        currentBase = (currentBase * 0.82f) + (targetBase * 0.18f);
        if (fabs(targetBase - currentBase) < 0.08f) {
          currentBase = targetBase;
        }
        updateBasePWM();
      } else {
        updateBasePWM();
      }
    }

    // 5. Elbow Hold
    if (elbowEngaged) {
      updateElbowPWM();
    }

    // 6. Gripper Hold
    if (gripperEngaged) {
      updateGripperPWM();
    }
  }

  // Heartbeat blink
  static unsigned long lastBlink = 0;
  if (now - lastBlink >= 1000) {
    lastBlink = now;
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
}
