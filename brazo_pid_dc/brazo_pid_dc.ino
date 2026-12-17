/*
  brazo_pid_dc.ino
  This code was generated with the help of Claude Opus 5.5 (Anthropic).

  Position control of a 4-DoF robotic arm on an Arduino Nano R4.
    J0 base, J1 shoulder: TT130 DC motors (L298N driver), B10K potentiometers
                          as absolute angle sensors, PID at 200 Hz.
    J2 elbow (D9), J3 gripper (D10): servos.
  Control law (u in % PWM, angles in degrees):
    u = Kp*e + Ki*int(e) - Kd*dq/dt + Kg*cos(q - q_h) + Kv*dr/dt + Ufric*k(e)
  Serial: 115200 baud, newline. Type 'h' for the command list.
  CSV log: t_ms,sp0,q0,u0,sp1,q1,u1 (lines starting with '#' are messages).
*/

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <Servo.h>

// Configuration
#define NUM_JOINTS 2

const bool START_ENABLED = false;   // true = hold the position at power-up

// Motor pins: PWM (enable), IN1, IN2
struct MotorPins { uint8_t pwm, in1, in2; };
const MotorPins MOTOR_PINS[NUM_JOINTS] = {
  { 6, 8, 12 },   // J0 base: ENA, IN1, IN2 (OUT1/OUT2)
  { 5, 4, 7  },   // J1 shoulder: ENB, IN3, IN4 (OUT3/OUT4)
};
const uint8_t POT_PINS[NUM_JOINTS] = { A0, A1 };
const char* const JOINT_NAME[NUM_JOINTS] = { "BASE", "SHOULDER" };

// +1/-1 so that a positive PWM increases the measured angle
int8_t MOTOR_SIGN[NUM_JOINTS] = { +1, +1 };

// Two-point calibration: ADC reading -> degrees (commands 'a' and 'b')
struct Calib { float adcA, degA, adcB, degB; };
Calib CAL[NUM_JOINTS] = {
  { 5266.0f, 0.0f, 16.0f, 90.0f },
  { 10653.0f, -20.0f, 14633.0f, 37.0f },
};

// Joint limits (deg) and safety margins
float Q_MIN[NUM_JOINTS] = { -4.3f,  -15.0 };
float Q_MAX[NUM_JOINTS] = {  59.43f, 32.0f };
const float LIMIT_MARGIN = 4.0f;   // beyond this: inward motion only
const float HARD_MARGIN  = 12.0f;   // beyond this (PID): fault
const float RECOVER_EXTRA = 5.0f;   // allowed drift while returning into range

// PID gains (SIMC tuning): Kp %/deg, Ki %/(deg*s), Kd %*s/deg
float KP[NUM_JOINTS] = { 1.309f, 1.478f };
float KI[NUM_JOINTS] = { 3.396f, 3.045f };
float KD[NUM_JOINTS] = { 0.0072f, 0.1695f };

// Gravity feed-forward: Kg*cos(q - Q_HORIZ)
float KG[NUM_JOINTS]      = { 0.0f, 48.55f };
float Q_HORIZ[NUM_JOINTS] = { 0.0f, 0.0f };

// Speed feed-forward: Kv*dr/dt, with Kv = 1/K from the motor model
float KV[NUM_JOINTS]      = { 0.1226f, 0.0685f };

// Output limit, friction compensation and dead band
float U_MAX[NUM_JOINTS]   = { 70.0f, 100.0f };
float U_FRIC[NUM_JOINTS]  = { 25.0f, 22.0f };   // Coulomb friction (%)
float E_TOL[NUM_JOINTS]   = { 1.0f, 0.8f };   // enter dead band (deg)
float E_TOL_OUT[NUM_JOINTS] = { 2.0f, 1.6f };   // leave dead band (deg)
float E_FRIC[NUM_JOINTS]  = { 1.0f, 1.5f };   // friction ramp width (deg)

float DU_MAX[NUM_JOINTS]  = { 0.0f, 0.0f };   // PWM rate limit (%/s), 0 = off

float I_MAX[NUM_JOINTS]   = { 40.0f, 50.0f };   // integral limit (%)
float E_INT[NUM_JOINTS]   = { 5.0f, 10.0f };   // integral zone (deg)

// Setpoint ramps in deg/s, going up / down (0 = step)
float RATE_UP[NUM_JOINTS]   = { 90.0f, 60.0f };
float RATE_DOWN[NUM_JOINTS] = { 90.0f, 20.0f };

const uint32_t TS_US         = 5000;   // control period: 5 ms
const uint8_t  OVERSAMPLE    = 4;   // ADC samples averaged
const float    POS_EMA_ALPHA[NUM_JOINTS] = { 0.2f, 0.5f };   // position filter (1 = none)

// Servo blind window: after a servo moves, flagged joints ignore small errors
const uint32_t SERVO_BLANK_MS = 400;
const bool     BLANK_ON_SERVO[NUM_JOINTS] = { true, false };
const float    E_BLANK[NUM_JOINTS]        = { 4.0f, 0.0f };
const float    D_FILTER_TAU  = 0.015f;   // derivative filter (s)
const int      ADC_FAULT_LO  = 40;   // pot reading outside [LO, HI]: fault
const int      ADC_FAULT_HI  = 16343;

// Stall: near saturation without moving. Soft stall holds the position instead of a fault
const uint32_t STALL_MS[NUM_JOINTS]       = { 1500, 3000 };
const float    STALL_MIN_MOVE[NUM_JOINTS] = { 2.0f, 1.0f };
const bool     STALL_SOFT[NUM_JOINTS]     = { false, true };
// Wrong-direction detection
const uint32_t REVERSE_MS    = 120;
const float    REVERSE_MIN_VEL = 15.0f;
const float    REVERSE_MIN_ERR = 8.0f;   // ignore small overshoots

// Servos (joints 2 and 3)
#define NUM_SERVOS 2
const uint8_t SERVO_PINS[NUM_SERVOS] = { 9, 10 };
const char* const SERVO_NAME[NUM_SERVOS] = { "ELBOW", "GRIPPER" };

// Servo limits and start angle (deg)
float SERVO_MIN[NUM_SERVOS]  = {  10.0f, 0.0f };
float SERVO_MAX[NUM_SERVOS]  = { 170.0f, 170.0f };
float SERVO_INIT[NUM_SERVOS] = {  180.0f,  0.0f };

// State
enum Mode : uint8_t { MODE_OFF = 0, MODE_PID = 1, MODE_OPEN = 2 };

struct Joint {
  Mode  mode;
  bool  fault;
  int   raw;   // averaged ADC
  float q;   // filtered angle (deg)
  float qPrev;
  float spTarget;   // final setpoint (deg)
  float sp;   // ramped setpoint (deg)
  float iTerm;
  float dTerm;
  float u;   // output (% PWM)
  float uOpen;
  float vel;   // speed estimate (deg/s)
  uint32_t stallStartMs;
  uint32_t revStartMs;
  float stallRefQ;
  bool  inBand;   // inside the dead band
  float outBest;   // closest distance to the range (recovery)
};

Joint J[NUM_JOINTS];
uint32_t lastTickUs = 0;
uint32_t t0Ms = 0;
uint16_t logEvery = 0;   // log every n cycles (0 = off)
uint16_t logCounter = 0;
uint32_t maxLoopUs = 0;   // longest loop time (diagnostics)
uint32_t lastServoMoveMs = 0;   // last servo move (blind window)

Servo servos[NUM_SERVOS];
float servoPos[NUM_SERVOS];

char rxBuf[64];
uint8_t rxLen = 0;

// Hardware
int readRawAdc(uint8_t j) {
  long acc = 0;
  for (uint8_t i = 0; i < OVERSAMPLE; i++) acc += analogRead(POT_PINS[j]);
  return (int)(acc / OVERSAMPLE);
}

float rawToDeg(uint8_t j, float raw) {
  const Calib& c = CAL[j];
  return c.degA + (raw - c.adcA) * (c.degB - c.degA) / (c.adcB - c.adcA);
}

// Positive pct increases the angle; 0 = coast
void setMotor(uint8_t j, float pct) {
  pct *= MOTOR_SIGN[j];
  int duty = (int)(fabsf(pct) * 2.55f + 0.5f);
  if (duty > 255) duty = 255;
  const MotorPins& m = MOTOR_PINS[j];
  if (duty == 0) {
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
  } else if (pct > 0) {
    digitalWrite(m.in1, HIGH);
    digitalWrite(m.in2, LOW);
  } else {
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, HIGH);
  }
  analogWrite(m.pwm, duty);
}

// Short brake (IN1 = IN2 = HIGH)
void brakeJoint(uint8_t j) {
  const MotorPins& m = MOTOR_PINS[j];
  digitalWrite(m.in1, HIGH);
  digitalWrite(m.in2, HIGH);
  analogWrite(m.pwm, 255);
}

void stopJoint(uint8_t j) {
  J[j].u = 0;
  J[j].uOpen = 0;
  setMotor(j, 0);
}

void setServo(uint8_t k, float deg) {
  deg = constrain(deg, SERVO_MIN[k], SERVO_MAX[k]);
  if (fabsf(deg - servoPos[k]) > 0.3f) lastServoMoveMs = millis();   // starts the blind window
  servoPos[k] = deg;
  servos[k].write((int)(deg + 0.5f));
}

void setFault(uint8_t j, const char* why) {
  if (!J[j].fault) {
    Serial.print(F("# FAULT J")); Serial.print(j);
    Serial.print(F(" (")); Serial.print(JOINT_NAME[j]); Serial.print(F("): "));
    Serial.println(why);
  }
  J[j].fault = true;
  J[j].mode = MODE_OFF;
  J[j].u = 0;
  J[j].uOpen = 0;
  brakeJoint(j);
}

// Control

// Start the PID at the current position. If out of range, return to the nearest limit.
void enablePID(uint8_t j) {
  J[j].fault = false;
  J[j].spTarget = constrain(J[j].q, Q_MIN[j], Q_MAX[j]);
  J[j].sp = J[j].q;
  J[j].iTerm = 0;
  J[j].dTerm = 0;
  J[j].qPrev = J[j].q;
  J[j].stallStartMs = 0;
  J[j].revStartMs = 0;
  J[j].inBand = true;

  float out = max(max(Q_MIN[j] - J[j].q, J[j].q - Q_MAX[j]), 0.0f);
  J[j].outBest = out;
  if (out > 0.5f) {
    Serial.print(F("# J")); Serial.print(j); Serial.print(F(" (")); Serial.print(JOINT_NAME[j]);
    Serial.print(F(") out of limits by ")); Serial.print(out, 1);
    Serial.print(F(" deg: returning to ")); Serial.println(J[j].spTarget, 1);
  }
  J[j].mode = MODE_PID;
}

// Read, convert and filter the angle; the speed estimate is used by the safety checks
void readSensor(uint8_t j) {
  Joint& s = J[j];
  s.raw = readRawAdc(j);
  if (s.raw < ADC_FAULT_LO || s.raw > ADC_FAULT_HI) {
    if (s.mode != MODE_OFF) setFault(j, "potentiometer reading out of range (loose wire or end stop)");
  }
  float qNew = rawToDeg(j, (float)s.raw);
  s.qPrev = s.q;
  s.q = POS_EMA_ALPHA[j] * qNew + (1.0f - POS_EMA_ALPHA[j]) * s.q;
  s.vel += 0.1f * ((s.q - s.qPrev) / (TS_US * 1e-6f) - s.vel);
}

// PID + feed-forward for one joint. Returns the PWM in %.
float pidUpdate(uint8_t j, float dt) {
  Joint& s = J[j];

  // Setpoint ramp
  float spOld = s.sp;
  float d = s.spTarget - s.sp;
  float rate = (d >= 0) ? RATE_UP[j] : RATE_DOWN[j];
  if (rate > 0) {
    float step = rate * dt;
    s.sp += constrain(d, -step, step);
  } else {
    s.sp = s.spTarget;
  }
  float spVel = (rate > 0) ? (s.sp - spOld) / dt : 0.0f;
  bool ramping = (rate > 0) && (fabsf(s.spTarget - s.sp) > 1e-3f || spVel != 0.0f);

  // Dead band with hysteresis
  float e = s.sp - s.q;
  float ae = fabsf(e);
  if (s.inBand) { if (ae > E_TOL_OUT[j]) s.inBand = false; }
  else          { if (ae < E_TOL[j])     s.inBand = true;  }
  bool inBand = s.inBand;

  // Servo blind window
  if (BLANK_ON_SERVO[j] && (millis() - lastServoMoveMs) < SERVO_BLANK_MS && ae < E_BLANK[j]) {
    inBand = true;
  }
  // Error measured from the band edge, so P starts from zero
  float eUse = inBand ? 0.0f : (e > 0 ? ae - E_TOL[j] : -(ae - E_TOL[j]));

  float P = KP[j] * eUse;

  // Filtered derivative on the measurement
  float dRaw = -KD[j] * (s.q - s.qPrev) / dt;
  float a = dt / (D_FILTER_TAU + dt);
  s.dTerm += a * (dRaw - s.dTerm);

  // Feed-forward: gravity + speed + smooth friction (0 to U_FRIC over E_FRIC deg)
  float ff = KG[j] * cosf((s.q - Q_HORIZ[j]) * (float)DEG_TO_RAD)
           + KV[j] * spVel;
  if (!inBand) {
    float k = (E_FRIC[j] > 0) ? constrain(fabsf(eUse) / E_FRIC[j], 0.0f, 1.0f) : 1.0f;
    ff += (e > 0 ? 1.0f : -1.0f) * U_FRIC[j] * k;
  }

  // Anti-windup: integrate near the setpoint; far away or on a ramp, only discharge towards 0
  float uTry = P + s.iTerm + s.dTerm + ff;
  bool pushingSatHigh = (uTry >= U_MAX[j]) && (eUse > 0);
  bool pushingSatLow  = (uTry <= -U_MAX[j]) && (eUse < 0);

  bool nearSp = fabsf(e) < E_INT[j];
  if (!inBand && !pushingSatHigh && !pushingSatLow) {
    if (!ramping && nearSp) {
      s.iTerm += KI[j] * e * dt;
    } else if (s.iTerm * e < 0) {
      float nI = s.iTerm + KI[j] * e * dt;
      s.iTerm = (nI * s.iTerm < 0) ? 0.0f : nI;
    }
    s.iTerm = constrain(s.iTerm, -I_MAX[j], I_MAX[j]);
  }

  float u = P + s.iTerm + s.dTerm + ff;
  u = constrain(u, -U_MAX[j], U_MAX[j]);

  // Optional PWM rate limit
  if (DU_MAX[j] > 0) {
    float du = DU_MAX[j] * dt;
    u = constrain(u, s.u - du, s.u + du);
  }
  return u;
}

// Safety checks (PID and open loop). Returns the allowed PWM.
float applySafety(uint8_t j, float u) {
  Joint& s = J[j];

  // Outside the range: only inward motion
  if (s.q > Q_MAX[j] + LIMIT_MARGIN && u > 0) u = 0;
  if (s.q < Q_MIN[j] - LIMIT_MARGIN && u < 0) u = 0;

  // Hard limit; moving back into range is allowed
  if (s.mode == MODE_PID) {
    float out = max(max(Q_MIN[j] - s.q, s.q - Q_MAX[j]), 0.0f);
    if (out < s.outBest) s.outBest = out;
    if (out > HARD_MARGIN && out > s.outBest + RECOVER_EXTRA) {
      setFault(j, "beyond the hard limit and moving away (check MOTOR_SIGN and the calibration)");
      return 0;
    }
  }

  // Moving fast against the PWM and away from the setpoint
  bool awayFromSp = (s.mode != MODE_PID) ||
                    ((s.sp - s.q) * s.vel < 0 && fabsf(s.sp - s.q) > REVERSE_MIN_ERR);
  if (fabsf(u) > U_FRIC[j] + 5.0f && u * s.vel < 0 && fabsf(s.vel) > REVERSE_MIN_VEL && awayFromSp) {
    uint32_t now = millis();
    if (s.revStartMs == 0) s.revStartMs = now;
    else if (now - s.revStartMs > REVERSE_MS) {
      setFault(j, "moving against the PWM (check MOTOR_SIGN)");
      return 0;
    }
  } else {
    s.revStartMs = 0;
  }

  // Stall detection
  float uLim = (s.mode == MODE_PID) ? U_MAX[j] : 100.0f;
  if (fabsf(u) >= 0.9f * uLim && uLim > 0) {
    uint32_t now = millis();
    if (s.stallStartMs == 0) { s.stallStartMs = now; s.stallRefQ = s.q; }
    if (fabsf(s.q - s.stallRefQ) > STALL_MIN_MOVE[j]) { s.stallStartMs = now; s.stallRefQ = s.q; }
    else if (now - s.stallStartMs > STALL_MS[j]) {
      if (s.mode == MODE_PID && STALL_SOFT[j]) {
        Serial.print(F("# WARNING J")); Serial.print(j);
        Serial.print(F(" (")); Serial.print(JOINT_NAME[j]);
        Serial.print(F("): cannot reach the setpoint, holding at "));
        Serial.println(s.q, 1);
        s.spTarget = constrain(s.q, Q_MIN[j], Q_MAX[j]);
        s.sp = s.spTarget;
        s.stallStartMs = 0;

        // Soft stall: hold here with gravity feed-forward only
        s.iTerm = 0;
        s.dTerm = 0;
        float uHold = KG[j] * cosf((s.q - Q_HORIZ[j]) * (float)DEG_TO_RAD);
        return constrain(uHold, -U_MAX[j], U_MAX[j]);
      }
      setFault(j, "motor stalled (saturated without moving)");
      return 0;
    }
  } else {
    s.stallStartMs = 0;
  }
  return u;
}

void controlStep(float dt) {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    readSensor(j);
    Joint& s = J[j];
    float u = 0;
    if (s.mode == MODE_PID)       u = pidUpdate(j, dt);
    else if (s.mode == MODE_OPEN) u = s.uOpen;
    if (s.mode != MODE_OFF) u = applySafety(j, u);
    if (s.mode == MODE_OFF) u = 0;
    s.u = u;
    if (s.fault) brakeJoint(j);   // braked until 'x'
    else         setMotor(j, u);
  }
}

// Logging and serial commands
void logLine() {
  Serial.print(millis() - t0Ms);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(','); Serial.print(J[j].sp, 2);
    Serial.print(','); Serial.print(J[j].q, 2);
    Serial.print(','); Serial.print(J[j].u, 1);
  }
  Serial.println();
}

void printHelp() {
  Serial.println(F("# Commands (j = 0 base, 1 shoulder)"));
  Serial.println(F("# e [j]          enable PID (holds the current position)"));
  Serial.println(F("# x [j]          stop motors and clear faults"));
  Serial.println(F("# s j deg        position setpoint (j = 2 elbow and 3 gripper move the servos)"));
  Serial.println(F("# m q0 q1 s2 s3  all four setpoints at once (used by mando.py)"));
  Serial.println(F("# i              limits and positions for the PC"));
  Serial.println(F("# o j pct        open loop: direct PWM -100..100 (direction test / identification)"));
  Serial.println(F("# k j kp ki kd   PID gains (parallel form, %/deg)"));
  Serial.println(F("# g j kg [qh]    gravity feed-forward (%) [and horizontal angle]"));
  Serial.println(F("# v j kv         speed feed-forward (%/(deg/s)), ramps only"));
  Serial.println(F("# f j pct [ef]   Coulomb friction (%) [and ramp width in deg]"));
  Serial.println(F("# u j pct        PWM limit"));
  Serial.println(F("# t j tol [out]  dead band: enter below tol, leave above out (default 2*tol)"));
  Serial.println(F("# d j pct/s      max PWM rate in PID (0 = no limit)"));
  Serial.println(F("# r j up [down]  setpoint ramp in deg/s going up [and down] (0 = step)"));
  Serial.println(F("# a j deg        calibration point A = current position"));
  Serial.println(F("# b j deg        calibration point B = current position"));
  Serial.println(F("# l n            CSV log every n cycles (0 = off; 1 = 200 Hz; 2 = 100 Hz)"));
  Serial.println(F("# p              status and settings"));
}

void printStatus() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    const Joint& s = J[j];
    Serial.print(F("# J")); Serial.print(j); Serial.print(' '); Serial.print(JOINT_NAME[j]);
    Serial.print(F(" mode=")); Serial.print(s.mode == MODE_PID ? "PID" : (s.mode == MODE_OPEN ? "OPEN" : "OFF"));
    Serial.print(F(" fault=")); Serial.print(s.fault ? "YES" : "no");
    Serial.print(F(" raw=")); Serial.print(s.raw);
    Serial.print(F(" q=")); Serial.print(s.q, 2);
    Serial.print(F(" sp=")); Serial.print(s.spTarget, 2);
    Serial.print(F(" u=")); Serial.println(s.u, 1);
    Serial.print(F("#    Kp=")); Serial.print(KP[j], 4);
    Serial.print(F(" Ki=")); Serial.print(KI[j], 4);
    Serial.print(F(" Kd=")); Serial.print(KD[j], 4);
    Serial.print(F(" Kg=")); Serial.print(KG[j], 2);
    Serial.print(F(" Qh=")); Serial.print(Q_HORIZ[j], 1);
    Serial.print(F(" Kv=")); Serial.print(KV[j], 4);
    Serial.print(F(" Ufric=")); Serial.print(U_FRIC[j], 1);
    Serial.print(F(" Efric=")); Serial.print(E_FRIC[j], 1);
    Serial.print(F(" Umax=")); Serial.print(U_MAX[j], 1);
    Serial.print(F(" tol=")); Serial.print(E_TOL[j], 2);
    Serial.print(F("/")); Serial.print(E_TOL_OUT[j], 2);
    Serial.print(F(" dUmax=")); Serial.print(DU_MAX[j], 0);
    Serial.print(F(" rate_up=")); Serial.print(RATE_UP[j], 1);
    Serial.print(F(" rate_down=")); Serial.println(RATE_DOWN[j], 1);
    Serial.print(F("#    CAL {")); Serial.print(CAL[j].adcA, 0); Serial.print(F("f, "));
    Serial.print(CAL[j].degA, 1); Serial.print(F("f, ")); Serial.print(CAL[j].adcB, 0);
    Serial.print(F("f, ")); Serial.print(CAL[j].degB, 1); Serial.println(F("f }"));
  }
  for (uint8_t k = 0; k < NUM_SERVOS; k++) {
    Serial.print(F("# J")); Serial.print(NUM_JOINTS + k); Serial.print(' '); Serial.print(SERVO_NAME[k]);
    Serial.print(F(" (servo) pos=")); Serial.print(servoPos[k], 1);
    Serial.print(F(" min=")); Serial.print(SERVO_MIN[k], 1);
    Serial.print(F(" max=")); Serial.println(SERVO_MAX[k], 1);
  }
  Serial.print(F("# Ts=")); Serial.print(TS_US); Serial.print(F(" us, max compute=")); Serial.print(maxLoopUs);
  Serial.println(F(" us"));
}

bool parseJoint(const char* tok, uint8_t& j) {
  if (!tok) return false;
  int v = atoi(tok);
  if (v < 0 || v >= NUM_JOINTS) { Serial.println(F("# invalid joint")); return false; }
  j = (uint8_t)v;
  return true;
}

bool parseFloat(const char* tok, float& out) {
  if (!tok) { Serial.println(F("# missing number")); return false; }
  char* end;
  out = (float)strtod(tok, &end);
  if (end == tok) { Serial.println(F("# invalid number")); return false; }
  return true;
}

// Parses one command line (see printHelp)
void handleCommand(char* line) {
  char* cmd = strtok(line, " ,\t");
  if (!cmd) return;
  char* t1 = strtok(NULL, " ,\t");
  char* t2 = strtok(NULL, " ,\t");
  char* t3 = strtok(NULL, " ,\t");
  char* t4 = strtok(NULL, " ,\t");
  uint8_t j;
  float v1, v2, v3;

  switch (cmd[0]) {
    case 'h': case '?': printHelp(); break;

    case 'e':
      if (t1) { if (parseJoint(t1, j)) enablePID(j); }
      else for (uint8_t i = 0; i < NUM_JOINTS; i++) enablePID(i);
      Serial.println(F("# PID enabled"));
      break;

    case 'x':
      if (t1) { if (parseJoint(t1, j)) { J[j].mode = MODE_OFF; J[j].fault = false; stopJoint(j); } }
      else for (uint8_t i = 0; i < NUM_JOINTS; i++) { J[i].mode = MODE_OFF; J[i].fault = false; stopJoint(i); }
      Serial.println(F("# motors stopped"));
      break;

    case 's': {
      int idx = t1 ? atoi(t1) : -1;
      if (idx >= NUM_JOINTS && idx < NUM_JOINTS + NUM_SERVOS) {
        if (parseFloat(t2, v1)) {
          uint8_t k = idx - NUM_JOINTS;
          if (v1 < SERVO_MIN[k] || v1 > SERVO_MAX[k]) Serial.println(F("# setpoint clipped to the limits"));
          setServo(k, v1);
        }
      } else if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        if (J[j].mode != MODE_PID) enablePID(j);
        float c = constrain(v1, Q_MIN[j], Q_MAX[j]);
        if (c != v1) Serial.println(F("# setpoint clipped to the limits"));
        J[j].spTarget = c;
      }
      break;
    }

    case 'm': {   // m q0 q1 s2 s3: all four setpoints (mando.py)
      char* tk[NUM_JOINTS + NUM_SERVOS] = { t1, t2, t3, t4 };
      float val[NUM_JOINTS + NUM_SERVOS];
      for (uint8_t i = 0; i < NUM_JOINTS + NUM_SERVOS; i++) {
        if (!tk[i]) return;
        char* end;
        val[i] = (float)strtod(tk[i], &end);
        if (end == tk[i]) return;
      }

      for (uint8_t i = 0; i < NUM_JOINTS; i++)
        if (J[i].mode == MODE_PID && !J[i].fault) J[i].spTarget = constrain(val[i], Q_MIN[i], Q_MAX[i]);
      for (uint8_t k = 0; k < NUM_SERVOS; k++) setServo(k, val[NUM_JOINTS + k]);
      break;
    }

    case 'i':   // I idx min max pos state (0 off, 1 PID, 2 open, 9 fault)
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        Serial.print(F("I ")); Serial.print(i); Serial.print(' ');
        Serial.print(Q_MIN[i], 2); Serial.print(' '); Serial.print(Q_MAX[i], 2); Serial.print(' ');
        Serial.print(J[i].q, 2); Serial.print(' ');
        Serial.println(J[i].fault ? 9 : (int)J[i].mode);
      }
      for (uint8_t k = 0; k < NUM_SERVOS; k++) {
        Serial.print(F("I ")); Serial.print(NUM_JOINTS + k); Serial.print(' ');
        Serial.print(SERVO_MIN[k], 2); Serial.print(' '); Serial.print(SERVO_MAX[k], 2); Serial.print(' ');
        Serial.print(servoPos[k], 2); Serial.println(F(" 1"));
      }
      break;

    case 'o':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        J[j].fault = false;
        J[j].stallStartMs = 0;
        J[j].revStartMs = 0;
        J[j].uOpen = constrain(v1, -100.0f, 100.0f);
        J[j].mode = MODE_OPEN;
      }
      break;

    case 'k':
      if (parseJoint(t1, j) && parseFloat(t2, v1) && parseFloat(t3, v2) && parseFloat(t4, v3)) {
        KP[j] = v1; KI[j] = v2; KD[j] = v3;
        if (KI[j] == 0) J[j].iTerm = 0;
        Serial.println(F("# gains updated"));
      }
      break;

    case 'g':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        KG[j] = v1;
        if (t3 && parseFloat(t3, v2)) Q_HORIZ[j] = v2;
      }
      break;
    case 'v': if (parseJoint(t1, j) && parseFloat(t2, v1)) KV[j] = v1; break;
    case 'f':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        U_FRIC[j] = constrain(v1, 0.0f, 70.0f);
        if (t3 && parseFloat(t3, v2)) E_FRIC[j] = fabsf(v2);
      }
      break;
    case 'u': if (parseJoint(t1, j) && parseFloat(t2, v1)) U_MAX[j] = constrain(v1, 5.0f, 100.0f); break;
    case 't':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        E_TOL[j] = fabsf(v1);
        E_TOL_OUT[j] = 2.0f * E_TOL[j];
        if (t3 && parseFloat(t3, v2)) E_TOL_OUT[j] = max(fabsf(v2), E_TOL[j]);
      }
      break;
    case 'd': if (parseJoint(t1, j) && parseFloat(t2, v1)) DU_MAX[j] = fabsf(v1); break;
    case 'r':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        RATE_UP[j] = fabsf(v1);
        RATE_DOWN[j] = fabsf(v1);
        if (t3 && parseFloat(t3, v2)) RATE_DOWN[j] = fabsf(v2);
      }
      break;

    case 'a': case 'b':
      if (parseJoint(t1, j) && parseFloat(t2, v1)) {
        long acc = 0;
        for (int i = 0; i < 64; i++) acc += analogRead(POT_PINS[j]);
        float raw = acc / 64.0f;
        if (cmd[0] == 'a') { CAL[j].adcA = raw; CAL[j].degA = v1; }
        else               { CAL[j].adcB = raw; CAL[j].degB = v1; }
        Serial.print(F("# point ")); Serial.print(cmd[0]); Serial.print(F(" raw="));
        Serial.print(raw, 1); Serial.print(F(" -> ")); Serial.print(v1, 1); Serial.println(F(" deg"));
        Serial.println(F("# (copy the CAL line from 'p' into the code to make it permanent)"));

        // Resync the filter
        J[j].q = J[j].qPrev = rawToDeg(j, raw);
        if (J[j].mode == MODE_PID) enablePID(j);
      }
      break;

    case 'l':
      if (parseFloat(t1, v1)) {
        logEvery = (uint16_t)max(0.0f, v1);
        logCounter = 0;
        t0Ms = millis();
        if (logEvery) Serial.println(F("t_ms,sp0,q0,u0,sp1,q1,u1"));
      }
      break;

    case 'p': printStatus(); break;

    default: Serial.println(F("# unknown command (h = help)")); break;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        handleCommand(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

// Setup and main loop
void setup() {
  Serial.begin(115200);
  analogReadResolution(14);

  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    pinMode(MOTOR_PINS[j].pwm, OUTPUT);
    pinMode(MOTOR_PINS[j].in1, OUTPUT);
    pinMode(MOTOR_PINS[j].in2, OUTPUT);
    stopJoint(j);

    // Absolute sensor: no homing needed
    J[j].raw = readRawAdc(j);
    J[j].q = J[j].qPrev = rawToDeg(j, (float)J[j].raw);
    J[j].mode = MODE_OFF;
    J[j].fault = false;
    if (START_ENABLED) enablePID(j);
  }

  for (uint8_t k = 0; k < NUM_SERVOS; k++) {
    servos[k].attach(SERVO_PINS[k]);
    setServo(k, SERVO_INIT[k]);
  }

  t0Ms = millis();
  lastTickUs = micros();
  Serial.println(F("# brazo_pid_dc v1.4 ready. Type h for help."));
}

void loop() {
  pollSerial();

  uint32_t now = micros();
  if ((uint32_t)(now - lastTickUs) >= TS_US) {
    // If far behind (e.g. serial output), skip the missed cycles
    if ((uint32_t)(now - lastTickUs) > 4 * TS_US) lastTickUs = now;
    else lastTickUs += TS_US;

    const float dt = TS_US * 1e-6f;
    controlStep(dt);

    if (logEvery && ++logCounter >= logEvery) {
      logCounter = 0;
      logLine();
    }

    uint32_t busy = micros() - now;
    if (busy > maxLoopUs) maxLoopUs = busy;
  }
}
