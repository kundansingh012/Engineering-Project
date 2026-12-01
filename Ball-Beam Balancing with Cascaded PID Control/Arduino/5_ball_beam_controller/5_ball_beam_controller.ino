// ============================================================
//  MTRN8066 — Ball-Beam Cascaded PID Controller
//  Teensy 4.0
//
//  ARCHITECTURE:
//    Outer loop (50 Hz):  ball position x [mm] → target angle θ [deg]
//    Inner loop (200 Hz): beam angle θ [deg]   → motor PWM
//
//  TUNING ORDER:
//    1. Disable outer loop: type 'o0'
//       Tune inner angle loop with 'p','d','i' as before
//    2. Enable outer loop: type 'o1'
//       Tune outer loop with 'P','D','I' (capitals)
//    3. Command ball positions with 'x<mm>' e.g. x40 x-40 x0
// ============================================================

// ── PINS ────────────────────────────────────────────────────
const int ENC_A   = 2;
const int ENC_B   = 3;
const int PWM_PIN = 5;
const int DIR_1   = 6;
const int DIR_2   = 7;
const int POT_PIN = A0;

// ── ENCODER ─────────────────────────────────────────────────
const float COUNTS_PER_REV = 537.6;
const float DEG_PER_COUNT  = 360.0 / COUNTS_PER_REV;

// ── POTENTIOMETER CALIBRATION ────────────────────────────────
// POT_MIN = raw ADC when ball is at negative end (−68.5 mm)
// POT_MAX = raw ADC when ball is at positive end (+68.5 mm)
const int   POT_MIN     = 935;
const int   POT_MAX     = 64;
const float BEAM_HALF   = 72;   // mm, half beam length

// ── TIMING ──────────────────────────────────────────────────
const uint32_t INNER_US   = 5000;    // 5 ms  = 200 Hz inner loop
const uint32_t OUTER_US   = 20000;   // 20 ms =  50 Hz outer loop
const float    DT_INNER   = INNER_US / 1e6f;
const float    DT_OUTER   = OUTER_US / 1e6f;

// ── INNER LOOP GAINS (angle → PWM) ──────────────────────────
float Kp_in = 65;
float Ki_in = 0.0;
float Kd_in = 0.0;

// ── OUTER LOOP GAINS (position mm → angle deg) ──────────────
// Start with Kp_out only. A 10 mm error → ~1-2° command is typical.
// Kp_out = 0.1 means 10 mm error → 1.0° target angle
float Kp_out = 0.22;
float Ki_out = 0.0;
float Kd_out = 0.001;

// ── DEADBAND (tune via serial: 'cw<v>' and 'cc<v>') ─────────
int DEADBAND_CW  = 50;
int DEADBAND_CCW = 50;

// ── GRAVITY FEEDFORWARD ──────────────────────────────────────
float GRAVITY_FF = 0.0;

// ── OUTPUT LIMITS ────────────────────────────────────────────
const int   MAX_PWM         = 200;
const float INNER_INTEG_LIM = 30.0;   // deg·s
const float OUTER_INTEG_LIM = 20.0;   // mm·s
const float MAX_ANGLE_CMD   = 10.0;   // deg — outer loop angle limit (safety)
const float ANGLE_DEAD      = 0.1;    // deg — inner integrator dead zone
const float POS_DEAD        = 1.0;    // mm  — outer integrator dead zone

// ── STATE FLAGS ──────────────────────────────────────────────
bool outerEnabled = false;   // start with inner only; type 'o1' to enable

// ── SETPOINTS ────────────────────────────────────────────────
float targetPos_mm  = 0.0;   // commanded ball position (outer loop)
float targetAngle   = 0.0;   // commanded beam angle — set by outer or directly

// ── PID STATE — INNER ────────────────────────────────────────
float integral_in   = 0.0;
float prevAngle     = 0.0;

// ── PID STATE — OUTER ────────────────────────────────────────
float integral_out  = 0.0;
float prevPos       = 0.0;

// ── MEASUREMENTS ─────────────────────────────────────────────
float currentAngle  = 0.0;
float currentPos    = 0.0;

// ── ENCODER ─────────────────────────────────────────────────
volatile long encoderCount = 0;
volatile uint8_t prevState = 0;

const int8_t qTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

// ── TIMING ──────────────────────────────────────────────────
uint32_t lastInnerTime  = 0;
uint32_t lastOuterTime  = 0;
uint32_t lastPrintTime  = 0;
uint32_t lastPlotTime   = 0;

// ── SERIAL ──────────────────────────────────────────────────
String serialBuffer = "";
bool   plotMode     = false;   // 'v' toggles CSV plot output

// ============================================================
//  ENCODER ISR
// ============================================================
void FASTRUN updateEncoder() {
  uint8_t a = digitalReadFast(ENC_A);
  uint8_t b = digitalReadFast(ENC_B);
  uint8_t curr = (a << 1) | b;
  encoderCount += qTable[(prevState << 2) | curr];
  prevState = curr;
}

// ============================================================
//  POTENTIOMETER → BALL POSITION (mm)
// ============================================================
float readBallPosition() {
  int raw = analogRead(POT_PIN);
  // Map: POT_MIN → -BEAM_HALF, POT_MAX → +BEAM_HALF
  float x = ((float)(raw - POT_MIN) / (float)(POT_MAX - POT_MIN))
             * (2.0f * BEAM_HALF) - BEAM_HALF;
  return constrain(x, -BEAM_HALF, BEAM_HALF);
}

// ============================================================
//  MOTOR DRIVE — asymmetric deadband + gravity feedforward
// ============================================================
void driveMotor(int pidOutput) {
  int raw   = constrain(pidOutput, -MAX_PWM, MAX_PWM);
  int ff    = (int)(GRAVITY_FF * (-currentAngle / 10.0f));
  ff        = constrain(ff, -40, 40);
  int total = constrain(raw + ff, -MAX_PWM, MAX_PWM);
  int pwm   = 0;

  if (total > 0) {
    pwm = map(constrain(total, 1, MAX_PWM), 1, MAX_PWM, DEADBAND_CW, 255);
    digitalWrite(DIR_1, HIGH);
    digitalWrite(DIR_2, LOW);
  } else if (total < 0) {
    pwm = map(constrain(-total, 1, MAX_PWM), 1, MAX_PWM, DEADBAND_CCW, 255);
    digitalWrite(DIR_1, LOW);
    digitalWrite(DIR_2, HIGH);
  } else {
    digitalWrite(DIR_1, LOW);
    digitalWrite(DIR_2, LOW);
    pwm = 0;
  }
  analogWrite(PWM_PIN, pwm);
}

// ============================================================
//  INNER PID — angle error → PWM output
// ============================================================
int computeInnerPID(float target, float measured) {
  float error = target - measured;

  if (abs(measured) < MAX_ANGLE_CMD + 5.0f && abs(error) > ANGLE_DEAD) {
    integral_in += error * DT_INNER;
    integral_in  = constrain(integral_in, -INNER_INTEG_LIM, INNER_INTEG_LIM);
  }

  float dMeas = (measured - prevAngle) / DT_INNER;
  prevAngle    = measured;

  float out = Kp_in * error
            + Ki_in * integral_in
            - Kd_in * dMeas;

  return (int)constrain(out, -MAX_PWM, MAX_PWM);
}

// ============================================================
//  OUTER PID — position error → target angle
// ============================================================
float computeOuterPID(float target, float measured) {
  float error = target - measured;

  if (abs(error) > POS_DEAD) {
    integral_out += error * DT_OUTER;
    integral_out  = constrain(integral_out, -OUTER_INTEG_LIM, OUTER_INTEG_LIM);
  }

  float dMeas   = (measured - prevPos) / DT_OUTER;
  prevPos        = measured;

  float angleCmd = Kp_out * error
                 + Ki_out * integral_out
                 - Kd_out * dMeas;

  // Clamp angle command to safe range
  return constrain(angleCmd, -MAX_ANGLE_CMD, MAX_ANGLE_CMD);
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(ENC_A,   INPUT_PULLUP);
  pinMode(ENC_B,   INPUT_PULLUP);
  pinMode(DIR_1,   OUTPUT);
  pinMode(DIR_2,   OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(POT_PIN, INPUT);

  uint8_t a = digitalReadFast(ENC_A);
  uint8_t b = digitalReadFast(ENC_B);
  prevState  = (a << 1) | b;

  attachInterrupt(digitalPinToInterrupt(ENC_A), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), updateEncoder, CHANGE);

  lastInnerTime = micros();
  lastOuterTime = micros();
  lastPrintTime = millis();

  printHelp();
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  uint32_t now_us = micros();

  // ── OUTER LOOP (50 Hz) ───────────────────────────────────
  if (now_us - lastOuterTime >= OUTER_US) {
    lastOuterTime = now_us;

    currentPos = readBallPosition();

    if (outerEnabled) {
      // Outer PID: position → angle command
      targetAngle = computeOuterPID(targetPos_mm, currentPos);
    }
    // If outerEnabled=false, targetAngle is set directly via serial
  }

  // ── INNER LOOP (200 Hz) ──────────────────────────────────
  if (now_us - lastInnerTime >= INNER_US) {
    lastInnerTime = now_us;

    noInterrupts();
    long cnt = encoderCount;
    interrupts();
    currentAngle = cnt * DEG_PER_COUNT;

    // Safety: if beam exceeds physical limits, stop
    if (abs(currentAngle) > MAX_ANGLE_CMD + 8.0f) {
      driveMotor(0);
    } else {
      int pwmOut = computeInnerPID(targetAngle, currentAngle);
      driveMotor(pwmOut);
    }
  }

  // ── SERIAL INPUT ─────────────────────────────────────────
  handleSerial();

  // ── DEBUG PRINT (100 ms) ─────────────────────────────────
  if (!plotMode && millis() - lastPrintTime >= 100) {
    lastPrintTime = millis();
    Serial.print(outerEnabled ? "[FULL] " : "[INNER] ");
    Serial.print("Pos:");    Serial.print(currentPos, 1);
    Serial.print("mm\tAngle:"); Serial.print(currentAngle, 2);
    Serial.print("deg\tTgtA:"); Serial.print(targetAngle, 2);
    Serial.print("\tIntA:");  Serial.print(integral_in,  2);
    Serial.print("\tIntP:");  Serial.print(integral_out, 2);
    Serial.print("deg\tKp,KP:"); Serial.print(Kp_in, 2); Serial.print(","); Serial.print(Kp_out, 2);
    Serial.print("\tKd,KD:");  Serial.print(Kd_in,  2); Serial.print(","); Serial.print(Kd_out, 2);
    Serial.print("\tKi,KI:");  Serial.print(Ki_in, 2); Serial.print(","); Serial.print(Ki_out, 2);
    Serial.println();
  }

  // ── PLOT MODE (50 ms) — CSV for Serial Plotter ───────────
  if (plotMode && millis() - lastPlotTime >= 50) {
    lastPlotTime = millis();
    // Format: targetPos, currentPos, targetAngle*5, currentAngle*5
    Serial.print(targetPos_mm);    Serial.print(",");
    Serial.print(currentPos);      Serial.print(",");
    Serial.print(targetAngle * 5); Serial.print(",");   // scaled for visibility
    Serial.println(currentAngle * 5);
  }
}

// ============================================================
//  SERIAL COMMAND HANDLER
// ============================================================
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        parseCommand(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += c;
    }
  }
}

void parseCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char first = cmd.charAt(0);

  // ── OUTER LOOP ENABLE ────────────────────────────────────
  if (cmd == "o0") {
    outerEnabled = false;
    integral_out = 0;
    targetAngle  = 0;
    Serial.println("Outer loop DISABLED — control angle directly");

  } else if (cmd == "o1") {
    outerEnabled  = true;
    integral_out  = 0;
    prevPos       = currentPos;
    targetPos_mm  = currentPos;   // hold current position on enable
    Serial.println("Outer loop ENABLED — control ball position");

  // ── BALL POSITION SETPOINT ───────────────────────────────
  } else if (first == 'x') {
    float pos = cmd.substring(1).toFloat();
    if (abs(pos) <= BEAM_HALF) {
      targetPos_mm = pos;
      integral_out = 0;
      if (!outerEnabled) {
        Serial.println("Note: outer loop off. Type 'o1' to enable.");
      }
      Serial.print("Target position → "); Serial.print(pos, 1); Serial.println(" mm");
    } else {
      Serial.print("Out of range. Max ±"); Serial.print(BEAM_HALF,0); Serial.println(" mm");
    }

  // ── INNER GAINS (lowercase) ──────────────────────────────
  } else if (first == 'p') {
    Kp_in = cmd.substring(1).toFloat(); printGains();

  } else if (first == 'i') {
    Ki_in = cmd.substring(1).toFloat(); integral_in = 0; printGains();

  } else if (first == 'd') {
    Kd_in = cmd.substring(1).toFloat(); printGains();

  // ── OUTER GAINS (uppercase) ──────────────────────────────
  } else if (first == 'P') {
    Kp_out = cmd.substring(1).toFloat(); printGains();

  } else if (first == 'I') {
    Ki_out = cmd.substring(1).toFloat(); integral_out = 0; printGains();

  } else if (first == 'D') {
    Kd_out = cmd.substring(1).toFloat(); printGains();

  // ── DEADBAND ─────────────────────────────────────────────
  } else if (cmd.length() >= 3 && cmd.substring(0,2) == "cw") {
    DEADBAND_CW = constrain(cmd.substring(2).toInt(), 0, 200);
    printGains();

  } else if (cmd.length() >= 3 && cmd.substring(0,2) == "cc") {
    DEADBAND_CCW = constrain(cmd.substring(2).toInt(), 0, 200);
    printGains();

  // ── GRAVITY FEEDFORWARD ──────────────────────────────────
  } else if (first == 'f') {
    GRAVITY_FF = cmd.substring(1).toFloat();
    Serial.print("Gravity FF → "); Serial.println(GRAVITY_FF);

  // ── ANGLE SETPOINT (inner only, outer disabled) ──────────
  } else if (first == 'a') {
    float ang = cmd.substring(1).toFloat();
    if (!outerEnabled && abs(ang) <= MAX_ANGLE_CMD) {
      targetAngle  = ang;
      integral_in  = 0;
      Serial.print("Target angle → "); Serial.print(ang,1); Serial.println(" deg");
    } else if (outerEnabled) {
      Serial.println("Outer loop on — use 'x' for position, or 'o0' first");
    }

  // ── ZERO ENCODER ─────────────────────────────────────────
  } else if (cmd == "z") {
    noInterrupts(); encoderCount = 0; interrupts();
    integral_in  = 0;
    integral_out = 0;
    prevAngle    = 0;
    targetAngle  = 0;
    Serial.println("Encoder zeroed.");

  // ── STOP ─────────────────────────────────────────────────
  } else if (cmd == "s") {
    targetAngle  = 0;
    targetPos_mm = 0;
    integral_in  = 0;
    integral_out = 0;
    digitalWrite(DIR_1, LOW); digitalWrite(DIR_2, LOW);
    analogWrite(PWM_PIN, 0);
    Serial.println("STOPPED.");

  // ── PLOT MODE TOGGLE ─────────────────────────────────────
  } else if (cmd == "v") {
    plotMode = !plotMode;
    if (plotMode) Serial.println("Plot mode ON — targetPos,currentPos,targetAngle*5,currentAngle*5");
    else          Serial.println("Plot mode OFF");

  // ── HELP ─────────────────────────────────────────────────
  } else if (cmd == "?") {
    printHelp();

  } else {
    Serial.print("Unknown: "); Serial.println(cmd);
  }
}

void printHelp() {
  Serial.println("======= Ball-Beam Cascaded PID =======");
  Serial.println("INNER LOOP (angle):  p Ki d  e.g. p12 d20");
  Serial.println("OUTER LOOP (pos):    P I D    e.g. P0.15 D0.5");
  Serial.println("Deadband:  cw<v> cc<v>        e.g. cw80 cc80");
  Serial.println("Gravity FF: f<v>               e.g. f10");
  Serial.println("Setpoints:  a<deg>  x<mm>      e.g. a10  x40");
  Serial.println("Outer on/off: o1 / o0");
  Serial.println("Other: z=zero  s=stop  v=plotmode  ?=help");
  Serial.println("--------------------------------------");
  Serial.println("TUNING STEPS:");
  Serial.println("  1. o0 → tune angle loop with 'a10' 'a-10'");
  Serial.println("  2. o1 → x0 first, then x40 x-40");
  Serial.println("  3. Increase P until oscillates, back off 60%");
  Serial.println("  4. Add D to damp, then small I for SSE");
  Serial.println("======================================");
  printGains();
}

void printGains() {
  Serial.print("Inner: Kp="); Serial.print(Kp_in);
  Serial.print(" Ki="); Serial.print(Ki_in);
  Serial.print(" Kd="); Serial.print(Kd_in);
  Serial.print(" | DB CW="); Serial.print(DEADBAND_CW);
  Serial.print(" CCW="); Serial.println(DEADBAND_CCW);
  Serial.print("Outer: Kp="); Serial.print(Kp_out);
  Serial.print(" Ki="); Serial.print(Ki_out);
  Serial.print(" Kd="); Serial.print(Kd_out);
  Serial.print(" | MaxAngle="); Serial.print(MAX_ANGLE_CMD);
  Serial.println(" deg");
}
