// Final demo: lane following + STOP / FOLLOW_ME signs - Arduino
// The Jetson (rover_jetson.py) does all the vision and decision making and
// sends the four wheel-speed references in rpm:
//
//   Jetson  -> Arduino :  FL,FR,BL,BR      target wheel speeds (rpm)
//   Arduino -> Jetson  :  FL,FR,BL,BR      measured wheel speeds (rpm), every 100 ms
//
// The Arduino's job is the low-level closed-loop wheel-speed control, using
// the encoder-feedback PID MotorSpeed() from Lab 3 Task C3, and reporting
// the measured wheel speeds for odometry (Lab 8 Part B).
//
// Safety: if no message arrives for COMMAND_TIMEOUT (Jetson program stopped,
// cable pulled) the wheel targets are set to zero.

const int PWMA = 6, PWMA1 = 5;    // Motor A -> Back Left
const int PWMB = 8, PWMB1 = 7;    // Motor B -> Front Left
const int PWMC = 12, PWMC1 = 11;  // Motor C -> Front Right
const int PWMD = 46, PWMD1 = 44;  // Motor D -> Back Right

void setMotor(int command, int forwardPin, int reversePin) {
  command = constrain(command, -255, 255);
  if (command > 0) {
    analogWrite(forwardPin, command);
    digitalWrite(reversePin, LOW);
  } else if (command < 0) {
    analogWrite(reversePin, -command);
    digitalWrite(forwardPin, LOW);
  } else {
    digitalWrite(forwardPin, LOW);
    digitalWrite(reversePin, LOW);
  }
}

void MotorControl(int FL, int FR, int BL, int BR) {
  setMotor(BL, PWMA1, PWMA);
  setMotor(FL, PWMB, PWMB1);
  setMotor(FR, PWMC, PWMC1);
  setMotor(BR, PWMD, PWMD1);
}

struct WheelState {
  const char* name;
  uint8_t encPin;
  float Kp, Ki, Kd;
  float targetRPM;
  float integral;
  float previousError;
  unsigned long previousTicks;
};

const float TICKS_PER_REV = 15470;
const unsigned long CONTROL_PERIOD = 100;

// Home robot gains (step_response.py, 2026-10-19): 38 rpm in ~1 s, ~6 % overshoot.
// The uni sketch's Kp 1.5, Ki 0.5 was still 6 % short after 8 s.
WheelState w[4] = {
  { "FL", 3, 1.0, 4.0, 0.00, 0, 0, 0, 0 },
  { "FR", 18, 1.0, 4.0, 0.00, 0, 0, 0, 0 },
  { "BL", 2, 1.0, 4.0, 0.00, 0, 0, 0, 0 },
  { "BR", 19, 1.0, 4.0, 0.00, 0, 0, 0, 0 }
};

// (2026-11-06) The GMR encoders give 15470 ticks per wheel revolution: at 115 rpm that is
// ~30 000 interrupts/s per wheel, ~120 000/s for four. The old handlers (attachInterrupt
// dispatch + millis() in every pulse, ~5 us each) used most of the Mega's time above ~100 rpm:
// in the load test the wheels spun but the reported speeds froze and the PID could not hold
// 115 rpm. Now each encoder has its own bare interrupt handler (ISR on INT2..INT5, just a
// counter increment, ~1-2 us), and a wheel is "stopped" when no tick came in a whole period.
volatile unsigned long ticks[4] = { 0, 0, 0, 0 };

ISR(INT5_vect) { ticks[0]++; }   // FL, pin 3
ISR(INT3_vect) { ticks[1]++; }   // FR, pin 18
ISR(INT4_vect) { ticks[2]++; }   // BL, pin 2
ISR(INT2_vect) { ticks[3]++; }   // BR, pin 19

unsigned long lastControlTime = 0;

// Measured wheel speeds (rpm), signed using the commanded direction because
// the single-channel encoders only give the magnitude.
float measuredSpeed[4] = { 0, 0, 0, 0 };

unsigned long previousTime = 0;

void MotorSpeed(float FL, float FR, float BL, float BR) {
  w[0].targetRPM = FL;
  w[1].targetRPM = FR;
  w[2].targetRPM = BL;
  w[3].targetRPM = BR;

  int pwmOut[4];
  unsigned long nowMs = millis();
  float periodMs = (lastControlTime == 0) ? CONTROL_PERIOD : (float)(nowMs - lastControlTime);
  if (periodMs < 1) periodMs = 1;
  lastControlTime = nowMs;

  for (int i = 0; i < 4; i++) {
    // now is read with the ticks, so a pulse can't arrive in between and make
    // lastPulse > now (now - lastPulse would wrap and report 0 rpm). With
    // 15470 ticks/rev that happened several times per second.
    noInterrupts();
    unsigned long currentTicks = ticks[i];
    interrupts();

    unsigned long deltaTicks = currentTicks - w[i].previousTicks;
    float dt = periodMs / 1000.0;

    // measuredRPM is always a magnitude - the encoder can't tell direction.
    // Over the real time since the last control step (the loop can run late).
    float measuredRPM = (deltaTicks * 60000.0) / (TICKS_PER_REV * periodMs);

    float targetMagnitude = fabs(w[i].targetRPM);
    float error = targetMagnitude - measuredRPM;

    w[i].integral += error * dt;
    w[i].integral = constrain(w[i].integral, -400.0, 400.0);
    float derivative = (error - w[i].previousError) / dt;

    float magnitudeOutput = w[i].Kp * error + w[i].Ki * w[i].integral + w[i].Kd * derivative;
    magnitudeOutput = constrain(magnitudeOutput, 0, 255);

    // direction comes purely from the sign of the target, not from the PID math
    int signedPWM = (w[i].targetRPM >= 0) ? (int)magnitudeOutput : -(int)magnitudeOutput;
    if (w[i].targetRPM == 0) { signedPWM = 0; w[i].integral = 0; }

    pwmOut[i] = signedPWM;
    w[i].previousError = error;
    w[i].previousTicks = currentTicks;

    // Speed reported to the Jetson for odometry (no tick in the period = stopped = 0)
    measuredSpeed[i] = (w[i].targetRPM < 0) ? -measuredRPM : measuredRPM;
  }

  MotorControl(pwmOut[0], pwmOut[1], pwmOut[2], pwmOut[3]);
}

// Updates the per-wheel RPM targets, resetting the integral term of any
// wheel that reverses direction (same as Lab 4 Task C2).
void setTargets(float FL, float FR, float BL, float BR) {
  float newTargets[4] = { FL, FR, BL, BR };
  for (int i = 0; i < 4; i++) {
    bool oldPositive = w[i].targetRPM > 0;
    bool oldNegative = w[i].targetRPM < 0;
    bool newPositive = newTargets[i] > 0;
    bool newNegative = newTargets[i] < 0;
    if ((oldPositive && newNegative) || (oldNegative && newPositive)) {
      w[i].integral = 0;
      w[i].previousError = 0;
    }
    w[i].targetRPM = newTargets[i];
  }
}

// Largest wheel speed accepted from the Jetson
const float MAX_RPM = 150;

// Stop the robot if the Jetson has been silent for this long
const unsigned long COMMAND_TIMEOUT = 500;

unsigned long lastCommandTime = 0;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  pinMode(PWMA, OUTPUT);
  pinMode(PWMA1, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(PWMB1, OUTPUT);
  pinMode(PWMC, OUTPUT);
  pinMode(PWMC1, OUTPUT);
  pinMode(PWMD, OUTPUT);
  pinMode(PWMD1, OUTPUT);

  for (int i = 0; i < 4; i++) pinMode(w[i].encPin, INPUT_PULLUP);
  // rising edge on INT2, INT3 (EICRA) and INT4, INT5 (EICRB), then enable them
  noInterrupts();
  EICRA |= (1 << ISC21) | (1 << ISC20) | (1 << ISC31) | (1 << ISC30);
  EICRB |= (1 << ISC41) | (1 << ISC40) | (1 << ISC51) | (1 << ISC50);
  EIFR = (1 << INTF2) | (1 << INTF3) | (1 << INTF4) | (1 << INTF5);
  EIMSK |= (1 << INT2) | (1 << INT3) | (1 << INT4) | (1 << INT5);
  interrupts();

  previousTime = millis();
  lastCommandTime = millis();
}

// Reads "FL,FR,BL,BR" (rpm) from the Jetson
void readSerialTargets() {
  if (Serial.available() > 0) {
    String message = Serial.readStringUntil('\n');
    message.trim();

    int comma1 = message.indexOf(',');
    int comma2 = message.indexOf(',', comma1 + 1);
    int comma3 = message.indexOf(',', comma2 + 1);

    if (comma1 > 0 && comma2 > comma1 && comma3 > comma2) {
      float FL = constrain(message.substring(0, comma1).toFloat(), -MAX_RPM, MAX_RPM);
      float FR = constrain(message.substring(comma1 + 1, comma2).toFloat(), -MAX_RPM, MAX_RPM);
      float BL = constrain(message.substring(comma2 + 1, comma3).toFloat(), -MAX_RPM, MAX_RPM);
      float BR = constrain(message.substring(comma3 + 1).toFloat(), -MAX_RPM, MAX_RPM);

      lastCommandTime = millis();
      setTargets(FL, FR, BL, BR);
    }
  }
}

// Sends the measured wheel speeds to the Jetson: FL,FR,BL,BR
void sendWheelSpeeds() {
  Serial.print(measuredSpeed[0]);
  Serial.print(",");
  Serial.print(measuredSpeed[1]);
  Serial.print(",");
  Serial.print(measuredSpeed[2]);
  Serial.print(",");
  Serial.println(measuredSpeed[3]);
}

void loop() {
  readSerialTargets();

  unsigned long currentTime = millis();

  // Jetson silent -> stop
  if (currentTime - lastCommandTime > COMMAND_TIMEOUT) {
    setTargets(0, 0, 0, 0);
  }

  if (currentTime - previousTime >= CONTROL_PERIOD) {
    previousTime = currentTime;
    MotorSpeed(w[0].targetRPM, w[1].targetRPM, w[2].targetRPM, w[3].targetRPM);
    sendWheelSpeeds();
  }
}
