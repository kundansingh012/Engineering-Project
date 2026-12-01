volatile long encoderCount = 0;
volatile uint8_t prevState = 0;

const int encA = 2;
const int encB = 3;
const int pwmPin = 5;
const int dir1 = 6;
const int dir2 = 7;

const float countsPerRev_output = 537.6;

const int8_t qTable[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};

void updateEncoder() {
  uint8_t a = digitalReadFast(encA);
  uint8_t b = digitalReadFast(encB);
  uint8_t currState = (a << 1) | b;
  uint8_t index = (prevState << 2) | currState;
  encoderCount += qTable[index];
  prevState = currState;
}

void controlMotor(int pwmValue) {
  int speed = constrain(abs(pwmValue), 0, 255);
  if (pwmValue > 0) {
    digitalWrite(dir1, HIGH);
    digitalWrite(dir2, LOW);
  } else if (pwmValue < 0) {
    digitalWrite(dir1, LOW);
    digitalWrite(dir2, HIGH);
  } else {
    digitalWrite(dir1, LOW);
    digitalWrite(dir2, LOW);
  }
  analogWrite(pwmPin, speed);
}

// ── Test Parameters (set via Serial before running) ───────────────────
int PWM_MAG = 53;               // default PWM magnitude ≈ 3V
// Phase durations
const unsigned long SETTLE_TIME   = 500;   // 0.5s motor off at start
const unsigned long CW_DURATION   = 1250;  // 1.25s CW
const unsigned long CCW_DURATION  = 1250;  // 1.25s CCW
const unsigned long TOTAL_DURATION = SETTLE_TIME + CW_DURATION + CCW_DURATION;
// ─────────────────────────────────────────────────────────────────────

bool testRunning        = false;
unsigned long testStartTime  = 0;
unsigned long lastLogTime    = 0;
long   lastEncoderCount = 0;
unsigned long lastRPMTime    = 0;

void printStatus() {
  Serial.println("──────────────────────────────");
  Serial.print  ("PWM magnitude : "); Serial.println(PWM_MAG);
  Serial.print  ("CW  voltage   : "); 
  Serial.print  ( (float)PWM_MAG/255.0 * 14.4, 2); Serial.println(" V");
  Serial.print  ("CCW voltage   : -"); 
  Serial.print  ( (float)PWM_MAG/255.0 * 14.4, 2); Serial.println(" V");
  Serial.println("──────────────────────────────");
  Serial.println("Commands:");
  Serial.println("  p<value>  Set PWM (0-255), e.g. p53");
  Serial.println("  g         Start test");
  Serial.println("  s         Emergency stop");
  Serial.println("  ?         Show this menu");
  Serial.println("──────────────────────────────");
}

void setup() {
  Serial.begin(115200);

  pinMode(encA, INPUT_PULLUP);
  pinMode(encB, INPUT_PULLUP);
  pinMode(dir1, OUTPUT);
  pinMode(dir2, OUTPUT);
  pinMode(pwmPin, OUTPUT);

  uint8_t a = digitalReadFast(encA);
  uint8_t b = digitalReadFast(encB);
  prevState = (a << 1) | b;

  attachInterrupt(digitalPinToInterrupt(encA), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB), updateEncoder, CHANGE);

  Serial.println("Motor CW/CCW Test Ready.");
  Serial.println("CSV format: time_ms,rpm,omega_rad_s,pwm_applied");
  printStatus();
}

void loop() {
  // ── Serial command handler ──────────────────────────────────────────
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "g" && !testRunning) {
      // Reset everything
      noInterrupts();
      encoderCount = 0;
      interrupts();
      lastEncoderCount = 0;
      lastRPMTime      = millis();
      testStartTime    = millis();
      lastLogTime      = millis();
      testRunning      = true;
      Serial.println("TEST STARTED");
      Serial.println("time_ms,rpm,omega_rad_s,pwm_applied");

    } else if (cmd == "s") {
      controlMotor(0);
      testRunning = false;
      Serial.println("EMERGENCY STOP");

    } else if (cmd.startsWith("p") || cmd.startsWith("P")) {
      int val = cmd.substring(1).toInt();
      if (val >= 0 && val <= 255) {
        PWM_MAG = val;
        Serial.print("PWM set to: "); Serial.print(PWM_MAG);
        Serial.print(" = "); 
        Serial.print((float)PWM_MAG/255.0*14.4, 2);
        Serial.println(" V");
      } else {
        Serial.println("Invalid — PWM must be 0 to 255");
      }

    } else if (cmd == "?") {
      printStatus();
    }
  }

  // ── Test execution ──────────────────────────────────────────────────
  if (testRunning) {
    unsigned long elapsed = millis() - testStartTime;
    int pwm_now = 0;

    // Phase 0: Settle — motor off (confirm shaft at rest)
    if (elapsed < SETTLE_TIME) {
      pwm_now = 0;

    // Phase 1: CW
    } else if (elapsed < SETTLE_TIME + CW_DURATION) {
      pwm_now = PWM_MAG;

    // Phase 2: CCW
    } else if (elapsed < TOTAL_DURATION) {
      pwm_now = -PWM_MAG;

    // End
    } else {
      controlMotor(0);
      testRunning = false;
      Serial.println("TEST COMPLETE — paste data above into motor_data.csv");
      return;
    }

    controlMotor(pwm_now);

    // Log at 100Hz
    if (millis() - lastLogTime >= 10) {
      noInterrupts();
      long currentCount = encoderCount;
      interrupts();

      // RPM calculation over last 10ms
      long   deltaCounts = currentCount - lastEncoderCount;
      unsigned long deltaTime   = millis() - lastRPMTime;    // ms

      float omega_rad_s = ((float)deltaCounts / countsPerRev_output)
                          * 2.0 * PI
                          / (deltaTime / 1000.0);            // rad/s

      float rpm = omega_rad_s * (60.0 / (2.0 * PI));

      // Log: time, rpm, omega, pwm
      Serial.print(elapsed);         Serial.print(",");
      Serial.print(rpm, 2);          Serial.print(",");
      Serial.print(omega_rad_s, 4);  Serial.print(",");
      Serial.println(pwm_now);

      lastEncoderCount = currentCount;
      lastRPMTime      = millis();
      lastLogTime      = millis();
    }
  }
}