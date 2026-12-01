volatile long encoderCount = 0;
volatile uint8_t prevState = 0;

// ===== EDIT THESE =====
const int encA = 2;
const int encB = 3;
const int dir1 = 6;
const int dir2 = 7;
const int pwmPin = 5;

const float countsPerRev_output = 537.6;
const int stepPWM = 170;   // change if needed
// ======================

unsigned long startTime;
unsigned long lastSampleTime = 0;
long lastCount = 0;
bool stepApplied = false;

const int8_t qTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void updateEncoder() {
  uint8_t a = digitalReadFast(encA);
  uint8_t b = digitalReadFast(encB);
  uint8_t currState = (a << 1) | b;

  uint8_t index = (prevState << 2) | currState;
  encoderCount += qTable[index];
  prevState = currState;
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

  digitalWrite(dir1, HIGH);
  digitalWrite(dir2, LOW);
  analogWrite(pwmPin, 0);

  startTime = millis();
  lastSampleTime = millis();

  Serial.println("time_s,omega_rad_s");
}

void loop() {
  unsigned long now = millis();

  // Apply step after 2 seconds
  if (!stepApplied && now - startTime >= 2000) {
    analogWrite(pwmPin, stepPWM);
    stepApplied = true;
    lastSampleTime = now;
    noInterrupts();
    lastCount = encoderCount;
    interrupts();
  }

  // Sample every 50 ms
  if (stepApplied && now - lastSampleTime >= 10) {
    noInterrupts();
    long currentCount = encoderCount;
    interrupts();

    long deltaCount = currentCount - lastCount;
    float dt = (now - lastSampleTime) / 1000.0;

    float revPerSec = deltaCount / countsPerRev_output / dt;
    float omega = revPerSec * 2.0 * 3.14159265359;

    float t = (now - startTime - 2000) / 1000.0;  // time after step

    //Serial.print(t, 4);
    //Serial.print(",");
    Serial.println(omega, 1);

    lastCount = currentCount;
    lastSampleTime = now;
  }
}