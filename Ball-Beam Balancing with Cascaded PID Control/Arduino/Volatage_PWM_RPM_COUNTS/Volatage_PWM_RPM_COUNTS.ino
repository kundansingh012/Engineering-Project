volatile long encoderCount = 0;
volatile uint8_t prevState = 0;

unsigned long lastTime = 0;
long lastCount = 0;

const int encA = 2;
const int encB = 3;

const int pwmPin = 5;
const int dir1 = 6;
const int dir2 = 7;

const float countsPerRev_output = 537.6;   // 7 PPR × 4 × 19.2
const float gearRatio = 19.2;

// PID Variables for Angle Control
float targetAngle = 0;
float currentAngle = 0;
float Kp = 5.0, Ki = 0.0, Kd = 0.0; // Initial tuning parameters
float error, lastError, integral, derivative;
int pwmOutput = 0;

// Quadrature lookup table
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

void setup() {
  Serial.begin(115200);

  pinMode(encA, INPUT_PULLUP);
  pinMode(encB, INPUT_PULLUP);

  pinMode(dir1, OUTPUT);
  pinMode(dir2, OUTPUT);
  pinMode(pwmPin, OUTPUT);

  // Read initial encoder state
  uint8_t a = digitalReadFast(encA);
  uint8_t b = digitalReadFast(encB);
  prevState = (a << 1) | b;

  attachInterrupt(digitalPinToInterrupt(encA), updateEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encB), updateEncoder, CHANGE);

  Serial.println("Angle Control Initialized.");
  Serial.println("Enter Target Angle (e.g., 90 or -180):");
}

void loop() {
  // 1. Handle Serial Input for Target Angle
  if (Serial.available() > 0) {
    targetAngle = Serial.parseFloat();
    
    // Clear the rest of the serial buffer
    while (Serial.available() > 0) {
      Serial.read();
    }
    Serial.print("Target Angle set to: ");
    Serial.println(targetAngle);
    integral = 0; // Reset integral when target changes
  }

  // 2. Calculate Current Angle
  noInterrupts();
  long currentCount = encoderCount;
  interrupts();
  
  currentAngle = (float(currentCount) / countsPerRev_output) * 360.0;

  // 3. PID Control Logic
  error = targetAngle - currentAngle;
  integral += error;
  derivative = error - lastError;
  
  // Constrain integral to prevent windup
  integral = constrain(integral, -1000, 1000);

  pwmOutput = (Kp * error) + (Ki * integral) + (Kd * derivative);
  
  // 4. Update Motor
  controlMotor(pwmOutput);
  
  lastError = error;

  // 5. Periodic Debug Output
  unsigned long currentTime = millis();
  if (currentTime - lastTime >= 500) {
    Serial.print("Target: "); Serial.print(targetAngle);
    Serial.print(" | Current: "); Serial.print(currentAngle);
    Serial.print(" | PWM: "); Serial.println(pwmOutput);
    lastTime = currentTime;
  }
  
  delay(10); // Control loop delay (approx 100Hz)
}