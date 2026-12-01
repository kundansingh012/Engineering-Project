#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <EEPROM.h>

const unsigned long CONTROL_PERIOD = 100; // ms from your reference

// FLOOR-CORRECTED VARIANT: today's floor undershoots distance more than the mat did.
// Candidate value from the 2026-08-27 long-run (1.5m) calibration on the mat, which
// measured ~96.3% of actual distance at 15470 ticks/rev - implies ~14935-14960 ticks/rev
// would be closer to true scale. Starting at the midpoint; re-tune against today's own
// tape-measured long straight-line run before trusting this value for real data.
// The original rover_nrf_movement_control.ino is left untouched at 15470.0 for mat use.
const float TICKS_PER_REV = 14945.0;

const float WHEEL_DIAMETER_M = 0.075; // measured: 75mm
const float WHEEL_CIRCUMFERENCE_M = PI * WHEEL_DIAMETER_M;

enum WheelIdx { FL_I = 0, FR_I = 1, BL_I = 2, BR_I = 3, NUM_WHEELS = 4 }; //

struct WheelPID {
  const char* name;
  int pinA;
  int pinB;
  int enPin;
  float Kp;
  float Ki;
  float Kd;
  float targetRPM;
  float integral;
  float previousError;
  unsigned long previousTicks;
  float lastMeasuredRPM; // magnitude only - single-channel encoder can't sense direction
};

// Main target data matrix preserved from your reference blueprint
WheelPID wheels[NUM_WHEELS] = {
  { "FL", 22, 24, 6,  0.80, 1.50, 0.00, 0.0, 0.0, 0.0, 0, 0.0 },
  { "FR", 36, 34, 10, 0.80, 1.50, 0.00, 0.0, 0.0, 0.0, 0, 0.0 },
  { "BL", 26, 28, 5,  0.80, 1.50, 0.00, 0.0, 0.0, 0.0, 0, 0.0 },
  { "BR", 32, 30, 9,  0.80, 1.50, 0.00, 0.0, 0.0, 0.0, 0, 0.0 }
};

const uint8_t ENC_PIN[NUM_WHEELS] = { 19, 3, 18, 2 }; //
volatile unsigned long ticks[NUM_WHEELS] = { 0, 0, 0, 0 }; //

void isrFL() { ticks[FL_I]++; } //
void isrFR() { ticks[FR_I]++; } //
void isrBL() { ticks[BL_I]++; } //
void isrBR() { ticks[BR_I]++; } //

unsigned long previousTime = 0; //

// nRF Wireless Configuration Variables
RF24 radio(7, 8); // Adjust CE, CSN on your receiver as wired
const byte address[6] = "PID01";

// Command packet: a char plus a signed fixed-point parameter, replacing the old
// single-char-only protocol. param_x100 units depend on the command: for 'F', cm
// (always positive, forward distance); for 'T', hundredths of a degree (signed -
// sign selects turn direction). Commands that don't need a parameter (W/A/S/D/etc)
// just leave it 0. Kept as int16 fixed-point rather than float to stay consistent
// with WheelTelemetry's proven-reliable pattern, rather than risk a similar size/
// reliability issue on this payload too.
struct CommandPacket {
  char cmd;
  int16_t param_x100;
};
CommandPacket receivedPacket = { 'X', 0 };
char receivedCommand = 'X'; // kept in sync with receivedPacket.cmd - existing logic below uses this
char lastProcessedCommand = 'X'; // for edge-detecting 'F'/'T' triggers, see checkWirelessInput()
int16_t lastProcessedParam = 0;  // paired with lastProcessedCommand - see checkWirelessInput()
unsigned long lastRadioContact = 0;
const unsigned long SAFETY_TIMEOUT_MS = 400; // Watchdog cutoff limit

// TARGET OPERATING VELOCITY
const float CRUISE_RPM = 60.0; // Target RPM calculation speed base

// BNO055 IMU Configuration (on-board, custom COMMCONTROL connector)
const uint8_t BNO_RST_PIN = 47; // PL2
const uint8_t BNO_PS0_PIN = 44; // PL5 - protocol select; LOW = I2C mode
const uint8_t BNO_I2C_ADDRESS = 0x28; // ASSUMED default address (0x29 if COM3 strapped high) - verify on board
Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO_I2C_ADDRESS, &Wire);
float headingDeg = 0.0; // Latest fused Euler heading (0-360 deg), updated each control cycle
float headingOffsetDeg = 0.0; // Subtracted from the raw compass reading so 'Z' can re-zero heading
uint8_t calSys = 0, calGyro = 0, calAccel = 0, calMag = 0; // Latest calibration status (0-3 each), updated each control cycle

// BNO055 calibration persistence: the sensor forgets its calibration offsets on every
// power cycle. We store them in EEPROM keyed by the sensor's own chip ID (so we never
// load offsets belonging to a different physical sensor), and restore them at boot -
// this makes subsequent boots calibrate near-instantly instead of needing a fresh
// figure-8 + orientation dance every session.
const int EEPROM_SENSOR_ID_ADDR = 0;              // long
const int EEPROM_OFFSETS_ADDR = EEPROM_SENSOR_ID_ADDR + sizeof(long);
bool calibrationSavedThisSession = false;

// --- Odometry (pose estimate) ---
float poseX = 0.0; // meters, world frame, origin = position at boot
float poseY = 0.0; // meters

// Pose telemetry piggybacked back to the transmitter on the auto-ACK of each received
// command packet - must match the struct layout in nrf_bridge_transmitter.ino exactly.
// Kept at its original, proven-reliable 16 bytes - do not add fields here. Extending
// this to 24 or 32 bytes (tried both, with wheel-RPM fields) broke ACK telemetry
// entirely (confirmed via revert test: 16 bytes = 60 packets/6s, 24/32 bytes = 0
// packets/6s, reproducibly, on this exact radio/library setup) - root cause not
// isolated, but empirically there's a real ceiling well below the nRF24's nominal
// 32-byte max. Wheel RPM data is sent as a SEPARATE alternating payload instead
// (see WheelTelemetry below) to stay safely within the proven-working size.
struct PoseTelemetry {
  float x;
  float y;
  float heading;
  uint8_t calSys;
  uint8_t calGyro;
  uint8_t calAccel;
  uint8_t calMag;
};

// Raw measured wheel RPM for PC-side wheel-only odometry (comparison/verification
// track only - the PoseTelemetry above remains the IMU-fused pose used for actual
// control, unchanged). Sent as a SEPARATE ACK payload, alternating with
// PoseTelemetry each cycle (see sendWheelTelemetryNext in updateOdometry()) rather
// than combined into one larger struct, since combining broke telemetry (see note
// above). Packed as RPM*100 in int16 (0.01 RPM precision, plenty for this use).
struct WheelTelemetry {
  int16_t rpmFL_x100;
  int16_t rpmFR_x100;
  int16_t rpmBL_x100;
  int16_t rpmBR_x100;
};
bool sendWheelTelemetryNext = false;

void setup() {
  Serial.begin(115200);
  Serial.println("Boot: Serial up, starting setup...");

  // Initialize motor direction and output driver configurations
  for (int i = 0; i < NUM_WHEELS; i++) {
    pinMode(wheels[i].pinA, OUTPUT);
    pinMode(wheels[i].pinB, OUTPUT);
    pinMode(wheels[i].enPin, OUTPUT);
    pinMode(ENC_PIN[i], INPUT_PULLUP);
  }

  attachInterrupt(digitalPinToInterrupt(ENC_PIN[FL_I]), isrFL, RISING); //
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[FR_I]), isrFR, RISING); //
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[BL_I]), isrBL, RISING); //
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[BR_I]), isrBR, RISING); //

  // Wireless Receiver Hardware Activation
  if (!radio.begin()) {
    Serial.println("Hardware Alert: Receiver nRF Module Not Responding!");
    while (1);
  }
  radio.setChannel(76);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_HIGH);
  radio.enableDynamicPayloads();    // Required for ACK payloads
  radio.enableAckPayload();         // Lets us piggyback pose telemetry on the auto-ACK
  radio.openReadingPipe(1, address);
  radio.startListening();
  Serial.println("Boot: radio OK, starting IMU init...");

  initBNO055();

  stopAllMotors(); //
  previousTime = millis(); //
  Serial.println("Receiver Closed-Loop System Initialized.");
}

void initBNO055() {
  pinMode(BNO_PS0_PIN, OUTPUT);
  digitalWrite(BNO_PS0_PIN, LOW); // Lock protocol select to I2C before power-up/reset

  pinMode(BNO_RST_PIN, OUTPUT);
  digitalWrite(BNO_RST_PIN, LOW);
  delay(10);
  digitalWrite(BNO_RST_PIN, HIGH);
  delay(650); // BNO055 needs ~650ms post-reset boot time before it will ACK on I2C

  Serial.println("Boot: calling bno.begin()...");
  if (!bno.begin()) {
    Serial.println("Hardware Alert: BNO055 IMU not detected!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  Serial.println("BNO055 IMU Initialized.");

  loadBNOCalibration();
}

void loadBNOCalibration() {
  long storedID;
  EEPROM.get(EEPROM_SENSOR_ID_ADDR, storedID);

  sensor_t sensor;
  bno.getSensor(&sensor);

  if (storedID == (long)sensor.sensor_id) {
    adafruit_bno055_offsets_t offsets;
    EEPROM.get(EEPROM_OFFSETS_ADDR, offsets);
    bno.setSensorOffsets(offsets);
    Serial.println("BNO055: restored calibration offsets from EEPROM.");
  } else {
    Serial.println("BNO055: no stored calibration for this sensor - fresh calibration needed.");
  }
}

// Called every control cycle from updateHeading(). Saves offsets to EEPROM the first
// time full calibration is reached each session - fully non-blocking, self-healing,
// and only writes once (EEPROM write endurance is finite, ~100k cycles per cell).
void saveBNOCalibrationIfNeeded(uint8_t sys, uint8_t gyro, uint8_t accel, uint8_t mag) {
  if (calibrationSavedThisSession) return;
  if (sys < 3 || gyro < 3 || accel < 3 || mag < 3) return;

  sensor_t sensor;
  bno.getSensor(&sensor);
  adafruit_bno055_offsets_t offsets;
  bno.getSensorOffsets(offsets);

  EEPROM.put(EEPROM_SENSOR_ID_ADDR, (long)sensor.sensor_id);
  EEPROM.put(EEPROM_OFFSETS_ADDR, offsets);
  calibrationSavedThisSession = true;
  Serial.println("BNO055: fully calibrated - offsets saved to EEPROM.");
}

// Detects a mid-session BNO055 chip reset (e.g. from a loose RST_IMU connection
// jostled by driving vibration or handling) that doesn't reboot the Arduino itself -
// loadBNOCalibration() only runs once from setup(), so without this, a sensor-only
// reset would silently fly under the radar and never get its saved offsets back
// until the whole board is power-cycled. Detects calibration unexpectedly dropping
// to all-zero after having been non-zero, and re-pushes the saved EEPROM offsets.
bool everCalibratedThisSession = false;
unsigned long lastAutoRecoverAttempt = 0;
const unsigned long AUTO_RECOVER_RETRY_MS = 2000;

void autoRecoverCalibrationIfNeeded(uint8_t sys, uint8_t gyro, uint8_t accel, uint8_t mag) {
  if (sys > 0 || gyro > 0 || accel > 0 || mag > 0) {
    everCalibratedThisSession = true;
    return;
  }
  bool allZero = (sys == 0 && gyro == 0 && accel == 0 && mag == 0);
  if (everCalibratedThisSession && allZero && millis() - lastAutoRecoverAttempt > AUTO_RECOVER_RETRY_MS) {
    lastAutoRecoverAttempt = millis();
    Serial.println("BNO055: calibration unexpectedly dropped to zero - re-applying saved offsets from EEPROM...");
    loadBNOCalibration();
  }
}

unsigned long lastHeadingPrint = 0;
const unsigned long HEADING_PRINT_PERIOD = 250; // ms, throttled so it doesn't flood Serial

void updateHeading() {
  sensors_event_t event;
  bno.getEvent(&event);
  headingDeg = event.orientation.x - headingOffsetDeg;
  if (headingDeg < 0) headingDeg += 360;
  if (headingDeg >= 360) headingDeg -= 360;

  bno.getCalibration(&calSys, &calGyro, &calAccel, &calMag);
  saveBNOCalibrationIfNeeded(calSys, calGyro, calAccel, calMag);
  autoRecoverCalibrationIfNeeded(calSys, calGyro, calAccel, calMag);

  if (millis() - lastHeadingPrint >= HEADING_PRINT_PERIOD) {
    lastHeadingPrint = millis();
    Serial.print("Heading: ");
    Serial.print(headingDeg, 2);
    Serial.print(" deg | Calib(sys/gyro/accel/mag): ");
    Serial.print(calSys); Serial.print("/");
    Serial.print(calGyro); Serial.print("/");
    Serial.print(calAccel); Serial.print("/");
    Serial.println(calMag);
  }
}

// Mecanum inverse kinematics: turns the 4 wheels' measured speeds into robot-frame
// Vx (forward) / Vy (left), matching the sign convention already used in checkWirelessInput()
// (verified against the 'A'/'D'/'L'/'R' command tables: vy>0 = left, matches Strafe Left).
// Wheel direction isn't measured (single-channel encoders can't sense it) - it's inferred
// from the commanded targetRPM sign, which is a reasonable assumption while PID is tracking.
void updateOdometry() {
  float v[NUM_WHEELS]; // signed wheel-rim linear velocity, m/s
  for (int i = 0; i < NUM_WHEELS; i++) {
    float sign = (wheels[i].targetRPM > 0) ? 1.0 : (wheels[i].targetRPM < 0) ? -1.0 : 0.0;
    v[i] = sign * (wheels[i].lastMeasuredRPM / 60.0) * WHEEL_CIRCUMFERENCE_M;
  }

  float vx = (v[FL_I] + v[FR_I] + v[BL_I] + v[BR_I]) / 4.0;
  float vy = ((v[FR_I] + v[BL_I]) - (v[FL_I] + v[BR_I])) / 4.0;

  // BNO055 heading is compass-convention (clockwise-positive, confirmed empirically);
  // standard 2D rotation math expects counter-clockwise-positive, so negate here or the
  // resulting trajectory comes out mirrored left/right.
  float thetaRad = -radians(headingDeg);

  float dt = CONTROL_PERIOD / 1000.0;
  poseX += (vx * cos(thetaRad) - vy * sin(thetaRad)) * dt;
  poseY += (vx * sin(thetaRad) + vy * cos(thetaRad)) * dt;

  static unsigned long lastPosePrint = 0;
  if (millis() - lastPosePrint >= HEADING_PRINT_PERIOD) {
    lastPosePrint = millis();
    Serial.print("Pose: x=");
    Serial.print(poseX, 3);
    Serial.print("m y=");
    Serial.print(poseY, 3);
    Serial.print("m theta=");
    Serial.print(headingDeg, 2);
    Serial.println("deg");
  }

  // Alternate between the two payload types each cycle - keeps each individual ACK
  // payload at its own proven-working size instead of combining into one larger
  // struct (which broke telemetry entirely, see the struct definitions above).
  if (sendWheelTelemetryNext) {
    // lastMeasuredRPM is magnitude-only (single-channel encoders can't sense
    // direction) - must apply the same commanded-direction sign used for v[]
    // above, or the PC-side wheel-only kinematics sees every wheel as always
    // spinning "forward", turning any rotation command (opposite-signed wheels
    // cancelling into near-zero real vx/vy) into a large spurious forward
    // velocity instead. Found via a ~5x too-large wheel-only trajectory.
    float signFL = (wheels[FL_I].targetRPM > 0) ? 1.0 : (wheels[FL_I].targetRPM < 0) ? -1.0 : 0.0;
    float signFR = (wheels[FR_I].targetRPM > 0) ? 1.0 : (wheels[FR_I].targetRPM < 0) ? -1.0 : 0.0;
    float signBL = (wheels[BL_I].targetRPM > 0) ? 1.0 : (wheels[BL_I].targetRPM < 0) ? -1.0 : 0.0;
    float signBR = (wheels[BR_I].targetRPM > 0) ? 1.0 : (wheels[BR_I].targetRPM < 0) ? -1.0 : 0.0;
    WheelTelemetry wheelTelemetry = {
      (int16_t)(signFL * wheels[FL_I].lastMeasuredRPM * 100.0),
      (int16_t)(signFR * wheels[FR_I].lastMeasuredRPM * 100.0),
      (int16_t)(signBL * wheels[BL_I].lastMeasuredRPM * 100.0),
      (int16_t)(signBR * wheels[BR_I].lastMeasuredRPM * 100.0)
    };
    radio.writeAckPayload(1, &wheelTelemetry, sizeof(wheelTelemetry));
  } else {
    PoseTelemetry telemetry = { poseX, poseY, headingDeg, calSys, calGyro, calAccel, calMag };
    radio.writeAckPayload(1, &telemetry, sizeof(telemetry));
  }
  sendWheelTelemetryNext = !sendWheelTelemetryNext;
}

// Closed-loop 90-degree turn: unlike the open-loop 'L'/'R' spin commands, this uses
// the IMU heading itself as feedback and stops when the robot has actually rotated
// ~90 degrees, rather than guessing a duration. We don't know in advance which
// physical direction the 'R' wheel pattern rotates the robot relative to increasing/
// decreasing heading (never explicitly verified), so instead of committing to a
// signed target heading, we just track |rotation from start| and stop when it
// crosses 90 degrees regardless of sign - self-correcting either way.
bool turningActive = false;
float turnStartHeading = 0.0;
unsigned long turnStartTime = 0;
// Signed now (was a fixed 90): positive/negative selects turn direction, magnitude
// is the target angle. Direction-to-wheel-pattern mapping (see checkWirelessInput)
// is an assumption - positive assumed to match the existing 'R' pattern - pending
// empirical verification per the parameterization test plan.
float turnTargetDeg = 90.0;
// Was 6000 - too short to ever genuinely complete a 180deg turn at this robot's
// observed turn rate (~12deg/s average with slowdown staging, needs ~15s) - found
// via the Step 3 homing experiment, where T(180) always hit this timeout instead
// of its own closed-loop stop condition, landing at an unpredictable heading.
const unsigned long TURN_TIMEOUT_MS = 20000; // safety cutoff if it never converges

// angleDifference()'s single shortest-difference-from-start approach can only ever
// represent a rotation magnitude in [0, 180) - it is mathematically unable to detect
// reaching or exceeding exactly 180 degrees (that case wraps back toward -180
// instead), so a T(180) command could NEVER satisfy its own stop condition and
// always fell through to the timeout above, landing at whatever heading the timeout
// happened to catch mid-spin. Fixed by accumulating rotation incrementally each
// cycle (small per-cycle steps stay safely within angleDifference's unambiguous
// range) instead of one bounded difference-from-start - this correctly supports
// targets of 180 degrees and beyond.
float turnAccumulatedRotation = 0.0;
float turnLastHeading = 0.0;

// Full-speed spinning overshoots badly (motor coast + possible IMU fusion lag during
// fast rotation) - measured ~22 degrees of real overshoot at full CRUISE_RPM. A single
// slowdown stage (25deg margin, 30% speed) got that down to ~5 degrees residual
// overshoot - still momentum-driven, just smaller. Two-stage deceleration narrows it
// further: a slower creep speed right near the target gives the control loop much
// less distance for momentum to carry it past 90 before the next check catches it.
const float TURN_SLOWDOWN_MARGIN_DEG = 30.0; // start slowing when this close to target
const float TURN_SLOW_RPM = CRUISE_RPM * 0.3;
const float TURN_CREEP_MARGIN_DEG = 8.0;     // final creep stage, very close to target
const float TURN_CREEP_RPM = CRUISE_RPM * 0.15;

float angleDifference(float a, float b) {
  // shortest signed difference a-b, wrapped to [-180, 180]
  return fmod(a - b + 540.0, 360.0) - 180.0;
}

// Straight-line accel/decel ramp: 'W'/'S'/etc used to jump straight to CRUISE_RPM
// and cut to 0 instantly on 'X', causing both launch wheelspin (a likely contributor
// to the measured mecanum lateral slip) and stop-momentum overshoot (~55mm of extra
// travel per stop, measured via repeated 1m stop-start tests) - same underlying
// coast/slip mechanism already fixed for the turn command, generalized here to a
// symmetric slew-rate limiter that ramps target RPM smoothly on both ends instead
// of stepping. checkWirelessInput() now sets desiredRPM (what the command wants);
// slewWheelTargets() moves the PID's actual targetRPM toward it by a fixed step
// each control cycle, called once per CONTROL_PERIOD from loop() - a basic traction-
// control/ABS-style ramp rather than a hard step function.
float desiredRPM[NUM_WHEELS] = { 0.0, 0.0, 0.0, 0.0 };
const float MAX_RPM_STEP_PER_CYCLE = 20.0; // CRUISE_RPM(60) ramps fully in ~3 cycles (~300ms)

// Closed-loop distance drive ('F'): mirrors the 'T' turn command's approach - the
// robot tracks its own progress (wheel ticks -> distance, via the same
// TICKS_PER_REV/WHEEL_CIRCUMFERENCE_M scale used everywhere else) and decelerates
// on-board as it nears the target, instead of relying on a PC script watching
// telemetry and sending 'X' over the wireless link. That external round-trip
// (script decision + wireless latency, on top of motor coast) was a suspected
// contributor to the measured stop-overshoot that the accel/decel ramp alone
// didn't fully explain - this removes it entirely, and doesn't depend on IMU
// heading/world-frame pose at all, avoiding any lateral-drift-related question.
bool drivingActive = false;
unsigned long driveStartTicks[NUM_WHEELS];
unsigned long driveStartTime = 0;
float driveTargetM = 1.0; // now settable via command parameter (was a fixed 1.0)
const unsigned long DRIVE_TIMEOUT_MS = 8000;
const float DRIVE_SLOWDOWN_MARGIN_M = 0.15; // start slowing within this much of target
const float DRIVE_SLOW_RPM = CRUISE_RPM * 0.3;
const float DRIVE_CREEP_MARGIN_M = 0.04;    // final creep stage, very close to target
const float DRIVE_CREEP_RPM = CRUISE_RPM * 0.15;

float averageTicksTraveled() {
  noInterrupts();
  unsigned long snapshot[NUM_WHEELS];
  for (int i = 0; i < NUM_WHEELS; i++) snapshot[i] = ticks[i];
  interrupts();
  float sum = 0;
  for (int i = 0; i < NUM_WHEELS; i++) sum += (float)(snapshot[i] - driveStartTicks[i]);
  return sum / NUM_WHEELS;
}

void slewWheelTargets() {
  if (turningActive || drivingActive) return; // these drive targetRPM directly with their own staging
  for (int i = 0; i < NUM_WHEELS; i++) {
    float diff = desiredRPM[i] - wheels[i].targetRPM;
    if (diff > MAX_RPM_STEP_PER_CYCLE) diff = MAX_RPM_STEP_PER_CYCLE;
    else if (diff < -MAX_RPM_STEP_PER_CYCLE) diff = -MAX_RPM_STEP_PER_CYCLE;
    wheels[i].targetRPM += diff;
  }
}

void checkWirelessInput() {
  if (radio.available()) {
    CommandPacket candidate;
    radio.read(&candidate, sizeof(candidate));
    lastRadioContact = millis(); // Reset safety baseline watch timer
    // Validate against known commands before accepting - a transient radio/link
    // glitch (observed during testing, especially right after a receiver reset)
    // can occasionally deliver a garbled packet; a stray char matching no valid
    // command would otherwise just fall through to the switch's default/'X' case
    // harmlessly, but an unvalidated garbage char COULD coincidentally collide
    // with a real command - reject anything that doesn't match a known one.
    switch (candidate.cmd) {
      case 'W': case 'S': case 'A': case 'D': case 'Q': case 'E':
      case 'L': case 'R': case 'T': case 'F': case 'X': case 'Z':
        receivedPacket = candidate;
        receivedCommand = receivedPacket.cmd;
        break;
      default:
        break; // ignore, keep previous receivedCommand
    }
  }

  // Safety intervention loop: Stop robot if command heartbeat goes cold
  if (millis() - lastRadioContact > SAFETY_TIMEOUT_MS) {
    receivedCommand = 'X';
  }

  // 'F'/'T' are pulse commands, not held-state commands like 'W'/'S' - they should
  // fire exactly once per distinct press, not keep re-arming every cycle that
  // receivedCommand still happens to equal 'F'/'T' (which it does by default once a
  // drive/turn completes and nothing new has been received, since receivedCommand
  // only changes when a fresh radio packet arrives). Bug found the hard way: without
  // this edge-detection, a completed 'F'/'T' silently restarted itself immediately -
  // measured as a drive going ~2x the target distance, and as the turn command
  // spinning continuously instead of stopping at 90 degrees.
  // Must also compare the PARAMETER, not just the command char - otherwise sending
  // T(+45) then T(-45) back-to-back (same char, different angle, no 'X' in between)
  // was silently swallowed as "not a new command" and never re-triggered at all.
  // Found via direction-verification testing: T(-45) never fired after a prior T(+45).
  bool isNewCommand = (receivedCommand != lastProcessedCommand) ||
                       (receivedPacket.param_x100 != lastProcessedParam);
  lastProcessedCommand = receivedCommand;
  lastProcessedParam = receivedPacket.param_x100;

  if (receivedCommand == 'T' && isNewCommand && !turningActive) {
    turningActive = true;
    turnStartHeading = headingDeg;
    turnStartTime = millis();
    turnTargetDeg = receivedPacket.param_x100 / 100.0;
    turnAccumulatedRotation = 0.0;
    turnLastHeading = headingDeg;
    Serial.print("Turn: starting closed-loop ");
    Serial.print(turnTargetDeg, 2);
    Serial.print("deg turn from heading=");
    Serial.println(headingDeg, 2);
  }

  if (turningActive) {
    // Accumulate rotation incrementally (small per-cycle steps) rather than one
    // bounded difference-from-start - see turnAccumulatedRotation's declaration
    // for why: the latter cannot represent reaching/exceeding exactly 180 degrees.
    turnAccumulatedRotation += angleDifference(headingDeg, turnLastHeading);
    turnLastHeading = headingDeg;

    bool timedOut = millis() - turnStartTime > TURN_TIMEOUT_MS;
    float targetMag = fabs(turnTargetDeg);
    if (fabs(turnAccumulatedRotation) >= targetMag || timedOut) {
      turningActive = false;
      wheels[FL_I].targetRPM = 0; wheels[FR_I].targetRPM = 0;
      wheels[BL_I].targetRPM = 0; wheels[BR_I].targetRPM = 0;
      float signedTarget = (turnTargetDeg < 0) ? -targetMag : targetMag;
      Serial.print("Turn complete. Rotated=");
      Serial.print(turnAccumulatedRotation, 2);
      Serial.print("deg, error=");
      Serial.print(turnAccumulatedRotation - signedTarget, 2);
      Serial.print("deg");
      if (timedOut) Serial.print(" (TIMED OUT - did not reach target)");
      Serial.println();
      return;
    }
    // Keep spinning until target reached, slowing down in two stages for the final
    // approach to reduce overshoot from motor coast. Direction: positive turnTargetDeg
    // uses the same wheel pattern as 'R', negative uses the same pattern as 'L' -
    // confirmed empirically (2026-10-08): positive increases raw/compass heading.
    float remaining = targetMag - fabs(turnAccumulatedRotation);
    float turnRPM;
    if (remaining <= TURN_CREEP_MARGIN_DEG) {
      turnRPM = TURN_CREEP_RPM;
    } else if (remaining <= TURN_SLOWDOWN_MARGIN_DEG) {
      turnRPM = TURN_SLOW_RPM;
    } else {
      turnRPM = CRUISE_RPM;
    }
    if (turnTargetDeg >= 0) {
      wheels[FL_I].targetRPM =  turnRPM; wheels[FR_I].targetRPM = -turnRPM;
      wheels[BL_I].targetRPM =  turnRPM; wheels[BR_I].targetRPM = -turnRPM;
    } else {
      wheels[FL_I].targetRPM = -turnRPM; wheels[FR_I].targetRPM =  turnRPM;
      wheels[BL_I].targetRPM = -turnRPM; wheels[BR_I].targetRPM =  turnRPM;
    }
    return;
  }

  if (receivedCommand == 'F' && isNewCommand && !drivingActive && !turningActive) {
    drivingActive = true;
    noInterrupts();
    for (int i = 0; i < NUM_WHEELS; i++) driveStartTicks[i] = ticks[i];
    interrupts();
    driveStartTime = millis();
    driveTargetM = receivedPacket.param_x100 / 100.0;
    Serial.print("Drive: starting closed-loop ");
    Serial.print(driveTargetM, 2);
    Serial.println("m forward drive.");
  }

  if (drivingActive) {
    float distance = (averageTicksTraveled() / TICKS_PER_REV) * WHEEL_CIRCUMFERENCE_M;
    bool timedOut = millis() - driveStartTime > DRIVE_TIMEOUT_MS;
    if (distance >= driveTargetM || timedOut) {
      drivingActive = false;
      wheels[FL_I].targetRPM = 0; wheels[FR_I].targetRPM = 0;
      wheels[BL_I].targetRPM = 0; wheels[BR_I].targetRPM = 0;
      desiredRPM[FL_I] = 0; desiredRPM[FR_I] = 0; desiredRPM[BL_I] = 0; desiredRPM[BR_I] = 0;
      Serial.print("Drive complete. Distance=");
      Serial.print(distance, 4);
      Serial.print("m, error=");
      Serial.print(distance - driveTargetM, 4);
      Serial.print("m");
      if (timedOut) Serial.print(" (TIMED OUT - did not reach target)");
      Serial.println();
      return;
    }
    // Same staged deceleration approach as the turn command, but distance-based.
    float remaining = driveTargetM - distance;
    float driveRPM;
    if (remaining <= DRIVE_CREEP_MARGIN_M) {
      driveRPM = DRIVE_CREEP_RPM;
    } else if (remaining <= DRIVE_SLOWDOWN_MARGIN_M) {
      driveRPM = DRIVE_SLOW_RPM;
    } else {
      driveRPM = CRUISE_RPM;
    }
    wheels[FL_I].targetRPM = driveRPM; wheels[FR_I].targetRPM = driveRPM;
    wheels[BL_I].targetRPM = driveRPM; wheels[BR_I].targetRPM = driveRPM;
    return;
  }

  // 'Z': re-zero heading (current orientation becomes 0 deg) and reset position to
  // (0,0) - lets a test be restarted from a clean pose reference without needing a
  // physical power cycle (which also disturbs the calibration confidence readout,
  // see thesis notes). Only meaningful while not mid-maneuver.
  if (receivedCommand == 'Z' && isNewCommand && !drivingActive && !turningActive) {
    headingOffsetDeg += headingDeg;
    if (headingOffsetDeg >= 360) headingOffsetDeg -= 360;
    if (headingOffsetDeg < 0) headingOffsetDeg += 360;
    poseX = 0.0;
    poseY = 0.0;
    Serial.println("Zero: heading and position reset - current orientation is now 0 deg.");
  }

  // Process directional transformations into desired PID RPM profiles - actual
  // wheels[i].targetRPM is ramped toward these by slewWheelTargets(), not set directly.
  switch (receivedCommand) {
    case 'W': // Forward
      desiredRPM[FL_I] =  CRUISE_RPM; desiredRPM[FR_I] =  CRUISE_RPM;
      desiredRPM[BL_I] =  CRUISE_RPM; desiredRPM[BR_I] =  CRUISE_RPM;
      break;
    case 'S': // Backward
      desiredRPM[FL_I] = -CRUISE_RPM; desiredRPM[FR_I] = -CRUISE_RPM;
      desiredRPM[BL_I] = -CRUISE_RPM; desiredRPM[BR_I] = -CRUISE_RPM;
      break;
    case 'A': // Strafe Left (Mecanum Kinematics)
      desiredRPM[FL_I] = -CRUISE_RPM; desiredRPM[FR_I] =  CRUISE_RPM;
      desiredRPM[BL_I] =  CRUISE_RPM; desiredRPM[BR_I] = -CRUISE_RPM;
      break;
    case 'D': // Strafe Right (Mecanum Kinematics)
      desiredRPM[FL_I] =  CRUISE_RPM; desiredRPM[FR_I] = -CRUISE_RPM;
      desiredRPM[BL_I] = -CRUISE_RPM; desiredRPM[BR_I] =  CRUISE_RPM;
      break;
    case 'Q': // Diagonal Front-Left
      desiredRPM[FL_I] = 0;            desiredRPM[FR_I] =  CRUISE_RPM;
      desiredRPM[BL_I] =  CRUISE_RPM; desiredRPM[BR_I] = 0;
      break;
    case 'E': // Diagonal Front-Right
      desiredRPM[FL_I] =  CRUISE_RPM; desiredRPM[FR_I] = 0;
      desiredRPM[BL_I] = 0;            desiredRPM[BR_I] =  CRUISE_RPM;
      break;
    case 'L': // Spin Turn Left
      desiredRPM[FL_I] = -CRUISE_RPM; desiredRPM[FR_I] =  CRUISE_RPM;
      desiredRPM[BL_I] = -CRUISE_RPM; desiredRPM[BR_I] =  CRUISE_RPM;
      break;
    case 'R': // Spin Turn Right
      desiredRPM[FL_I] =  CRUISE_RPM; desiredRPM[FR_I] = -CRUISE_RPM;
      desiredRPM[BL_I] =  CRUISE_RPM; desiredRPM[BR_I] = -CRUISE_RPM;
      break;
    case 'X': // Controlled stop command execution
    default:
      desiredRPM[FL_I] = 0; desiredRPM[FR_I] = 0;
      desiredRPM[BL_I] = 0; desiredRPM[BR_I] = 0;
      break;
  }
}

void setMotorPWM(WheelPID &w, int pwm, bool forward) {
  pwm = constrain(pwm, 0, 255); //
  if (forward) {
    digitalWrite(w.pinA, HIGH); //
    digitalWrite(w.pinB, LOW);  //
  } else {
    digitalWrite(w.pinA, LOW);
    digitalWrite(w.pinB, HIGH);
  }
  analogWrite(w.enPin, pwm); //
}

void stopMotor(WheelPID &w) {
  digitalWrite(w.pinA, LOW); //
  digitalWrite(w.pinB, LOW); //
  analogWrite(w.enPin, 0);   //
}

void stopAllMotors() {
  for (int i = 0; i < NUM_WHEELS; i++) {
    stopMotor(wheels[i]); //
    wheels[i].integral = 0; //
  }
}

void updateWheel(int i) {
  WheelPID &w = wheels[i]; //
  noInterrupts(); //
  unsigned long currentTicks = ticks[i]; //
  interrupts(); //

  unsigned long deltaTicks = currentTicks - w.previousTicks; //
  unsigned long deltaTime = CONTROL_PERIOD; //

  float measuredRPM = (deltaTicks * 60000.0) / (TICKS_PER_REV * (float)deltaTime); //
  w.lastMeasuredRPM = measuredRPM;

  // Clean mathematical calculation supporting directional targets
  float magnitudeTarget = abs(w.targetRPM);
  float error = magnitudeTarget - measuredRPM; //

  float dt = deltaTime / 1000.0; //
  w.integral += error * dt; //
  float derivative = (error - w.previousError) / dt; //

  float pidOutput = w.Kp * error + w.Ki * w.integral + w.Kd * derivative; //
  int motorPWM = constrain((int)pidOutput, 0, 255); //

  if (w.targetRPM != 0) {
    setMotorPWM(w, motorPWM, (w.targetRPM > 0));
  } else {
    stopMotor(w); //
    w.integral = 0; //
  }

  w.previousError = error; //
  w.previousTicks = currentTicks; //
}

void loop() {
  checkWirelessInput(); // Runs instantly every cycle without blocking serial delay

  unsigned long currentTime = millis(); //
  if (currentTime - previousTime >= CONTROL_PERIOD) { //
    previousTime = currentTime; //
    slewWheelTargets();
    for (int i = 0; i < NUM_WHEELS; i++) {
      updateWheel(i); //
    }
    updateHeading();
    updateOdometry();
  }
}
