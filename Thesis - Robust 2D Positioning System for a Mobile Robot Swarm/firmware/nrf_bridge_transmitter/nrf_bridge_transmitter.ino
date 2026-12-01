#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

// CE and CSN Pin lines configuration for Arduino Mega
RF24 radio(7, 8);
const byte address[6] = "PID01";

// Command packet: a char plus a signed fixed-point parameter - must match
// rover_nrf_movement_control.ino's CommandPacket exactly. The PC side
// (keyborad_gem.py) now always sends exactly 3 bytes per command: the command
// char, then a little-endian int16 parameter (0 for commands that don't use one).
struct CommandPacket {
  char cmd;
  int16_t param_x100;
};
CommandPacket activePacket = { 'X', 0 };

// Pose/wheel telemetry piggybacked back from the receiver on the auto-ACK of each
// command packet - must match the struct layouts in rover_nrf_movement_control.ino
// exactly. Sent as two SEPARATE alternating payloads (not combined into one struct -
// combining broke ACK telemetry entirely on this radio/library setup, see notes in
// the receiver firmware), distinguished here by their differing byte size.
struct PoseTelemetry {
  float x;
  float y;
  float heading;
  uint8_t calSys;
  uint8_t calGyro;
  uint8_t calAccel;
  uint8_t calMag;
};

struct WheelTelemetry {
  int16_t rpmFL_x100;
  int16_t rpmFR_x100;
  int16_t rpmBL_x100;
  int16_t rpmBR_x100;
};

void setup() {
  Serial.begin(115200);

  if (!radio.begin()) {
    Serial.println("Hardware Alert: Transmitter nRF24L01 not detected!");
    while (1);
  }

  radio.setChannel(76);             // Clean channel allocation away from standard Wi-Fi
  radio.setDataRate(RF24_250KBPS);  // Lower speed = maximized range and wall penetration
  radio.setPALevel(RF24_PA_MAX);    // High power out setting
  radio.setRetries(3, 10);          // Fast retry mechanism
  radio.enableDynamicPayloads();    // Required for ACK payloads
  radio.enableAckPayload();         // Allows the receiver to piggyback telemetry on its ACK
  radio.openWritingPipe(address);
  radio.stopListening();            // Explicitly set as TX station

  Serial.println("Transmitter online. Ready for Python input stream.");
}

void loop() {
  // Pull a complete 3-byte command packet from USB Serial (char + int16 LE param).
  // Waits for all 3 bytes to be buffered before consuming, rather than reading
  // one byte at a time, so a command and its parameter always arrive together.
  if (Serial.available() >= 3) {
    char cmd = Serial.read();
    uint8_t lo = Serial.read();
    uint8_t hi = Serial.read();
    activePacket.cmd = cmd;
    activePacket.param_x100 = (int16_t)((hi << 8) | lo);
  }

  // Cast command packet over wireless network
  bool packetDelivered = radio.write(&activePacket, sizeof(activePacket));

  if (!packetDelivered) {
    radio.flush_tx(); // Prevent buffer block build-up if connection drops out
  } else if (radio.isAckPayloadAvailable()) {
    uint8_t payloadSize = radio.getDynamicPayloadSize();
    if (payloadSize == sizeof(PoseTelemetry)) {
      PoseTelemetry telemetry;
      radio.read(&telemetry, sizeof(telemetry));
      Serial.print("POSE,");
      Serial.print(telemetry.x, 4);
      Serial.print(",");
      Serial.print(telemetry.y, 4);
      Serial.print(",");
      Serial.print(telemetry.heading, 2);
      Serial.print(",");
      Serial.print(telemetry.calSys);
      Serial.print(",");
      Serial.print(telemetry.calGyro);
      Serial.print(",");
      Serial.print(telemetry.calAccel);
      Serial.print(",");
      Serial.println(telemetry.calMag);
    } else if (payloadSize == sizeof(WheelTelemetry)) {
      WheelTelemetry wheelTelemetry;
      radio.read(&wheelTelemetry, sizeof(wheelTelemetry));
      Serial.print("WHEEL,");
      Serial.print(wheelTelemetry.rpmFL_x100 / 100.0, 2);
      Serial.print(",");
      Serial.print(wheelTelemetry.rpmFR_x100 / 100.0, 2);
      Serial.print(",");
      Serial.print(wheelTelemetry.rpmBL_x100 / 100.0, 2);
      Serial.print(",");
      Serial.println(wheelTelemetry.rpmBR_x100 / 100.0, 2);
    } else {
      // Unexpected size - drain it anyway so the ACK FIFO doesn't stall.
      uint8_t discard[32];
      radio.read(&discard, payloadSize);
    }
  }

  delay(15); // Sync pace cycle with Python output frequency
}
