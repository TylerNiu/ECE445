
#include <Arduino.h>

#define SERVO_RX 39
#define SERVO_TX 40
#define SERVO_TX_EN 38

#define MOTOR_ID 1
#define SERVO_BAUD 1000000

void pingMotor() {

  const uint8_t pingPacket[6] = {
    0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB
  };

  const uint8_t expectedReply[6] = {
    0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC
  };

  uint8_t received[64];
  int count = 0;

  // Clear any previous bytes
  while (Serial1.available()) {
    Serial1.read();
  }

  Serial.println();
  Serial.println("Sending PING to motor ID 1...");

  // Enable transmitter
  digitalWrite(SERVO_TX_EN, LOW);
  delayMicroseconds(10);

  Serial1.write(pingPacket, 6);
  Serial1.flush();

  // Release transmitter
  digitalWrite(SERVO_TX_EN, HIGH);

  // Wait for the motor response
  unsigned long start = millis();

  while (millis() - start < 20 && count < 64) {
    if (Serial1.available()) {
      received[count++] = Serial1.read();
    }
  }

  // Print received bytes
  Serial.print("Received ");
  Serial.print(count);
  Serial.println(" bytes:");

  for (int i = 0; i < count; i++) {
    if (received[i] < 16) Serial.print("0");
    Serial.print(received[i], HEX);
    Serial.print(" ");
  }

  Serial.println();

  // Find exact valid PING response
  bool valid = false;

  for (int i = 0; i + 6 <= count; i++) {
    bool match = true;

    for (int j = 0; j < 6; j++) {
      if (received[i + j] != expectedReply[j]) {
        match = false;
        break;
      }
    }

    if (match) {
      valid = true;
      break;
    }
  }

  if (valid) {
    Serial.println("SUCCESS: MOTOR ID 1 RESPONDED!");
    Serial.println("PING response verified.");
  } else {
    Serial.println("FAIL: No valid motor response.");
    Serial.println("Check bus interface, ID, and power.");
  }
}

void setup() {

  Serial.begin(115200);

  // Keep transmitter disabled initially
  digitalWrite(SERVO_TX_EN, HIGH);
  pinMode(SERVO_TX_EN, OUTPUT);

  Serial1.begin(
    SERVO_BAUD,
    SERIAL_8N1,
    SERVO_RX,
    SERVO_TX
  );

  delay(1500);

  Serial.println();
  Serial.println("=== ST3215 PING TEST ===");
  Serial.println("Motor ID: 1");
  Serial.println("Type P to ping motor.");
  Serial.println("No motor movement.");
}

void loop() {

  if (Serial.available()) {
    char command = toupper(Serial.read());

    if (command == 'P') {
      pingMotor();
    }
  }
}
