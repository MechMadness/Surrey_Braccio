#include <Servo.h>

const unsigned long BAUD_RATE = 115200;
const uint8_t NUM_VALUES = 6;
const uint8_t RX_BYTES = NUM_VALUES * 4;   // FIX 1: 6 floats × 4 bytes = 24

uint8_t rxBuffer[RX_BYTES];
uint8_t txBuffer[RX_BYTES];

float angles[NUM_VALUES] = {0};
float servoAngles[NUM_VALUES] = {0};
float lastAngles[NUM_VALUES] = {0};

// Servo objects
Servo servos[NUM_VALUES];
const uint8_t servoPins[NUM_VALUES] = {11, 10, 9, 6, 5, 3};
const uint8_t buttonPin = 53;
const uint8_t shieldPowerPin = 12;
const uint8_t ledPin = 13;

void setup() {
  Serial.begin(BAUD_RATE);

  pinMode(shieldPowerPin, OUTPUT);
  pinMode(ledPin, OUTPUT);
  digitalWrite(shieldPowerPin, LOW);
  digitalWrite(ledPin, LOW);

  pinMode(buttonPin, INPUT_PULLUP);

  for (uint8_t i = 0; i < NUM_VALUES; i++) {
    servos[i].attach(servoPins[i]);
  }

  // Default angles = raw 32000 → 0 deg
  for (uint8_t i = 0; i < NUM_VALUES; i++) {
    angles[i] = 0.0f;
  }

  servoAngles[0] = angles[0];
  servoAngles[1] = angles[1] + 90;
  servoAngles[2] = angles[2] + 90;
  servoAngles[3] = angles[3] + 90;
  servoAngles[4] = angles[4];
  servoAngles[5] = angles[5] + 90;

  for (uint8_t i = 0; i < NUM_VALUES; i++) {
    lastAngles[i] = servoAngles[i];
  }
}

void loop() {

  // Button-controlled power
  if (digitalRead(buttonPin) == LOW) {
    digitalWrite(shieldPowerPin, HIGH);
    digitalWrite(ledPin, HIGH);
  } else {
    digitalWrite(shieldPowerPin, LOW);
    digitalWrite(ledPin, LOW);
  }

  // ---- RECEIVE FULL PACKET ONLY ----
  if (Serial.available() >= RX_BYTES) {
    Serial.readBytes(rxBuffer, RX_BYTES);

    // ---- DECODE 6 FLOATS ----
    for (uint8_t i = 0; i < NUM_VALUES; i++) {

      uint32_t raw =
        ((uint32_t)rxBuffer[i * 4 + 3] << 24) |
        ((uint32_t)rxBuffer[i * 4 + 2] << 16) |
        ((uint32_t)rxBuffer[i * 4 + 1] << 8)  |
        ((uint32_t)rxBuffer[i * 4 + 0]);

      float decodedFloat;
      memcpy(&decodedFloat, &raw, sizeof(float));

      angles[i] = (decodedFloat - 32000.0f) / 100.0f;
    }

    // ---- APPLY OFFSETS ----
    servoAngles[0] = angles[0];
    servoAngles[1] = angles[1] + 90;
    servoAngles[2] = angles[2] + 90;
    servoAngles[3] = angles[3] + 90;
    servoAngles[4] = angles[4];
    servoAngles[5] = angles[5] + 90;

    // ---- STORE LAST RECEIVED ----
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      lastAngles[i] = servoAngles[i];
    }

    // ---- WRITE SERVOS ----
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      float clamped = servoAngles[i];
      if (clamped < 0) clamped = 0;
      if (clamped > 180) clamped = 180;
      servos[i].write(clamped);
    }

    // ---- ENCODE BACK TO SIMULINK ----
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      float encoded = (angles[i] * 100.0f) + 32000.0f;
      uint32_t raw;
      memcpy(&raw, &encoded, sizeof(float));

      txBuffer[i * 4 + 0] = raw & 0xFF;
      txBuffer[i * 4 + 1] = (raw >> 8) & 0xFF;
      txBuffer[i * 4 + 2] = (raw >> 16) & 0xFF;
      txBuffer[i * 4 + 3] = (raw >> 24) & 0xFF;
    }

    Serial.write(txBuffer, RX_BYTES);
  }
}
