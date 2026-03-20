// Tom Patrick 19-03-2026 Arduino Braccio robotic arm driver
#include <Servo.h>
const unsigned long BAUD_RATE = 115200;
const uint8_t NUM_VALUES = 6;
const uint8_t RX_BYTES = NUM_VALUES * 4;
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

// ---- JOINT ANGLE LIMITS (degrees, converted from radians) ----
const float jointMin[NUM_VALUES] = {  0.0f, -60.0f, -100.0f, -100.0f,   0.0f,   0.0f };
const float jointMax[NUM_VALUES] = {180.0f,  60.0f,  100.0f,  100.0f, 180.0f, 180.0f };

// ---- POTENTIOMETER SENSOR PINS (A10–A15) ----
const uint8_t sensorPins[NUM_VALUES] = {A10, A11, A12, A13, A14, A15};

// ---- SENSOR CALIBRATION: raw ADC values at known joint angles (degrees) ----
// pot_min = raw ADC reading when joint is at angle_min
// pot_max = raw ADC reading when joint is at angle_max
// Fill these in per joint after calibration
const float pot_min[NUM_VALUES]   = { 340.0f,   475.0f,   616.0f,   620.0f,   60.0f,   85.0f };
const float pot_max[NUM_VALUES]   = { 58.0f, 188.0f, 55.0f, 58.0f, 340.0f, 334.0f };
const float angle_min[NUM_VALUES] = {  90.0f, 45.0f, 0.0f, 0.0f,   0.0f,   0.0f };
const float angle_max[NUM_VALUES] = {180.0f,  135.0f,  180.0f,  180.0f, 90.0f, 1.0f };

// ---- LINEAR MAP: raw ADC -> degrees ----
float mapSensorToAngle(uint8_t jointIndex) {
  float raw = (float)analogRead(sensorPins[jointIndex]);
  float mapped = ((raw - pot_min[jointIndex]) * (angle_max[jointIndex] - angle_min[jointIndex]) / (pot_max[jointIndex] - pot_min[jointIndex])) + angle_min[jointIndex];
  return mapped;
}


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

    // ---- CLAMP TO JOINT LIMITS ----
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      if (angles[i] < jointMin[i]) angles[i] = jointMin[i];
      if (angles[i] > jointMax[i]) angles[i] = jointMax[i];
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

    // ---- READ SENSORS & MAP TO ANGLES ----
    float sensorAngles[NUM_VALUES];
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      sensorAngles[i] = mapSensorToAngle(i);
    }

    // ---- REMOVE SERVO OFFSETS BEFORE SENDING BACK ----
    sensorAngles[1] -= 90.0f;  // joint 2
    sensorAngles[2] -= 90.0f;  // joint 3
    sensorAngles[3] -= 90.0f;  // joint 4
    // sensorAngles[5] -= 90.0f;  // joint 6  currently joint 6 is set from 1 to 0 for closed/open so no offset needed

    // ---- ENCODE SENSOR ANGLES BACK TO SIMULINK ----
    // Same encoding as before: value = (degrees * 100) + 32000
    for (uint8_t i = 0; i < NUM_VALUES; i++) {
      float encoded = (sensorAngles[i] * 100.0f) + 32000.0f;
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