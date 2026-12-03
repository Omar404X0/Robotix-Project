#include <Wire.h>
#include "spo2_algorithm.h"
#include "MAX30105.h"          // SparkFun MAX3010x library (works for MAX30102)

// ================== TEST MODE ==================
// 1 = fake random values (sensor not simulated)
// 0 = real MAX30102 sensor
#define SIMULATE_SENSOR 1
// ===============================================

MAX30105 particleSensor;

// ---- Pins ----
const int GREEN_LED = 25;
const int RED_LED   = 26;
const int BUZZER    = 27;      // active buzzer

// ---- Normal ranges (edit as needed) ----
const int HR_MIN   = 60;
const int HR_MAX   = 100;
const int SPO2_MIN = 95;

const uint32_t FINGER_THRESHOLD = 50000;  // IR below this = no finger

#define BUFFER_LEN 100
uint32_t irBuffer[BUFFER_LEN];
uint32_t redBuffer[BUFFER_LEN];

int32_t spo2, heartRate;
int8_t validSPO2, validHeartRate;

void setAlert(bool normal) {
  digitalWrite(GREEN_LED, normal ? HIGH : LOW);
  digitalWrite(RED_LED,   normal ? LOW  : HIGH);

  if (normal) noTone(BUZZER);
  else        tone(BUZZER, 2000);   // 2 kHz beep
}

void allOff() {
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  noTone(BUZZER);
}

// Checks the values, prints them and drives the LEDs/buzzer
void evaluateReading(int32_t hr, int32_t sp) {
  bool normal = (hr >= HR_MIN && hr <= HR_MAX && sp >= SPO2_MIN);

  Serial.print("HR: ");          Serial.print(hr);
  Serial.print(" bpm | SpO2: "); Serial.print(sp);
  Serial.println(normal ? " % -> NORMAL" : " % -> ABNORMAL");

  setAlert(normal);
}

#if SIMULATE_SENSOR
// ---- Fake data for testing (delete this block when using the real sensor) ----
void getSimulatedReading(int32_t &hr, int32_t &sp) {
  if (random(0, 2) == 0) {          // ~50%: normal values
    hr = random(60, 101);
    sp = random(95, 101);
  } else {                          // ~50%: wide range, usually abnormal
    hr = random(40, 141);
    sp = random(80, 101);
  }
}
#else
void readSample(int i) {
  while (!particleSensor.available()) particleSensor.check();
  redBuffer[i] = particleSensor.getRed();
  irBuffer[i]  = particleSensor.getIR();
  particleSensor.nextSample();
}
#endif

void setup() {
  Serial.begin(115200);

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  allOff();

#if SIMULATE_SENSOR
  Serial.println("SIMULATION MODE: using random values");
#else
  Wire.begin(21, 22);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found. Check wiring/power.");
    while (1);
  }

  // brightness, sampleAvg, ledMode, sampleRate, pulseWidth, adcRange
  particleSensor.setup(60, 4, 2, 100, 411, 4096);

  Serial.println("Place your finger on the sensor...");

  for (int i = 0; i < BUFFER_LEN; i++) readSample(i);
#endif
}

void loop() {
#if SIMULATE_SENSOR
  int32_t hr, sp;
  getSimulatedReading(hr, sp);
  evaluateReading(hr, sp);
  delay(2000);
#else
  // keep the last 75 samples, drop the oldest 25
  for (int i = 25; i < BUFFER_LEN; i++) {
    redBuffer[i - 25] = redBuffer[i];
    irBuffer[i - 25]  = irBuffer[i];
  }
  // read 25 new samples
  for (int i = 75; i < BUFFER_LEN; i++) readSample(i);

  if (irBuffer[BUFFER_LEN - 1] < FINGER_THRESHOLD) {
    Serial.println("No finger detected");
    allOff();
    return;
  }

  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LEN, redBuffer,
                                         &spo2, &validSPO2,
                                         &heartRate, &validHeartRate);

  if (validHeartRate && validSPO2) {
    evaluateReading(heartRate, spo2);
  } else {
    Serial.println("Measuring...");
  }
#endif
}