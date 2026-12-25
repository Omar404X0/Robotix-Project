/*
  Nursery / Mobile Incubator - merged firmware (ESP32 WROOM-32)

  Modules:
    1) DHT22 + relay fan + zone LEDs      (environment)
    2) LDR + servo curtain                (light)
    3) MQ-135 + servo window + OLED       (air quality)
    4) MAX30102 + LEDs                    (vitals, SIMULATE_SENSOR switch)
    5) HC-SR04 + L298N                    (obstacle-avoiding robot)

  Design rules of this merge:
    - No delay() and no blocking loops inside loop(): every module runs on its own timer.
    - The 8 status LEDs hang on one 74HC595 shift register (3 GPIOs instead of 8).
    - ONE shared buzzer, driven by a hardware-timer ISR (no LEDC, so it cannot clash with servos / motor PWM).
      Priority: vitals (fast beeps) > environment AT RISK (continuous) > air BAD (slow beeps).
    - Servos AND the motor-speed PWM all go through ESP32Servo's allocator, so no LEDC channel is used twice.

  Libraries: DHT sensor library, Adafruit Unified Sensor, ESP32Servo,
             Adafruit GFX, Adafruit SSD1306, SparkFun MAX3010x.

  PIN MAP (every GPIO is used once)
    GPIO4   DHT22 data            GPIO21  I2C SDA (OLED 0x3C + MAX30102 0x57)
    GPIO5   HC-SR04 TRIG          GPIO22  I2C SCL
    GPIO13  L298N ENA+ENB (PWM)   GPIO23  Buzzer
    GPIO14  74HC595 DATA          GPIO25  L298N IN1
    GPIO16  74HC595 CLOCK         GPIO26  Relay (fan)
    GPIO17  74HC595 LATCH         GPIO27  L298N IN2
    GPIO18  Window servo          GPIO32  L298N IN3
    GPIO19  Curtain servo         GPIO33  L298N IN4
    GPIO34  MQ-135 (input only)   GPIO35  LDR (input only)
    GPIO36  HC-SR04 ECHO (input only, via divider)
*/

#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <ESP32Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "spo2_algorithm.h"
#include "MAX30105.h"

// ======================= TEST SWITCHES =======================
#define SIMULATE_SENSOR 1            // 1 = fake MAX30102 values | 0 = real MAX30102
const bool ROBOT_ENABLED = true;     // false = motors stay off (bench testing)
const bool DEBUG_ROBOT   = false;    // true = print every distance reading
const bool DEBUG_LIGHT   = false;    // true = print the LDR value every 200 ms

// ======================= TYPES =======================
// Must stay ABOVE the first function: the Arduino IDE auto-generates function
// prototypes at that point, and they need these types to already exist.
enum Zone  { SAFE, MODERATE, AT_RISK };
enum State { DRIVING, STOPPING, REVERSING, PAUSING, TURNING, SETTLING };

// ======================= PINS =======================
const int SDA_PIN      = 21;
const int SCL_PIN      = 22;

const int DHT_PIN      = 4;
const int RELAY_PIN    = 26;
#define RELAY_ON  HIGH               // swap if your relay module is active-LOW
#define RELAY_OFF LOW

const int SR_DATA      = 14;         // 74HC595 SER
const int SR_CLOCK     = 16;         // 74HC595 SRCLK
const int SR_LATCH     = 17;         // 74HC595 RCLK

const int BUZZER_PIN   = 23;

const int MQ_PIN       = 34;
const int LDR_PIN      = 35;

const int CURTAIN_SERVO_PIN = 19;
const int WINDOW_SERVO_PIN  = 18;

const int TRIG_PIN     = 5;
const int ECHO_PIN     = 36;         // through the 10k/20k divider
const int IN1 = 25, IN2 = 27, IN3 = 32, IN4 = 33;
const int MOTOR_EN     = 13;         // ENA and ENB tied together

// ======================= STATUS LEDs (74HC595) =======================
enum LedBit : uint8_t {
  LED_ENV_G, LED_ENV_Y, LED_ENV_R,   // Q0..Q2  temperature / humidity zone
  LED_AIR_G, LED_AIR_Y, LED_AIR_R,   // Q3..Q5  air quality
  LED_VIT_G, LED_VIT_R               // Q6..Q7  vitals
};

uint8_t ledBits  = 0;
bool    ledDirty = true;

void setLed(uint8_t bit, bool on) {
  bool cur = ledBits & (1 << bit);
  if (cur == on) return;
  if (on) ledBits |=  (1 << bit);
  else    ledBits &= ~(1 << bit);
  ledDirty = true;
}

void flushLeds() {
  if (!ledDirty) return;
  digitalWrite(SR_LATCH, LOW);
  shiftOut(SR_DATA, SR_CLOCK, MSBFIRST, ledBits);   // LSB ends up on Q0
  digitalWrite(SR_LATCH, HIGH);
  ledDirty = false;
}

// ======================= SHARED BUZZER =======================
// A hardware timer toggles the pin at 2 kHz while buzzGate is true.
// Works with active and passive buzzers.
bool alarmVitals = false;
bool alarmEnv    = false;
bool alarmAir    = false;

volatile bool buzzGate  = false;
volatile bool buzzLevel = false;
hw_timer_t *buzzTimer   = nullptr;

void IRAM_ATTR onBuzzTimer() {
  if (buzzGate) {
    buzzLevel = !buzzLevel;
    digitalWrite(BUZZER_PIN, buzzLevel);
  } else if (buzzLevel) {
    buzzLevel = false;
    digitalWrite(BUZZER_PIN, LOW);
  }
}

void buzzerSetup() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  buzzTimer = timerBegin(1000000);                   // 1 MHz tick
  timerAttachInterrupt(buzzTimer, &onBuzzTimer);
  timerAlarm(buzzTimer, 250, true, 0);               // every 250 us -> 2 kHz tone
#else
  buzzTimer = timerBegin(0, 80, true);               // 80 MHz / 80 = 1 MHz tick
  timerAttachInterrupt(buzzTimer, &onBuzzTimer, true);
  timerAlarmWrite(buzzTimer, 250, true);
  timerAlarmEnable(buzzTimer);
#endif
}

void updateBuzzer() {
  unsigned long now = millis();
  bool gate = false;
  if (alarmVitals)   gate = (now % 300) < 150;       // fast beeps
  else if (alarmEnv) gate = true;                    // continuous
  else if (alarmAir) gate = (now % 600) < 200;       // slow beeps
  buzzGate = gate;
}

// ======================= 1) ENVIRONMENT (DHT22 + fan) =======================
DHT dht(DHT_PIN, DHT22);

const float FAN_ON_TEMP  = 26.0;
const float FAN_OFF_TEMP = 24.0;
const float HUM_HIGH_ON  = 60.0;
const float HUM_HIGH_OFF = 58.0;
const unsigned long DHT_INTERVAL_MS = 2500;
const int DHT_FAIL_LIMIT = 3;        // this many failed reads in a row = sensor lost = alarm

float envTemp = NAN, envHum = NAN;
Zone  envZone = SAFE;
bool  envValid = false;
bool  fanOn = false;
int   dhtFails = 0;
unsigned long lastDht = 0;

Zone tempZone(float t) {
  if (t >= 20 && t <= 24) return SAFE;
  if ((t >= 18 && t < 20) || (t > 24 && t <= 26)) return MODERATE;
  return AT_RISK;
}

Zone humZone(float h) {
  if (h >= 40 && h <= 60) return SAFE;
  if ((h >= 30 && h < 40) || (h > 60 && h <= 70)) return MODERATE;
  return AT_RISK;
}

Zone worstZone(Zone a, Zone b) { return (a > b) ? a : b; }

const char* zoneName(Zone z) {
  return z == SAFE ? "SAFE" : (z == MODERATE ? "MODERATE" : "AT RISK");
}

void showEnvZone(Zone z) {
  setLed(LED_ENV_G, z == SAFE);
  setLed(LED_ENV_Y, z == MODERATE);
  setLed(LED_ENV_R, z == AT_RISK);
  alarmEnv = (z == AT_RISK);
}

void controlFan(float t, float h) {
  bool highTempCond = (t > FAN_ON_TEMP);
  bool highHumCond  = (h > HUM_HIGH_ON);

  if ((highTempCond || highHumCond) && !fanOn) {
    fanOn = true;
    digitalWrite(RELAY_PIN, RELAY_ON);
    if (highTempCond && highHumCond) Serial.println("Fan ON (High Temp & High Humidity)");
    else if (highTempCond)           Serial.println("Fan ON (High Temp)");
    else                             Serial.println("Fan ON (High Humidity)");
  }
  else if ((t < FAN_OFF_TEMP && h < HUM_HIGH_OFF) && fanOn) {
    fanOn = false;
    digitalWrite(RELAY_PIN, RELAY_OFF);
    Serial.println("Fan OFF");
  }
}

void updateEnvironment() {
  unsigned long now = millis();
  if (now - lastDht < DHT_INTERVAL_MS) return;
  lastDht = now;

  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (isnan(t) || isnan(h)) {
    if (dhtFails < DHT_FAIL_LIMIT) dhtFails++;
    Serial.printf("DHT22 read failed (%d/%d)\n", dhtFails, DHT_FAIL_LIMIT);
    if (dhtFails >= DHT_FAIL_LIMIT) {            // never show "safe" when blind
      envValid = false;
      envZone = AT_RISK;
      showEnvZone(envZone);
    }
    return;
  }

  dhtFails = 0;
  envValid = true;
  envTemp = t;
  envHum  = h;
  envZone = worstZone(tempZone(t), humZone(h));

  Serial.printf("Temp: %.1f C | Humidity: %.1f %% | Zone: %s\n", t, h, zoneName(envZone));

  showEnvZone(envZone);
  controlFan(t, h);
}

// ======================= 2) LIGHT + CURTAIN =======================
const int LOW_LIGHT      = 1500;     // below = low light  -> open curtain
const int HIGH_LIGHT     = 2800;     // above = high light -> close curtain
const int CURTAIN_OPEN   = 0;
const int CURTAIN_CLOSED = 90;
const int LIGHT_SAMPLES  = 10;
const unsigned long LIGHT_INTERVAL_MS = 200;
const bool INVERT_LDR    = false;    // false = LDR on the 3.3V side of the divider

Servo curtainServo;
bool curtainClosed = false;
int  lightValue = 0;
unsigned long lastLight = 0;

int readLight() {
  long total = 0;
  for (int i = 0; i < LIGHT_SAMPLES; i++) {
    total += analogRead(LDR_PIN);
    delayMicroseconds(500);
  }
  int value = total / LIGHT_SAMPLES;
  return INVERT_LDR ? (4095 - value) : value;
}

void updateLight() {
  unsigned long now = millis();
  if (now - lastLight < LIGHT_INTERVAL_MS) return;
  lastLight = now;

  lightValue = readLight();
  bool changed = false;

  if (lightValue > HIGH_LIGHT && !curtainClosed) {
    curtainServo.write(CURTAIN_CLOSED);
    curtainClosed = true;
    changed = true;
  } else if (lightValue < LOW_LIGHT && curtainClosed) {
    curtainServo.write(CURTAIN_OPEN);
    curtainClosed = false;
    changed = true;
  }

  if (DEBUG_LIGHT || changed) {
    Serial.printf("LIGHT = %d | Curtain = %s\n", lightValue, curtainClosed ? "CLOSED" : "OPEN");
  }
}

// ======================= 3) AIR QUALITY + WINDOW =======================
const int GOOD_MAX     = 40;         // simulation values, recalibrate for the real sensor
const int MODERATE_MAX = 120;
const int CLOSE_BELOW  = 100;        // lower than MODERATE_MAX on purpose (hysteresis)
const int WINDOW_CLOSED_ANGLE = 0;
const int WINDOW_OPEN_ANGLE   = 90;
const int MQ_SAMPLES   = 10;
const unsigned long MQ_SAMPLE_MS = 10;

Servo windowServo;
bool windowOpen = false;
int  airRaw = 0;
int  airLevel = 0;                   // 0 good, 1 moderate, 2 bad

const char* airText() {
  return airLevel == 0 ? "GOOD" : (airLevel == 1 ? "MODERATE" : "BAD");
}

void updateAirQuality() {
  static long sum = 0;
  static int  n = 0;
  static unsigned long lastSample = 0;

  unsigned long now = millis();
  if (now - lastSample < MQ_SAMPLE_MS) return;
  lastSample = now;

  sum += analogRead(MQ_PIN);
  if (++n < MQ_SAMPLES) return;

  airRaw = sum / MQ_SAMPLES;           // new average every ~100 ms
  sum = 0;
  n = 0;

  if (airRaw < GOOD_MAX)          airLevel = 0;
  else if (airRaw < MODERATE_MAX) airLevel = 1;
  else                            airLevel = 2;

  setLed(LED_AIR_G, airLevel == 0);
  setLed(LED_AIR_Y, airLevel == 1);
  setLed(LED_AIR_R, airLevel == 2);
  alarmAir = (airLevel == 2);

  if (!windowOpen && airRaw >= MODERATE_MAX) {
    windowServo.write(WINDOW_OPEN_ANGLE);
    windowOpen = true;
    Serial.println("Window OPEN (air bad)");
  } else if (windowOpen && airRaw < CLOSE_BELOW) {
    windowServo.write(WINDOW_CLOSED_ANGLE);
    windowOpen = false;
    Serial.println("Window CLOSED (air recovered)");
  }
}

// ======================= 4) VITALS (MAX30102) =======================
const int HR_MIN   = 60;             // adult range - set the neonatal range if needed
const int HR_MAX   = 100;
const int SPO2_MIN = 95;
const uint32_t FINGER_THRESHOLD = 50000;   // IR below this = no finger

#define BUFFER_LEN 100
uint32_t irBuffer[BUFFER_LEN];
uint32_t redBuffer[BUFFER_LEN];
int32_t  spo2, heartRate;
int8_t   validSPO2, validHeartRate;

MAX30105 particleSensor;
bool maxOk = false;
int  vitalsState = 0;                // 0 none/no finger, 1 normal, 2 abnormal, 3 sensor missing
int  shownHr = 0, shownSp = 0;

void clearVitals() {
  setLed(LED_VIT_G, false);
  setLed(LED_VIT_R, false);
  alarmVitals = false;
  vitalsState = 0;
}

void evaluateReading(int32_t hr, int32_t sp) {
  bool normal = (hr >= HR_MIN && hr <= HR_MAX && sp >= SPO2_MIN);
  shownHr = (int)hr;
  shownSp = (int)sp;
  vitalsState = normal ? 1 : 2;

  setLed(LED_VIT_G, normal);
  setLed(LED_VIT_R, !normal);
  alarmVitals = !normal;

  Serial.printf("HR: %d bpm | SpO2: %d %% -> %s\n", shownHr, shownSp, normal ? "NORMAL" : "ABNORMAL");
}

#if SIMULATE_SENSOR
void getSimulatedReading(int32_t &hr, int32_t &sp) {
  if (random(0, 2) == 0) {           // ~50%: normal values
    hr = random(60, 101);
    sp = random(95, 101);
  } else {                           // ~50%: wide range, usually abnormal
    hr = random(40, 141);
    sp = random(80, 101);
  }
}
#else
int writeIdx = 0;                    // next free slot in the sample buffers

void processVitalsBlock() {
  if (irBuffer[BUFFER_LEN - 1] < FINGER_THRESHOLD) {
    Serial.println("No finger detected");
    clearVitals();
    return;
  }
  maxim_heart_rate_and_oxygen_saturation(irBuffer, BUFFER_LEN, redBuffer,
                                         &spo2, &validSPO2,
                                         &heartRate, &validHeartRate);
  if (validHeartRate && validSPO2) evaluateReading(heartRate, spo2);
  else Serial.println("Measuring...");
}
#endif

void vitalsSetup() {
#if SIMULATE_SENSOR
  Serial.println("SIMULATION MODE: fake MAX30102 values");
#else
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found. Check wiring/power. (vitals disabled, rest keeps running)");
    vitalsState = 3;
    return;
  }
  // brightness, sampleAvg, ledMode, sampleRate, pulseWidth, adcRange
  particleSensor.setup(60, 4, 2, 100, 411, 4096);
  maxOk = true;
  Serial.println("MAX30102 ready - place your finger on the sensor");
#endif
}

void updateVitals() {
#if SIMULATE_SENSOR
  static unsigned long lastSim = 0;
  if (millis() - lastSim < 2000) return;
  lastSim = millis();
  int32_t hr, sp;
  getSimulatedReading(hr, sp);
  evaluateReading(hr, sp);
#else
  if (!maxOk) return;

  particleSensor.check();                       // pull whatever is in the sensor FIFO
  while (particleSensor.available()) {
    redBuffer[writeIdx] = particleSensor.getRed();
    irBuffer[writeIdx]  = particleSensor.getIR();
    particleSensor.nextSample();

    if (++writeIdx >= BUFFER_LEN) {             // buffer full: compute, then slide by 25
      processVitalsBlock();
      for (int i = 25; i < BUFFER_LEN; i++) {
        redBuffer[i - 25] = redBuffer[i];
        irBuffer[i - 25]  = irBuffer[i];
      }
      writeIdx = BUFFER_LEN - 25;
    }
  }
#endif
}

// ======================= 5) ROBOT (HC-SR04 + L298N) =======================
const int OBSTACLE_CM = 30;
const int SPEED       = 200;         // 0-255 forward
const int TURN_SPEED  = 180;         // 0-255 reverse / spin

const unsigned long READ_MS    = 150;
const unsigned long STOP_MS    = 200;
const unsigned long REVERSE_MS = 600;
const unsigned long PAUSE_MS   = 100;
const unsigned long TURN_MS    = 800;
const unsigned long SETTLE_MS  = 100;

const bool          FAILSAFE_ON = true;   // no valid echo for FAILSAFE_MS while driving = stop
const unsigned long FAILSAFE_MS = 1000;
const long          NO_ECHO_CM  = 400;
const int           FILTER_N    = 5;

State state = DRIVING;
unsigned long stateStart = 0;
unsigned long lastPing = 0;
unsigned long lastValidMs = 0;
long distance = 400;
long readings[FILTER_N] = {400, 400, 400, 400, 400};
int  readIdx = 0;
bool robotBlind = false;
unsigned int totalReads = 0;
unsigned int noEchoReads = 0;

ESP32PWM motorPwm;

const char* stateName(State s) {
  switch (s) {
    case DRIVING:   return "DRIVING";
    case STOPPING:  return "STOP";
    case REVERSING: return "REVERSE";
    case PAUSING:   return "PAUSE";
    case TURNING:   return "TURN";
    default:        return "SETTLE";
  }
}

void setSide(int inA, int inB, int dir) {   // 1 = forward, -1 = reverse, 0 = stop
  digitalWrite(inA, dir > 0 ? HIGH : LOW);
  digitalWrite(inB, dir < 0 ? HIGH : LOW);
}

void drive(int left, int right, int speed) {
  setSide(IN1, IN2, left);
  setSide(IN3, IN4, right);
  motorPwm.write((left == 0 && right == 0) ? 0 : speed);
}

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);   // 30 ms timeout
  if (duration == 0) return NO_ECHO_CM;
  return duration * 0.0343 / 2;
}

long medianN() {
  long tmp[FILTER_N];
  for (int i = 0; i < FILTER_N; i++) tmp[i] = readings[i];
  for (int i = 1; i < FILTER_N; i++) {
    long key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = key;
  }
  return tmp[FILTER_N / 2];
}

void enterState(State s) {
  state = s;
  stateStart = millis();
  switch (s) {
    case DRIVING:   Serial.println("Forward");
                    drive(1, 1, SPEED); break;
    case STOPPING:  Serial.println("Obstacle - stop");
                    drive(0, 0, 0); break;
    case REVERSING: Serial.println("Reverse");
                    drive(-1, -1, TURN_SPEED); break;
    case PAUSING:   drive(0, 0, 0); break;
    case TURNING:   Serial.println("Turn");
                    drive(1, -1, TURN_SPEED); break;
    case SETTLING:  drive(0, 0, 0); break;
  }
}

void robotSetup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  motorPwm.attachPin(MOTOR_EN, 1000, 8);     // 1 kHz, 8-bit (0-255)
  drive(0, 0, 0);

  if (!ROBOT_ENABLED) { Serial.println("Robot disabled (ROBOT_ENABLED = false)"); return; }

  delay(500);                                // let the sensor settle
  readDistanceCm();                          // throw away the first reading
  for (int i = 0; i < FILTER_N; i++) {
    readings[i] = readDistanceCm();
    delay(150);
  }
  distance = medianN();

  lastPing = millis();
  lastValidMs = millis();                    // do not trip the fail-safe at boot
  enterState(DRIVING);
}

void updateRobot() {
  if (!ROBOT_ENABLED) return;

  unsigned long now = millis();
  bool newReading = false;

  // 1) measure on a timer
  if (now - lastPing >= READ_MS) {
    lastPing = now;
    long raw = readDistanceCm();
    readings[readIdx] = raw;
    readIdx = (readIdx + 1) % FILTER_N;
    distance = medianN();
    newReading = true;

    totalReads++;
    if (raw >= NO_ECHO_CM) noEchoReads++;
    else lastValidMs = now;

    if (DEBUG_ROBOT) {
      Serial.printf("Distance: %ld cm (raw %ld)\n", distance, raw);
      if (totalReads % 20 == 0) Serial.printf(">> no-echo: %u/%u\n", noEchoReads, totalReads);
    }
  }

  // 2) fail-safe: no valid echo for too long = stop; resume when the sensor recovers
  if (FAILSAFE_ON && state == DRIVING) {
    if (!robotBlind && (now - lastValidMs > FAILSAFE_MS)) {
      robotBlind = true;
      drive(0, 0, 0);
      Serial.println("FAILSAFE: no valid echo - stopped");
    }
  }
  if (robotBlind) {
    if (lastValidMs >= lastPing && newReading) {
      robotBlind = false;
      Serial.println("FAILSAFE: sensor recovered");
      enterState(DRIVING);
    }
    return;
  }

  // 3) state machine
  unsigned long elapsed = now - stateStart;
  switch (state) {
    case DRIVING:   if (newReading && distance <= OBSTACLE_CM) enterState(STOPPING); break;
    case STOPPING:  if (elapsed >= STOP_MS)    enterState(REVERSING); break;
    case REVERSING: if (elapsed >= REVERSE_MS) enterState(PAUSING);   break;
    case PAUSING:   if (elapsed >= PAUSE_MS)   enterState(TURNING);   break;
    case TURNING:   if (elapsed >= TURN_MS)    enterState(SETTLING);  break;
    case SETTLING:  if (elapsed >= SETTLE_MS)  enterState(DRIVING);   break;
  }
}

// ======================= OLED DASHBOARD =======================
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledOk = false;
const unsigned long DISPLAY_INTERVAL_MS = 500;
unsigned long lastDisplay = 0;

void updateDisplay() {
  if (!oledOk) return;
  unsigned long now = millis();
  if (now - lastDisplay < DISPLAY_INTERVAL_MS) return;
  lastDisplay = now;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  display.printf("AIR %d %s\n", airRaw, airText());
  display.printf("WIN %s CUR %s\n", windowOpen ? "OPEN" : "SHUT", curtainClosed ? "SHUT" : "OPEN");

  if (envValid) display.printf("T%.1f H%.0f%% %s\n", envTemp, envHum, zoneName(envZone));
  else          display.println(dhtFails >= DHT_FAIL_LIMIT ? "T-- H-- NO DATA" : "T-- H--");

  display.printf("LIGHT %d\n", lightValue);

  if (!ROBOT_ENABLED)  display.println("ROBOT OFF");
  else if (robotBlind) display.printf("DIST %ldcm NO ECHO\n", distance);
  else                 display.printf("DIST %ldcm %s\n", distance, stateName(state));

  if (vitalsState == 1 || vitalsState == 2)
    display.printf("HR%d SpO2 %d %s\n", shownHr, shownSp, vitalsState == 1 ? "OK" : "BAD");
  else if (vitalsState == 3) display.println("VITALS NO SENSOR");
  else                       display.println("VITALS --");

  display.display();
}

// ======================= SERIAL SUMMARY =======================
void printStatus() {
  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint < 2000) return;
  lastPrint = now;

  Serial.printf("[STATUS] T=%.1f H=%.0f %s fan=%s | air=%d %s win=%s | light=%d cur=%s | dist=%ld %s | vitals=%d\n",
                envTemp, envHum, zoneName(envZone), fanOn ? "ON" : "OFF",
                airRaw, airText(), windowOpen ? "OPEN" : "CLOSED",
                lightValue, curtainClosed ? "CLOSED" : "OPEN",
                distance, ROBOT_ENABLED ? (robotBlind ? "NOECHO" : stateName(state)) : "OFF",
                vitalsState);
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);

  // everything dark / off first
  pinMode(SR_DATA, OUTPUT);
  pinMode(SR_CLOCK, OUTPUT);
  pinMode(SR_LATCH, OUTPUT);
  flushLeds();
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);
  buzzerSetup();

  analogReadResolution(12);
  analogSetPinAttenuation(MQ_PIN, ADC_11db);
  analogSetPinAttenuation(LDR_PIN, ADC_11db);

  // I2C bus shared by OLED and MAX30102
  Wire.begin(SDA_PIN, SCL_PIN);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Nursery system");
    display.println("starting...");
    display.display();
  } else {
    Serial.println("OLED not found (continuing without display)");
  }

  // servos + motor PWM share ESP32Servo's LEDC allocator
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  curtainServo.setPeriodHertz(50);
  curtainServo.attach(CURTAIN_SERVO_PIN, 500, 2400);
  curtainServo.write(CURTAIN_OPEN);

  windowServo.setPeriodHertz(50);
  windowServo.attach(WINDOW_SERVO_PIN, 500, 2400);
  windowServo.write(WINDOW_CLOSED_ANGLE);

  dht.begin();
  vitalsSetup();
  robotSetup();            // last: it blocks ~1.3 s while the distance filter fills

  Serial.println("Nursery system ready");
}

void loop() {
  updateRobot();           // first, so obstacles are handled with minimum delay
  updateVitals();
  updateAirQuality();
  updateLight();
  updateEnvironment();

  updateBuzzer();
  flushLeds();
  updateDisplay();
  printStatus();
}
