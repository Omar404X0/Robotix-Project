// Obstacle avoidance robot: ESP32 + HC-SR04 + L298N (non-blocking, millis() version)
// No delay() in loop(): the sensor keeps being read while the robot moves,
// so more sensors (DHT22, OLED, ...) can be added later as extra timed blocks.
//
// All L298N modules share the same control pins (25, 26, 27, 32, 33, 13).
//
// v4: median of 5 instead of 3 (medianN, FILTER_N).
// v3 changes:
//  - Fail-safe: if there is no valid echo for FAILSAFE_MS while driving, the robot stops
//    and resumes by itself when a valid echo comes back.
//  - No-echo counter in the Serial output, to diagnose the 400 cm bursts
//    (test: SPEED = 0, obstacle at 100 cm, run ~30 s, read the "no-echo" summary).

#define TRIG_PIN 5
#define ECHO_PIN 18   // through the 10k + 10k/10k divider (5V -> 3.3V)

#define ENA 25        // PWM speed, left  (remove the ENA jumper on the module)
#define IN1 26
#define IN2 27
#define IN3 32
#define IN4 33
#define ENB 13        // PWM speed, right (remove the ENB jumper on the module)

// ---------- settings ----------
const int OBSTACLE_CM = 30;    // closer than this = obstacle
const int SPEED       = 200;   // 0-255 (forward). Set to 0 for the "motor noise" test
const int TURN_SPEED  = 180;   // 0-255 (reverse / spin)

const unsigned long READ_MS    = 150;   // how often to measure distance (HC-SR04 needs >= ~60 ms between pings). Try 250 if the simulator is slow
const unsigned long STOP_MS    = 200;   // stop before reversing
const unsigned long REVERSE_MS = 600;   // back up time
const unsigned long PAUSE_MS   = 100;   // stop before turning
const unsigned long TURN_MS    = 800;   // spin time
const unsigned long SETTLE_MS  = 100;   // stop after turning, then measure again

// Fail-safe: no valid echo for this long while driving = stop (never drive blind)
const bool          FAILSAFE_ON = true; // NOTE: open space with nothing within 4 m also gives "no echo" and will stop the robot
const unsigned long FAILSAFE_MS = 1000;
const long          NO_ECHO_CM  = 400;  // value returned when there is no echo

// ---------- state machine variables (must be declared before the functions) ----------
enum State { DRIVING, STOPPING, REVERSING, PAUSING, TURNING, SETTLING };
State state = DRIVING;
unsigned long stateStart = 0;
unsigned long lastRead = 0;
const int FILTER_N = 5;       // median of the last 5 readings (ignores up to 2 bad ones in a row)
long distance = 400;          // filtered distance (median of the last FILTER_N readings)
long readings[FILTER_N] = {400, 400, 400, 400, 400};
int readIdx = 0;

// fail-safe + diagnostics
unsigned long lastValidMs = 0;   // last time a real echo was received
bool blind = false;              // true while stopped by the fail-safe
unsigned int totalReads = 0;     // readings since boot (diagnostics)
unsigned int noEchoReads = 0;    // of those, how many were "no echo"

// ---------- PWM setup that works on ESP32 Arduino core 2.x and 3.x ----------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmSetup() { ledcAttach(ENA, 1000, 8); ledcAttach(ENB, 1000, 8); }
  void pwmWrite(int pin, int v) { ledcWrite(pin, v); }
#else
  void pwmSetup() {
    ledcSetup(0, 1000, 8); ledcAttachPin(ENA, 0);
    ledcSetup(1, 1000, 8); ledcAttachPin(ENB, 1);
  }
  void pwmWrite(int pin, int v) { ledcWrite(pin == ENA ? 0 : 1, v); }
#endif

// dir: 1 = forward, -1 = reverse, 0 = stop
void setMotor(int inA, int inB, int en, int dir, int speed) {
  digitalWrite(inA, dir > 0 ? HIGH : LOW);
  digitalWrite(inB, dir < 0 ? HIGH : LOW);
  pwmWrite(en, dir == 0 ? 0 : speed);
}

void drive(int left, int right, int speed) {
  setMotor(IN1, IN2, ENA, left,  speed);
  setMotor(IN3, IN4, ENB, right, speed);
}

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);  // 30 ms timeout
  if (duration == 0) return NO_ECHO_CM;            // nothing detected
  return duration * 0.0343 / 2;
}

// median of FILTER_N: ignores odd readings (like stray 400s)
long medianN() {
  long tmp[FILTER_N];
  for (int i = 0; i < FILTER_N; i++) tmp[i] = readings[i];
  for (int i = 1; i < FILTER_N; i++) {          // small insertion sort
    long key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = key;
  }
  return tmp[FILTER_N / 2];                     // middle value
}

// ---------- state machine ----------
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
                    drive(1, -1, TURN_SPEED); break;   // spin: left forward, right backward
    case SETTLING:  drive(0, 0, 0); break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pwmSetup();
  drive(0, 0, 0);

  delay(500);            // let the sensor settle after power-up
  readDistanceCm();      // throw away the first (unreliable) reading
  for (int i = 0; i < FILTER_N; i++) {   // fill the filter with real readings
    readings[i] = readDistanceCm();
    delay(150);
  }
  distance = medianN();

  lastRead = millis();
  lastValidMs = millis();   // start the fail-safe timer now, so it does not trip at boot
  enterState(DRIVING);
}

void loop() {
  unsigned long now = millis();
  bool newReading = false;

  // 1) measure distance on a timer (never blocks for long)
  if (now - lastRead >= READ_MS) {
    lastRead = now;
    long raw = readDistanceCm();
    readings[readIdx] = raw;
    readIdx = (readIdx + 1) % FILTER_N;
    distance = medianN();
    newReading = true;

    // diagnostics + fail-safe bookkeeping (uses the RAW value, not the median)
    totalReads++;
    if (raw >= NO_ECHO_CM) noEchoReads++;
    else lastValidMs = now;

    Serial.print("Distance: ");
    Serial.print(distance);
    Serial.print(" cm (raw ");
    Serial.print(raw);
    Serial.println(")");

    if (totalReads % 20 == 0) {   // summary every 20 readings (~3 s at 150 ms)
      Serial.print(">> no-echo: ");
      Serial.print(noEchoReads);
      Serial.print("/");
      Serial.println(totalReads);
    }
  }

  // 2) fail-safe: no valid echo for too long = stop, resume when the sensor recovers
  if (FAILSAFE_ON && state == DRIVING) {
    if (!blind && (now - lastValidMs > FAILSAFE_MS)) {
      blind = true;
      drive(0, 0, 0);
      Serial.println("FAILSAFE: no valid echo - stopped");
    }
  }
  if (blind) {
    if (lastValidMs >= lastRead && newReading) {   // a valid echo just arrived
      blind = false;
      Serial.println("FAILSAFE: sensor recovered");
      enterState(DRIVING);
    }
    return;   // stay stopped, skip the state machine
  }

  // 3) state machine: decide what the motors do
  unsigned long elapsed = now - stateStart;
  switch (state) {
    case DRIVING:
      if (newReading && distance <= OBSTACLE_CM) enterState(STOPPING);
      break;
    case STOPPING:
      if (elapsed >= STOP_MS)    enterState(REVERSING);
      break;
    case REVERSING:
      if (elapsed >= REVERSE_MS) enterState(PAUSING);
      break;
    case PAUSING:
      if (elapsed >= PAUSE_MS)   enterState(TURNING);
      break;
    case TURNING:
      if (elapsed >= TURN_MS)    enterState(SETTLING);
      break;
    case SETTLING:
      if (elapsed >= SETTLE_MS)  enterState(DRIVING);
      break;
  }

  // 4) later: add other sensors here, each on its own timer
  //    (e.g. DHT22 every 2 s, OLED every 500 ms)
}
