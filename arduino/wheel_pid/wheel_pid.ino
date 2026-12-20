// wheel_pid.ino (v3) - Team A warehouse robot: wheel speed PID + encoder feedback
//                       + battery voltage (A0 divider) + Arduino 5V rail (internal 1.1 V reference)
// Link: HC-05 on D0/D1 at 57600 (same as USB Serial). Pull D0 wire before uploading!
//
// Battery divider: L298N 12V screw (battery +) -> 10k -> A0 -> 1k -> 1k -> L298N GND screw   (ratio 6, max ~30 V)
//
// Commands (end each with Enter / '\n'):
//   V vl vr     target wheel speeds in m/s (e.g. V 0.15 0.15). Stops after 0.5 s
//               unless repeated - the ROS node resends it 10x per second.
//   M vl vr     same, but HOLDS until S (for manual testing from nc / phone)
//   S           stop
//   G kp ki kff pmin   set gains live (e.g. G 250 500 450 60)
//   R           reset encoder counts
//   D           toggle debug lines (human readable, 5 Hz)
//   Q           toggle the fast E lines (turn them off to read DBG lines in the Serial Monitor)
//   B           print battery + 5V rail once (human readable)
// Robot sends 20x per second:
//   E <countL> <countR> <speedL> <speedR> <targetL> <targetR> <pwmL> <pwmR> <vbat> <vcc>
//   counts signed, speeds m/s (signed), pwm -255..255, vbat = battery V, vcc = Arduino 5V rail V

const long BAUD = 57600;

// ---- pins (same as motor test) ----
const int ENA = 5, IN1 = 7, IN2 = 8;    // left motor
const int ENB = 6, IN3 = 9, IN4 = 10;   // right motor
const int ENC_L = 2, ENC_R = 3;         // LM393 speed sensors (D0 pin)
const int VBAT_PIN = A0;                // battery divider middle point
const float VBAT_RATIO = 6.0;           // (10k + 2k) / 2k. Calibrate: VBAT_RATIO * (multimeter V / printed V)
const bool INVERT_L = false;            // flip if a wheel spins backward on "V 0.1 0.1"
const bool INVERT_R = false;

// ---- robot geometry ----
const float M_PER_COUNT = 3.14159265 * 0.065 / 20.0;   // 65 mm wheel, 20-slot disc = 10.2 mm

// ---- control settings ----
const int MAX_PWM = 255;                  // 6xAA: full range is fine. 12 V supply: lower to 130
const float MAX_SPEED = 0.5;              // m/s per wheel, hard limit
const unsigned long LOOP_MS = 50;         // 20 Hz control loop
const unsigned long CMD_TIMEOUT_MS = 500; // stop if no V command for 0.5 s
const unsigned long STOPPED_US = 300000;  // no pulse for 0.3 s => wheel speed = 0
const unsigned long MIN_GAP_US = 1000;    // ignore sensor bounce

float KP = 250;      // PWM per (m/s) of error
float KI = 500;      // PWM per (m/s * s)
float KFF = 350;     // feed-forward PWM per m/s
float PWM_MIN = 40;  // PWM needed just to start turning

// ---- encoder ISR data ----
volatile unsigned long lastPulseL = 0, lastPulseR = 0, periodL = 0, periodR = 0;
volatile unsigned long pulsesL = 0, pulsesR = 0;

void isrL() {
  unsigned long t = micros(), d = t - lastPulseL;
  if (d < MIN_GAP_US) return;
  periodL = d; lastPulseL = t; pulsesL++;
}
void isrR() {
  unsigned long t = micros(), d = t - lastPulseR;
  if (d < MIN_GAP_US) return;
  periodR = d; lastPulseR = t; pulsesR++;
}

struct Wheel {
  float target = 0;     // m/s, signed
  float meas = 0;       // m/s, unsigned (sensor can't tell direction)
  float integ = 0;
  int dir = 1;          // +1 forward, -1 backward (taken from the command)
  long count = 0;       // signed total counts
  unsigned long lastPulses = 0;
  int pwm = 0;          // signed
};
Wheel L, R;

// Declared here so the Arduino IDE doesn't put its own versions above "struct Wheel"
void readEncoder(Wheel &w, unsigned long pulses, unsigned long period, unsigned long lastPulse);
void control(Wheel &w, float dt);

float vbat = 0, vcc = 5.0;   // filtered battery voltage and 5V rail

unsigned long lastLoop = 0, lastCmd = 0;
bool holdCmd = false, debug = false, quiet = false;
int debugDiv = 0;
char buf[48];
byte bufLen = 0;

void setMotor(int pwm, int en, int a, int b, bool inv) {
  if (inv) pwm = -pwm;
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  if (pwm > 0)      { digitalWrite(a, HIGH); digitalWrite(b, LOW);  }
  else if (pwm < 0) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); }
  else              { digitalWrite(a, LOW);  digitalWrite(b, LOW);  }
  analogWrite(en, abs(pwm));
}

void readEncoder(Wheel &w, unsigned long pulses, unsigned long period, unsigned long lastPulse) {
  unsigned long newPulses = pulses - w.lastPulses;
  w.lastPulses = pulses;
  w.count += (long)newPulses * w.dir;

  float v = 0;
  if (period > 0 && (micros() - lastPulse) < STOPPED_US)
    v = M_PER_COUNT / (period * 1e-6);
  w.meas = 0.6 * v + 0.4 * w.meas;     // light smoothing
}

void control(Wheel &w, float dt) {
  if (w.target > 0.005) w.dir = 1;
  else if (w.target < -0.005) w.dir = -1;

  float tgt = fabs(w.target);
  if (tgt < 0.01) { w.integ = 0; w.pwm = 0; return; }

  float e = tgt - w.meas;
  w.integ += e * dt;
  w.integ = constrain(w.integ, -0.3, 0.3);

  float u = PWM_MIN + KFF * tgt + KP * e + KI * w.integ;
  if (u > MAX_PWM) { u = MAX_PWM; if (e > 0) w.integ -= e * dt; }   // anti-windup
  if (u < 0) u = 0;
  w.pwm = (int)u * w.dir;
}

// Arduino supply (5V rail) from the internal 1.1 V bandgap. analogRead() uses the 5V rail as its
// reference, so if the rail sags the A0 reading is wrong - we correct it with this value.
float readVcc() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);   // AVcc ref, measure 1.1 V bandgap
  delayMicroseconds(400);
  ADCSRA |= _BV(ADSC); while (bit_is_set(ADCSRA, ADSC));    // throw away first conversion
  ADCSRA |= _BV(ADSC); while (bit_is_set(ADCSRA, ADSC));
  int raw = ADCL; raw |= ADCH << 8;
  if (raw <= 0) return 5.0;
  return 1.1 * 1023.0 / raw;
}

void readPower() {
  float v = readVcc();
  analogRead(VBAT_PIN);                       // dummy read after switching the ADC input
  long sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(VBAT_PIN);
  float b = (sum / 4.0) / 1023.0 * v * VBAT_RATIO;
  if (vbat == 0) { vbat = b; vcc = v; }       // first reading
  vbat = 0.7 * vbat + 0.3 * b;                // light smoothing
  vcc = 0.7 * vcc + 0.3 * v;
}

void stopAll() {
  L.target = R.target = 0;
  L.integ = R.integ = 0;
  holdCmd = false;
}

void handleLine(char *line) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;
  char c = toupper(cmd[0]);

  if (c == 'V' || c == 'M') {
    char *a = strtok(NULL, " "), *b = strtok(NULL, " ");
    if (!a || !b) return;
    L.target = constrain(atof(a), -MAX_SPEED, MAX_SPEED);
    R.target = constrain(atof(b), -MAX_SPEED, MAX_SPEED);
    holdCmd = (c == 'M');
    lastCmd = millis();
  } else if (c == 'S') {
    stopAll();
  } else if (c == 'G') {
    char *p[4];
    for (int i = 0; i < 4; i++) p[i] = strtok(NULL, " ");
    if (p[0]) KP = atof(p[0]);
    if (p[1]) KI = atof(p[1]);
    if (p[2]) KFF = atof(p[2]);
    if (p[3]) PWM_MIN = atof(p[3]);
    Serial.print(F("GAINS ")); Serial.print(KP); Serial.print(' ');
    Serial.print(KI); Serial.print(' '); Serial.print(KFF); Serial.print(' ');
    Serial.println(PWM_MIN);
  } else if (c == 'R') {
    L.count = R.count = 0;
  } else if (c == 'D') {
    debug = !debug;
  } else if (c == 'Q') {
    quiet = !quiet;
  } else if (c == 'B') {
    Serial.print(F("POWER battery ")); Serial.print(vbat, 2);
    Serial.print(F(" V  arduino5V ")); Serial.print(vcc, 2); Serial.println(F(" V"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[bufLen] = 0;
      if (bufLen) handleLine(buf);
      bufLen = 0;
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  setMotor(0, ENA, IN1, IN2, INVERT_L);
  setMotor(0, ENB, IN3, IN4, INVERT_R);

  pinMode(ENC_L, INPUT_PULLUP);
  pinMode(ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);

  Serial.begin(BAUD);
  readPower();
  Serial.print(F("READY wheel_pid v3  battery ")); Serial.print(vbat, 2);
  Serial.print(F(" V  arduino5V ")); Serial.println(vcc, 2);
  lastLoop = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();
  if (now - lastLoop < LOOP_MS) return;
  float dt = (now - lastLoop) / 1000.0;
  lastLoop = now;

  // safety: stop if commands stopped arriving (Bluetooth dropped, ROS closed)
  if (!holdCmd && now - lastCmd > CMD_TIMEOUT_MS) { L.target = R.target = 0; }

  noInterrupts();
  unsigned long pL = pulsesL, pR = pulsesR, perL = periodL, perR = periodR;
  unsigned long lpL = lastPulseL, lpR = lastPulseR;
  interrupts();
  readEncoder(L, pL, perL, lpL);
  readEncoder(R, pR, perR, lpR);

  readPower();
  control(L, dt);
  control(R, dt);
  setMotor(L.pwm, ENA, IN1, IN2, INVERT_L);
  setMotor(R.pwm, ENB, IN3, IN4, INVERT_R);

  // feedback to the laptop
  if (!quiet) {
  Serial.print('E'); Serial.print(' ');
  Serial.print(L.count); Serial.print(' ');
  Serial.print(R.count); Serial.print(' ');
  Serial.print(L.meas * L.dir, 3); Serial.print(' ');
  Serial.print(R.meas * R.dir, 3); Serial.print(' ');
  Serial.print(L.target, 3); Serial.print(' ');
  Serial.print(R.target, 3); Serial.print(' ');
  Serial.print(L.pwm); Serial.print(' ');
  Serial.print(R.pwm); Serial.print(' ');
  Serial.print(vbat, 2); Serial.print(' ');
  Serial.println(vcc, 2);
  }

  if (debug && ++debugDiv >= 4) {   // 5 Hz human-readable line
    debugDiv = 0;
    Serial.print(F("DBG target ")); Serial.print(L.target, 2); Serial.print('/'); Serial.print(R.target, 2);
    Serial.print(F("  speed ")); Serial.print(L.meas, 2); Serial.print('/'); Serial.print(R.meas, 2);
    Serial.print(F("  pwm ")); Serial.print(L.pwm); Serial.print('/'); Serial.print(R.pwm);
    Serial.print(F("  bat ")); Serial.print(vbat, 2); Serial.print(F(" V  5V ")); Serial.println(vcc, 2);
  }
}
