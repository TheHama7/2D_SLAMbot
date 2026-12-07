#include <Arduino.h>
#include "IMU.h"
#include "MotorPID.h"

// =====================================================================
//  SLAM bot ESP32 firmware: closed-loop wheel speed control + odometry/IMU
//
//  Serial protocol (115200 baud, one command per line):
//    <rpmL>,<rpmR>          target wheel speeds in RPM (sent by esp32_bridge_node) -> PID mode
//    PWM,<pwmL>,<pwmR>      open-loop PWM -255..255, bypasses the PID (calibration/testing)
//    PID,<kp>,<ki>,<kd>,<kff>  set gains for both wheels at runtime (no reflash needed)
//    RAMP,<rpm_per_s>       set the acceleration limit
//    TUNE,<0|1>             stream TUNE,<tgtL>,<measL>,<pwmL>,<tgtR>,<measR>,<pwmR> at 50 Hz
//  Output (~100 Hz):
//    ODOM,<dA_mm>,<dB_mm>,ax,ay,az,gx,gy,gz,yaw
//  Failsafe: no valid command for CMD_TIMEOUT_MS -> both wheels ramp to 0.
//  Motor A = left wheel, Motor B = right wheel (same order as the bridge sends).
// =====================================================================

// --- IMU Variables ---
EulerAngles stAngles;
IMU_ST_SENSOR_DATA_FLOAT stGyroRawData;
IMU_ST_SENSOR_DATA_FLOAT stAccelRawData;
IMU_ST_SENSOR_DATA stMagnRawData;

// --- --- --- Encoder Part --- --- ---
// Encoder A pin definition
const uint16_t AENCA = 35;        // Encoder A input A_C2(B)
const uint16_t AENCB = 34;        // Encoder A input A_C1(A)

// Encoder B pin definition
const uint16_t BENCB = 16;        // Encoder B input B_C2(B)
const uint16_t BENCA = 27;        // Encoder B input B_C1(A)

// Cumulative tick counters: only ever incremented/decremented by the ISRs, never reset.
// Odometry and the speed controller each keep their own "last seen" copy and use the
// difference, so they can run at different rates without stealing ticks from each other.
volatile long A_ticks_total = 0;
volatile long B_ticks_total = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// Motor/Encoder constants
const double reduction_ratio = 42;
const int ppr_num = 11;
const double shaft_ppr = reduction_ratio * ppr_num;   // ticks per wheel revolution (one edge, one channel)

const float WHEEL_DIAMETER_MM = 85.0;
const float WHEEL_CIRCUMFERENCE_MM = PI * WHEEL_DIAMETER_MM;
const float MM_PER_TICK = WHEEL_CIRCUMFERENCE_MM / shaft_ppr;
const float TRACK_WIDTH_MM = 150.0;   // distance between the wheel centres (used on the RPi side)

void IRAM_ATTR B_wheel_pulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(BENCA)) B_ticks_total++;
  else                    B_ticks_total--;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR A_wheel_pulse() {
  portENTER_CRITICAL_ISR(&encoderMux);
  if (digitalRead(AENCA)) A_ticks_total++;
  else                    A_ticks_total--;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void readTicks(long &a, long &b) {
  portENTER_CRITICAL(&encoderMux);
  a = A_ticks_total;
  b = B_ticks_total;
  portEXIT_CRITICAL(&encoderMux);
}
// --- --- --- End Encoder Part --- --- ---


// The following defines the ESP32 pins used to control the TB6612
// Motor A
const uint16_t PWMA = 25;         // Motor A PWM control  Orange
const uint16_t AIN2 = 17;         // Motor A input 2      Brown
const uint16_t AIN1 = 21;         // Motor A input 1      Green

// Motor B
const uint16_t BIN1 = 22;        // Motor B input 1       Yellow
const uint16_t BIN2 = 23;        // Motor B input 2       Purple
const uint16_t PWMB = 26;        // Motor B PWM control   White

// PWM frequency of pins used for PWM outputs
int freq = 100000;

// Define PWM channel
int channel_A = 5;
int channel_B = 6;

// Define PWM accuracy, when it is 8, and PWM value is 0-255
const uint16_t ANALOG_WRITE_BITS = 8;
const uint16_t MAX_PWM = (1 << ANALOG_WRITE_BITS) - 1; // 255
// Deadband: below roughly this PWM the motors don't turn. The PID adds it on top of its output.
const float DEADBAND_PWM = 40.0;

// --- Control loop settings ---
const unsigned long CONTROL_PERIOD_US = 20000;   // 50 Hz speed loop
const unsigned long ODOM_PERIOD_US    = 10000;   // 100 Hz ODOM/IMU packets
const unsigned long CMD_TIMEOUT_MS    = 500;     // failsafe: stop if the RPi goes quiet
const unsigned long SERIAL_LINE_TIMEOUT_MS = 5;  // never block the loop long on a partial line

MotorPID pidA, pidB;
bool openLoop = false;          // true after a PWM,... command until the next RPM command
float openLoopPwmA = 0, openLoopPwmB = 0;
bool tuneStream = false;
unsigned long lastCmdMs = 0;

// --- Function Prototypes ---
void channel_A_Ctrl(float pwmInputA);
void channel_B_Ctrl(float pwmInputB);
void processSerialInput();
// ---------------------------

void setup(){
  Serial.begin(115200);
  Serial.setTimeout(SERIAL_LINE_TIMEOUT_MS);

  // --- Encoders ---
  pinMode(BENCB , INPUT_PULLUP);
  pinMode(BENCA , INPUT_PULLUP);
  pinMode(AENCB , INPUT_PULLUP);
  pinMode(AENCA , INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BENCB), B_wheel_pulse, RISING);
  attachInterrupt(digitalPinToInterrupt(AENCB), A_wheel_pulse, RISING);

  // --- Motors (TB6612FNG) ---
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  ledcSetup(channel_A, freq, ANALOG_WRITE_BITS);
  ledcAttachPin(PWMA, channel_A);
  ledcSetup(channel_B, freq, ANALOG_WRITE_BITS);
  ledcAttachPin(PWMB, channel_B);

  // Motors off at start-up
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);

  // --- Speed controllers ---
  pidA.maxPwm = MAX_PWM;  pidA.minPwm = DEADBAND_PWM;
  pidB.maxPwm = MAX_PWM;  pidB.minPwm = DEADBAND_PWM;

  // --- IMU ---
  imuInit();

  lastCmdMs = millis();
}


// Motor A control: signed PWM, -255..255 (deadband handled by the PID)
void channel_A_Ctrl(float pwmInputA){
  int pwmIntA = round(pwmInputA);

  if(pwmIntA == 0){
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    ledcWrite(channel_A, 0);
    return;
  }
  if(pwmIntA > 0){ // Forward
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    ledcWrite(channel_A, constrain(pwmIntA, 0, MAX_PWM));
  }
  else{ // Reverse
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    ledcWrite(channel_A, constrain(abs(pwmIntA), 0, MAX_PWM));
  }
}

// Motor B control: signed PWM, -255..255
void channel_B_Ctrl(float pwmInputB){
  int pwmIntB = round(pwmInputB);

  if(pwmIntB == 0){
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    ledcWrite(channel_B, 0);
    return;
  }
  if(pwmIntB > 0){ // Forward
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    ledcWrite(channel_B, constrain(pwmIntB, 0, MAX_PWM));
  }
  else{ // Reverse
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    ledcWrite(channel_B, constrain(abs(pwmIntB), 0, MAX_PWM));
  }
}

// Split "x,y,z" into up to maxN floats. Returns how many were parsed.
int parseFloats(const String &s, float *out, int maxN) {
  int n = 0, start = 0;
  while (n < maxN && start <= (int)s.length()) {
    int comma = s.indexOf(',', start);
    String tok = (comma == -1) ? s.substring(start) : s.substring(start, comma);
    tok.trim();
    if (tok.length() == 0) break;
    out[n++] = tok.toFloat();
    if (comma == -1) break;
    start = comma + 1;
  }
  return n;
}

void processSerialInput() {
  while (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) continue;
    float v[4];

    if (input.startsWith("PWM,")) {                 // open-loop, for calibration
      if (parseFloats(input.substring(4), v, 2) == 2) {
        openLoop = true;
        openLoopPwmA = constrain(v[0], -(float)MAX_PWM, (float)MAX_PWM);
        openLoopPwmB = constrain(v[1], -(float)MAX_PWM, (float)MAX_PWM);
        lastCmdMs = millis();
      }
    } else if (input.startsWith("PID,")) {          // runtime tuning
      if (parseFloats(input.substring(4), v, 4) == 4) {
        PIDGains g; g.kp = v[0]; g.ki = v[1]; g.kd = v[2]; g.kff = v[3];
        pidA.g = g; pidB.g = g;
        Serial.printf("INFO,PID kp=%.3f ki=%.3f kd=%.3f kff=%.3f\n", g.kp, g.ki, g.kd, g.kff);
      }
    } else if (input.startsWith("RAMP,")) {
      if (parseFloats(input.substring(5), v, 1) == 1 && v[0] > 0) {
        pidA.maxAccelRpmPerS = v[0]; pidB.maxAccelRpmPerS = v[0];
        Serial.printf("INFO,RAMP %.1f rpm/s\n", v[0]);
      }
    } else if (input.startsWith("TUNE,")) {
      tuneStream = input.substring(5).toInt() != 0;
    } else if (parseFloats(input, v, 2) == 2) {     // "<rpmL>,<rpmR>"
      if (openLoop) { openLoop = false; pidA.reset(); pidB.reset(); }
      pidA.setCommand(v[0]);
      pidB.setCommand(v[1]);
      lastCmdMs = millis();
    }
  }
}

void loop(){
  processSerialInput();

  // Failsafe: RPi stopped talking -> ramp to standstill (and leave open-loop mode)
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    if (openLoop) { openLoop = false; pidA.reset(); pidB.reset(); }
    pidA.setCommand(0);
    pidB.setCommand(0);
  }

  unsigned long nowUs = micros();

  // --- 50 Hz wheel speed control ---
  static unsigned long lastCtrlUs = nowUs;
  static long ctrlLastA = 0, ctrlLastB = 0;
  if (nowUs - lastCtrlUs >= CONTROL_PERIOD_US) {
    float dt = (nowUs - lastCtrlUs) * 1e-6f;
    lastCtrlUs = nowUs;

    long a, b;
    readTicks(a, b);
    long dTa = a - ctrlLastA, dTb = b - ctrlLastB;
    ctrlLastA = a; ctrlLastB = b;

    float rpmA = (dTa / shaft_ppr) / dt * 60.0f;
    float rpmB = (dTb / shaft_ppr) / dt * 60.0f;

    float pwmA, pwmB;
    if (openLoop) {
      pwmA = openLoopPwmA; pwmB = openLoopPwmB;
      pidA.measured = rpmA; pidB.measured = rpmB;   // so TUNE still shows the speed
    } else {
      pwmA = pidA.update(rpmA, dt);
      pwmB = pidB.update(rpmB, dt);
    }
    channel_A_Ctrl(pwmA);
    channel_B_Ctrl(pwmB);

    if (tuneStream) {
      Serial.printf("TUNE,%.1f,%.1f,%.0f,%.1f,%.1f,%.0f\n",
                    pidA.target, pidA.measured, pwmA, pidB.target, pidB.measured, pwmB);
    }
  }

  // --- 100 Hz odometry + IMU packet ---
  static unsigned long lastOdomUs = nowUs;
  static long odomLastA = 0, odomLastB = 0;
  if (nowUs - lastOdomUs >= ODOM_PERIOD_US) {
    lastOdomUs = nowUs;

    imuDataGet(&stAngles, &stGyroRawData, &stAccelRawData, &stMagnRawData);

    long a, b;
    readTicks(a, b);
    float dA_mm = (float)(a - odomLastA) * MM_PER_TICK;
    float dB_mm = (float)(b - odomLastB) * MM_PER_TICK;
    odomLastA = a; odomLastB = b;

    // Format: ODOM,<delta_dist_A_mm>,<delta_dist_B_mm>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<yaw>
    Serial.printf("ODOM,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                  dA_mm, dB_mm,
                  stAccelRawData.X, stAccelRawData.Y, stAccelRawData.Z,
                  stGyroRawData.X, stGyroRawData.Y, stGyroRawData.Z,
                  stAngles.yaw);
  }
}
