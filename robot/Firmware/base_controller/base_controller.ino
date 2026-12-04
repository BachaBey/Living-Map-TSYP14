// Living Map - base controller (ESP32 + 2x BTS7960 + 2x 25GA-370 with Hall encoders)
// The Raspberry Pi sends track speed targets over the USB serial link, the ESP32 runs one PID
// speed loop per track and streams the encoder counts back for odometry.
//
// Protocol (ASCII lines, 115200 baud, '\n' or '\r' ends a line):
//   Pi -> ESP32   V <left_mm_s> <right_mm_s>   target speed of each track (signed, mm/s)
//                 W <pwm_left> <pwm_right>     open-loop PWM -255..255 (calibration only)
//                 K <pwm> <cycle_ms> <min_on_ms> <full_mm_s>  turning-in-place pulses (tuning)
//                 B                            deposit the next beacon (rack +0.5 turn; every 2nd: back 1 turn)
//                 N [count]                    report / set the deposited-beacon count (N 0 = magazine reloaded)
//                 M <steps>                    jog the beacon rack (+ push / - pull, 2048 steps = 1 turn)
//                 S                            stop now
//                 R                            reset encoder counts
//                 G                            recalibrate the gyro bias (robot must be still)
//                 T <tx> <ty> <ver> <128 hex>  map tile -> MAP_TILE frame on the beacon network
//                 P <x_cm> <y_cm> <yaw_cdeg> <t_s>  Writer pose -> POSE frame on the beacon network
//                 L <mac> <seq> <t_s> <event_type> <value> <prims hex>  load the EVENT_BEACON frame into
//                                              the beacon with this MAC (12 hex), before it is dropped
//                 H <battery %>                battery level sent in the 10 s heartbeat
//                 D [seq]                      Executor: mission done (STATUS_UPDATE 0x03)
//   ESP32 -> Pi   E <t_ms> <enc_left> <enc_right> <vel_left_mm_s> <vel_right_mm_s>   at 50 Hz
//                 I <t_ms> <gx> <gy> <gz> <ax> <ay> <az>   at 50 Hz, gyro in mrad/s, accel in mm/s^2
//                 # <text>                     status messages (IMU, deposit, "# load ok <mac>" / "# load failed")
//                 O <mission_code> <target>    GO_TRIGGER for this robot (or for all robots)
//                 F <rssi> <sender mac> <hex>  EVENT_BEACON frame heard (beacon rebroadcast or PEB brief)
//                 Q <rssi> <sender mac>        signal strength of another frame heard (max 5 per s)
// The motors stop if no V command arrives for CMD_TIMEOUT_MS (Pi crashed, cable pulled).
//
// Calibrate COUNTS_PER_METER_LEFT/RIGHT: in RaspberryPi/serial_drive.py press 'z', push the robot
// exactly 1 m forward by hand and read enc L and R.
//
// IMU: GY-521 (MPU-6050) on I2C, SDA 21, SCL 22, AD0 to GND. Mounted flat, chip Z axis up.
// The gyro bias is measured during the first 2 s after boot: keep the robot still.
//
// Beacon network: frames of docs/protocol/frame-format.md, built with the shared lm_frame.h (see the
// "Beacon network" section below). Build with -DROBOT_ID: 0x01 Writer, 0x80.. Executors.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <lm_frame.h>   // shared frame format: firmware/shared/living_map_protocol

// ---- BTS7960 pins (same ESP32 pins the L298N used: ENA->EN, IN1/IN3->RPWM, IN2/IN4->LPWM) ----
// Each driver: R_EN and L_EN joined on one pin, RPWM = forward PWM, LPWM = reverse PWM, VCC on 3.3 V.
const int EN_L   = 25;
const int RPWM_L = 26;
const int LPWM_L = 27;
const int EN_R   = 14;
const int RPWM_R = 33;
const int LPWM_R = 32;

// ---- Encoder pins ----
// BTS7960 rewiring (2026-12-03): the encoder read by pins 16/17 belongs to the motor on 25/26/27
const int ENC_L_A = 16;
const int ENC_L_B = 17;
const int ENC_R_A = 18;
const int ENC_R_B = 19;

// Directions: a positive command must give positive counts on the same track (checked 2026-12-03)
const bool LEFT_MOTOR_INVERT  = false;
const bool RIGHT_MOTOR_INVERT = true;
const bool LEFT_ENC_INVERT    = false;
const bool RIGHT_ENC_INVERT   = true;

// ---- Robot constants (CALIBRATE) ----
const float COUNTS_PER_METER_LEFT  = 890.0;  // encoder counts per metre of track travel,
const float COUNTS_PER_METER_RIGHT = 831.0;  // measured 2026-11-07 with a 1 m hand push
const float MAX_SPEED_MM_S   = 400.0;   // highest track speed accepted from the Pi (mm/s)

// ---- Speed loop ----
const int PWM_FREQ = 20000;  // BTS7960: 20 kHz, above hearing
const int PWM_RES  = 8;
const unsigned long LOOP_MS = 20;         // 50 Hz
const unsigned long CMD_TIMEOUT_MS = 500;
// Feed-forward = deadband + slope (BTS7960 floor sweep 2026-12-03, assembled robot, 12 V):
//   straight: starts at PWM ~130, 150 -> ~25 cm/s, 170 -> ~37 cm/s of track  => ~5.5 mm/s per PWM
//   turning in place: nothing below 210; 210 turns left but not right; 220-240 turn both ways
const float KF = 0.18;                    // feed-forward: PWM per mm/s above the deadband
const float KP = 0.15;                    // PWM per mm/s of error
const float KI = 0.6;                     // PWM per (mm/s * s) of accumulated error
const float I_LIMIT = 150.0;              // max PWM contributed by the integral term (heavy robot)
const int PWM_MIN = 125;                  // straight-driving deadband (BTS7960)
// Once a track moves, much less PWM keeps it moving (PWM 125 from rest ran at ~230 mm/s):
// PWM_MIN only applies while the track is (nearly) stopped.
const int PWM_RUN_MIN = 85;
// Turning in place makes both tracks skid sideways: it needs PWM ~220-240 and then turns at one
// speed only (~60-95 deg/s), and a speed loop around it stalls and kicks ("turns in blocks").
// So turning in place is pulsed: both tracks at TURN_PWM for part of each TURN_CYCLE_MS, then
// stopped. The on-time follows the requested track speed (TURN_FULL_MM_S = always on); the pause
// in each cycle also gives SLAM still scans.
// Defaults; "K <pwm> <cycle_ms> <min_on_ms> <full_mm_s>" changes them until the next reset.
// Measured 2026-12-04 (charged battery, 2 s turns at the Nav2 rate): pulses were unreliable (one
// burst in two did not break the tracks free), continuous PWM 230 turned both ways (~78 deg/s),
// 215 and below stalled turning right. So the default is continuous (min on = cycle) at 235.
int TURN_PWM = 235;
unsigned long TURN_CYCLE_MS = 1000;
unsigned long TURN_MIN_ON_MS = 1000;  // = cycle: always on
float TURN_FULL_MM_S = 250.0;
const float MOVING_MM_S = 40.0;           // track counts as moving above this measured speed
const float VEL_FILTER = 0.5;             // low-pass on the measured speed, 0..1

// ---- Beacon deposit: 28BYJ-48 stepper on its ULN2003 board, the pinion pushes a rack ----
// Magazine cycle (calibrated by hand 2026-12-03): each beacon = the rack pushes DEPOSIT_TURNS
// further out; after every DEPOSITS_PER_RETRACT beacons it pulls back RETRACT_TURNS to its start.
//   beacon 1: +0.5   beacon 2: +0.5 then -1.0   beacon 3: +0.5   beacon 4: +0.5 then -1.0 ...
// The count is kept in flash (survives resets: the Pi resets the ESP32 on every connect).
// "B" deposits the next beacon, "N <count>" sets the count (N 0 after reloading the magazine with
// the rack at its start), "M <steps>" jogs the rack (calibration, + = out).
const int STEP_PINS[4] = {13, 23, 4, 5};  // ULN2003 IN1, IN2, IN3, IN4
const int STEPS_PER_TURN = 2048;          // full step, 1:64 gearbox
// The stepper is powered from the ESP32's 5V pin (USB from the Pi): two coils on, or holding the
// rack with the coils on, browned out the ESP32 (2026-12-03). So one coil at a time (wave drive,
// about half the current, ~70 % of the torque) and coils off whenever the rack is not moving:
// the 1:64 gearbox holds it. Set false for two-coil drive if the rack lacks force.
const bool STEP_WAVE = true;
const float DEPOSIT_TURNS = 0.5;          // rack push per beacon
const float RETRACT_TURNS = 1.0;          // pull back after DEPOSITS_PER_RETRACT beacons
const int DEPOSITS_PER_RETRACT = 2;
const bool DEPOSIT_INVERT = true;         // checked 2026-12-03: + steps pulled the rack in
const unsigned long STEP_US = 2500;       // 2.5 ms per step = ~12 rpm (the 28BYJ-48 skips above ~15)
const unsigned long DEPOSIT_PAUSE_MS = 300;

// ---- IMU (MPU-6050) ----
const int IMU_SDA = 21;
const int IMU_SCL = 22;
const uint8_t IMU_ADDR = 0x68;
const float GYRO_LSB_PER_RAD_S = 65.5 * 180.0 / PI;  // +-500 deg/s range
const float ACCEL_LSB_PER_M_S2 = 16384.0 / 9.80665;  // +-2 g range
const int GYRO_CAL_SAMPLES = 200;                     // 2 s at 100 Hz

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(int pin) { ledcAttach(pin, PWM_FREQ, PWM_RES); }
void pwmWrite(int pin, int duty) { ledcWrite(pin, duty); }
#else
int pwmChannel(int pin) {
  const int pins[] = {RPWM_L, LPWM_L, RPWM_R, LPWM_R};
  for (int c = 0; c < 4; c++) if (pins[c] == pin) return c;
  return 0;
}
void pwmAttach(int pin) {
  ledcSetup(pwmChannel(pin), PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, pwmChannel(pin));
}
void pwmWrite(int pin, int duty) { ledcWrite(pwmChannel(pin), duty); }
#endif

volatile long encLeft = 0;
volatile long encRight = 0;

void IRAM_ATTR isrLeft() {
  long step = (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) ? 1 : -1;
  encLeft += LEFT_ENC_INVERT ? -step : step;
}

void IRAM_ATTR isrRight() {
  long step = (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) ? 1 : -1;
  encRight += RIGHT_ENC_INVERT ? -step : step;
}

struct Track {
  int enPin, fwdPin, revPin;
  bool invert;
  float countsPerMeter;
  float target;    // mm/s
  float velocity;  // mm/s, filtered
  float integral;
  long lastCount;
};

Track left  = {EN_L, RPWM_L, LPWM_L, LEFT_MOTOR_INVERT, COUNTS_PER_METER_LEFT, 0, 0, 0, 0};
Track right = {EN_R, RPWM_R, LPWM_R, RIGHT_MOTOR_INVERT, COUNTS_PER_METER_RIGHT, 0, 0, 0, 0};

bool imuOk = false;
float gyroBias[3] = {0, 0, 0};  // raw LSB

unsigned long lastCmd = 0;
unsigned long lastLoop = 0;
char line[600];  // an L line (beacon load) can reach about 500 characters
int lineLen = 0;

void setMotor(const Track &t, int pwm) {
  if (t.invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  // One half-bridge drives, the other stays low; both low = brake
  pwmWrite(t.fwdPin, pwm > 0 ? pwm : 0);
  pwmWrite(t.revPin, pwm < 0 ? -pwm : 0);
}

void readCounts(long &l, long &r) {
  noInterrupts();
  l = encLeft;
  r = encRight;
  interrupts();
}

bool turningInPlace = false;  // tracks commanded in opposite directions (set each loop)
bool turnBurst = false;       // turning in place: true during the powered part of the cycle
// Calibration: "W <pwmL> <pwmR>" drives the motors open loop (no speed loop, same 500 ms watchdog)
bool rawMode = false;
int rawPwmL = 0, rawPwmR = 0;

void updateTrack(Track &t, long count, float dt) {
  float measured = (count - t.lastCount) / t.countsPerMeter * 1000.0 / dt;
  t.lastCount = count;
  t.velocity += VEL_FILTER * (measured - t.velocity);

  if (t.target == 0) {
    t.integral = 0;
    setMotor(t, 0);
    return;
  }

  float sign = t.target > 0 ? 1.0 : -1.0;
  if (turningInPlace) {
    t.integral = 0;
    setMotor(t, turnBurst ? (int)(sign * TURN_PWM) : 0);
    return;
  }

  float error = t.target - t.velocity;
  t.integral = constrain(t.integral + KI * error * dt, -I_LIMIT, I_LIMIT);
  // Deadband + slope feed-forward, with the breakaway PWM only while the track is stopped
  bool moving = t.velocity * sign > MOVING_MM_S;
  int floorPwm = moving ? PWM_RUN_MIN : PWM_MIN;
  float pwm = sign * (floorPwm + KF * fabs(t.target)) + KP * error + t.integral;

  // Never ask for less than the PWM that actually moves the track
  if (pwm * sign < floorPwm) pwm = sign * floorPwm;
  setMotor(t, (int)pwm);
}

void imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Reads accel[3] and gyro[3] as raw signed values; false if the I2C transfer failed
bool imuRead(int16_t accel[3], int16_t gyro[3]) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H, followed by temperature and gyro
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    accel[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
    gyro[i]  = (int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]);
  }
  return true;
}

void calibrateGyro() {
  long sum[3] = {0, 0, 0};
  int n = 0;
  int16_t a[3], g[3];
  for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
    if (imuRead(a, g)) {
      for (int k = 0; k < 3; k++) sum[k] += g[k];
      n++;
    }
    delay(10);
  }
  if (n == 0) {
    imuOk = false;
    Serial.println("# imu read failed during calibration");
    return;
  }
  for (int k = 0; k < 3; k++) gyroBias[k] = (float)sum[k] / n;
  Serial.printf("# gyro calibrated, bias %.1f %.1f %.1f LSB\n", gyroBias[0], gyroBias[1], gyroBias[2]);
}

void imuSetup() {
  Wire.begin(IMU_SDA, IMU_SCL, 400000);
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x75);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(IMU_ADDR, (uint8_t)1) != 1) {
    Serial.println("# imu missing: check SDA 21, SCL 22, 3.3 V, GND, AD0 to GND");
    return;
  }
  uint8_t who = Wire.read();  // 0x68 on a genuine MPU-6050, clones answer 0x70/0x72/0x98
  imuWrite(0x6B, 0x01);       // PWR_MGMT_1: wake up, clock from the X gyro
  delay(50);
  imuWrite(0x1A, 0x03);       // CONFIG: 44 Hz low-pass, filters motor vibration
  imuWrite(0x1B, 0x08);       // GYRO_CONFIG: +-500 deg/s
  imuWrite(0x1C, 0x00);       // ACCEL_CONFIG: +-2 g
  imuOk = true;
  Serial.printf("# imu found, WHO_AM_I=0x%02X, keep the robot still\n", who);
  calibrateGyro();
}

void sendImu(unsigned long now) {
  int16_t a[3], g[3];
  if (!imuOk || !imuRead(a, g)) return;
  Serial.printf("I %lu %d %d %d %d %d %d\n", now,
                (int)((g[0] - gyroBias[0]) / GYRO_LSB_PER_RAD_S * 1000),
                (int)((g[1] - gyroBias[1]) / GYRO_LSB_PER_RAD_S * 1000),
                (int)((g[2] - gyroBias[2]) / GYRO_LSB_PER_RAD_S * 1000),
                (int)(a[0] / ACCEL_LSB_PER_M_S2 * 1000),
                (int)(a[1] / ACCEL_LSB_PER_M_S2 * 1000),
                (int)(a[2] / ACCEL_LSB_PER_M_S2 * 1000));
}

const uint8_t COILS_FULL[4][4] = {{1, 1, 0, 0}, {0, 1, 1, 0}, {0, 0, 1, 1}, {1, 0, 0, 1}};
const uint8_t COILS_WAVE[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
enum DepositState { DEP_IDLE, DEP_PUSH, DEP_PAUSE, DEP_RETRACT, DEP_JOG };
DepositState depState = DEP_IDLE;
long stepsLeft = 0;          // signed steps still to do in the current move
int coilPhase = 0;
unsigned long lastStepUs = 0, pauseStart = 0;
unsigned long beaconsDeposited = 0;  // since the magazine was loaded (kept in flash)
Preferences prefs;

void coilsOff() {
  for (int i = 0; i < 4; i++) digitalWrite(STEP_PINS[i], LOW);
}

long rackSteps(float turns) {  // + = rack out
  return (long)(turns * STEPS_PER_TURN) * (DEPOSIT_INVERT ? -1 : 1);
}

void saveCount() {
  prefs.putULong("beacons", beaconsDeposited);
}

int depositsQueued = 0;  // "B" received while the rack was moving: done as soon as it is free

void startDeposit() {
  if (depState != DEP_IDLE) {
    depositsQueued++;
    Serial.printf("# deposit queued (%d waiting)\n", depositsQueued);
    return;
  }
  stepsLeft = rackSteps(DEPOSIT_TURNS);
  depState = DEP_PUSH;
  Serial.printf("# deposit start, beacon %lu\n", beaconsDeposited + 1);
}

// Called on every loop pass: one step when it is due, never blocks
void stepperUpdate() {
  if (stepsLeft != 0) {
    unsigned long nowUs = micros();
    if (nowUs - lastStepUs < STEP_US) return;
    lastStepUs = nowUs;
    int dir = stepsLeft > 0 ? 1 : -1;
    coilPhase = (coilPhase + dir + 4) % 4;
    for (int i = 0; i < 4; i++)
      digitalWrite(STEP_PINS[i], (STEP_WAVE ? COILS_WAVE : COILS_FULL)[coilPhase][i]);
    stepsLeft -= dir;
    return;
  }
  switch (depState) {
    case DEP_PUSH:  // beacon pushed out (coils off: the gearbox holds the rack)
      coilsOff();
      beaconsDeposited++;
      saveCount();
      Serial.printf("# beacon deposited, total %lu\n", beaconsDeposited);
      if (beaconsDeposited % DEPOSITS_PER_RETRACT == 0) {
        depState = DEP_PAUSE;  // let the beacon drop, then pull the rack back to its start
        pauseStart = millis();
      } else {
        depState = DEP_IDLE;
      }
      break;
    case DEP_PAUSE:
      if (millis() - pauseStart >= DEPOSIT_PAUSE_MS) {
        stepsLeft = -rackSteps(RETRACT_TURNS);
        depState = DEP_RETRACT;
      }
      break;
    case DEP_RETRACT:
      coilsOff();  // no holding current between deposits (the coils heat up)
      depState = DEP_IDLE;
      Serial.println("# rack back at its start");
      break;
    case DEP_JOG:
      coilsOff();
      depState = DEP_IDLE;
      Serial.println("# jog done");
      break;
    case DEP_IDLE:
      if (depositsQueued > 0) {
        depositsQueued--;
        startDeposit();
      }
      break;
    default:
      break;
  }
}

void stopAll() {
  left.target = right.target = 0;
  left.integral = right.integral = 0;
  setMotor(left, 0);
  setMotor(right, 0);
}

// ---- Beacon network (ESP-NOW): frames of docs/protocol/frame-format.md (lm_frame.h) ----
// This ESP32 is the robot's radio on the beacon mesh. It
//   - broadcasts MAP_TILE / POSE frames for the live map (T / P lines from the Pi),
//   - loads the EVENT_BEACON frame into the beacon about to be dropped (L line), by the
//     LOAD / LOAD_ACK packets of the beacon firmware (firmware/beacon/include/beacon_core.h),
//   - sends a STATUS_UPDATE heartbeat every 10 s (and at once when it gets an order), so
//     PEB-Inside knows the robot is inside and briefs it,
//   - passes to the Pi the GO_TRIGGERs for this robot (O line), every EVENT_BEACON heard (F line:
//     the beacons' own 3 s rebroadcasts and the PEB-Inside brief) and the signal strength of the
//     other frames (Q line), which the Pi uses to decide when to drop a connectivity beacon.
#ifndef ROBOT_ID
#define ROBOT_ID 0x01                // Writers 0x01-0x7F, Executors 0x80-0xFE (platformio.ini env)
#endif
const uint8_t ESPNOW_CHANNEL = 1;    // must match the beacons and the PEB (BEACON_CHANNEL, PEB_WIFI_CHANNEL)
const uint8_t FRAME_TTL = 8;         // hops before a frame is dropped
const uint8_t PT_LOAD = 0x10, PT_LOAD_ACK = 0x11;  // beacon loading packets (beacon_core.h)
const uint8_t LOAD_ACK_LEN = 12;
const unsigned long HEARTBEAT_MS = 10000;
const unsigned long LOAD_RETRY_MS = 300;
const int LOAD_TRIES = 10;
const unsigned long Q_LINE_MS = 200;  // at most 5 signal-strength lines per second
const uint16_t MSG_ID_BLOCK = 1000;   // msg_id survives resets: a block is reserved in flash
const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool espnowOk = false;
uint16_t msgId = 0, msgIdReserved = 0;
uint8_t battery = 100;                // % reported in the heartbeat, set by the Pi with H
unsigned long framesSent = 0, framesFailed = 0, lastStats = 0, lastHeartbeat = 0, lastQ = 0;
uint32_t lastGoKey = 0;

// Pending beacon load: the LOAD packet is repeated until the beacon answers
uint8_t loadPkt[lm::MAX_FRAME];
uint8_t loadLen = 0, loadMac[6];
bool loadPending = false;
int loadSent = 0;
unsigned long loadLastSent = 0;

// Receive queue: filled by the Wi-Fi task, emptied by loop()
struct RxSlot { uint8_t len; int8_t rssi; uint8_t mac[6]; uint8_t data[lm::MAX_FRAME]; };
const uint8_t RXQ = 16;
RxSlot rxq[RXQ];
volatile uint8_t rxHead = 0, rxTail = 0;
volatile int8_t lastRssi = 0;
volatile unsigned long rxOverflow = 0;

// ESP-NOW frames are Wi-Fi action (management) frames: the sniffer gives their RSSI
void onSniff(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type == WIFI_PKT_MGMT) lastRssi = ((wifi_promiscuous_pkt_t *)buf)->rx_ctrl.rssi;
}

void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  uint8_t next = (rxHead + 1) % RXQ;
  if (len <= 0 || len > lm::MAX_FRAME || next == rxTail) { rxOverflow++; return; }
  RxSlot &s = rxq[rxHead];
  memcpy(s.data, data, len);
  memcpy(s.mac, mac, 6);
  s.len = len;
  s.rssi = lastRssi;
  rxHead = next;
}

void espnowSetup() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("# espnow init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  espnowOk = esp_now_add_peer(&peer) == ESP_OK;
  esp_now_register_recv_cb(onRecv);
  wifi_promiscuous_filter_t filter = {WIFI_PROMIS_FILTER_MASK_MGMT};
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(onSniff);
  esp_wifi_set_promiscuous(true);
  Serial.printf("# espnow %s on channel %d, robot id 0x%02X, mac %s\n", espnowOk ? "ready" : "peer failed",
                ESPNOW_CHANNEL, ROBOT_ID, WiFi.macAddress().c_str());
}

// msg_id must stay unique per origin across resets (the beacons and PEB-Inside drop a frame whose
// (type, origin, msg_id) they saw in the last 60 s): reserve blocks of ids in flash.
void msgIdSetup() {
  msgId = prefs.getUShort("msg_id", 0);
  msgIdReserved = msgId + MSG_ID_BLOCK;
  prefs.putUShort("msg_id", msgIdReserved);
}

uint16_t nextMsgId() {
  msgId++;
  if (msgId == msgIdReserved) {
    msgIdReserved = msgId + MSG_ID_BLOCK;
    prefs.putUShort("msg_id", msgIdReserved);
  }
  return msgId;
}

// Fills the common header (origin_id, msg_id big-endian, ttl) and the XOR checksum
void stampFrame(uint8_t *frame, size_t len) {
  uint16_t id = nextMsgId();
  frame[lm::OFF_ORIGIN] = ROBOT_ID;
  frame[lm::OFF_MSG_ID] = id >> 8;
  frame[lm::OFF_MSG_ID + 1] = id & 0xFF;
  frame[lm::OFF_TTL] = FRAME_TTL;
  lm::seal(frame, len);
}

void radioSend(const uint8_t *frame, size_t len) {
  if (espnowOk && esp_now_send(BROADCAST, frame, len) == ESP_OK) framesSent++;
  else framesFailed++;
}

void sendFrame(uint8_t *frame, size_t len) {
  stampFrame(frame, len);
  radioSend(frame, len);
}

void putBE16(uint8_t *p, int v) {
  p[0] = (uint16_t)v >> 8;
  p[1] = (uint16_t)v & 0xFF;
}

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Hex string -> bytes; returns the byte count, -1 on bad hex or overflow
int parseHex(const char *hex, uint8_t *out, int maxLen) {
  int n = 0;
  for (; hex[0] && hex[0] != ' '; hex += 2) {
    int hi = hexValue(hex[0]), lo = hi < 0 ? -1 : hexValue(hex[1]);
    if (lo < 0 || n == maxLen) return -1;
    out[n++] = hi << 4 | lo;
  }
  return n;
}

void printHex(const uint8_t *b, int n) {
  for (int k = 0; k < n; k++) Serial.printf("%02X", b[k]);
}

// "T tx ty ver <128 hex>" -> MAP_TILE frame, 73 bytes
void sendTile(char *s) {
  int tx, ty, ver;
  char hex[129];
  if (sscanf(s + 1, "%d %d %d %128s", &tx, &ty, &ver, hex) != 4 || strlen(hex) != 128) return;
  uint8_t frame[lm::MAP_TILE_LEN];
  frame[lm::OFF_TYPE] = lm::FT_MAP_TILE;
  frame[lm::OFF_TILE_X] = (int8_t)tx;
  frame[lm::OFF_TILE_Y] = (int8_t)ty;
  frame[lm::OFF_TILE_VER] = ver;
  if (parseHex(hex, frame + lm::OFF_TILE_CELLS, 64) != 64) return;
  sendFrame(frame, sizeof(frame));
}

// "P x_cm y_cm yaw_cdeg t_s" -> POSE frame, 14 bytes, big-endian
void sendPose(char *s) {
  int x, y, yaw, t;
  if (sscanf(s + 1, "%d %d %d %d", &x, &y, &yaw, &t) != 4) return;
  uint8_t frame[lm::POSE_LEN];
  frame[lm::OFF_TYPE] = lm::FT_POSE;
  putBE16(frame + lm::OFF_POSE_X, x);
  putBE16(frame + lm::OFF_POSE_Y, y);
  putBE16(frame + lm::OFF_POSE_YAW, yaw);
  putBE16(frame + lm::OFF_POSE_T, t);
  sendFrame(frame, sizeof(frame));
}

void sendStatus(uint8_t code, uint8_t value) {
  uint8_t frame[lm::STATUS_LEN];
  frame[lm::OFF_TYPE] = lm::FT_STATUS_UPDATE;
  frame[lm::OFF_STATUS_CODE] = code;
  frame[lm::OFF_STATUS_VALUE] = value;
  sendFrame(frame, sizeof(frame));
}

void sendHeartbeat() {
  sendStatus(lm::ST_ROBOT_HEARTBEAT, battery);
  lastHeartbeat = millis();
}

// "L <beacon mac, 12 hex> <seq> <t_s> <event_type> <event_value> <primitives hex>"
// Builds the EVENT_BEACON frame (origin = this robot, new msg_id) and loads it into that beacon.
// The primitives are 2 bytes each: type (0 FORWARD cm, 1 TURN signed deg) and magnitude.
void startLoad(char *s) {
  char macHex[13], prims[464] = "";  // up to 114 primitives = 456 hex characters
  int seq, ts, type, value;
  int got = sscanf(s + 1, "%12s %d %d %d %d %460s", macHex, &seq, &ts, &type, &value, prims);
  if (got < 5 || strlen(macHex) != 12 || parseHex(macHex, loadMac, 6) != 6) {
    Serial.println("# load: bad L line");
    return;
  }
  uint8_t frame[lm::MAX_FRAME];
  int n = got == 6 ? parseHex(prims, frame + lm::EB_HEADER_LEN, 2 * 114) : 0;  // a LOAD leaves room for 114
  if (n < 0 || n % 2) {
    Serial.println("# load: bad primitives");
    return;
  }
  frame[lm::OFF_TYPE] = lm::FT_EVENT_BEACON;
  frame[lm::OFF_SEQ_NUM] = seq;
  frame[lm::OFF_TIMESTAMP] = (uint32_t)ts >> 24;
  frame[lm::OFF_TIMESTAMP + 1] = (uint32_t)ts >> 16;
  frame[lm::OFF_TIMESTAMP + 2] = (uint32_t)ts >> 8;
  frame[lm::OFF_TIMESTAMP + 3] = (uint32_t)ts;
  frame[lm::OFF_EVENT_TYPE] = type;
  frame[lm::OFF_EVENT_VALUE] = value;
  frame[lm::OFF_PRIM_COUNT] = n / 2;
  uint16_t len = lm::eventBeaconLen(n / 2);
  stampFrame(frame, len);
  // LOAD = 0x10 | beacon MAC | complete EVENT_BEACON frame | checksum
  loadPkt[0] = PT_LOAD;
  memcpy(loadPkt + 1, loadMac, 6);
  memcpy(loadPkt + 7, frame, len);
  loadLen = len + 8;
  lm::seal(loadPkt, loadLen);
  loadPending = true;
  loadSent = 0;
  Serial.printf("# load start msg_id %u seq %d type %d prims %d\n", msgId, seq, type, n / 2);
}

void serviceLoad(unsigned long now) {
  if (!loadPending || (loadSent && now - loadLastSent < LOAD_RETRY_MS)) return;
  if (loadSent == LOAD_TRIES) {
    loadPending = false;
    Serial.print("# load failed: no answer from ");
    printHex(loadMac, 6);
    Serial.println();
    return;
  }
  radioSend(loadPkt, loadLen);
  loadLastSent = now;
  loadSent++;
}

void handleRadio(RxSlot &r, unsigned long now) {
  uint8_t *f = r.data;
  if (f[0] == PT_LOAD_ACK) {  // 0x11 | beacon MAC | status | origin | msg_id | checksum
    if (r.len != LOAD_ACK_LEN || !lm::checksumOk(f, r.len) || !loadPending ||
        memcmp(f + 1, loadMac, 6) != 0)
      return;
    loadPending = false;
    Serial.print(f[7] == 0 ? "# load ok " : "# load refused ");
    printHex(loadMac, 6);
    Serial.printf(" status %u\n", f[7]);  // 1 = beacon already holds another frame, 2 = invalid, 3 = flash
    return;
  }
  if (!lm::isValidFrame(f, r.len)) return;
  uint8_t type = f[lm::OFF_TYPE];
  if (type == lm::FT_GO_TRIGGER) {
    uint8_t target = f[lm::OFF_TARGET_ID];
    uint32_t key = lm::frameKey(f);
    if ((target == ROBOT_ID || target == lm::ID_ALL_ROBOTS) && key != lastGoKey) {
      lastGoKey = key;  // PEB-Outside sends each order 3 times
      Serial.printf("O %u %u\n", f[lm::OFF_MISSION_CODE], target);
      sendHeartbeat();  // tells PEB-Inside we are here: it briefs us
    }
  } else if (type == lm::FT_EVENT_BEACON) {
    Serial.printf("F %d ", r.rssi);  // F <rssi dBm> <sender mac> <frame hex>
    printHex(r.mac, 6);
    Serial.print(' ');
    printHex(f, r.len);
    Serial.println();
  } else if (now - lastQ >= Q_LINE_MS) {
    lastQ = now;
    Serial.printf("Q %d ", r.rssi);  // Q <rssi dBm> <sender mac>: link quality from any other frame
    printHex(r.mac, 6);
    Serial.println();
  }
}

void serviceRadio(unsigned long now) {
  while (rxTail != rxHead) {
    handleRadio(rxq[rxTail], now);
    rxTail = (rxTail + 1) % RXQ;
  }
  serviceLoad(now);
  if (espnowOk && now - lastHeartbeat >= HEARTBEAT_MS) sendHeartbeat();
}

void handleLine(char *s) {
  int l, r;
  if (s[0] == 'V' && sscanf(s + 1, "%d %d", &l, &r) == 2) {
    left.target  = constrain(l, -MAX_SPEED_MM_S, MAX_SPEED_MM_S);
    right.target = constrain(r, -MAX_SPEED_MM_S, MAX_SPEED_MM_S);
    rawMode = false;
    lastCmd = millis();
  } else if (s[0] == 'W' && sscanf(s + 1, "%d %d", &l, &r) == 2) {
    rawPwmL = constrain(l, -255, 255);
    rawPwmR = constrain(r, -255, 255);
    rawMode = true;
    lastCmd = millis();
  } else if (s[0] == 'B') {
    startDeposit();
  } else if (s[0] == 'N') {
    if (sscanf(s + 1, "%d", &l) == 1 && l >= 0) {
      beaconsDeposited = l;
      saveCount();
    }
    Serial.printf("# beacons deposited so far %lu\n", beaconsDeposited);  // "N" alone: just report
  } else if (s[0] == 'M' && sscanf(s + 1, "%d", &l) == 1) {
    if (depState == DEP_IDLE) {
      stepsLeft = DEPOSIT_INVERT ? -l : l;  // + always pushes the rack out
      depState = DEP_JOG;
    } else {
      Serial.println("# deposit busy");
    }
  } else if (s[0] == 'K') {
    int pwm, cyc, on, full;
    if (sscanf(s + 1, "%d %d %d %d", &pwm, &cyc, &on, &full) == 4 && cyc > 0 && full > 0) {
      TURN_PWM = constrain(pwm, 0, 255);
      TURN_CYCLE_MS = cyc;
      TURN_MIN_ON_MS = on;
      TURN_FULL_MM_S = full;
    }
    Serial.printf("# turn pwm %d cycle %lu ms min on %lu ms full %.0f mm/s\n", TURN_PWM, TURN_CYCLE_MS,
                  TURN_MIN_ON_MS, TURN_FULL_MM_S);
  } else if (s[0] == 'S') {
    rawMode = false;
    stopAll();
  } else if (s[0] == 'R') {
    noInterrupts();
    encLeft = encRight = 0;
    interrupts();
    left.lastCount = right.lastCount = 0;
  } else if (s[0] == 'G' && imuOk) {
    stopAll();
    calibrateGyro();
  } else if (s[0] == 'T') {
    sendTile(s);
  } else if (s[0] == 'P') {
    sendPose(s);
  } else if (s[0] == 'L') {
    startLoad(s);
  } else if (s[0] == 'H' && sscanf(s + 1, "%d", &l) == 1) {
    battery = constrain(l, 0, 100);
  } else if (s[0] == 'D') {
    sendStatus(lm::ST_MISSION_DONE, sscanf(s + 1, "%d", &l) == 1 ? l : 0);
    Serial.println("# mission done sent");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        line[lineLen] = '\0';
        handleLine(line);
        lineLen = 0;
      }
    } else if (lineLen < (int)sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = 0;  // overlong garbage, drop it
    }
  }
}

void setup() {
  Serial.setRxBufferSize(1024);  // before begin(): L lines are long
  Serial.begin(115200);

  pwmAttach(RPWM_L);
  pwmAttach(LPWM_L);
  pwmAttach(RPWM_R);
  pwmAttach(LPWM_R);
  pinMode(EN_L, OUTPUT);
  pinMode(EN_R, OUTPUT);
  digitalWrite(EN_L, HIGH);  // drivers enabled; the PWM pins decide what the motors do
  digitalWrite(EN_R, HIGH);
  stopAll();

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  imuSetup();
  for (int i = 0; i < 4; i++) pinMode(STEP_PINS[i], OUTPUT);
  coilsOff();
  prefs.begin("living_map", false);
  msgIdSetup();
  espnowSetup();
  beaconsDeposited = prefs.getULong("beacons", 0);
  Serial.printf("# beacons deposited so far %lu\n", beaconsDeposited);
  lastLoop = millis();
}

void loop() {
  readSerial();
  stepperUpdate();

  unsigned long now = millis();
  serviceRadio(now);
  if (now - lastLoop < LOOP_MS) return;
  float dt = (now - lastLoop) / 1000.0;
  lastLoop = now;

  if (now - lastCmd > CMD_TIMEOUT_MS) {
    left.target = right.target = 0;
    rawMode = false;
  }

  long l, r;
  readCounts(l, r);
  bool wasTurning = turningInPlace;
  turningInPlace = left.target * right.target < 0;
  if (turningInPlace) {
    static unsigned long turnStart = 0;
    if (!wasTurning) turnStart = now;  // start every turn with a burst
    float duty = max(fabs(left.target), fabs(right.target)) / TURN_FULL_MM_S;
    unsigned long onMs = constrain((unsigned long)(duty * TURN_CYCLE_MS), TURN_MIN_ON_MS, TURN_CYCLE_MS);
    turnBurst = (now - turnStart) % TURN_CYCLE_MS < onMs;
  }
  if (rawMode) {
    left.target = right.target = 0;
    updateTrack(left, l, dt);   // keeps the speed measurement up to date (and zeroes the loop)
    updateTrack(right, r, dt);
    setMotor(left, rawPwmL);
    setMotor(right, rawPwmR);
  } else {
    updateTrack(left, l, dt);
    updateTrack(right, r, dt);
  }

  Serial.printf("E %lu %ld %ld %d %d\n", now, l, r, (int)left.velocity, (int)right.velocity);
  sendImu(now);

  if (now - lastStats > 10000 && framesSent + framesFailed > 0) {
    lastStats = now;
    Serial.printf("# espnow frames sent %lu, failed %lu, rx overflow %lu\n", framesSent, framesFailed, rxOverflow);
  }
}
