// Living Map - tracked chassis motor test (ESP32 + L298N + 2x 25GA-370 with Hall encoders)
//
// Serial monitor at 115200 baud, send one character:
//   w = forward    s = backward    a = turn left (in place)    d = turn right (in place)
//   x = stop       + / - = speed up / down    t = run full test sequence
//   e = print encoder counts       z = zero encoders
// Every move lasts MOVE_MS and then stops on its own, so the robot never runs away on the bench.
//
// Wiring check before powering:
//   - Remove the ENA / ENB jumpers on the L298N so the ESP32 drives the PWM.
//   - Common ground between the L298N, the battery and the ESP32.
//   - Power the encoder Hall sensors from 3.3 V (not 5 V): ESP32 pins are not 5 V tolerant.

#include <Arduino.h>

// ---- L298N pins ----
const int ENA = 25;  // left track PWM
const int IN1 = 26;
const int IN2 = 27;
const int ENB = 14;  // right track PWM
const int IN3 = 33;
const int IN4 = 32;

// ---- Encoder pins (channel A triggers the interrupt, channel B gives the direction) ----
const int ENC_L_A = 18;
const int ENC_L_B = 19;
const int ENC_R_A = 16;
const int ENC_R_B = 17;

// Flip these if a track or an encoder turns/counts the wrong way during the 'w' test.
const bool LEFT_MOTOR_INVERT  = true;
const bool RIGHT_MOTOR_INVERT = true;
const bool LEFT_ENC_INVERT    = false;
const bool RIGHT_ENC_INVERT   = true;

const int PWM_FREQ = 1000;  // L298N is slow, keep the PWM frequency low
const int PWM_RES  = 8;     // duty 0..255
const unsigned long MOVE_MS = 1000;

int speed = 230;  // the L298N drops ~2 V; 180 was too weak to move the tracks on the bench
unsigned long moveStart = 0;
bool moving = false;

// PWM helpers: Arduino core 3.x addresses LEDC by pin, core 2.x (PlatformIO default) by channel
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(int pin) { ledcAttach(pin, PWM_FREQ, PWM_RES); }
void pwmWrite(int pin, int duty) { ledcWrite(pin, duty); }
#else
int pwmChannel(int pin) { return pin == ENA ? 0 : 1; }
void pwmAttach(int pin) {
  ledcSetup(pwmChannel(pin), PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, pwmChannel(pin));
}
void pwmWrite(int pin, int duty) { ledcWrite(pwmChannel(pin), duty); }
#endif

volatile long encLeft = 0;
volatile long encRight = 0;

void IRAM_ATTR isrLeft() {
  bool a = digitalRead(ENC_L_A);
  bool b = digitalRead(ENC_L_B);
  long step = (a == b) ? 1 : -1;
  encLeft += LEFT_ENC_INVERT ? -step : step;
}

void IRAM_ATTR isrRight() {
  bool a = digitalRead(ENC_R_A);
  bool b = digitalRead(ENC_R_B);
  long step = (a == b) ? 1 : -1;
  encRight += RIGHT_ENC_INVERT ? -step : step;
}

// pwm in -255..255, sign gives the direction
void setMotor(int pwmPin, int inA, int inB, int pwm, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  pwmWrite(pwmPin, abs(pwm));
}

void drive(int left, int right) {
  setMotor(ENA, IN1, IN2, left, LEFT_MOTOR_INVERT);
  setMotor(ENB, IN3, IN4, right, RIGHT_MOTOR_INVERT);
}

void stopMotors() {
  drive(0, 0);
  moving = false;
}

void printEncoders() {
  noInterrupts();
  long l = encLeft, r = encRight;
  interrupts();
  Serial.printf("  encoders  L=%ld  R=%ld\n", l, r);
}

void zeroEncoders() {
  noInterrupts();
  encLeft = 0;
  encRight = 0;
  interrupts();
}

void startMove(const char *name, int left, int right) {
  zeroEncoders();
  Serial.printf("%s (speed %d)\n", name, speed);
  drive(left, right);
  moveStart = millis();
  moving = true;
}

// Blocking move used by the test sequence
void timedMove(const char *name, int left, int right) {
  startMove(name, left, right);
  delay(MOVE_MS);
  stopMotors();
  printEncoders();
  delay(700);
}

void runTestSequence() {
  Serial.println("=== test sequence ===");
  timedMove("FORWARD",  speed,  speed);
  timedMove("BACKWARD", -speed, -speed);
  timedMove("LEFT",     -speed,  speed);
  timedMove("RIGHT",     speed, -speed);
  Serial.println("Expected: FORWARD L>0 R>0 | BACKWARD L<0 R<0 | LEFT L<0 R>0 | RIGHT L>0 R<0");
}

void printHelp() {
  Serial.println("w fwd | s back | a left | d right | x stop | +/- speed | t test | e enc | z zero");
}

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pwmAttach(ENA);
  pwmAttach(ENB);
  stopMotors();

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  delay(500);
  Serial.println("\nLiving Map motor test ready");
  printHelp();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'w': startMove("FORWARD",  speed,  speed); break;
      case 's': startMove("BACKWARD", -speed, -speed); break;
      case 'a': startMove("LEFT",     -speed,  speed); break;
      case 'd': startMove("RIGHT",     speed, -speed); break;
      case 'x': stopMotors(); Serial.println("STOP"); break;
      case '+': speed = min(speed + 20, 255); Serial.printf("speed %d\n", speed); break;
      case '-': speed = max(speed - 20, 0);   Serial.printf("speed %d\n", speed); break;
      case 't': runTestSequence(); break;
      case 'e': printEncoders(); break;
      case 'z': zeroEncoders(); Serial.println("encoders zeroed"); break;
      case 'h': case '?': printHelp(); break;
      default: break;  // ignore newlines
    }
  }

  if (moving && millis() - moveStart >= MOVE_MS) {
    stopMotors();
    Serial.println("  stopped");
    printEncoders();
  }
}
