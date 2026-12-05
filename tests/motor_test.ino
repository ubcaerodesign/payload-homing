// Motor test: 3 drive motors + winch servo. Nothing moves until you send a key.
// Pins and signs are copied from ../../config.h. Keep them in sync.
#include <Arduino.h>

const int MOTOR_PIN_A[3] = {21, 39, 41};
const int MOTOR_PIN_B[3] = {40, 38, 42};
const int MOTOR_SIGN[3] = {-1, 1, -1};
const int PWM_HZ = 5000, PWM_BITS = 8;

const int SERVO_PIN = 47, SERVO_HZ = 50, SERVO_BITS = 14;
const int WINCH_IN_US = 500, WINCH_OUT_US = 1750;

const uint32_t SPIN_MS = 2000, PAUSE_MS = 700, WINCH_MS = 1000;

int duty = 150;  // 0..255

// d > 0 is "positive wheel speed" as the flight firmware defines it
void motor(int m, int d) {
  int v = MOTOR_SIGN[m] * d;
  ledcWrite(MOTOR_PIN_A[m], v > 0 ? v : 0);
  ledcWrite(MOTOR_PIN_B[m], v < 0 ? -v : 0);
}

void servo(int us) {
  ledcWrite(SERVO_PIN, (uint32_t)((long)us * (1 << SERVO_BITS) / (1000000 / SERVO_HZ)));
}

void stopAll() {
  for (int m = 0; m < 3; m++) motor(m, 0);
  servo(0);
}

// waits, but returns false right away if 's' arrives
bool hold(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (Serial.read() == 's') {
      stopAll();
      Serial.println("STOPPED");
      return false;
    }
    delay(5);
  }
  return true;
}

bool testMotor(int m) {
  for (int dir = 1; dir >= -1; dir -= 2) {
    Serial.printf("motor %d (pins %d/%d) %s, duty %d\n", m + 1, MOTOR_PIN_A[m], MOTOR_PIN_B[m],
                  dir > 0 ? "POSITIVE" : "NEGATIVE", duty);
    motor(m, dir * duty);
    if (!hold(SPIN_MS)) return false;
    motor(m, 0);
    if (!hold(PAUSE_MS)) return false;
  }
  return true;
}

void help() {
  Serial.printf("1/2/3 one motor | a each in turn | t all together | w winch in | u winch out\n"
                "+/- duty (now %d) | s stop\n", duty);
}

void setup() {
  Serial.begin(115200);
  for (int m = 0; m < 3; m++) {
    ledcAttach(MOTOR_PIN_A[m], PWM_HZ, PWM_BITS);
    ledcAttach(MOTOR_PIN_B[m], PWM_HZ, PWM_BITS);
  }
  ledcAttach(SERVO_PIN, SERVO_HZ, SERVO_BITS);
  stopAll();
  delay(1500);
  help();
}

void loop() {
  int c = Serial.read();
  if (c >= '1' && c <= '3') {
    testMotor(c - '1');
  } else if (c == 'a') {
    for (int m = 0; m < 3; m++)
      if (!testMotor(m)) break;
  } else if (c == 't') {
    Serial.println("all POSITIVE: all three should try to turn the payload the same way");
    for (int m = 0; m < 3; m++) motor(m, duty);
    hold(SPIN_MS);
  } else if (c == 'w' || c == 'u') {
    Serial.printf("winch %s for %lu ms\n", c == 'w' ? "IN" : "OUT", (unsigned long)WINCH_MS);
    servo(c == 'w' ? WINCH_IN_US : WINCH_OUT_US);
    hold(WINCH_MS);
  } else if (c == '+' || c == '-') {
    duty = constrain(duty + (c == '+' ? 15 : -15), 0, 255);
    help();
  } else if (c == 's') {
    help();
  } else {
    return;
  }
  stopAll();
  if (c >= '1' && c != 's') Serial.println("done");
}
