#include "Arduino.h"
#ifndef REQUIRE_ENABLE_JUMPER
#define REQUIRE_ENABLE_JUMPER 1
#endif
#include <cassert>
#include <iostream>

unsigned long fakeTime = 0;
int pins[32] = {};
int pwmFrequency = 0, pwmRange = 0;
FakeSerial Serial;

#include "../firmware/walker_usb/walker_usb.ino"

void send(const std::string &s) {
  for (char c : s) {
    Serial.input.push_back(c);
  }
  while (Serial.available()) {
    loop();
  }
}

bool stopped() {
  return pins[LEFT_ENABLE] == 0 && pins[RIGHT_ENABLE] == 0
      && pins[LEFT_IN1] == LOW && pins[LEFT_IN2] == LOW
      && pins[RIGHT_IN1] == LOW && pins[RIGHT_IN2] == LOW && !armed;
}

int main() {
  setup();
  assert(stopped());

  pins[ENABLE_INPUT] = HIGH;
#if !REQUIRE_ENABLE_JUMPER
  send("ARM 11\nDRIVE 11 1 70 70\n");
  assert(armed && pins[LEFT_ENABLE] == 70 && pins[RIGHT_ENABLE] == 70);
  send("HALT\n");
  assert(stopped());
  std::cout << "Firmware host test without enable jumper PASS\n";
  return 0;
#endif
  send("HELLO\n");
#if defined(ARDUINO_ARCH_RP2040)
  assert(LEFT_ENABLE == 2 && LEFT_IN1 == 3 && LEFT_IN2 == 4);
  assert(RIGHT_ENABLE == 7 && RIGHT_IN1 == 5 && RIGHT_IN2 == 6 && ENABLE_INPUT == 8);
  assert(pwmFrequency == 1000 && pwmRange == 255);
  assert(Serial.output == "READY WALKER 1 0 255 PICO\n");
#else
  assert(LEFT_ENABLE == 3 && LEFT_IN1 == 5 && LEFT_IN2 == 6);
  assert(RIGHT_ENABLE == 11 && RIGHT_IN1 == 9 && RIGHT_IN2 == 10 && ENABLE_INPUT == 2);
  assert(Serial.output == "READY WALKER 1 0 120 UNO\n");
#endif
  send("ARM 12\n");
  assert(stopped());

  pins[ENABLE_INPUT] = LOW;
  send("ARM 12\nDRIVE 12 1 70 -80\n");
  assert(armed && pins[LEFT_ENABLE] == 70 && pins[RIGHT_ENABLE] == 80);
  assert(pins[LEFT_IN1] == HIGH && pins[LEFT_IN2] == LOW);
  assert(pins[RIGHT_IN1] == LOW && pins[RIGHT_IN2] == HIGH);

  fakeTime = 301;
  loop();
  assert(stopped());
  send("DRIVE 12 2 70 70\n");
  assert(stopped());

  send("ARM 13\nDRIVE 13 1 70 70\n");
  assert(armed);
  send("DRIVE 13 1 80 80\n");
  assert(stopped());

  send("ARM 14\nDRIVE 14 1 " + std::to_string(MAX_PWM) + " 80\n");
  assert(armed && pins[LEFT_ENABLE] == MAX_PWM);
  send("DRIVE 14 2 " + std::to_string(MAX_PWM + 1) + " 80\n");
  assert(stopped());

  send("ARM 15\nDRIVE 15 1 80 80\n");
  pins[ENABLE_INPUT] = HIGH;
  loop();
  assert(stopped());

  pins[ENABLE_INPUT] = LOW;
  send("ARM 16\nDRIVE 16 1 80 80\nHALT\n");
  assert(stopped());

  send("ARM 17\nDRIVE 17 1 80 80 extra\n");
  assert(stopped());
  send("ARM 18\n" + std::string(200, 'x') + "\n");
  assert(stopped());

  send("ARM 19\nDRIVE 19 1 80 80\n");
  fakeTime += 301;
  for (int i = 0; i < 200; i++) {
    Serial.input.push_back('x');
  }
  loop();
  assert(stopped());

  Serial.input.clear();
  used = 0;
  overflowing = false;
  send("ARM 20\nDRIVE 20 1 -70 0\n");
  assert(pins[LEFT_ENABLE] == 70 && pins[LEFT_IN1] == LOW && pins[LEFT_IN2] == HIGH);
  assert(pins[RIGHT_ENABLE] == 0);

  send("DRIVE 20 2 70 0\n");
  assert(pins[LEFT_ENABLE] == 70 && pins[LEFT_IN1] == HIGH && pins[LEFT_IN2] == LOW);
  assert(pins[RIGHT_ENABLE] == 0);

  send("DRIVE 20 3 0 0\n");
  assert(armed && pins[LEFT_ENABLE] == 0 && pins[RIGHT_ENABLE] == 0);
  send("HALT\n");
  assert(stopped());

  send("ARM 21\nDRIVE 21 1 70 70\n");
  assert(armed && pins[LEFT_ENABLE] == 70);
  Serial.writeRoom = 0;
  send("DRIVE 21 2 80 80\n");
  assert(stopped());

  std::cout << "Firmware host tests: boot, enable, signed PWM, watchdog, stale session, "
            << "replay, limits, HALT, malformed, overflow, flood, reversal, full USB buffer PASS\n";
}
