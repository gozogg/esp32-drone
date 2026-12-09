#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

XboxSeriesXControllerESP32_asukiaaa::Core xboxController;

const int MOTOR_1 = 13;
const int MOTOR_2 = 12;
const int MOTOR_3 = 25;
const int MOTOR_4 = 26;

const int TRIGGER_MAX = 1023;
const int TRIGGER_DEADZONE = 30;   // ignore tiny accidental presses

unsigned long lastPrint = 0;

void setMotors(int speed) {
  analogWrite(MOTOR_1, speed);
  analogWrite(MOTOR_2, speed);
  analogWrite(MOTOR_3, speed);
  analogWrite(MOTOR_4, speed);
}

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_1, OUTPUT);
  pinMode(MOTOR_2, OUTPUT);
  pinMode(MOTOR_3, OUTPUT);
  pinMode(MOTOR_4, OUTPUT);
  setMotors(0);

  xboxController.begin();
  Serial.println("PWM motor control ready. Squeeze LT to throttle.");
}

void loop() {
  xboxController.onLoop();

  if (xboxController.isConnected()) {
    if (xboxController.isWaitingForFirstNotification()) {
      setMotors(0);
      Serial.println("Waiting for first notification...");
      delay(100);
      return;
    }

    int lt = xboxController.xboxNotif.trigLT;   // 0-1023

    int speed = 0;
    if (lt > TRIGGER_DEADZONE) {
      speed = map(lt, TRIGGER_DEADZONE, TRIGGER_MAX, 0, 255);
      speed = constrain(speed, 0, 255);
    }

    setMotors(speed);

    // Print ~5 times per second instead of every loop
    if (millis() - lastPrint > 200) {
      lastPrint = millis();
      Serial.printf("LT: %d  Speed: %d (%d%%)\n", lt, speed, map(speed, 0, 255, 0, 100));
    }
  } else {
    // Failsafe: stop motors if the controller disconnects
    setMotors(0);
    Serial.println("Not connected");
    if (xboxController.getCountFailedConnection() > 2) {
      ESP.restart();
    }
    delay(200);
    return;
  }

  delay(10);
}