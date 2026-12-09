#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

XboxSeriesXControllerESP32_asukiaaa::Core xboxController;

const int MOTOR_1 = 13;
const int MOTOR_2  = 12;
const int MOTOR_3 = 25;
const int MOTOR_4 = 26;


void XboxConnection() {
  xboxController.onLoop();

  if (xboxController.isConnected()) {
    if (xboxController.isWaitingForFirstNotification()) {
      Serial.println("Waiting for first notification...");
    } else {
      auto &n = xboxController.xboxNotif;

      // Sticks: 0-65535, center is roughly 32768
      Serial.printf("LX:%u LY:%u RX:%u RY:%u | ",
                    n.joyLHori, n.joyLVert, n.joyRHori, n.joyRVert);

      // Triggers: 0-1023
      Serial.printf("LT:%u RT:%u | ", n.trigLT, n.trigRT);

      // Face buttons
      Serial.printf("A:%d B:%d X:%d Y:%d | ",
                    n.btnA, n.btnB, n.btnX, n.btnY);

      // Bumpers and stick clicks
      Serial.printf("LB:%d RB:%d LS:%d RS:%d | ",
                    n.btnLB, n.btnRB, n.btnLS, n.btnRS);

      // D-pad
      Serial.printf("Up:%d Down:%d Left:%d Right:%d | ",
                    n.btnDirUp, n.btnDirDown, n.btnDirLeft, n.btnDirRight);

      // Center buttons
      Serial.printf("Select:%d Start:%d Xbox:%d Share:%d\n",
                    n.btnSelect, n.btnStart, n.btnXbox, n.btnShare);
    }
  } else {
    Serial.println("Not connected");
    if (xboxController.getCountFailedConnection() > 2) {
      ESP.restart();
    }
  }
  delay(50);
}

void setup() {
  Serial.begin(115200);
  xboxController.begin();
  pinMode(MOTOR_1, OUTPUT);
  pinMode(MOTOR_2, OUTPUT);
  pinMode(MOTOR_3, OUTPUT);
  pinMode(MOTOR_4, OUTPUT);
  Serial.println("PWM motor control ready.");
}

void loop() {
  XboxConnection();
  Serial.println("Ramping up...");
  for (int speed = 0; speed <= 255; speed++) {
    analogWrite(MOSFET_PIN, speed);
    analogWrite(MOSFET_PIN1, speed);
    analogWrite(MOSFET_PIN2, speed);
    analogWrite(MOSFET_PIN3, speed);
    if (speed % 25 == 0 || speed == 255) {
      Serial.print("Speed: ");
      Serial.print(speed);
      Serial.print(" (");
      Serial.print(map(speed, 0, 255, 0, 100));
      Serial.println("%)");
    }
    delay(10);
  }

  Serial.println("Ramping down...");
  for (int speed = 255; speed >= 0; speed--) {
    analogWrite(MOSFET_PIN, speed);
    analogWrite(MOSFET_PIN1, speed);
    analogWrite(MOSFET_PIN2, speed);
    analogWrite(MOSFET_PIN3, speed);
    if (speed % 25 == 0 || speed == 0) {
      Serial.print("Speed: ");
      Serial.print(speed);
      Serial.print(" (");
      Serial.print(map(speed, 0, 255, 0, 100));
      Serial.println("%)");
    }
    delay(10);
  }
}