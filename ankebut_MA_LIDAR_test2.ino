//Ankebut_MA_test15

#include <Servo.h>
#include <IBusBM.h>

IBusBM ibus;
Servo myServo;
Servo servoPan;
Servo servoTilt;

// Motor Pins
// Left Motors
const int L_RPWM = 2, L_LPWM = 3, L_REN = 42, L_LEN = 43;
const int L1_RPWM = 6, L1_LPWM = 7, L1_REN = 8, L1_LEN = 9;

// Right Motors
const int R_RPWM = 10, R_LPWM = 11, R_REN = 40, R_LEN = 41;
const int R1_RPWM = 4, R1_LPWM = 5, R1_REN = 50, R1_LEN = 51;

// Ultrasonic for centering
const int trigLeft1 = 28, echoLeft1 = 29;
const int trigRight1 = 34, echoRight1 = 35;

// Servo & Others
const int servoPin = 44;
const int SERVO_PAN_PIN = 45; //down servo
const int SERVO_TILT_PIN = 53; //up servo
const int laser_pin = 47;

// Servo pulse control
int pulseX = 1500;
int pulseY = 1500;
const int minPulse = 1000;
const int maxPulse = 2000;
const int movementStep = 1;
int pixelToPulse = 1;

int motorSpeed = 150; //speeding up-down the motors

// The following are no longer needed for autonomous control, but can be kept for other purposes.
// For now, they are commented out.
// int sideObstacleDist = 30;
// int frontObstacleDist = 35;
// bool ultrasonicEnabled = true;

char currentSign = ' ';

unsigned long lastSignalTime = 0;
const unsigned long SIGNAL_TIMEOUT = 1000;

void setup() {
  Serial.begin(9600);
  Serial1.begin(115200);
  ibus.begin(Serial1);

  // Motor Pins Initialization
  pinMode(L_RPWM, OUTPUT);
  pinMode(L_LPWM, OUTPUT);
  pinMode(L_REN, OUTPUT); digitalWrite(L_REN, HIGH);
  pinMode(L_LEN, OUTPUT); digitalWrite(L_LEN, HIGH);

  pinMode(L1_RPWM, OUTPUT);
  pinMode(L1_LPWM, OUTPUT);
  pinMode(L1_REN, OUTPUT); digitalWrite(L1_REN, HIGH);
  pinMode(L1_LEN, OUTPUT); digitalWrite(L1_LEN, HIGH);

  pinMode(R_RPWM, OUTPUT);
  pinMode(R_LPWM, OUTPUT);
  pinMode(R_REN, OUTPUT); digitalWrite(R_REN, HIGH);
  pinMode(R_LEN, OUTPUT); digitalWrite(R_LEN, HIGH);

  pinMode(R1_RPWM, OUTPUT);
  pinMode(R1_LPWM, OUTPUT);
  pinMode(R1_REN, OUTPUT); digitalWrite(R1_REN, HIGH);
  pinMode(R1_LEN, OUTPUT); digitalWrite(R1_LEN, HIGH);

  // Ultrasonic Sensor Pins Initialization for side centering
  pinMode(trigLeft1, OUTPUT);
  pinMode(echoLeft1, INPUT);
  pinMode(trigRight1, OUTPUT);
  pinMode(echoRight1, INPUT);

  // laser
  pinMode(laser_pin, OUTPUT);
  digitalWrite(laser_pin, LOW);

  myServo.attach(servoPin);
  myServo.write(90);

  servoPan.attach(SERVO_PAN_PIN);
  servoTilt.attach(SERVO_TILT_PIN);
  servoPan.writeMicroseconds(pulseX);
  servoTilt.writeMicroseconds(pulseY);
}

long readDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long dur = pulseIn(echo, HIGH, 25000);
  return dur == 0 ? 999 : dur * 0.034 / 2;
}

void moveForward() {
  analogWrite(L_RPWM, motorSpeed); analogWrite(L_LPWM, LOW);
  analogWrite(L1_RPWM, motorSpeed); analogWrite(L1_LPWM, LOW);
  analogWrite(R_RPWM, motorSpeed); analogWrite(R_LPWM, LOW);
  analogWrite(R1_RPWM, motorSpeed); analogWrite(R1_LPWM, LOW);
}

void moveBackward() {
  analogWrite(L_RPWM, LOW); analogWrite(L_LPWM, motorSpeed);
  analogWrite(L1_RPWM, LOW); analogWrite(L1_LPWM, motorSpeed);
  analogWrite(R_RPWM, LOW); analogWrite(R_LPWM, motorSpeed);
  analogWrite(R1_RPWM, LOW); analogWrite(R1_LPWM, motorSpeed);
}

void turnLeft() {
  analogWrite(L_RPWM, LOW); analogWrite(L_LPWM, motorSpeed);
  analogWrite(L1_RPWM, LOW); analogWrite(L1_LPWM, motorSpeed);
  analogWrite(R_RPWM, motorSpeed); analogWrite(R_LPWM, LOW);
  analogWrite(R1_RPWM, motorSpeed); analogWrite(R1_LPWM, LOW);
}
void turnRight() {
  analogWrite(L_RPWM, motorSpeed); analogWrite(L_LPWM, LOW);
  analogWrite(L1_RPWM, motorSpeed); analogWrite(L1_LPWM, LOW);
  analogWrite(R_RPWM, LOW); analogWrite(R_LPWM, motorSpeed);
  analogWrite(R1_RPWM, LOW); analogWrite(R1_LPWM, motorSpeed);
}

void stopMotors() {
  analogWrite(L_RPWM, LOW); analogWrite(L_LPWM, LOW);
  analogWrite(L1_RPWM, LOW); analogWrite(L1_LPWM, LOW);
  analogWrite(R_RPWM, LOW); analogWrite(R_LPWM, LOW);
  analogWrite(R1_RPWM, LOW); analogWrite(R1_LPWM, LOW);
}

void manualControl() {
  int ch1 = ibus.readChannel(0);
  int ch2 = ibus.readChannel(1);
  int ch3 = ibus.readChannel(2);
  int ch4 = ibus.readChannel(3);
  int ch5 = ibus.readChannel(4);
  int ch6 = ibus.readChannel(5);
  int ch7 = ibus.readChannel(6);
  int ch8 = ibus.readChannel(7);
  int ch9 = ibus.readChannel(8); // Channel added

  lastSignalTime = millis();

  if (ch3 > 1500) motorSpeed = 150;
  else motorSpeed = 255;

  if (ch2 > 1600) moveBackward();
  else if (ch2 < 1400) moveForward();
  else if (ch4 > 1600) turnLeft();
  else if (ch4 < 1400) turnRight();
  else stopMotors();

  // Pan (Left / Right)
  if (ch5 >= 1000 && ch5 <= 2000)
    servoPan.write(map(ch5, 1000, 2000, 0, 180));

  if (ch6 >= 1000 && ch6 <= 2000)
    servoTilt.write(map(ch6, 1000, 2000, 0, 180));

  digitalWrite(laser_pin, ch7 > 1500 ? HIGH : LOW);
}

void centeringControl() {
  long distLeft = readDistance(trigLeft1, echoLeft1);
  long distRight = readDistance(trigRight1, echoRight1);
  int centeringThreshold = 5; // Adjust this value as needed

  if (abs(distLeft - distRight) > centeringThreshold) {
    if (distLeft > distRight) {
      // Too far from the left wall, turn slightly right
      turnRight();
      delay(200); // Small, quick correction
      stopMotors();
    } else {
      // Too far from the right wall, turn slightly left
      turnLeft();
      delay(200); // Small, quick correction
      stopMotors();
    }
  }
}

void processSignCommands() {
  if (Serial.available()) {
    char c = Serial.read();
    currentSign = c;

    switch (c) {
      case 'F':
        moveForward();
        centeringControl(); // Call centering while moving forward
        break;
      case 'B':
        moveBackward();
        break;
      case 'L':
        turnLeft();
        break;
      case 'R':
        turnRight();
        break;
      case 'S':
        stopMotors();
        break;
      case 'J': // This command needs to be handled on the Arduino side, not from Python
        delay(2000);
        stopMotors();
        // The aiming and firing logic remains here as it's an isolated function.
        // The rest of the `J` case from your original code should be placed here.
        break;
      // Add other commands here as needed
    }
  }
}

void loop() {
  ibus.loop();

  // Emergency stop check
  int ch8 = ibus.readChannel(7);
  if (ch8 > 1500) {
    stopMotors();
    return;
  }

  // Mode switching logic
  int mode = ibus.readChannel(9);

  if (mode < 1500) {
    // Manual control mode
    manualControl();
    if (millis() - lastSignalTime > SIGNAL_TIMEOUT) {
      Serial.println("⚠️ Signal lost! Failsafe triggered.");
      stopMotors();
    }
  } else {
    // Autonomous mode
    // The Arduino listens for commands from the Python script
    processSignCommands();
  }
}