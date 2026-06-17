#include "Wire.h"
#include <MPU6050_light.h>

const int IN1 = 4;
const int IN2 = 5;
const int IN3 = 6;
const int IN4 = 7;
const int ENA = 10;
const int ENB = 11;

float DESIRED_ANGLE = 0.00;
float INITIAL_ANGLE = 0;
int LEFT_PWM = 0;
int RIGHT_PWM = 0;
float ERROR = 0.00;
float ERROR_SUM = 0.00;
float PREV_ERROR = 0.00;

float U = 0.00; // PID controller output (this is the control signal)
float Kp = 30;
float Ki = 0.0;
float Kd = 6;

MPU6050 mpu(Wire);

void setup() {
  Serial.begin(9600);
  Wire.begin();
  byte status = mpu.begin();

  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while (status != 0) {}
  Serial.println(F("Calculating sensor offsets. Please keep the robot still."));
  delay(1000);
  mpu.calcOffsets();
  delay(100);
  Serial.println("Sensor calibration complete.");
  Serial.println();

  INITIAL_ANGLE = mpu.getAngleX();

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
}

void move(int leftPWM, int rightPWM) {
  digitalWrite(IN1, leftPWM > 0);
  digitalWrite(IN2, leftPWM < 0);
  digitalWrite(IN3, rightPWM < 0);
  digitalWrite(IN4, rightPWM > 0);
  analogWrite(ENA, abs(leftPWM));
  analogWrite(ENB, abs(rightPWM));
}

void stopMotors() {
  move(0, 0);
}

float getAngle() {
  mpu.update();
  return mpu.getAngleX() - INITIAL_ANGLE;
}

void loop() {
  float angle = getAngle();

  if (abs(angle) > 45) {
    stopMotors();
    ERROR_SUM = 0;
    PREV_ERROR = 0;
    ERROR = 0;
    delay(10);
    return;
  }

  PREV_ERROR = ERROR;
  ERROR = DESIRED_ANGLE - angle;
  ERROR_SUM += ERROR;
  ERROR_SUM = constrain(ERROR_SUM, -300, 300);

  U = Kp * ERROR
    + Ki * ERROR_SUM
    + Kd * (ERROR - PREV_ERROR);
  U = constrain(U, -255, 255);

  LEFT_PWM = -U;
  RIGHT_PWM = -U;
  move(LEFT_PWM, RIGHT_PWM);

  Serial.print("Robot Angle = ");
  Serial.print(angle);
  Serial.print("\tBalancing Error = ");
  Serial.print(ERROR);
  Serial.print("\tControl Signal (U) = ");
  Serial.println(U);
  delay(10);
}