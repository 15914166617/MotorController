#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <Arduino.h>
#include <PID_v1.h>

#define PWM_FREQ 20000
#define PWM_RES 8

class MotorController {
public:
  MotorController(int in1, int in2, int hallA, int hallB,
                  double kp, double ki, double kd,
                  float gearRatio, int pulsesPerRev,
                  int pwmChannel1, int pwmChannel2);

  void begin();
  void update(unsigned long intervalMs = 50);
  void setTargetSpeed(double rpm);
  double getCurrentSpeed() const;
  double getTargetSpeed() const;
  double getPIDOutput() const;
  unsigned long getAccelTime() const;

private:
  const int IN1, IN2, HALL_A, HALL_B;
  const int PWM_CH1, PWM_CH2;
  const float GEAR_RATIO;
  const int COUNTS_PER_REV;

  PID pid;
  double targetSpeed = 0;
  double currentSpeed = 0;
  double pidOutput = 0;

  volatile long encoderCount;
  long lastEncoderCount;
  unsigned long lastTime;

  bool accelStarted, accelDone;
  unsigned long accelStartTime, accelEndTime;

  static void IRAM_ATTR handleHallA(void* arg);
  static void IRAM_ATTR handleHallB(void* arg);

  void setMotor(double power);
  void _pidReset();
};

#endif
