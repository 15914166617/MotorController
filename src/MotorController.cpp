#include "MotorController.h"

// 构造函数
MotorController::MotorController(int in1, int in2, int hallA, int hallB,
                                 double kp, double ki, double kd,
                                 float gearRatio, int pulsesPerRev,
                                 int pwmChannel1, int pwmChannel2)
  : IN1(in1), IN2(in2), HALL_A(hallA), HALL_B(hallB),
    PWM_CH1(pwmChannel1), PWM_CH2(pwmChannel2),
    GEAR_RATIO(gearRatio),
    COUNTS_PER_REV(pulsesPerRev * 4),
    pid(&currentSpeed, &pidOutput, &targetSpeed, kp, ki, kd, DIRECT),
    encoderCount(0), lastEncoderCount(0), lastTime(0),
    accelStarted(false), accelDone(false)
{}

// 初始化
void MotorController::begin() {
  ledcSetup(PWM_CH1, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH2, PWM_FREQ, PWM_RES);
  ledcAttachPin(IN1, PWM_CH1);
  ledcAttachPin(IN2, PWM_CH2);

  pinMode(HALL_A, INPUT_PULLUP);
  pinMode(HALL_B, INPUT_PULLUP);

  attachInterruptArg(digitalPinToInterrupt(HALL_A), MotorController::handleHallA, this, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(HALL_B), MotorController::handleHallB, this, CHANGE);

  pid.SetMode(AUTOMATIC);
  pid.SetOutputLimits(-255, 255);
  pid.SetSampleTime(50);

  Serial.println("MotorController initialized.");
}

// 更新
void MotorController::update(unsigned long intervalMs) {
  unsigned long now = millis();
  if (now - lastTime < intervalMs) return;

  noInterrupts();
  long count = encoderCount;
  interrupts();

  long delta = count - lastEncoderCount;
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.001;

  float revolutions = delta / (float)COUNTS_PER_REV;
  float rpm = (revolutions / dt) / GEAR_RATIO * 60.0;

  currentSpeed = rpm;
  pid.Compute();
  setMotor(pidOutput);

  lastEncoderCount = count;
  lastTime = now;

  if (!accelStarted && rpm >= fabs(targetSpeed) * 0.05) {
    accelStarted = true;
    accelStartTime = now;
  }
  if (accelStarted && !accelDone && rpm >= fabs(targetSpeed) * 0.95) {
    accelDone = true;
    accelEndTime = now;
  }
}

// 设置目标转速
void MotorController::setTargetSpeed(double rpm) {
  targetSpeed = rpm;
  accelStarted = false;
  accelDone = false;
  accelStartTime = 0;
  accelEndTime = 0;
  _pidReset();
}

// 霍尔中断
void IRAM_ATTR MotorController::handleHallA(void* arg) {
  auto* self = static_cast<MotorController*>(arg);
  int a = digitalRead(self->HALL_A);
  int b = digitalRead(self->HALL_B);
  if (a == b) self->encoderCount++; else self->encoderCount--;
}

void IRAM_ATTR MotorController::handleHallB(void* arg) {
  auto* self = static_cast<MotorController*>(arg);
  int a = digitalRead(self->HALL_A);
  int b = digitalRead(self->HALL_B);
  if (a != b) self->encoderCount++; else self->encoderCount--;
}

// PWM 输出
void MotorController::setMotor(double power) {
  power = constrain(power, -255, 255);

  if (power > 0 && power < 40) power = 40;
  if (power < 0 && power > -40) power = -40;

  if (power > 0) {
    ledcWrite(PWM_CH1, (int)power);
    ledcWrite(PWM_CH2, 0);
  } else if (power < 0) {
    ledcWrite(PWM_CH1, 0);
    ledcWrite(PWM_CH2, (int)(-power));
  } else {
    ledcWrite(PWM_CH1, 0);
    ledcWrite(PWM_CH2, 0);
  }
}

// PID复位
void MotorController::_pidReset() {
  pid.SetMode(MANUAL);
  pidOutput = 0;
  pid.Compute();
  pid.SetMode(AUTOMATIC);
}

// Getter
double MotorController::getCurrentSpeed() const { return currentSpeed; }
double MotorController::getTargetSpeed() const { return targetSpeed; }
double MotorController::getPIDOutput() const { return pidOutput; }
unsigned long MotorController::getAccelTime() const {
  return accelDone ? (accelEndTime - accelStartTime) : 0;
}
