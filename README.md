# MotorController

一个基于 PID 的 ESP32 电机控制库，支持霍尔编码器测速、自动加速时间测量。

## 功能
- 四倍正交编码测速
- PID 闭环速度控制
- 加速时间测量（从 5% → 95%）
- 可多电机独立实例化

## 用法
```cpp
#include <MotorController.h>

MotorController motor1(25, 26, 34, 35, 6.5, 3.5, 0.0, 56.0, 11);

void setup() {
  Serial.begin(115200);
  motor1.begin();
  motor1.setTargetSpeed(120);
}

void loop() {
  motor1.update(20);
  Serial.println(motor1.getCurrentSpeed());
}
