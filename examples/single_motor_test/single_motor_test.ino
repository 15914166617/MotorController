
#include <Arduino.h>
#include "BluetoothSerial.h"
// 问题记录：
//怀疑连接线影响串口链接使用成功率
//多次重复插巴usb后，无法再次链接，也许需要重置系统的某个功能
//zai windouws  使用试试
// #define LED_PIN 2
// BluetoothSerial SerialBT;

// void setup() {
//   pinMode(LED_PIN, OUTPUT);
//   Serial.begin(115200);
//   delay(500);     

//   // 初始化蓝牙，设备名 "ESP32_LED_BT"
//   SerialBT.begin("ESP32_LED_BT");
//   Serial.println("Bluetooth Device Ready, connect with name: ESP32_LED_BT");
// }

// void loop() {
//   if (SerialBT.available()) {
//     char cmd = SerialBT.read();   // 读取手机发来的一个字符
//     Serial.print("Received: ");
//     Serial.println(cmd);

//     if (cmd == '1') {
//       digitalWrite(LED_PIN, HIGH);  // LED 亮
//       Serial.println("LED ON");
//     } else if (cmd == '0') {
//       digitalWrite(LED_PIN, LOW);   // LED 灭
//       Serial.println("LED OFF");
//     }
//   }
// }



#include <Arduino.h>
#include "MotorController.h"

// ====== 电机1配置 ======
MotorController motor1(
  25, 26, 34, 35,   // IN1, IN2, HALL_A, HALL_B
  6.5, 4.0, 0.0,    // Kp, Ki, Kd
  56.0, 11,          // 减速比, 霍尔脉冲数
  0, 1               // PWM通道
);

// ====== 电机2配置（示例） ======
MotorController motor2(
  27, 14, 32, 33,   // IN1, IN2, HALL_A, HALL_B
  6.5, 3.5, 0.0,    // Kp, Ki, Kd
  56.0, 11,          // 减速比, 霍尔脉冲数
  2, 3               // PWM通道
);

void setup() {
  Serial.begin(115200);
  motor1.begin();
  motor2.begin();

  motor1.setTargetSpeed(120.0);
  motor2.setTargetSpeed(100.0);

  Serial.println("双电机 PID 控制启动...");
}

void loop() {
  motor1.update(50);
  motor2.update(50);

  Serial.printf("M1: %.2f / %.2f | PID: %.2f | T:%lu\t",
                motor1.getCurrentSpeed(),
                motor1.getTargetSpeed(),
                motor1.getPIDOutput(),
                motor1.getAccelTime());

  Serial.printf("M2: %.2f / %.2f | PID: %.2f | T:%lu\n",
                motor2.getCurrentSpeed(),
                motor2.getTargetSpeed(),
                motor2.getPIDOutput(),
                motor2.getAccelTime());
}
