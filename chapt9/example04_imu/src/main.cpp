#include "Wire.h"               // 引入Wire库，用于I2C通信
#include <MPU6050_light.h>      // 引入MPU6050库，用于与MPU6050传感器进行交互

MPU6050 mpu(Wire);              // 创建MPU6050对象，使用Wire库进行通信
unsigned long timer = 0;        // 用于计时的变量

void setup() {
  Serial.begin(115200);         // 初始化串口通信，波特率为115200
  Wire.begin(18,17);                 // 初始化I2C总线，设置SDA引脚为18， SCL引脚为17
  
  byte status = mpu.begin();    //  启动MPU6050传感器，并获取状态码
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while(status!=0){ } // 如果无法连接到MPU6050传感器，停止一切
  
  Serial.println(F("Calculating offsets, do not move MPU6050"));
  delay(1000);
  // mpu.upsideDownMounting = true; // uncomment this line if the MPU6050 is mounted upside-down
  mpu.calcOffsets(); // 计算陀螺仪和加速度计的偏移量
  Serial.println("Done!\n");
}

void loop() {
  mpu.update();
  
  if((millis()-timer)>10){ // print data every 10ms
	Serial.print("X : ");
	Serial.print(mpu.getAngleX());
	Serial.print("\tY : ");
	Serial.print(mpu.getAngleY());
	Serial.print("\tZ : ");
	Serial.println(mpu.getAngleZ());
	timer = millis();  
  }
}