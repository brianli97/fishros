#include <Arduino.h>
#define TRIG 21 // 设定发送引脚
#define ECHO 20 // 设定接收引脚

// setup 函数, 启动时调用一次
void setup() {
    Serial.begin(115200);
    pinMode(TRIG, OUTPUT);  // 设置输出模式
    pinMode(ECHO, INPUT);   // 设置为输入状态
}

// loop 函数, 循环调用
void loop() {
    // 产生一个10 us的高脉冲去触发超声波
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);  // 延时 10 us
    digitalWrite(TRIG, LOW);

    double delta_time = pulseIn(ECHO, HIGH); // 读取高电平持续时间，注意返回值，单位us
    float detect_distance = delta_time * 0.0343 / 2; // 计算距离，单位cm，声速 0.0343cm/us
    Serial.printf("Distance: %.2f cm\n", detect_distance); // 输出距离值
    delay(500); 
}
