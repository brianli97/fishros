#include <Arduino.h>
#include <Esp32PcntEncoder.h>
#include <esp_arduino_version.h>

#define STBY_PIN 4
#define MOTOR_A_IN1_PIN 5
#define MOTOR_A_IN2_PIN 6
#define MOTOR_A_PWM_PIN 7
#define MOTOR_B_IN1_PIN 15
#define MOTOR_B_IN2_PIN 16
#define MOTOR_B_PWM_PIN 17

// 电机 A 为左电机，电机 B 为右电机；C1、C2 分别为编码器 A、B 相。
#define MOTOR_A_ENCODER_A_PIN 10
#define MOTOR_A_ENCODER_B_PIN 11
#define MOTOR_B_ENCODER_A_PIN 12
#define MOTOR_B_ENCODER_B_PIN 13

Esp32PcntEncoder encoders[2];

constexpr uint32_t PWM_FREQUENCY = 5000;
constexpr uint8_t PWM_RESOLUTION = 8; // 占空比范围：0～255

struct MotorPins {
    uint8_t in1, in2, pwm, channel;
};

constexpr MotorPins MOTOR_A{MOTOR_A_IN1_PIN, MOTOR_A_IN2_PIN, MOTOR_A_PWM_PIN, 0};
constexpr MotorPins MOTOR_B{MOTOR_B_IN1_PIN, MOTOR_B_IN2_PIN, MOTOR_B_PWM_PIN, 1};

void writePwm(const MotorPins &motor, uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(motor.pwm, duty);
#else
    ledcWrite(motor.channel, duty);
#endif
}

bool setupMotor(const MotorPins &motor) {
    pinMode(motor.in1, OUTPUT);
    pinMode(motor.in2, OUTPUT);
    digitalWrite(motor.in1, LOW);
    digitalWrite(motor.in2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!ledcAttachChannel(motor.pwm, PWM_FREQUENCY, PWM_RESOLUTION, motor.channel)) {
        return false;
    }
#else
    if (ledcSetup(motor.channel, PWM_FREQUENCY, PWM_RESOLUTION) == 0) {
        return false;
    }
    ledcAttachPin(motor.pwm, motor.channel);
#endif
    writePwm(motor, 0);
    return true;
}

// 正值正转，负值反转，0 停止；速度范围为 -255～255。
void setMotorSpeed(const MotorPins &motor, int speed) {
    speed = constrain(speed, -255, 255);
    writePwm(motor, 0); // 切换方向前先撤掉驱动
    digitalWrite(motor.in1, speed > 0 ? HIGH : LOW);
    digitalWrite(motor.in2, speed < 0 ? HIGH : LOW);
    writePwm(motor, speed < 0 ? -speed : speed);
}

void stopMotors() {
    digitalWrite(STBY_PIN, LOW); // 待机，电机输出为高阻态
    setMotorSpeed(MOTOR_A, 0);
    setMotorSpeed(MOTOR_B, 0);
}

void setup() {
    Serial.begin(115200);
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, LOW);
    if (MOTOR_A_ENCODER_A_PIN < 0 || MOTOR_A_ENCODER_B_PIN < 0 ||
        MOTOR_B_ENCODER_A_PIN < 0 || MOTOR_B_ENCODER_B_PIN < 0) {
        while (true) {
            Serial.println("Configure the four encoder GPIO macros in main.cpp first");
            delay(1000);
        }
    }
    // 库在单元 0 初始化时安装中断服务，因此必须先初始化单元 0。
    if (!encoders[0].init(0, MOTOR_A_ENCODER_A_PIN, MOTOR_A_ENCODER_B_PIN) ||
        !encoders[1].init(1, MOTOR_B_ENCODER_A_PIN, MOTOR_B_ENCODER_B_PIN)) {
        Serial.println("Encoder initialization failed");
        while (true) {
            delay(1000);
        }
    }
    if (!setupMotor(MOTOR_A) || !setupMotor(MOTOR_B)) {
        Serial.println("Motor PWM initialization failed");
        while (true) {
            delay(1000); // 保持待机，禁止启动电机
        }
    }
}

void loop() {
    static uint8_t phase = 0;
    static bool phaseStarted = false;
    static uint32_t phaseStartMs = 0;
    static uint32_t lastPrintMs = 0;
    constexpr uint32_t phaseDurationMs[] = {2000, 2000, 2000, 2000};
    const uint32_t now = millis();

    // 使用 millis() 切换运动阶段，让 loop 持续读取编码器。
    if (!phaseStarted || now - phaseStartMs >= phaseDurationMs[phase]) {
        if (phaseStarted) {
            phase = (phase + 1) % 4;
        }
        phaseStarted = true;
        phaseStartMs = now;
        if (phase == 0 || phase == 2) {
            const int direction = phase == 0 ? 1 : -1;
            setMotorSpeed(MOTOR_A, direction * 100);
            setMotorSpeed(MOTOR_B, direction * 100);
            digitalWrite(STBY_PIN, HIGH);
            Serial.printf("%s: both motors start\r\n",
                          phase == 0 ? "Forward" : "Reverse");
        } else {
            stopMotors();
            Serial.println("Standby: 2000 ms");
        }
    }

    if (now - lastPrintMs >= 100) {
        lastPrintMs = now;
        Serial.printf("Left ticks=%ld, Right ticks=%ld\r\n",
                      (long)encoders[0].getTicks(),
                      (long)encoders[1].getTicks());
    }
    delay(1);
}
