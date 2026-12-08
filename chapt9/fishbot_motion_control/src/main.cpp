#include <Arduino.h>
#include <esp_arduino_version.h>

#define STBY_PIN 4
#define MOTOR_A_IN1_PIN 5
#define MOTOR_A_IN2_PIN 6
#define MOTOR_A_PWM_PIN 7
#define MOTOR_B_IN1_PIN 15
#define MOTOR_B_IN2_PIN 16
#define MOTOR_B_PWM_PIN 17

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
    if (!setupMotor(MOTOR_A) || !setupMotor(MOTOR_B)) {
        Serial.println("Motor PWM initialization failed");
        while (true) {
            delay(1000); // 保持待机，禁止启动电机
        }
    }
}

void loop() {
    digitalWrite(STBY_PIN, HIGH);
    setMotorSpeed(MOTOR_A, 100);
    setMotorSpeed(MOTOR_B, 200);
    delay(2000);

    stopMotors();
    delay(500); // 反转前留出停转时间

    digitalWrite(STBY_PIN, HIGH);
    setMotorSpeed(MOTOR_A, -100);
    setMotorSpeed(MOTOR_B, -200);
    delay(2000);

    stopMotors();
    delay(2000);
}
