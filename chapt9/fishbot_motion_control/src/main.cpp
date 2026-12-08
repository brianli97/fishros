#include <Arduino.h>
#include <Esp32PcntEncoder.h>
#include <esp_arduino_version.h>
#include <PidController.h>  // 引入PID控制器头文件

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
constexpr float WHEEL_DIAMETER_M = 0.065f; // 轮径 65 mm
constexpr float TICKS_PER_REV = 2024.0f;   // 输出轴每圈实测计数（近似值）
constexpr float METERS_PER_TICK = PI * WHEEL_DIAMETER_M / TICKS_PER_REV;
constexpr uint32_t SPEED_SAMPLE_MS = 50;
constexpr uint32_t SPEED_PRINT_MS = 100;

// 离散 PID：Ki、Kd 按 50 ms 调用周期整定，以下仅为初始调试值。
constexpr float PID_KP = 300.0f;
constexpr float PID_KI = 10.0f;
constexpr float PID_KD = 0.0f;
constexpr float TEST_SPEED_MPS = 0.15f;
// 正向 PWM 时测速应为正；若某路相反，将对应值改为 -1。
constexpr int ENCODER_SIGN[2] = {-1, -1};
float targetMps[2] = {TEST_SPEED_MPS, TEST_SPEED_MPS};
float speedMps[2] = {0.0f, 0.0f};
int motorPwm[2] = {0, 0};

PidController pid_controller[2];  // 创建PID控制器对象数组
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

void motorSpeedControl() {
    static bool initialized = false;
    static uint32_t lastSampleMs = 0;
    static int32_t lastTicks[2] = {0, 0};
    const uint32_t now = millis();
    if (!initialized) {
        for (uint8_t i = 0; i < 2; ++i) {
            lastTicks[i] = encoders[i].getTicks();
        }
        lastSampleMs = now;
        initialized = true;
        return;
    }
    const uint32_t dt = now - lastSampleMs;
    if (dt < SPEED_SAMPLE_MS) {
        return;
    }
    lastSampleMs = now;
    for (uint8_t i = 0; i < 2; ++i) {
        const int32_t ticks = encoders[i].getTicks();
        const int64_t deltaTicks = static_cast<int64_t>(ticks) - lastTicks[i];
        lastTicks[i] = ticks;
        speedMps[i] = ENCODER_SIGN[i] * deltaTicks * METERS_PER_TICK * 1000.0f / dt;
        pid_controller[i].update_target(targetMps[i]);
        if (targetMps[i] == 0.0f) {
            // 停机时清积分，避免残留输出；保持滑行停止方式。
            pid_controller[i].reset();
            motorPwm[i] = 0;
        } else {
            motorPwm[i] = (int)pid_controller[i].update(speedMps[i]);
        }
    }
    if (targetMps[0] == 0.0f && targetMps[1] == 0.0f) {
        stopMotors();
    } else {
        setMotorSpeed(MOTOR_A, motorPwm[0]);
        setMotorSpeed(MOTOR_B, motorPwm[1]);
        digitalWrite(STBY_PIN, HIGH);
    }
}

void setup() {
    Serial.begin(115200);
    for (auto &pid : pid_controller) {
        pid.update_pid(PID_KP, PID_KI, PID_KD);
        pid.out_limit(-255.0f, 255.0f);
    }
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
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();

    motorSpeedControl();

    if (now - lastPrintMs >= SPEED_PRINT_MS) {
        lastPrintMs = now;
        Serial.printf("Left target=%.3f speed=%.4f PWM=%d | Right target=%.3f speed=%.4f PWM=%d (m/s)\r\n",
                      targetMps[0], speedMps[0], motorPwm[0],
                      targetMps[1], speedMps[1], motorPwm[1]);
    }
    delay(1);
}
