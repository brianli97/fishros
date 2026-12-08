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
constexpr float WHEEL_DIAMETER_M = 0.065f; // 轮径 65 mm
constexpr float TICKS_PER_REV = 2024.0f;   // 输出轴每圈实测计数（近似值）
constexpr float METERS_PER_TICK = PI * WHEEL_DIAMETER_M / TICKS_PER_REV;
constexpr uint32_t SPEED_SAMPLE_MS = 50;
constexpr uint32_t SPEED_PRINT_MS = 100;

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
    static bool speedInitialized = false;
    static uint32_t lastSampleMs = 0;
    static int32_t lastTicks[2] = {0, 0};
    static float speedMps[2] = {0.0f, 0.0f};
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

    // 首次进入 loop 时建立基准，之后用实际采样间隔计算速度。
    if (!speedInitialized) {
        lastTicks[0] = encoders[0].getTicks();
        lastTicks[1] = encoders[1].getTicks();
        lastSampleMs = now;
        lastPrintMs = now;
        speedInitialized = true;
    }
    const uint32_t elapsedMs = now - lastSampleMs;
    if (elapsedMs >= SPEED_SAMPLE_MS) {
        for (uint8_t i = 0; i < 2; ++i) {
            const int32_t ticks = encoders[i].getTicks();
            const int64_t deltaTicks = static_cast<int64_t>(ticks) - lastTicks[i];
            speedMps[i] = deltaTicks * METERS_PER_TICK * 1000.0f / elapsedMs;
            lastTicks[i] = ticks;
        }
        lastSampleMs = now;
    }

    if (now - lastPrintMs >= SPEED_PRINT_MS) {
        lastPrintMs = now;
        Serial.printf("Left speed=%.4f m/s, Right speed=%.4f m/s\r\n",
                      speedMps[0], speedMps[1]);
    }
    delay(1);
}
