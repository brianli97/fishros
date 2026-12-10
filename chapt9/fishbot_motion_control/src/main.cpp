#include <Arduino.h>
#include <cmath>
#include <Esp32PcntEncoder.h>
#include <esp_arduino_version.h>
#include <PidController.h>  // 引入PID控制器头文件
#include <Kinematics.h>

// 引入 micro-ROS 和 Wi-Fi 相关头文件
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>

#include <nav_msgs/msg/odometry.h>
#include <micro_ros_utilities/string_utilities.h>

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
constexpr float WHEEL_DIAMETER_MM = 65.0f; // 轮径 65 mm
constexpr float TICKS_PER_REV = 2024.0f;   // 输出轴每圈实测计数（近似值）
constexpr float MM_PER_TICK = PI * WHEEL_DIAMETER_MM / TICKS_PER_REV;
constexpr uint32_t SPEED_SAMPLE_MS = 50;
constexpr uint32_t SPEED_PRINT_MS = 100;

// 离散 PID：输入保留 m/s，Ki、Kd 按 50 ms 调用周期整定，以下仅为初始调试值。
constexpr float PID_KP = 300.0f;
constexpr float PID_KI = 10.0f;
constexpr float PID_KD = 0.0f;
// 以下数组下标：0 为左轮（电机 A），1 为右轮（电机 B）。
// 编码器方向校正：+1 保留计数方向，-1 取反，不改变电机转向。
// 正向 PWM 应对应正的反馈速度；若某路相反，将对应校正值变号。
constexpr int ENCODER_SIGN[2] = {-1, -1};
float targetMmps[2] = {0.0f, 0.0f}; // 左右轮目标速度（mm/s），由线速度、角速度逆解得到
float speedMmps[2] = {0.0f, 0.0f};  // 左右轮反馈速度（mm/s），由编码器计数计算并校正方向
int motorPwm[2] = {0, 0}; // PID 输出的 PWM 指令（-255～255），非实测值；正负表示方向，绝对值表示占空比大小

PidController pid_controller[2];  // 创建PID控制器对象数组
Kinematics kinematics;

constexpr uint32_t CMD_TIMEOUT_MS = 500;
portMUX_TYPE command_mux = portMUX_INITIALIZER_UNLOCKED;
struct VelocityCommand {
    float linear_mmps = 0.0f;
    float angular_radps = 0.0f;
    uint32_t received_ms = 0;
    bool valid = false;
};
VelocityCommand velocity_command; // 仅通过临界区读写；电机和运动学由 loop 独占。

struct MotorPins {
    uint8_t in1, in2, pwm, channel;
};

constexpr MotorPins MOTOR_A{MOTOR_A_IN1_PIN, MOTOR_A_IN2_PIN, MOTOR_A_PWM_PIN, 0};
constexpr MotorPins MOTOR_B{MOTOR_B_IN1_PIN, MOTOR_B_IN2_PIN, MOTOR_B_PWM_PIN, 1};

// 声明相关的结构体对象
rcl_allocator_t allocator;      // 内存分配器，用于动态内存分配管理
rclc_support_t support;         // 用于存储时钟、内存分配器和上下文，提供支持
rclc_executor_t executor;       // 执行器，用于管理订阅和计时器回调的执行
rcl_node_t node;                // 节点

rcl_subscription_t subscriber;  // 订阅者
geometry_msgs__msg__Twist sub_msg;  // 存储订阅到的速度消息

rcl_publisher_t odom_publisher; // 发布者
nav_msgs__msg__Odometry odom_msg;   // 里程计信息
rcl_timer_t timer;  // 定时器，可以定时调用某个函数
portMUX_TYPE odom_mux = portMUX_INITIALIZER_UNLOCKED;
odom_t odom_snapshot{}; // loop 更新，ROS 发布回调读取。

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

// 正值正转，负值反转，0 停止；PWM 指令范围为 -255～255。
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
    const uint32_t now = millis();
    if (!initialized) {
        kinematics.update_motor_speed(now, encoders[0].getTicks(), encoders[1].getTicks());
        lastSampleMs = now;
        initialized = true;
        return;
    }
    const uint32_t dt = now - lastSampleMs;
    if (dt < SPEED_SAMPLE_MS) {
        return;
    }
    lastSampleMs = now;
    // 同一次采样更新轮速与里程计，PID 直接使用这份反馈。
    kinematics.update_motor_speed(now, encoders[0].getTicks(), encoders[1].getTicks());
    for (uint8_t i = 0; i < 2; ++i) {
        speedMmps[i] = kinematics.get_motor_speed(i);
        // mm/s 转为 m/s，沿用原 PID 增益和积分限幅。
        pid_controller[i].update_target(targetMmps[i] / 1000.0f);
        if (targetMmps[i] == 0.0f) {
            // 停机时清积分，避免残留输出；保持滑行停止方式。
            pid_controller[i].reset();
            motorPwm[i] = 0;
        } else {
            motorPwm[i] = (int)pid_controller[i].update(speedMmps[i] / 1000.0f);
        }
    }
    if (targetMmps[0] == 0.0f && targetMmps[1] == 0.0f) {
        stopMotors();
    } else {
        setMotorSpeed(MOTOR_A, motorPwm[0]);
        setMotorSpeed(MOTOR_B, motorPwm[1]);
        digitalWrite(STBY_PIN, HIGH);
    }
}

void twist_callback(const void *msg_in) {
    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);
    const float linear = static_cast<float>(msg->linear.x * 1000.0);
    const float angular = static_cast<float>(msg->angular.z);
    const bool finite = std::isfinite(linear) && std::isfinite(angular);
    const uint32_t now = millis();
    portENTER_CRITICAL(&command_mux);
    velocity_command.linear_mmps = finite ? linear : 0.0f;
    velocity_command.angular_radps = finite ? angular : 0.0f;
    velocity_command.received_ms = now;
    velocity_command.valid = finite;
    portEXIT_CRITICAL(&command_mux);
}

// 在定时器回调函数中完成话题发布
void callback_publisher(rcl_timer_t *timer, int64_t last_call_time) {
    if (timer == nullptr) {
        return;
    }
    (void)last_call_time;
    portENTER_CRITICAL(&odom_mux);
    const odom_t odom = odom_snapshot;
    portEXIT_CRITICAL(&odom_mux);
    int64_t stamp = rmw_uros_epoch_millis();    // 获取当前时间
    odom_msg.header.stamp.sec = static_cast<int32_t>(stamp / 1000); // 秒部分
    // 纳秒部分
    odom_msg.header.stamp.nanosec = static_cast<uint32_t>((stamp % 1000) * 1000000LL);
    odom_msg.pose.pose.position.x = odom.x;
    odom_msg.pose.pose.position.y = odom.y;
    odom_msg.pose.pose.orientation.w = cos(odom.angle * 0.5);
    odom_msg.pose.pose.orientation.x = 0;
    odom_msg.pose.pose.orientation.y = 0;
    odom_msg.pose.pose.orientation.z = sin(odom.angle * 0.5);
    odom_msg.twist.twist.angular.z = odom.angle_speed;
    odom_msg.twist.twist.linear.x = odom.linear_speed;

    // 发布里程计
    if (rcl_publish(&odom_publisher, &odom_msg, NULL) != RCL_RET_OK) {
        Serial.printf("error: odom publisher failed!\r\n");
    }
}

// 初始化失败时撤销指令，使 loop 停车，并终止当前 ROS 任务。
void checkRosInit(rcl_ret_t result, const char *step) {
    if (result == RCL_RET_OK) {
        return;
    }
    Serial.printf("micro-ROS %s failed: %d\n", step, static_cast<int>(result));
    portENTER_CRITICAL(&command_mux);
    velocity_command.valid = false;
    portEXIT_CRITICAL(&command_mux);
    vTaskDelete(NULL);
}

// 单独创建一个任务运行 micro-ROS，相当于一个线程
void micro_ros_task(void *parameter) {
    // 1.设置传输协议并延时等待设置完成
    IPAddress agent_ip;
    agent_ip.fromString("192.168.31.233");    // 主机的IP地址
    set_microros_wifi_transports("Redmi_00FA", "lyb21478965", agent_ip, 8888);
    delay(2000);    // 等待wifi连接
    // 2.初始化内存分配器
    allocator = rcl_get_default_allocator();
    // 3.初始化 support
    checkRosInit(rclc_support_init(&support, 0, NULL, &allocator), "support init");
    // 4.初始化节点 fishbot_motion_control
    checkRosInit(rclc_node_init_default(&node, "fishbot_motion_control", "", &support), "node init");
    // 5.初始化执行器
    const unsigned int num_handles = 2;
    checkRosInit(rclc_executor_init(&executor, &support.context, num_handles, &allocator), "executor init");
    checkRosInit(rclc_subscription_init_best_effort(
        &subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"), "subscription init");
    checkRosInit(rclc_executor_add_subscription(&executor, &subscriber, &sub_msg, &twist_callback, ON_NEW_DATA), "add subscription");
    // 6.初始化发布者和定时器
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, "odom");
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, "base_footprint");
    checkRosInit(rclc_publisher_init_best_effort(
        &odom_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom"), "odom publisher init");
    // 7.时间同步
    for (int attempt = 0; attempt < 5 && !rmw_uros_epoch_synchronized(); ++attempt) {
        const rmw_ret_t sync_result = rmw_uros_sync_session(1000);
        if (sync_result != RMW_RET_OK) {
            Serial.printf("Time sync attempt %d failed\n", attempt + 1);
        }
    }
    if (!rmw_uros_epoch_synchronized()) {
        checkRosInit(RCL_RET_ERROR, "time sync (restart ESP32 to retry)");
        return;
    }
    // 8. 每 50 ms 发布一次里程计。
    checkRosInit(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), callback_publisher), "odom timer init");
    checkRosInit(rclc_executor_add_timer(&executor, &timer), "add odom timer");
    Serial.println("micro-ROS ready: /cmd_vel, /odom (20 Hz)");
    // 循环执行器
    const rcl_ret_t spin_result = rclc_executor_spin(&executor);
    Serial.printf("micro-ROS executor stopped: %d\n", static_cast<int>(spin_result));
    portENTER_CRITICAL(&command_mux);
    velocity_command.valid = false;
    portEXIT_CRITICAL(&command_mux);
    vTaskDelete(NULL);
}

void setup() {
    Serial.begin(115200);
    // 初始化PID控制器参数
    for (auto &pid : pid_controller) {
        pid.update_pid(PID_KP, PID_KI, PID_KD);
        pid.out_limit(-255.0f, 255.0f);
    }
    // 初始化轮子间距和电动机参数
    kinematics.set_wheel_distance(175.0f); // 左右轮中心间距，单位 mm
    kinematics.set_motor_param(0, MM_PER_TICK, ENCODER_SIGN[0]); // 左轮，每个编码器计数对应的距离，单位 mm
    kinematics.set_motor_param(1, MM_PER_TICK, ENCODER_SIGN[1]); // 右轮，每个编码器计数对应的距离，单位 mm

    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, LOW);
    if (MOTOR_A_ENCODER_A_PIN < 0 || MOTOR_A_ENCODER_B_PIN < 0 ||
        MOTOR_B_ENCODER_A_PIN < 0 || MOTOR_B_ENCODER_B_PIN < 0) {
        while (true) {
            Serial.println("Configure the four encoder GPIO macros in main.cpp first");
            delay(1000);
        }
    }
    // 初始化编码器。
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

    // 创建任务运行 micro_ros_task
    const BaseType_t task_result = xTaskCreate(micro_ros_task,     // 任务函数 
                "micro_ros",        // 任务名称
                10240,              // 任务堆栈大小（字节）
                NULL,               // 传递给任务函数的参数       
                1,                  // 任务优先级
                NULL                // 任务句柄
    );
    if (task_result != pdPASS) {
        Serial.println("micro-ROS task creation failed; motors remain stopped");
    }
}

void loop() {
    static uint32_t lastPrintMs = 0;
    VelocityCommand command;
    portENTER_CRITICAL(&command_mux);
    command = velocity_command;
    portEXIT_CRITICAL(&command_mux);
    const uint32_t now = millis();
    const bool active = command.valid &&
                        static_cast<uint32_t>(now - command.received_ms) < CMD_TIMEOUT_MS;
    kinematics.kinematic_inverse(active ? command.linear_mmps : 0.0f,
                                 active ? command.angular_radps : 0.0f,
                                 targetMmps[0], targetMmps[1]);
    motorSpeedControl();
    const odom_t current_odom = kinematics.get_odom();
    portENTER_CRITICAL(&odom_mux);
    odom_snapshot = current_odom;
    portEXIT_CRITICAL(&odom_mux);

    if (now - lastPrintMs >= SPEED_PRINT_MS) {
        lastPrintMs = now;
        Serial.printf("Left target=%.1f speed=%.1f PWM=%d | Right target=%.1f speed=%.1f PWM=%d (mm/s)\r\n",
                      targetMmps[0], speedMmps[0], motorPwm[0],
                      targetMmps[1], speedMmps[1], motorPwm[1]);

        Serial.printf("x=%.4f m, y=%.4f m, angle=%.4f rad\r\n", kinematics.get_odom().x, kinematics.get_odom().y, kinematics.get_odom().angle);
    }
    delay(1);
}
