#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include <Arduino.h> /* 包含 Arduino 核心库 */

// 定义一个结构体用于存储电动机参数
typedef struct {
    float per_pulse_distance; /* 单个脉冲对应轮子前进距离 */
    float motor_speed; /* 编码器反馈速度，单位 mm/s */
    int encoder_sign = 1; /* 编码器方向校正，+1 保留，-1 取反 */
    int64_t last_encoder_ticks; /* 上一次编码器计数值 */
} motor_param_t;

typedef struct {
    float x;    /* 相对起点位置 x，m */
    float y;    /* 相对起点位置 y，m */
    float angle;    /* 朝向角，rad */
    float linear_speed; /* 线速度，m/s */
    float angle_speed;  /* 角速度，rad/s */
} odom_t;

/* 定义一个类用于处理机器人运动学 */
class Kinematics {
public:
    /* 构造函数，默认实现 */
    Kinematics() = default;
    /* 析构函数，默认实现 */
    ~Kinematics() = default;

    /* 设置电动机参数，包括编号和每个脉冲对应的轮子前进距离 */
    void set_motor_param(uint8_t id, float per_pulse_distance, int encoder_sign = 1);
    /* 设置轮子间距 */
    void set_wheel_distance(float wheel_distance);
    /* 逆运动学计算，将线速度和角速度转换为左右轮的速度 */
    void kinematic_inverse(float linear_speed, float angular_speed, float &out_left_speed, float &out_right_speed);
    /* 正运动学计算，将左右轮的速度转换为线速度和角速度 */
    void kinematic_forward(float left_speed, float right_speed, float &out_linear_speed, float &out_angular_speed);
    /* 更新电动机速度和编码器数据 */
    void update_motor_speed(uint32_t current_time, int32_t left_tick, int32_t right_tick);
    /* 获取电动机速度 */
    float get_motor_speed(uint8_t id);

    /* 获取里程计数据 */
    odom_t &get_odom();
    /* 用于将角度转换到 -Π 到 Π 的范围内 */
    static void TransAngleInPI(float angle, float &out_angle);

private:
    /* 内部调用，每次有效采样仅积分一次，dt 单位 ms */
    void update_odom(uint32_t dt);
    motor_param_t motor_param_[2]{}; /* 存储两个电动机的参数 */
    uint32_t last_update_time = 0; /* 上一次更新的时间戳 */
    float wheel_distance_ = 0.0f; /* 轮子间距 */

    bool initialized_ = false;
    odom_t odom_{};   /* 存储里程计信息 */
};

#endif // __KINEMATICS_H__