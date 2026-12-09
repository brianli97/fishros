#include "Kinematics.h"
#include <cmath>


void Kinematics::set_motor_param(uint8_t id, float per_pulse_distance, int encoder_sign) {
    motor_param_[id].encoder_sign = encoder_sign;
    motor_param_[id].per_pulse_distance = per_pulse_distance;   /* 电动机每个脉冲前进距离 */
}

void Kinematics::set_wheel_distance(float wheel_distance) {
    wheel_distance_ = wheel_distance;   /* 设置轮子间距 */
}

/**
 * @brief 逆运动学计算，将线速度和角速度转换为左右轮的速度
 * @param linear_speed 线速度 (单位：mm/s)
 * @param angular_speed 角速度（单位：rad/s）
 * @param[out] out_left_speed 左轮速度 (单位：mm/s)
 * @param[out] out_right_speed 右轮速度 (单位：mm/s)
 */
void Kinematics::kinematic_inverse(float linear_speed, float angular_speed, float &out_left_speed, float &out_right_speed) {
    out_left_speed = linear_speed - (angular_speed * wheel_distance_) / 2.0;
    out_right_speed = linear_speed + (angular_speed * wheel_distance_) / 2.0;
}

/**
 * @brief 正运动学计算，将左右轮速度转换为线速度和角速度
 * @param left_speed 左轮速度 (单位：mm/s)
 * @param right_speed 右轮速度 (单位：mm/s)
 * @param[out] out_linear_speed 线速度 (单位：mm/s)
 * @param[out] out_angular_speed 角速度（单位：rad/s）
 */
void Kinematics::kinematic_forward(float left_speed, float right_speed, float &out_linear_speed, float &out_angular_speed) {
    // 两轮转速之和除以2
    out_linear_speed = (left_speed + right_speed) / 2.0;
    // 两轮转速之差除以轮距
    out_angular_speed = (right_speed - left_speed) / wheel_distance_;
}

/**
 * @brief 更新电动机速度和编码器数据
 * @param current_time 当前时间 (单位:ms)
 * @param left_tick 左轮编码器计数值
 * @param right_tick 右轮编码器计数值
 */
void Kinematics::update_motor_speed(uint32_t current_time, int32_t left_tick, int32_t right_tick) {
    if (!initialized_) {
        last_update_time = current_time;
        motor_param_[0].last_encoder_ticks = left_tick;
        motor_param_[1].last_encoder_ticks = right_tick;
        initialized_ = true;
        return; // 首次采样只建立基准
    }
    const uint32_t dt = current_time - last_update_time; // 支持 millis() 回绕
    if (dt == 0) {
        return; // 保留计数基准，等待下一次有效采样
    }
    last_update_time = current_time;
    const int32_t ticks[2] = {left_tick, right_tick};
    for (uint8_t i = 0; i < 2; ++i) {
        // 按 32 位计数器回绕计算有符号增量，要求单次变化小于半个计数范围。
        const uint32_t raw_delta = static_cast<uint32_t>(ticks[i]) -
                                   static_cast<uint32_t>(motor_param_[i].last_encoder_ticks);
        const int64_t delta = raw_delta <= INT32_MAX ? static_cast<int64_t>(raw_delta)
                                                    : static_cast<int64_t>(raw_delta) - (1LL << 32);
        motor_param_[i].last_encoder_ticks = ticks[i];
        motor_param_[i].motor_speed = motor_param_[i].encoder_sign * delta *
                                     motor_param_[i].per_pulse_distance * 1000.0f / dt;
    }
    if (wheel_distance_ > 0.0f) {
        update_odom(dt);
    }
}

// 传入电动机的编号 id 返回该编号电动机的速度
float Kinematics::get_motor_speed(uint8_t id) {
    return motor_param_[id].motor_speed;   /* 返回电动机速度 */
}

void Kinematics::update_odom(uint32_t dt) {
    // ms 转为 s
    float dt_s = (float)dt / 1000;

    // 运动学正解，计算机器人的线速度和角速度
    this->kinematic_forward(motor_param_[0].motor_speed, motor_param_[1].motor_speed, odom_.linear_speed, odom_.angle_speed);
    // 转换线速度单位(mm/s 转 m/s)
    odom_.linear_speed = odom_.linear_speed / 1000.0;

    // 使用采样区间的中间朝向投影位移，降低转弯时的积分误差。
    const float delta_angle = odom_.angle_speed * dt_s;
    const float middle_angle = odom_.angle + delta_angle * 0.5f;
    const float delta_distance = odom_.linear_speed * dt_s;
    odom_.x += delta_distance * std::cos(middle_angle);
    odom_.y += delta_distance * std::sin(middle_angle);
    TransAngleInPI(odom_.angle + delta_angle, odom_.angle);
}

odom_t &Kinematics::get_odom() {
    return odom_;
}

// 用于将角度转换到 -Π 到 Π 的范围内
void Kinematics::TransAngleInPI(float angle, float &out_angle) {
    out_angle = std::remainder(angle, 2.0f * PI);
}
