#include "Kinematics.h"


void Kinematics::set_motor_param(uint8_t id, float per_pulse_distance) {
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
void Kinematics::update_motor_speed(uint64_t current_time, int32_t left_tick, int32_t right_tick) {
    // 计算出自上次更新以来经过的时间 dt
    uint32_t dt = current_time - last_update_time;
    last_update_time = current_time;

    // 计算电动机1和电动机2的编码器读数变化量 dtick1 和 dtick2
    int32_t dtick1 = left_tick - motor_param_[0].last_encoder_ticks;
    int32_t dtick2 = right_tick - motor_param_[1].last_encoder_ticks;
    motor_param_[0].last_encoder_ticks = left_tick;
    motor_param_[1].last_encoder_ticks = right_tick;

    // 轮子速度计算
    motor_param_[0].motor_speed = float(dtick1 * motor_param_[0].per_pulse_distance) / dt * 1000;
    motor_param_[1].motor_speed = float(dtick1 * motor_param_[1].per_pulse_distance) / dt * 1000;
}

// 传入电动机的编号 id 返回该编号电动机的速度
int16_t Kinematics::get_motor_speed(uint8_t id) {
    return motor_param_[id].motor_speed;   /* 返回电动机速度 */
}