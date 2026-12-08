#include "PidController.h"
#include "Arduino.h"

PidController::PidController(float kp, float ki, float kd) {
    reset();    // 初始化控制器
    update_pid(kp, ki, kd);  // 更新PID参数
}

float PidController::update(float current) {
    // 计算误差及其变化率
    float error = target_ - current;    // 计算误差
    derror_ = error - error_last_;      // 计算误差变化率
    error_last_ = error;                // 更新上一次误差为当前误差

    // 计算积分项并进行积分限制
    error_sum_ += error;                // 累积误差
    if (error_sum_ > intergral_up_) {   // 积分上限
        error_sum_ = intergral_up_;
    } else if (error_sum_ < -1 * intergral_up_) { // 积分下限
        error_sum_ = -1 * intergral_up_;
    }

    // 计算控制输出值
    float output = kp_ * error + ki_ * error_sum_ + kd_ * derror_; // PID公式计算输出

    // 控制输出限幅
    if (output > out_max_) {             // 输出上限
        output = out_max_;
    } else if (output < out_min_) {      // 输出下限
        output = out_min_;
    }

    return output;
}

void PidController::update_target(float target) {
    target_ = target;   // 更新控制目标值
}

void PidController::update_pid(float kp, float ki, float kd) {
    reset();    // 重置控制器状态
    kp_ = kp;   // 更新比例增益
    ki_ = ki;   // 更新积分增益
    kd_ = kd;   // 更新微分增益
}

void PidController::reset() {
    // 重置控制器状态
    error_sum_ = 0.0f;  // 误差累积和
    derror_ = 0.0f; // 误差变化率
    error_last_ = 0.0f; // 上一次误差
}

void PidController::out_limit(float out_min, float out_max) {
    out_min_ = out_min; // 控制输出最小值
    out_max_ = out_max; // 控制输出最大值
}