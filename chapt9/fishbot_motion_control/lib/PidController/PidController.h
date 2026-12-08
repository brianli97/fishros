#ifndef __PIDCONTROLLER_H__ // 如果没有定义 __PIDCONTROLLER_H__
#define __PIDCONTROLLER_H__ // 定义 __PIDCONTROLLER_H__

class PidController {
// 定义一个PID控制器类
public:
    PidController() = default; // 默认构造函数
    PidController(float kp, float ki, float kd); // 构造函数，传入kp, ki, kd

private:
    float target_ = 0.0f;          // 目标值
    float out_min_ = 0.0f;         // 输出下限
    float out_max_ = 0.0f;         // 输出上限
    float kp_ = 0.0f;              // 比例增益
    float ki_ = 0.0f;              // 积分增益
    float kd_ = 0.0f;              // 微分增益
    // pid
    float error_sum_ = 0.0f;       // 误差累积和
    float derror_ = 0.0f;          // 误差变化率
    float error_last_ = 0.0f;      // 上一次误差
    float error_pre_ = 0.0f;       // 上上次误差
    float intergral_up_ = 2500; // 积分上限    

public:
    float update(float current);                    // 提供当前值返回下次输出值
    void update_target(float target);               // 更新目标值
    void update_pid(float kp, float ki, float kd);  // 更新PID参数
    void reset();                                   // 重置PID控制器
    void out_limit(float out_min, float out_max);   // 设置输出限制
};

#endif // __PIDCONTROLLER_H__
