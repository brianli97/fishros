#include <iostream>
#include "motion_control_system/straight_motion_controller.hpp"
namespace motion_control_system {
void StraightMotionController::start() {
    // 实现直线动作控制逻辑
    std::cout << "StraightMotionController::start" << std::endl;
}

void StraightMotionController::stop() {
    // 停止动作控制逻辑
    std::cout << "StraightMotionController::stop" << std::endl;
}
} // namespace motion_control_system

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(motion_control_system::StraightMotionController, motion_control_system::MotionController)
