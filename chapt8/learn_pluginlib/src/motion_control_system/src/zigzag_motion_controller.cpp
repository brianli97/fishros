#include <iostream>
#include "motion_control_system/zigzag_motion_controller.hpp"
namespace motion_control_system {
void ZigzagMotionController::start() {
    // 实现Z 字形动作控制逻辑
    std::cout << "ZigzagMotionController::start" << std::endl;
}

void ZigzagMotionController::stop() {
    // 停止动作控制逻辑
    std::cout << "ZigzagMotionController::stop" << std::endl;
}
} // namespace motion_control_system

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(motion_control_system::ZigzagMotionController, motion_control_system::MotionController)
