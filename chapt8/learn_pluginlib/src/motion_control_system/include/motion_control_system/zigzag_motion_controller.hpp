#ifndef ZIGZAG_MOTION_CONTROLLER_HPP
#define ZIGZAG_MOTION_CONTROLLER_HPP

#include "motion_control_system/motion_control_interface.hpp"
namespace motion_control_system {

class ZigzagMotionController : public MotionController {
public:
    void start() override;
    void stop() override;
};
} // namespace motion_control_system

#endif // ZIGZAG_MOTION_CONTROLLER_HPP
