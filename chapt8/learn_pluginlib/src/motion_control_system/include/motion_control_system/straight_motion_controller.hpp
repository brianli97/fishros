#ifndef STRAIGHT_MOTION_CONTROLLER_HPP
#define STRAIGHT_MOTION_CONTROLLER_HPP

#include "motion_control_system/motion_control_interface.hpp"
namespace motion_control_system {

class StraightMotionController : public MotionController {
public:
    void start() override;
    void stop() override;
};
} // namespace motion_control_system

#endif // STRAIGHT_MOTION_CONTROLLER_HPP
