#ifndef GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_
#define GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "gantry_mit_controller/gantry_reference.hpp"


namespace engibot_controller
{

struct GantryMotionSpec
{

    struct target
    {
        std::array<double, gantry_reference::joint_count> position{};
        std::array<double, gantry_reference::joint_count> velocity{};
        // gantry_reference::TimePoint received_at{};
    };
    




};


}  // namespace engibot_controller

#endif  // GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_
