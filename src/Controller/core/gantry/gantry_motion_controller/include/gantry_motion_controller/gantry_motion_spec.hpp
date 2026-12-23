#ifndef GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_
#define GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "gantry_mit_controller/gantry_reference.hpp"

namespace engibot_controller
{

// 龙门 6 槽布局：0-3 两轴位置/速度交错，4 序号，5 授权代次。
struct GantryMotionSpec
{
    struct Target
    {
        std::array<double, gantry_reference::joint_count> position{};
        std::array<double, gantry_reference::joint_count> velocity{};
        bool hold{false};
    };

    struct Reference
    {
        std::array<double, gantry_reference::joint_count> position{};
        std::array<double, gantry_reference::joint_count> velocity{};
    };

    using Frame = std::array<double, gantry_reference::count>;

    static constexpr std::size_t reference_count = gantry_reference::count;
    static constexpr std::size_t sequence_slot = gantry_reference::reference_sequence;
    static constexpr std::size_t epoch_slot = gantry_reference::enable_epoch;
    static constexpr operator_command::Channel channel =
        operator_command::Channel::Gantry;

    static std::vector<std::string> reference_names()
    {
        return gantry_reference::names(gantry_reference::joint_names);
    }

    static void encode(const Reference & reference, Frame & frame)
    {
        for (std::size_t joint = 0; joint < gantry_reference::joint_count; ++joint) {
            frame[gantry_reference::position(joint)] = reference.position[joint];
            frame[gantry_reference::velocity(joint)] = reference.velocity[joint];
        }
    }
};

}  // namespace engibot_controller

#endif  // GANTRY_MOTION_CONTROLLER__GANTRY_MOTION_SPEC_HPP_
