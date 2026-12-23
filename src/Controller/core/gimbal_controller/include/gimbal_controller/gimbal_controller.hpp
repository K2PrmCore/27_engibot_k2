#ifndef GIMBAL_CONTROLLER__GIMBAL_CONTROLLER_HPP_
#define GIMBAL_CONTROLLER__GIMBAL_CONTROLLER_HPP_

#include <array>
#include <cstdint>

#include "engibot_controller_base/mechanism_controller_base.hpp"

namespace engibot_controller
{

class GimbalController final : public MechanismControllerBase<1>
{
public:
    GimbalController();

private:
    using Base = MechanismControllerBase<1>;
    using Feedback = Base::Feedback;
    using JointCommands = Base::JointCommands;
    using CommandSnapshot = Base::CommandSnapshot;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    void stop_mechanism() override;
    bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const override;
    bool on_enter_running(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt) override;
    bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) override;

    double max_yaw_rate_{2.0};
    mit::JointGains<1> hold_gains_{};
    std::array<double, 1> velocity_kd_{5.0};
    Base::PositionHold hold_{};
};

}  // namespace engibot_controller

#endif  // GIMBAL_CONTROLLER__GIMBAL_CONTROLLER_HPP_
