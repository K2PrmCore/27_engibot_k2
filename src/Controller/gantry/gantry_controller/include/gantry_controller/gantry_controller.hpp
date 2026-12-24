#ifndef GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_
#define GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_

#include <array>
#include <cstdint>

#include "engibot_controller_base/mechanism_controller_base.hpp"

namespace engibot_controller
{

class GantryController final : public MechanismControllerBase<2>
{
public:
    GantryController();

private:
    using Base = MechanismControllerBase<2>;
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

    mit::JointGains<2> hold_gains_{};
    std::array<double, 2> velocity_kd_{2.5, 2.5};
    double max_vx_{0.5};
    double max_vy_{0.5};
    Base::PositionHold hold_{};
};

}  // namespace engibot_controller

#endif  // GANTRY_CONTROLLER__GANTRY_CONTROLLER_HPP_
