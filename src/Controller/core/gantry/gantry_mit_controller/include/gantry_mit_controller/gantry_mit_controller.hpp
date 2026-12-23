#ifndef GANTRY_MIT_CONTROLLER__GANTRY_MIT_CONTROLLER_HPP_
#define GANTRY_MIT_CONTROLLER__GANTRY_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_controller_base.hpp"
#include "engibot_controller_base/mit_gains.hpp"
#include "gantry_mit_controller/gantry_reference.hpp"

namespace engibot_controller
{

struct GantryReference
{
    std::array<double, gantry_reference::joint_count> position{};
    std::array<double, gantry_reference::joint_count> velocity{};
};

class GantryMitController final
    : public MitControllerBase<
          gantry_reference::joint_count, GantryReference, gantry_reference::count,
          gantry_reference::reference_sequence, gantry_reference::enable_epoch>
{
public:
    using Frame = std::array<double, gantry_reference::count>;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    std::vector<std::string> reference_names() const override;
    bool on_set_chained_mode(bool chained_mode) override;

private:
    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void reset_controller() override;
    void cleanup_controller() override;

    bool bind_joint_interfaces();
    ReferenceDecodeResult decode_reference(
        mit::TimePoint now, const Authorization & authorization,
        const Frame & frame, Reference & reference) override;
    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) override;

    mit::JointGains<gantry_reference::joint_count> gains_{};
};

}  // namespace engibot_controller

#endif  // GANTRY_MIT_CONTROLLER__GANTRY_MIT_CONTROLLER_HPP_
