#ifndef GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_
#define GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_controller_base.hpp"
#include "engibot_controller_base/mit_gains.hpp"
#include "gimbal_mit_controller/gimbal_reference.hpp"

namespace engibot_controller
{

struct GimbalReference
{
    std::array<double, gimbal_reference::joint_count> position{};
    std::array<double, gimbal_reference::joint_count> velocity{};
};

class GimbalMitController final
    : public MitControllerBase<
          gimbal_reference::joint_count, GimbalReference, gimbal_reference::count,
          gimbal_reference::reference_sequence, gimbal_reference::enable_epoch>
{
public:
    using Frame = std::array<double, gimbal_reference::count>;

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

    mit::JointGains<gimbal_reference::joint_count> gains_{};
};

}  // namespace engibot_controller

#endif  // GIMBAL_MIT_CONTROLLER__GIMBAL_MIT_CONTROLLER_HPP_
