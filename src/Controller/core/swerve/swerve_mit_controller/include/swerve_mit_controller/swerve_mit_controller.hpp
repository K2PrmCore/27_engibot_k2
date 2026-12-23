#ifndef SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
#define SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "engibot_controller_base/mit_controller_base.hpp"
#include "swerve_mit_controller/swerve_reference.hpp"

namespace engibot_controller
{

struct SwerveReference
{
    std::array<double, swerve_reference::joint_count> effort{};
};

class SwerveMitController final
    : public MitControllerBase<
          swerve_reference::joint_count, SwerveReference, swerve_reference::count,
          swerve_reference::reference_sequence, swerve_reference::enable_epoch>
{
public:
    using Frame = std::array<double, swerve_reference::count>;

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
};

}  // namespace engibot_controller

#endif  // SWERVE_MIT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
