#ifndef ENGIBOT_CONTROLLER__GANTRY_MIT_CONTROLLER_HPP_
#define ENGIBOT_CONTROLLER__GANTRY_MIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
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
    : public MitControllerBase<gantry_reference::joint_count, GantryReference>
{
public:
    // ROS interfaces
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    // Chainable interfaces
    std::vector<std::string> reference_names() const override;
    bool on_set_chained_mode(bool chained_mode) override;

private:
    // Lifecycle
    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    CallbackReturn activate_controller() override;
    void reset_controller() override;
    void cleanup_controller() override;

    // Constants and types
    struct ReferenceCache
    {
        std::uint64_t epoch{0};
        mit::TimePoint accepted_at{};
        Reference reference{};
    };

    // Reference, feedback and motor enable
    bool bind_joint_interfaces();
    void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) override;
    bool read_reference(
        mit::TimePoint now, const Authorization & authorization, Reference & reference) override;

    // Output and reset
    bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) override;
    void on_command_error(mit::TimePoint now) override;
    void clear_reference_cache() override;

    // Parameters
    mit::JointGains<gantry_reference::joint_count> gains_{};

    // State across ticks
    ReferenceCache reference_cache_{};
};

}   //namespace engibot_controller

#endif
