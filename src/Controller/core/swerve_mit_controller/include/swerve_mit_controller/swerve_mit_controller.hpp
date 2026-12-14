#ifndef ENGIBOT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
#define ENGIBOT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "swerve_controller_interface/msg/swerve_effort_command.hpp"
#include "swerve_controller_interface/msg/swerve_enable_request.hpp"


namespace engibot_controller
{

class SwerveMitController final
    : public controller_interface::ChainableControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;
    using ReturnType = controller_interface::return_type;

    CallbackReturn on_init() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    std::vector<hardware_interface::CommandInterface>  on_export_reference_interfaces() override;

    bool on_set_chained_mode(bool chained_mode) override;
    ReturnType update_reference_from_subscribers() override;
    ReturnType update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    static constexpr std::size_t drive_steer_group_count = 4;
    static constexpr std::size_t joint_count = 2 * drive_steer_group_count;
    static constexpr std::size_t reference_sequence_index = joint_count;

    using TimePoint = std::chrono::steady_clock::time_point;
    using JointEfforts = std::array<double, joint_count>;

    struct Joint
    {
        std::string name;

        int position_command{-1};
        int velocity_command{-1};
        int effort_command{-1};
        int kp_command{-1};
        int kd_command{-1};
        int enable_command{-1};

        int feedback_age_state{-1};
        int error_label_state{-1};
    };

    struct ReceivedEffortCommand
    {
        JointEfforts effort{};
        TimePoint received_at{};
    };

    struct ReceivedEnableRequest
    {
        bool enable{false};
        TimePoint received_at{};
    };

private:
    bool bind_joint_interfaces();
    bool read_effort_reference(TimePoint now, JointEfforts & effort);
    bool read_feedback(bool & all_enabled) const;
    void write_commands(const JointEfforts & effort, bool enable);

    void effort_reference_callback(const swerve_controller_interface::msg::SwerveEffortCommand & message);
    void enable_callback(const swerve_controller_interface::msg::SwerveEnableRequest & message);

private:
    // 前四轴是驱动，后四轴是舵向。两组均按左前、左后、右后、右前排列。
    std::array<Joint, joint_count> joints_{};

    double feedback_timeout_s_{};
    double reference_timeout_s_{};
    double enable_timeout_s_{};

    rclcpp::Subscription<swerve_controller_interface::msg::SwerveEffortCommand>::SharedPtr effort_reference_subscription_;
    rclcpp::Subscription<swerve_controller_interface::msg::SwerveEnableRequest>::SharedPtr enable_subscription_;

    realtime_tools::RealtimeBuffer<ReceivedEffortCommand> effort_reference_buffer_;
    realtime_tools::RealtimeBuffer<ReceivedEnableRequest> enable_buffer_;

    TimePoint last_reference_at_{};
    double last_reference_sequence_{};
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER__SWERVE_MIT_CONTROLLER_HPP_
