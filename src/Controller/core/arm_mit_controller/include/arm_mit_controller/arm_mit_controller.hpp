#ifndef ENGIBOT_CONTROLLER__ARM_CONTROLLER_HPP_
#define ENGIBOT_CONTROLLER__ARM_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include "arm_dynamics/cartesian_solver.hpp"
#include "arm_mit_controller/modes/arm_mode_basicclass.hpp"
#include "arm_mit_controller/modes/disable_mode.hpp"
#include "arm_mit_controller/modes/gravity_mode.hpp"
#include "arm_mit_controller/modes/locking_mode.hpp"
#include "arm_mit_controller/modes/tracking_mode.hpp"
#include "engibot_arm_controller_interface/srv/set_arm_mode.hpp"

namespace engibot_arm_controller {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ArmMitController : public controller_interface::ChainableControllerInterface {
public:
    CallbackReturn on_init() override;
    CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
    bool on_set_chained_mode(bool chained_mode) override;
    controller_interface::return_type update_reference_from_subscribers() override;
    controller_interface::return_type update_and_write_commands(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    using SetArmMode = engibot_arm_controller_interface::srv::SetArmMode;
    using SteadyClock = std::chrono::steady_clock;
    using TimePoint = SteadyClock::time_point;

    struct JointInterfaces {
        std::size_t position_command;
        std::size_t velocity_command;
        std::size_t effort_command;
        std::size_t kp_command;
        std::size_t kd_command;
        std::size_t enable_command;

        std::size_t position_state;
        std::size_t velocity_state;
        std::size_t effort_state;
        std::size_t feedback_age_state;
        std::size_t error_label_state;
    };

    enum class FeedbackStatus { Invalid, Fault, NotAllEnabled, EnableLost, Enabled };

    bool bind_joint_interfaces();
    FeedbackStatus read_runtime_state();
    bool write_command_frame(const ArmMitCommandFrame & frame, bool enable);
    bool compute_gravity_compensation();

    void reset_controller();
    void disable();
    void set_active_mode(ArmControlMode mode);
    void reset_reference();
    ArmControlMode update_tracking_reference(TimePoint now, bool entering);
    controller_interface::return_type write_mode(ArmControlMode mode, double dt);

    void set_arm_mode_callback(
        const std::shared_ptr<SetArmMode::Request> request,
        std::shared_ptr<SetArmMode::Response> response);

    std::vector<std::string> joint_names_;
    std::array<JointInterfaces, ArmDof> joints_{};
    double feedback_timeout_s_{};
    double reference_timeout_s_{};
    double enable_timeout_s_{};
    std::optional<TimePoint> enable_started_at_;
    std::array<bool, ArmDof> enable_acknowledged_{};

    rclcpp::Service<SetArmMode>::SharedPtr set_mode_service_;
    // 服务只投递一次请求，只有控制周期修改期望模式和实际模式。
    std::atomic<std::optional<ArmControlMode>> pending_mode_{std::nullopt};
    ArmControlMode requested_mode_{ArmControlMode::DisableMode};
    ArmControlMode current_active_mode_{ArmControlMode::DisableMode};

    DisableMode disable_mode_;
    GravityMode gravity_mode_;
    LockingMode locking_mode_;
    TrackingMode tracking_mode_;
    ArmMode * current_active_strategy_{&disable_mode_};

    ArmState state_{};
    ArmTarget target_{};
    double last_reference_sequence_{-1.0};
    TimePoint tracking_requested_at_{};
    TimePoint last_reference_at_{};

    ArmDynamicsModel gravity_model_;
    std::string model_urdf_path_;
    std::string gravity_model_path_;
    std::array<double, ArmDof> gravity_gains_{};
    ArmGravityCompensation gravity_compensation_{};
};

}  // namespace engibot_arm_controller

#endif  // ENGIBOT_CONTROLLER__ARM_CONTROLLER_HPP_
