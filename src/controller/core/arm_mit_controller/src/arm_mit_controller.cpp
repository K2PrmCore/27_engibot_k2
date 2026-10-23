#include "arm_mit_controller/arm_mit_controller.hpp"
#include "arm_mit_controller/modes/disable_mode.hpp"
#include "arm_mit_controller/modes/gravity_mode.hpp"
#include "arm_mit_controller/modes/locking_mode.hpp"
#include "arm_mit_controller/modes/tracking_mode.hpp"

#include <algorithm>
#include <pluginlib/class_list_macros.hpp>
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace engibot_arm_controller{

/**
 *  LifecycleInterface
 *  params configure
 */

ArmMitController::ArmMitController() {}

CallbackReturn ArmMitController::on_init()
{
    auto_declare<std::vector<std::string>>("joints", {});

    auto_declare<std::vector<double>>("locking_kp", {});
    auto_declare<std::vector<double>>("locking_kd", {});

    auto_declare<std::vector<double>>("tracking_kp", {});
    auto_declare<std::vector<double>>("tracking_kd", {});

    auto_declare<std::vector<double>>("gravity_gains", {});
    auto_declare<std::vector<double>>("gravity_kd", {});

    auto_declare<std::string>("robot_description_topic", "/robot_description");
    auto_declare<std::string>("gravity_base_link", "engibot_arm_dummy_link");
    auto_declare<std::string>("gravity_tip_link", "engibot_arm_link_6");

    return CallbackReturn::SUCCESS;
}


CallbackReturn ArmMitController::on_configure(const rclcpp_lifecycle::State &)
{
    joint_names_ = get_node()->get_parameter("joints").as_string_array();

    if (joint_names_.size() != ArmDof) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Parameter joints must contain %zu names, got %zu",
            ArmDof, joint_names_.size());
        return CallbackReturn::ERROR;
    }

    //
    auto read_six = [this](
        const std::string & parameter_name,
        std::array<double, ArmDof> & output) -> bool
    {
        const auto values =
            get_node()->get_parameter(parameter_name).as_double_array();

        if (values.size() != ArmDof) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Parameter %s must contain %zu values, got %zu",
                parameter_name.c_str(), ArmDof, values.size());
            return false;
        }

        //
        if (!std::all_of(values.begin(), values.end(),
            [](double value) { return std::isfinite(value); })) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Parameter %s contains NaN or Inf",
                parameter_name.c_str());
            return false;
        }

        std::copy(values.begin(), values.end(), output.begin());
        return true;
    };

    JointGains locking_gains{};
    JointGains tracking_gains{};
    JointGains gravity_gains{};

    if (!read_six("locking_kp", locking_gains.kp) ||
        !read_six("locking_kd", locking_gains.kd) ||
        !read_six("tracking_kp", tracking_gains.kp) ||
        !read_six("tracking_kd", tracking_gains.kd) ||
        !read_six("gravity_kd", gravity_gains.kd)) {
        return CallbackReturn::ERROR;
    }

    gravity_gains.kp.fill(0.0);

    gravity_config_.base_link =
        get_node()->get_parameter("gravity_base_link").as_string();
    gravity_config_.tip_link =
        get_node()->get_parameter("gravity_tip_link").as_string();

    const auto robot_description_topic =
        get_node()->get_parameter(
            "robot_description_topic").as_string();

    if (robot_description_topic.empty()) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Parameter robot_description_topic must not be empty.");
        return CallbackReturn::ERROR;
    }

    if (!read_six("gravity_gains", gravity_config_.gravity_gains)) {
        return CallbackReturn::ERROR;
    }

    locking_mode_.configure(locking_gains);
    tracking_mode_.configure(tracking_gains);
    gravity_mode_.configure(gravity_gains);

    //
    rclcpp::QoS robot_description_qos(rclcpp::KeepLast(1));
    robot_description_qos.reliable();
    robot_description_qos.transient_local();

    robot_description_sub_ =
        get_node()->create_subscription<std_msgs::msg::String>(
            robot_description_topic,
            robot_description_qos,
            [this](std_msgs::msg::String::SharedPtr message)
            {
                robot_description_callback(message);
            });

    set_mode_service_ = get_node()->create_service<engibot_arm_controller_interface::srv::SetArmMode>(
    "~/set_mode",
    [this](
        const std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Request> request,
        std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Response> response)
    {
        set_arm_mode_callback(request, response);
    });

    return CallbackReturn::SUCCESS;

}

CallbackReturn ArmMitController::on_activate(const rclcpp_lifecycle::State &)
{
    pos_cmd_indices_.assign(6, -1);
    vel_cmd_indices_.assign(6, -1);
    eff_cmd_indices_.assign(6, -1);
    kp_cmd_indices_.assign(6, -1);
    kd_cmd_indices_.assign(6, -1);

    pos_state_indices_.assign(6, -1);
    vel_state_indices_.assign(6, -1);
    eff_state_indices_.assign(6, -1);

    for (size_t i = 0; i < 6; ++i) {
        const auto & joint = joint_names_[i];

        pos_cmd_indices_[i] = find_command_interface(joint, "position");
        vel_cmd_indices_[i] = find_command_interface(joint, "velocity");
        eff_cmd_indices_[i] = find_command_interface(joint, "effort");
        kp_cmd_indices_[i] = find_command_interface(joint, "kp");
        kd_cmd_indices_[i] = find_command_interface(joint, "kd");

        pos_state_indices_[i] = find_state_interface(joint, "position");
        vel_state_indices_[i] = find_state_interface(joint, "velocity");
        eff_state_indices_[i] = find_state_interface(joint, "effort");

        if (pos_cmd_indices_[i] < 0 ||
            vel_cmd_indices_[i] < 0 ||
            eff_cmd_indices_[i] < 0 ||
            kp_cmd_indices_[i] < 0 ||
            kd_cmd_indices_[i] < 0 ||
            pos_state_indices_[i] < 0 ||
            vel_state_indices_[i] < 0 ||
            eff_state_indices_[i] < 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Missing interface for joint %s", joint.c_str());
            return CallbackReturn::ERROR;
        }

    }

    if (!read_runtime_state()) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Cannot read initial arm state during activation");
        return CallbackReturn::ERROR;
    }

    if (reference_interfaces_.size() != ArmDof * 2) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Expected %zu reference interfaces, got %zu",
            ArmDof * 2, reference_interfaces_.size());
        return CallbackReturn::ERROR;
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        reference_interfaces_[i * 2] = state_.position[i];
        reference_interfaces_[i * 2 + 1] = 0.0;
    }

    target_.position = state_.position;
    target_.velocity.fill(0.0);
    target_.valid = false;

    mit_frame_ = ArmMitCommandFrame{};
    requested_mode_.store(ArmControlMode::DisableMode);
    current_active_mode_ = ArmControlMode::DisableMode;
    current_active_strategy_ = &disable_mode_;
    current_active_strategy_->onEnter(state_, target_);

    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMitController::on_deactivate(const rclcpp_lifecycle::State &)
{
    const ArmMitCommandFrame disable_frame{};

    if (!write_command_frame(disable_frame)) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "Failed to write disable frame during deactivation");
        return CallbackReturn::ERROR;
    }

    target_.valid = false;
    return CallbackReturn::SUCCESS;
}

/**
 *  ChainableControllerInterface HardwareInterface
 * 
 */

std::vector<hardware_interface::CommandInterface>
ArmMitController::on_export_reference_interfaces()
{
    reference_interfaces_.resize(ArmDof * 2);

    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(ArmDof * 2);

    for (std::size_t i = 0; i < ArmDof; ++i) {
        interfaces.emplace_back(
            std::string(get_node()->get_name()),
            joint_names_[i] + "/position",
            &reference_interfaces_[i * 2]);

        interfaces.emplace_back(
            std::string(get_node()->get_name()),
            joint_names_[i] + "/velocity",
            &reference_interfaces_[i * 2 + 1]);
    }

    return interfaces;
}

controller_interface::InterfaceConfiguration
ArmMitController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/position");
    config.names.push_back(joint + "/velocity");
    config.names.push_back(joint + "/effort");
    config.names.push_back(joint + "/kp");
    config.names.push_back(joint + "/kd");
    }

    return config;
}

controller_interface::InterfaceConfiguration
ArmMitController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto& joint : joint_names_) {
        config.names.push_back(joint + "/position");
        config.names.push_back(joint + "/velocity");
        config.names.push_back(joint + "/effort");
    }
    return config;
}

int ArmMitController::find_command_interface(const std::string & joint, const std::string & interface)
{
    for (size_t i = 0; i < command_interfaces_.size(); i++) {
        if (command_interfaces_[i].get_prefix_name() == joint &&
            command_interfaces_[i].get_interface_name() == interface) return static_cast<int>(i);
    }
    return -1;
}

int ArmMitController::find_state_interface(const std::string & joint, const std::string & interface)
{
    for (size_t i = 0; i < state_interfaces_.size(); i++) {
        if (state_interfaces_[i].get_prefix_name() == joint &&
            state_interfaces_[i].get_interface_name() == interface) return static_cast<int>(i);
    }
    return -1;
}

/**
 *  update write commands
 *  scale strategy
 */

controller_interface::return_type
ArmMitController::update_reference_from_subscribers()
{
    return controller_interface::return_type::OK;
}

bool ArmMitController::on_set_chained_mode(bool chained_mode)
{
    (void)chained_mode;
    return true;
}

controller_interface::return_type
ArmMitController::update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void)time;

    // 更新当前状态
    if(!read_runtime_state()){
        return controller_interface::return_type::ERROR;
    }

    if(reference_interfaces_.size() != ArmDof * 2){
        return controller_interface::return_type::ERROR;
    }

    for(std::size_t i=0; i < ArmDof; i++){
        target_.position[i] = reference_interfaces_[i * 2];
        target_.velocity[i] = reference_interfaces_[i * 2 + 1];
    }

    //
    target_.valid =
        is_in_chained_mode() &&
        std::all_of(
            target_.position.begin(),
            target_.position.end(),
            [](double value) { return std::isfinite(value); }) &&
        std::all_of(
            target_.velocity.begin(),
            target_.velocity.end(),
            [](double value) { return std::isfinite(value); });

    const ArmControlMode requested = requested_mode_.load();

    gravity_compensation_ = ArmGravityCompensation{};
    if (requested != ArmControlMode::DisableMode) {
        if (!compute_gravity_compensation()) {
            return controller_interface::return_type::ERROR;
        }
    }

    if(requested != current_active_mode_){
        ArmMode * next_strategy = strategy_for(requested);
        if (next_strategy == nullptr) 
            return controller_interface::return_type::ERROR;
        if (requested == ArmControlMode::TrackingMode && !target_.valid)
            return controller_interface::return_type::ERROR;

        current_active_strategy_->onExit();
        current_active_strategy_ = next_strategy;
        current_active_mode_ = requested;
        current_active_strategy_->onEnter(state_, target_);
    }

    mit_frame_ = ArmMitCommandFrame{};
    if (!current_active_strategy_->compute(
            state_,
            target_,
            gravity_compensation_,
            period.seconds(),
            mit_frame_)) {
        return controller_interface::return_type::ERROR;
    }

    if (!write_command_frame(mit_frame_)) {
        return controller_interface::return_type::ERROR;
    }

    return controller_interface::return_type::OK;
}

ArmMode * ArmMitController::strategy_for(ArmControlMode mode)
{
  switch (mode) {
    case ArmControlMode::DisableMode:
      return &disable_mode_;
    case ArmControlMode::GravityMode:
      return &gravity_mode_;
    case ArmControlMode::TrackingMode:
      return &tracking_mode_;
    case ArmControlMode::LockingMode:
      return &locking_mode_;
    default:
      return nullptr;
  }
}

bool ArmMitController::read_runtime_state()
{
  for (std::size_t i = 0; i < ArmDof; ++i) {
    const double position =
      state_interfaces_[static_cast<std::size_t>(pos_state_indices_[i])].get_value();
    const double velocity =
      state_interfaces_[static_cast<std::size_t>(vel_state_indices_[i])].get_value();
    const double effort =
      state_interfaces_[static_cast<std::size_t>(eff_state_indices_[i])].get_value();

    if (!std::isfinite(position) ||
        !std::isfinite(velocity) ||
        !std::isfinite(effort)) {
      return false;
    }

    state_.position[i] = position;
    state_.velocity[i] = velocity;
    state_.effort[i] = effort;
  }
  return true;
}

bool ArmMitController::write_command_frame(const ArmMitCommandFrame & frame)
{
    // 先校验整组六轴，任何一轴异常都不写入新命令。
    for (std::size_t i = 0; i < ArmDof; ++i) {
        if (!std::isfinite(frame.position[i]) ||
            !std::isfinite(frame.velocity[i]) ||
            !std::isfinite(frame.effort_ff[i]) ||
            !std::isfinite(frame.kp[i]) ||
            !std::isfinite(frame.kd[i]) ||
            frame.kp[i] < 0.0 ||
            frame.kd[i] < 0.0) {
            return false;
        }
    }

    // 校验全部通过后，再写入硬件命令接口。
    for (std::size_t i = 0; i < ArmDof; ++i) {
        command_interfaces_[pos_cmd_indices_[i]]
            .set_value(frame.position[i]);
        command_interfaces_[vel_cmd_indices_[i]]
            .set_value(frame.velocity[i]);
        command_interfaces_[eff_cmd_indices_[i]]
            .set_value(frame.effort_ff[i]);
        command_interfaces_[kp_cmd_indices_[i]]
            .set_value(frame.kp[i]);
        command_interfaces_[kd_cmd_indices_[i]]
            .set_value(frame.kd[i]);
    }
    return true;
}

/**
 *  ros2 callback
 */

void ArmMitController::robot_description_callback(
    const std_msgs::msg::String::SharedPtr message)
{
    if (!update_robot_description(message->data)) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Failed to build the gravity model from robot_description.");
        return;
    }

    RCLCPP_INFO(
        get_node()->get_logger(),
        "Gravity model is ready from /robot_description.");
}

void ArmMitController::set_arm_mode_callback(
  const std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Request> request,
  std::shared_ptr<engibot_arm_controller_interface::srv::SetArmMode::Response> response)
{
    switch (request->mode) {
        case engibot_arm_controller_interface::srv::SetArmMode::Request::MODE_DISABLE:
            requested_mode_.store(ArmControlMode::DisableMode);
            break;
        case engibot_arm_controller_interface::srv::SetArmMode::Request::MODE_GRAVITY:
            if (!kdl_is_ready()) {
                response->accepted = false;
                response->message =
                    "Gravity model is not ready; waiting for /robot_description.";
                return;
            }

            requested_mode_.store(ArmControlMode::GravityMode);
            break;
        case engibot_arm_controller_interface::srv::SetArmMode::Request::MODE_TRAJECTORY:
            if (!kdl_is_ready()) {
                response->accepted = false;
                response->message =
                    "Gravity model is not ready; waiting for /robot_description.";
                return;
            }

            requested_mode_.store(ArmControlMode::TrackingMode);
            break;
        case engibot_arm_controller_interface::srv::SetArmMode::Request::MODE_LOCK:
            if (!kdl_is_ready()) {
                response->accepted = false;
                response->message =
                    "Gravity model is not ready; waiting for /robot_description.";
                return;
            }

            requested_mode_.store(ArmControlMode::LockingMode);
            break;
        default:
        response->accepted = false;
        response->message = "Unknown arm mode";
        return;
    }

    response->accepted = true;
    response->message = "Mode request accepted";
}

/**
 *  load urdf cumpute kdl
 * 
 */
bool ArmMitController::update_robot_description(const std::string & urdf_string)
{
    auto solver = std::make_shared<KdlSolver>();

    if (!solver->init(
            urdf_string,
            gravity_config_.base_link,
            gravity_config_.tip_link)) {
        return false;
    }

    if (solver->get_num_joints() != ArmDof) {
        return false;
    }

    kdl_solver_buffer_.writeFromNonRT(solver);
    return true;
}

bool ArmMitController::kdl_is_ready()
{
    const auto * solver = kdl_solver_buffer_.readFromNonRT();
    return solver != nullptr && static_cast<bool>(*solver);
}

bool ArmMitController::compute_gravity_compensation()
{
    gravity_compensation_ = ArmGravityCompensation{};

    auto* solver = kdl_solver_buffer_.readFromRT();
    if (solver == nullptr || !*solver) {
        return false;
    }

    if (!(*solver)->compute_gravity_torque(
            state_.position, gravity_output_.gravity_raw_tau)) {
        return false;
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        const double torque =
            gravity_config_.gravity_gains[i] *
            gravity_output_.gravity_raw_tau[i];

        if (!std::isfinite(torque)) {
            return false;
        }

        gravity_output_.gravity_scaled_tau[i] = torque;
        gravity_compensation_.gravity_torque[i] = torque;
    }

    gravity_compensation_.valid = true;
    return true;
}


}   //namespace engibot_arm_controller

PLUGINLIB_EXPORT_CLASS(
  engibot_arm_controller::ArmMitController,
  controller_interface::ChainableControllerInterface)