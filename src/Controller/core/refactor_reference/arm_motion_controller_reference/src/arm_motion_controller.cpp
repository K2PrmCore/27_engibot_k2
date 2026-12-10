#include "arm_motion_controller_reference/arm_motion_controller.hpp"
#include "arm_motion_controller_reference/strategies/motion_types.hpp"

#include <algorithm>
#include <cmath>

namespace engibot_arm_controller{

using CallbackReturn = controller_interface::CallbackReturn;

controller_interface::CallbackReturn
    ArmMotionController::on_init()
{
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("mit_controller_name", "arm_mit_controller");
    auto_declare<std::string>("follow_topic", "");
    auto_declare<double>("follow_target_timeout", 0.2);

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn 
    ArmMotionController::on_configure(const rclcpp_lifecycle::State &)
{

    joint_names_ = get_node()->get_parameter("joints").as_string_array();
    if (joint_names_.size() != MotionDof) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Parameter joints must contain %zu names, got %zu",
            MotionDof, joint_names_.size());
        return CallbackReturn::ERROR;
    }

    mit_controller_name_ = get_node()->get_parameter("mit_controller_name").as_string();
    if (mit_controller_name_.empty()) {
        RCLCPP_ERROR(get_node()->get_logger(),
        "mit_controller_name must not be empty");
        return controller_interface::CallbackReturn::ERROR;
    }

    const auto follow_topic = get_node()->get_parameter("follow_topic").as_string();
    const double follow_target_timeout =
        get_node()->get_parameter("follow_target_timeout").as_double();
    if (!std::isfinite(follow_target_timeout) || follow_target_timeout <= 0.0) {
        RCLCPP_ERROR(get_node()->get_logger(), "follow_target_timeout must be positive and finite");
        return CallbackReturn::ERROR;
    }
    follow_target_timeout_ = std::chrono::duration<double>(follow_target_timeout);

    follow_subscription_.reset();
    if (!follow_topic.empty()) {
        follow_subscription_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
            follow_topic, rclcpp::SensorDataQoS().keep_last(1),
            [this](const sensor_msgs::msg::JointState & message) {
                receive_follow_target(message);
            });
    }

    set_strategy_service_ = 
        get_node()->create_service<engibot_arm_controller_interface::srv::SetMotionStrategy>(
            "~/set_motion_strategy",
            [this](
                const std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Request> request,
                std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Response> response)
            {
                set_motion_strategy_callback(request, response);
            });

    if (!follow_strategy_.configure()) {
        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
    ArmMotionController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type =
        controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto& joint : joint_names_) {
        const auto prefix = mit_controller_name_ + "/" + joint;
        config.names.push_back(prefix + "/position");
        config.names.push_back(prefix + "/velocity");
    }

    return config;
}

controller_interface::InterfaceConfiguration
    ArmMotionController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type =
        controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto& joint : joint_names_) {
        config.names.push_back(joint + "/position");
        config.names.push_back(joint + "/velocity");
    }

    return config;
}

int ArmMotionController::find_command_interface(const std::string & full_name)
{
    for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
        // The prefix is the MIT controller name; the interface includes joint/field.
        if (command_interfaces_[i].get_name() == full_name) return static_cast<int>(i);
    }
    return -1;
}

int ArmMotionController::find_state_interface(const std::string & joint, const std::string & interface)
{
    for (size_t i = 0; i < state_interfaces_.size(); i++) {
        if (state_interfaces_[i].get_prefix_name() == joint &&
            state_interfaces_[i].get_interface_name() == interface) return static_cast<int>(i);
    }
    return -1;
}

 controller_interface::CallbackReturn
    ArmMotionController::on_activate(const rclcpp_lifecycle::State &)
{
    for (size_t i = 0; i < MotionDof; ++i) {
        const auto & joint = joint_names_[i];
        const auto command_joint = mit_controller_name_ + "/" + joint;

        pos_cmd_indices_[i] = find_command_interface(command_joint + "/position");
        vel_cmd_indices_[i] = find_command_interface(command_joint + "/velocity");

        pos_state_indices_[i] = find_state_interface(joint, "position");
        vel_state_indices_[i] = find_state_interface(joint, "velocity");

        if (pos_cmd_indices_[i] < 0 ||
            vel_cmd_indices_[i] < 0 ||
            pos_state_indices_[i] < 0 ||
            vel_state_indices_[i] < 0) {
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


    activated_at_ = SteadyClock::now();
    requested_strategy_.store(MotionStrategyType::Hold);
    active_strategy_type_ = MotionStrategyType::Hold;
    active_strategy_ = &hold_strategy_;
    active_strategy_->onEnter(state_, get_node()->now());

    return CallbackReturn::SUCCESS;

}

controller_interface::return_type
    ArmMotionController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
    const double dt = period.seconds();

    //isfinite() 查是否是有限数值（排除NaN无效数值，和+-Inf正负无穷），或者小于等于零，否则false
    //主要检查进入控制计算的关键浮点数据，以及准备输出的控制命令
    if (!std::isfinite(dt) || dt <= 0.0) {
        return controller_interface::return_type::ERROR;
    }

    if (!read_runtime_state()) {
        return controller_interface::return_type::ERROR;
    }

    const auto requested = requested_strategy_.load();
    if (requested != active_strategy_type_) {
        MotionStrategy* next_strategy = strategy_for(requested);

        if (next_strategy == nullptr) {
            return controller_interface::return_type::ERROR;
        }

        active_strategy_->onExit();
        active_strategy_ = next_strategy;
        active_strategy_type_ = requested;
        active_strategy_->onEnter(state_, time);
    }

    output_frame_ = MotionOutput{};

    MotionTarget target{};
    if (active_strategy_type_ == MotionStrategyType::Follow) {
        const auto & sample = *follow_buffer_.readFromRT();
        const auto now = SteadyClock::now();
        if (sample.target.valid && sample.received_at >= activated_at_ &&
            now - sample.received_at <= follow_target_timeout_) {
            target.followtarget = sample.target;
        }
    }

    const bool success = active_strategy_->update(state_, target, time, dt, output_frame_);

    if (!success || !output_frame_.valid) {
        return controller_interface::return_type::ERROR;
    }

    if (!write_command_frame(output_frame_)) {
        return controller_interface::return_type::ERROR;
    }

    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn
    ArmMotionController::on_deactivate(const rclcpp_lifecycle::State &)
{

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
    ArmMotionController::on_error(const rclcpp_lifecycle::State &)
{

    return CallbackReturn::SUCCESS;
}

bool ArmMotionController::read_runtime_state()
{
    MotionState next_state{};

    for (std::size_t i = 0; i < MotionDof; ++i) {
        const double position =
        state_interfaces_[static_cast<std::size_t>(pos_state_indices_[i])].get_value();
        const double velocity =
        state_interfaces_[static_cast<std::size_t>(vel_state_indices_[i])].get_value();

        if (!std::isfinite(position) ||
            !std::isfinite(velocity)) {
        return false;
        }

        next_state.position[i] = position;
        next_state.velocity[i] = velocity;
    }
    state_ = next_state;

    return true;
}

bool ArmMotionController::write_command_frame(const MotionOutput & frame)
{
    // 先校验整组六轴，任何一轴异常都不写入新命令。
    for (std::size_t i = 0; i < MotionDof; ++i) {
        if (!std::isfinite(frame.position[i]) ||
            !std::isfinite(frame.velocity[i])) {
            return false;
        }
    }

    // 校验全部通过后，再写入下游 MIT 控制器的 reference 句柄。
    for (std::size_t i = 0; i < MotionDof; ++i) {
        command_interfaces_[pos_cmd_indices_[i]]
            .set_value(frame.position[i]);
        command_interfaces_[vel_cmd_indices_[i]]
            .set_value(frame.velocity[i]);
    }

    return true;
}

MotionStrategy * ArmMotionController::strategy_for(MotionStrategyType strategy)
{
    switch (strategy)
    {
    case MotionStrategyType::Hold:
        return &hold_strategy_;
    case MotionStrategyType::Follow:
        return &follow_strategy_;
    default:
        return nullptr;
    }
}

void ArmMotionController::receive_follow_target(const sensor_msgs::msg::JointState & message)
{
    // Leader and controlled joints have separate names. Index i pairs their axes.
    constexpr std::array<const char *, MotionDof> leader_joint_names{
        "tele_joint_1", "tele_joint_2", "tele_joint_3",
        "tele_joint_4", "tele_joint_5", "tele_joint_6",
    };

    FollowSample sample{};
    sample.received_at = SteadyClock::now();
    sample.target.valid = message.name.size() == message.position.size();

    for (std::size_t i = 0; sample.target.valid && i < MotionDof; ++i) {
        const auto * name = leader_joint_names[i];
        const auto joint = std::find(message.name.begin(), message.name.end(), name);
        if (joint == message.name.end() ||
            std::find(joint + 1, message.name.end(), name) != message.name.end()) {
            sample.target.valid = false;
            break;
        }
        const auto index = static_cast<std::size_t>(joint - message.name.begin());
        sample.target.position[i] = message.position[index];
        sample.target.valid = std::isfinite(sample.target.position[i]);
    }
    follow_buffer_.writeFromNonRT(sample);
}

void ArmMotionController::set_motion_strategy_callback(
  const std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Request> request,
  std::shared_ptr<engibot_arm_controller_interface::srv::SetMotionStrategy::Response> response)
{
    switch (request->strategy) {
        case engibot_arm_controller_interface::srv::SetMotionStrategy::Request::HOLD:
            requested_strategy_.store(MotionStrategyType::Hold);
            break;
        case engibot_arm_controller_interface::srv::SetMotionStrategy::Request::FOLLOW:
            requested_strategy_.store(MotionStrategyType::Follow);
            break;
        default:
            response->accepted = false;
            response->message = "Unknown motion stratefy";
            return;
    }

    response->accepted = true;
    response->message = "Motion strategy request accepted";
}


}





#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  engibot_arm_controller::ArmMotionController,
  controller_interface::ControllerInterface)

