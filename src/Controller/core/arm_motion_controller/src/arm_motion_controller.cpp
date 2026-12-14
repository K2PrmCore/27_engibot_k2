#include "arm_motion_controller/arm_motion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <urdf/model.h>

namespace engibot_arm_controller {

using ReturnType = controller_interface::return_type;

CallbackReturn ArmMotionController::on_init()
{
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("mit_controller_name", "arm_mit_controller");
    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<double>("feedback_timeout_s", 0.1);

    auto_declare<std::string>("follow_target_topic", "~/follow_target");
    auto_declare<double>("follow_target_timeout_s", 0.2);
    auto_declare<double>("trajectory_duration_s", 0.5);
    auto_declare<double>("max_joint_velocity", 0.5);
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMotionController::on_configure(const rclcpp_lifecycle::State &)
{
    joint_names_ = get_node()->get_parameter("joints").as_string_array();
    mit_controller_name_ = get_node()->get_parameter("mit_controller_name").as_string();
    feedback_timeout_s_ = get_node()->get_parameter("feedback_timeout_s").as_double();
    follow_target_timeout_s_ = get_node()->get_parameter("follow_target_timeout_s").as_double();
    const auto follow_target_topic = get_node()->get_parameter("follow_target_topic").as_string();

    if (joint_names_.size() != ArmDof || mit_controller_name_.empty() || follow_target_topic.empty() ||
        !std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0 ||
        !std::isfinite(follow_target_timeout_s_) || follow_target_timeout_s_ <= 0.0) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid arm joints, controller, topic or timeout");
        return CallbackReturn::ERROR;
    }
    if (!configure_follow()) {
        return CallbackReturn::ERROR;
    }

    follow_target_subscription_ = get_node()->create_subscription<JointState>(
        follow_target_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](const JointState & message) { follow_target_callback(message); });
    set_strategy_service_ = get_node()->create_service<SetMotionStrategy>(
        "~/set_motion_strategy",
        [this](const std::shared_ptr<SetMotionStrategy::Request> request,
            std::shared_ptr<SetMotionStrategy::Response> response) {
            set_motion_strategy_callback(request, response);
        });
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMotionController::on_activate(const rclcpp_lifecycle::State &)
{
    stop_strategy();
    requested_strategy_.writeFromNonRT({});
    if (!bind_joint_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Incomplete arm motion interfaces");
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMotionController::on_deactivate(const rclcpp_lifecycle::State &)
{
    stop_strategy();
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMotionController::on_error(const rclcpp_lifecycle::State &)
{
    stop_strategy();
    return CallbackReturn::SUCCESS;
}

CallbackReturn ArmMotionController::on_shutdown(const rclcpp_lifecycle::State &)
{
    stop_strategy();
    return CallbackReturn::SUCCESS;
}

bool ArmMotionController::configure_follow()
{
    auto model_urdf_path = get_node()->get_parameter("model_urdf_path").as_string();
    urdf::Model model;
    try {
        if (model_urdf_path.empty()) {
            model_urdf_path = ament_index_cpp::get_package_share_directory("engibot_description")
                + "/urdf/engibot_arm_dynamic.urdf";
        }
        if (!model.initFile(model_urdf_path)) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to load %s", model_urdf_path.c_str());
            return false;
        }
    } catch (const std::exception & exception) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to load arm limits: %s", exception.what());
        return false;
    }

    ArmFollowConfig config;
    config.trajectory_duration_s = get_node()->get_parameter("trajectory_duration_s").as_double();
    config.max_joint_velocity = get_node()->get_parameter("max_joint_velocity").as_double();
    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto joint = model.getJoint(joint_names_[i]);
        if (joint_names_[i] != "joint_" + std::to_string(i + 1) ||
            !joint || joint->type != urdf::Joint::REVOLUTE || !joint->limits) {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid arm joint or order: %s", joint_names_[i].c_str());
            return false;
        }
        config.lower_limit[i] = joint->limits->lower;
        config.upper_limit[i] = joint->limits->upper;
        config.max_velocity[i] = joint->limits->velocity;
    }
    if (!follow_strategy_.configure(config)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid Follow duration or joint limits");
        return false;
    }
    return true;
}

controller_interface::InterfaceConfiguration
ArmMotionController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joint_names_) {
        const auto prefix = mit_controller_name_ + "/" + joint;
        config.names.emplace_back(prefix + "/position");
        config.names.emplace_back(prefix + "/velocity");
    }
    config.names.emplace_back(mit_controller_name_ + "/reference_sequence");
    return config;
}

controller_interface::InterfaceConfiguration
ArmMotionController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : joint_names_) {
        config.names.emplace_back(joint + "/position");
        config.names.emplace_back(joint + "/velocity");
        config.names.emplace_back(joint + "/feedback_age");
        config.names.emplace_back(joint + "/error_label");
    }
    return config;
}

bool ArmMotionController::bind_joint_interfaces()
{
    if (command_interfaces_.size() != ArmDof * 2 + 1 || state_interfaces_.size() != ArmDof * 4) {
        return false;
    }
    const auto bind = [](const auto & interfaces, const std::string & name, std::size_t & index) {
        const auto match = std::find_if(interfaces.begin(), interfaces.end(),
            [&](const auto & handle) { return handle.get_name() == name; });
        if (match == interfaces.end()) {
            return false;
        }
        index = static_cast<std::size_t>(match - interfaces.begin());
        return true;
    };

    for (std::size_t i = 0; i < ArmDof; ++i) {
        auto & joint = joints_[i];
        const auto & name = joint_names_[i];
        const auto prefix = mit_controller_name_ + "/" + name;
        if (!bind(command_interfaces_, prefix + "/position", joint.position_command) ||
            !bind(command_interfaces_, prefix + "/velocity", joint.velocity_command) ||
            !bind(state_interfaces_, name + "/position", joint.position_state) ||
            !bind(state_interfaces_, name + "/velocity", joint.velocity_state) ||
            !bind(state_interfaces_, name + "/feedback_age", joint.feedback_age_state) ||
            !bind(state_interfaces_, name + "/error_label", joint.error_label_state)) {
            return false;
        }
    }
    return bind(command_interfaces_, mit_controller_name_ + "/reference_sequence", reference_sequence_command_);
}

ReturnType ArmMotionController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
    const auto request = *requested_strategy_.readFromRT();
    if (request.strategy == MotionStrategyType::Idle) {
        stop_strategy();
        return ReturnType::OK;
    }

    const auto & sample = *follow_sample_.readFromRT();
    const auto now = SteadyClock::now();
    const auto timeout = std::chrono::duration<double>(follow_target_timeout_s_);
    const double dt = period.seconds();
    if (!sample.target.follow.valid || sample.target_at < request.requested_at ||
        now - sample.target_at > timeout || !std::isfinite(dt) || dt <= 0.0 ||
        !read_runtime_state()) {
        stop_strategy();
        return ReturnType::OK;
    }

    const bool sync = command_interfaces_[reference_sequence_command_].get_value() == sync_reference_sequence;
    if (sync || active_request_at_ != request.requested_at || sample.target_at - last_target_at_ > timeout) {
        stop_strategy();
    }
    if (!current_active_strategy_) {
        current_active_strategy_ = &follow_strategy_;
        current_active_strategy_->onEnter(state_, time);
        active_request_at_ = request.requested_at;
    }
    last_target_at_ = sample.target_at;

    MotionOutput frame{};
    if (!current_active_strategy_->update(state_, sample.target, time, dt, frame) ||
        !frame.valid || !write_command_frame(frame)) {
        stop_strategy();
    }
    return ReturnType::OK;
}

void ArmMotionController::stop_strategy()
{
    if (current_active_strategy_) {
        current_active_strategy_->onExit();
        current_active_strategy_ = nullptr;
    }
}

bool ArmMotionController::read_runtime_state()
{
    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto & joint = joints_[i];
        const double position = state_interfaces_[joint.position_state].get_value();
        const double velocity = state_interfaces_[joint.velocity_state].get_value();
        const double feedback_age_s = state_interfaces_[joint.feedback_age_state].get_value();
        const double error_label = state_interfaces_[joint.error_label_state].get_value();
        if (!std::isfinite(position) || !std::isfinite(velocity) ||
            !std::isfinite(feedback_age_s) || feedback_age_s < 0.0 ||
            feedback_age_s > feedback_timeout_s_ || (error_label != 0.0 && error_label != 1.0)) {
            return false;
        }
        state_.position[i] = position;
        state_.velocity[i] = velocity;
    }
    return true;
}

bool ArmMotionController::write_command_frame(const MotionOutput & frame)
{
    for (std::size_t i = 0; i < ArmDof; ++i) {
        if (!std::isfinite(frame.position[i]) || !std::isfinite(frame.velocity[i])) {
            return false;
        }
    }

    for (std::size_t i = 0; i < ArmDof; ++i) {
        command_interfaces_[joints_[i].position_command].set_value(frame.position[i]);
        command_interfaces_[joints_[i].velocity_command].set_value(frame.velocity[i]);
    }
    // 序号只在十二项全部写完后提交，重激活时接着上次计数。
    reference_sequence_ = reference_sequence_ < max_reference_sequence ? reference_sequence_ + 1.0 : 0.0;
    command_interfaces_[reference_sequence_command_].set_value(reference_sequence_);
    return true;
}

void ArmMotionController::follow_target_callback(const JointState & message)
{
    if (message.name.size() != ArmDof || message.position.size() != ArmDof) {
        return;
    }
    FollowSample sample;
    sample.target_at = SteadyClock::now();
    // 无时间戳时从接收计时，有时间戳时扣除传输耗时，控制周期只读稳态时钟。
    const auto & stamp = message.header.stamp;
    if (stamp.sec != 0 || stamp.nanosec != 0) {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
            return;
        }
        const auto now = get_node()->now();
        const auto age = now - rclcpp::Time(stamp, now.get_clock_type());
        if (age.nanoseconds() < 0 || age.seconds() > follow_target_timeout_s_) {
            return;
        }
        sample.target_at -= std::chrono::nanoseconds(age.nanoseconds());
    }
    for (std::size_t i = 0; i < ArmDof; ++i) {
        const auto match = std::find(message.name.begin(), message.name.end(), joint_names_[i]);
        if (match == message.name.end()) {
            return;
        }
        const double position = message.position[static_cast<std::size_t>(match - message.name.begin())];
        if (!std::isfinite(position)) {
            return;
        }
        sample.target.follow.position[i] = position;
    }
    sample.target.follow.valid = true;
    follow_sample_.writeFromNonRT(sample);
}

void ArmMotionController::set_motion_strategy_callback(
    const std::shared_ptr<SetMotionStrategy::Request> request,
    std::shared_ptr<SetMotionStrategy::Response> response)
{
    MotionStrategyType strategy;
    switch (request->strategy) {
        case SetMotionStrategy::Request::IDLE:
            strategy = MotionStrategyType::Idle;
            break;
        case SetMotionStrategy::Request::FOLLOW:
            strategy = MotionStrategyType::Follow;
            break;
        default:
            response->accepted = false;
            response->message = "Unsupported motion strategy";
            return;
    }

    requested_strategy_.writeFromNonRT({strategy, SteadyClock::now()});
    response->accepted = true;
    response->message = "Motion strategy request accepted";
}

}  // namespace engibot_arm_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_arm_controller::ArmMotionController,
    controller_interface::ControllerInterface)
