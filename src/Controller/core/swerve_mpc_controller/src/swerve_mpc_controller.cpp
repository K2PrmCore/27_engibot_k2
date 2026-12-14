#include "swerve_mpc_controller/swerve_mpc_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <pthread.h>
#include <sched.h>
#include <controller_interface/helpers.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace engibot_controller
{
using namespace swerve_mpc;

namespace
{
using Clock = std::chrono::steady_clock;

constexpr std::array joint_names{
    "front_left_wheel2steer_joint",
    "rear_left_wheel2steer_joint",
    "rear_right_wheel2steer_joint",
    "front_right_wheel2steer_joint",
    "front_left_steer2dummy_joint",
    "rear_left_steer2dummy_joint",
    "rear_right_steer2dummy_joint",
    "front_right_steer2dummy_joint"
};
static_assert(joint_names.size() == joint_count);

constexpr std::size_t velocity_start = 0;
constexpr std::size_t position_start = velocity_start + joint_count;
constexpr std::size_t feedback_age_start = position_start + module_count;
constexpr std::size_t error_label_start = feedback_age_start + joint_count;
constexpr std::uint64_t max_reference_sequence = (std::uint64_t{1} << 53) - 1;
constexpr auto solver_period = std::chrono::milliseconds(4);

double elapsed_s(Clock::time_point now, Clock::time_point then)
{
    return std::chrono::duration<double>(now - then).count();
}

}  // namespace

SwerveMpcController::~SwerveMpcController()
{
    stop_solver();
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_init()
{
    try {
        auto_declare<std::string>("mit_controller_name", "swerve_mit_controller");
        auto_declare<std::string>("cmd_topic", "/swerve/cmd_vel");
        auto_declare<std::string>("imu_topic", "/chassis/imu");
        auto_declare<double>("cmd_timeout_s", 1.0);
        auto_declare<double>("imu_timeout_s", 0.1);
        auto_declare<double>("feedback_timeout_s", 0.1);
        auto_declare<double>("solution_timeout_s", prediction_dt);
        auto_declare<double>("power_limit_w", default_power_limit_w);
        // Initial tracking gains from the reference MPC configuration, in joint units.
        auto_declare<std::vector<double>>("drive_kd", {0.4, 0.4, 0.4, 0.4});
        auto_declare<std::vector<double>>("steer_kp", {3.5, 2.0, 2.0, 2.0});
        auto_declare<std::vector<double>>("steer_kd", {0.1, 0.1, 0.1, 0.1});
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare MPC parameters: %s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_configure(
    const rclcpp_lifecycle::State &)
{
    const auto node = get_node();
    try {
        mit_controller_name_ = node->get_parameter("mit_controller_name").as_string();
        const auto cmd_topic = node->get_parameter("cmd_topic").as_string();
        const auto imu_topic = node->get_parameter("imu_topic").as_string();
        if (mit_controller_name_.empty() || cmd_topic.empty() || imu_topic.empty()) {
            throw std::invalid_argument("Expected a MIT controller name, cmd_topic and imu_topic");
        }
        cmd_timeout_s_ = node->get_parameter("cmd_timeout_s").as_double();
        imu_timeout_s_ = node->get_parameter("imu_timeout_s").as_double();
        feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
        solution_timeout_s_ = node->get_parameter("solution_timeout_s").as_double();
        for (double timeout : {cmd_timeout_s_, imu_timeout_s_, feedback_timeout_s_, solution_timeout_s_}) {
            if (!std::isfinite(timeout) || timeout <= 0.0) {
                throw std::invalid_argument("Timeouts must be finite and positive");
            }
        }
        if (solution_timeout_s_ > prediction_dt) {
            throw std::invalid_argument("solution_timeout_s exceeds the first prediction step");
        }
        const auto read_gains = [&node](const std::string & name, ModuleValues & gains) {
            const auto values = node->get_parameter(name).as_double_array();
            if (values.size() != module_count ||
                !std::all_of(values.begin(), values.end(), [](double v) {
                    return std::isfinite(v) && v >= 0.0;
                })) {
                throw std::invalid_argument(name + " requires four finite nonnegative gains");
            }
            std::copy(values.begin(), values.end(), gains.begin());
        };
        read_gains("drive_kd", gains_.drive_kd);
        read_gains("steer_kp", gains_.steer_kp);
        read_gains("steer_kd", gains_.steer_kd);
        power_limit_w_ = node->get_parameter("power_limit_w").as_double();
        solver_ = std::make_unique<Solver>(power_limit_w_);

        cmd_subscription_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
            cmd_topic, rclcpp::QoS(1),
            [this](const geometry_msgs::msg::TwistStamped & msg) {
                const auto & twist = msg.twist;
                command_buffer_.writeFromNonRT(Command{
                    {twist.linear.x, twist.linear.y, twist.angular.z}, Clock::now()});
            });
        // imu_topic must supply angular velocity in the chassis frame.
        imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic, rclcpp::SensorDataQoS().keep_last(1),
            [this](const sensor_msgs::msg::Imu & msg) {
                const auto received_at = msg.angular_velocity_covariance[0] < 0.0 ?
                    TimePoint{} : Clock::now();
                imu_buffer_.writeFromNonRT(Imu{msg.angular_velocity.z, received_at});
            });
    } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "Failed to configure swerve MPC: %s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveMpcController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const char * joint : joint_names) {
        config.names.emplace_back(mit_controller_name_ + "/" + joint + "/effort");
    }
    config.names.emplace_back(mit_controller_name_ + "/reference_sequence");
    return config;
}

controller_interface::InterfaceConfiguration
SwerveMpcController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    const auto append = [&config](std::size_t start, const char * interface) {
        for (std::size_t j = start; j < joint_count; ++j) {
            config.names.emplace_back(std::string(joint_names[j]) + "/" + interface);
        }
    };
    append(0, "velocity");
    append(module_count, "position");
    append(0, "feedback_age");
    append(0, "error_label");
    return config;
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_activate(
    const rclcpp_lifecycle::State &)
{
    commands_.clear();
    states_.clear();
    if (!controller_interface::get_ordered_interfaces(
            command_interfaces_, command_interface_configuration().names, "", commands_) ||
        !controller_interface::get_ordered_interfaces(
            state_interfaces_, state_interface_configuration().names, "", states_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing MIT reference or swerve state interfaces");
        return CallbackReturn::ERROR;
    }

    input_ = {};
    result_buffer_.initRT({});
    input_valid_ = false;
    tracking_ = false;
    ++generation_;
    activated_at_ = Clock::now();
    running_ = true;
    try {
        solver_thread_ = std::thread(&SwerveMpcController::run_solver, this);
    } catch (const std::exception & error) {
        running_ = false;
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to start MPC worker: %s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    release_frame();
    stop_solver();
    commands_.clear();
    states_.clear();
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_cleanup(
    const rclcpp_lifecycle::State & state)
{
    on_deactivate(state);
    cmd_subscription_.reset();
    imu_subscription_.reset();
    solver_.reset();
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_shutdown(
    const rclcpp_lifecycle::State & state)
{
    return on_cleanup(state);
}

SwerveMpcController::CallbackReturn SwerveMpcController::on_error(
    const rclcpp_lifecycle::State & state)
{
    return on_cleanup(state);
}

bool SwerveMpcController::read_feedback(Feedback & feedback) const
{
    for (std::size_t j = 0; j < joint_count; ++j) {
        const double age_s = states_[feedback_age_start + j].get().get_value();
        const double error_label = states_[error_label_start + j].get().get_value();
        feedback.omega[j] = states_[velocity_start + j].get().get_value();
        // MIT owns enable. Disabled (0) and enabled (1) are both valid feedback.
        if (!(age_s >= 0.0 && age_s <= feedback_timeout_s_) ||
            (error_label != 0.0 && error_label != 1.0) || !std::isfinite(feedback.omega[j])) {
            return false;
        }
    }
    for (std::size_t i = 0; i < module_count; ++i) {
        feedback.steer_theta[i] = states_[position_start + i].get().get_value();
        if (!std::isfinite(feedback.steer_theta[i])) {
            return false;
        }
    }
    return true;
}

SwerveMpcController::ReturnType SwerveMpcController::update(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    const auto command = *command_buffer_.readFromRT();
    const auto imu = *imu_buffer_.readFromRT();
    const auto now = Clock::now();
    const auto fresh = [&](TimePoint received_at, double timeout_s) {
        return received_at >= activated_at_ && received_at <= now &&
            elapsed_s(now, received_at) <= timeout_s;
    };
    Feedback feedback;
    feedback.gyro_wz = imu.gyro_wz;
    if (!running_ || !fresh(command.received_at, cmd_timeout_s_) ||
        !fresh(imu.received_at, imu_timeout_s_) || !std::isfinite(feedback.gyro_wz) ||
        !std::all_of(command.target_velocity.begin(), command.target_velocity.end(),
            [](double value) { return std::isfinite(value); }) ||
        !read_feedback(feedback)) {
        if (input_valid_) {
            ++generation_;
            input_valid_ = false;
        }
        release_frame();
        return ReturnType::OK;
    }

    input_valid_ = true;
    {
        std::unique_lock<std::mutex> lock(input_mutex_, std::try_to_lock);
        if (lock.owns_lock()) {
            input_ = {feedback, command.target_velocity, now, generation_};
        }
    }

    const auto & result = *result_buffer_.readFromRT();
    JointValues effort{};
    if (!result.valid || result.generation != generation_ ||
        !fresh(result.sampled_at, solution_timeout_s_) ||
        !tracking_effort(result.solution, elapsed_s(now, result.sampled_at),
                         feedback, gains_, power_limit_w_, effort)) {
        release_frame();
        return ReturnType::OK;
    }

    // Reserve the last exactly representable sequence for a zero frame.
    if (reference_sequence_ >= max_reference_sequence - 1) {
        release_frame();
        return ReturnType::ERROR;
    }
    write_frame(effort);
    tracking_ = true;
    return ReturnType::OK;
}

void SwerveMpcController::write_frame(const JointValues & effort)
{
    for (std::size_t j = 0; j < joint_count; ++j) {
        commands_[j].get().set_value(effort[j]);
    }
    commands_[joint_count].get().set_value(static_cast<double>(++reference_sequence_));
}

void SwerveMpcController::release_frame()
{
    // MIT retains its last complete frame until timeout. Replace it once, then stop refreshing.
    if (tracking_) {
        write_frame({});
        tracking_ = false;
    }
}

void SwerveMpcController::run_solver()
{
    sched_param scheduling{};
    if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &scheduling) != 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to set MPC worker scheduling policy");
        running_ = false;
        return;
    }

    auto next_cycle = Clock::now();
    TimePoint previous_sample{};
    std::uint64_t generation{};
    while (running_) {
        SolverInput input;
        {
            std::lock_guard<std::mutex> lock(input_mutex_);
            input = input_;
        }
        if (input.sampled_at > previous_sample &&
            elapsed_s(Clock::now(), input.sampled_at) <= solution_timeout_s_) {
            double control_dt = elapsed_s(input.sampled_at, previous_sample);
            if (input.generation != generation || control_dt > solution_timeout_s_) {
                solver_->reset();
                generation = input.generation;
                control_dt = std::chrono::duration<double>(solver_period).count();
            }
            previous_sample = input.sampled_at;
            SolverResult result;
            result.sampled_at = input.sampled_at;
            result.generation = input.generation;
            const int status = solver_->solve(
                input.feedback, input.target_velocity, control_dt, result.solution);
            result.valid = status == 0 &&
                elapsed_s(Clock::now(), input.sampled_at) <= solution_timeout_s_;
            result_buffer_.writeFromNonRT(result);
            if (status != 0) {
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                     "Swerve MPC solve failed with status %d", status);
            }
        }
        next_cycle += solver_period;
        const auto now = Clock::now();
        if (next_cycle <= now) {
            next_cycle = now + solver_period;
        }
        std::this_thread::sleep_until(next_cycle);
    }
}

void SwerveMpcController::stop_solver()
{
    running_ = false;
    if (solver_thread_.joinable()) {
        solver_thread_.join();
    }
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::SwerveMpcController, controller_interface::ControllerInterface)
