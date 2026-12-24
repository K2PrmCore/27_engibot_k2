#include "swerve_controller/swerve_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>

#include "engibot_controller_base/mit_joint_interfaces.hpp"
#include "engibot_interfaces/command_constants.hpp"

namespace engibot_controller
{

using namespace swerve_mpc;

namespace
{

constexpr std::array<const char *, joint_count> kJointNames{
    "front_left_wheel2steer_joint",
    "rear_left_wheel2steer_joint",
    "rear_right_wheel2steer_joint",
    "front_right_wheel2steer_joint",
    "front_left_steer2dummy_joint",
    "rear_left_steer2dummy_joint",
    "rear_right_steer2dummy_joint",
    "front_right_steer2dummy_joint"
};
constexpr auto solver_period = std::chrono::milliseconds(4);

double elapsed_s(
    std::chrono::steady_clock::time_point now,
    std::chrono::steady_clock::time_point then)
{
    return std::chrono::duration<double>(now - then).count();
}

// Manager 已给出车体系速度。保留普通转向，只限制偏航角速度。
bool compute_target(const BodyVelocity & requested, double max_wz, BodyVelocity & target)
{
    if (!std::all_of(requested.begin(), requested.end(),
            [](double value) { return std::isfinite(value); })) {
        return false;
    }
    target = requested;
    target[2] = std::clamp(requested[2], -max_wz, max_wz);
    return true;
}

}  // namespace

SwerveController::SwerveController() = default;

SwerveController::~SwerveController()
{
    stop_solver();
}

SwerveController::CallbackReturn SwerveController::declare_parameters()
{
    declare_common_parameters();
    declare_joint_parameters(
        std::vector<std::string>(kJointNames.begin(), kJointNames.end()));
    auto_declare<std::string>("imu_topic", "/chassis/imu");
    auto_declare<double>("imu_timeout_s", engibot_interfaces::default_timeout_s());
    auto_declare<double>("solution_timeout_s", prediction_dt);
    auto_declare<double>("power_limit_w", default_power_limit_w);
    auto_declare<bool>("mhe.enabled", false);
    auto_declare<bool>("mhe.apply_corrections", false);
    auto_declare<bool>("mhe.use_effort", true);
    auto_declare<bool>("mhe.use_imu_acceleration", false);
    auto_declare<std::string>("mhe.body_velocity_topic", "");
    auto_declare<double>("mhe.rate_hz", 100.0);
    auto_declare<double>("mhe.timeout_s", 0.2);
    auto_declare<double>("mhe.observation_timeout_s", 0.03);
    auto_declare<double>("max_wz", 5.0);
    auto_declare<std::vector<double>>("drive_kd", {0.4, 0.4, 0.4, 0.4});
    auto_declare<std::vector<double>>("steer_kp", {3.5, 2.0, 2.0, 2.0});
    auto_declare<std::vector<double>>("steer_kd", {0.1, 0.1, 0.1, 0.1});
    return CallbackReturn::SUCCESS;
}

SwerveController::CallbackReturn SwerveController::configure_controller()
{
    const auto node = get_node();
    load_common_parameters(node);
    load_joints(node, &kJointNames);
    const auto imu_topic = node->get_parameter("imu_topic").as_string();
    if (imu_topic.empty()) {
        throw std::invalid_argument("底盘参数 imu_topic 不能为空");
    }
    imu_timeout_s_ = node->get_parameter("imu_timeout_s").as_double();
    solution_timeout_s_ = node->get_parameter("solution_timeout_s").as_double();
    if (!std::isfinite(imu_timeout_s_) || imu_timeout_s_ <= 0.0) {
        throw std::invalid_argument("底盘参数 imu_timeout_s 必须为有限正数");
    }
    if (!std::isfinite(solution_timeout_s_) || solution_timeout_s_ <= 0.0) {
        throw std::invalid_argument("底盘参数 solution_timeout_s 必须为有限正数");
    }
    if (solution_timeout_s_ > prediction_dt) {
        throw std::invalid_argument("底盘参数 solution_timeout_s 超过首个预测步长");
    }
    max_wz_ = node->get_parameter("max_wz").as_double();
    if (!std::isfinite(max_wz_) || max_wz_ <= 0.0) {
        throw std::invalid_argument("底盘 max_wz 必须为有限正数");
    }
    gains_.drive_kd = load_double_array<module_count>(node, "drive_kd", true);
    gains_.steer_kp = load_double_array<module_count>(node, "steer_kp", true);
    gains_.steer_kd = load_double_array<module_count>(node, "steer_kd", true);
    power_limit_w_ = node->get_parameter("power_limit_w").as_double();
    if (!std::isfinite(power_limit_w_) || power_limit_w_ <= 0.0) {
        throw std::invalid_argument("底盘 power_limit_w 必须为有限正数");
    }
    solver_ = std::make_unique<Solver>(power_limit_w_);
    observer_.reset();
    if (node->get_parameter("mhe.enabled").as_bool()) {
        observer_ = std::make_shared<swerve_mpc::VehicleObserver>(node);
    } else {
        RCLCPP_INFO(node->get_logger(), "车辆 MHE enabled=0");
    }
    configure_command_receiver(node);
    imu_subscription_.reset();
    imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this, observer = observer_, clock = node->get_clock()](
            const sensor_msgs::msg::Imu & msg) {
            const auto received_at = msg.angular_velocity_covariance[0] < 0.0 ?
                TimePoint{} : Clock::now();
            imu_buffer_.writeFromNonRT(Imu{msg.angular_velocity.z, received_at});
            if (observer) {
                observer->receive_acceleration(msg, clock->now().nanoseconds());
            }
        });
    return CallbackReturn::SUCCESS;
}

SwerveController::CallbackReturn SwerveController::activate_mechanism()
{
    input_ = {};
    result_buffer_.initRT({});
    imu_buffer_.writeFromNonRT(Imu{});
    input_valid_ = false;
    ++generation_;
    if (observer_) {
        try {
            observer_->start();
        } catch (const std::exception & error) {
            observer_->stop();
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "车辆 MHE 不可用，改用标称 MPC：%s", error.what());
        }
    }
    activated_at_ = Clock::now();
    running_ = true;
    try {
        solver_thread_ = std::thread(&SwerveController::run_solver, this);
    } catch (const std::exception & error) {
        stop_solver();
        RCLCPP_ERROR(get_node()->get_logger(), "启动 MPC 工作线程失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void SwerveController::deactivate_mechanism()
{
    stop_solver();
    input_valid_ = false;
    imu_buffer_.writeFromNonRT(Imu{});
}

void SwerveController::cleanup_mechanism()
{
    imu_subscription_.reset();
    observer_.reset();
    solver_.reset();
}

void SwerveController::stop_mechanism()
{
    if (observer_) {
        observer_->invalidate();
    }
    ++generation_;
    input_valid_ = false;
}

bool SwerveController::decode_mode(
    const CommandSnapshot & snapshot, std::uint8_t & mode) const
{
    mode = snapshot.swerve_mode;
    return mode == command_constants::kModeDisabled ||
        mode == command_constants::kModeVelocity;
}

bool SwerveController::fresh(
    TimePoint received_at, double timeout_s, TimePoint now) const
{
    return received_at >= activated_at_ && received_at <= now &&
        elapsed_s(now, received_at) <= timeout_s;
}

void SwerveController::invalidate_input()
{
    const bool was_valid = input_valid_;
    if (observer_ && was_valid) {
        observer_->invalidate();
    }
    if (was_valid) {
        ++generation_;
    }
    input_valid_ = false;
}

bool SwerveController::prepare_mechanism(
    const CommandSnapshot & snapshot, std::uint8_t mode,
    const Feedback & feedback, double dt)
{
    if (mode != command_constants::kModeVelocity) {
        return false;
    }
    JointCommands commands{};
    return update_mpc(snapshot, feedback, dt, commands, false);
}

bool SwerveController::compute_mechanism_commands(
    std::uint8_t mode, const CommandSnapshot & snapshot,
    const Feedback & feedback, double dt, JointCommands & commands)
{
    commands = {};
    if (mode != command_constants::kModeVelocity) {
        return false;
    }
    return update_mpc(snapshot, feedback, dt, commands, true);
}

std::uint64_t SwerveController::sample_mhe(
    TimePoint now, std::uint64_t command_session,
    const swerve_mpc::Feedback & feedback,
    const Feedback & base_feedback)
{
    if (!observer_) {
        return 0;
    }
    JointValues measured_effort{};
    bool effort_valid = observer_->uses_effort();
    bool enabled = true;
    for (std::size_t j = 0; j < joint_count; ++j) {
        enabled = enabled &&
            base_feedback.joints[j].error_label == mit::feedback_enabled;
        if (effort_valid) {
            measured_effort[j] = base_feedback.joints[j].effort;
            effort_valid = effort_valid && std::isfinite(measured_effort[j]);
        }
    }
    return observer_->sample(
        now, generation_, command_session, feedback, measured_effort, effort_valid, enabled);
}

void SwerveController::submit_input(
    TimePoint now, const BodyVelocity & target_velocity,
    const swerve_mpc::Feedback & feedback,
    std::uint64_t mhe_session)
{
    std::unique_lock<std::mutex> lock(input_mutex_, std::try_to_lock);
    if (lock.owns_lock()) {
        input_ = {feedback, target_velocity, now, generation_, mhe_session};
    }
}

bool SwerveController::update_mpc(
    const CommandSnapshot & snapshot, const Feedback & base_feedback,
    double dt, JointCommands & commands, bool write_output)
{
    const auto now = Clock::now();
    const auto imu = *imu_buffer_.readFromRT();
    const bool imu_fresh = fresh(imu.received_at, imu_timeout_s_, now) &&
        std::isfinite(imu.gyro_wz);
    if (!running_ || !imu_fresh) {
        invalidate_input();
        return false;
    }
    BodyVelocity target_velocity{};
    const BodyVelocity requested{
        snapshot.chassis_vx, snapshot.chassis_vy, snapshot.chassis_wz};
    if (!std::isfinite(dt) || dt <= 0.0 ||
        !compute_target(requested, max_wz_, target_velocity)) {
        invalidate_input();
        return false;
    }
    swerve_mpc::Feedback feedback{};
    feedback.gyro_wz = imu.gyro_wz;
    for (std::size_t j = 0; j < joint_count; ++j) {
        feedback.omega[j] = base_feedback.joints[j].velocity;
    }
    for (std::size_t i = 0; i < module_count; ++i) {
        feedback.steer_theta[i] = base_feedback.joints[module_count + i].position;
    }
    input_valid_ = true;
    const std::uint64_t mhe_session =
        sample_mhe(now, snapshot.manager_session, feedback, base_feedback);
    submit_input(now, target_velocity, feedback, mhe_session);

    const auto & result = *result_buffer_.readFromRT();
    JointValues effort{};
    if (!result.valid || result.generation != generation_ ||
        !fresh(result.sampled_at, solution_timeout_s_, now) ||
        (result.estimate_stamp_ns && (!observer_ ||
            !observer_->current(result.mhe_session, result.estimate_stamp_ns, now))) ||
        !tracking_effort(result.solution, elapsed_s(now, result.sampled_at),
                         feedback, gains_, power_limit_w_, effort)) {
        return false;
    }
    if (write_output) {
        commands = {};
        for (std::size_t j = 0; j < joint_count; ++j) {
            commands[j].effort = effort[j];
            commands[j].enable = true;
        }
    }
    return true;
}

void SwerveController::run_solver()
{
    sched_param scheduling{};
    if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &scheduling) != 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "设置 MPC 工作线程调度策略失败");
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
            result.mhe_session = input.mhe_session;
            if (observer_) {
                result.estimate_stamp_ns =
                    observer_->stage(*solver_, input.mhe_session, input.sampled_at);
            }
            SolverDiagnostics diagnostics;
            const bool solved = solver_->compute(
                input.feedback, input.target_velocity, control_dt, result.solution,
                diagnostics);
            result.valid = solved &&
                elapsed_s(Clock::now(), input.sampled_at) <= solution_timeout_s_;
            if (observer_) {
                const auto & use = solver_->estimate_use();
                if (!use.applied) {
                    result.estimate_stamp_ns = 0;
                }
                observer_->record(use, result.valid);
            }
            result_buffer_.writeFromNonRT(result);
            if (!solved) {
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 2000,
                    "底盘 MPC 求解失败，状态码 %d", diagnostics.solver_status);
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

void SwerveController::stop_solver()
{
    running_ = false;
    if (solver_thread_.joinable()) {
        solver_thread_.join();
    }
    if (observer_) {
        observer_->stop();
    }
}

}  // namespace engibot_controller

PLUGINLIB_EXPORT_CLASS(
    engibot_controller::SwerveController, controller_interface::ControllerInterface)
