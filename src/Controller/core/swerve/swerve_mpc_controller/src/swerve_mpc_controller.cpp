#include "swerve_mpc_controller/swerve_mpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <pthread.h>
#include <sched.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "engibot_controller_base/mit_joint_interfaces.hpp"
#include "operator_command/operator_command.hpp"
#include "swerve_mit_controller/swerve_reference.hpp"

namespace engibot_controller
{
using namespace swerve_mpc;

namespace
{
using Clock = std::chrono::steady_clock;

static_assert(swerve_reference::joint_count == joint_count,
    "底盘参考关节数必须与运动学关节数一致");
static_assert(swerve_reference::joint_names.size() == joint_count,
    "底盘固定关节名表长度必须与关节数一致");
static_assert(swerve_reference::count == joint_count + 2,
    "底盘参考槽位数必须等于关节数加序号与代次两槽");

constexpr std::size_t velocity_start = 0;
constexpr std::size_t position_start = velocity_start + joint_count;
constexpr std::size_t feedback_age_start = position_start + module_count;
constexpr std::size_t error_label_start = feedback_age_start + joint_count;
constexpr std::size_t effort_state_start = error_label_start + joint_count;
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

controller_interface::InterfaceConfiguration
SwerveMpcController::state_interface_configuration() const
{
    namespace ref = swerve_reference;
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    const auto append = [&config](std::size_t start, const char * interface) {
        for (std::size_t j = start; j < joint_count; ++j) {
            config.names.emplace_back(std::string(ref::joint_names[j]) + "/" + interface);
        }
    };
    append(0, "velocity");
    append(module_count, "position");
    append(0, "feedback_age");
    append(0, "error_label");
    if (observer_ && observer_->uses_effort()) {
        append(0, "effort");
    }
    return config;
}

SwerveMpcController::CallbackReturn SwerveMpcController::declare_parameters()
{
    declare_command_parameters("swerve_mit_controller");
    auto_declare<std::string>("imu_topic", "/chassis/imu");
    auto_declare<double>("imu_timeout_s", input_interface::default_timeout_s());
    auto_declare<double>("feedback_timeout_s", input_interface::default_timeout_s());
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
    // 参考 MPC 配置的初始跟踪增益（关节单位）。
    auto_declare<std::vector<double>>("drive_kd", {0.4, 0.4, 0.4, 0.4});
    auto_declare<std::vector<double>>("steer_kp", {3.5, 2.0, 2.0, 2.0});
    auto_declare<std::vector<double>>("steer_kd", {0.1, 0.1, 0.1, 0.1});
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::configure_controller()
{
    const auto node = get_node();
    const auto imu_topic = node->get_parameter("imu_topic").as_string();
    const std::string command_error = read_command_parameters(node);
    if (!command_error.empty()) {
        throw std::invalid_argument(command_error);
    }
    if (imu_topic.empty()) {
        throw std::invalid_argument("底盘参数 imu_topic 不能为空");
    }
    imu_timeout_s_ = node->get_parameter("imu_timeout_s").as_double();
    feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
    solution_timeout_s_ = node->get_parameter("solution_timeout_s").as_double();
    if (!std::isfinite(imu_timeout_s_) || imu_timeout_s_ <= 0.0) {
        throw std::invalid_argument("底盘参数 imu_timeout_s 必须为有限正数");
    }
    if (!std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0) {
        throw std::invalid_argument("底盘参数 feedback_timeout_s 必须为有限正数");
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

    const auto read_gains = [&node](const std::string & name, ModuleValues & gains) {
        const auto values = node->get_parameter(name).as_double_array();
        if (values.size() != module_count ||
            !std::all_of(values.begin(), values.end(), [](double v) {
                return std::isfinite(v) && v >= 0.0;
            })) {
            throw std::invalid_argument(name + " 需要四个有限非负增益");
        }
        std::copy(values.begin(), values.end(), gains.begin());
    };
    read_gains("drive_kd", gains_.drive_kd);
    read_gains("steer_kp", gains_.steer_kp);
    read_gains("steer_kd", gains_.steer_kd);
    power_limit_w_ = node->get_parameter("power_limit_w").as_double();
    solver_ = std::make_unique<Solver>(power_limit_w_);
    observer_.reset();
    if (node->get_parameter("mhe.enabled").as_bool()) {
        observer_ = std::make_shared<VehicleObserver>(node);
    } else {
        RCLCPP_INFO(node->get_logger(), "车辆 MHE enabled=0");
    }

    set_reference_names(SwerveMotionSpec::reference_names());
    configure_command_receiver(node);
    // imu_topic 必须提供车体坐标系下的角速度。
    imu_subscription_.reset();
    imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this, observer = observer_, clock = node->get_clock()](const sensor_msgs::msg::Imu & msg) {
            const auto received_at = msg.angular_velocity_covariance[0] < 0.0 ?
                TimePoint{} : Clock::now();
            imu_buffer_.writeFromNonRT(Imu{msg.angular_velocity.z, received_at});
            if (observer) {
                observer->receive_acceleration(msg, clock->now().nanoseconds());
            }
        });
    return CallbackReturn::SUCCESS;
}

SwerveMpcController::CallbackReturn SwerveMpcController::activate_controller()
{
    if (!bind_interfaces()) {
        RCLCPP_ERROR(get_node()->get_logger(), "底盘状态接口不完整");
        return CallbackReturn::ERROR;
    }

    input_ = {};
    result_buffer_.initRT({});
    imu_buffer_.writeFromNonRT(Imu{});
    input_valid_ = false;
    last_swerve_epoch_ = 0;
    ++generation_;
    if (observer_) {
        try {
            observer_->start();
        } catch (const std::exception & error) {
            observer_->stop();
            RCLCPP_ERROR(get_node()->get_logger(),
                "车辆 MHE 不可用，改用标称 MPC：%s", error.what());
        }
    }
    activated_at_ = Clock::now();
    running_ = true;
    try {
        solver_thread_ = std::thread(&SwerveMpcController::run_solver, this);
    } catch (const std::exception & error) {
        stop_solver();
        states_.clear();
        RCLCPP_ERROR(get_node()->get_logger(), "启动 MPC 工作线程失败：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

void SwerveMpcController::deactivate_controller()
{
    stop_solver();
    states_.clear();
    input_valid_ = false;
    last_swerve_epoch_ = 0;
    imu_buffer_.writeFromNonRT(Imu{});
}

void SwerveMpcController::cleanup_controller()
{
    imu_subscription_.reset();
    observer_.reset();
    solver_.reset();
}

bool SwerveMpcController::bind_interfaces()
{
    states_.clear();
    const auto state_names = state_interface_configuration().names;
    const std::size_t expected_states = effort_state_start +
        (observer_ && observer_->uses_effort() ? joint_count : 0);
    if (state_names.size() != expected_states ||
        state_interfaces_.size() != state_names.size()) {
        return false;
    }

    states_.reserve(state_names.size());
    for (const auto & full_name : state_names) {
        std::size_t index = 0;
        if (!bind_interface(state_interfaces_, full_name, index)) {
            states_.clear();
            return false;
        }
        states_.emplace_back(state_interfaces_[index]);
    }
    return true;
}

void SwerveMpcController::on_invalid_command()
{
    invalidate_input();
}

bool SwerveMpcController::read_target(
    const CommandContext & context, Target & target)
{
    const auto & snapshot = context.snapshot;
    target = Target{};
    if (operator_command::resolve_swerve_mode(snapshot) == operator_command::SwerveMode::Disabled) {
        invalidate_input();
        return false;
    }
    target.requested = {snapshot.chassis_vx, snapshot.chassis_vy, snapshot.chassis_wz};
    return true;
}

bool SwerveMpcController::compute_reference(
    const CommandContext & context, const Target & target, Reference & reference)
{
    const auto now = context.now;
    const auto imu = *imu_buffer_.readFromRT();
    const double dt = context.dt;
    const bool imu_fresh = fresh(imu.received_at, imu_timeout_s_, now) &&
        std::isfinite(imu.gyro_wz);
    if (!running_ || !imu_fresh) {
        invalidate_input();
        return false;
    }
    if (context.epoch != last_swerve_epoch_) {
        ++generation_;
        release_reference();
        input_valid_ = false;
        last_swerve_epoch_ = context.epoch;
    }
    BodyVelocity target_velocity{};
    if (!std::isfinite(dt) || dt <= 0.0 ||
        !compute_target(target.requested, max_wz_, target_velocity)) {
        invalidate_input();
        return false;
    }

    Feedback feedback{};
    feedback.gyro_wz = imu.gyro_wz;
    if (!read_feedback(feedback)) {
        invalidate_input();
        return false;
    }
    input_valid_ = true;
    const std::uint64_t mhe_session = sample_mhe(context.now, context.session, feedback);
    submit_input(context.now, target_velocity, feedback, mhe_session);

    const auto & result = *result_buffer_.readFromRT();
    JointValues effort{};
    if (!result.valid || result.generation != generation_ ||
        !fresh(result.sampled_at, solution_timeout_s_, context.now) ||
        (result.estimate_stamp_ns && (!observer_ ||
            !observer_->current(result.mhe_session, result.estimate_stamp_ns, context.now))) ||
        !tracking_effort(result.solution, elapsed_s(context.now, result.sampled_at),
                         feedback, gains_, power_limit_w_, effort)) {
        return false;
    }
    reference.effort = effort;
    return true;
}

bool SwerveMpcController::read_feedback(Feedback & feedback) const
{
    for (std::size_t j = 0; j < joint_count; ++j) {
        const double age_s = states_[feedback_age_start + j].get().get_value();
        const double error_label = states_[error_label_start + j].get().get_value();
        feedback.omega[j] = states_[velocity_start + j].get().get_value();
        // MIT 下层负责使能；失能（0）与使能（1）均属于有效反馈。
        if (!(age_s >= 0.0 && age_s <= feedback_timeout_s_) ||
            !mit::is_valid_feedback_error_label(error_label) ||
            !std::isfinite(feedback.omega[j])) {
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

void SwerveMpcController::on_reference_exit()
{
    if (observer_) {
        observer_->invalidate();
    }
}

bool SwerveMpcController::fresh(
    TimePoint received_at, double timeout_s, TimePoint now) const
{
    return received_at >= activated_at_ && received_at <= now &&
        elapsed_s(now, received_at) <= timeout_s;
}

std::uint64_t SwerveMpcController::sample_mhe(
    TimePoint now, std::uint64_t session, const Feedback & feedback)
{
    if (!observer_) {
        return 0;
    }
    JointValues measured_effort{};
    bool effort_valid = observer_->uses_effort();
    bool enabled = true;
    for (std::size_t j = 0; j < joint_count; ++j) {
        enabled = enabled &&
            states_[error_label_start + j].get().get_value() == mit::feedback_enabled;
        if (effort_valid) {
            measured_effort[j] = states_[effort_state_start + j].get().get_value();
            effort_valid = std::isfinite(measured_effort[j]);
        }
    }
    return observer_->sample(
        now, generation_, session, feedback, measured_effort, effort_valid, enabled);
}

void SwerveMpcController::submit_input(
    TimePoint now, const BodyVelocity & target_velocity, const Feedback & feedback,
    std::uint64_t mhe_session)
{
    std::unique_lock<std::mutex> lock(input_mutex_, std::try_to_lock);
    if (lock.owns_lock()) {
        input_ = {feedback, target_velocity, now, generation_, mhe_session};
    }
}

void SwerveMpcController::invalidate_input()
{
    // 清理前先检查有效性，使连续无效拍只推进一次 generation。
    const bool was_valid = input_valid_;
    if (observer_ && was_valid && !reference_active()) {
        observer_->invalidate();
    }
    if (was_valid || reference_active()) {
        ++generation_;
    }
    input_valid_ = false;
    last_swerve_epoch_ = 0;
}

void SwerveMpcController::run_solver()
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
            swerve_mpc::SolverDiagnostics diagnostics;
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
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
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

void SwerveMpcController::stop_solver()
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
    engibot_controller::SwerveMpcController, controller_interface::ControllerInterface)
