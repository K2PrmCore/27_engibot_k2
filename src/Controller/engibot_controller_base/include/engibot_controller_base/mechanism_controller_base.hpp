#ifndef ENGIBOT_CONTROLLER_BASE__MECHANISM_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__MECHANISM_CONTROLLER_BASE_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "engibot_controller_base/command_receiver.hpp"
#include "engibot_controller_base/mit_joint_interfaces.hpp"
#include "engibot_interfaces/command_constants.hpp"
#include "engibot_interfaces/timeouts.hpp"

namespace engibot_controller
{

// 每机构一个合并控制器的公共安全状态机：
// Disabled -> Enabling（先确认硬件失能、反馈有效，等待使能确认）-> Running -> Fault。
// 命令超时/无效/模式 Disabled 回 Disabled；硬件故障、反馈无效/掉使能、使能超时进入
// Fault 并锁存当前 authorization_generation，只有新 generation 才能解锁。
template<std::size_t JointCount>
class MechanismControllerBase : public controller_interface::ControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;
    using ReturnType = controller_interface::return_type;
    using LifecycleState = rclcpp_lifecycle::State;
    using CommandSnapshot = ControlCommandSnapshot;

    controller_interface::InterfaceConfiguration command_interface_configuration() const final
    {
        return mit::make_interface_configuration(joints_, mit::command_interface_names);
    }

    controller_interface::InterfaceConfiguration state_interface_configuration() const final
    {
        return mit::make_interface_configuration(joints_, mit::full_state_interface_names);
    }

    CallbackReturn on_init() final
    {
        try {
            return declare_parameters();
        } catch (const std::exception & error) {
            RCLCPP_ERROR(get_node()->get_logger(), "声明参数失败：%s", error.what());
            return CallbackReturn::ERROR;
        }
    }

    CallbackReturn on_configure(const LifecycleState &) final
    {
        try {
            const auto result = configure_controller();
            if (result != CallbackReturn::SUCCESS) {
                return result;
            }
            interfaces_bound_ = false;
            reset_runtime_state();
            return CallbackReturn::SUCCESS;
        } catch (const std::exception & error) {
            RCLCPP_ERROR(get_node()->get_logger(), "控制器配置失败：%s", error.what());
            return CallbackReturn::ERROR;
        }
    }

    CallbackReturn on_activate(const LifecycleState &) final
    {
        clear_commands();
        reset_runtime_state();
        if (!bind_common_interfaces()) {
            clear_commands();
            return CallbackReturn::ERROR;
        }
        command_receiver_.clear();
        const auto result = activate_mechanism();
        if (result != CallbackReturn::SUCCESS) {
            deactivate_mechanism();
            clear_commands();
            interfaces_bound_ = false;
        }
        return result;
    }

    CallbackReturn on_deactivate(const LifecycleState &) final
    {
        if (interfaces_bound_) {
            write_disabled();
        }
        reset_runtime_state();
        deactivate_mechanism();
        clear_commands();
        interfaces_bound_ = false;
        command_receiver_.clear();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const LifecycleState & state) final
    {
        on_deactivate(state);
        cleanup_mechanism();
        command_receiver_.reset();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_shutdown(const LifecycleState & state) final
    {
        return on_cleanup(state);
    }

    CallbackReturn on_error(const LifecycleState & state) final
    {
        return on_cleanup(state);
    }

    ReturnType update(const rclcpp::Time &, const rclcpp::Duration & period) final
    {
        if (!interfaces_bound_) {
            return ReturnType::ERROR;
        }
        const double dt = period.seconds();
        const auto now = std::chrono::steady_clock::now();

        const auto * raw = command_receiver_.read();
        if (!raw || !raw->valid || raw->received_at == TimePoint{} ||
            raw->received_at > now ||
            std::chrono::duration<double>(now - raw->received_at).count() > command_timeout_s_) {
            handle_command_unavailable();
            return ReturnType::OK;
        }
        const CommandSnapshot snapshot = *raw;
        const std::uint64_t generation = snapshot.authorization_generation;

        if (generation != last_generation_) {
            last_generation_ = generation;
            if (fault_latched_ && fault_latched_generation_ != generation) {
                fault_latched_ = false;
            }
            state_ = State::Disabled;
            active_mode_ = command_constants::kModeDisabled;
            enable_started_at_.reset();
            stop_mechanism();
        }
        if (fault_latched_ && fault_latched_generation_ == generation) {
            write_disabled();
            return ReturnType::OK;
        }

        std::uint8_t requested = command_constants::kModeDisabled;
        if (!values_finite(snapshot) || !decode_mode(snapshot, requested)) {
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "控制命令模式或数值无效，按 Disabled 处理");
            requested = command_constants::kModeDisabled;
        }
        if (requested == command_constants::kModeDisabled) {
            transition_to_disabled();
            return ReturnType::OK;
        }
        if (!std::isfinite(dt) || dt <= 0.0) {
            transition_to_disabled();
            return ReturnType::OK;
        }

        const Feedback feedback = read_feedback();
        if (!feedback.valid || feedback.fault) {
            const auto & bad_joint = joints_[feedback.failed_joint];
            const auto & bad_fb = feedback.joints[feedback.failed_joint];
            if (feedback.fault) {
                RCLCPP_ERROR_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "机构进入 Fault：关节 '%s' 电机故障 (error_label=%.0f, age=%.3fs)",
                    bad_joint.name.c_str(), bad_fb.error_label, bad_fb.feedback_age);
            } else {
                RCLCPP_ERROR_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 1000,
                    "机构进入 Fault：关节 '%s' 反馈无效或超时 (age=%.3fs, limit=%.3fs, error_label=%.0f)",
                    bad_joint.name.c_str(), bad_fb.feedback_age, feedback_timeout_s_,
                    bad_fb.error_label);
            }
            latch_fault(generation, feedback.fault ? "电机故障" : "反馈无效或过期");
            return ReturnType::OK;
        }

        if (state_ == State::Disabled) {
            // 先确认硬件已失能，再请求使能。
            if (feedback.all_enabled) {
                write_disabled();
                return ReturnType::OK;
            }
            if (!prepare_mechanism(snapshot, requested, feedback, dt)) {
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 2000,
                    "模式 %u 准备未就绪，暂缓使能", static_cast<unsigned>(requested));
                write_disabled();
                return ReturnType::OK;
            }
            state_ = State::Enabling;
            enable_started_at_ = now;
            write_enabling(feedback);
            return ReturnType::OK;
        }

        if (state_ == State::Enabling) {
            // 先判截止时间，迟到的全轴使能确认不能覆盖超时。
            if (enable_started_at_ && now - *enable_started_at_ >
                    std::chrono::duration<double>(enable_timeout_s_)) {
                latch_fault(generation, "使能确认超时");
                return ReturnType::OK;
            }
            if (feedback.all_enabled) {
                state_ = State::Running;
                enable_started_at_.reset();
                if (!on_enter_running(requested, snapshot, feedback, dt)) {
                    RCLCPP_WARN_THROTTLE(
                        get_node()->get_logger(), *get_node()->get_clock(), 2000,
                        "进入运行模式 %u 失败，退回 Disabled", static_cast<unsigned>(requested));
                    transition_to_disabled();
                    return ReturnType::OK;
                }
                active_mode_ = requested;
                JointCommands commands{};
                if (!compute_mechanism_commands(requested, snapshot, feedback, dt, commands) ||
                    !write_commands(commands)) {
                    RCLCPP_WARN_THROTTLE(
                        get_node()->get_logger(), *get_node()->get_clock(), 2000,
                        "模式 %u 命令计算或写出失败，退回 Disabled", static_cast<unsigned>(requested));
                    transition_to_disabled();
                    return ReturnType::OK;
                }
                return ReturnType::OK;
            }
            if (!prepare_mechanism(snapshot, requested, feedback, dt)) {
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 2000,
                    "使能等待期间模式 %u 准备失败，退回 Disabled", static_cast<unsigned>(requested));
                transition_to_disabled();
                return ReturnType::OK;
            }
            write_enabling(feedback);
            return ReturnType::OK;
        }

        if (state_ == State::Running) {
            if (!feedback.all_enabled) {
                latch_fault(generation, "电机失去使能");
                return ReturnType::OK;
            }
            if (requested != active_mode_) {
                if (!on_enter_running(requested, snapshot, feedback, dt)) {
                    RCLCPP_WARN_THROTTLE(
                        get_node()->get_logger(), *get_node()->get_clock(), 2000,
                        "切换运行模式 %u 失败，退回 Disabled", static_cast<unsigned>(requested));
                    transition_to_disabled();
                    return ReturnType::OK;
                }
                active_mode_ = requested;
            }
            JointCommands commands{};
            if (!compute_mechanism_commands(requested, snapshot, feedback, dt, commands) ||
                !write_commands(commands)) {
                RCLCPP_WARN_THROTTLE(
                    get_node()->get_logger(), *get_node()->get_clock(), 2000,
                    "模式 %u 命令计算或写出失败，退回 Disabled", static_cast<unsigned>(requested));
                transition_to_disabled();
                return ReturnType::OK;
            }
            return ReturnType::OK;
        }

        return ReturnType::OK;
    }

protected:
    struct Feedback
    {
        bool valid{false};
        bool fault{false};
        bool all_enabled{false};
        std::size_t failed_joint{0};
        std::array<mit::JointFeedback, JointCount> joints{};
        std::array<mit::FeedbackState, JointCount> states{};
    };

    using JointCommands = std::array<mit::JointCommand, JointCount>;

    struct PositionHold
    {
        std::array<double, JointCount> position{};
        bool valid{false};

        void reset()
        {
            position.fill(0.0);
            valid = false;
        }

        const std::array<double, JointCount> & latch(const Feedback & feedback)
        {
            if (!valid) {
                for (std::size_t i = 0; i < JointCount; ++i) {
                    position[i] = feedback.joints[i].position;
                }
                valid = true;
            }
            return position;
        }
    };

    enum class State
    {
        Disabled,
        Enabling,
        Running,
        Fault,
    };

    // 参数与接收器公共部分。
    void declare_common_parameters()
    {
        auto_declare<std::string>("command_topic", "/robot/control");
        auto_declare<double>("command_timeout_s", engibot_interfaces::default_timeout_s());
        auto_declare<double>("feedback_timeout_s", engibot_interfaces::default_timeout_s());
        auto_declare<double>("enable_timeout_s", engibot_interfaces::default_timeout_s());
    }

    void load_common_parameters(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
    {
        command_topic_ = node->get_parameter("command_topic").as_string();
        command_timeout_s_ = node->get_parameter("command_timeout_s").as_double();
        feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
        enable_timeout_s_ = node->get_parameter("enable_timeout_s").as_double();
        if (command_topic_.empty()) {
            throw std::invalid_argument("参数 command_topic 不能为空");
        }
        for (const double timeout_s : {
                command_timeout_s_, feedback_timeout_s_, enable_timeout_s_}) {
            if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
                throw std::invalid_argument("command/feedback/enable_timeout_s 必须为有限正数");
            }
        }
    }

    void configure_command_receiver(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
    {
        command_receiver_.reset();
        command_receiver_.configure(node, command_topic_);
    }

    void declare_joint_parameters(const std::vector<std::string> & defaults = {})
    {
        auto_declare<std::vector<std::string>>("joints", defaults);
    }

    std::array<std::string, JointCount> load_joints(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
        const std::array<const char *, JointCount> * expected_names = nullptr)
    {
        const auto configured = node->get_parameter("joints").as_string_array();
        if (configured.size() != JointCount) {
            throw std::invalid_argument(
                "参数 joints 必须包含 " + std::to_string(JointCount) + " 个关节名");
        }
        std::array<std::string, JointCount> result{};
        for (std::size_t i = 0; i < JointCount; ++i) {
            if (configured[i].empty()) {
                throw std::invalid_argument(
                    "参数 joints[" + std::to_string(i) + "] 不能为空");
            }
            if (std::find(configured.begin(), configured.begin() + i, configured[i]) !=
                configured.begin() + i) {
                throw std::invalid_argument("参数 joints 存在重复关节名：" + configured[i]);
            }
            if (expected_names != nullptr && configured[i] != (*expected_names)[i]) {
                throw std::invalid_argument(
                    "参数 joints[" + std::to_string(i) + "] 必须为 " + (*expected_names)[i]);
            }
            result[i] = configured[i];
            joints_[i].name = configured[i];
        }
        return result;
    }

    template<std::size_t Count = JointCount>
    static std::array<double, Count> load_double_array(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
        const std::string & name,
        bool require_nonnegative = true)
    {
        const auto values = node->get_parameter(name).as_double_array();
        if (values.size() != Count) {
            throw std::invalid_argument(
                "参数 " + name + " 必须包含 " + std::to_string(Count) + " 个值");
        }
        std::array<double, Count> result{};
        for (std::size_t i = 0; i < Count; ++i) {
            if (!std::isfinite(values[i]) || (require_nonnegative && values[i] < 0.0)) {
                throw std::invalid_argument("参数 " + name + " 数值无效");
            }
            result[i] = values[i];
        }
        return result;
    }

    template<std::size_t Count = JointCount>
    static mit::JointGains<Count> load_joint_gains(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
        const std::string & kp_name,
        const std::string & kd_name)
    {
        mit::JointGains<Count> gains{};
        gains.kp = load_double_array<Count>(node, kp_name, true);
        gains.kd = load_double_array<Count>(node, kd_name, true);
        return gains;
    }

    std::array<mit::Joint, JointCount> joints_{};

    // 机构钩子。
    virtual CallbackReturn declare_parameters() = 0;
    virtual CallbackReturn configure_controller() = 0;
    virtual CallbackReturn activate_mechanism() { return CallbackReturn::SUCCESS; }
    virtual void deactivate_mechanism() {}
    virtual void cleanup_mechanism() {}
    virtual void stop_mechanism() = 0;
    virtual bool decode_mode(
        const CommandSnapshot & snapshot, std::uint8_t & mode) const = 0;
    // 默认所有关节均为控制器使能与运行的常驻必需轴；对带触点热插拔子模块的机构，
    // 派生类可将热插拔轴返回 false，并按 feedback.states[i] 独立门控该子模块输出。
    virtual bool joint_required(std::size_t /*joint_index*/) const
    {
        return true;
    }
    virtual bool prepare_mechanism(
        const CommandSnapshot &, std::uint8_t, const Feedback &, double)
    {
        return true;
    }
    virtual bool on_enter_running(
        std::uint8_t, const CommandSnapshot &, const Feedback &, double)
    {
        return true;
    }
    virtual bool compute_mechanism_commands(
        std::uint8_t mode, const CommandSnapshot & snapshot,
        const Feedback & feedback, double dt, JointCommands & commands) = 0;

private:
    static bool values_finite(const CommandSnapshot & snapshot)
    {
        const double values[] = {
            snapshot.chassis_vx, snapshot.chassis_vy, snapshot.chassis_wz,
            snapshot.arm_vx, snapshot.arm_vy, snapshot.arm_vz,
            snapshot.arm_wx, snapshot.arm_wy, snapshot.arm_wz,
            snapshot.gimbal_yaw_rate, snapshot.gantry_vx, snapshot.gantry_vy,
            snapshot.shooter_pitch_rate, snapshot.shooter_yaw_rate};
        return std::all_of(
            std::begin(values), std::end(values),
            [](double value) { return std::isfinite(value); });
    }

    bool bind_common_interfaces()
    {
        mit::reset_joint_interfaces(joints_);
        if (command_interfaces_.size() !=
                JointCount * mit::command_interface_names.size() ||
            state_interfaces_.size() !=
                JointCount * mit::full_state_interface_names.size()) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "接口数量异常：%zu 个命令接口和 %zu 个状态接口",
                command_interfaces_.size(), state_interfaces_.size());
            return false;
        }
        std::string error;
        for (auto & joint : joints_) {
            if (!mit::bind_joint_interfaces(
                    joint, command_interfaces_, state_interfaces_,
                    mit::full_state_interface_names, error)) {
                RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
                return false;
            }
        }
        interfaces_bound_ = true;
        return true;
    }

    Feedback read_feedback()
    {
        Feedback feedback{};
        feedback.valid = true;
        feedback.all_enabled = true;
        for (std::size_t i = 0; i < JointCount; ++i) {
            const auto state = mit::read_feedback(
                state_interfaces_, joints_[i], feedback_timeout_s_, feedback.joints[i]);
            feedback.states[i] = state;
            if (state == mit::FeedbackState::Fault) {
                feedback.valid = false;
                feedback.fault = true;
                feedback.all_enabled = false;
                feedback.failed_joint = i;
                return feedback;
            }
            if (!joint_required(i)) {
                continue;
            }
            if (!mit::valid_feedback(state)) {
                feedback.valid = false;
                feedback.fault = false;
                feedback.all_enabled = false;
                feedback.failed_joint = i;
                return feedback;
            }
            if (state != mit::FeedbackState::Enabled) {
                feedback.all_enabled = false;
            }
        }
        return feedback;
    }

    void clear_commands()
    {
        for (auto & command : command_interfaces_) {
            command.set_value(0.0);
        }
    }

    bool write_commands(const JointCommands & commands)
    {
        for (const auto & command : commands) {
            if (!std::isfinite(command.position) || !std::isfinite(command.velocity) ||
                !std::isfinite(command.effort) || !std::isfinite(command.kp) ||
                !std::isfinite(command.kd) || command.kp < 0.0 || command.kd < 0.0) {
                return false;
            }
        }
        for (std::size_t i = 0; i < JointCount; ++i) {
            if (!mit::write_joint_command(command_interfaces_, joints_[i], commands[i])) {
                return false;
            }
        }
        return true;
    }

    void write_disabled()
    {
        const JointCommands commands{};
        if (!write_commands(commands)) {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "写入失能命令失败");
        }
    }

    void write_enabling(const Feedback & feedback)
    {
        JointCommands commands{};
        for (std::size_t i = 0; i < JointCount; ++i) {
            if (!joint_required(i)) {
                continue;
            }
            commands[i].position = feedback.joints[i].position;
            commands[i].enable = true;
        }
        if (!write_commands(commands)) {
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "写入使能等待命令失败");
        }
    }

    void reset_runtime_state()
    {
        state_ = State::Disabled;
        active_mode_ = command_constants::kModeDisabled;
        enable_started_at_.reset();
        stop_mechanism();
    }

    void transition_to_disabled()
    {
        const bool was_active = state_ != State::Disabled;
        state_ = State::Disabled;
        active_mode_ = command_constants::kModeDisabled;
        enable_started_at_.reset();
        if (was_active) {
            stop_mechanism();
        }
        write_disabled();
    }

    void handle_command_unavailable()
    {
        if (state_ == State::Fault) {
            write_disabled();
            return;
        }
        if (state_ != State::Disabled) {
            transition_to_disabled();
        } else {
            write_disabled();
        }
    }

    void latch_fault(uint64_t generation, const char * reason)
    {
        RCLCPP_ERROR_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), 1000,
            "机构进入 Fault：%s", reason);
        fault_latched_ = true;
        fault_latched_generation_ = generation;
        state_ = State::Fault;
        active_mode_ = command_constants::kModeDisabled;
        enable_started_at_.reset();
        stop_mechanism();
        write_disabled();
    }

    ControlCommandReceiver command_receiver_;
    std::string command_topic_{"/robot/control"};
    double command_timeout_s_{0.2};
    double feedback_timeout_s_{0.2};
    double enable_timeout_s_{0.2};
    std::uint8_t active_mode_{command_constants::kModeDisabled};
    State state_{State::Disabled};
    bool interfaces_bound_{false};
    std::uint64_t last_generation_{0};
    bool fault_latched_{false};
    std::uint64_t fault_latched_generation_{0};
    std::optional<TimePoint> enable_started_at_;
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__MECHANISM_CONTROLLER_BASE_HPP_
