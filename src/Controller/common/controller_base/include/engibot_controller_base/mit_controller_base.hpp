#ifndef ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_

#include "input_interface/timeouts.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <rclcpp/logging.hpp>

#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>

#include "engibot_controller_base/lower_controller_base.hpp"
#include "engibot_controller_base/mit_joint_interfaces.hpp"
#include "operator_command/enable_receiver.hpp"
#include "operator_command/operator_command.hpp"

namespace engibot_controller
{

// 共享的 MIT 下层控制拍：授权代次、参考→反馈→使能的调用顺序和写失败清零
// 统一由基类负责；各控制器只保留自身生命周期、绑定、参考布局与控制律。
template<std::size_t JointCount, typename ReferenceT>
class MitControllerBase : public LowerControllerBase
{
protected:
    using Reference = ReferenceT;
    using JointCommands = std::array<mit::JointCommand, JointCount>;
    using JointFeedbacks = std::array<mit::JointFeedback, JointCount>;

    struct Feedback
    {
        bool valid{false};
        bool all_enabled{false};
        bool fault{false};
        bool enable_lost{false};
        JointFeedbacks joints{};
    };

    struct Authorization
    {
        bool authorized{false};
        bool changed{false};
        std::uint64_t epoch{0};
        bool new_generation{false};
    };

    struct SequenceWatermark
    {
        std::uint64_t epoch{0};
        std::uint64_t sequence{0};
    };

    // 换代、撤权和失效都在这里丢弃本拍参考槽；派生只清理自己的缓存和模式。
    virtual void on_authorization_boundary(
        mit::TimePoint now, const Authorization & authorization) = 0;
    virtual bool read_reference(
        mit::TimePoint now, const Authorization & authorization, Reference & reference) = 0;
    virtual void clear_reference_cache() = 0;
    virtual bool enable_feedback_only() const { return false; }
    virtual bool require_disabled_feedback() const { return false; }
    virtual void on_invalid_reference(mit::TimePoint) {}
    virtual void on_motor_fault(mit::TimePoint) {}
    virtual bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) = 0;
    virtual void on_command_error(mit::TimePoint now) = 0;

    // 默认逐轴写入；机械臂可先校验整组，再委托这里写入。
    virtual bool write_commands(const JointCommands & commands)
    {
        for (std::size_t i = 0; i < JointCount; ++i) {
            if (!mit::write_joint_command(command_interfaces_, joints_[i], commands[i])) {
                return false;
            }
        }
        return true;
    }

    ReturnType update_and_write_commands(
        const rclcpp::Time &, const rclcpp::Duration & period) final
    {
        const auto now = mit::SteadyClock::now();
        const double dt = period.seconds();
        const auto authorization = update_authorization(now);
        Reference reference{};
        Feedback feedback{};
        mit::Action action = mit::Action::Disable;
        if (authorization.changed || !authorization.authorized) {
            // 先清参考槽，再进入边界处理，保证同拍不会混用旧授权和旧参考。
            clear_reference_slots();
            on_authorization_boundary(now, authorization);
        } else {
            const bool reference_valid = read_reference(now, authorization, reference);
            // 参考退出的这一拍仍需检查上一拍已发出的使能请求。
            if (reference_valid || enable_requested_) {
                feedback = read_feedback();
            }
            action = update_enable(now, reference_valid, feedback);
        }

        if (action == mit::Action::Disable) {
            reset_enable();
        }
        JointCommands commands{};
        if (!compute_commands(action, reference, feedback, dt, commands) ||
            !write_commands(commands)) {
            clear_commands();
            reset_enable();
            on_command_error(now);
            return ReturnType::ERROR;
        }
        return ReturnType::OK;
    }

    void declare_timeout_parameters()
    {
        const double timeout_s = input_interface::default_timeout_s();
        auto_declare<double>("command_timeout_s", timeout_s);
        auto_declare<double>("feedback_timeout_s", timeout_s);
        auto_declare<double>("reference_timeout_s", timeout_s);
        auto_declare<double>("enable_timeout_s", timeout_s);
    }

    bool read_timeout_parameters()
    {
        const auto node = get_node();
        command_timeout_s_ = node->get_parameter("command_timeout_s").as_double();
        feedback_timeout_s_ = node->get_parameter("feedback_timeout_s").as_double();
        reference_timeout_s_ = node->get_parameter("reference_timeout_s").as_double();
        enable_timeout_s_ = node->get_parameter("enable_timeout_s").as_double();
        for (const double timeout_s : {
                command_timeout_s_, feedback_timeout_s_, reference_timeout_s_, enable_timeout_s_}) {
            if (!std::isfinite(timeout_s) || timeout_s <= 0.0) {
                RCLCPP_ERROR(node->get_logger(), "MIT 超时参数必须为有限正数");
                return false;
            }
        }
        return true;
    }

    void reset_sequence_watermark(std::uint64_t epoch)
    {
        sequence_watermark_.epoch = epoch;
        sequence_watermark_.sequence = 0;
    }

    void reset_enable()
    {
        enable_requested_ = false;
        enable_started_at_.reset();
        enable_acknowledged_.fill(false);
    }

    // 清最后非零代次与活跃性；序号水位和派生状态由派生按各自规则清理。
    void reset_authorization()
    {
        reset_enable();
        authorization_epoch_ = 0;
        authorization_active_ = false;
    }

    std::array<mit::Joint, JointCount> joints_{};
    operator_command::EnableReceiver enable_receiver_;
    double command_timeout_s_{0.2};
    double feedback_timeout_s_{0.2};
    double enable_timeout_s_{0.2};
    double reference_timeout_s_{0.2};
    SequenceWatermark sequence_watermark_{};

private:
    Feedback read_feedback()
    {
        Feedback feedback{};
        feedback.valid = true;
        feedback.all_enabled = true;
        const bool enable_only = enable_feedback_only();
        for (std::size_t i = 0; i < JointCount; ++i) {
            const auto state = enable_only ?
                mit::read_enable_feedback(
                    state_interfaces_, joints_[i], feedback_timeout_s_, feedback.joints[i]) :
                mit::read_feedback(
                    state_interfaces_, joints_[i], feedback_timeout_s_, feedback.joints[i]);
            if (!mit::valid_feedback(state)) {
                feedback.valid = false;
                feedback.all_enabled = false;
                feedback.fault = state == mit::FeedbackState::Fault;
                break;
            }
            const bool enabled = state == mit::FeedbackState::Enabled;
            feedback.enable_lost |= enable_acknowledged_[i] && !enabled;
            feedback.all_enabled &= enabled;
            enable_acknowledged_[i] = enabled;
        }
        return feedback;
    }

    mit::Action update_enable(
        mit::TimePoint now, bool reference_valid, const Feedback & feedback)
    {
        // 先判截止时间，迟到的全轴确认不能覆盖超时。
        const bool expired = enable_started_at_ &&
            now - *enable_started_at_ > std::chrono::duration<double>(enable_timeout_s_);
        if ((enable_requested_ || reference_valid) &&
            (!feedback.valid || feedback.enable_lost || expired)) {
            const char * reason = feedback.fault ? "电机故障" :
                !feedback.valid ? "反馈无效或过期" :
                feedback.enable_lost ? "电机失去使能" : "使能确认超时";
            RCLCPP_ERROR_THROTTLE(
                get_node()->get_logger(), *get_node()->get_clock(), 1000,
                "整组失能：%s", reason);
            clear_reference_slots();
            clear_reference_cache();
            on_motor_fault(now);
            return mit::Action::Disable;
        }
        if (!reference_valid) {
            on_invalid_reference(now);
            return mit::Action::Disable;
        }
        if (!enable_requested_ && require_disabled_feedback() && feedback.all_enabled) {
            return mit::Action::Disable;
        }
        enable_requested_ = true;
        if (!feedback.all_enabled) {
            if (!enable_started_at_) {
                enable_started_at_ = now;
            }
            return mit::Action::Hold;
        }
        enable_started_at_.reset();
        return mit::Action::Apply;
    }

    bool enable_requested_{false};
    std::optional<mit::TimePoint> enable_started_at_;
    std::array<bool, JointCount> enable_acknowledged_{};

    Authorization update_authorization(mit::TimePoint now)
    {
        Authorization authorization;
        auto epoch = enable_receiver_.read_epoch(now, command_timeout_s_);
        if (epoch > operator_command::kMaxExactInteger) {
            epoch = 0;
        }
        authorization.authorized = epoch != 0;
        authorization.epoch = authorization.authorized ? epoch : 0;
        authorization.new_generation =
            authorization.authorized && authorization.epoch != authorization_epoch_;
        authorization.changed = authorization.new_generation ||
            (authorization.authorized != authorization_active_);
        if (authorization.authorized) {
            authorization_epoch_ = authorization.epoch;
        }
        authorization_active_ = authorization.authorized;
        return authorization;
    }

    // 有效授权时记住最后非零代次；授权为 0 时只更新活跃性。
    std::uint64_t authorization_epoch_{0};
    bool authorization_active_{false};
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_
