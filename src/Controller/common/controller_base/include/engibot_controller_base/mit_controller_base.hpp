#ifndef ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_

#include "input_interface/timeouts.hpp"

#include <algorithm>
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

// 共享的 MIT 下层控制拍：授权代次、参考槽校验、故障锁存、反馈、使能顺序和写失败清零
// 统一由基类负责；派生只保留自身生命周期、绑定、参考载荷解析与控制律。
template<
    std::size_t JointCount, typename ReferenceT, std::size_t ReferenceCount,
    std::size_t SequenceSlot, std::size_t EpochSlot>
class MitControllerBase : public LowerControllerBase
{
protected:
    using Reference = ReferenceT;
    using JointCommands = std::array<mit::JointCommand, JointCount>;
    using JointFeedbacks = std::array<mit::JointFeedback, JointCount>;
    using ReferenceFrame = std::array<double, ReferenceCount>;

    static_assert(ReferenceCount > 0, "参考布局必须至少包含一个槽位");
    static_assert(SequenceSlot < ReferenceCount, "序号槽超出参考槽范围");
    static_assert(EpochSlot < ReferenceCount, "授权代次槽超出参考槽范围");
    static_assert(SequenceSlot != EpochSlot, "序号槽与授权代次槽必须不同");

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

    struct ReferenceCache
    {
        std::uint64_t epoch{0};
        mit::TimePoint accepted_at{};
        Reference reference{};
    };

    enum class ReferenceDecodeResult
    {
        Accepted,
        Rejected,
        Deferred,
    };

    enum class ReferenceLossReason
    {
        Missing,
        Expired,
        WrongEpoch,
        InvalidHeader,
        InvalidPayload,
        Duplicate,
        Rollback,
    };

    // 授权边界默认清理参考缓存与序号水位；新非零代次同时清除电机故障锁存。
    virtual void on_authorization_boundary(
        mit::TimePoint, const Authorization & authorization)
    {
        clear_reference_cache();
        if (authorization.new_generation) {
            motor_fault_latched_ = false;
            fault_latch_epoch_ = 0;
        }
        if (authorization.authorized && authorization.epoch != sequence_watermark_.epoch) {
            reset_sequence_watermark(authorization.epoch);
        }
    }

    // 解析已通过头部、代次和严格递增序号校验的参考载荷；Deferred 表示本拍不消费参考
    // 但仍保留派生缓存的等待状态（例如机械臂跟踪建立同步帧的等待阶段）。
    virtual ReferenceDecodeResult decode_reference(
        mit::TimePoint now, const Authorization & authorization,
        const ReferenceFrame & frame, Reference & reference) = 0;

    // 派生特有缓存状态清理钩子；公共缓存由 clear_reference_cache() 统一清理。
    virtual void on_reference_cache_cleared() {}

    // 调用方在 clear_reference_cache() 之后可使用旧缓存时，可在此给出回退参考。
    // 默认只在缺拍/重复序号且缓存仍新鲜时复用已接受参考；过期、错代、释放和回滚默认失能。
    virtual bool on_reference_unavailable(
        mit::TimePoint now, const Authorization & authorization,
        ReferenceLossReason reason, Reference & reference)
    {
        const bool reusable_reason = reason == ReferenceLossReason::Missing ||
            reason == ReferenceLossReason::Duplicate;
        if (!reusable_reason || reference_cache_.epoch == 0 ||
            reference_cache_.epoch != authorization.epoch ||
            !mit::is_fresh(reference_cache_.accepted_at, now, reference_timeout_s_)) {
            return false;
        }
        reference = reference_cache_.reference;
        return true;
    }

    virtual void on_reference_released(mit::TimePoint) {}
    virtual void on_motor_fault(mit::TimePoint) {}

    virtual bool compute_commands(
        mit::Action action, const Reference & reference, const Feedback & feedback,
        double dt, JointCommands & commands) = 0;

    virtual void on_command_error(mit::TimePoint)
    {
        clear_reference_cache();
        clear_reference_slots();
    }

    // 整组校验通过后逐轴写入；机械臂不再单独维护写入校验实现。
    virtual bool write_commands(const JointCommands & commands)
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

    void clear_reference_cache()
    {
        reference_cache_ = ReferenceCache{};
        on_reference_cache_cleared();
    }

    // 生命周期复位统一清理本拍运行态与序号水位，但保留最后非零授权代次和故障锁存，
    // 使同一授权代次重入不会被误判为新代次而绕过故障锁存。
    void reset_controller_state()
    {
        reset_enable();
        clear_reference_cache();
        reset_sequence_watermark(0);
        authorization_active_ = false;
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
        } else if (motor_fault_latched_ && fault_latch_epoch_ == authorization.epoch) {
            // 同一授权代次内的电机故障不自动恢复，必须等待新的非零授权代次。
            clear_reference_slots();
        } else {
            const bool reference_valid = read_reference_common(now, authorization, reference);
            // 参考退出的这一拍仍需检查上一拍已发出的使能请求。
            if (reference_valid || enable_requested_) {
                feedback = read_feedback();
            }
            action = update_enable(now, reference_valid, feedback, authorization);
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
    ReferenceCache reference_cache_{};

private:
    Feedback read_feedback()
    {
        Feedback feedback{};
        feedback.valid = true;
        feedback.all_enabled = true;
        for (std::size_t i = 0; i < JointCount; ++i) {
            const auto state = mit::read_feedback(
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
        mit::TimePoint now, bool reference_valid, const Feedback & feedback,
        const Authorization & authorization)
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
            latch_motor_fault(authorization.epoch);
            on_motor_fault(now);
            return mit::Action::Disable;
        }
        if (!reference_valid) {
            return mit::Action::Disable;
        }
        // 所有 MIT 下层先确认硬件已失能，再请求使能。
        if (!enable_requested_ && feedback.all_enabled) {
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

    void latch_motor_fault(std::uint64_t epoch)
    {
        motor_fault_latched_ = true;
        fault_latch_epoch_ = epoch;
    }

    bool read_reference_common(
        mit::TimePoint now, const Authorization & authorization, Reference & reference)
    {
        if (!is_in_chained_mode() || reference_interfaces_.size() != ReferenceCount) {
            clear_reference_slots();
            clear_reference_cache();
            return false;
        }
        ReferenceFrame frame{};
        for (std::size_t slot = 0; slot < ReferenceCount; ++slot) {
            frame[slot] = reference_interfaces_[slot];
        }
        clear_reference_slots();

        const bool all_nan = std::all_of(
            frame.begin(), frame.end(), [](double value) { return std::isnan(value); });
        if (all_nan) {
            const auto reason = reference_cache_.epoch != 0 &&
                reference_cache_.epoch == authorization.epoch &&
                !mit::is_fresh(reference_cache_.accepted_at, now, reference_timeout_s_) ?
                ReferenceLossReason::Expired : ReferenceLossReason::Missing;
            if (on_reference_unavailable(now, authorization, reason, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }

        std::uint64_t epoch = 0;
        if (!operator_command::is_exact_nonnegative_integer(frame[EpochSlot], epoch)) {
            if (on_reference_unavailable(
                    now, authorization, ReferenceLossReason::InvalidHeader, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }
        if (epoch == 0) {
            std::uint64_t sequence = 0;
            if (operator_command::is_exact_nonnegative_integer(frame[SequenceSlot], sequence) &&
                sequence >= 1) {
                if (sequence_watermark_.epoch != authorization.epoch) {
                    reset_sequence_watermark(authorization.epoch);
                }
                if (sequence > sequence_watermark_.sequence) {
                    sequence_watermark_.sequence = sequence;
                }
            }
            clear_reference_cache();
            on_reference_released(now);
            return false;
        }
        if (epoch != authorization.epoch) {
            if (on_reference_unavailable(
                    now, authorization, ReferenceLossReason::WrongEpoch, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }

        std::uint64_t sequence = 0;
        if (!operator_command::is_exact_nonnegative_integer(frame[SequenceSlot], sequence) ||
            sequence == 0) {
            if (on_reference_unavailable(
                    now, authorization, ReferenceLossReason::InvalidHeader, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }
        if (sequence_watermark_.epoch != authorization.epoch) {
            reset_sequence_watermark(authorization.epoch);
        }
        if (sequence <= sequence_watermark_.sequence) {
            const ReferenceLossReason reason = sequence < sequence_watermark_.sequence ?
                ReferenceLossReason::Rollback : ReferenceLossReason::Duplicate;
            if (on_reference_unavailable(now, authorization, reason, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }

        // 帧头合法后先消费序号，后续载荷被拒也不能重放同一序号。
        sequence_watermark_.sequence = sequence;
        Reference candidate{};
        const ReferenceDecodeResult result =
            decode_reference(now, authorization, frame, candidate);
        if (result == ReferenceDecodeResult::Deferred) {
            return false;
        }
        if (result == ReferenceDecodeResult::Rejected) {
            if (on_reference_unavailable(
                    now, authorization, ReferenceLossReason::InvalidPayload, reference)) {
                return true;
            }
            clear_reference_cache();
            return false;
        }
        reference_cache_.epoch = authorization.epoch;
        reference_cache_.accepted_at = now;
        reference_cache_.reference = candidate;
        reference = candidate;
        return true;
    }

    std::uint64_t authorization_epoch_{0};
    bool authorization_active_{false};
    bool motor_fault_latched_{false};
    std::uint64_t fault_latch_epoch_{0};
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
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__MIT_CONTROLLER_BASE_HPP_
