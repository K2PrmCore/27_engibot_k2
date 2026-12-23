#ifndef ENGIBOT_CONTROLLER_BASE__MOTION_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__MOTION_CONTROLLER_BASE_HPP_

#include "input_interface/timeouts.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "engibot_controller_base/upper_controller_base.hpp"
#include "operator_command/operator_command.hpp"
#include "operator_command/operator_command_receiver.hpp"

namespace engibot_controller
{

// 无有效参考帧时导出槽位的释放协议。
enum class ReferenceReleasePolicy : std::uint8_t
{
    ClearSlots,           // 所有槽写 NaN，不消耗序号
    ZeroFrameContinuous,  // 每拍写 epoch=0 零帧并递增序号
    ZeroFrameOnExit,      // 仅活动参考退出时写一次 epoch=0 零帧
};

enum class ReferenceWriteResult : std::uint8_t
{
    Ok,
    Invalid,
    SequenceExhausted,
};

// 上层控制器统一单拍流程：模块只解析目标、读取自身反馈并计算控制参考；基类统一负责
// 一次命令快照、槽位绑定、序号/代次编码、整帧写入与释放协议。
template<typename MotionSpec>
class MotionControllerBase : public UpperControllerBase
{
public:
    using Spec = MotionSpec;
    using Target = typename Spec::Target;
    using Reference = typename Spec::Reference;
    using Frame = typename Spec::Frame;

    static constexpr std::size_t reference_count = Spec::reference_count;
    static constexpr std::size_t sequence_slot = Spec::sequence_slot;
    static constexpr std::size_t epoch_slot = Spec::epoch_slot;
    static constexpr ReferenceReleasePolicy release_policy = Spec::release_policy;

    static_assert(reference_count > 0, "参考布局必须至少包含一个槽位");
    static_assert(sequence_slot < reference_count, "序号槽超出参考槽范围");
    static_assert(epoch_slot < reference_count, "授权代次槽超出参考槽范围");
    static_assert(sequence_slot != epoch_slot, "序号槽与授权代次槽必须不同");

    controller_interface::InterfaceConfiguration command_interface_configuration() const final
    {
        controller_interface::InterfaceConfiguration config{
            controller_interface::interface_configuration_type::INDIVIDUAL, {}};
        config.names.reserve(reference_names_.size());
        for (const auto & name : reference_names_) {
            config.names.emplace_back(mit_controller_name_ + "/" + name);
        }
        return config;
    }

    ReturnType update(
        const rclcpp::Time & time, const rclcpp::Duration & period) final
    {
        if (!reference_bound_ ||
            (release_policy == ReferenceReleasePolicy::ZeroFrameContinuous &&
             !can_commit_reference())) {
            release_reference();
            return ReturnType::ERROR;
        }
        const double dt = period.seconds();
        const auto now = std::chrono::steady_clock::now();
        const auto * raw_snapshot = command_receiver_.read();
        const auto snapshot = raw_snapshot ?
            *raw_snapshot : operator_command::CommandSnapshot{};
        const bool fresh = operator_command::is_fresh(snapshot, now, command_timeout_s_);
        const std::uint64_t epoch = fresh ? operator_command::channel_epoch(snapshot, Spec::channel) : 0;
        const std::uint64_t session = fresh ? snapshot.session : 0;
        const bool boundary_changed =
            epoch != last_command_epoch_ || session != last_command_session_;
        last_command_epoch_ = epoch;
        last_command_session_ = session;
        if (epoch == 0) {
            on_invalid_command();
            release_reference();
            return ReturnType::OK;
        }

        const CommandContext context{
            now, time, dt, snapshot, epoch, session, boundary_changed};
        Target target{};
        Reference reference{};
        if (!read_target(context, target) ||
            !compute_reference(context, target, reference)) {
            release_reference();
            return ReturnType::OK;
        }
        const ReferenceWriteResult write_result =
            commit_reference(reference, context.epoch);
        if (write_result == ReferenceWriteResult::Ok) {
            return ReturnType::OK;
        }
        on_reference_rejected();
        release_reference();
        return write_result == ReferenceWriteResult::SequenceExhausted ?
            ReturnType::ERROR : ReturnType::OK;
    }

protected:
    // 单拍命令信息：仅在快照新鲜且通道代次有效（epoch 非零）时构造并传入模块
    // 阶段；session 为新鲜快照会话；snapshot 由 update() 内局部快照持有，仅在
    // 本拍调用期间有效。
    struct CommandContext
    {
        operator_command::TimePoint now;
        const rclcpp::Time & time;
        double dt;
        const operator_command::CommandSnapshot & snapshot;
        std::uint64_t epoch;
        std::uint64_t session;
        bool boundary_changed;
    };

    // 激活前由生命周期自动解绑旧参考、清空命令通道快照并按 Spec 重新绑定参考槽。
    bool prepare_activation() final
    {
        unbind_reference_interfaces();
        clear_command_channel();
        return bind_reference_interfaces();
    }

    // 激活失败时撤销参考绑定并清空命令通道快照。
    void on_activation_failed() final
    {
        unbind_reference_interfaces();
        clear_command_channel();
    }

    // 停用释放帧写完后解除参考绑定并清空命令通道快照；保留订阅供重激活恢复。
    void finish_deactivation() final
    {
        unbind_reference_interfaces();
        clear_command_channel();
    }

    // 清理阶段释放命令订阅并清空通道快照。
    void finish_cleanup() final
    {
        reset_command_channel();
    }

    // 指令过期或通道代次无效（epoch==0）时的业务失效清理，默认无动作。
    virtual void on_invalid_command() {}

    // 模块阶段：返回 true 表示本阶段成功；false 表示撤回本拍参考（含等待/算法失败），
    // 由基类按释放协议处理槽位。有效 epoch 已由基类保证。
    virtual bool read_target(
        const CommandContext & context, Target & target) = 0;
    virtual bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) = 0;

    // 已计算参考无法提交（载荷无效或序号耗尽）时调用，供模块清理策略状态。
    virtual void on_reference_rejected() {}

    // ZeroFrameOnExit 释放活动参考后调用，供模块做物理失效；槽位写入不由该钩子负责。
    virtual void on_reference_exit() {}

    void declare_command_parameters(const std::string & default_mit_controller_name)
    {
        auto_declare<std::string>("mit_controller_name", default_mit_controller_name);
        auto_declare<std::string>("operator_command_topic", "/robot/command");
        auto_declare<double>("command_timeout_s", input_interface::default_timeout_s());
    }

    // 读取并校验公共参数；返回空串表示通过，否则返回可定位到具体参数的错因。
    std::string read_command_parameters(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
    {
        if (!node) {
            return "命令节点为空";
        }
        mit_controller_name_ = node->get_parameter("mit_controller_name").as_string();
        command_topic_ = node->get_parameter("operator_command_topic").as_string();
        command_timeout_s_ = node->get_parameter("command_timeout_s").as_double();
        if (mit_controller_name_.empty()) {
            return "参数 mit_controller_name 不能为空";
        }
        if (command_topic_.empty()) {
            return "参数 operator_command_topic 不能为空";
        }
        if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0.0) {
            return "参数 command_timeout_s 必须为有限正数";
        }
        return {};
    }

    void configure_command_receiver(
        const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
    {
        command_receiver_.reset();
        command_receiver_.configure(node, command_topic_);
    }

    void clear_command_channel()
    {
        command_receiver_.clear();
        last_command_epoch_ = 0;
        last_command_session_ = 0;
    }

    void reset_command_channel()
    {
        command_receiver_.reset();
        last_command_epoch_ = 0;
        last_command_session_ = 0;
    }

    void set_reference_names(std::vector<std::string> names)
    {
        reference_names_ = std::move(names);
    }

    bool bind_reference_interfaces()
    {
        reference_bound_ = false;
        reference_active_ = false;
        reference_slots_.fill(0);
        if (reference_names_.size() != reference_count ||
            command_interfaces_.size() != reference_count) {
            return false;
        }
        for (std::size_t slot = 0; slot < reference_count; ++slot) {
            std::size_t index = 0;
            if (!bind_interface(
                    command_interfaces_,
                    mit_controller_name_ + "/" + reference_names_[slot], index)) {
                return false;
            }
            reference_slots_[slot] = index;
        }
        reference_bound_ = true;
        return true;
    }

    void unbind_reference_interfaces()
    {
        reference_bound_ = false;
        reference_active_ = false;
        reference_slots_.fill(0);
    }

    bool reference_active() const { return reference_active_; }

    // 窄访问：读取已绑定参考序号槽当前值，供模块检查下层 -1 重同步请求。
    double exported_reference_sequence() const
    {
        if (!valid_bound_slots()) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return command_interfaces_[reference_slots_[sequence_slot]].get_value();
    }

    // 统一释放入口：只按协议处理槽位；物理状态清理由模块边界处理和退出钩子负责。
    void release_reference() final
    {
        const bool was_active = reference_active_;
        reference_active_ = false;
        if (release_policy == ReferenceReleasePolicy::ClearSlots) {
            clear_reference_slots();
            return;
        }
        if (release_policy == ReferenceReleasePolicy::ZeroFrameOnExit && !was_active) {
            return;
        }
        if (can_write_release_frame()) {
            Frame frame{};
            const std::uint64_t next_sequence = reference_sequence_ + 1;
            double sequence_value = 0.0;
            if (operator_command::to_exact_double(next_sequence, sequence_value)) {
                frame[sequence_slot] = sequence_value;
                frame[epoch_slot] = 0.0;
                write_frame(frame);
                reference_sequence_ = next_sequence;
            }
        }
        if (release_policy == ReferenceReleasePolicy::ZeroFrameOnExit && was_active) {
            on_reference_exit();
        }
    }

    std::uint64_t reference_sequence_{0};
    std::string mit_controller_name_;
    double command_timeout_s_{0.2};

private:
    bool can_commit_reference() const
    {
        const std::uint64_t limit =
            release_policy == ReferenceReleasePolicy::ClearSlots ?
            operator_command::kMaxExactInteger :
            operator_command::kMaxExactInteger - 1;
        return reference_sequence_ < limit;
    }

    bool valid_bound_slots() const
    {
        return reference_bound_ && command_interfaces_.size() == reference_count;
    }

    bool can_write_release_frame() const
    {
        return valid_bound_slots() &&
            reference_sequence_ < operator_command::kMaxExactInteger;
    }

    ReferenceWriteResult commit_reference(
        const Reference & reference, std::uint64_t epoch)
    {
        double epoch_value = 0.0;
        if (!operator_command::to_exact_double(epoch, epoch_value)) {
            return ReferenceWriteResult::Invalid;
        }
        Frame frame{};
        Spec::encode(reference, frame);
        for (std::size_t slot = 0; slot < reference_count; ++slot) {
            if (slot == sequence_slot || slot == epoch_slot) {
                continue;
            }
            if (!std::isfinite(frame[slot])) {
                return ReferenceWriteResult::Invalid;
            }
        }
        if (!valid_bound_slots()) {
            return ReferenceWriteResult::Invalid;
        }
        if (!can_commit_reference()) {
            return ReferenceWriteResult::SequenceExhausted;
        }
        const std::uint64_t next_sequence = reference_sequence_ + 1;
        double sequence_value = 0.0;
        if (!operator_command::to_exact_double(next_sequence, sequence_value)) {
            return ReferenceWriteResult::SequenceExhausted;
        }
        frame[sequence_slot] = sequence_value;
        frame[epoch_slot] = epoch_value;
        write_frame(frame);
        reference_sequence_ = next_sequence;
        reference_active_ = true;
        return ReferenceWriteResult::Ok;
    }

    // 先写载荷槽，再写 reference_sequence 和 enable_epoch。
    void write_frame(const Frame & frame)
    {
        for (std::size_t slot = 0; slot < reference_count; ++slot) {
            if (slot == sequence_slot || slot == epoch_slot) {
                continue;
            }
            command_interfaces_[reference_slots_[slot]].set_value(frame[slot]);
        }
        command_interfaces_[reference_slots_[sequence_slot]].set_value(
            frame[sequence_slot]);
        command_interfaces_[reference_slots_[epoch_slot]].set_value(frame[epoch_slot]);
    }

    operator_command::OperatorCommandReceiver command_receiver_;
    std::string command_topic_;
    std::vector<std::string> reference_names_;
    std::array<std::size_t, reference_count> reference_slots_{};
    bool reference_bound_{false};
    bool reference_active_{false};
    std::uint64_t last_command_epoch_{0};
    std::uint64_t last_command_session_{0};
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__MOTION_CONTROLLER_BASE_HPP_
