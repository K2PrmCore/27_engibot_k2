#ifndef ENGIBOT_CONTROLLER_BASE__UPPER_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__UPPER_CONTROLLER_BASE_HPP_

#include <cstddef>
#include <exception>
#include <limits>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

namespace engibot_controller
{

// 上层控制器基类：统一生命周期编排、接口按名绑定与参考槽清理。
// 激活、停用和清理时的参考槽绑定、释放与解除绑定由基类按固定顺序调度，
// 派生只保留参数声明、实际配置以及自身状态接口和算法资源的管理。
class UpperControllerBase : public controller_interface::ControllerInterface
{
public:
    using CallbackReturn = controller_interface::CallbackReturn;
    using ReturnType = controller_interface::return_type;
    using LifecycleState = rclcpp_lifecycle::State;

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
            return configure_controller();
        } catch (const std::exception & error) {
            RCLCPP_ERROR(get_node()->get_logger(), "控制器配置失败：%s", error.what());
            return CallbackReturn::ERROR;
        }
    }

    CallbackReturn on_activate(const LifecycleState &) final
    {
        clear_reference_slots();
        if (!prepare_activation()) {
            clear_reference_slots();
            return CallbackReturn::ERROR;
        }
        const auto result = activate_controller();
        if (result != CallbackReturn::SUCCESS) {
            on_activation_failed();
            clear_reference_slots();
        }
        return result;
    }

    CallbackReturn on_deactivate(const LifecycleState &) final
    {
        // 必须先释放参考：此时参考接口仍处于绑定状态，释放策略才能写出释放帧。
        release_reference();
        deactivate_controller();
        finish_deactivation();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const LifecycleState & state) final
    {
        on_deactivate(state);
        cleanup_controller();
        finish_cleanup();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_shutdown(const LifecycleState & state) final
    {
        return on_cleanup(state);
    }

    CallbackReturn on_error(const LifecycleState & state) override
    {
        return on_cleanup(state);
    }

    ReturnType update(const rclcpp::Time & time, const rclcpp::Duration & period) override = 0;

protected:
    virtual CallbackReturn declare_parameters() = 0;
    virtual CallbackReturn configure_controller() = 0;

    // 激活前准备：参考槽清空后调用，返回 false 使激活失败。
    virtual bool prepare_activation() { return true; }

    // 激活业务：默认成功，派生在此绑定自身状态接口或启停工作线程。
    virtual CallbackReturn activate_controller() { return CallbackReturn::SUCCESS; }

    // 激活失败后的回滚，撤销 activate_controller 已完成的模块侧准备。
    virtual void on_activation_failed() {}

    // 停用业务：此前已按释放协议释放参考，此后才解除参考绑定。
    virtual void deactivate_controller() {}

    // 参考释放协议入口，由派生按自身参考布局实现。
    virtual void release_reference() = 0;

    // 停用收尾：在参考释放与 deactivate_controller 之后调用。
    virtual void finish_deactivation() {}

    // 清理业务：在停用流程之后调用。
    virtual void cleanup_controller() {}

    // 清理收尾：在 cleanup_controller 之后调用。
    virtual void finish_cleanup() {}

    // 按完整层级名称绑定单个接口；允许乱序绑定，缺失或重复名称失败且不改变索引。
    // 在给的interfaces里面找到一个叫full_name的，然后把下标存进index
    template<typename Interfaces>
    static bool bind_interface(
        const Interfaces & interfaces, const std::string & full_name, std::size_t & index)
    {
        bool found = false;
        std::size_t matched_index = 0;
        for (std::size_t i = 0; i < interfaces.size(); ++i) {
            if (interfaces[i].get_name() != full_name) {
                continue;
            }
            if (found) {
                return false;
            }
            matched_index = i;
            found = true;
        }
        if (!found) {
            return false;
        }
        index = matched_index;
        return true;
    }

    // 名称绑定前与部分激活失败时都可安全调用。
    // 在 on_activate() 开始时，以及激活失败时调用，清除残留的参考值，设为NaN
    void clear_reference_slots()
    {
        for (auto & slot : command_interfaces_) {
            slot.set_value(std::numeric_limits<double>::quiet_NaN());
        }
    }
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__UPPER_CONTROLLER_BASE_HPP_
