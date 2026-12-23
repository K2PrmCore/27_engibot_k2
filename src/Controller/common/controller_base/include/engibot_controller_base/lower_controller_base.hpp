#ifndef ENGIBOT_CONTROLLER_BASE__LOWER_CONTROLLER_BASE_HPP_
#define ENGIBOT_CONTROLLER_BASE__LOWER_CONTROLLER_BASE_HPP_

#include <algorithm>
#include <cstddef>
#include <exception>
#include <limits>
#include <string>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

namespace engibot_controller
{

// 查找某个关节和字段的唯一接口句柄；各控制器保留自己的字段表，并报告缺失或重复。
enum class InterfaceLookup { Unique, Missing, Duplicate };

template<typename Interfaces>
InterfaceLookup find_unique_interface(
    const Interfaces & interfaces, const std::string & joint, const std::string & field,
    std::size_t & index)
{
    InterfaceLookup result = InterfaceLookup::Missing;
    for (std::size_t i = 0; i < interfaces.size(); ++i) {
        const auto & handle = interfaces[i];
        if (handle.get_prefix_name() != joint || handle.get_interface_name() != field) {
            continue;
        }
        if (result == InterfaceLookup::Unique) {
            return InterfaceLookup::Duplicate;
        }
        index = i;
        result = InterfaceLookup::Unique;
    }
    return result;
}

// 下层控制器基类：持有导出的参考槽存储与硬件命令借用句柄；Humble 的 update() 为 final。
class LowerControllerBase : public controller_interface::ChainableControllerInterface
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
        clear_commands();
        clear_reference_slots();
        reset_controller();
        const auto result = activate_controller();
        if (result != CallbackReturn::SUCCESS) {
            clear_commands();
            clear_reference_slots();
        }
        return result;
    }

    CallbackReturn on_deactivate(const LifecycleState &) final
    {
        clear_commands();
        clear_reference_slots();
        reset_controller();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn on_cleanup(const LifecycleState & state) final
    {
        on_deactivate(state);
        cleanup_controller();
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

protected:
    virtual CallbackReturn declare_parameters() = 0;
    virtual CallbackReturn configure_controller() = 0;
    virtual CallbackReturn activate_controller() = 0;
    virtual void reset_controller() = 0;
    virtual void cleanup_controller() = 0;

    virtual std::vector<std::string> reference_names() const = 0;
    bool on_set_chained_mode(bool chained_mode) override = 0;
    // 正式链之外调用者写入时，把导出参考槽清空。
    ReturnType update_reference_from_subscribers() final
    {
        clear_reference_slots();
        return ReturnType::OK;
    }
    ReturnType update_and_write_commands(
        const rclcpp::Time & time, const rclcpp::Duration & period) override = 0;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() final
    {
        const auto names = reference_names();
        reference_interfaces_.resize(names.size());
        clear_reference_slots();
        const std::string prefix = get_node()->get_name();
        std::vector<hardware_interface::CommandInterface> handles;
        handles.reserve(names.size());
        for (std::size_t i = 0; i < names.size(); ++i) {
            handles.emplace_back(prefix, names[i], &reference_interfaces_[i]);
        }
        return handles;
    }

    // 在 controller_manager 归还借用句柄前保持这些地址稳定。
    void clear_reference_slots()
    {
        std::fill(reference_interfaces_.begin(), reference_interfaces_.end(),
            std::numeric_limits<double>::quiet_NaN());
    }

    // 当前所有执行控制器都以清零全部硬件命令的方式释放。
    virtual void clear_commands()
    {
        for (auto & command : command_interfaces_) {
            command.set_value(0.0);
        }
    }
};

}  // namespace engibot_controller

#endif  // ENGIBOT_CONTROLLER_BASE__LOWER_CONTROLLER_BASE_HPP_
