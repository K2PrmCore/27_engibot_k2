#ifndef GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_
#define GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_

#include <string>

#include "engibot_controller_base/motion_controller_base.hpp"
#include "gimbal_motion_controller/gimbal_motion_spec.hpp"

namespace engibot_controller
{

class GimbalMotionController final :
    public MotionControllerBase<GimbalMotionSpec>
{
public:
    using Base = MotionControllerBase<GimbalMotionSpec>;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

private:
    using Target = Base::Target;
    using Reference = Base::Reference;
    using CommandContext = Base::CommandContext;

    CallbackReturn declare_parameters() override;
    CallbackReturn configure_controller() override;
    bool read_target(
        const CommandContext & context, Target & target) override;
    bool compute_reference(
        const CommandContext & context, const Target & target,
        Reference & reference) override;

    // 配置参数
    std::string joint_name_;
    double max_yaw_rate_{2.0};
};

}  // namespace engibot_controller

#endif  // GIMBAL_MOTION_CONTROLLER__GIMBAL_MOTION_CONTROLLER_HPP_
