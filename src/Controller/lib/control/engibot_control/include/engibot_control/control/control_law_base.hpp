#ifndef ENGIBOT_CONTROL__CONTROL_LAW_BASE_HPP_
#define ENGIBOT_CONTROL__CONTROL_LAW_BASE_HPP_

namespace engibot_control
{

// 单拍控制律：compute() 成功时返回 true 并写出本拍输出；dt 单位为 s。
// 每个控制律自己持有历史状态和复位策略。
template<typename State, typename Reference, typename Output, typename... Context>
class ControlLawBase
{
public:
    virtual ~ControlLawBase() = default;

    virtual bool compute(
        const State & state, const Reference & reference, const Context &... context,
        double dt, Output & output) = 0;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__CONTROL_LAW_BASE_HPP_
