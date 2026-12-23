#ifndef ENGIBOT_CONTROL__OBSERVER_BASE_HPP_
#define ENGIBOT_CONTROL__OBSERVER_BASE_HPP_

namespace engibot_control
{

// 同步单拍观测器：具体观测器自己持有输入历史，reset() 清空历史，
// update() 写出本拍估计值。
template<typename Measurement, typename Estimate>
class ObserverBase
{
public:
    virtual ~ObserverBase() = default;

    virtual void reset() = 0;
    virtual bool update(
        const Measurement & measurement, double dt, Estimate & estimate) = 0;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__OBSERVER_BASE_HPP_
