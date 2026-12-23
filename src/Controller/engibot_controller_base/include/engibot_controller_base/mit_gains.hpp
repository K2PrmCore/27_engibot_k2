#ifndef ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_
#define ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_

#include <array>
#include <cstddef>

namespace engibot_controller::mit
{

template <std::size_t JointCount>
struct JointGains
{
    std::array<double, JointCount> kp{};
    std::array<double, JointCount> kd{};
};

}  // namespace engibot_controller::mit

#endif  // ENGIBOT_CONTROLLER_BASE__MIT_GAINS_HPP_
