#ifndef ENGIBOT_CONTROL__TRAJECTORY_BASE_HPP_
#define ENGIBOT_CONTROL__TRAJECTORY_BASE_HPP_

#include <cmath>

namespace engibot_control
{

// 某一时刻的标量位置、速度与加速度，均使用 SI 单位。
struct TrajectoryPoint
{
    double position{0.0};
    double velocity{0.0};
    double acceleration{0.0};
};

// 无状态轨迹段查询：先 set_trajectory(start, goal, duration_s)，再 sample(time_s, point)。
// duration_s 单位为 s，time_s 从轨迹段起点计时；查询可重复或乱序。
// set_trajectory 失败时会清空上一段轨迹。
class TrajectoryBase
{
public:
    virtual ~TrajectoryBase() = default;

    virtual bool set_trajectory(
        const TrajectoryPoint & start, double goal, double duration_s) = 0;
    // 两端均指定状态，旧的位置终点接口继续表示静止终点。
    virtual bool set_trajectory(
        const TrajectoryPoint & start, const TrajectoryPoint & goal, double duration_s) = 0;
    virtual bool sample(double time_s, TrajectoryPoint & point) const = 0;
    virtual bool within_limits(double lower, double upper, double max_velocity) const = 0;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__TRAJECTORY_BASE_HPP_
