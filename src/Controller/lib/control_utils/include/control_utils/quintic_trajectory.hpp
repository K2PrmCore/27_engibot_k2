#ifndef CONTROL_UTILS__QUINTIC_TRAJECTORY_HPP_
#define CONTROL_UTILS__QUINTIC_TRAJECTORY_HPP_

#include <array>
#include <cmath>

namespace control_utils
{

// 某一时刻的标量位置、速度与加速度，均使用 SI 单位。
struct TrajectoryPoint
{
    double position{0.0};
    double velocity{0.0};
    double acceleration{0.0};
};

// 五次多项式轨迹段：两端位置、速度、加速度均使用物理单位。
class QuinticTrajectory final
{
public:
    bool set_trajectory(
        const TrajectoryPoint & start, double goal, double duration_s)
    {
        return set_trajectory(start, TrajectoryPoint{goal, 0.0, 0.0}, duration_s);
    }

    bool set_trajectory(
        const TrajectoryPoint & start, const TrajectoryPoint & goal, double duration_s)
    {
        if (!finite(start) || !finite(goal) ||
            !std::isfinite(duration_s) || duration_s <= 0.0) {
            *this = QuinticTrajectory{};
            return false;
        }

        QuinticTrajectory next;
        next.start_ = start;
        next.goal_ = goal;
        next.duration_s_ = duration_s;
        const double delta = goal.position - start.position;
        const double vg = goal.velocity * duration_s;
        const double ag = goal.acceleration * duration_s * duration_s;
        const double v = start.velocity * duration_s;
        const double a = start.acceleration * duration_s * duration_s;
        next.c1_ = v;
        next.c2_ = 0.5 * a;
        next.c3_ = 10.0 * delta - 6.0 * v - 4.0 * vg - 1.5 * a + 0.5 * ag;
        next.c4_ = -15.0 * delta + 8.0 * v + 7.0 * vg + 1.5 * a - ag;
        next.c5_ = 6.0 * delta - 3.0 * v - 3.0 * vg - 0.5 * a + 0.5 * ag;
        if (!std::isfinite(next.c1_) || !std::isfinite(next.c2_) ||
            !std::isfinite(next.c3_) || !std::isfinite(next.c4_) ||
            !std::isfinite(next.c5_)) {
            *this = QuinticTrajectory{};
            return false;
        }
        next.ready_ = true;
        *this = next;
        return true;
    }

    // 静止起点重载：初始位置为 start，初始速度和加速度均为零。
    bool set_trajectory(double start, double goal, double duration_s)
    {
        return set_trajectory(TrajectoryPoint{start, 0.0, 0.0}, goal, duration_s);
    }

    // 未设置轨迹、time_s 非有限或计算结果非有限时返回 false 且不修改 point；
    // 段外钳制到对应端点，保留指定的速度与加速度。
    bool sample(double time_s, TrajectoryPoint & point) const
    {
        if (!ready_ || !std::isfinite(time_s)) {
            return false;
        }
        if (time_s <= 0.0) {
            point = start_;
            return true;
        }
        const double u = time_s / duration_s_;
        if (u >= 1.0) {
            point = goal_;
            return true;
        }
        const double position =
            start_.position + u * (c1_ + u * (c2_ + u * (c3_ + u * (c4_ + u * c5_))));
        const double velocity =
            (c1_ + u * (2.0 * c2_ + u * (3.0 * c3_ + u * (4.0 * c4_ + u * 5.0 * c5_)))) /
            duration_s_;
        const double acceleration =
            (2.0 * c2_ + u * (6.0 * c3_ + u * (12.0 * c4_ + u * 20.0 * c5_))) /
            (duration_s_ * duration_s_);
        if (!std::isfinite(position) || !std::isfinite(velocity) ||
            !std::isfinite(acceleration)) {
            return false;
        }
        point = TrajectoryPoint{position, velocity, acceleration};
        return true;
    }

    // 五次位置曲线与四次速度曲线的 Bernstein 控制点包围整段，避免漏掉采样点间的峰值。
    bool within_limits(double lower, double upper, double max_velocity) const
    {
        if (!ready_ || !std::isfinite(lower) || !std::isfinite(upper) ||
            lower >= upper || !std::isfinite(max_velocity) || max_velocity <= 0.0) {
            return false;
        }
        const double t = duration_s_;
        const double v0 = start_.velocity * t / 5.0;
        const double v1 = goal_.velocity * t / 5.0;
        const std::array<double, 6> position{
            start_.position, start_.position + v0,
            start_.position + 2.0 * v0 + start_.acceleration * t * t / 20.0,
            goal_.position - 2.0 * v1 + goal_.acceleration * t * t / 20.0,
            goal_.position - v1, goal_.position};
        const std::array<double, 5> velocity{
            start_.velocity, start_.velocity + start_.acceleration * t / 4.0,
            5.0 * (position[3] - position[2]) / t,
            goal_.velocity - goal_.acceleration * t / 4.0, goal_.velocity};
        return bounded(position, lower, upper, 5) &&
            bounded(velocity, -max_velocity, max_velocity, 5);
    }

private:
    template<std::size_t N>
    static bool bounded(
        std::array<double, N> points, double lower, double upper, unsigned depth)
    {
        bool inside = true;
        for (const double value : points) {
            if (!std::isfinite(value)) {
                return false;
            }
            inside = inside && value >= lower && value <= upper;
        }
        if (inside) {
            return true;
        }
        // 二分收紧凸包，固定深度仍无法证明满足限值则拒绝。
        if (depth == 0 || points.front() < lower || points.front() > upper ||
            points.back() < lower || points.back() > upper) {
            return false;
        }
        std::array<double, N> left{}, right{};
        for (std::size_t k = 0; k < N; ++k) {
            left[k] = points[0];
            right[N - 1 - k] = points[N - 1 - k];
            for (std::size_t j = 0; j + k + 1 < N; ++j) {
                points[j] = 0.5 * (points[j] + points[j + 1]);
            }
        }
        return bounded(left, lower, upper, depth - 1) &&
            bounded(right, lower, upper, depth - 1);
    }

    static bool finite(const TrajectoryPoint & point)
    {
        return std::isfinite(point.position) && std::isfinite(point.velocity) &&
            std::isfinite(point.acceleration);
    }

    TrajectoryPoint start_{};
    TrajectoryPoint goal_{};
    double duration_s_{0.0};
    double c1_{0.0};
    double c2_{0.0};
    double c3_{0.0};
    double c4_{0.0};
    double c5_{0.0};
    bool ready_{false};
};

}  // namespace control_utils

#endif  // CONTROL_UTILS__QUINTIC_TRAJECTORY_HPP_
