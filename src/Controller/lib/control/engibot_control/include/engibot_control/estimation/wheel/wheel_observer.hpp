#ifndef ENGIBOT_CONTROL__WHEEL_OBSERVER_HPP_
#define ENGIBOT_CONTROL__WHEEL_OBSERVER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "engibot_control/control/mpc/swerve/swerve_types.hpp"
#include "engibot_control/estimation/observer_base.hpp"

namespace engibot_control::swerve_mpc
{

inline constexpr std::size_t wheel_state_size = 15;
using WheelState = std::array<double, wheel_state_size>;

// 状态块偏移与底盘模型一致。
inline constexpr std::size_t body_vx = 0;
inline constexpr std::size_t body_vy = 1;
inline constexpr std::size_t body_wz = 2;
inline constexpr std::size_t drive_omega = 3;
inline constexpr std::size_t steer_theta = 7;
inline constexpr std::size_t steer_omega = 11;
inline constexpr double drive_omega_lpf_tau = 0.005;

// MPC 线程上的测量观测器：轮速做一阶低通滤波，转向角按 pi 解缠，
// 轮半径把轮角速度换算成车体线速度。半径按值保存，由调用方通过
// set_wheel_radius() 更新。观测器自己持有实测历史，输出缓冲区不携带历史，
// MHE 修正不会污染实测历史。
class WheelObserver final : public engibot_control::ObserverBase<Feedback, WheelState>
{
public:
    WheelObserver() = default;
    explicit WheelObserver(double wheel_radius) : wheel_radius_(wheel_radius) {}

    void set_wheel_radius(double wheel_radius)
    {
        wheel_radius_ = wheel_radius;
    }

    void reset() override
    {
        initialized_ = false;
        measured_.fill(0.0);
    }

    bool update(const Feedback & feedback, double control_dt, WheelState & measured) override
    {
        measured = WheelState{};
        if (!std::isfinite(wheel_radius_) || wheel_radius_ <= 0.0 ||
            !std::isfinite(control_dt) || control_dt <= 0.0 ||
            !all_finite(feedback)) {
            return false;
        }

        WheelState next = measured_;
        const double alpha = control_dt / (drive_omega_lpf_tau + control_dt);
        next[body_vx] = 0.0;
        next[body_vy] = 0.0;
        next[body_wz] = feedback.gyro_wz;
        for (std::size_t i = 0; i < module_count; ++i) {
            double & omega = next[drive_omega + i];
            double & theta = next[steer_theta + i];
            if (initialized_) {
                omega += alpha * (feedback.omega[i] - omega);
                theta += std::remainder(feedback.steer_theta[i] - theta, 2.0 * kPi);
            } else {
                omega = feedback.omega[i];
                theta = feedback.steer_theta[i];
            }
            next[steer_omega + i] = feedback.omega[module_count + i];
            // 对称布置的模块在纵向与横向上角动量均值均为零。
            next[body_vx] += wheel_radius_ * omega * std::cos(theta) / module_count;
            next[body_vy] += wheel_radius_ * omega * std::sin(theta) / module_count;
        }
        if (!all_finite(next)) {
            return false;
        }
        measured_ = next;
        measured = measured_;
        initialized_ = true;
        return true;
    }

private:
    static bool all_finite(const Feedback & feedback)
    {
        return std::all_of(
                   feedback.omega.begin(), feedback.omega.end(),
                   [](double value) { return std::isfinite(value); }) &&
            std::all_of(
                   feedback.steer_theta.begin(), feedback.steer_theta.end(),
                   [](double value) { return std::isfinite(value); }) &&
            std::isfinite(feedback.gyro_wz);
    }

    static bool all_finite(const WheelState & state)
    {
        return std::all_of(
            state.begin(), state.end(), [](double value) { return std::isfinite(value); });
    }

    double wheel_radius_{0.0};
    bool initialized_{false};
    WheelState measured_{};
};

}  // namespace engibot_control::swerve_mpc

#endif  // ENGIBOT_CONTROL__WHEEL_OBSERVER_HPP_
