#ifndef SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_MHE_HPP_
#define SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_MHE_HPP_

#include <array>
#include <cstdint>
#include <cstddef>
#include <memory>
#include <string>

#include "swerve_vehicle_mhe/model.hpp"
#include "swerve_vehicle_mhe/swerve_vehicle_estimate.hpp"

namespace swerve_mhe {

// 整车异步移动时域观测器。样本由 submit() 复制到唯一的待处理槽位，
// solve() 在私有工作线程中执行；submit() 与 try_get() 使用 try-lock，
// 从不等待求解器；acados 封装以及到达/窗口轨迹均由工作线程独占。
class SwerveVehicleMhe final {
public:
    static constexpr int kStateSize = 15;  // 车体 v(3)、轮角速度(4)、转向角(4)、转向角速度(4)
    static constexpr int kParameterSize =
        35;  // 质量、偏航惯量、半径 + 4 组驱动/转向(J,b,tauc,offset)

    struct Feedback {
        std::array<double, 4> drive_omega{}, steer_angle{}, steer_omega{};
        double gyro_wz{};
    };

    struct MotorPrior {
        std::array<double, 4> drive_eff_inertia = model::drive_eff_inertia;
        std::array<double, 4> steer_eff_inertia = model::steer_eff_inertia;
        std::array<double, 4> drive_b = model::drive_b;
        std::array<double, 4> drive_tau_c = model::drive_tau_c;
        std::array<double, 4> drive_tau_0 = model::drive_tau_0;
        std::array<double, 4> steer_b = model::steer_b;
        std::array<double, 4> steer_tau_c = model::steer_tau_c;
        std::array<double, 4> steer_tau_0 = model::steer_tau_0;
    };

    struct Config {
        std::size_t horizon{8};  // 保留区间数；OCP 为 8 个区间、9 个节点（2026-12-26 缩窗，原 20）
        double max_gap_s{0.1};
        double wheel_deadband{model::wheel_deadband};
        double steer_deadband{model::steer_deadband};
        double tire_longitudinal_stiffness{500.0};
        double tire_lateral_stiffness{1000.0};
        // 独立物理先验；不可观测方向保留这些先验值。
        double mass{model::mass};
        double yaw_inertia{model::yaw_inertia};
        double wheel_radius{model::wheel_radius};
        MotorPrior motor_prior{};
        double min_mass{1.0};
        double max_mass{500.0};
        double min_yaw_inertia{0.05};
        double max_yaw_inertia{100.0};
        double min_wheel_radius{0.02};
        double max_wheel_radius{0.30};
    };

    struct Sample {
        Feedback feedback;
        std::array<double, 4> drive_torque{};
        std::array<double, 4> steer_torque{};
        // 力矩为本节点结束区间的实测关节力矩；false 表示不可用，
        // 不得用臆造输入做参数自适应。
        bool torque_valid{false};
        // 快速输入侧累计的实测力矩积分；作差可得到丢帧后的区间平均力矩。
        std::array<double, 4> drive_torque_integral{}, steer_torque_integral{};
        std::uint64_t torque_integral_epoch{0};
        bool torque_integral_valid{false};
        std::array<double, 3> body_velocity_measurement{};
        bool body_velocity_valid{false};
        // 车体坐标系内已去除重力的线加速度，单位：m/s²。
        std::array<double, 2> body_acceleration{};
        bool acceleration_valid{false};
        std::uint64_t generation{0};
        double dt{model::dt};
        std::int64_t stamp_ns{0};
    };

    struct InputAccumulator {
        void append(Sample& sample, double max_gap_s = 0.1);
        std::array<double, 4> drive_integral{}, steer_integral{}, previous_drive{},
            previous_steer{};
        std::int64_t previous_stamp{0};
        std::uint64_t previous_generation{0}, epoch{0};
        bool previous_valid{false};
    };

    using Estimate = SwerveVehicleEstimate;

    SwerveVehicleMhe();
    explicit SwerveVehicleMhe(const Config& config);
    ~SwerveVehicleMhe();
    SwerveVehicleMhe(const SwerveVehicleMhe&) = delete;
    SwerveVehicleMhe& operator=(const SwerveVehicleMhe&) = delete;

    void stop();
    // 实时撤销：不等待待处理求解，也不加锁。
    void invalidate() noexcept;
    // 重置（可带初始先验）与 stop() 均为非实时操作。
    void reset();
    void reset(const Estimate& initial);
    bool submit(const Sample& sample);
    // 求解失败的结果只复制用于诊断，绝不返回 true。
    bool try_get(Estimate& estimate) const;
    bool has_valid_solution() const noexcept;
    Estimate latest() const;
    std::size_t pending_samples() const;
    const std::string& initialization_error() const { return error_; }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::string error_;
};

}  // namespace swerve_mhe

#endif  // SWERVE_VEHICLE_MHE__SWERVE_VEHICLE_MHE_HPP_
