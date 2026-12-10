#ifndef ENGIBOT_ROBOT_CONTROL_REFERENCE_SWERVE_HPP_
#define ENGIBOT_ROBOT_CONTROL_REFERENCE_SWERVE_HPP_

#include <array>
#include <cstdint>

#include <Eigen/Core>

namespace engibot_robot_control_reference
{
inline constexpr std::size_t kModules = 4;
inline constexpr double kPi = 3.14159265358979323846;

enum class DriveMode : std::uint8_t { Manual = 0, Follow = 1, Spin = 2 };

struct BodyTwist
{
  double vx{}, vy{}, wz{};  // m/s, m/s, rad/s in the chassis frame
};

struct Module
{
  double x{}, y{};  // m, from the chassis origin
};

struct ModuleState
{
  double steer_angle{}, wheel_rate{};  // rad, rad/s on the wheel side
};

struct WheelOdometry
{
  double x{}, y{}, yaw{};  // m, m, rad in odom
  BodyTwist body{};
};

struct DrivePolicy
{
  double linear_limit{}, yaw_limit{}, yaw_acceleration{};
  double spin_yaw_rate{}, spin_exit_angle{}, spin_exit_timeout{};
  double follow_kp{}, follow_rate_damping{}, follow_feedforward{}, follow_deadband{};
  double manual_heading_kp{}, manual_rate_damping{};
};

double wrap(double angle);
double move_toward(double current, double target, double max_delta);
void integrate_odometry(WheelOdometry & odometry, const BodyTwist & body, double dt);

class SwerveKinematics
{
public:
  bool configure(const std::array<Module, kModules> & modules, double radius);
  BodyTwist feedback(const std::array<ModuleState, kModules> & measured) const;
  std::array<ModuleState, kModules> targets(const BodyTwist & body,
    const std::array<ModuleState, kModules> & measured,
    const std::array<double, kModules> & wheel_rate_limits) const;

private:
  double radius_{};
  Eigen::Matrix<double, 8, 3> geometry_;
  Eigen::Matrix<double, 3, 8> inverse_;
};

class ChassisReference
{
public:
  bool step(const DrivePolicy & policy, DriveMode mode, bool drive_selected,
    double vx_gimbal, double vy_gimbal, double gimbal_rate_command,
    double yaw_relative, double yaw_rate_relative, const WheelOdometry & odometry,
    double dt, BodyTwist & body);
  void reset();

private:
  DriveMode last_mode_{DriveMode::Manual};
  bool initialized_{}, heading_latched_{}, exiting_spin_{};
  double yaw_reference_{}, yaw_rate_reference_{}, spin_exit_elapsed_{};
};
}  // namespace engibot_robot_control_reference

#endif
