#pragma once

#include <array>
#include <memory>
#include <string>

#include <mujoco/mujoco.h>

namespace engibot_mujoco
{

inline constexpr char free_joint[] = "chassis_free_joint";
inline constexpr std::array<const char *, 4> wheel_bodies{
    "front_left_wheel", "rear_left_wheel", "rear_right_wheel", "front_right_wheel"};

inline std::string wheel_collision_geom(const std::string & wheel_body)
{
    return wheel_body + "_collision";
}

struct SpawnPose
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
};

// Temporary illustrative mount and render values, also emitted by
// engibot_mujoco/urdf/config/mujoco_camera.yaml.
struct CameraConfig
{
    std::string name = "main";
    double position[3] = {0.35, 0.0, 0.16};
    double quat[4] = {0.5, 0.5, -0.5, -0.5};
    double fovy = 60.0;
    int width = 1280;
    int height = 720;
    double rate_hz = 30.0;
};

using SpecPtr = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

std::string read_hardware_parameter(
    const std::string & xml, const std::string & name, const std::string & fallback);
CameraConfig read_camera_config(const std::string & xml);
SpecPtr parse_model(
    const std::string & xml, const std::string & chassis_link,
    const SpawnPose & spawn = SpawnPose{});
ModelPtr compile_model(mjSpec & spec);

}  // namespace engibot_mujoco
