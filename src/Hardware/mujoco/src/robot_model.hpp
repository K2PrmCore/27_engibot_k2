#pragma once

#include <memory>
#include <string>

#include <mujoco/mujoco.h>

namespace engibot_mujoco
{

inline constexpr char free_joint[] = "chassis_free_joint";
using SpecPtr = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

SpecPtr parse_model(const std::string & xml, const std::string & chassis_link);
ModelPtr compile_model(mjSpec & spec);

}  // namespace engibot_mujoco
