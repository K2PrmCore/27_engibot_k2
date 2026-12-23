#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <vector>

#include "robot_model.hpp"

namespace engibot_mujoco
{

inline constexpr char default_world[] = "flat";

struct WorldMaterial
{
    std::string name;
    float rgba[4] = {0.5f, 0.5f, 0.5f, 1.0f};
    double friction = 1.0;
    int condim = 3;
};

struct WorldGeom
{
    std::string name;
    std::string type;
    std::string material;
    std::array<double, 3> pos{0.0, 0.0, 0.0};
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> size{0.0, 0.0, 0.0};
};

struct WorldScene
{
    std::string name;
    SpawnPose spawn;
    std::vector<WorldMaterial> materials;
    std::vector<WorldGeom> geoms;
};

// Validate a world name and return installed share/engibot_worlds/scenes/<world>.
std::filesystem::path world_directory(const std::string & world);

// Load and validate installed scenes/<world>/scene.xml from engibot_worlds.
// Unknown worlds and malformed scenes throw std::runtime_error with the path.
WorldScene load_world(const std::string & world);

// Add static geoms, materials and explicit wheel-ground contact pairs to a
// robot spec. Robot free-base ownership and spawn placement stay in parse_model.
void add_world(mjSpec & spec, const WorldScene & scene);

}  // namespace engibot_mujoco
