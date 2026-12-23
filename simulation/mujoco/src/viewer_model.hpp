#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "robot_model.hpp"

namespace engibot_mujoco
{

inline constexpr int visual_group = 1;
inline constexpr int collision_group = 2;

std::vector<std::uint32_t> stl_part_sizes(std::uint32_t faces);

struct VisualMaterial
{
    std::string name;
    std::array<float, 4> rgba{0.5f, 0.5f, 0.5f, 1.0f};
};

struct VisualMesh
{
    std::string name;
    std::filesystem::path file;
    std::string material;
    std::array<float, 4> rgba{0.5f, 0.5f, 0.5f, 1.0f};
    std::array<double, 3> pos{0.0, 0.0, 0.0};
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
    std::uint32_t faces = 0;
};

// Optional scenes/<world>/visual.xml manifest. Missing visual.xml yields an
// empty scene; malformed entries throw with the declared path.
struct VisualScene
{
    std::string name;
    std::vector<VisualMaterial> materials;
    std::vector<VisualMesh> meshes;

    bool empty() const { return meshes.empty(); }
};

VisualScene load_visual_scene(const std::filesystem::path & scene_dir);

class ViewerMeshes
{
public:
    ViewerMeshes();
    ~ViewerMeshes();
    ViewerMeshes(const ViewerMeshes &) = delete;
    ViewerMeshes & operator=(const ViewerMeshes &) = delete;

    const std::vector<std::string> & files(const std::string & uri);
    std::string add_stl(const VisualMesh & mesh);
    const mjVFS * vfs() const { return &vfs_; }

private:
    mjVFS vfs_{};
    std::unordered_map<std::string, std::vector<std::string>> files_;
    std::unordered_set<std::string> vfs_names_;
};

// First-person camera: static world terrain/visual meshes on, collision proxies off.
// mjVIS_STATIC is required for world-body geoms; mjVIS_LIGHT only toggles
// decorative light markers while mjv_updateScene always builds lights.
void configure_camera_options(mjvOption & options);

// Initial free-camera framing shared by the viewer and its tests.
void reset_viewer_camera(
    const mjModel & model, const mjtNum * chassis_qpos, mjvCamera & camera);

ModelPtr make_viewer_model(const std::string & xml, const std::string & chassis_link);

}  // namespace engibot_mujoco
