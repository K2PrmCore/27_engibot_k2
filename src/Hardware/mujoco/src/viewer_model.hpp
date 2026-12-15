#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "robot_model.hpp"

namespace engibot_mujoco
{

inline constexpr int visual_group = 1;
inline constexpr int collision_group = 2;

std::vector<std::uint32_t> stl_part_sizes(std::uint32_t faces);

class ViewerMeshes
{
public:
    ViewerMeshes();
    ~ViewerMeshes();
    ViewerMeshes(const ViewerMeshes &) = delete;
    ViewerMeshes & operator=(const ViewerMeshes &) = delete;

    const std::vector<std::string> & files(const std::string & uri);
    const mjVFS * vfs() const { return &vfs_; }

private:
    mjVFS vfs_{};
    std::unordered_map<std::string, std::vector<std::string>> files_;
};

ModelPtr make_viewer_model(const std::string & xml, const std::string & chassis_link);

}  // namespace engibot_mujoco
