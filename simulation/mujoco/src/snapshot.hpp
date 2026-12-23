#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include <mujoco/mujoco.h>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace engibot_mujoco
{

using Snapshot = std_msgs::msg::Float64MultiArray;
inline constexpr int snapshot_fields = mjSTATE_TIME | mjSTATE_QPOS | mjSTATE_QVEL;

// Allocate once, outside write(). Joint names and addresses protect against a
// different model with the same number of coordinates, including a free base.
inline Snapshot make_snapshot(const mjModel & model)
{
    Snapshot snapshot;
    auto & dimension = snapshot.layout.dim.emplace_back();
    dimension.label = "time,qpos,qvel";
    for (int joint = 0; joint < model.njnt; ++joint) {
        dimension.label += "|";
        dimension.label += mj_id2name(&model, mjOBJ_JOINT, joint);
        dimension.label += ":" + std::to_string(model.jnt_type[joint]) +
            ":" + std::to_string(model.jnt_qposadr[joint]) +
            ":" + std::to_string(model.jnt_dofadr[joint]);
    }
    dimension.size = mj_stateSize(&model, snapshot_fields);
    dimension.stride = dimension.size;
    snapshot.data.resize(dimension.size);
    return snapshot;
}

inline void capture_snapshot(const mjModel & model, const mjData & data, Snapshot & snapshot)
{
    mj_getState(&model, &data, snapshot.data.data(), snapshot_fields);
}

inline bool apply_snapshot(
    const mjModel & model, mjData & data, const Snapshot & expected, const Snapshot & snapshot)
{
    if (snapshot.layout != expected.layout || snapshot.data.size() != expected.data.size() ||
        !std::all_of(snapshot.data.begin(), snapshot.data.end(),
            [](double value) { return std::isfinite(value); })) {
        return false;
    }
    mj_setState(&model, &data, snapshot.data.data(), snapshot_fields);
    // mj_step has advanced qpos but its contact array can still describe the
    // preceding position. Recreate both transforms and contacts for this qpos.
    mj_fwdPosition(&model, &data);
    return true;
}

}  // namespace engibot_mujoco
