#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include <mujoco/mujoco.h>

#include "snapshot.hpp"

namespace engibot_mujoco
{

// Reserved frame container for future image consumers. RGB pixels use the
// MuJoCo/OpenGL bottom-up row order; time is the snapshot simulation time.
struct CameraImage
{
    double time = 0.0;
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgb;
};

// Shared snapshot state and OpenGL scene renderer for the free viewer and the
// main-camera window. It never advances physics: update() only applies the
// received snapshot and calls mj_fwdPosition() through apply_snapshot().
class SceneRenderer
{
public:
    using Clock = std::chrono::steady_clock;

    SceneRenderer(const mjModel & model, mjData & data);
    ~SceneRenderer();
    SceneRenderer(const SceneRenderer &) = delete;
    SceneRenderer & operator=(const SceneRenderer &) = delete;

    void update(const Snapshot & snapshot);
    void render(mjrRect viewport, mjvCamera & camera);

    // Reserved image-reading interface; no ROS image publisher is attached.
    void read_image(mjrRect viewport, CameraImage & image) const;

    bool has_state() const { return last_snapshot_ != Clock::time_point{}; }
    double timestamp() const { return timestamp_; }
    Clock::time_point last_snapshot() const { return last_snapshot_; }
    mjvOption & options() { return options_; }
    const mjvOption & options() const { return options_; }
    mjrContext & context() { return context_; }
    const mjModel & model() const { return model_; }
    mjData & data() { return data_; }

private:
    const mjModel & model_;
    mjData & data_;
    const Snapshot expected_;
    mjvOption options_{};
    mjvScene scene_{};
    mjrContext context_{};
    Clock::time_point last_snapshot_{};
    double timestamp_ = 0.0;
};

}  // namespace engibot_mujoco
