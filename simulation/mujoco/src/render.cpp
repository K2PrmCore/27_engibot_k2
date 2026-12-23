#include "render.hpp"

#include <stdexcept>

namespace engibot_mujoco
{

SceneRenderer::SceneRenderer(const mjModel & model, mjData & data)
: model_(model), data_(data), expected_(make_snapshot(model))
{
    mjv_defaultOption(&options_);
    mjv_defaultScene(&scene_);
    mjv_makeScene(&model_, &scene_, 512);
    // Avoid extra full-mesh passes on software OpenGL and WSLg.
    scene_.flags[mjRND_SHADOW] = false;
    scene_.flags[mjRND_REFLECTION] = false;
    mjr_defaultContext(&context_);
    mjr_makeContext(&model_, &context_, mjFONTSCALE_150);
}

SceneRenderer::~SceneRenderer()
{
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
}

void SceneRenderer::update(const Snapshot & snapshot)
{
    if (!apply_snapshot(model_, data_, expected_, snapshot)) {
        throw std::runtime_error("快照与视图模型不匹配");
    }
    timestamp_ = data_.time;
    last_snapshot_ = Clock::now();
}

void SceneRenderer::render(mjrRect viewport, mjvCamera & camera)
{
    mjv_updateScene(&model_, &data_, &options_, nullptr, &camera, mjCAT_ALL, &scene_);
    mjr_render(viewport, &scene_, &context_);
}

void SceneRenderer::read_image(mjrRect viewport, CameraImage & image) const
{
    image.time = timestamp_;
    image.width = viewport.width;
    image.height = viewport.height;
    image.rgb.resize(static_cast<std::size_t>(viewport.width) *
        static_cast<std::size_t>(viewport.height) * 3);
    mjr_readPixels(image.rgb.data(), nullptr, viewport, &context_);
}

}  // namespace engibot_mujoco
