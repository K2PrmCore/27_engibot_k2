#include "render.hpp"
#include "robot_model.hpp"
#include "viewer_model.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <thread>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <hardware_interface/component_parser.hpp>
#include <rclcpp/rclcpp.hpp>

namespace engibot_mujoco
{
namespace
{

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class CameraView
{
public:
    CameraView(GLFWwindow * window, const mjModel & model, mjData & data, int camera_id)
    : window_(window), renderer_(model, data)
    {
        mjv_defaultCamera(&camera_);
        camera_.type = mjCAMERA_FIXED;
        camera_.fixedcamid = camera_id;
        configure_camera_options(renderer_.options());

        glfwSetWindowUserPointer(window_, this);
        glfwSetKeyCallback(window_, [](GLFWwindow * window, int key, int, int action, int) {
            if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            }
        });
    }

    void update(const Snapshot & snapshot)
    {
        renderer_.update(snapshot);
    }

    void draw()
    {
        mjrRect viewport{};
        glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
        if (viewport.width == 0 || viewport.height == 0) {
            return;
        }
        if (renderer_.has_state()) {
            renderer_.render(viewport, camera_);
        } else {
            mjr_rectangle(viewport, 0.10f, 0.14f, 0.18f, 1.0f);
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                "Waiting for simulation state...", nullptr, &renderer_.context());
        }
        glfwSwapBuffers(window_);
    }

private:
    GLFWwindow * window_;
    SceneRenderer renderer_;
    mjvCamera camera_{};
};

void run_camera()
{
    auto node = std::make_shared<rclcpp::Node>("engibot_mujoco_camera");
    const auto xml = node->declare_parameter<std::string>("robot_description", "");
    if (xml.empty()) {
        throw std::runtime_error("缺少 robot_description 参数");
    }
    const auto systems = hardware_interface::parse_control_resources_from_urdf(xml);
    if (systems.empty()) {
        throw std::runtime_error("缺少 ros2_control 硬件参数");
    }
    const auto & params = systems.at(0).hardware_parameters;
    const auto chassis = params.find("chassis_link");
    const auto topic = params.find("viewer_topic");
    if (topic == params.end()) {
        throw std::runtime_error(
            "缺少快照话题 viewer_topic。请通过 simulation.launch.py 启动");
    }
    const auto config = read_camera_config(xml);
    RCLCPP_INFO(node->get_logger(), "正在加载主相机 '%s'（%dx%d，fovy %.1f，%.1f Hz）",
        config.name.c_str(), config.width, config.height, config.fovy, config.rate_hz);
    auto model = make_viewer_model(xml, chassis == params.end() ? "" : chassis->second);
    const int camera_id = mj_name2id(model.get(), mjOBJ_CAMERA, config.name.c_str());
    if (camera_id < 0) {
        throw std::runtime_error("缺少 MuJoCo 相机 '" + config.name + "'");
    }
    if (model->cam_mode[camera_id] != mjCAMLIGHT_FIXED ||
        model->cam_bodyid[camera_id] < 0 ||
        model->cam_resolution[2 * camera_id] != config.width ||
        model->cam_resolution[2 * camera_id + 1] != config.height ||
        std::abs(model->cam_fovy[camera_id] - config.fovy) > 1e-9) {
        throw std::runtime_error("主相机配置与 MuJoCo 模型不一致");
    }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) {
        throw std::runtime_error("无法分配相机数据");
    }
    if (!rclcpp::ok()) {
        return;
    }

    glfwWindowHint(GLFW_SAMPLES, 2);
    std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window(
        glfwCreateWindow(config.width, config.height, "Engibot K2 | Main Camera", nullptr, nullptr),
        glfwDestroyWindow);
    if (!window) {
        throw std::runtime_error("无法打开 OpenGL 相机窗口。请检查 WSLg 和 glxinfo -B");
    }
    glfwMakeContextCurrent(window.get());
    glfwSwapInterval(0);
    // Keep the 1280x720 aspect ratio when the user resizes the window.
    glfwSetWindowAspectRatio(window.get(), config.width, config.height);
    CameraView view(window.get(), *model, *data, camera_id);
    auto subscription = node->create_subscription<Snapshot>(
        topic->second, rclcpp::SensorDataQoS().keep_last(1),
        [&](Snapshot::ConstSharedPtr snapshot) { view.update(*snapshot); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / config.rate_hz));
    while (rclcpp::ok() && !glfwWindowShouldClose(window.get())) {
        const auto start = Clock::now();
        glfwPollEvents();
        executor.spin_some();
        view.draw();
        std::this_thread::sleep_until(start + period);
    }
}

}  // namespace
}  // namespace engibot_mujoco

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    glfwSetErrorCallback([](int, const char * message) {
        std::fprintf(stderr, "GLFW：%s\n", message);
    });
    int result = 0;
    try {
        if (!glfwInit()) {
            throw std::runtime_error("无法初始化 GLFW。请检查 DISPLAY 和 WSLg");
        }
        engibot_mujoco::run_camera();
    } catch (const std::exception & error) {
        if (rclcpp::ok()) {
            std::fprintf(stderr, "相机已禁用：%s。仿真继续以无界面模式运行。\n", error.what());
            result = 1;
        }
    }
    glfwTerminate();
    rclcpp::shutdown();
    return result;
}
