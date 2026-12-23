#include "render.hpp"
#include "snapshot.hpp"
#include "viewer_model.hpp"

#include <chrono>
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

class Viewer
{
public:
    Viewer(GLFWwindow * window, const mjModel & model, mjData & data)
    : window_(window), model_(model), data_(data), renderer_(model, data)
    {
        const int joint = mj_name2id(&model_, mjOBJ_JOINT, free_joint);
        if (joint >= 0) {
            chassis_ = data_.qpos + model_.jnt_qposadr[joint];
        }
        reset_camera();
        auto & options = renderer_.options();
        options.geomgroup[visual_group] = true;
        options.geomgroup[collision_group] = false;
        options.flags[mjVIS_CONTACTPOINT] = false;

        glfwSetWindowUserPointer(window_, this);
        glfwSetKeyCallback(window_, [](GLFWwindow * window, int key, int, int action, int) {
            if (action == GLFW_PRESS) {
                viewer(window).key_press(key);
            }
        });
        glfwSetMouseButtonCallback(window_, [](GLFWwindow * window, int, int, int) {
            auto & self = viewer(window);
            glfwGetCursorPos(window, &self.last_x_, &self.last_y_);
        });
        glfwSetCursorPosCallback(window_, [](GLFWwindow * window, double x, double y) {
            viewer(window).drag(x, y);
        });
        glfwSetScrollCallback(window_, [](GLFWwindow * window, double, double dy) {
            auto & self = viewer(window);
            mjv_moveCamera(&self.model_, mjMOUSE_ZOOM, 0, -0.05 * dy, &self.camera_);
        });
    }

    void update(const Snapshot & snapshot)
    {
        // Track chassis translation while preserving the user's pan and orbit.
        const double x = chassis_ ? chassis_[0] : 0.0;
        const double y = chassis_ ? chassis_[1] : 0.0;
        renderer_.update(snapshot);
        if (chassis_) {
            camera_.lookat[0] += chassis_[0] - x;
            camera_.lookat[1] += chassis_[1] - y;
        }
    }

    void draw()
    {
        mjrRect viewport{};
        glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
        if (viewport.width == 0 || viewport.height == 0) {
            return;
        }
        if (!renderer_.has_state()) {
            mjr_rectangle(viewport, 0.10f, 0.14f, 0.18f, 1.0f);
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                "Waiting for simulation state...", nullptr, &renderer_.context());
        } else {
            renderer_.render(viewport, camera_);
            const auto & options = renderer_.options();
            char status[160];
            std::snprintf(status, sizeof(status), "%s   t %.3f s   contacts %d %s%s",
                options.geomgroup[visual_group] ? "R2" : "Collision", data_.time, data_.ncon,
                options.flags[mjVIS_CONTACTPOINT] ? "ON" : "OFF",
                Clock::now() - renderer_.last_snapshot() > 500ms ? "   |   NO NEW STATE" : "");
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status, nullptr,
                &renderer_.context());
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                "V  Visual / collision    C  Contacts    R  Reset camera    Esc  Close",
                nullptr, &renderer_.context());
        }
        glfwSwapBuffers(window_);
    }

private:
    static Viewer & viewer(GLFWwindow * window)
    {
        return *static_cast<Viewer *>(glfwGetWindowUserPointer(window));
    }

    void reset_camera()
    {
        reset_viewer_camera(model_, chassis_, camera_);
    }

    void key_press(int key)
    {
        if (key == GLFW_KEY_ESCAPE) {
            glfwSetWindowShouldClose(window_, GLFW_TRUE);
        } else if (key == GLFW_KEY_R) {
            reset_camera();
        } else if (key == GLFW_KEY_V) {
            auto & options = renderer_.options();
            options.geomgroup[visual_group] = !options.geomgroup[visual_group];
            options.geomgroup[collision_group] = !options.geomgroup[visual_group];
        } else if (key == GLFW_KEY_C) {
            auto & options = renderer_.options();
            options.flags[mjVIS_CONTACTPOINT] = !options.flags[mjVIS_CONTACTPOINT];
        }
    }

    void drag(double x, double y)
    {
        int width, height;
        glfwGetWindowSize(window_, &width, &height);
        if (height <= 0) {
            return;
        }
        const auto dx = (x - last_x_) / height;
        const auto dy = (y - last_y_) / height;
        last_x_ = x;
        last_y_ = y;
        const bool shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) ||
            glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT);
        if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT)) {
            mjv_moveCamera(&model_, shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V, dx, dy, &camera_);
        } else if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT)) {
            mjv_moveCamera(&model_, shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V, dx, dy, &camera_);
        } else if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE)) {
            mjv_moveCamera(&model_, mjMOUSE_ZOOM, dx, dy, &camera_);
        }
    }

    GLFWwindow * window_;
    const mjModel & model_;
    mjData & data_;
    SceneRenderer renderer_;
    const mjtNum * chassis_ = nullptr;
    mjvCamera camera_{};
    double last_x_ = 0.0;
    double last_y_ = 0.0;
};

void run_viewer()
{
    auto node = std::make_shared<rclcpp::Node>("engibot_mujoco_viewer");
    const auto xml = node->declare_parameter<std::string>("robot_description", "");
    const auto systems = hardware_interface::parse_control_resources_from_urdf(xml);
    const auto & params = systems.at(0).hardware_parameters;
    const auto chassis = params.find("chassis_link");
    RCLCPP_INFO(node->get_logger(), "正在独立的视图进程中加载 R2 视觉模型和世界场景");
    auto model = make_viewer_model(xml, chassis == params.end() ? "" : chassis->second);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) {
        throw std::runtime_error("无法分配视图数据");
    }
    if (!rclcpp::ok()) {
        return;
    }

    glfwWindowHint(GLFW_SAMPLES, 2);
    std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window(
        glfwCreateWindow(1200, 800, "Engibot K2 | MuJoCo 4.1.0", nullptr, nullptr),
        glfwDestroyWindow);
    if (!window) {
        throw std::runtime_error("无法打开 OpenGL 窗口。请检查 WSLg 和 glxinfo -B");
    }
    glfwMakeContextCurrent(window.get());
    glfwSwapInterval(1);
    Viewer viewer(window.get(), *model, *data);
    auto subscription = node->create_subscription<Snapshot>(
        params.at("viewer_topic"), rclcpp::SensorDataQoS().keep_last(1),
        [&](Snapshot::ConstSharedPtr snapshot) { viewer.update(*snapshot); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !glfwWindowShouldClose(window.get())) {
        const auto start = Clock::now();
        glfwPollEvents();
        executor.spin_some();
        viewer.draw();
        std::this_thread::sleep_until(start + 33ms);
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
        engibot_mujoco::run_viewer();
    } catch (const std::exception & error) {
        if (rclcpp::ok()) {
            std::fprintf(stderr, "视图窗口已禁用：%s。仿真继续以无界面模式运行。\n", error.what());
            result = 1;
        }
    }
    glfwTerminate();
    rclcpp::shutdown();
    return result;
}
