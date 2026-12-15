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
    : window_(window), model_(model), data_(data), expected_(make_snapshot(model))
    {
        const int joint = mj_name2id(&model_, mjOBJ_JOINT, free_joint);
        if (joint >= 0) {
            chassis_ = data_.qpos + model_.jnt_qposadr[joint];
        }
        reset_camera();
        mjv_defaultOption(&options_);
        options_.geomgroup[visual_group] = true;
        options_.geomgroup[collision_group] = false;
        options_.flags[mjVIS_CONTACTPOINT] = false;
        mjv_defaultScene(&scene_);
        mjv_makeScene(&model_, &scene_, 512);
        // Avoid extra full-mesh passes on software OpenGL and WSLg.
        scene_.flags[mjRND_SHADOW] = false;
        scene_.flags[mjRND_REFLECTION] = false;
        mjr_defaultContext(&context_);
        mjr_makeContext(&model_, &context_, mjFONTSCALE_150);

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

    ~Viewer()
    {
        mjr_freeContext(&context_);
        mjv_freeScene(&scene_);
    }

    void update(const Snapshot & snapshot)
    {
        // Track chassis translation while preserving the user's pan and orbit.
        const double x = chassis_ ? chassis_[0] : 0.0;
        const double y = chassis_ ? chassis_[1] : 0.0;
        if (!apply_snapshot(model_, data_, expected_, snapshot)) {
            throw std::runtime_error("Snapshot does not match the viewer model");
        }
        if (chassis_) {
            camera_.lookat[0] += chassis_[0] - x;
            camera_.lookat[1] += chassis_[1] - y;
        }
        last_snapshot_ = Clock::now();
    }

    void draw()
    {
        mjrRect viewport{};
        glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
        if (viewport.width == 0 || viewport.height == 0) {
            return;
        }
        if (last_snapshot_ == Clock::time_point{}) {
            mjr_rectangle(viewport, 0.10f, 0.14f, 0.18f, 1.0f);
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport,
                "Waiting for simulation state...", nullptr, &context_);
        } else {
            mjv_updateScene(&model_, &data_, &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
            mjr_render(viewport, &scene_, &context_);
            char status[160];
            std::snprintf(status, sizeof(status), "%s   t %.3f s   contacts %d %s%s",
                options_.geomgroup[visual_group] ? "R2" : "Collision", data_.time, data_.ncon,
                options_.flags[mjVIS_CONTACTPOINT] ? "ON" : "OFF",
                Clock::now() - last_snapshot_ > 500ms ? "   |   NO NEW STATE" : "");
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status, nullptr, &context_);
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                "V  Visual / collision    C  Contacts    R  Reset camera    Esc  Close",
                nullptr, &context_);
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
        mjv_defaultFreeCamera(&model_, &camera_);
        camera_.azimuth = 135;
        camera_.elevation = -24;
        // Frame the whole zero pose including the raised R2 gripper.
        camera_.distance = chassis_ ? 2.05 : 1.72;
        camera_.lookat[0] = chassis_ ? chassis_[0] : 0.08;
        camera_.lookat[1] = chassis_ ? chassis_[1] : 0.0;
        camera_.lookat[2] = chassis_ ? 0.55 : 0.57;
    }

    void key_press(int key)
    {
        if (key == GLFW_KEY_ESCAPE) {
            glfwSetWindowShouldClose(window_, GLFW_TRUE);
        } else if (key == GLFW_KEY_R) {
            reset_camera();
        } else if (key == GLFW_KEY_V) {
            options_.geomgroup[visual_group] = !options_.geomgroup[visual_group];
            options_.geomgroup[collision_group] = !options_.geomgroup[visual_group];
        } else if (key == GLFW_KEY_C) {
            options_.flags[mjVIS_CONTACTPOINT] = !options_.flags[mjVIS_CONTACTPOINT];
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
    const Snapshot expected_;
    const mjtNum * chassis_ = nullptr;
    Clock::time_point last_snapshot_{};
    mjvCamera camera_{};
    mjvOption options_{};
    mjvScene scene_{};
    mjrContext context_{};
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
    RCLCPP_INFO(node->get_logger(), "Loading R2 visuals in a separate viewer process");
    auto model = make_viewer_model(xml, chassis == params.end() ? "" : chassis->second);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) {
        throw std::runtime_error("Cannot allocate viewer data");
    }
    if (!rclcpp::ok()) {
        return;
    }

    glfwWindowHint(GLFW_SAMPLES, 2);
    std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window(
        glfwCreateWindow(1200, 800, "Engibot K2 | MuJoCo 4.1.0", nullptr, nullptr),
        glfwDestroyWindow);
    if (!window) {
        throw std::runtime_error("Cannot open OpenGL window. Check WSLg and glxinfo -B");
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
        std::fprintf(stderr, "GLFW: %s\n", message);
    });
    int result = 0;
    try {
        if (!glfwInit()) {
            throw std::runtime_error("Cannot initialize GLFW. Check DISPLAY and WSLg");
        }
        engibot_mujoco::run_viewer();
    } catch (const std::exception & error) {
        if (rclcpp::ok()) {
            std::fprintf(stderr, "Viewer disabled: %s. Simulation continues headless.\n", error.what());
            result = 1;
        }
    }
    glfwTerminate();
    rclcpp::shutdown();
    return result;
}
