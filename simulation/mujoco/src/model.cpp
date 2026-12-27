#include "mujoco_system.hpp"
#include "model_parsing.hpp"
#include "world_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

#include <tinyxml2.h>

namespace engibot_mujoco
{
namespace
{

void add_arm_locks(mjSpec & spec, const std::string & angles)
{
    const auto pose = parse_numbers(angles.c_str(), 6, "arm_stow");
    for (std::size_t i = 0; i < pose.size(); ++i) {
        const auto name = "joint_" + std::to_string(i + 1);
        auto * lock = mjs_addEquality(&spec, nullptr);
        if (!lock || mjs_setName(lock->element, ("stow_" + name).c_str()) != 0) {
            throw std::runtime_error("无法创建机械臂启动约束：" + name);
        }
        lock->type = mjEQ_JOINT;
        lock->objtype = mjOBJ_JOINT;
        mjs_setString(lock->name1, name.c_str());
        lock->data[0] = pose[i];
        lock->solref[0] = 0.004;
        lock->active = true;
    }
}

MitLimits read_limits(
    const hardware_interface::ComponentInfo & joint, const tinyxml2::XMLElement & robot,
    const mjModel & model, int id)
{
    const auto positive = [&](const char * key) {
        const auto & text = joint.parameters.at(key);
        std::size_t length = 0;
        const double value = std::stod(text, &length);
        if (length != text.size() || !std::isfinite(value) || value <= 0.0) {
            throw std::runtime_error(joint.name + "：参数 " + key + " 无效");
        }
        return value;
    };
    const double p_limit = positive("p_limit");
    const double t_limit = positive("t_limit");
    MitLimits limits{-p_limit, p_limit, positive("v_limit"), t_limit,
        positive("max_kp"), positive("max_kd"), t_limit};

    // MuJoCo does not retain URDF velocity limits. qfrc_applied also bypasses
    // actuator limits, so explicitly intersect them with the motor ranges.
    const auto * element = robot.FirstChildElement("joint");
    while (element && !element->Attribute("name", joint.name.c_str())) {
        element = element->NextSiblingElement("joint");
    }
    if (!element) {
        throw std::runtime_error("缺少 URDF 关节 " + joint.name);
    }
    if (element->Attribute("type", "revolute")) {
        if (!model.jnt_limited[id]) {
            throw std::runtime_error("缺少位置限幅，关节 " + joint.name);
        }
        limits.lower = std::max(limits.lower, model.jnt_range[2 * id]);
        limits.upper = std::min(limits.upper, model.jnt_range[2 * id + 1]);
        if (!(limits.lower < limits.upper) || !element->FirstChildElement("limit")) {
            throw std::runtime_error("位置限幅无效，关节 " + joint.name);
        }
    }
    if (const auto * limit = element->FirstChildElement("limit")) {
        const double velocity = limit->DoubleAttribute("velocity");
        const double effort = limit->DoubleAttribute("effort");
        if (!(velocity > 0.0 && effort > 0.0 && std::isfinite(velocity) && std::isfinite(effort))) {
            throw std::runtime_error("速度或力矩限幅无效，关节 " + joint.name);
        }
        limits.v_limit = std::min(limits.v_limit, velocity);
        limits.effort_limit = std::min(limits.effort_limit, effort);
    }
    return limits;
}

template<std::size_t N>
bool matches(
    const std::vector<hardware_interface::InterfaceInfo> & interfaces,
    const std::array<const char *, N> & names)
{
    return interfaces.size() == N && std::all_of(names.begin(), names.end(), [&](const char * name) {
        return std::any_of(interfaces.begin(), interfaces.end(),
            [&](const auto & interface) { return interface.name == name; });
    });
}

}  // namespace

void MujocoSystem::load_model()
{
    tinyxml2::XMLDocument urdf;
    if (urdf.Parse(info_.original_xml.c_str()) != tinyxml2::XML_SUCCESS ||
        !urdf.FirstChildElement("robot")) {
        throw std::runtime_error("无效的 robot_description");
    }
    const auto & robot = *urdf.RootElement();
    const auto * control = robot.FirstChildElement("ros2_control");
    if (!control || control->NextSiblingElement("ros2_control") || info_.joints.empty()) {
        throw std::runtime_error("整个模型应只包含一个 ros2_control 系统");
    }

    const auto chassis = info_.hardware_parameters.find("chassis_link");
    const bool mobile = chassis != info_.hardware_parameters.end();
    WorldScene scene;
    if (mobile) {
        const auto world = info_.hardware_parameters.find("world");
        scene = load_world(world == info_.hardware_parameters.end()
            ? std::string(default_world) : world->second);
    }
    auto spec = parse_model(info_.original_xml, mobile ? chassis->second : "", scene.spawn);
    if (mobile) {
        add_world(*spec, scene);
        const auto stow = info_.hardware_parameters.find("arm_stow");
        if (stow != info_.hardware_parameters.end()) {
            add_arm_locks(*spec, stow->second);
        }
    }
    model_ = compile_model(*spec);
    if (model_->nmesh != 0) {
        throw std::runtime_error("物理导入器必须丢弃视觉网格");
    }
    // parse_model validates one passive slide per wheel before adding the free base.
    const auto passive = mobile && info_.hardware_parameters.count("suspension_spring")
        ? wheel_bodies.size() : 0;
    const auto count = static_cast<mjtSize>(info_.joints.size() + passive);
    if (model_->nq != count + (mobile ? 7 : 0) || model_->nv != count + (mobile ? 6 : 0)) {
        throw std::runtime_error("模型自由度数量与 ros2_control 不一致");
    }
    if (mobile) {
        const int id = mj_name2id(model_.get(), mjOBJ_JOINT, free_joint);
        if (id < 0 || model_->jnt_type[id] != mjJNT_FREE) {
            throw std::runtime_error("缺少底盘自由关节");
        }
        chassis_qpos_ = model_->jnt_qposadr[id];
        chassis_dof_ = model_->jnt_dofadr[id];
    }
    const double step_ns = model_->opt.timestep * 1e9;
    if (!(step_ns >= 1.0 && step_ns <= 1e8) || std::abs(step_ns - std::round(step_ns)) > 1e-6) {
        throw std::runtime_error("时间步长应为不超过 100 ms 的正整数纳秒");
    }
    step_ns_ = std::llround(step_ns);

    std::unordered_set<int> ids;
    joints_.reserve(info_.joints.size());
    for (const auto & joint : info_.joints) {
        const int id = mj_name2id(model_.get(), mjOBJ_JOINT, joint.name.c_str());
        if (id < 0 || model_->jnt_type[id] != mjJNT_HINGE || !ids.insert(id).second) {
            throw std::runtime_error("期望唯一的铰链关节：" + joint.name);
        }
        if (!matches(joint.command_interfaces,
                std::array{"position", "velocity", "effort", "kp", "kd", "enable"}) ||
            !matches(joint.state_interfaces,
                std::array{"position", "velocity", "effort", "feedback_age", "error_label"})) {
            throw std::runtime_error("MIT 接口集合不符合预期，关节 " + joint.name);
        }
        joints_.push_back({joint.name, model_->jnt_qposadr[id], model_->jnt_dofadr[id],
            read_limits(joint, robot, *model_, id)});
        auto & axis = joints_.back();
        axis.startup_lock = mj_name2id(model_.get(), mjOBJ_EQUALITY, ("stow_" + joint.name).c_str());
        if (axis.startup_lock >= 0) {
            const double angle = model_->eq_data[mjNEQDATA * axis.startup_lock];
            if (angle < axis.limits.lower || angle > axis.limits.upper) {
                throw std::runtime_error("收臂角度超出关节限位：" + joint.name);
            }
        }
    }

    const auto loads = info_.hardware_parameters.find("steer_load_nm");
    if (loads != info_.hardware_parameters.end()) {
        const auto values = parse_numbers(loads->second.c_str(), wheel_bodies.size(), "steer_load_nm");
        for (std::size_t i = 0; i < wheel_bodies.size(); ++i) {
            const std::string wheel = wheel_bodies[i];
            const auto name = wheel.substr(0, wheel.rfind("_wheel")) + "_steer2dummy_joint";
            const auto axis = std::find_if(joints_.begin(), joints_.end(),
                [&](const Joint & joint) { return joint.name == name; });
            if (axis == joints_.end()) {
                throw std::runtime_error("找不到转向负载关节：" + name);
            }
            axis->steer_load_nm = values[i];
        }
    }
}

}  // namespace engibot_mujoco
