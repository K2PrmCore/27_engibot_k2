#include "mujoco_system.hpp"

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

constexpr char free_joint[] = "chassis_free_joint";

void add_mobile_base(mjSpec * spec, const std::string & chassis_link)
{
    auto * chassis = mjs_findBody(spec, chassis_link.c_str());
    if (!chassis || !(chassis->mass > 0.0)) {
        throw std::runtime_error("Missing chassis inertia for " + chassis_link);
    }

    // The four v3 wheel centres lie in the chassis xy plane. Start tangent to z = 0.
    double radius = 0.0;
    for (const char * name : {"front_left_wheel", "rear_left_wheel",
            "rear_right_wheel", "front_right_wheel"}) {
        auto * wheel = mjs_findBody(spec, name);
        auto * element = wheel ? mjs_firstChild(wheel, mjOBJ_GEOM, 0) : nullptr;
        auto * cylinder = element ? mjs_asGeom(element) : nullptr;
        if (!cylinder || cylinder->type != mjGEOM_CYLINDER || !(cylinder->size[0] > 0.0) ||
            (radius > 0.0 && radius != cylinder->size[0])) {
            throw std::runtime_error(std::string("Invalid wheel collision cylinder: ") + name);
        }
        radius = cylinder->size[0];
    }
    chassis->pos[2] = radius;
    auto * base = mjs_addFreeJoint(chassis);
    if (!base || mjs_setName(base->element, free_joint) != 0) {
        throw std::runtime_error("Cannot create chassis free joint");
    }

    auto * ground = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
    ground->type = mjGEOM_PLANE;
    ground->size[0] = 0.0;
    ground->size[1] = 0.0;
    ground->size[2] = radius;  // Plane grid spacing for rendering only.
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
            throw std::runtime_error(joint.name + ": invalid " + key);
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
        throw std::runtime_error("Missing URDF joint " + joint.name);
    }
    if (element->Attribute("type", "revolute")) {
        if (!model.jnt_limited[id]) {
            throw std::runtime_error("Missing position limits for " + joint.name);
        }
        limits.lower = std::max(limits.lower, model.jnt_range[2 * id]);
        limits.upper = std::min(limits.upper, model.jnt_range[2 * id + 1]);
        if (!(limits.lower < limits.upper) || !element->FirstChildElement("limit")) {
            throw std::runtime_error("Invalid position limits for " + joint.name);
        }
    }
    if (const auto * limit = element->FirstChildElement("limit")) {
        const double velocity = limit->DoubleAttribute("velocity");
        const double effort = limit->DoubleAttribute("effort");
        if (!(velocity > 0.0 && effort > 0.0 && std::isfinite(velocity) && std::isfinite(effort))) {
            throw std::runtime_error("Invalid velocity or effort limit for " + joint.name);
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
    static_assert(mjVERSION_HEADER == 4001000, "Expected MuJoCo 4.1.0 headers");
    if (mj_version() != mjVERSION_HEADER) {
        throw std::runtime_error(std::string("Expected MuJoCo 4.1.0, loaded ") + mj_versionString());
    }
    tinyxml2::XMLDocument urdf;
    if (urdf.Parse(info_.original_xml.c_str()) != tinyxml2::XML_SUCCESS ||
        !urdf.FirstChildElement("robot")) {
        throw std::runtime_error("Invalid robot_description");
    }
    const auto & robot = *urdf.RootElement();
    const auto * control = robot.FirstChildElement("ros2_control");
    if (!control || control->NextSiblingElement("ros2_control") || info_.joints.empty()) {
        throw std::runtime_error("Expected one ros2_control system for the entire model");
    }

    char error[1024]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(info_.original_xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) {
        throw std::runtime_error(error);
    }
    const auto chassis = info_.hardware_parameters.find("chassis_link");
    const bool mobile = chassis != info_.hardware_parameters.end();
    if (mobile) {
        add_mobile_base(spec.get(), chassis->second);
    }
    model_.reset(mj_compile(spec.get(), nullptr));
    if (!model_) {
        throw std::runtime_error(mjs_getError(spec.get()));
    }
    const auto count = static_cast<mjtSize>(info_.joints.size());
    if (model_->nq != count + (mobile ? 7 : 0) || model_->nv != count + (mobile ? 6 : 0)) {
        throw std::runtime_error("Model degrees of freedom disagree with ros2_control");
    }
    if (mobile) {
        const int id = mj_name2id(model_.get(), mjOBJ_JOINT, free_joint);
        if (id < 0 || model_->jnt_type[id] != mjJNT_FREE) {
            throw std::runtime_error("Missing chassis free joint");
        }
        chassis_qpos_ = model_->jnt_qposadr[id];
        chassis_dof_ = model_->jnt_dofadr[id];
    }
    const double step_ns = model_->opt.timestep * 1e9;
    if (!(step_ns >= 1.0 && step_ns <= 1e8) || std::abs(step_ns - std::round(step_ns)) > 1e-6) {
        throw std::runtime_error("Expected a positive integer nanosecond timestep up to 100 ms");
    }
    step_ns_ = std::llround(step_ns);

    std::unordered_set<int> ids;
    joints_.reserve(info_.joints.size());
    for (const auto & joint : info_.joints) {
        const int id = mj_name2id(model_.get(), mjOBJ_JOINT, joint.name.c_str());
        if (id < 0 || model_->jnt_type[id] != mjJNT_HINGE || !ids.insert(id).second) {
            throw std::runtime_error("Expected a unique hinge for " + joint.name);
        }
        if (!matches(joint.command_interfaces,
                std::array{"position", "velocity", "effort", "kp", "kd", "enable"}) ||
            !matches(joint.state_interfaces,
                std::array{"position", "velocity", "effort", "feedback_age", "error_label"})) {
            throw std::runtime_error("Unexpected MIT interface set for " + joint.name);
        }
        joints_.push_back({joint.name, model_->jnt_qposadr[id], model_->jnt_dofadr[id],
            read_limits(joint, robot, *model_, id)});
    }
}

}  // namespace engibot_mujoco
