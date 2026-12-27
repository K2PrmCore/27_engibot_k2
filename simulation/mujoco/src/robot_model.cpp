#include "robot_model.hpp"
#include "model_parsing.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <tinyxml2.h>

namespace engibot_mujoco
{
namespace
{

std::map<std::string, std::string> hardware_parameters(const std::string & xml)
{
    tinyxml2::XMLDocument document;
    if (document.Parse(xml.c_str()) != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error("robot_description XML 无效");
    }
    std::map<std::string, std::string> result;
    const auto * robot = document.FirstChildElement("robot");
    const auto * control = robot ? robot->FirstChildElement("ros2_control") : nullptr;
    const auto * hardware = control ? control->FirstChildElement("hardware") : nullptr;
    for (const auto * param = hardware ? hardware->FirstChildElement("param") : nullptr; param;
         param = param->NextSiblingElement("param")) {
        const auto * name = param->Attribute("name");
        const auto * text = param->GetText();
        if (name && text) {
            result[name] = text;
        }
    }
    return result;
}

void add_camera(mjSpec * spec, const CameraConfig & config)
{
    auto * body = mjs_findBody(spec, "base_link");
    if (!body) {
        throw std::runtime_error("缺少相机父刚体 base_link");
    }
    auto * camera = mjs_addCamera(body, nullptr);
    if (!camera || mjs_setName(camera->element, config.name.c_str()) != 0) {
        throw std::runtime_error("无法创建主相机 '" + config.name + "'");
    }
    camera->mode = mjCAMLIGHT_FIXED;
    for (int i = 0; i < 3; ++i) {
        camera->pos[i] = config.position[i];
    }
    for (int i = 0; i < 4; ++i) {
        camera->quat[i] = config.quat[i];
    }
    camera->proj = mjPROJ_PERSPECTIVE;
    camera->fovy = config.fovy;
    camera->resolution[0] = config.width;
    camera->resolution[1] = config.height;
    camera->output = static_cast<int>(mjCAMOUT_RGB);
}

// Group only the overlapping shoulder and wrist proxies. In particular, when the
// fixed base is fused with world, parent filtering alone cannot exclude link_1.
void configure_contacts(mjSpec * spec)
{
    constexpr int other = 1;
    constexpr int shoulder = 2;
    constexpr int wrist = 4;
    for (auto * element = mjs_firstElement(spec, mjOBJ_GEOM); element;
         element = mjs_nextElement(spec, element)) {
        auto * geom = mjs_asGeom(element);
        if (geom->type == mjGEOM_MESH && !geom->contype && !geom->conaffinity) {
            continue;  // URDF visual in the viewer only.
        }
        if (geom->type != mjGEOM_BOX && geom->type != mjGEOM_CYLINDER) {
            throw std::runtime_error("碰撞体只允许 box 和 cylinder");
        }
        const std::string body = mjs_getString(mjs_getName(mjs_getParent(element)->element));
        if (std::find(wheel_bodies.begin(), wheel_bodies.end(), body) != wheel_bodies.end()) {
            if (geom->type != mjGEOM_CYLINDER ||
                mjs_setName(element, wheel_collision_geom(body).c_str()) != 0) {
                throw std::runtime_error("车轮碰撞几何体无效，刚体 " + body);
            }
        }
        if (body == "base_link" || body == "link_1") {
            geom->contype = shoulder;
            geom->conaffinity = other | wrist;
        } else if (body == "link_4" || body == "link_5" || body == "link_6") {
            geom->contype = wrist;
            geom->conaffinity = other | shoulder;
        } else {
            geom->contype = other;
            geom->conaffinity = other | shoulder | wrist;
        }
    }
}

void configure_tyre(mjsBody * wheel, mjsGeom * tread, const std::string & name)
{
    // A full-width flat cylinder loads its edge on the 1.5 degree field slopes.
    // Approximate a crowned tyre with a centre strip and recessed shoulders.
    constexpr double half_strip = 0.001;  // m, provisional
    constexpr double recess = 0.002;      // m, provisional
    auto * shoulder = mjs_addGeom(wheel, nullptr);
    const auto id = wheel_collision_geom(name) + "_shoulder";
    if (!shoulder || mjs_setName(shoulder->element, id.c_str()) != 0 ||
        tread->size[0] <= recess || tread->size[1] <= half_strip) {
        throw std::runtime_error("车轮胎肩碰撞体无效：" + name);
    }
    shoulder->type = mjGEOM_CYLINDER;
    mju_copy3(shoulder->pos, tread->pos);
    mju_copy4(shoulder->quat, tread->quat);
    shoulder->size[0] = tread->size[0] - recess;
    shoulder->size[1] = tread->size[1];
    shoulder->contype = tread->contype;
    shoulder->conaffinity = tread->conaffinity;
    tread->size[1] = half_strip;
}

void add_mobile_base(mjSpec * spec, const std::string & chassis_link, const SpawnPose & spawn,
    const std::string & spring)
{
    auto * chassis = mjs_findBody(spec, chassis_link.c_str());
    if (!chassis || !(chassis->mass > 0.0)) {
        throw std::runtime_error("缺少底盘惯性，刚体 " + chassis_link);
    }

    const auto params = spring.empty() ? std::vector<double>{} :
        parse_numbers(spring.c_str(), 2, "suspension_spring");
    if (!params.empty() && (params[0] <= 0 || params[1] >= 0)) {
        throw std::runtime_error("悬挂刚度需为正，预载参考位置需为负");
    }
    // R2 steer and wheel frames are aligned at q=0. The tyre axis is local Y.
    // Lift dummy_link so the lowest point of every tyre is tangent to z=0.
    double height = 0.0;
    double radius = 0.0;
    for (const char * name : wheel_bodies) {
        auto * wheel = mjs_findBody(spec, name);
        auto * element = wheel ? mjs_firstChild(wheel, mjOBJ_GEOM, 0) : nullptr;
        while (element && mjs_asGeom(element)->type == mjGEOM_MESH) {
            element = mjs_nextChild(wheel, element, 0);
        }
        auto * cylinder = element ? mjs_asGeom(element) : nullptr;
        if (!cylinder || cylinder->type != mjGEOM_CYLINDER || !(cylinder->size[0] > 0.0) ||
            (radius > 0.0 && radius != cylinder->size[0])) {
            throw std::runtime_error(std::string("车轮碰撞圆柱无效：") + name);
        }
        auto * steer = mjs_getParent(wheel->element);
        if (!params.empty()) {
            const std::string wheel_name = name;
            const auto prefix = wheel_name.substr(0, wheel_name.rfind("_wheel"));
            auto * carriage = mjs_findBody(spec, (prefix + "_suspension").c_str());
            auto * joint = carriage ? mjs_firstChild(carriage, mjOBJ_JOINT, 0) : nullptr;
            if (steer != carriage || !joint || mjs_asJoint(joint)->type != mjJNT_SLIDE ||
                mjs_getString(mjs_getName(joint)) != prefix + "_suspension_joint") {
                throw std::runtime_error("缺少被动悬挂关节：" + prefix);
            }
            auto * slide = mjs_asJoint(joint);
            slide->stiffness[0] = params[0];
            slide->springref = params[1];
            slide->solref_limit[0] = 0.004;
            steer = mjs_getParent(carriage->element);
            // The intermediate body removes MuJoCo's parent-child collision filter.
            // Restore it only for this tyre and its own steering proxy.
            auto * exclude = mjs_addExclude(spec);
            if (!exclude || !steer) {
                throw std::runtime_error("无法设置轮组自碰撞过滤：" + prefix);
            }
            mjs_setString(exclude->bodyname1, mjs_getString(mjs_getName(steer->element)));
            mjs_setString(exclude->bodyname2, name);
        }
        if (!steer || mjs_getParent(steer->element) != chassis) {
            throw std::runtime_error(std::string("转向节父刚体无效：") + name);
        }
        const double center_z = steer->pos[2] + wheel->pos[2] + cylinder->pos[2];
        const double lift = cylinder->size[0] - center_z;
        if (radius > 0.0 && std::abs(lift - height) > 1e-9) {
            throw std::runtime_error("车轮接触高度不一致");
        }
        radius = cylinder->size[0];
        height = lift;
        auto * hinge = mjs_firstChild(steer, mjOBJ_JOINT, 0);
        if (!hinge || mjs_asJoint(hinge)->type != mjJNT_HINGE) {
            throw std::runtime_error(std::string("缺少转向关节：") + name);
        }
        // Joint-side values shared with swerve_vehicle_mhe/generator/swerve_parameters.py.
        mjs_asJoint(hinge)->frictionloss = 0.13;
        mjs_asJoint(hinge)->damping[0] = 0.006;
        configure_tyre(wheel, cylinder, name);
    }
    chassis->pos[0] = spawn.x;
    chassis->pos[1] = spawn.y;
    chassis->pos[2] = height + spawn.z;
    chassis->quat[0] = std::cos(spawn.yaw / 2.0);
    chassis->quat[1] = 0.0;
    chassis->quat[2] = 0.0;
    chassis->quat[3] = std::sin(spawn.yaw / 2.0);
    auto * base = mjs_addFreeJoint(chassis);
    if (!base || mjs_setName(base->element, free_joint) != 0) {
        throw std::runtime_error("无法创建底盘自由关节");
    }
}

}  // namespace

std::string read_hardware_parameter(
    const std::string & xml, const std::string & name, const std::string & fallback)
{
    const auto params = hardware_parameters(xml);
    const auto found = params.find(name);
    return found == params.end() ? fallback : found->second;
}

CameraConfig read_camera_config(const std::string & xml)
{
    const auto params = hardware_parameters(xml);
    const auto value = [&](const char * key) -> const std::string * {
        const auto found = params.find(key);
        return found == params.end() ? nullptr : &found->second;
    };
    CameraConfig config;
    if (const auto * name = value("camera_name")) {
        config.name = *name;
    }
    if (config.name.empty()) {
        throw std::runtime_error("camera_name 为空");
    }
    if (const auto * position = value("camera_position")) {
        const auto values = parse_numbers(position->c_str(), 3, "camera_position");
        for (int i = 0; i < 3; ++i) {
            config.position[i] = values[i];
        }
    }
    if (const auto * quat = value("camera_quat")) {
        const auto values = parse_numbers(quat->c_str(), 4, "camera_quat");
        std::array<double, 4> parsed{};
        std::copy(values.begin(), values.end(), parsed.begin());
        const auto normalized = normalize_quat(parsed, "camera_quat");
        std::copy(normalized.begin(), normalized.end(), config.quat);
    }
    if (const auto * fovy = value("camera_fovy")) {
        const auto values = parse_numbers(fovy->c_str(), 1, "camera_fovy");
        config.fovy = values.front();
    }
    if (!(config.fovy > 0.0 && config.fovy < 180.0)) {
        throw std::runtime_error("camera_fovy 应在 (0, 180) 内");
    }
    const auto parse_size = [&](const char * key, int & target) {
        if (const auto * text = value(key)) {
            const auto values = parse_numbers(text->c_str(), 1, key);
            if (values.front() < 1.0 || values.front() > 16384.0 ||
                std::floor(values.front()) != values.front()) {
                throw std::runtime_error(std::string(key) + " 应为正整数");
            }
            target = static_cast<int>(values.front());
        }
    };
    parse_size("camera_width", config.width);
    parse_size("camera_height", config.height);
    if (const auto * rate = value("camera_rate")) {
        const auto values = parse_numbers(rate->c_str(), 1, "camera_rate");
        config.rate_hz = values.front();
    }
    if (!(config.rate_hz > 0.0) || !std::isfinite(config.rate_hz)) {
        throw std::runtime_error("camera_rate 应为有限正数");
    }
    return config;
}

SpecPtr parse_model(const std::string & xml, const std::string & chassis_link, const SpawnPose & spawn)
{
    static_assert(mjVERSION_HEADER == 4001000, "需要 MuJoCo 4.1.0 头文件");
    if (mj_version() != mjVERSION_HEADER) {
        throw std::runtime_error(std::string("期望 MuJoCo 4.1.0，实际加载 ") + mj_versionString());
    }
    const auto camera = read_camera_config(xml);
    char error[1024]{};
    SpecPtr spec(mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) {
        throw std::runtime_error(error);
    }
    // Both models use the explicit URDF inertias, filters and initial wheel height.
    spec->compiler.inertiafromgeom = mjINERTIAFROMGEOM_FALSE;
    configure_contacts(spec.get());
    add_camera(spec.get(), camera);
    if (!chassis_link.empty()) {
        add_mobile_base(spec.get(), chassis_link, spawn,
            read_hardware_parameter(xml, "suspension_spring", ""));
    }
    return spec;
}

ModelPtr compile_model(mjSpec & spec)
{
    ModelPtr model(mj_compile(&spec, nullptr), mj_deleteModel);
    if (!model) {
        throw std::runtime_error(mjs_getError(&spec));
    }
    return model;
}

}  // namespace engibot_mujoco
