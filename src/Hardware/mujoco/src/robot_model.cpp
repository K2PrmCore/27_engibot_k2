#include "robot_model.hpp"

#include <cmath>
#include <stdexcept>

namespace engibot_mujoco
{
namespace
{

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
            throw std::runtime_error("Expected only box and cylinder collisions");
        }
        const std::string body = mjs_getString(mjs_getName(mjs_getParent(element)->element));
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

void add_mobile_base(mjSpec * spec, const std::string & chassis_link)
{
    auto * chassis = mjs_findBody(spec, chassis_link.c_str());
    if (!chassis || !(chassis->mass > 0.0)) {
        throw std::runtime_error("Missing chassis inertia for " + chassis_link);
    }

    // R2 steer and wheel frames are aligned at q=0. The tyre axis is local Y.
    // Lift dummy_link so the lowest point of every tyre is tangent to z=0.
    double height = 0.0;
    double radius = 0.0;
    for (const char * name : {"front_left_wheel", "rear_left_wheel",
            "rear_right_wheel", "front_right_wheel"}) {
        auto * wheel = mjs_findBody(spec, name);
        auto * element = wheel ? mjs_firstChild(wheel, mjOBJ_GEOM, 0) : nullptr;
        while (element && mjs_asGeom(element)->type == mjGEOM_MESH) {
            element = mjs_nextChild(wheel, element, 0);
        }
        auto * cylinder = element ? mjs_asGeom(element) : nullptr;
        if (!cylinder || cylinder->type != mjGEOM_CYLINDER || !(cylinder->size[0] > 0.0) ||
            (radius > 0.0 && radius != cylinder->size[0])) {
            throw std::runtime_error(std::string("Invalid wheel collision cylinder: ") + name);
        }
        const auto * steer = mjs_getParent(wheel->element);
        if (!steer || mjs_getParent(steer->element) != chassis) {
            throw std::runtime_error(std::string("Invalid steer parent for ") + name);
        }
        const double center_z = steer->pos[2] + wheel->pos[2] + cylinder->pos[2];
        const double lift = cylinder->size[0] - center_z;
        if (radius > 0.0 && std::abs(lift - height) > 1e-9) {
            throw std::runtime_error("Wheel contact heights disagree");
        }
        radius = cylinder->size[0];
        height = lift;
    }
    chassis->pos[2] = height;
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

}  // namespace

SpecPtr parse_model(const std::string & xml, const std::string & chassis_link)
{
    static_assert(mjVERSION_HEADER == 4001000, "Expected MuJoCo 4.1.0 headers");
    if (mj_version() != mjVERSION_HEADER) {
        throw std::runtime_error(std::string("Expected MuJoCo 4.1.0, loaded ") + mj_versionString());
    }
    char error[1024]{};
    SpecPtr spec(mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) {
        throw std::runtime_error(error);
    }
    // Both models use the explicit URDF inertias, filters and initial wheel height.
    spec->compiler.inertiafromgeom = mjINERTIAFROMGEOM_FALSE;
    configure_contacts(spec.get());
    if (!chassis_link.empty()) {
        add_mobile_base(spec.get(), chassis_link);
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
