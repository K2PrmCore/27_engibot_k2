#include "world_model.hpp"
#include "model_parsing.hpp"

#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

namespace engibot_mujoco
{
namespace
{

double optional_number(
    const tinyxml2::XMLElement & element, const char * key, double fallback,
    const std::string & context)
{
    if (!element.Attribute(key)) {
        return fallback;
    }
    const auto values = parse_numbers(element.Attribute(key), 1, context + "/" + key);
    return values.front();
}

std::array<double, 4> parse_quat(
    const tinyxml2::XMLElement & element, std::array<double, 4> fallback,
    const std::string & context)
{
    std::array<double, 4> quat = fallback;
    if (const auto * text = element.Attribute("quat")) {
        const auto values = parse_numbers(text, 4, context + "/quat");
        std::copy(values.begin(), values.end(), quat.begin());
    }
    return normalize_quat(quat, context + "/quat");
}

std::vector<std::string> available_worlds(const std::filesystem::path & scenes)
{
    std::vector<std::string> names;
    std::error_code error;
    if (!std::filesystem::is_directory(scenes, error)) {
        return names;
    }
    for (const auto & entry : std::filesystem::directory_iterator(scenes, error)) {
        if (error) {
            break;
        }
        if (entry.is_directory(error) &&
            std::filesystem::is_regular_file(entry.path() / "scene.xml", error)) {
            names.push_back(entry.path().filename().string());
        }
    }
    std::sort(names.begin(), names.end());
    return names;
}

const WorldMaterial & material_for(const WorldScene & scene, const std::string & name)
{
    for (const auto & material : scene.materials) {
        if (material.name == name) {
            return material;
        }
    }
    throw std::runtime_error("世界 '" + scene.name + "' 引用了未知材质 '" + name + "'");
}

}  // namespace

std::filesystem::path world_directory(const std::string & world)
{
    if (world.empty() || world.find('/') != std::string::npos ||
        world.find('\\') != std::string::npos || world == "." || world == "..") {
        throw std::runtime_error("无效的世界名称 '" + world + "'");
    }
    return std::filesystem::path(
        ament_index_cpp::get_package_share_directory("engibot_worlds")) / "scenes" / world;
}

WorldScene load_world(const std::string & world)
{
    const auto directory = world_directory(world);
    const auto file = directory / "scene.xml";
    if (!std::filesystem::is_regular_file(file)) {
        const auto names = available_worlds(directory.parent_path());
        std::string available = "无";
        if (!names.empty()) {
            available.clear();
            for (const auto & name : names) {
                if (!available.empty()) {
                    available += ", ";
                }
                available += name;
            }
        }
        throw std::runtime_error(
            "未知世界 '" + world + "'：" + file.string() + " 不存在（可用：" +
            available + "）");
    }

    tinyxml2::XMLDocument document;
    if (document.LoadFile(file.string().c_str()) != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error(
            "无法解析世界场景 " + file.string() + "：" + document.ErrorStr());
    }
    const auto * root = document.FirstChildElement("scene");
    if (!root) {
        throw std::runtime_error("世界场景 " + file.string() + " 缺少 <scene> 根元素");
    }
    const auto * version = root->Attribute("version");
    if (!version || std::string(version) != "1") {
        throw std::runtime_error(
            "世界场景 " + file.string() + " 使用了不支持的版本 '" +
            (version ? version : "") + "'");
    }
    const auto * declared_name = root->Attribute("name");
    if (declared_name && world != declared_name) {
        throw std::runtime_error(
            "世界场景 " + file.string() + " 声明的名称为 '" + declared_name +
            "'，期望 '" + world + "'");
    }

    WorldScene scene;
    scene.name = world;
    const auto * spawn = root->FirstChildElement("spawn");
    if (!spawn) {
        throw std::runtime_error("世界场景 " + file.string() + " 缺少 <spawn>");
    }
    const auto spawn_context = file.string() + "/spawn";
    scene.spawn.x = optional_number(*spawn, "x", 0.0, spawn_context);
    scene.spawn.y = optional_number(*spawn, "y", 0.0, spawn_context);
    scene.spawn.z = optional_number(*spawn, "z", 0.0, spawn_context);
    scene.spawn.yaw = optional_number(*spawn, "yaw", 0.0, spawn_context);

    const auto * materials = root->FirstChildElement("materials");
    if (!materials) {
        throw std::runtime_error("世界场景 " + file.string() + " 缺少 <materials>");
    }
    for (const auto * node = materials->FirstChildElement("material"); node;
         node = node->NextSiblingElement("material")) {
        const auto * name = node->Attribute("name");
        if (!name || !*name) {
            throw std::runtime_error("世界场景 " + file.string() +
                " 存在未命名的材质");
        }
        const std::string context = file.string() + "/materials/" + name;
        for (const auto & existing : scene.materials) {
            if (existing.name == name) {
                throw std::runtime_error(context + "：材质名称重复");
            }
        }
        WorldMaterial material;
        material.name = name;
        const auto rgba = parse_numbers(node->Attribute("rgba"), 4, context + "/rgba");
        for (int i = 0; i < 4; ++i) {
            if (rgba[i] < 0.0 || rgba[i] > 1.0) {
                throw std::runtime_error(context + "/rgba：分量超出 [0, 1]");
            }
            material.rgba[i] = static_cast<float>(rgba[i]);
        }
        material.friction = optional_number(*node, "friction", 1.0, context);
        if (!(material.friction > 0.0)) {
            throw std::runtime_error(context + "/friction：应为正数");
        }
        const double condim = optional_number(*node, "condim", 3.0, context);
        if (condim != 1.0 && condim != 3.0 && condim != 4.0 && condim != 6.0) {
            throw std::runtime_error(context + "/condim：应为 1、3、4 或 6");
        }
        material.condim = static_cast<int>(condim);
        scene.materials.push_back(material);
    }
    if (scene.materials.empty()) {
        throw std::runtime_error("世界场景 " + file.string() + " 未定义任何材质");
    }

    const auto * geoms = root->FirstChildElement("geoms");
    if (!geoms) {
        throw std::runtime_error("世界场景 " + file.string() + " 缺少 <geoms>");
    }
    for (const auto * node = geoms->FirstChildElement("geom"); node;
         node = node->NextSiblingElement("geom")) {
        const auto * name = node->Attribute("name");
        if (!name || !*name) {
            throw std::runtime_error("世界场景 " + file.string() + " 存在未命名的几何体");
        }
        const std::string context = file.string() + "/geoms/" + name;
        for (const auto & existing : scene.geoms) {
            if (existing.name == name) {
                throw std::runtime_error(context + "：几何体名称重复");
            }
        }
        WorldGeom geom;
        geom.name = name;
        const auto * type = node->Attribute("type");
        if (!type || (std::string(type) != "box" && std::string(type) != "plane")) {
            throw std::runtime_error(context + "：不支持的几何体类型 '" +
                (type ? type : "") + "'（应为 box 或 plane）");
        }
        geom.type = type;
        if (const auto * pos = node->Attribute("pos")) {
            const auto values = parse_numbers(pos, 3, context + "/pos");
            std::copy(values.begin(), values.end(), geom.pos.begin());
        }
        geom.quat = parse_quat(*node, geom.quat, context);
        if (geom.type == "box") {
            const auto values = parse_numbers(node->Attribute("size"), 3, context + "/size");
            for (int i = 0; i < 3; ++i) {
                if (!(values[i] > 0.0)) {
                    throw std::runtime_error(context + "/size：box 半尺寸必须为正");
                }
                geom.size[i] = values[i];
            }
        } else {
            const auto * size = node->Attribute("size");
            if (size) {
                const auto values = parse_numbers(size, 3, context + "/size");
                for (int i = 0; i < 3; ++i) {
                    if (values[i] < 0.0) {
                        throw std::runtime_error(context + "/size：plane 尺寸必须非负");
                    }
                    geom.size[i] = values[i];
                }
            }
        }
        const auto * material = node->Attribute("material");
        if (!material || !*material) {
            throw std::runtime_error(context + "：缺少 material 属性");
        }
        geom.material = material;
        material_for(scene, geom.material);
        scene.geoms.push_back(geom);
    }
    if (scene.geoms.empty()) {
        throw std::runtime_error("世界场景 " + file.string() + " 未定义任何几何体");
    }
    return scene;
}

void add_world(mjSpec & spec, const WorldScene & scene)
{
    auto * world = mjs_findBody(&spec, "world");
    if (!world) {
        throw std::runtime_error("缺少 MuJoCo world 刚体");
    }
    for (const auto & material : scene.materials) {
        auto * element = mjs_addMaterial(&spec, nullptr);
        if (!element || mjs_setName(element->element, material.name.c_str()) != 0) {
            throw std::runtime_error("无法创建世界材质 '" + material.name + "'");
        }
        for (int i = 0; i < 4; ++i) {
            element->rgba[i] = material.rgba[i];
        }
    }
    for (const auto & geom : scene.geoms) {
        auto * element = mjs_addGeom(world, nullptr);
        if (!element) {
            throw std::runtime_error("无法创建世界几何体 '" + geom.name + "'");
        }
        if (mjs_setName(element->element, geom.name.c_str()) != 0) {
            throw std::runtime_error("无法命名世界几何体 '" + geom.name + "'");
        }
        element->type = geom.type == "box" ? mjGEOM_BOX : mjGEOM_PLANE;
        for (int i = 0; i < 3; ++i) {
            element->pos[i] = geom.pos[i];
            element->size[i] = geom.size[i];
        }
        for (int i = 0; i < 4; ++i) {
            element->quat[i] = geom.quat[i];
        }
        mjs_setString(element->material, geom.material.c_str());
        // Match the original ground filtering: collide with every robot geom.
        element->contype = 1;
        element->conaffinity = 1;
        element->group = 0;

        const auto & material = material_for(scene, geom.material);
        const auto add_pair = [&](const std::string & wheel_geom) {
            auto * pair = mjs_addPair(&spec, nullptr);
            if (!pair) {
                throw std::runtime_error(
                    "无法创建接触对 " + wheel_geom + " / " + geom.name);
            }
            mjs_setString(pair->geomname1, wheel_geom.c_str());
            mjs_setString(pair->geomname2, geom.name.c_str());
            pair->condim = material.condim;
            pair->friction[0] = material.friction;
            pair->friction[1] = material.friction;
            const std::string pair_name = wheel_geom + "__" + geom.name;
            if (mjs_setName(pair->element, pair_name.c_str()) != 0) {
                throw std::runtime_error("无法命名接触对 '" + pair_name + "'");
            }
        };
        for (const char * wheel : wheel_bodies) {
            const auto tread = wheel_collision_geom(wheel);
            add_pair(tread);
            add_pair(tread + "_shoulder");
        }
    }
}

}  // namespace engibot_mujoco
