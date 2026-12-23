#include "viewer_model.hpp"
#include "model_parsing.hpp"
#include "world_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

namespace engibot_mujoco
{
namespace
{

constexpr std::uint32_t max_stl_faces = 200'000;  // MuJoCo 4.1.0 stl_decoder
constexpr std::size_t stl_header_bytes = 84;
constexpr std::size_t stl_face_bytes = 50;
constexpr std::string_view part_suffix = "__part_";

std::array<float, 4> parse_rgba(const char * text, const std::string & context)
{
    const auto values = parse_numbers(text, 4, context);
    std::array<float, 4> rgba{};
    for (int i = 0; i < 4; ++i) {
        if (values[i] < 0.0 || values[i] > 1.0) {
            throw std::runtime_error(context + "：分量超出 [0, 1]");
        }
        rgba[i] = static_cast<float>(values[i]);
    }
    return rgba;
}

std::array<double, 4> parse_quat(
    const tinyxml2::XMLElement & element, const std::string & context)
{
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
    if (const auto * text = element.Attribute("quat")) {
        const auto values = parse_numbers(text, 4, context + "/quat");
        std::copy(values.begin(), values.end(), quat.begin());
    }
    return normalize_quat(quat, context + "/quat");
}

std::uint32_t stl_face_count(const char * header)
{
    return static_cast<std::uint32_t>(static_cast<unsigned char>(header[80])) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(header[81])) << 8) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(header[82])) << 16) |
        (static_cast<std::uint32_t>(static_cast<unsigned char>(header[83])) << 24);
}

std::uint32_t parse_face_count(const char * text, const std::string & context)
{
    const auto values = parse_numbers(text, 1, context);
    if (values.front() < 1.0 || values.front() > static_cast<double>(max_stl_faces) ||
        std::floor(values.front()) != values.front()) {
        throw std::runtime_error(context + "：应为 [1, " +
            std::to_string(max_stl_faces) + "] 内的整数");
    }
    return static_cast<std::uint32_t>(values.front());
}

std::filesystem::path resolve_visual_file(
    const std::filesystem::path & scene_dir, const std::string & relative,
    const std::filesystem::path & manifest, const std::string & context)
{
    const std::filesystem::path file(relative);
    if (relative.empty() || file.is_absolute() || file.has_root_name() ||
        file.has_root_directory()) {
        throw std::runtime_error(context + "：视觉网格文件必须相对于 " +
            scene_dir.string());
    }
    for (const auto & part : file) {
        if (part.string() == "..") {
            throw std::runtime_error(context + "：视觉网格文件越出 " +
                scene_dir.string());
        }
    }
    if (file.extension().string() != ".stl" && file.extension().string() != ".STL") {
        throw std::runtime_error(context + "：视觉网格文件不是二进制 STL：" +
            (scene_dir / file).string());
    }
    const auto resolved = scene_dir / file;
    std::error_code error;
    const bool regular = std::filesystem::is_regular_file(resolved, error);
    if (!regular) {
        throw std::runtime_error("缺少声明的视觉网格文件 '" + resolved.string() +
            "'，清单：" + manifest.string());
    }
    return resolved;
}

void validate_stl_header(
    const std::filesystem::path & file, std::uint32_t declared_faces,
    const std::string & context)
{
    std::ifstream stream(file, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("无法打开 STL 文件 '" + file.string() + "'，来源：" + context);
    }
    std::array<char, stl_header_bytes> header{};
    if (!stream.read(header.data(), static_cast<std::streamsize>(header.size()))) {
        throw std::runtime_error("二进制 STL 文件头无效：'" + file.string() +
            "'，来源：" + context);
    }
    const auto actual = stl_face_count(header.data());
    if (actual < 1 || actual > max_stl_faces) {
        throw std::runtime_error("STL 面数 " + std::to_string(actual) +
            " 超出 [1, " + std::to_string(max_stl_faces) + "]，文件 '" + file.string() +
            "'，来源：" + context);
    }
    std::error_code size_error;
    const auto bytes = std::filesystem::file_size(file, size_error);
    if (size_error) {
        throw std::runtime_error("无法读取 STL 文件大小：'" + file.string() + "'，来源：" + context +
            "：" + size_error.message());
    }
    if (bytes != stl_header_bytes + static_cast<std::uintmax_t>(actual) * stl_face_bytes) {
        throw std::runtime_error("二进制 STL 大小无效：'" + file.string() +
            "'，来源：" + context);
    }
    if (actual != declared_faces) {
        throw std::runtime_error("STL 面数 " + std::to_string(actual) +
            " 与声明的 faces=" + std::to_string(declared_faces) +
            " 不一致，文件 '" + file.string() + "'，来源：" + context);
    }
}

void resolve_meshes(tinyxml2::XMLElement & robot, ViewerMeshes & meshes)
{
    for (auto * link = robot.FirstChildElement("link"); link;
         link = link->NextSiblingElement("link")) {
        for (auto * visual = link->FirstChildElement("visual"); visual;
             visual = visual->NextSiblingElement("visual")) {
            auto * geometry = visual->FirstChildElement("geometry");
            auto * mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
            if (!mesh || !mesh->Attribute("filename")) {
                continue;
            }
            const auto & files = meshes.files(mesh->Attribute("filename"));
            mesh->SetAttribute("filename", files.front().c_str());
            // Clone only in the private viewer DOM. Keep origin, scale, material
            // and parent intact. Advance past the new siblings as we insert them.
            for (std::size_t i = 1; i < files.size(); ++i) {
                auto * part = visual->DeepClone(robot.GetDocument())->ToElement();
                part->DeleteAttribute("name");
                part->FirstChildElement("geometry")->FirstChildElement("mesh")->SetAttribute(
                    "filename", files[i].c_str());
                link->InsertAfterChild(visual, part);
                visual = part;
            }
        }
    }
}

void style_ground(mjSpec & spec, mjsGeom & ground)
{
    auto * checker = mjs_addTexture(&spec, nullptr);
    mjs_setName(checker->element, "checker");
    checker->type = mjTEXTURE_2D;
    checker->builtin = mjBUILTIN_CHECKER;
    checker->width = checker->height = 256;
    checker->nchannel = 3;
    const double dark[] = {0.18, 0.23, 0.29};
    const double light[] = {0.25, 0.31, 0.38};
    mju_copy3(checker->rgb1, dark);
    mju_copy3(checker->rgb2, light);

    auto * material = mjs_addMaterial(&spec, nullptr);
    mjs_setName(material->element, "ground");
    mjs_setInStringVec(material->textures, mjTEXROLE_RGB, "checker");
    material->texuniform = true;
    material->texrepeat[0] = material->texrepeat[1] = 2.0f;
    material->specular = 0.0f;
    mjs_setString(ground.material, "ground");
    ground.group = 0;
}

void style_visual(mjsGeom & geom)
{
    geom.contype = geom.conaffinity = 0;
    geom.mass = geom.density = 0.0;
    geom.group = visual_group;

    // The metre-scale R2 STLs have no materials. Shade by shared asset.
    const std::string_view mesh = mjs_getString(geom.meshname);
    const auto name = mesh.substr(0, mesh.find(part_suffix));
    using Color = std::array<float, 4>;
    Color color{0.78f, 0.84f, 0.89f, 1.0f};
    if (name == "wheel") {
        color = {0.16f, 0.19f, 0.23f, 1.0f};
    } else if (name == "dummy_link" || name == "link_3" || name == "link_5") {
        color = {0.28f, 0.44f, 0.57f, 1.0f};
    } else if (name == "steer" || name == "link_1" || name == "link_6") {
        color = {0.95f, 0.55f, 0.19f, 1.0f};
    }
    std::copy(color.begin(), color.end(), geom.rgba);
}

const VisualMaterial & visual_material(const VisualScene & scene, const std::string & name)
{
    for (const auto & material : scene.materials) {
        if (material.name == name) {
            return material;
        }
    }
    throw std::runtime_error("未知视觉材质 '" + name + "'");
}

}  // namespace

VisualScene load_visual_scene(const std::filesystem::path & scene_dir)
{
    VisualScene scene;
    const auto manifest = scene_dir / "visual.xml";
    std::error_code error;
    const bool exists = std::filesystem::is_regular_file(manifest, error);
    if (error) {
        throw std::runtime_error("无法检查视觉清单 '" + manifest.string() +
            "'：" + error.message());
    }
    if (!exists) {
        return scene;
    }

    tinyxml2::XMLDocument document;
    if (document.LoadFile(manifest.string().c_str()) != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error("无法解析视觉清单 '" + manifest.string() +
            "'：" + document.ErrorStr());
    }
    const auto * root = document.FirstChildElement("visual");
    if (!root) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 缺少 <visual> 根元素");
    }
    const auto * version = root->Attribute("version");
    if (!version || std::string(version) != "1") {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 使用了不支持的版本 '" + (version ? version : "") + "'");
    }
    const auto * declared_name = root->Attribute("name");
    if (!declared_name || scene_dir.filename().string() != declared_name) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 声明的名称为 '" + (declared_name ? declared_name : "") +
            "'，期望 '" + scene_dir.filename().string() + "'");
    }
    scene.name = declared_name;

    const auto * materials = root->FirstChildElement("materials");
    if (!materials) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 缺少 <materials>");
    }
    for (const auto * node = materials->FirstChildElement("material"); node;
         node = node->NextSiblingElement("material")) {
        const auto * name = node->Attribute("name");
        if (!name || !*name) {
            throw std::runtime_error("视觉清单 '" + manifest.string() +
                "' 存在未命名的材质");
        }
        const std::string context = manifest.string() + "/materials/" + name;
        if (std::any_of(scene.materials.begin(), scene.materials.end(),
                [&](const VisualMaterial & item) { return item.name == name; })) {
            throw std::runtime_error(context + "：材质名称重复");
        }
        VisualMaterial material;
        material.name = name;
        material.rgba = parse_rgba(node->Attribute("rgba"), context + "/rgba");
        scene.materials.push_back(material);
    }
    if (scene.materials.empty()) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 未定义任何材质");
    }

    const auto * meshes = root->FirstChildElement("meshes");
    if (!meshes) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 缺少 <meshes>");
    }
    for (const auto * node = meshes->FirstChildElement("mesh"); node;
         node = node->NextSiblingElement("mesh")) {
        const auto * name = node->Attribute("name");
        if (!name || !*name) {
            throw std::runtime_error("视觉清单 '" + manifest.string() +
                "' 存在未命名的网格");
        }
        const std::string context = manifest.string() + "/meshes/" + name;
        if (std::any_of(scene.meshes.begin(), scene.meshes.end(),
                [&](const VisualMesh & item) { return item.name == name; })) {
            throw std::runtime_error(context + "：网格名称重复");
        }
        const auto * relative = node->Attribute("file");
        if (!relative || !*relative) {
            throw std::runtime_error(context + "：缺少 file 属性");
        }
        const auto * material_name = node->Attribute("material");
        if (!material_name || !*material_name) {
            throw std::runtime_error(context + "：缺少 material 属性");
        }
        try {
            visual_material(scene, material_name);
        } catch (const std::exception &) {
            throw std::runtime_error(context + "：未知材质 '" +
                std::string(material_name) + "'");
        }
        const auto * faces_text = node->Attribute("faces");
        if (!faces_text) {
            throw std::runtime_error(context + "：缺少 faces 属性");
        }
        VisualMesh mesh;
        mesh.name = name;
        mesh.material = material_name;
        mesh.file = resolve_visual_file(scene_dir, relative, manifest, context);
        mesh.rgba = node->Attribute("rgba")
            ? parse_rgba(node->Attribute("rgba"), context + "/rgba")
            : visual_material(scene, material_name).rgba;
        if (const auto * pos = node->Attribute("pos")) {
            const auto values = parse_numbers(pos, 3, context + "/pos");
            std::copy(values.begin(), values.end(), mesh.pos.begin());
        }
        mesh.quat = parse_quat(*node, context);
        mesh.faces = parse_face_count(faces_text, context + "/faces");
        validate_stl_header(mesh.file, mesh.faces, context);
        scene.meshes.push_back(mesh);
    }
    if (scene.meshes.empty()) {
        throw std::runtime_error("视觉清单 '" + manifest.string() +
            "' 未定义任何网格");
    }
    return scene;
}

std::vector<std::uint32_t> stl_part_sizes(std::uint32_t faces)
{
    if (!faces) {
        throw std::runtime_error("二进制 STL 为空");
    }
    const auto count = 1 + (faces - 1) / max_stl_faces;
    std::vector<std::uint32_t> sizes(count, faces / count);
    for (std::uint32_t i = 0; i < faces % count; ++i) {
        ++sizes[i];
    }
    return sizes;
}

ViewerMeshes::ViewerMeshes()
{
    mj_defaultVFS(&vfs_);
}

ViewerMeshes::~ViewerMeshes()
{
    mj_deleteVFS(&vfs_);
}

const std::vector<std::string> & ViewerMeshes::files(const std::string & uri)
{
    const auto cached = files_.find(uri);
    if (cached != files_.end()) {
        return cached->second;
    }
    constexpr std::string_view prefix = "package://engibot_description/";
    if (uri.compare(0, prefix.size(), prefix) != 0) {
        throw std::runtime_error("不支持的 R2 网格 URI：" + uri);
    }
    const std::filesystem::path share =
        ament_index_cpp::get_package_share_directory("engibot_description");
    const auto file = share / uri.substr(prefix.size());
    if (!std::filesystem::is_regular_file(file)) {
        throw std::runtime_error("缺少已安装的 R2 网格：" + file.string());
    }
    const auto bytes = std::filesystem::file_size(file);
    if (file.extension() != ".stl" || bytes <= stl_header_bytes + max_stl_faces * stl_face_bytes) {
        return files_.emplace(uri, std::vector<std::string>{file.string()}).first->second;
    }

    // Binary STL has an 80-byte header, a little-endian uint32 count and
    // 50-byte records. Copy records verbatim, including normals and attributes.
    std::ifstream stream(file, std::ios::binary);
    std::vector<char> buffer(stl_header_bytes);
    if (!stream.read(buffer.data(), buffer.size())) {
        throw std::runtime_error("无法读取 STL 文件头：" + file.string());
    }
    const std::uint32_t faces = stl_face_count(buffer.data());
    if (bytes != stl_header_bytes + faces * stl_face_bytes) {
        throw std::runtime_error("二进制 STL 大小无效：" + file.string());
    }
    std::vector<std::string> parts;
    for (const auto size : stl_part_sizes(faces)) {
        const auto name = file.stem().string() + std::string(part_suffix) +
            std::to_string(parts.size()) + ".stl";
        if (!vfs_names_.insert(name).second) {
            throw std::runtime_error("VFS 网格名称重复：" + name);
        }
        buffer.resize(stl_header_bytes + size * stl_face_bytes);
        for (int i = 0; i < 4; ++i) {
            buffer[80 + i] = static_cast<char>((size >> (8 * i)) & 0xff);
        }
        if (!stream.read(buffer.data() + stl_header_bytes, size * stl_face_bytes) ||
            mj_addBufferVFS(&vfs_, name.c_str(), buffer.data(), static_cast<int>(buffer.size()))) {
            throw std::runtime_error("无法加载 STL 分块 " + name + "，文件：" + file.string());
        }
        parts.push_back(name);
    }
    return files_.emplace(uri, std::move(parts)).first->second;
}

std::string ViewerMeshes::add_stl(const VisualMesh & mesh)
{
    const auto name = mesh.file.filename().string();
    if (name.empty() || (mesh.file.extension().string() != ".stl" && mesh.file.extension().string() != ".STL")) {
        throw std::runtime_error("不支持的视觉网格文件：" + mesh.file.string());
    }
    if (vfs_names_.count(name)) {
        throw std::runtime_error("VFS 网格名称重复 '" + name + "'，文件：" +
            mesh.file.string());
    }
    std::ifstream stream(mesh.file, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("缺少声明的视觉网格文件 '" + mesh.file.string() + "'");
    }
    stream.seekg(0, std::ios::end);
    const std::streamoff end = static_cast<std::streamoff>(stream.tellg());
    if (end < static_cast<std::streamoff>(stl_header_bytes)) {
        throw std::runtime_error("二进制 STL 文件无效：" + mesh.file.string());
    }
    const auto bytes = static_cast<std::size_t>(end);
    std::vector<char> buffer(bytes);
    stream.seekg(0, std::ios::beg);
    if (!stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()))) {
        throw std::runtime_error("无法读取视觉网格文件：" + mesh.file.string());
    }
    const std::uint32_t faces = stl_face_count(buffer.data());
    if (faces < 1 || faces > max_stl_faces || faces != mesh.faces ||
        bytes != stl_header_bytes + static_cast<std::size_t>(faces) * stl_face_bytes) {
        throw std::runtime_error("二进制 STL 大小或面数无效：'" +
            mesh.file.string() + "'（声明的 faces=" + std::to_string(mesh.faces) + "）");
    }
    if (mj_addBufferVFS(&vfs_, name.c_str(), buffer.data(), static_cast<int>(buffer.size()))) {
        throw std::runtime_error("无法添加视觉网格 '" + name + "'，文件：" +
            mesh.file.string());
    }
    vfs_names_.insert(name);
    return name;
}

void configure_camera_options(mjvOption & options)
{
    std::fill(options.geomgroup, options.geomgroup + mjNGROUP, mjtByte{0});
    options.geomgroup[0] = 1;  // World terrain.
    options.geomgroup[visual_group] = 1;
    options.geomgroup[collision_group] = 0;
    options.label = mjLABEL_NONE;
    options.frame = mjFRAME_NONE;
    std::fill(options.flags, options.flags + mjNVISFLAG, mjtByte{0});
    options.flags[mjVIS_TEXTURE] = 1;
    // mjv_addGeoms drops mjCAT_STATIC unless mjVIS_STATIC is enabled; the field
    // visuals live on the world body, so static visibility is required.
    options.flags[mjVIS_STATIC] = 1;
}

void reset_viewer_camera(
    const mjModel & model, const mjtNum * chassis_qpos, mjvCamera & camera)
{
    mjv_defaultFreeCamera(&model, &camera);
    camera.azimuth = 135;
    camera.elevation = -24;
    // Frame the whole zero pose including the raised R2 gripper.
    camera.distance = chassis_qpos ? 2.05 : 1.72;
    camera.lookat[0] = chassis_qpos ? chassis_qpos[0] : 0.08;
    camera.lookat[1] = chassis_qpos ? chassis_qpos[1] : 0.0;
    camera.lookat[2] = chassis_qpos ? 0.55 : 0.57;
}

ModelPtr make_viewer_model(const std::string & xml, const std::string & chassis_link)
{
    tinyxml2::XMLDocument urdf;
    urdf.Parse(xml.c_str());
    auto * robot = urdf.FirstChildElement("robot");
    auto * mujoco = robot ? robot->FirstChildElement("mujoco") : nullptr;
    auto * compiler = mujoco ? mujoco->FirstChildElement("compiler") : nullptr;
    if (!compiler) {
        throw std::runtime_error("robot_description 中缺少 MuJoCo compiler 选项");
    }
    // Override the viewer copy BEFORE parsing. The SDK imports visual origins,
    // rotations and scale, sharing one mesh per (file, scale).
    compiler->SetAttribute("discardvisual", "false");
    compiler->SetAttribute("strippath", "false");
    ViewerMeshes meshes;
    resolve_meshes(*robot, meshes);

    WorldScene scene;
    std::filesystem::path scene_dir;
    VisualScene visuals;
    std::vector<std::string> visual_files;
    if (!chassis_link.empty()) {
        const auto world = read_hardware_parameter(xml, "world", default_world);
        scene = load_world(world);
        scene_dir = world_directory(world);
        visuals = load_visual_scene(scene_dir);
        visual_files.reserve(visuals.meshes.size());
        for (const auto & mesh : visuals.meshes) {
            visual_files.push_back(meshes.add_stl(mesh));
        }
    }
    tinyxml2::XMLPrinter printer;
    urdf.Print(&printer);

    auto spec = parse_model(printer.CStr(), chassis_link, scene.spawn);
    spec->compiler.usethread = false;
    if (!chassis_link.empty()) {
        add_world(*spec, scene);
    }
    if (!visuals.empty()) {
        const auto manifest = (scene_dir / "visual.xml").string();
        for (const auto & material : visuals.materials) {
            if (auto * existing = mjs_findElement(spec.get(), mjOBJ_MATERIAL, material.name.c_str())) {
                const auto * found = mjs_asMaterial(existing);
                bool same = found != nullptr;
                for (int i = 0; same && i < 4; ++i) {
                    same = std::abs(found->rgba[i] - material.rgba[i]) <= 1e-6f;
                }
                if (!same) {
                    throw std::runtime_error("视觉材质 '" + material.name +
                        "' 与现有材质冲突，清单：" + manifest);
                }
                continue;
            }
            auto * element = mjs_addMaterial(spec.get(), nullptr);
            if (!element || mjs_setName(element->element, material.name.c_str()) != 0) {
                throw std::runtime_error("无法创建视觉材质 '" + material.name +
                    "'，清单：" + manifest);
            }
            for (int i = 0; i < 4; ++i) {
                element->rgba[i] = material.rgba[i];
            }
        }
        auto * world_body = mjs_findBody(spec.get(), "world");
        if (!world_body) {
            throw std::runtime_error("缺少视觉清单对应的 MuJoCo world 刚体：" + manifest);
        }
        for (std::size_t index = 0; index < visuals.meshes.size(); ++index) {
            const auto & mesh = visuals.meshes[index];
            if (mjs_findElement(spec.get(), mjOBJ_MESH, mesh.name.c_str())) {
                throw std::runtime_error("视觉网格名称与现有网格冲突：'" +
                    mesh.name + "'，清单：" + manifest);
            }
            if (mjs_findElement(spec.get(), mjOBJ_GEOM, mesh.name.c_str())) {
                throw std::runtime_error("视觉几何体名称与现有几何体冲突：'" +
                    mesh.name + "'，清单：" + manifest);
            }
            auto * asset = mjs_addMesh(spec.get(), nullptr);
            if (!asset || mjs_setName(asset->element, mesh.name.c_str()) != 0) {
                throw std::runtime_error("无法创建视觉网格 '" + mesh.name +
                    "'，清单：" + manifest);
            }
            mjs_setString(asset->file, visual_files[index].c_str());
            asset->inertia = mjMESH_INERTIA_SHELL;
            auto * geom = mjs_addGeom(world_body, nullptr);
            if (!geom || mjs_setName(geom->element, mesh.name.c_str()) != 0) {
                throw std::runtime_error("无法创建视觉几何体 '" + mesh.name +
                    "'，清单：" + manifest);
            }
            geom->type = mjGEOM_MESH;
            mjs_setString(geom->meshname, mesh.name.c_str());
            for (int i = 0; i < 3; ++i) {
                geom->pos[i] = mesh.pos[i];
            }
            for (int i = 0; i < 4; ++i) {
                geom->quat[i] = mesh.quat[i];
                geom->rgba[i] = mesh.rgba[i];
            }
            mjs_setString(geom->material, mesh.material.c_str());
            geom->group = visual_group;
            geom->contype = geom->conaffinity = 0;
            geom->mass = geom->density = 0.0;
        }
    }
    for (auto * element = mjs_firstElement(spec.get(), mjOBJ_MESH); element;
         element = mjs_nextElement(spec.get(), element)) {
        // A visual surface, including a cut through a shell, need not enclose volume.
        mjs_asMesh(element)->inertia = mjMESH_INERTIA_SHELL;
    }
    for (auto * element = mjs_firstElement(spec.get(), mjOBJ_GEOM); element;
         element = mjs_nextElement(spec.get(), element)) {
        auto * geom = mjs_asGeom(element);
        const auto * parent = mjs_getParent(element);
        std::string name;
        if (parent) {
            const auto * name_ptr = mjs_getName(parent->element);
            if (name_ptr) {
                name = mjs_getString(name_ptr);
            }
        }
        const bool in_world = name == "world";
        if (geom->type == mjGEOM_MESH) {
            if (in_world) {
                // Field visuals keep visual.xml material/rgba and baked coordinates.
                geom->group = visual_group;
                geom->contype = geom->conaffinity = 0;
                geom->mass = geom->density = 0.0;
            } else {
                style_visual(*geom);
            }
        } else if (in_world) {
            if (visuals.empty()) {
                if (geom->type == mjGEOM_PLANE) {
                    style_ground(*spec, *geom);
                }
                // Otherwise static scene geometry keeps its scene material and group 0.
            } else {
                // With field visuals, scene geoms are collision proxies hidden in visual mode.
                geom->group = collision_group;
            }
        } else {
            geom->group = collision_group;
            geom->rgba[0] = 0.20f;
            geom->rgba[1] = 0.76f;
            geom->rgba[2] = 0.80f;
            geom->rgba[3] = 0.80f;
        }
    }
    ModelPtr model(mj_compile(spec.get(), meshes.vfs()), mj_deleteModel);
    if (!model) {
        throw std::runtime_error(mjs_getError(spec.get()));
    }
    if (!model->nmesh) {
        throw std::runtime_error("视图模型中不含 R2 视觉网格");
    }
    model->vis.global.fovy = 45.0f;
    // Keep the fixed-camera near plane well below the camera-to-body clearance.
    model->vis.map.znear = 0.001f;
    model->vis.scale.contactwidth = 0.12f;
    model->vis.scale.contactheight = 0.05f;
    return model;
}

}  // namespace engibot_mujoco
