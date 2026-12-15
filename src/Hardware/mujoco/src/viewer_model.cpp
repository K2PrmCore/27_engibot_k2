#include "viewer_model.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string_view>
#include <utility>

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

}  // namespace

std::vector<std::uint32_t> stl_part_sizes(std::uint32_t faces)
{
    if (!faces) {
        throw std::runtime_error("Empty binary STL");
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
        throw std::runtime_error("Unsupported R2 mesh URI: " + uri);
    }
    const std::filesystem::path share =
        ament_index_cpp::get_package_share_directory("engibot_description");
    const auto file = share / uri.substr(prefix.size());
    if (!std::filesystem::is_regular_file(file)) {
        throw std::runtime_error("Missing installed R2 mesh: " + file.string());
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
        throw std::runtime_error("Cannot read STL header: " + file.string());
    }
    std::uint32_t faces = 0;
    for (int i = 0; i < 4; ++i) {
        faces |= std::uint32_t(static_cast<unsigned char>(buffer[80 + i])) << (8 * i);
    }
    if (bytes != stl_header_bytes + faces * stl_face_bytes) {
        throw std::runtime_error("Invalid binary STL size: " + file.string());
    }
    std::vector<std::string> parts;
    for (const auto size : stl_part_sizes(faces)) {
        const auto name = file.stem().string() + std::string(part_suffix) +
            std::to_string(parts.size()) + ".stl";
        buffer.resize(stl_header_bytes + size * stl_face_bytes);
        for (int i = 0; i < 4; ++i) {
            buffer[80 + i] = static_cast<char>((size >> (8 * i)) & 0xff);
        }
        if (!stream.read(buffer.data() + stl_header_bytes, size * stl_face_bytes) ||
            mj_addBufferVFS(&vfs_, name.c_str(), buffer.data(), static_cast<int>(buffer.size()))) {
            throw std::runtime_error("Cannot load STL part " + name + " from " + file.string());
        }
        parts.push_back(name);
    }
    return files_.emplace(uri, std::move(parts)).first->second;
}

ModelPtr make_viewer_model(const std::string & xml, const std::string & chassis_link)
{
    tinyxml2::XMLDocument urdf;
    urdf.Parse(xml.c_str());
    auto * robot = urdf.FirstChildElement("robot");
    auto * mujoco = robot ? robot->FirstChildElement("mujoco") : nullptr;
    auto * compiler = mujoco ? mujoco->FirstChildElement("compiler") : nullptr;
    if (!compiler) {
        throw std::runtime_error("Missing MuJoCo compiler options in robot_description");
    }
    // Override the viewer copy BEFORE parsing. The SDK imports visual origins,
    // rotations and scale, sharing one mesh per (file, scale).
    compiler->SetAttribute("discardvisual", "false");
    compiler->SetAttribute("strippath", "false");
    ViewerMeshes meshes;
    resolve_meshes(*robot, meshes);
    tinyxml2::XMLPrinter printer;
    urdf.Print(&printer);
    auto spec = parse_model(printer.CStr(), chassis_link);
    spec->compiler.usethread = false;
    for (auto * element = mjs_firstElement(spec.get(), mjOBJ_MESH); element;
         element = mjs_nextElement(spec.get(), element)) {
        // A visual surface, including a cut through a shell, need not enclose volume.
        mjs_asMesh(element)->inertia = mjMESH_INERTIA_SHELL;
    }
    for (auto * element = mjs_firstElement(spec.get(), mjOBJ_GEOM); element;
         element = mjs_nextElement(spec.get(), element)) {
        auto * geom = mjs_asGeom(element);
        if (geom->type == mjGEOM_MESH) {
            style_visual(*geom);
        } else if (geom->type == mjGEOM_PLANE) {
            style_ground(*spec, *geom);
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
        throw std::runtime_error("No R2 visuals in viewer model");
    }
    model->vis.global.fovy = 45.0f;
    model->vis.scale.contactwidth = 0.12f;
    model->vis.scale.contactheight = 0.05f;
    return model;
}

}  // namespace engibot_mujoco
