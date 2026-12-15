#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>
#include <tinyxml2.h>

#include "snapshot.hpp"
#include "viewer_model.hpp"

namespace engibot_mujoco
{
namespace
{

using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

std::string description(const std::string & file)
{
    std::ifstream stream(std::string(TEST_URDF_DIR) + "/" + file);
    return {std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
}

TEST(Viewer, BinaryStlLimits)
{
    using Sizes = std::vector<std::uint32_t>;
    EXPECT_THROW(stl_part_sizes(0), std::runtime_error);
    EXPECT_EQ(stl_part_sizes(1), Sizes{1});
    EXPECT_EQ(stl_part_sizes(199999), Sizes{199999});
    EXPECT_EQ(stl_part_sizes(200000), Sizes{200000});
    EXPECT_EQ(stl_part_sizes(200001), (Sizes{100001, 100000}));
    EXPECT_EQ(stl_part_sizes(388396), (Sizes{194198, 194198}));
    EXPECT_EQ(stl_part_sizes(400000), (Sizes{200000, 200000}));
    EXPECT_EQ(stl_part_sizes(400001), (Sizes{133334, 133334, 133333}));
}

TEST(Viewer, OriginalStlRecordsInMemory)
{
    const std::filesystem::path share =
        ament_index_cpp::get_package_share_directory("engibot_description");
    const auto directory = share / "meshes/0920_r2";
    const std::string uri = "package://engibot_description/meshes/0920_r2/";
    ViewerMeshes meshes;
    const auto & small = meshes.files(uri + "link_3.stl");
    ASSERT_EQ(small.size(), 1u);
    EXPECT_EQ(small.front(), (directory / "link_3.stl").string());
    const auto & parts = meshes.files(uri + "dummy_link.stl");
    ASSERT_EQ(parts.size(), 2u);
    EXPECT_EQ(&parts, &meshes.files(uri + "dummy_link.stl"));

    std::ifstream original(directory / "dummy_link.stl", std::ios::binary);
    char header[84];
    ASSERT_TRUE(original.read(header, sizeof(header)));
    std::vector<char> records(194198 * 50);
    for (const auto & part : parts) {
        char error[512]{};
        std::unique_ptr<mjResource, decltype(&mju_closeResource)> resource(
            mju_openResource(nullptr, part.c_str(), meshes.vfs(), error, sizeof(error)),
            mju_closeResource);
        ASSERT_TRUE(resource) << error;
        const void * buffer = nullptr;
        const auto size = mju_readResource(resource.get(), &buffer);
        ASSERT_EQ(size, 84 + 194198 * 50);
        const auto * bytes = static_cast<const unsigned char *>(buffer);
        EXPECT_EQ(std::memcmp(bytes, header, 80), 0);
        for (int i = 0; i < 4; ++i) {
            EXPECT_EQ(bytes[80 + i], (194198u >> (8 * i)) & 0xff);
        }
        ASSERT_TRUE(original.read(records.data(), records.size()));
        EXPECT_EQ(std::memcmp(bytes + 84, records.data(), records.size()), 0);
    }
    EXPECT_EQ(original.peek(), std::char_traits<char>::eof());
}

void visual_pose(const mjModel & view, int geom, mjtNum pos[3], mjtNum quat[4])
{
    // Undo the SDK's centering/principal-axis transform to recover URDF origin.
    const int mesh = view.geom_dataid[geom];
    mjtNum inverse[3], inverse_quat[4];
    mju_negPose(inverse, inverse_quat, view.mesh_pos + 3 * mesh, view.mesh_quat + 4 * mesh);
    mju_mulPose(pos, quat, view.geom_pos + 3 * geom, view.geom_quat + 4 * geom,
        inverse, inverse_quat);
}

TEST(Viewer, SplitVisualKeepsLocalPoseAndScale)
{
    // Exercise a non-identity origin and scale on a private test copy. Both
    // parts must recover the same URDF pose despite separate mesh centering.
    tinyxml2::XMLDocument robot;
    ASSERT_EQ(robot.Parse(description("robot.urdf").c_str()), tinyxml2::XML_SUCCESS);
    auto * link = robot.RootElement()->FirstChildElement("link");
    while (link && !link->Attribute("name", "dummy_link")) {
        link = link->NextSiblingElement("link");
    }
    ASSERT_NE(link, nullptr);
    auto * visual = link->FirstChildElement("visual");
    visual->FirstChildElement("origin")->SetAttribute("xyz", "0.1 -0.2 0.3");
    visual->FirstChildElement("origin")->SetAttribute("rpy", "0 0 0.6");
    visual->FirstChildElement("geometry")->FirstChildElement("mesh")->SetAttribute(
        "scale", "0.75 0.75 0.75");
    tinyxml2::XMLPrinter xml;
    robot.Print(&xml);
    auto view = make_viewer_model(xml.CStr(), "dummy_link");
    const int chassis = mj_name2id(view.get(), mjOBJ_BODY, "dummy_link");
    int parts = 0;
    for (int geom = 0; geom < view->ngeom; ++geom) {
        if (view->geom_bodyid[geom] != chassis || view->geom_type[geom] != mjGEOM_MESH) {
            continue;
        }
        ++parts;
        const int mesh = view->geom_dataid[geom];
        mjtNum pos[3], quat[4];
        visual_pose(*view, geom, pos, quat);
        const mjtNum expected[] = {0.1, -0.2, 0.3};
        EXPECT_NEAR(mju_dist3(pos, expected), 0.0, 1e-8);
        EXPECT_NEAR(std::abs(quat[0]), std::cos(0.3), 1e-8);
        EXPECT_NEAR(quat[3] / quat[0], std::tan(0.3), 1e-8);
        for (int i = 0; i < 3; ++i) {
            EXPECT_DOUBLE_EQ(view->mesh_scale[3 * mesh + i], 0.75);
        }
    }
    EXPECT_EQ(parts, 2);
}

void check_geometry(const mjModel & physics, const mjModel & view, bool mobile)
{
    ASSERT_EQ(physics.nmesh, 0);
    ASSERT_EQ(physics.ngeom, mobile ? 20 : 9);
    // Ten source STLs and sixteen visuals become eleven assets and seventeen
    // geoms in the viewer. The fixed arm has no oversized STL.
    ASSERT_EQ(view.nmesh, mobile ? 11 : 7);
    EXPECT_EQ(view.nmeshface, mobile ? 1108818 : 630298);
    ASSERT_EQ(view.ngeom, physics.ngeom + (mobile ? 17 : 7));
    ASSERT_EQ(physics.nbody, view.nbody);
    ASSERT_EQ(physics.nq, view.nq);
    ASSERT_EQ(physics.nv, view.nv);
    EXPECT_EQ(make_snapshot(physics).layout, make_snapshot(view).layout);
    EXPECT_DOUBLE_EQ(physics.opt.timestep, 0.001);
    EXPECT_DOUBLE_EQ(view.opt.timestep, physics.opt.timestep);
    EXPECT_TRUE(std::equal(physics.qpos0, physics.qpos0 + physics.nq, view.qpos0));
    if (mobile) {
        EXPECT_NEAR(mj_getTotalmass(&physics), 27.781566479, 1e-8);
    }
    for (int body = 0; body < physics.nbody; ++body) {
        EXPECT_NEAR(physics.body_mass[body], view.body_mass[body], 1e-12);
        for (int i = 0; i < 3; ++i) {
            EXPECT_NEAR(physics.body_inertia[3 * body + i], view.body_inertia[3 * body + i], 1e-12);
        }
    }

    int proxy = 0;
    int chassis_faces = 0;
    std::vector<int> instances(view.nmesh);
    for (int geom = 0; geom < view.ngeom; ++geom) {
        if (view.geom_type[geom] != mjGEOM_MESH) {
            ASSERT_LT(proxy, physics.ngeom);
            EXPECT_EQ(view.geom_group[geom], view.geom_type[geom] == mjGEOM_PLANE ? 0 : collision_group);
            EXPECT_EQ(physics.geom_type[proxy], view.geom_type[geom]);
            EXPECT_EQ(physics.geom_bodyid[proxy], view.geom_bodyid[geom]);
            EXPECT_EQ(physics.geom_contype[proxy], view.geom_contype[geom]);
            EXPECT_EQ(physics.geom_conaffinity[proxy], view.geom_conaffinity[geom]);
            for (int i = 0; i < 3; ++i) {
                EXPECT_DOUBLE_EQ(physics.geom_size[3 * proxy + i], view.geom_size[3 * geom + i]);
                EXPECT_DOUBLE_EQ(physics.geom_pos[3 * proxy + i], view.geom_pos[3 * geom + i]);
            }
            ++proxy;
            continue;
        }
        EXPECT_EQ(view.geom_group[geom], visual_group);
        EXPECT_EQ(view.geom_contype[geom], 0);
        EXPECT_EQ(view.geom_conaffinity[geom], 0);
        const int mesh = view.geom_dataid[geom];
        ASSERT_GE(mesh, 0);
        ASSERT_LT(mesh, view.nmesh);
        ++instances[mesh];
        mjtNum pos[3], quat[4];
        visual_pose(view, geom, pos, quat);
        const std::string body = mj_id2name(&view, mjOBJ_BODY, view.geom_bodyid[geom]);
        if (body == "dummy_link") {
            const std::string name = mj_id2name(&view, mjOBJ_MESH, mesh);
            EXPECT_TRUE(name == "dummy_link__part_0" || name == "dummy_link__part_1");
            EXPECT_EQ(view.mesh_facenum[mesh], 194198);
            chassis_faces += view.mesh_facenum[mesh];
            EXPECT_FLOAT_EQ(view.geom_rgba[4 * geom], 0.28f);
            EXPECT_FLOAT_EQ(view.geom_rgba[4 * geom + 1], 0.44f);
            EXPECT_FLOAT_EQ(view.geom_rgba[4 * geom + 2], 0.57f);
        }
        const bool rear = body.find("rear_") == 0;
        EXPECT_NEAR(mju_norm3(pos), 0.0, 1e-8) << body;
        EXPECT_NEAR(std::abs(quat[rear ? 3 : 0]), 1.0, 1e-8) << body;
    }
    EXPECT_EQ(proxy, physics.ngeom);
    EXPECT_EQ(chassis_faces, mobile ? 388396 : 0);
    for (int mesh = 0; mesh < view.nmesh; ++mesh) {
        const std::string name = mj_id2name(&view, mjOBJ_MESH, mesh);
        EXPECT_EQ(instances[mesh], name == "wheel" || name == "steer" ? 4 : 1) << name;
        EXPECT_LE(view.mesh_facenum[mesh], 200000);
        for (int i = 0; i < 3; ++i) {
            EXPECT_DOUBLE_EQ(view.mesh_scale[3 * mesh + i], 1.0) << name;
        }
    }
}

void check_scene(const mjModel & model, mjData & data, bool mobile)
{
    mjvScene scene{};
    mjv_defaultScene(&scene);
    mjv_makeScene(&model, &scene, 512);
    mjvCamera camera{};
    mjv_defaultFreeCamera(&model, &camera);
    mjvOption options{};
    mjv_defaultOption(&options);
    for (const bool visual : {true, false}) {
        options.geomgroup[visual_group] = visual;
        options.geomgroup[collision_group] = !visual;
        options.flags[mjVIS_CONTACTPOINT] = false;
        mjv_updateScene(&model, &data, &options, nullptr, &camera, mjCAT_ALL, &scene);
        int count = 0;
        int planes = 0;
        for (int i = 0; i < scene.ngeom; ++i) {
            const auto & geom = scene.geoms[i];
            if (geom.objtype != mjOBJ_GEOM) {
                continue;
            }
            if (geom.type == mjGEOM_PLANE) {
                ++planes;
                EXPECT_GE(geom.matid, 0);
            } else {
                ++count;
                EXPECT_EQ(geom.type == mjGEOM_MESH, visual);
            }
        }
        EXPECT_EQ(planes, mobile ? 1 : 0);
        EXPECT_EQ(count, visual ? (mobile ? 17 : 7) : (mobile ? 19 : 9));
        const int without_contacts = scene.ngeom;
        options.flags[mjVIS_CONTACTPOINT] = true;
        mjv_updateScene(&model, &data, &options, nullptr, &camera, mjCAT_ALL, &scene);
        EXPECT_EQ(scene.ngeom, without_contacts + data.ncon);
    }
    mjv_freeScene(&scene);
}

void check_viewer(bool mobile)
{
    const auto xml = description(mobile ? "robot.urdf" : "arm.urdf");
    const std::string chassis = mobile ? "dummy_link" : "";
    auto spec = parse_model(xml, chassis);
    auto physics = compile_model(*spec);
    auto view = make_viewer_model(xml, chassis);
    ASSERT_NO_FATAL_FAILURE(check_geometry(*physics, *view, mobile));
    DataPtr source(mj_makeData(physics.get()), mj_deleteData);
    DataPtr frame(mj_makeData(view.get()), mj_deleteData);
    ASSERT_TRUE(source);
    ASSERT_TRUE(frame);

    source->time = 1.25;
    for (int joint = 0; joint < physics->njnt; ++joint) {
        const int qpos = physics->jnt_qposadr[joint];
        if (physics->jnt_type[joint] == mjJNT_FREE) {
            EXPECT_NEAR(source->qpos[qpos + 2], 0.12738268941546586, 1e-12);
            source->qpos[qpos] = 0.65;
            source->qpos[qpos + 1] = -0.24;
            source->qpos[qpos + 2] -= 0.001;  // Produce wheel contacts without a time step.
            source->qpos[qpos + 3] = std::cos(0.2);
            source->qpos[qpos + 6] = std::sin(0.2);
        } else {
            source->qpos[qpos] = 0.01 * joint;
        }
        source->qvel[physics->jnt_dofadr[joint]] = -0.1 * joint;
    }
    mj_fwdPosition(physics.get(), source.get());
    auto snapshot = make_snapshot(*physics);
    capture_snapshot(*physics, *source, snapshot);
    const auto expected = make_snapshot(*view);
    ASSERT_TRUE(apply_snapshot(*view, *frame, expected, snapshot));
    EXPECT_DOUBLE_EQ(frame->time, source->time);
    EXPECT_TRUE(std::equal(source->qpos, source->qpos + physics->nq, frame->qpos));
    EXPECT_TRUE(std::equal(source->qvel, source->qvel + physics->nv, frame->qvel));
    for (int i = 0; i < physics->nbody * 3; ++i) {
        EXPECT_NEAR(frame->xpos[i], source->xpos[i], 1e-10);
    }
    for (int i = 0; i < physics->nbody * 9; ++i) {
        EXPECT_NEAR(frame->xmat[i], source->xmat[i], 1e-10);
    }
    if (mobile) {
        EXPECT_GT(source->ncon, 0);
    }
    ASSERT_EQ(frame->ncon, source->ncon);
    for (int i = 0; i < source->ncon; ++i) {
        const auto * pos = source->contact[i].pos;
        EXPECT_TRUE(std::any_of(frame->contact, frame->contact + frame->ncon,
            [pos](const mjContact & contact) { return mju_dist3(pos, contact.pos) < 1e-8; }));
    }
    check_scene(*view, *frame, mobile);
    auto after = make_snapshot(*physics);
    capture_snapshot(*physics, *source, after);
    EXPECT_EQ(after.data, snapshot.data);
    snapshot.layout.dim.front().label += "wrong-order";
    EXPECT_FALSE(apply_snapshot(*view, *frame, expected, snapshot));
    snapshot.layout = expected.layout;
    snapshot.data.pop_back();
    EXPECT_FALSE(apply_snapshot(*view, *frame, expected, snapshot));
}

TEST(Viewer, RobotMeshesContactsAndState) { check_viewer(true); }
TEST(Viewer, FixedArmMeshesAndState) { check_viewer(false); }

}  // namespace
}  // namespace engibot_mujoco
