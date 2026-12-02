// SPDX-License-Identifier: GPL-3.0-or-later
#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "aabox.h"
#include "coltype.h"
#include "connect.h"
#include "control.h"
#include "crc.h"
#include "combatchunkid.h"
#include "headless_collision.h"
#include "headless_join.h"
#include "headless_player_session.h"
#include "headless_simulation.h"
#include "netutil.h"
#include "networkobject.h"
#include "obbox.h"
#include "packetmgr.h"
#include "playertype.h"
#include "quat.h"
#include "rbodylatency.h"
#include "w3d_file.h"

namespace {

namespace fs = std::filesystem;
using namespace std::chrono_literals;

void Check(bool condition, const std::string &message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

class TestDirectory {
public:
    TestDirectory()
    {
        std::string pattern = (fs::temp_directory_path() / "renegade-fds-test-XXXXXX").string();
        Check(mkdtemp(pattern.data()) != nullptr, "Could not create test directory");
        Path = pattern;
    }

    ~TestDirectory()
    {
        std::error_code error;
        fs::remove_all(Path, error);
    }

    fs::path Path;
};

void Write_U32(std::ostream &out, uint32 number)
{
    for (int shift = 0; shift < 32; shift += 8) {
        out.put(static_cast<char>(number >> shift));
    }
}

std::string Chunk(uint32 id, const std::string &payload, bool children = true)
{
    std::ostringstream out;
    Write_U32(out, id);
    Write_U32(out, static_cast<uint32>(payload.size()) | (children ? 0x80000000u : 0));
    return out.str() + payload;
}

template<class T> std::string Bytes(const T &value)
{
    return std::string(reinterpret_cast<const char *>(&value), sizeof(value));
}

template<class T> std::string Micro(uint8 id, const T &value)
{
    return Bytes(id) + Bytes(static_cast<uint8>(sizeof(value))) + Bytes(value);
}

std::string Tree_Node(float x, float extent, uint32 children)
{
    const std::array<float, 6> box{x, 0, 0, extent, extent, extent};
    const auto variables = Bytes(uint8{0}) + Bytes(uint8{28}) + Bytes(box) + Bytes(children);
    return Chunk(0x101, Chunk(0x104, variables, false) + Chunk(0x103, "", false));
}

std::string Static_Data(uint32 last_link = 2, float world_extent = 20, bool with_buildings = false)
{
    const auto tree = Chunk(1, Bytes(uint32{0x10000}), false) + Tree_Node(0, world_extent, 3) +
        Tree_Node(6, 3, 0) + Tree_Node(-6, 3, 0);
    auto linked_object = [](uint32 node, uint32 id, const Vector3 &position, const auto &asset,
                             uint32 factory = 0x20002, sint32 definition = 0) {
        const std::array<float, 12> transform{1, 0, 0, position.X, 0, 1, 0, position.Y, 0, 0, 1, position.Z};
        const auto vars = Chunk(0x660055, Micro(3, uint32{15}) + Micro(6, definition) + Micro(7, id), false);
        const auto model = Chunk(0x660056, Chunk(CHUNKID_WW3D_BEGIN,
            Chunk(0x555040, Micro(1, asset) + Micro(2, transform), false)));
        return Chunk(0x770101, Chunk(factory, Chunk(0x00100101, vars + model))) +
            Chunk(0x770102, Chunk(0x200, Bytes(node), false));
    };
    auto objects = linked_object(1, 30, {6, 0, 0}, "TESTMESH") +
        linked_object(1, 31, {6, 0, 0}, "TESTMESH") + linked_object(last_link, 32, {-6, 0, 0}, "TESTMESH");
    if (with_buildings) {
        objects += linked_object(2, 33, {-4, 2, 1.62f}, "PLANT^WALL") +
            linked_object(2, 34, {-6, 0.8f, 1.62f}, "BASE_MCT", 0x20a03, 702);
    }
    return Chunk(CHUNKID_WWPHYS_BEGIN, Chunk(0x04433220, Chunk(0x4500, Chunk(0x104, tree)))) +
        Chunk(CHUNKID_WWPHYS_BEGIN + 1, Chunk(0x06090609, Chunk(0x770100, objects)));
}

std::string Collision_Data(uint32 last_vertex = 2, bool with_vehicle = false, bool with_turret = false,
    bool with_suspension = false, bool open_road = false)
{
    W3dMeshHeader3Struct mesh{};
    mesh.Attributes = W3D_MESH_FLAG_COLLISION_TYPE_PHYSICAL | W3D_MESH_FLAG_COLLISION_TYPE_PROJECTILE;
    std::strcpy(mesh.ContainerName, "testmesh");
    std::strcpy(mesh.MeshName, "terrain");
    mesh.NumVertices = 3;
    mesh.NumTris = 1;
    const W3dVectorStruct vertices[]{{-2, 0, 0}, {2, 0, 0}, {0, 3, 0}};
    const W3dTriStruct triangle{{0, 1, last_vertex}, SURFACE_TYPE_DIRT, {0, 0, 1}, 0};

    auto box = [](const char *name, uint32 attributes, W3dVectorStruct center, W3dVectorStruct extent) {
        W3dBoxStruct shape{};
        std::strcpy(shape.Name, name);
        shape.Attributes = attributes;
        shape.Center = center;
        shape.Extent = extent;
        return Chunk(W3D_CHUNK_BOX, Bytes(shape), false);
    };

    W3dHierarchyStruct hierarchy{};
    hierarchy.Version = W3D_MAKE_VERSION(4, 1);
    hierarchy.NumPivots = 2;
    std::strcpy(hierarchy.Name, "fixture_pivots");
    W3dPivotStruct pivots[2]{};
    pivots[0].ParentIdx = 0xffffffffu;
    pivots[1].Translation.Z = 1.5f;
    pivots[1].Rotation.Q[2] = std::sqrt(0.5f);
    pivots[1].Rotation.Q[3] = std::sqrt(0.5f);

    W3dHLodHeaderStruct hlod{};
    hlod.LodCount = 2;
    std::strcpy(hlod.Name, "testmesh");
    std::strcpy(hlod.HierarchyName, "fixture_pivots");
    W3dEmitterHeaderStruct emitter{};
    std::strcpy(emitter.Name, "testmesh.smoke");
    W3dHModelHeaderStruct hmodel{};
    hmodel.Version = W3D_MAKE_VERSION(4, 1);
    hmodel.NumConnections = 1;
    std::strcpy(hmodel.Name, "legacy");
    std::strcpy(hmodel.HierarchyName, "fixture_pivots");
    W3dHModelNodeStruct hmodel_node{};
    std::strcpy(hmodel_node.RenderObjName, "cover");
    auto part = [](const char *name, uint32 bone) {
        W3dHLodSubObjectStruct object{};
        object.BoneIndex = bone;
        std::strcpy(object.Name, name);
        return Chunk(W3D_CHUNK_HLOD_SUB_OBJECT, Bytes(object), false);
    };
    auto parts = [](uint32 id, uint32 count, const std::string &objects) {
        return Chunk(id, Chunk(W3D_CHUNK_HLOD_SUB_OBJECT_ARRAY_HEADER,
            Bytes(W3dHLodArrayHeaderStruct{count, 0}), false) + objects);
    };
    auto aggregates = part("testmesh.camera", 1) + part("testmesh.smoke", 1) +
        part("testmesh.wall", 0) + part("testmesh.bulletwall", 0);
    std::string vehicle_geometry;
    if (with_vehicle) {
        W3dHLodHeaderStruct car{};
        car.LodCount = 1;
        std::strcpy(car.Name, "TEST_CAR");
        std::string weapon_hierarchy;
        if (with_turret || with_suspension) {
            std::strcpy(car.HierarchyName, "fixture_weapon");
            W3dHierarchyStruct joints{};
            joints.Version = W3D_MAKE_VERSION(4, 1);
            joints.NumPivots = with_suspension ? 14 : 5;
            std::strcpy(joints.Name, car.HierarchyName);
            std::vector<W3dPivotStruct> weapon(joints.NumPivots);
            const auto pivot = [&](std::size_t index, const char *name, uint32 parent, W3dVectorStruct translation) {
                std::strcpy(weapon[index].Name, name);
                weapon[index].ParentIdx = parent;
                weapon[index].Translation = translation;
                weapon[index].Rotation.Q[3] = 1;
            };
            pivot(0, "root", 0xffffffffu, {});
            pivot(1, "turret", 0, {0.2f, 0, 0.8f});
            pivot(2, "barrel", 1, {0.4f, 0.2f, 0});
            pivot(3, "muzzlea0", 2, {0.4f, -0.2f, 0});
            pivot(4, "muzzleb0", 0, {0.7f, -0.8f, 0.6f});
            if (with_suspension) {
                pivot(5, "WheelP01ESL", 0, {0.42f, 0.24f, -0.22f});
                pivot(6, "WheelP02EL", 0, {-0.42f, 0.24f, -0.22f});
                pivot(7, "WheelP03ESR", 0, {0.42f, -0.24f, -0.22f});
                pivot(8, "WheelP04ER", 0, {-0.42f, -0.24f, -0.22f});
                pivot(9, "WheelP05F", 0, {0, 0, -0.9f});
                pivot(10, "WheelC01", 0, {0.42f, 0.24f, -0.47f});
                pivot(11, "WheelC02", 0, {-0.42f, 0.24f, -0.47f});
                pivot(12, "WheelC03", 0, {0.42f, -0.24f, -0.47f});
                pivot(13, "WheelC04", 0, {-0.42f, -0.24f, -0.47f});
            }
            std::string pivot_records;
            for (const auto &entry : weapon) {
                pivot_records += Bytes(entry);
            }
            weapon_hierarchy = Chunk(W3D_CHUNK_HIERARCHY, Chunk(W3D_CHUNK_HIERARCHY_HEADER, Bytes(joints), false) +
                Chunk(W3D_CHUNK_PIVOTS, pivot_records, false));
        }
        if (with_suspension && !open_road) {
            auto road = mesh;
            std::strcpy(road.MeshName, "road");
            road.NumVertices = 4;
            road.NumTris = 2;
            const W3dVectorStruct incline[]{{-2.5f, -1, -0.36f}, {2.5f, -1, 0.54f}, {2.5f, 4, 1.19f}, {-2.5f, 4, 0.29f}};
            const W3dTriStruct triangles[]{{{0, 1, 2}, SURFACE_TYPE_DIRT, {-0.176f, -0.127f, 0.976f}, 0},
                {{0, 2, 3}, SURFACE_TYPE_DIRT, {-0.176f, -0.127f, 0.976f}, 0}};
            vehicle_geometry = Chunk(W3D_CHUNK_MESH, Chunk(W3D_CHUNK_MESH_HEADER3, Bytes(road), false) +
                Chunk(W3D_CHUNK_VERTICES, Bytes(incline), false) + Chunk(W3D_CHUNK_TRIANGLES, Bytes(triangles), false));
        } else {
            vehicle_geometry = box("testmesh.road", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PHYSICAL,
                {0, 0, -0.5f}, {3.5f, 4.0f, 0.5f});
        }
        if (!open_road) {
            vehicle_geometry += box("testmesh.vehicle_wall",
                W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_VEHICLE,
                {1.7f, 2, 0.9f}, {0.1f, 1.2f, 0.9f});
        }
        vehicle_geometry += box("TEST_CAR.WORLDBOX", W3D_BOX_ATTRIBUTE_ORIENTED,
            {0, 0, 0.2f}, {0.55f, 0.28f, 0.45f}) +
            weapon_hierarchy + Chunk(W3D_CHUNK_HLOD, Chunk(W3D_CHUNK_HLOD_HEADER, Bytes(car), false) +
                parts(W3D_CHUNK_HLOD_LOD_ARRAY, 1, part("TEST_CAR.WORLDBOX", 0)));
        aggregates += part("testmesh.road", 0);
        if (!open_road) {
            aggregates += part("testmesh.vehicle_wall", 0);
        }
    }

    return Chunk(W3D_CHUNK_MESH, Chunk(W3D_CHUNK_MESH_HEADER3, Bytes(mesh), false) +
            Chunk(W3D_CHUNK_VERTICES, Bytes(vertices), false) +
            Chunk(W3D_CHUNK_TRIANGLES, Bytes(triangle), false)) +
        box("legacy.cover", W3D_BOX_ATTRIBUTE_ORIENTED | W3D_MESH_FLAG_COLLISION_TYPE_PROJECTILE |
            W3D_MESH_FLAG_COLLISION_TYPE_VEHICLE,
            {0, 0, 0}, {0.25f, 0.75f, 0.25f}) +
        box("testmesh.camera", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_CAMERA,
            {1, 0, 0}, {0.75f, 0.25f, 0.25f}) +
        box("testmesh.low", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PHYSICAL,
            {0, 0, 0}, {2, 2, 1}) +
        box("testmesh.wall", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PHYSICAL,
            {0, 2.8f, 1}, {0.5f, 0.05f, 1}) +
        box("testmesh.bulletwall", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PROJECTILE,
            {-2.8f, 2.35f, 1.62f}, {0.08f, 0.17f, 0.8f}) +
        box("plant^wall", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PROJECTILE,
            {0, 0, 0}, {0.3f, 0.3f, 0.3f}) +
        box("base_mct", W3D_BOX_ATTRIBUTE_ALIGNED | W3D_MESH_FLAG_COLLISION_TYPE_PROJECTILE,
            {0, 0, 0}, {0.3f, 0.3f, 0.3f}) +
        Chunk(W3D_CHUNK_EMITTER, Chunk(W3D_CHUNK_EMITTER_HEADER, Bytes(emitter), false)) +
        Chunk(W3D_CHUNK_HIERARCHY, Chunk(W3D_CHUNK_HIERARCHY_HEADER, Bytes(hierarchy), false) +
            Chunk(W3D_CHUNK_PIVOTS, Bytes(pivots), false)) +
        Chunk(W3D_CHUNK_HMODEL, Chunk(W3D_CHUNK_HMODEL_HEADER, Bytes(hmodel), false) +
            Chunk(W3D_CHUNK_COLLISION_NODE, Bytes(hmodel_node), false)) +
        Chunk(W3D_CHUNK_HLOD, Chunk(W3D_CHUNK_HLOD_HEADER, Bytes(hlod), false) +
            parts(W3D_CHUNK_HLOD_LOD_ARRAY, 1, part("testmesh.low", 0)) +
            parts(W3D_CHUNK_HLOD_LOD_ARRAY, 2, part("testmesh.terrain", 0) + part("legacy", 1)) +
            parts(W3D_CHUNK_HLOD_AGGREGATE_ARRAY, with_vehicle ? (open_road ? 5 : 6) : 4, aggregates)) + vehicle_geometry;
}

enum class VehicleFixture {
    None, Ground, Traffic, Flight, AuthoredFlight, Defense, BuildingDefense, Suspension, Tracks, GroundImpact, AlliedImpact
};

std::string Dynamic_Data(float spawn_y = 2, bool with_buildings = false, float gdi_spawn_x = 6,
    VehicleFixture vehicle_fixture = VehicleFixture::None, bool weapon_angles = false, float impact_offset = 0)
{
    auto spawner = [](sint32 id, sint32 definition, float x, float y) {
        const std::array<float, 12> transform{1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, 3};
        return Chunk(1014991133, Chunk(1014991054,
            Micro(1, id) + Micro(2, transform) + Micro(3, definition) + Micro(6, uint8{1}), false));
    };
    const bool aircraft = vehicle_fixture == VehicleFixture::Flight || vehicle_fixture == VehicleFixture::AuthoredFlight;
    const bool ground_impact = vehicle_fixture == VehicleFixture::GroundImpact;
    const bool solitary_vehicle = vehicle_fixture == VehicleFixture::Ground || aircraft ||
        vehicle_fixture == VehicleFixture::Suspension || vehicle_fixture == VehicleFixture::Tracks || ground_impact;
    const bool building_defense = vehicle_fixture == VehicleFixture::BuildingDefense;
    const float nod_spawn_x = vehicle_fixture == VehicleFixture::AlliedImpact ? -5.0f : -6.0f;
    const auto spawners = Chunk(916991657, spawner(10, 100, nod_spawn_x,
        building_defense ? 2 : (solitary_vehicle ? 1.15f : spawn_y)) +
        spawner(20, 200, gdi_spawn_x, spawn_y));
    auto building = [](sint32 preset, sint32 id, std::array<float, 3> position, float health,
                        sint32 team = PLAYERTYPE_GDI, uint32 observer = 0, bool powered = false) {
        const std::array<float, 4> sphere{position[0], position[1], position[2], 5.0f};
        const auto defense = Chunk(914991020, Micro(3, health) + Micro(4, health) + Micro(5, uint32{17}) +
            Micro(6, 5.0f) + Micro(8, uint32{23}) + Micro(13, 1.0f) + Micro(14, 10.0f), false);
        return Chunk(observer ? CHUNKID_GAME_OBJECT_BUILDING : CHUNKID_GAME_OBJECT_POWERPLANT, Chunk(0x00100101,
            Chunk(207011121, Micro(1, position) + Micro(2, uint8{powered}) + Micro(3, sphere), false) +
            Chunk(207011120, Chunk(207011214, Micro(1, team), false) +
                Chunk(910991407, Micro(2, preset) + Micro(3, id), false) + defense +
                (observer ? Chunk(627001123, Micro(2, observer), false) : ""))));
    };
    const auto buildings = building_defense ?
        building(300, 42, {-4, 2, 1.62f}, 10, PLAYERTYPE_NOD, 0, true) +
            building(301, 43, {-19, 3.8f, -43}, 80, PLAYERTYPE_NOD, 74, true) :
        with_buildings ?
        building(300, 42, {-4, 2, 1.62f}, 30) + building(301, 43, {-6, 0.8f, 1.62f}, 80) :
        building(300, 42, {5, 1, 2}, 0);
    std::string vehicles;
    std::string physics;
    const bool defense = vehicle_fixture == VehicleFixture::Defense;
    const auto place_vehicle = [&](uint32 pointer, sint32 preset, float x, bool scripted = false, float y = 2) {
        const auto saved_weapon = weapon_angles ?
            Chunk(923991633, Micro(5, 0.05f) + Micro(6, -0.08f), false) +
                Chunk(418001842, Micro(1, std::array<float, 3>{0, 2, 1}), false) : "";
        vehicles += Chunk(CHUNKID_GAME_OBJECT_VEHICLE, Chunk(0x00100101,
            Chunk(910991407, Micro(2, preset), false) +
            Chunk(207011214, Micro(1, sint32{defense ? PLAYERTYPE_NOD : PLAYERTYPE_NEUTRAL}), false) +
            Chunk(910991146, Micro(10, pointer), false) +
            (scripted ? Chunk(627001123, Micro(2, uint32{73}), false) : "") +
            Chunk(914991020, Micro(3, 125.0f) + Micro(4, 125.0f) + Micro(5, sint32{17}) +
                Micro(6, 50.0f) + Micro(7, 50.0f) + Micro(8, sint32{23}) +
                Micro(13, 0.5f) + Micro(14, 15.0f), false) + saved_weapon));
        const std::array<float, 12> transform{1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, preset == 311 ? 0.33f : 0.25f};
        const sint32 physics_preset = preset == 311 ? (vehicle_fixture == VehicleFixture::AuthoredFlight ? 506 : 503) :
            preset == 313 ? 505 :
            ground_impact ? (pointer == 0x10203040 ? 504 : 507) :
            (vehicle_fixture == VehicleFixture::Suspension ? 504 : 0);
        const auto physical = Chunk(0x00100100, Bytes(pointer + uint32{0x28}), false) + Chunk(0x00100101,
            Chunk(0x00660055, Micro(2, pointer) + Micro(6, physics_preset), false) + Chunk(0x00660056,
                Chunk(0x10000, Chunk(0x00555040, Micro(1, "TEST_CAR") + Micro(2, transform), false))));
        physics += Chunk(0x890101, Chunk(preset == 311 ? 0x2010f : 0x2010a, physical));
    };
    if (defense) {
        place_vehicle(0x10203040, 312, 0.5f, true);
        place_vehicle(0x10203140, 312, -4.25f); // Same preset without the script attached.
    } else if (vehicle_fixture != VehicleFixture::None && !building_defense) {
        const sint32 preset = aircraft ? 311 :
            (vehicle_fixture == VehicleFixture::Tracks ? 313 : 310);
        place_vehicle(0x10203040, preset, -7.02f);
    }
    if (vehicle_fixture == VehicleFixture::Traffic) {
        place_vehicle(0x10203140, 310, -5.0f);
        place_vehicle(0x10203240, 311, -8.85f);
    }
    if (ground_impact) {
        place_vehicle(0x10203140, 310, -5.0f, false, 2 + impact_offset);
    }
    const auto dynamic = physics.empty() ? "" :
        Chunk(CHUNKID_WWPHYS_BEGIN + 0x50, Chunk(0x7001, Chunk(0x890100, physics)));
    const auto objects = Chunk(916991654, Chunk(916991653, buildings + vehicles));
    std::string scripts;
    if (defense || building_defense) {
        const auto parameters = defense ? Micro(1, "M00_Base_Defense") + Micro(2, "1,20.00,1") + Micro(3, uint32{73}) :
            Micro(1, "M00_Nod_Obelisk_CNC") + Micro(2, "0") + Micro(3, uint32{74});
        scripts = Chunk(916991659, Chunk(131001134, Chunk(131001135, parameters, false)));
    }
    return Chunk(1011991649, Chunk(CHUNKID_COMBAT, objects + spawners + scripts) + dynamic);
}

void Check_Box_Sweeps(const HeadlessCollision &collision)
{
    const Vector3 drop(0, 0, -4);
    const Vector3 soldier_extent(0.3f, 0.3f, 0.5f);
    const auto soldier = collision.Sweep_Box(AABoxClass(Vector3(6.5f, 0.125f, 3), soldier_extent),
        drop, COLLISION_TYPE_PHYSICAL);
    Check(soldier && soldier->ObjectIndex == 0 && !soldier->StartsInside &&
        std::abs(soldier->Fraction - 0.625f) < 0.0001f && soldier->Normal == Vector3(0, 0, 1) &&
        soldier->ContactPoint && std::abs(soldier->ContactPoint->Z) < 0.0001f &&
        soldier->Surface == SURFACE_TYPE_DIRT, "Soldier sweep did not return the terrain contact");

    const AABoxClass edge(Vector3(9.125f, 0.5f, 3), Vector3(1.5f, 0.25f, 0.5f));
    Check(!collision.Cast_Ray(edge.Center, edge.Center + drop, COLLISION_TYPE_PHYSICAL) &&
        collision.Sweep_Box(edge, drop, COLLISION_TYPE_PHYSICAL),
        "The full box must reach terrain even when its center ray lies outside the spatial node");
    Check(!collision.Sweep_Box(AABoxClass(Vector3(7.9f, 2, 3), Vector3(0.1f, 0.1f, 0.5f)),
        drop, COLLISION_TYPE_PHYSICAL), "Triangle bounds alone must not block a sweep");

    const AABoxClass touching(Vector3(6, 1, 0.5f), soldier_extent);
    Check(!collision.Sweep_Box(touching, Vector3(0.25f, 0, 0), COLLISION_TYPE_PHYSICAL) &&
        !collision.Sweep_Box(touching, -drop, COLLISION_TYPE_PHYSICAL), "Contact must allow sliding and moving away");
    const auto overlap = collision.Sweep_Box(AABoxClass(Vector3(6, 1, 0.1f), soldier_extent),
        Vector3(0, 0, 0), COLLISION_TYPE_PHYSICAL);
    Check(overlap && overlap->StartsInside && overlap->Fraction == 0 && !overlap->ContactPoint &&
        overlap->Surface == SURFACE_TYPE_DIRT, "Stationary ground penetration was not detected");

    constexpr unsigned vehicle_mask = COLLISION_TYPE_PHYSICAL | COLLISION_TYPE_VEHICLE;
    const auto yaw = Create_Z_Rotation_Matrix3(0.7853981634f);
    const OBBoxClass vehicle(Vector3(6.5f, 2, 1.5f), Vector3(0.5f, 0.2f, 0.25f), yaw);
    const Vector3 drive(0, -4, 0);
    const float expected = (2.0f - 0.25f - vehicle.Project_To_Axis(Vector3(0, 1, 0))) / 4;
    const auto cover = collision.Sweep_Box(vehicle, drive, vehicle_mask);
    Check(cover && !cover->StartsInside && std::abs(cover->Fraction - expected) < 0.0001f &&
        (cover->Normal - Vector3(0, 1, 0)).Length() < 0.0001f && cover->ContactPoint &&
        std::abs(cover->ContactPoint->Y - 0.25f) < 0.0001f,
        "Rotated vehicle sweep did not return a world-space contact on the vehicle collider");
    Check(!collision.Sweep_Box(vehicle, drive, COLLISION_TYPE_PHYSICAL),
        "The physical-only mask must ignore the vehicle collider");

    const OBBoxClass vehicle_drop(Vector3(6.5f, 0.125f, 3), vehicle.Extent, yaw);
    const auto first = collision.Sweep_Box(vehicle_drop, drop, vehicle_mask);
    Check(first && !first->StartsInside && std::abs(first->Fraction - 0.25f) < 0.0001f &&
        first->ContactPoint && std::abs(first->ContactPoint->Z - 1.75f) < 0.0001f,
        "The nearer vehicle collider must stop the sweep before the terrain");

    const OBBoxClass aligned_target(Vector3(7.5f, 0.125f, 3), vehicle.Extent, yaw);
    const auto camera = collision.Sweep_Box(aligned_target, drop, COLLISION_TYPE_CAMERA);
    Check(camera && !camera->StartsInside && camera->ContactPoint &&
        std::abs(camera->ContactPoint->Z - 1.75f) < 0.0001f,
        "The sweep lost the aligned collider offset within its rotated hierarchy");
}

void Check_Soldier_Simulation(const HeadlessCollision &collision)
{
    HeadlessSimulation simulation(collision);
    Check(!simulation.Spawn_Soldier(0, PLAYERTYPE_GDI) && !simulation.Spawn_Soldier(3, PLAYERTYPE_SPECTATOR),
        "Only valid players on a combat team can spawn");
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_GDI) && simulation.Spawn_Soldier(2, PLAYERTYPE_NOD) &&
        !simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "A team spawn should create one soldier per player");
    const auto &gdi = *simulation.Find_Soldier(1);
    const auto &nod = *simulation.Find_Soldier(2);
    Check(gdi.SpawnerId == 20 && gdi.Position.X == 6 && gdi.Grounded &&
        gdi.Position.Z >= 0 && gdi.Position.Z < 0.01f &&
        nod.SpawnerId == 10 && nod.Position.X == -6 && nod.Grounded,
        "Soldiers must start on the ground at their team's saved spawn");

    Check(simulation.Set_Move_Input(1, Vector2(0, 1)) &&
        !simulation.Set_Move_Input(1, Vector2(0, std::numeric_limits<float>::quiet_NaN())) &&
        !simulation.Set_Move_Input(3, Vector2(0, 1)), "Only valid input for a spawned soldier should be accepted");
    const auto spawn_position = gdi.Position;
    simulation.Advance(19ms);
    Check(gdi.Position == spawn_position, "An incomplete tick changed the soldier position");
    simulation.Advance(1ms);
    Check(std::abs(gdi.Position.Y - (spawn_position.Y + 0.08f)) < 0.0001f,
        "A fixed tick did not move the soldier at the configured speed");
    for (int tick = 0; tick < 12; ++tick) {
        simulation.Advance(20ms);
    }
    Check(std::abs(gdi.Position.Y - 2.448f) < 0.002f && gdi.Grounded,
        "The moving soldier penetrated or stopped short of the wall");

    Check(simulation.Set_Move_Input(1, Vector2(1, 1)), "Diagonal input was rejected");
    simulation.Advance(40ms);
    Check(std::abs(gdi.Position.X - (6.0f + std::sqrt(0.5f) * 0.16f)) < 0.001f &&
        std::abs(gdi.Position.Y - 2.448f) < 0.002f && gdi.Grounded,
        "The soldier should slide along the wall at a normalized diagonal speed");

    Check(simulation.Set_Move_Input(2, Vector2(0, -1)), "Nod movement input was rejected");
    simulation.Advance(5s);
    Check(std::abs(nod.Position.Y - 1.6f) < 0.0001f,
        "After a long stall the simulation should catch up by at most five ticks");
    for (int tick = 0; tick < 30; ++tick) {
        simulation.Advance(20ms);
    }
    Check(nod.Position.Y < -0.5f && nod.Position.Z < -0.05f && !nod.Grounded,
        "A soldier who walks off the terrain should fall");

    HeadlessSimulation movement(collision);
    Check(movement.Spawn_Soldier(1, PLAYERTYPE_NOD, {6, 3, 1, 0.5f, 0.25f}),
        "Could not spawn a soldier with authored movement settings");
    const auto &soldier = *movement.Find_Soldier(1);
    using Pace = HeadlessSimulation::SoldierPace;
    movement.Set_Move_Input(1, Vector2(1, 0), Pace::Run);
    movement.Advance(20ms);
    Check(std::abs(soldier.Velocity.X - 6) < 0.0001f, "The soldier ignored the preset run speed");
    movement.Set_Move_Input(1, Vector2(1, 0), Pace::Walk);
    movement.Advance(20ms);
    Check(std::abs(soldier.Velocity.X - 3) < 0.0001f, "Walking did not use the global speed factor");
    movement.Set_Move_Input(1, Vector2(1, 0), Pace::Crouch);
    movement.Advance(20ms);
    Check(std::abs(soldier.Velocity.X - 1.5f) < 0.0001f, "Crouching did not use the global speed factor");
    const auto start = soldier.Position;
    movement.Set_Move_Input(1, Vector2(0, 0), Pace::Run, true);
    movement.Set_Move_Input(1, Vector2(0, 0)); // A newer continuous update must not discard the jump.
    movement.Advance(20ms);
    Check(!soldier.Grounded && soldier.Position.Z > start.Z && std::abs(soldier.Velocity.Z - 3) < 0.0001f,
        "The one-shot jump did not launch the soldier at its preset speed");
    movement.Set_Move_Input(1, Vector2(0, 0), Pace::Run, true);
    for (int tick = 0; tick < 40; ++tick) {
        movement.Advance(20ms);
    }
    Check(soldier.Grounded && std::abs(soldier.Position.Z - start.Z) < 0.001f && soldier.Velocity.Z == 0,
        "An airborne jump request was replayed after landing (z " + std::to_string(soldier.Position.Z) +
            " from " + std::to_string(start.Z) + ", vertical speed " + std::to_string(soldier.Velocity.Z) + ")");
}

enum class VehicleArmament { None, Standard, Burst, Piercing, SpecialDamage, SpecialDamageImmune, Turret, Obelisk };

std::string Definitions(bool with_repair_weapon = false, VehicleArmament vehicle_armament = VehicleArmament::None)
{
    const bool burst = vehicle_armament == VehicleArmament::Burst;
    const bool piercing = vehicle_armament == VehicleArmament::Piercing;
    const bool special_damage = vehicle_armament == VehicleArmament::SpecialDamage;
    auto definition = [](sint32 id, sint32 team) {
        return Chunk(CHUNKID_SPAWNER_DEF, Chunk(0x00100101,
            Chunk(1013991542, Chunk(0x100, Micro(1, id), false)) +
            Chunk(1013991543, Micro(3, team) + Micro(9, uint8{0}) + Micro(15, uint8{1}), false)));
    };
    auto soldier = [with_repair_weapon](sint32 id, const auto &name, sint32 physics, sint32 charge = 620) {
        const auto identity = Chunk(0x100, Micro(1, id) + Micro(3, name), false);
        const auto defense = Chunk(7311607, Micro(0, 100.0f) + Micro(2, sint32{17}) +
            Micro(3, 50.0f) + Micro(5, sint32{23}) + Micro(6, 0.5f) + Micro(7, 4.0f), false);
        const auto physical = Chunk(418001829, Chunk(909991657, Micro(18, physics), false));
        const auto weapons = Chunk(418001830, Micro(11, sint32{600 + id % 2}) + Micro(12, sint32{500}) +
            Micro(14, charge), false);
        auto grants = Micro(2, "M00_GrantPowerup_Created") + Micro(3, "POW_Pistol");
        if (charge == 0) {
            grants += Micro(2, "M00_GrantPowerup_Created") + Micro(3, "POW_Proximity");
        }
        if (with_repair_weapon && (charge == 624 || charge == 0)) {
            grants += Micro(2, "M00_GrantPowerup_Created") + Micro(3, "POW_Repair");
        }
        const auto scripts = Chunk(627001057, grants, false);
        return Chunk(CHUNKID_GAME_OBJECT_DEF_SOLDIER,
            Chunk(0x00100101, identity + defense + physical + weapons + scripts));
    };
    auto physics = [](sint32 id, const char (&model)[18]) {
        return Chunk(0x20501, Chunk(0x00100101, Chunk(0x100, Micro(1, id), false) +
            Chunk(0x055ffe08, Micro(1, model), false) +
            Chunk(0x00516000, Chunk(0x04486001, Micro(0, 4.0f), false))));
    };
    auto weapon = [](sint32 id, sint32 clip, sint32 reserve, float key, sint32 style,
                      sint32 primary = 640, sint32 secondary = 641) {
        return Chunk(CHUNKID_WEAPON_DEF, Chunk(0x00100101,
            Chunk(1205091655, Chunk(0x100, Micro(1, id), false)) +
            Chunk(1205091654, Micro(1, style) + Micro(9, 0.35f) + Micro(27, primary) +
                Micro(28, secondary) + Micro(29, clip) +
                Micro(35, reserve) + Micro(37, key), false)));
    };
    auto ammo = [](sint32 id, sint32 cost, float speed) {
        return Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
            Chunk(1206091430, Chunk(0x100, Micro(1, id), false)) +
            Chunk(1206091429, Micro(3, sint32{1}) + Micro(4, 30.0f) + Micro(5, 40.0f) +
                Micro(6, speed) + Micro(31, cost) + Micro(48, 2.0f), false)));
    };
    const auto powerup = Chunk(CHUNKID_GAME_OBJECT_DEF_POWERUP, Chunk(0x00100101,
        Chunk(909991656, Chunk(0x100, Micro(1, sint32{630}) + Micro(3, "pow_pistol"), false)) +
        Chunk(909991657, Micro(8, sint32{610}) + Micro(9, uint8{1}) + Micro(10, sint32{-1}), false)));
    const auto mine_powerup = Chunk(CHUNKID_GAME_OBJECT_DEF_POWERUP, Chunk(0x00100101,
        Chunk(909991656, Chunk(0x100, Micro(1, sint32{631}) + Micro(3, "pow_proximity"), false)) +
        Chunk(909991657, Micro(8, sint32{625}) + Micro(9, uint8{1}) + Micro(10, sint32{2}), false)));
    const auto repair_powerup = Chunk(CHUNKID_GAME_OBJECT_DEF_POWERUP, Chunk(0x00100101,
        Chunk(909991656, Chunk(0x100, Micro(1, sint32{632}) + Micro(3, "pow_repair"), false)) +
        Chunk(909991657, Micro(8, sint32{626}) + Micro(9, uint8{1}) + Micro(10, sint32{-1}), false)));
    auto building = [vehicle_armament](sint32 id, const auto &prefix) {
        return Chunk(CHUNKID_GAME_OBJECT_DEF_POWERPLANT, Chunk(0x00100101,
            Chunk(0x100, Micro(1, id), false) + Chunk(207011031, Micro(1, prefix) + Micro(2, uint32{1}), false) +
            Chunk(207011206, Micro(6, sint32{vehicle_armament == VehicleArmament::Obelisk ?
                PLAYERTYPE_NOD : PLAYERTYPE_GDI}), false)));
    };
    const auto terminal = Chunk(0x20c03, Chunk(0x00100101,
        Chunk(0x100, Micro(1, sint32{702}), false) + Chunk(8281442, Micro(4, uint8{1}), false)));
    const auto thrown_charge = Chunk(CHUNKID_GAME_OBJECT_DEF_C4, Chunk(0x00100101,
        Chunk(930991700, Chunk(0x100, Micro(1, sint32{621}) + Micro(3, "Tossed C4"), false) +
            Chunk(909991657, Micro(18, sint32{502}), false) +
            Chunk(7311607, Micro(0, 100.0f) + Micro(2, sint32{25}) +
                Micro(5, sint32{with_repair_weapon ? 25 : 23}) + Micro(7, 30.0f), false)) +
        Chunk(930991701, Micro(1, 10.0f), false)));
    const auto charge_physics = Chunk(0x20506, Chunk(0x00100101,
        Chunk(0x100, Micro(1, sint32{502}), false) + Chunk(0x04486001, Micro(1, 1.5f), false)));
    const auto aircraft_physics = [](sint32 id, bool with_forces) {
        const auto rigid_body = with_forces ? Chunk(0x04486001, Micro(0, 1500.0f) + Micro(1, 1.25f), false) +
            Chunk(0x01106651, Micro(0, 75.0f), false) : "";
        const auto forces = with_forces ? Micro(0, 35000.0f) + Micro(1, 30000.0f) +
            Micro(8, 2.2f) + Micro(9, 6.0f) : "";
        return Chunk(CHUNKID_WWPHYS_BEGIN + 0x50e, Chunk(0x00100101,
            Chunk(408000936, Chunk(0x100, Micro(1, id), false) + rigid_body) +
            Chunk(408000937, forces + Micro(2, 0.20f) + Micro(3, 0.31f) + Micro(4, 42.0f) +
                Micro(5, 12.0f) + Micro(6, 40.0f) + Micro(7, 11.0f), false)));
    };
    const auto springs = Chunk(405001520, Micro(0, 3000.0f) + Micro(1, 350.0f) +
        Micro(2, 0.50f) + Micro(4, 0.07f), false);
    const auto suspension_physics = [&springs](sint32 id, float mass) {
        return Chunk(CHUNKID_WWPHYS_BEGIN + 0x509, Chunk(0x00100101,
            Chunk(0x100, Micro(1, id), false) + springs +
            Chunk(0x04486001, Micro(0, mass) + Micro(1, 1.2f), false) +
            Chunk(0x00990066, Chunk(0x00516001, Micro(0, 900.0f) + Micro(2, sint32{1}) +
                Micro(3, 2.0f) + Micro(9, 1.0f), false)) +
            Chunk(0x01106651, Micro(0, 6.0f), false)));
    };
    const auto track_physics = Chunk(CHUNKID_WWPHYS_BEGIN + 0x50d, Chunk(0x00100101,
        Chunk(0x100, Micro(1, sint32{505}), false) + springs +
        Chunk(0x04486001, Micro(0, 200.0f) + Micro(1, 1.2f), false) +
        Chunk(0406001455, Micro(0, 500.0f) + Micro(3, 0.5f), false)));
    const auto charge_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{642}), false)) +
        Chunk(1206091429, Micro(2, "test\\charge.w3d") + Micro(24, sint32{643}) + Micro(31, sint32{1}) +
            Micro(32, sint32{2}) + Micro(35, 3.0f) + Micro(36, 1.5f) + Micro(37, 6.0f) + Micro(48, 10.0f), false)));
    const auto remote_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{646}), false)) +
        Chunk(1206091429, Micro(2, "test\\charge.w3d") + Micro(24, sint32{643}) + Micro(31, sint32{1}) +
            Micro(32, sint32{1}) + Micro(48, 10.0f), false)));
    const auto proximity_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{647}), false)) +
        Chunk(1206091429, Micro(2, "test\\charge.w3d") + Micro(24, sint32{643}) + Micro(31, sint32{1}) +
            Micro(32, sint32{3}) + Micro(35, 0.0f) + Micro(36, 0.8f) + Micro(37, 0.0f) +
            Micro(38, 0.25f) + Micro(39, 1.9f) + Micro(40, 0.5f) + Micro(48, 10.0f), false)));
    const auto charge_explosion = Chunk(CHUNKID_EXPLOSION_DEF, Chunk(0x00100101,
        Chunk(0317001526, Chunk(0x100, Micro(1, sint32{643}), false)) +
        Chunk(0317001525, Micro(3, 3.0f) + Micro(4, 45.0f) + Micro(5, uint32{0}) + Micro(6, uint8{0}), false)));
    const auto repair_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{648}), false)) +
        Chunk(1206091429, Micro(3, sint32{1}) + Micro(4, -20.0f) + Micro(5, 4.0f) + Micro(6, 400.0f) +
            Micro(48, 2.0f) + Micro(49, uint8{1}), false)));
    const auto spray_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{655}), false)) +
        Chunk(1206091429, Micro(4, 2.25f) + Micro(5, 30.0f) + Micro(6, 25.0f) +
            Micro(11, sint32{5}) + Micro(17, sint32{3}), false)));
    const auto disarm_ammo = Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
        Chunk(1206091430, Chunk(0x100, Micro(1, sint32{650}) + Micro(3, "KilledC4"), false)) +
        Chunk(1206091429, Micro(24, sint32{649}), false)));
    const auto disarm_effect = Chunk(CHUNKID_EXPLOSION_DEF, Chunk(0x00100101,
        Chunk(0317001526, Chunk(0x100, Micro(1, sint32{649}), false)) +
        Chunk(0317001525, Micro(3, 0.0f) + Micro(4, 0.0f), false)));
    const auto wreck_explosion = Chunk(CHUNKID_EXPLOSION_DEF, Chunk(0x00100101,
        Chunk(0317001526, Chunk(0x100, Micro(1, sint32{651}), false)) +
        Chunk(0317001525, Micro(3, 5.0f) + Micro(4, 10.0f), false)));
    const std::array<float, 15> entry_zone{1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1.4f, 1.1f, 1.0f};
    const std::array<float, 12> exit_transform{1, 0, 0, 0.5f, 0, 1, 0, -0.65f, 0, 0, 1, 0};
    const auto vehicle = [&](sint32 preset, sint32 type) {
        const auto limits = vehicle_armament == VehicleArmament::Turret ?
            Micro(1, 0.25f) + Micro(2, -0.2f) + Micro(3, 0.15f) + Micro(4, 0.5f) +
                Micro(5, -0.3f) + Micro(6, 0.4f) : "";
        const auto armament = vehicle_armament == VehicleArmament::Obelisk && preset == 82080086 ?
            Chunk(418001830, Micro(11, sint32{602}) + Micro(12, sint32{6}), false) :
            vehicle_armament != VehicleArmament::None && (preset == 310 || preset == 312) ?
            Chunk(418001830, limits + Micro(11, sint32{602}) + Micro(12, sint32{burst ? 16 : 6}), false) : "";
        const auto sight = type == 4 ? Micro(9, preset == 82080086 ? 180.0f : 15.0f) + Micro(10, 6.2831855f) : "";
        const auto defense = preset == 82080086 ? Chunk(7311607,
            Micro(0, 100.0f) + Micro(2, sint32{17}) + Micro(3, 50.0f) + Micro(5, sint32{23}), false) : "";
        return Chunk(CHUNKID_GAME_OBJECT_DEF_VEHICLE, Chunk(0x00100101,
            Chunk(0x100, Micro(1, preset), false) +
            armament + defense +
            Chunk(909991657, Micro(20, sint32{651}) + sight, false) +
            Chunk(930991657, Micro(1, type) + Micro(27, uint8{type == 4}) +
                (preset == 310 ? Micro(29, 3.0f) : "") + Micro(32, sint32{type == 4 ? 0 : 2}), false) +
            Chunk(0x11051106, Micro(1, sint32{8}) + Micro(2, entry_zone), false) +
            Chunk(0x11051106, Micro(1, sint32{9}) + Micro(4, exit_transform), false)));
    };
    const auto vehicle_ammo = [burst, piercing, vehicle_armament](sint32 id, bool guided) {
        const bool beam = vehicle_armament == VehicleArmament::Obelisk && !guided;
        const auto guidance = guided ? Micro(18, 8.0f) + Micro(19, uint8{1}) + Micro(20, uint8{1}) +
            Micro(21, uint8{1}) + Micro(24, sint32{643}) : "";
        const bool volleys = burst && !guided;
        const bool penetrates = piercing && !guided;
        const auto burst_fields = volleys ? Micro(11, sint32{2}) + Micro(14, 1.0f) + Micro(15, sint32{2}) : "";
        return Chunk(CHUNKID_AMMO_DEF, Chunk(0x00100101,
            Chunk(1206091430, Chunk(0x100, Micro(1, id), false)) +
            Chunk(1206091429, Micro(3, sint32{0}) + Micro(4, beam ? 0.0f : (volleys ? 10.0f : 20.0f)) +
                (beam ? Micro(24, sint32{643}) : "") + Micro(5, 30.0f) +
                Micro(6, guided || penetrates ? 10.0f : 400.0f) + guidance + burst_fields +
                (penetrates ? Micro(17, sint32{2}) : "") +
                Micro(31, sint32{volleys ? 2 : 1}) + Micro(48, volleys ? 10.0f : 2.0f), false)));
    };
    return Chunk(CHUNKID_SAVELOAD_DEFMGR, Chunk(0x101,
        definition(100, PLAYERTYPE_NOD) + definition(200, PLAYERTYPE_GDI) + vehicle(310, 0) + vehicle(311, 3) +
        vehicle(313, 1) + aircraft_physics(503, false) + aircraft_physics(506, true) +
        suspension_physics(504, 200) + suspension_physics(507, 400) + track_physics +
        (vehicle_armament == VehicleArmament::Standard ? vehicle(312, 4) : "") +
        (vehicle_armament == VehicleArmament::Obelisk ? vehicle(82080086, 4) : "") +
        building(300, "plant") + building(301, "base") + terminal +
        soldier(400, "CnC_Nod_Minigunner_0", 500) + soldier(401, "CnC_GDI_MiniGunner_0", 501) +
        soldier(402, "CnC_Nod_Engineer_0", 500, 624) + soldier(403, "CnC_GDI_Engineer_0", 501, 624) +
        soldier(404, "CnC_Nod_Technician_0", 500, 0) + soldier(405, "CnC_GDI_Engineer_2SF", 501, 0) +
        physics(500, "test\\soldier0.w3d") + physics(501, "test\\soldier1.w3d") +
        weapon(600, 40, 200, 2, 2) +
        (special_damage ? weapon(601, 40, 200, 2, 3, 655, 655) + spray_ammo : weapon(601, 40, 200, 2, 2)) +
        weapon(610, 12, 100, 1, 5) +
        weapon(620, 1, 0, 7, 0, 642, 642) + ammo(640, 20, 40.0f) + ammo(641, 7, 400.0f) + powerup +
        weapon(624, 1, 1, 7, 0, 646, 646) + weapon(625, 1, 1, 7, 0, 647, 647) + mine_powerup +
        thrown_charge + charge_physics + charge_ammo + remote_ammo + proximity_ammo + charge_explosion +
        weapon(626, -1, -1, 4, 3, 648, 648) + repair_powerup + repair_ammo + disarm_ammo + disarm_effect +
        wreck_explosion + (vehicle_armament != VehicleArmament::None ?
            weapon(602, burst ? 10 : 2, burst ? 6 : 4, 3, 1, 652, 653) +
                vehicle_ammo(652, false) + vehicle_ammo(653, true) : "")));
}

struct ArchiveEntry {
    const char *Name;
    std::string Data;
};

void Write_Archive(const fs::path &path, const std::vector<ArchiveEntry> &entries)
{
    struct IndexEntry { uint32 Crc, Offset, Length; };
    std::vector<IndexEntry> index;
    std::ofstream out(path, std::ios::binary);
    out.write("MIX1", 4);
    Write_U32(out, 0);
    Write_U32(out, 0);
    Write_U32(out, 0);
    for (const auto &entry : entries) {
        index.push_back({CRC::String(entry.Name), static_cast<uint32>(out.tellp()),
            static_cast<uint32>(entry.Data.size())});
        out.write(entry.Data.data(), entry.Data.size());
    }
    auto index_offset = static_cast<uint32>(out.tellp());
    std::sort(index.begin(), index.end(), [](const IndexEntry &a, const IndexEntry &b) { return a.Crc < b.Crc; });
    Write_U32(out, index.size());
    for (const auto &entry : index) {
        Write_U32(out, entry.Crc);
        Write_U32(out, entry.Offset);
        Write_U32(out, entry.Length);
    }
    out.seekp(4);
    Write_U32(out, index_offset);
    Check(bool(out), "Could not create fixture archive");
}

int process_count = 0;

class FdsProcess {
public:
    FdsProcess(const char *binary, const fs::path &root, const fs::path &config,
        const char *option = nullptr, const char *value = nullptr)
        : Log(root / ("fds-" + std::to_string(++process_count) + ".log"))
    {
        Pid = fork();
        Check(Pid >= 0, "Could not fork FDS process");
        if (Pid == 0) {
            const int output = open(Log.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0600);
            if (output < 0 || dup2(output, STDOUT_FILENO) < 0 || dup2(output, STDERR_FILENO) < 0) {
                _exit(127);
            }
            if (output > STDERR_FILENO) {
                close(output);
            }
            execl(binary, binary, "--data-dir", root.c_str(), "--config", config.c_str(), option, value,
                static_cast<char *>(nullptr));
            _exit(127);
        }
    }

    ~FdsProcess()
    {
        if (Pid > 0) {
            kill(Pid, SIGKILL);
            while (waitpid(Pid, nullptr, 0) == -1 && errno == EINTR) {}
        }
    }

    std::string Output() const
    {
        std::ifstream input(Log);
        return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    }

    int Wait()
    {
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        do {
            int status = 0;
            const auto result = waitpid(Pid, &status, WNOHANG);
            if (result == Pid) {
                Pid = -1;
                return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
            }
            Check(result >= 0 || errno == EINTR, "Could not wait for FDS process");
            std::this_thread::sleep_for(5ms);
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("FDS process did not exit: " + Output());
    }

    unsigned short Wait_For_Port() const
    {
        const std::string ready = "FDS bootstrap listening on 127.0.0.1:";
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        do {
            const auto output = Output();
            const auto marker = output.find(ready);
            if (marker != std::string::npos && output.find('\n', marker) != std::string::npos) {
                const int port = std::stoi(output.substr(marker + ready.size()));
                Check(port > 0 && port <= MAX_SERVER_PORT, "FDS reported an invalid port");
                return static_cast<unsigned short>(port);
            }
            std::this_thread::sleep_for(5ms);
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("FDS did not start listening: " + Output());
    }

    void Stop()
    {
        Check(kill(Pid, SIGTERM) == 0, "Could not signal FDS process");
        const auto status = Wait();
        Check(status == 0, "FDS failed graceful shutdown: " + Output());
    }

private:
    fs::path Log;
    pid_t Pid = -1;
};

REFUSAL_CODE refusal = REFUSAL_CLIENT_ACCEPTED;

void Refused(REFUSAL_CODE code) { refusal = code; }

void Check_Join_Refused(unsigned short port)
{
    Check(cNetUtil::Protocol_Init(false), "IPv4 unavailable");
    cConnection client;
    client.Init_As_Client(htonl(INADDR_LOOPBACK), port);
    client.Install_Refusal_Handler(Refused);
    client.Set_Bandwidth_Budget_Out(128000);
    cPacket request;
    request.Add(128000);
    client.Connect_Cs(request);
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
        client.Service_Read();
        client.Service_Send(true);
        std::this_thread::sleep_for(5ms);
    } while (!client.Is_Destroy() && std::chrono::steady_clock::now() < deadline);
    Check(refusal == REFUSAL_BY_APPLICATION && !client.Is_Established(),
        "FDS bootstrap should refuse a join until the game session is ready");
}

constexpr UINT MovementTestToken = 0x52454e47u;
constexpr int SoldierObject = 1500000000;
constexpr int FirstControlObject = 2110000001;
constexpr int TestBandwidth = 1000000;

struct MovementSnapshot {
    Vector3 Position;
    Vector3 Velocity{0, 0, 0};
    bool Airborne = false;
};

std::vector<MovementSnapshot> MovementSnapshots;

void Receive_Movement_Snapshot(cPacket &packet)
{
    int object;
    BYTE dirty;
    bool flag;
    Check(packet.Get(object) == SoldierObject && packet.Get(dirty) == 1 &&
        !packet.Get(flag) && !packet.Get(flag) && !packet.Get(flag),
        "Server did not publish an original-format soldier update");
    MovementSnapshot snapshot;
    ULONG value;
    for (int axis = 0; axis < 3; ++axis) {
        packet.Get_Bits(value, 8);
        snapshot.Position[axis] = -21.0f + static_cast<float>(value) * (42.0f / 255.0f);
    }
    packet.Get_Bits(value, 5);
    Check(value == 0 || value == 5, "The soldier should publish the upright or airborne state");
    snapshot.Airborne = value == 5;
    packet.Get_Bits(value, 9);
    if (snapshot.Airborne) {
        packet.Get(snapshot.Velocity.X);
        packet.Get(snapshot.Velocity.Y);
        packet.Get(snapshot.Velocity.Z);
    }
    Check(!packet.Get(flag) && !packet.Get(flag), "Unexpected damage or host bone");
    packet.Get_Bits(value, 24); // Aiming target.
    packet.Get_Bits(value, 4); // Continuous control flags.
    packet.Get_Bits(value, 32); // Four analog axes.
    Check(packet.Is_Flushed(), "Soldier update had an unexpected field layout");
    MovementSnapshots.push_back(snapshot);
}

void Write_Movement(cPacket &packet, int control_object, int owner, int soldier, const Vector3 &target,
    float position_extent = 21.0f, unsigned position_bits = 8, ULONG buttons = 0,
    ULONG continuous = 0, bool moving = true, ULONG turn = 128, bool reverse = false,
    ULONG lift = 128, ULONG strafe = 128)
{
    packet.Add(control_object);
    packet.Add(static_cast<BYTE>(owner ? 15 : 1));
    packet.Add(false);
    if (owner) {
        packet.Add(1018); // NETCLASSID_CLIENTCONTROL.
        packet.Add(owner);
    }
    packet.Add(soldier);
    if (soldier == -1) {
        return;
    }
    packet.Add_Bits(buttons, ControlClass::NUM_BOOLEAN_ONE_TIME);
    packet.Add_Bits(continuous, ControlClass::NUM_BOOLEAN_CONTINUOUS);
    packet.Add_Bits(moving ? (reverse ? 0 : 255) : 128, 8); // Forward input.
    packet.Add_Bits(strafe, 8);
    packet.Add_Bits(lift, 8);
    packet.Add_Bits(turn, 8);
    packet.Add(false); // Sniping.
    packet.Add(true); // Optional checksum follows.
    packet.Add(12345);
    const float max_code = static_cast<float>((1u << position_bits) - 1);
    for (const float coordinate : {target.X, target.Y, target.Z}) {
        const auto code = static_cast<ULONG>(std::round((coordinate + position_extent) * max_code /
            (position_extent * 2)));
        packet.Add_Bits(code, position_bits);
    }
}

void Check_Player_Transport(const HeadlessCollision &collision)
{
    Check(cNetUtil::Protocol_Init(false), "IPv4 unavailable for player updates");
    PacketManager.Set_Is_Server(true);
    cConnection server;
    Check(server.Init_As_Server(0, 2, true, INADDR_LOOPBACK), "Could not bind movement test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    HeadlessPlayerSession session(collision, server);
    server.Install_Application_Acceptance_Handler([](cPacket &packet) {
        UINT token;
        return packet.Get_Bits_Remaining() == 64 && packet.Get(token) == MovementTestToken ?
            REFUSAL_CLIENT_ACCEPTED : REFUSAL_BY_APPLICATION;
    });
    server.Install_Conn_Handler([&](int id) {
        Check(session.Attach_Player(id, PLAYERTYPE_GDI, SoldierObject, {}), "Could not attach the test soldier");
        server.Set_Rhost_Is_In_Game(id, true);
    });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        session.Receive_Control(packet, id);
        ++received;
    });
    server.Install_Server_Broken_Connection_Handler([&](int id) { session.Remove_Player(id); });
    server.Install_Eviction_Handler([&](int id) { session.Remove_Player(id); });

    cConnection client;
    client.Init_As_Client(htonl(INADDR_LOOPBACK), server.Get_Local_Port());
    client.Set_Bandwidth_Budget_Out(TestBandwidth);
    client.Install_Accept_Handler([] {});
    client.Install_Client_Packet_Handler(Receive_Movement_Snapshot);
    cPacket request;
    request.Add(MovementTestToken);
    request.Add(TestBandwidth);
    client.Connect_Cs(request);

    auto service_until = [&](auto ready) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        do {
            client.Service_Send(true);
            server.Service_Read();
            server.Service_Send(true);
            client.Service_Read();
            if (ready()) {
                return;
            }
            std::this_thread::sleep_for(1ms);
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("Timed out exchanging movement test packets");
    };
    service_until([&] { return client.Is_Established(); });
    Check(client.Get_Local_Id() == 1, "Movement test has an unexpected peer ID");

    const auto send = [&](cPacket &packet, BYTE mode) {
        const auto before = received;
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, mode);
        service_until([&] { return received > before; });
    };
    const auto snapshot = [&](auto elapsed) {
        const auto before = MovementSnapshots.size();
        session.Advance(elapsed);
        service_until([&] { return MovementSnapshots.size() > before; });
        return MovementSnapshots.back();
    };
    const auto spawn = snapshot(50ms).Position;

    cPacket wrong_owner;
    Write_Movement(wrong_owner, FirstControlObject, 2, SoldierObject, {0, 8, 0});
    send(wrong_owner, SEND_RELIABLE);
    cPacket unregistered;
    Write_Movement(unregistered, FirstControlObject, 0, SoldierObject, {0, 8, 0});
    send(unregistered, SEND_UNRELIABLE);
    Check(snapshot(100ms).Position == spawn, "An invalid control owner moved the soldier");

    cPacket creation;
    Write_Movement(creation, FirstControlObject, 1, -1, {0, 0, 0});
    send(creation, SEND_RELIABLE);
    cPacket wrong_soldier;
    Write_Movement(wrong_soldier, FirstControlObject, 0, SoldierObject + 1, {0, 8, 0});
    send(wrong_soldier, SEND_UNRELIABLE);
    cPacket truncated;
    Write_Movement(truncated, FirstControlObject, 0, SoldierObject, {0, 8, 0});
    truncated.Set_Bit_Length(truncated.Get_Bit_Length() - 1);
    send(truncated, SEND_UNRELIABLE);
    Check(snapshot(100ms).Position == spawn, "Wrong-target or truncated input moved the soldier");

    cPacket drive;
    Write_Movement(drive, FirstControlObject, 0, SoldierObject, {0, 8, 0});
    send(drive, SEND_UNRELIABLE);
    Check(snapshot(100ms).Position.Y > spawn.Y + 0.2f, "Valid client movement did not reach the simulation");
    const auto wall = snapshot(100ms).Position;
    Check(std::abs(wall.Y - 2.448f) < 0.1f, "Networked soldier did not stop at the wall");

    cPacket retreat;
    Write_Movement(retreat, FirstControlObject, 0, SoldierObject, {0, -8, 0});
    send(retreat, SEND_UNRELIABLE);
    Check(snapshot(100ms).Position.Y < wall.Y - 0.2f, "Turning the aim did not change the movement direction");
    const auto before_timeout = snapshot(120ms).Position;
    Check(snapshot(100ms).Position == before_timeout, "Expired movement input continued driving the soldier");
    session.Remove_Player(client.Get_Local_Id());
    Check(session.Attach_Player(1, PLAYERTYPE_GDI, SoldierObject, {}) && snapshot(50ms).Position == spawn,
        "Reattaching a peer retained the previous soldier's position or input");

    cPacket recreate;
    Write_Movement(recreate, FirstControlObject + 1, 1, SoldierObject, {0, -8, 0});
    send(recreate, SEND_RELIABLE);
    snapshot(100ms);
    MovementSnapshot edge;
    for (int i = 0; i < 7; ++i) {
        cPacket walk;
        Write_Movement(walk, FirstControlObject + 1, 0, SoldierObject, {0, -8, 0});
        send(walk, SEND_UNRELIABLE);
        edge = snapshot(100ms);
    }
    Check(edge.Airborne && edge.Velocity.Z < 0.0f && edge.Position.Y < -0.3f,
        "Falling off the floor did not publish airborne state and downward velocity");
}

template<class T> T Field(cPacket &packet)
{
    T value;
    return packet.Get(value);
}

struct Join_Client_State {
    struct Defense {
        bool Dead;
        ULONG Health;
        ULONG Shield;
    };

    std::set<int> Teams;
    std::map<int, int> TeamObjects; // Network object ID to team.
    std::map<int, std::pair<int, int>> TeamCounts;
    std::map<int, float> TeamScores;
    std::map<int, int> Players; // Peer ID to network object ID.
    std::map<int, std::pair<int, int>> PlayerCounts; // By network object ID.
    std::map<int, float> PlayerScores;
    std::map<int, float> PlayerCredits;
    std::vector<std::pair<int, int>> KillMessages;
    std::map<int, int> Soldiers;
    std::map<int, float> X;
    std::map<int, float> Y;
    std::map<int, int> SelectedWeapon;
    std::map<int, int> Rounds;
    std::map<int, ULONG> FireControls;
    std::map<int, Defense> Vitals;
    std::map<int, int> SpecialDamageModes;
    std::map<int, int> Buildings; // Preset ID to network object ID.
    std::map<int, Defense> BuildingVitals;
    std::map<int, bool> BuildingDestroyed;
    std::map<int, bool> BuildingPowered;
    std::map<int, int> ObeliskFrames;
    std::set<int> HiddenWeapons;
    std::map<int, int> VehicleDriver;
    std::map<int, int> VehiclePassenger;
    std::map<int, int> VehicleTeam;
    std::map<int, Defense> VehicleVitals;
    struct VehicleFrame {
        Vector3 Position;
        Vector3 Velocity;
        Vector3 AngularVelocity;
        Vector3 Target;
        float Yaw;
        float Pitch;
        float Roll;
        bool Engine;
        ULONG Axes;
        int Rounds;
        bool DriverIsGunner;
        ULONG Fire;
    };
    std::set<int> StationaryVehicles;
    std::set<int> Aircraft;
    std::map<int, VehicleFrame> VehicleFrames;
    std::set<int> SeatedSoldiers;
    struct Charge {
        int Owner = 0;
        bool Stuck = false;
        bool MCT = false;
        int AttachedObject = 0;
        ULONG Health = 0;
        Vector3 Position{0, 0, 0};
        std::optional<Vector3> AttachedOffset;
    };
    std::map<int, Charge> Charges;
    std::vector<int> ExplosionOwners;
    std::vector<Vector3> ExplosionPositions;
    std::vector<int> DisarmOwners;
    std::vector<int> WreckOwners;
    std::set<int> Deleted;
    std::optional<float> OptionsTime;
    std::optional<int> GameDataTime;
    int Round = 1;
    uint32 MapCRC = 0;
    bool CycleEnded = false;
    bool JoiningActiveCombat = false;
    bool BaseDestructionEndsGame = false;
    bool CanRepairBuildings = false;
    bool RepairFixture = false;
    ULONG ShieldArmorCode = 2;
    int LastWinner = -1;
    int LastWinReason = 0;
    uint32 LastWinDuration = 0;
};

Join_Client_State FirstJoinClient;
Join_Client_State SecondJoinClient;
Join_Client_State LateJoinClient;
Join_Client_State LoadingJoinClient;
unsigned short JoinPort;
uint32 JoinKey;
const uint32 TestMapCRC = CRC::String("C&C_TEST.MIX");
const uint32 NextMapCRC = CRC::String("C&C_NEXT.MIX");

int Check_Game_Info(cPacket &packet, uint32 map_crc = TestMapCRC)
{
    Check(Field<uint32>(packet) == htonl(INADDR_LOOPBACK), "Wrong advertised server address");
    WCHAR owner[64];
    WCHAR title[64];
    packet.Get_Wide_Terminated_String(owner, 64);
    packet.Get_Wide_Terminated_String(title, 64);
    Check(std::u16string(owner) == u"FixtureHost" && std::u16string(title) == u"Join fixture" &&
        Field<int>(packet) == JoinPort, "Game info did not describe this server");
    const int players = Field<int>(packet);
    Check(Field<int>(packet) == 16 && Field<uint32>(packet) == JoinKey &&
        Field<uint32>(packet) != 0 && Field<uint32>(packet) != 0, "Wrong version or capacity in game info");
    Check(Field<bool>(packet) && !Field<bool>(packet) && Field<bool>(packet) &&
        !Field<bool>(packet) && !Field<bool>(packet), "Incorrect game info flags");
    Check(Field<uint32>(packet) == map_crc && Field<uint32>(packet) == 0, "Wrong map in game info");
    return players;
}

class LanReceiver {
public:
    LanReceiver()
    {
        cNetUtil::Create_Unbound_Socket(Socket);
        sockaddr_in address{};
        cNetUtil::Create_Local_Address(&address, 3373);
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (Socket == INVALID_SOCKET || bind(Socket, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0) {
            cNetUtil::Close_Socket(Socket);
            throw std::runtime_error("Could not listen on the original LAN discovery port");
        }
    }

    LanReceiver(const LanReceiver &) = delete;
    LanReceiver &operator=(const LanReceiver &) = delete;

    ~LanReceiver() { cNetUtil::Close_Socket(Socket); }

    void Expect(bool hosting, int players = 0)
    {
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        do {
            cPacket packet;
            const auto size = recv(Socket, packet.Get_Data(), packet.Get_Max_Size(), MSG_TRUNC);
            if (size < 0 && (errno == EAGAIN || errno == EINTR)) {
                std::this_thread::sleep_for(5ms);
                continue;
            }
            Check(size > 0 && size <= packet.Get_Max_Size(), "Invalid LAN announcement length");
            packet.Set_Bit_Length(size * 8);
            Check(Field<BYTE>(packet) == 0, "LAN announcement was not a raw position message");
            WCHAR sender[64];
            packet.Get_Wide_Terminated_String(sender, 64);
            Check(std::u16string(sender) == u"FixtureHost", "Wrong LAN announcer");
            const auto sequence = Field<uint32>(packet);
            Check(sequence > LastSequence, "LAN announcement sequence did not advance");
            LastSequence = sequence;
            const bool active = Field<bool>(packet);
            int count = 0;
            if (active) {
                Check(Field<int>(packet) == 2, "LAN announcement was not for C&C mode");
                count = Check_Game_Info(packet);
            }
            Check(packet.Get_Bits_Remaining() < 8, "Unexpected data in LAN announcement");
            if (active == hosting && count == players) {
                return;
            }
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("Timed out waiting for a LAN announcement");
    }

private:
    SOCKET Socket = INVALID_SOCKET;
    uint32 LastSequence = 0;
};

std::pair<int, int> Read_Combat_Counts(cPacket &packet)
{
    const int kills = Field<int>(packet);
    const int deaths = Field<int>(packet);
    Check(kills >= 0 && deaths >= 0, "Invalid combat counts");
    return {kills, deaths};
}

void Read_Player_Counts(cPacket &packet, Join_Client_State &client, int object)
{
    client.PlayerScores[object] = Field<float>(packet);
    client.PlayerCredits[object] = Field<float>(packet);
    Check(std::isfinite(client.PlayerScores[object]) && std::isfinite(client.PlayerCredits[object]) &&
        client.PlayerCredits[object] >= 0, "Invalid score or credits");
    client.PlayerCounts[object] = Read_Combat_Counts(packet);
}

void Read_Team_Counts(cPacket &packet, Join_Client_State &client, int team)
{
    client.TeamCounts[team] = Read_Combat_Counts(packet);
    client.TeamScores[team] = Field<float>(packet);
}

void Read_Player(cPacket &packet, Join_Client_State &client, int object, bool creation)
{
    if (creation) {
        WCHAR name[64];
        packet.Get_Wide_Terminated_String(name, 64);
        const std::u16string nickname(name);
        Check(nickname == u"First" || nickname == u"Second" || nickname == u"Late" || nickname == u"Loading",
            "Unexpected player name");
    }
    const int id = Field<int>(packet);
    Check(creation ? client.Players.emplace(id, object).second : client.Players.at(id) == object,
        "Incorrect player object identity");
    Check(Field<int>(packet) == 0, "Unexpected ladder points");
    const int team = Field<int>(packet);
    Check((team == PLAYERTYPE_GDI || team == PLAYERTYPE_NOD) && Field<int>(packet) == 100 &&
        Field<int>(packet) == 0, "Incorrect team, damage scale or ping");
    Field<bool>(packet); // In game.
    Check(!Field<bool>(packet) && Field<bool>(packet), "Incorrect player state");
    ULONG ranking;
    packet.Get_Bits(ranking, 32);
    packet.Get_Bits(ranking, 32);
    Read_Player_Counts(packet, client, object);
}

Vector3 Read_Join_Position(cPacket &packet, uint32 map_crc)
{
    const unsigned bits = map_crc == NextMapCRC ? 10 : 8;
    const float extent = map_crc == NextMapCRC ? 61.0f : 21.0f;
    Vector3 position;
    for (int axis = 0; axis < 3; ++axis) {
        ULONG coordinate;
        packet.Get_Bits(coordinate, bits);
        position[axis] = -extent + static_cast<float>(coordinate) * (2 * extent / ((1u << bits) - 1));
    }
    return position;
}

float Read_Join_Position_Y(cPacket &packet, uint32 map_crc)
{
    return Read_Join_Position(packet, map_crc).Y;
}

std::vector<HeadlessSpawnWeapon> Fixture_Weapons(int team, int charge = 620, bool repair_fixture = false)
{
    const HeadlessFireMode primary{0.5f, 0, 20};
    const HeadlessFireMode secondary{0.5f, 0, 7};
    std::vector<HeadlessSpawnWeapon> weapons{{610, 1, 12, 12, -1, 0.35f, primary, secondary},
        {600 + team, 2, 40, 40, 200, 0.35f, primary, secondary},
        {charge, 7, 1, 1, charge == 620 ? 0 : 1, 0.35f, {}, {}}};
    if (repair_fixture) {
        weapons.insert(weapons.begin() + 2, {626, 4, -1, -1, -1, 0, {}, {}});
    }
    return weapons;
}

void Read_Soldier_Frequent(cPacket &packet, Join_Client_State &client, int object)
{
    if (Field<bool>(packet)) {
        client.SeatedSoldiers.insert(object);
        Check(!Field<bool>(packet), "Mounted soldier should have no host bone");
        Read_Join_Position_Y(packet, client.MapCRC);
        ULONG controls, analog;
        packet.Get_Bits(controls, ControlClass::NUM_BOOLEAN_CONTINUOUS);
        packet.Get_Bits(analog, 32);
        client.FireControls[object] = controls;
        return;
    }
    client.SeatedSoldiers.erase(object);
    int id = 0;
    int rounds = 0;
    if (Field<bool>(packet)) {
        id = Field<int>(packet);
        rounds = Field<int>(packet);
        Check(((id == 610 || id == 626) && rounds == -1) || ((id == 600 || id == 601) && rounds >= 0 && rounds <= 240) ||
            (id == 620 && rounds >= 0 && rounds <= 1) || ((id == 624 || id == 625) && rounds >= 0 && rounds <= 2),
            "Incorrect equipped weapon or ammo count");
    }
    client.SelectedWeapon[object] = id;
    client.Rounds[object] = rounds;
    const auto position = Read_Join_Position(packet, client.MapCRC);
    client.X[object] = position.X;
    client.Y[object] = position.Y;
    ULONG state, bits;
    packet.Get_Bits(state, 5);
    packet.Get_Bits(bits, 9); // Human substate.
    Check(state == 0 || state == 5 || state == 7, "Unexpected soldier state");
    if (state == 5) {
        for (int axis = 0; axis < 3; ++axis) {
            Field<float>(packet);
        }
    }
    const int damage_mode = Field<bool>(packet) ? Field<int>(packet) : 0;
    Check(damage_mode >= 0 && damage_mode <= static_cast<int>(HeadlessSpecialDamageMode::CncChem) &&
        !Field<bool>(packet), "Unexpected special damage mode or host bone");
    client.SpecialDamageModes[object] = damage_mode;
    Read_Join_Position_Y(packet, client.MapCRC); // Target position.
    packet.Get_Bits(bits, ControlClass::NUM_BOOLEAN_CONTINUOUS);
    client.FireControls[object] = bits;
    packet.Get_Bits(bits, 32); // Analog controls.
}

void Read_Vehicle_Frequent(cPacket &packet, Join_Client_State &client, int object)
{
    Join_Client_State::VehicleFrame frame{};
    frame.Rounds = Field<int>(packet);
    if (client.StationaryVehicles.count(object)) {
        frame.Position = client.VehicleFrames.at(object).Position;
        frame.Yaw = client.VehicleFrames.at(object).Yaw;
    } else {
        frame.Engine = Field<bool>(packet);
        frame.Position = Read_Join_Position(packet, client.MapCRC);
        const auto scaled = [&](unsigned precision, float range) {
            ULONG bits;
            packet.Get_Bits(bits, precision);
            return range * (2.0f * bits / ((1u << precision) - 1) - 1.0f);
        };
        const float qx = scaled(12, 1);
        const float qy = scaled(12, 1);
        const float qz = scaled(12, 1);
        const float qw = scaled(12, 1);
        Check(std::abs(qx * qx + qy * qy + qz * qz + qw * qw - 1) < 0.002f,
            "The vehicle update lost its unit quaternion");
        Quaternion rotation(qx, qy, qz, qw);
        rotation.Normalize();
        const auto pose = Build_Matrix3D(rotation);
        const auto nose = pose.Get_X_Vector();
        frame.Yaw = pose.Get_Z_Rotation();
        frame.Pitch = std::atan2(-nose.Z, std::hypot(nose.X, nose.Y));
        frame.Roll = std::atan2(pose.Get_Y_Vector().Z, pose.Get_Z_Vector().Z);
        for (int axis = 0; axis < 3; ++axis) {
            frame.Velocity[axis] = scaled(15, 90);
        }
        for (int axis = 0; axis < 3; ++axis) {
            frame.AngularVelocity[axis] = scaled(12, 20);
        }
        if (!client.Aircraft.count(object)) {
            Check(std::abs(qx) < 0.001f && std::abs(qy) < 0.001f &&
                std::abs(frame.AngularVelocity.X) < 0.01f && std::abs(frame.AngularVelocity.Y) < 0.01f,
                "Ground vehicle acquired pitch or roll");
        }
    }
    frame.DriverIsGunner = Field<bool>(packet);
    Check(!Field<bool>(packet), "Unexpected vehicle host bone");
    frame.Target = Read_Join_Position(packet, client.MapCRC);
    ULONG bits;
    packet.Get_Bits(bits, ControlClass::NUM_BOOLEAN_CONTINUOUS);
    frame.Fire = bits;
    packet.Get_Bits(frame.Axes, 32);
    client.VehicleFrames[object] = frame;
}

void Read_Vehicle_Defense(cPacket &packet, Join_Client_State &client, int object)
{
    Join_Client_State::Defense state{Field<bool>(packet)};
    ULONG armor;
    packet.Get_Bits(state.Health, 11);
    packet.Get_Bits(state.Shield, 11);
    packet.Get_Bits(armor, 2);
    Check(!state.Dead && armor == client.ShieldArmorCode, "Wrong vehicle defense state");
    client.VehicleVitals[object] = state;
}

void Read_Vehicle(cPacket &packet, Join_Client_State &client, int object)
{
    char model[32];
    char animation[32];
    packet.Get_Terminated_String(model, sizeof(model), true);
    packet.Get_Terminated_String(animation, sizeof(animation), true);
    const bool hidden_weapon = client.HiddenWeapons.count(object) != 0;
    Check(std::string(model) == (hidden_weapon ? "V_INVS_TURRET" : "TEST_CAR") && *animation == 0,
        "Wrong vehicle model or animation");
    Check(Field<int>(packet) == 0 && Field<int>(packet) == 0 && Field<int>(packet) == 3 &&
        Field<int>(packet) == 0 && Field<int>(packet) == 0, "Incorrect vehicle animation fields");
    const int team = Field<int>(packet);
    Check(!Field<bool>(packet) && Field<bool>(packet) == hidden_weapon, "Unexpected vehicle HUD or visibility flag");
    const bool stationary = client.StationaryVehicles.count(object) != 0;
    const int driver = stationary ? -1 : Field<int>(packet);
    const int passenger = stationary ? -1 : Field<int>(packet);
    const auto known = [&](int occupant) {
        return occupant == -1 || std::any_of(client.Soldiers.begin(), client.Soldiers.end(), [=](const auto &soldier) {
            return soldier.second == occupant;
        });
    };
    Check((driver == -1 && passenger == -1 && !stationary ? team == PLAYERTYPE_NEUTRAL :
        (team == PLAYERTYPE_NOD || team == PLAYERTYPE_GDI)) &&
        (driver == -1 || driver != passenger) && known(driver) && known(passenger),
        "Vehicle seats must be unique and refer to introduced soldiers");
    client.VehicleTeam[object] = team;
    client.VehicleDriver[object] = driver;
    client.VehiclePassenger[object] = passenger;
    Check(!Field<bool>(packet), "Unexpected vehicle delivery");
    Read_Vehicle_Defense(packet, client, object);
    Read_Vehicle_Frequent(packet, client, object);
    Check(client.VehicleFrames.at(object).Engine == (driver != -1), "Engine state disagrees with driver occupancy");
}

void Read_Soldier_Occasional(cPacket &packet, Join_Client_State &client, int object, int team = -1, int charge = 620)
{
    Join_Client_State::Defense state{Field<bool>(packet)};
    packet.Get_Bits(state.Health, 11);
    packet.Get_Bits(state.Shield, 11);
    ULONG shield_type;
    packet.Get_Bits(shield_type, 2);
    Check(shield_type == client.ShieldArmorCode, "The original shield save ID did not map to the network index");
    const int count = Field<int>(packet);
    const auto weapons = Fixture_Weapons(team, charge, client.RepairFixture);
    Check(count == static_cast<int>(weapons.size()), "Wrong size of the soldier inventory");
    for (const auto &weapon : weapons) {
        const int id = Field<int>(packet);
        const int rounds = Field<int>(packet);
        if (team >= 0) {
            const int starting = weapon.Total_Rounds();
            const bool spent = client.JoiningActiveCombat && rounds >= 0 && rounds <= starting;
            Check(id == weapon.DefinitionId && (rounds == starting || spent),
                "Incorrect weapon or ammunition in soldier creation for preset " + std::to_string(id));
        }
    }
    client.Vitals[object] = state;
}

void Read_Building(cPacket &packet, Join_Client_State &client, int object, bool rare)
{
    ULONG code;
    if (rare) {
        client.BuildingDestroyed[object] = Field<bool>(packet);
        client.BuildingPowered[object] = Field<bool>(packet);
        packet.Get_Bits(code, 4);
        Check(code <= 14 && (code < 8) == client.BuildingPowered[object], "Invalid building power or damage state");
    }
    Join_Client_State::Defense vitals{Field<bool>(packet)};
    packet.Get_Bits(vitals.Health, 11);
    packet.Get_Bits(vitals.Shield, 11);
    packet.Get_Bits(code, 2);
    Check(code == client.ShieldArmorCode && vitals.Shield == 5, "Building damage changed the shield or armor");
    client.BuildingVitals[object] = vitals;
}

void Read_Obelisk_Charge(cPacket &packet, Join_Client_State &client, int object)
{
    char model[32];
    char animation[32];
    packet.Get_Terminated_String(model, sizeof(model), true);
    packet.Get_Terminated_String(animation, sizeof(animation), true);
    const int frame = Field<int>(packet);
    Check(std::string(model) == "OBL_POWERUP" && std::string(animation) == "OBL_POWERUP.OBL_POWERUP" &&
        (frame == 0 || frame == 1) && Field<int>(packet) == 0 && Field<int>(packet) == 2 &&
        Field<int>(packet) == 0 && Field<int>(packet) == 0 && Field<int>(packet) == PLAYERTYPE_NEUTRAL &&
        !Field<bool>(packet), "Unexpected Obelisk charge effect");
    ULONG health, shield, armor;
    Check(!Field<bool>(packet), "The Obelisk effect should be indestructible");
    packet.Get_Bits(health, 11);
    packet.Get_Bits(shield, 11);
    packet.Get_Bits(armor, 2);
    Check(health == 512 && shield == 0 && armor == 0 && !Field<bool>(packet), "Invalid Obelisk effect payload");
    client.ObeliskFrames[object] = frame;
}

void Read_Charge_Rare(cPacket &packet, Join_Client_State &client, int object)
{
    char model[32];
    char animation[32];
    packet.Get_Terminated_String(model, sizeof(model), true);
    packet.Get_Terminated_String(animation, sizeof(animation), true);
    Check(std::string(model) == "charge" && *animation == 0 &&
        Field<int>(packet) == 0 && Field<int>(packet) == 0 && Field<int>(packet) == 3 &&
        Field<int>(packet) == 0 && Field<int>(packet) == 0, "Invalid C4 model or animation");
    const int team = Field<int>(packet);
    Check((team == PLAYERTYPE_NOD || team == PLAYERTYPE_GDI) && !Field<bool>(packet), "Invalid C4 team or HUD");
    const int ammo = Field<int>(packet);
    Check(ammo == 642 || ammo == 646 || ammo == 647, "Invalid C4 ammo preset");
    auto &charge = client.Charges[object];
    charge.Owner = Field<int>(packet);
    ULONG code;
    for (int axis = 0; axis < 3; ++axis) {
        packet.Get_Bits(code, 15); // Projectile velocity.
    }
    charge.Stuck = Field<bool>(packet);
    if (charge.Stuck) {
        charge.Position = Read_Join_Position(packet, client.MapCRC);
        charge.MCT = Field<bool>(packet);
        const bool attached = Field<bool>(packet);
        charge.AttachedObject = Field<int>(packet);
        if (attached) {
            Check(client.VehicleDriver.count(charge.AttachedObject) ||
                std::any_of(client.Soldiers.begin(), client.Soldiers.end(), [&](const auto &soldier) {
                    return soldier.second == charge.AttachedObject;
                }), "C4 attachment referenced an object before its creation");
            Vector3 offset;
            for (int axis = 0; axis < 3; ++axis) {
                packet.Get_Bits(code, 15);
                offset[axis] = 90.0f * (2.0f * code / 32767 - 1.0f);
            }
            Check(Field<int>(packet) == 0, "C4 attachment must use the root bone");
            charge.AttachedOffset = offset;
        }
        Check(!Field<bool>(packet), "C4 unexpectedly attached to an animated static object");
    }
}

void Read_Charge_Defense(cPacket &packet, Join_Client_State &client, int object)
{
    Check(!Field<bool>(packet), "C4 update had zero health");
    ULONG code;
    packet.Get_Bits(client.Charges.at(object).Health, 11);
    Check(client.Charges.at(object).Health <= 102, "C4 health exceeded its preset");
    packet.Get_Bits(code, 11);
    Check(code == 0, "Wrong shield strength on C4");
    packet.Get_Bits(code, 2);
    Check(code == 2, "Wrong shield index on C4");
}

void Receive_Join_Packet(cPacket &packet, Join_Client_State &client)
{
    const int object = Field<int>(packet);
    const auto dirty = Field<BYTE>(packet);
    const bool deleting = Field<bool>(packet);
    if (dirty == 0 && deleting) {
        client.Deleted.insert(object);
        client.Charges.erase(object);
        client.VehicleDriver.erase(object);
        client.VehiclePassenger.erase(object);
        client.VehicleTeam.erase(object);
        client.VehicleVitals.erase(object);
        client.VehicleFrames.erase(object);
        client.StationaryVehicles.erase(object);
        client.Aircraft.erase(object);
        client.HiddenWeapons.erase(object);
        client.ObeliskFrames.erase(object);
        client.SeatedSoldiers.erase(object);
        const auto still_seated = [=](const auto &vehicle) { return vehicle.second == object; };
        Check(std::none_of(client.VehicleDriver.begin(), client.VehicleDriver.end(), still_seated) &&
            std::none_of(client.VehiclePassenger.begin(), client.VehiclePassenger.end(), still_seated),
            "An occupant was deleted before its seat was cleared");
        const auto old_soldier = std::find_if(client.Soldiers.begin(), client.Soldiers.end(), [object](const auto &entry) {
            return entry.second == object;
        });
        if (old_soldier != client.Soldiers.end()) {
            client.Soldiers.erase(old_soldier);
        }
        const auto building = std::find_if(client.Buildings.begin(), client.Buildings.end(), [object](const auto &entry) {
            return entry.second == object;
        });
        if (building != client.Buildings.end()) {
            client.Buildings.erase(building);
            client.BuildingVitals.erase(object);
            client.BuildingDestroyed.erase(object);
            client.BuildingPowered.erase(object);
        }
        Check(packet.Is_Flushed(), "Unexpected data in object deletion");
        return;
    }
    if (client.Charges.count(object)) {
        Check(!deleting && (dirty == NetworkObjectClass::BIT_RARE || dirty == NetworkObjectClass::BIT_OCCASIONAL),
            "Incorrect C4 state update");
        if (dirty == NetworkObjectClass::BIT_RARE) {
            Read_Charge_Rare(packet, client, object);
        }
        Read_Charge_Defense(packet, client, object);
        Check(packet.Is_Flushed(), "Unexpected data in C4 state update");
        return;
    }
    if (client.ObeliskFrames.count(object)) {
        Check(!deleting && dirty == NetworkObjectClass::BIT_RARE, "Invalid Obelisk effect update");
        Read_Obelisk_Charge(packet, client, object);
        Check(packet.Is_Flushed(), "Unexpected data in Obelisk effect update");
        return;
    }
    if (client.BuildingVitals.count(object)) {
        Check(!deleting && (dirty == NetworkObjectClass::BIT_RARE || dirty == NetworkObjectClass::BIT_OCCASIONAL),
            "Incorrect building update");
        Read_Building(packet, client, object, dirty == NetworkObjectClass::BIT_RARE);
        Check(packet.Is_Flushed(), "Unexpected data in building update");
        return;
    }
    if (client.VehicleDriver.count(object)) {
        Check(!deleting && (dirty == NetworkObjectClass::BIT_RARE || dirty == NetworkObjectClass::BIT_OCCASIONAL ||
            dirty == NetworkObjectClass::BIT_FREQUENT),
            "Incorrect vehicle state update");
        if (dirty == NetworkObjectClass::BIT_RARE) {
            Read_Vehicle(packet, client, object);
        } else {
            if (dirty == NetworkObjectClass::BIT_OCCASIONAL) {
                Read_Vehicle_Defense(packet, client, object);
            }
            Read_Vehicle_Frequent(packet, client, object);
        }
        Check(packet.Is_Flushed(), "Unexpected data in vehicle state update");
        return;
    }
    if (dirty == NetworkObjectClass::BIT_OCCASIONAL && client.PlayerCounts.count(object)) {
        Read_Player_Counts(packet, client, object);
        Check(!deleting && packet.Is_Flushed(), "Incorrect cPlayer statistics update");
        return;
    }
    if (dirty == NetworkObjectClass::BIT_OCCASIONAL && client.TeamObjects.count(object)) {
        client.TeamScores[client.TeamObjects.at(object)] = Field<float>(packet);
        Check(!deleting && packet.Is_Flushed(), "Incorrect cTeam score update");
        return;
    }
    if (dirty == NetworkObjectClass::BIT_FREQUENT || dirty == NetworkObjectClass::BIT_OCCASIONAL) {
        Check(!deleting, "Unexpected deletion flag on soldier update");
        if (dirty == NetworkObjectClass::BIT_OCCASIONAL) {
            Read_Soldier_Occasional(packet, client, object);
        }
        Read_Soldier_Frequent(packet, client, object);
        Check(packet.Is_Flushed(), "Unexpected data in soldier update");
        return;
    }
    if (dirty == NetworkObjectClass::BIT_RARE) {
        if (const auto team = client.TeamObjects.find(object); team != client.TeamObjects.end()) {
            Read_Team_Counts(packet, client, team->second);
        } else {
            Read_Player(packet, client, object, false);
        }
        Check(!deleting && packet.Is_Flushed(), "Incorrect cTeam or cPlayer update");
        return;
    }
    Check(dirty == 15, "Unexpected object update in the join sequence");
    switch (Field<int>(packet)) {
    case 1010: { // cTeam.
        const int team = Field<int>(packet);
        Check(!deleting && client.Teams.insert(team).second && client.TeamObjects.emplace(object, team).second,
            "Incorrect team identity");
        Read_Team_Counts(packet, client, team);
        break;
    }
    case 1002: { // cPlayerKill.
        const int killer = Field<int>(packet);
        const int victim = Field<int>(packet);
        Check(deleting && client.Players.count(killer) && client.Players.count(victim), "Invalid kill message");
        client.KillMessages.emplace_back(killer, victim);
        break;
    }
    case 1008: { // cGameOptionsEvent.
        Check(client.Teams == std::set<int>{PLAYERTYPE_NOD, PLAYERTYPE_GDI}, "Teams must arrive before game options");
        Check_Game_Info(packet);
        Check(Field<int>(packet) == 23 && Field<int>(packet) == 1 &&
            Field<int>(packet) == 10 && Field<int>(packet) == 0, "Wrong second-tier game settings");
        ULONG flags;
        packet.Get_Bits(flags, 7);
        client.CanRepairBuildings = (flags & 4) != 0;
        WCHAR motd[100];
        packet.Get_Wide_Terminated_String(motd, 100, true);
        Check(std::u16string(motd) == u"Ready", "Wrong message of the day in game options");
        client.BaseDestructionEndsGame = Field<bool>(packet);
        Check(!Field<bool>(packet) && Field<int>(packet) == 0, "Incorrect beacon option or starting credits");
        const float remaining = Field<float>(packet);
        Check(remaining > 0 && remaining <= 1380.0f &&
            Field<int>(packet) == 1 && Field<uint32>(packet) == 0 && Field<uint32>(packet) == TestMapCRC,
            "The original game options packet had an incorrect footer");
        client.OptionsTime = remaining;
        client.MapCRC = TestMapCRC;
        break;
    }
    case 1011: // cPlayer.
        Check(!deleting, "The player object was immediately deleted");
        Read_Player(packet, client, object, true);
        break;
    case 1000: { // GameObj with factory data and all update tiers.
        const int preset = Field<int>(packet);
        if (preset == 310 || preset == 311 || preset == 312 || preset == 82080086) {
            Check(!deleting && !client.VehicleDriver.count(object), "Invalid vehicle creation");
            const auto position = Read_Join_Position(packet, client.MapCRC);
            const float yaw = Field<float>(packet);
            Check(Field<int>(packet) == -99999 && Field<int>(packet) == 0,
                "Vehicle creation must carry facing, server ownership and the lock owner");
            if (preset == 82080086) {
                client.HiddenWeapons.insert(object);
            }
            if (preset == 311) {
                client.Aircraft.insert(object);
            }
            if (preset == 312 || preset == 82080086) {
                client.StationaryVehicles.insert(object);
                client.VehicleFrames[object].Position = position;
                client.VehicleFrames[object].Yaw = yaw;
            }
            Read_Vehicle(packet, client, object);
            const auto &state = client.VehicleFrames.at(object);
            Check(state.Position == position && std::abs(state.Yaw - yaw) < 0.002f,
                "Vehicle creation does not match its current pose");
            break;
        }
        if (preset == 81960139) {
            Read_Join_Position(packet, client.MapCRC);
            Check(Field<float>(packet) == 0, "Invalid Obelisk effect facing");
            Read_Obelisk_Charge(packet, client, object);
            break;
        }
        if (preset == 621) {
            Check(!deleting, "C4 deleted on creation");
            Read_Join_Position_Y(packet, client.MapCRC);
            Check(std::isfinite(Field<float>(packet)), "Invalid C4 facing");
            Read_Charge_Rare(packet, client, object);
            Read_Charge_Defense(packet, client, object);
            break;
        }
        if (preset == 300 || preset == 301) {
            Check(!deleting && client.Buildings.emplace(preset, object).second, "Invalid building creation");
            Read_Join_Position_Y(packet, client.MapCRC);
            Read_Join_Position_Y(packet, client.MapCRC);
            ULONG radius;
            packet.Get_Bits(radius, 9);
            Check(radius == 51, "Building creation lost the collection sphere");
            Read_Building(packet, client, object, true);
            break;
        }
        const bool engineer = preset == 402 || preset == 403;
        const bool technician = preset == 404 || preset == 405;
        const int first_preset = client.MapCRC == NextMapCRC ? 410 : (technician ? 404 : (engineer ? 402 : 400));
        client.Y[object] = Read_Join_Position_Y(packet, client.MapCRC);
        const float facing = Field<float>(packet);
        const int owner = Field<int>(packet);
        Check(facing == 0 && client.Players.count(owner) == 1 && client.Soldiers.emplace(owner, object).second,
            "A soldier must follow the owning player object");
        char model[32];
        char animation[32];
        packet.Get_Terminated_String(model, sizeof(model));
        packet.Get_Terminated_String(animation, sizeof(animation), true);
        Check((preset == first_preset || preset == first_preset + 1) &&
            std::string(model) == (preset == first_preset ? "soldier0" : "soldier1") && *animation == 0,
            "The soldier did not use the current map's preset");
        Check(Field<int>(packet) == 0 && Field<int>(packet) == 0 && Field<int>(packet) == 3 &&
            Field<int>(packet) == 0 && Field<int>(packet) == 0 && Field<int>(packet) == preset - first_preset &&
            !Field<bool>(packet) && Field<int>(packet) == preset,
            "Incorrect soldier rare fields");
        Read_Soldier_Occasional(packet, client, object, preset - first_preset, technician ? 625 : (engineer ? 624 : 620));
        const auto &defense = client.Vitals.at(object);
        Check(!defense.Dead && (client.JoiningActiveCombat || (defense.Health == 102 && defense.Shield == 51)),
            "Incorrect spawn vitals");
        Read_Soldier_Frequent(packet, client, object);
        Check(client.JoiningActiveCombat || client.SeatedSoldiers.count(object) ||
            client.SelectedWeapon.at(object) == 600 + preset - first_preset,
            "The primary weapon must start equipped");
        break;
    }
    case 1012: { // cGameDataUpdateEvent.
        const int remaining = Field<int>(packet);
        const float limit = client.Round == 1 ? client.OptionsTime.value() : 1380.0f;
        Check(remaining > 0 && remaining <= limit && Field<int>(packet) == client.Round && !client.Soldiers.empty(),
            "Incorrect game clock after map load");
        client.GameDataTime = remaining;
        break;
    }
    case 1014: { // cScExplosionEvent.
        const int effect = Field<int>(packet);
        Check(deleting && (effect == 643 || effect == 649 || effect == 651), "Incorrect explosion definition");
        const auto position = Read_Join_Position(packet, client.MapCRC);
        const int owner = Field<int>(packet);
        (effect == 651 ? client.WreckOwners : effect == 649 ? client.DisarmOwners : client.ExplosionOwners).push_back(owner);
        if (effect == 643) {
            client.ExplosionPositions.push_back(position);
        }
        break;
    }
    case 1003: { // cWinEvent.
        client.LastWinner = Field<int>(packet);
        Check(deleting && (client.LastWinner == PLAYERTYPE_NOD || client.LastWinner == PLAYERTYPE_GDI) &&
            Field<int>(packet) == -99999 &&
            Field<int>(packet) == client.Round, "Incorrect round result");
        client.CycleEnded = Field<bool>(packet);
        client.LastWinReason = Field<int>(packet);
        client.LastWinDuration = Field<uint32>(packet);
        Check((client.LastWinReason == 2 && client.LastWinDuration == 1380) ||
              (client.LastWinReason == 3 && client.LastWinDuration < 1380),
            "Incorrect reason or duration for round end");
        WCHAR mvp[64];
        packet.Get_Wide_Terminated_String(mvp, 64, true);
        Check(*mvp == 0 && Field<int>(packet) == 0 && Field<uint32>(packet) == 0, "Incorrect MVP or mod data");
        client.MapCRC = Field<uint32>(packet);
        ++client.Round;
        client.GameDataTime.reset();
        break;
    }
    default:
        throw std::runtime_error("Unexpected class in original join sequence");
    }
    Check(packet.Is_Flushed(), "An initial object did not match the original packet layout");
}

void Receive_First_Join(cPacket &packet) { Receive_Join_Packet(packet, FirstJoinClient); }
void Receive_Second_Join(cPacket &packet) { Receive_Join_Packet(packet, SecondJoinClient); }
void Receive_Late_Join(cPacket &packet) { Receive_Join_Packet(packet, LateJoinClient); }
void Receive_Loading_Join(cPacket &packet) { Receive_Join_Packet(packet, LoadingJoinClient); }

template<class CheckReady>
void Pump_Clients(std::initializer_list<cConnection *> connections, CheckReady ready)
{
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    do {
        for (auto *connection : connections) {
            connection->Service_Read();
            connection->Service_Send(true);
        }
        if (ready()) {
            return;
        }
        std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("Timed out waiting for the original FDS join sequence");
}

void Connect_Join_Client(cConnection &client, const WCHAR *name, const WCHAR *password, uint32 key,
    Client_Packet_Handler handler)
{
    client.Init_As_Client(htonl(INADDR_LOOPBACK), JoinPort);
    client.Set_Bandwidth_Budget_Out(TestBandwidth);
    client.Install_Accept_Handler([] {});
    client.Install_Refusal_Handler(Refused);
    client.Install_Client_Packet_Handler(handler);
    cPacket request;
    request.Add_Wide_Terminated_String(name);
    request.Add_Wide_Terminated_String(password, true);
    request.Add(key);
    request.Add(TestBandwidth);
    client.Connect_Cs(request);
}

void Send_Bio(cConnection &client, const WCHAR *name, int team, int id_offset, const char *map)
{
    const int owner = client.Get_Local_Id();
    cPacket packet;
    packet.Add(FirstControlObject + (owner - 1) * 100000 + id_offset);
    packet.Add(static_cast<BYTE>(15));
    packet.Add(false);
    packet.Add(1026); // NETCLASSID_BIOEVENT.
    packet.Add(owner);
    packet.Add_Wide_Terminated_String(name);
    packet.Add(team);
    packet.Add(0u); // Clan ID.
    packet.Add_Terminated_String(map);
    client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, SEND_RELIABLE);
}

void Send_Loading(cConnection &client, int id_offset, bool loading)
{
    const int owner = client.Get_Local_Id();
    cPacket packet;
    packet.Add(FirstControlObject + (owner - 1) * 100000 + id_offset);
    packet.Add(static_cast<BYTE>(15));
    packet.Add(false);
    packet.Add(1027); // NETCLASSID_LOADINGEVENT.
    packet.Add(owner);
    packet.Add(loading);
    client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, SEND_RELIABLE);
}

void Check_Vehicle_Transport(const HeadlessCollision &collision, const HeadlessJoinData &data)
{
    Check(collision.Vehicle_Hull(0).Extent == Vector3(0.55f, 0.28f, 0.45f),
        "Vehicle simulation did not use the W3D WorldBox");
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the vehicle test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection first;
    cConnection second;
    cConnection late;
    cConnection full_vehicle_observer;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second, &late, &full_vehicle_observer}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(first, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.Soldiers.size() == 2 && SecondJoinClient.GameDataTime; });
    const int driver = FirstJoinClient.Soldiers.at(1);
    const int distant = FirstJoinClient.Soldiers.at(2);
    Check(FirstJoinClient.VehicleDriver.size() == 1, "Placed vehicle did not join the map");
    const int vehicle = FirstJoinClient.VehicleDriver.begin()->first;
    Check(FirstJoinClient.VehicleVitals.at(vehicle).Health == 128 && FirstJoinClient.VehicleVitals.at(vehicle).Shield == 51,
        "Placed vehicle lost its saved defense state");
    Check(FirstJoinClient.VehicleFrames.at(vehicle).Rounds == 0, "An unarmed vehicle reported ammunition");
    constexpr ULONG action = 1u << ControlClass::BOOLEAN_ACTION;
    const auto send_control = [&](cConnection &client, int soldier, bool create, ULONG buttons,
                                  bool throttle = false, ULONG turn = 128, bool reverse = false,
                                  ULONG lift = 128, ULONG strafe = 128) {
        const int peer = client.Get_Local_Id();
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject + (peer - 1) * 100000, create ? peer : 0, soldier,
            {0, -8, 1.62f}, 21.0f, 8, buttons, 0, throttle, turn, reverse, lift, strafe);
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
        session.Advance(50ms);
    };
    const auto &observer = SecondJoinClient.VehicleFrames.at(vehicle);
    const auto start = observer.Position;
    send_control(second, distant, true, action);
    pump([&] { return SecondJoinClient.Y.count(distant); });
    Check(SecondJoinClient.VehicleDriver.at(vehicle) == -1, "Distant player entered a vehicle");
    send_control(first, driver, true, action);
    pump([&] { return FirstJoinClient.VehicleDriver.at(vehicle) == driver &&
        SecondJoinClient.VehicleDriver.at(vehicle) == driver; });
    Check(observer.Engine && observer.Position == start, "Entering should enable the engine at the parked position");

    const auto &definition = collision.Level().Vehicles().front();
    if (definition.Aircraft) {
        const auto &attitude = definition.Attitude;
        Check(attitude.Pitch.Limit == 0.20f && attitude.Pitch.Gain == 42 && attitude.Pitch.Damping == 12 &&
            attitude.Roll.Limit == 0.31f && attitude.Roll.Gain == 40 && attitude.Roll.Damping == 11,
            "VTOL did not use the aircraft's saved pitch and roll controller");
        const auto ascend = [&](int samples) {
            for (int i = 0; i < samples; ++i) {
                send_control(first, driver, false, 0, false, 128, false, 255);
            }
        };
        ascend(12);
        pump([&] { return observer.Position.Z > start.Z + 1.5f && observer.Velocity.Z > 2; });
        Check((observer.Axes & 0x0000ff00u) == 0x0000ff00u, "The original vertical axis was not replicated");
        send_control(first, driver, false, action);
        Check(SecondJoinClient.VehicleDriver.at(vehicle) == driver, "Midair exit was accepted");

        ascend(76);
        pump([&] { return observer.Position.Z > 19.1f && std::abs(observer.Velocity.Z) < 0.015f; });
        Check(observer.Position.Z < 19.53f, "Aircraft hull exceeded the world ceiling");
        const auto before_strafe = observer.Position;
        const float hover_height = observer.Position.Z;
        for (int i = 0; i < 5; ++i) {
            send_control(first, driver, false, 0, true, 180, true, 128, 0);
        }
        pump([&] { return observer.Yaw > 0.12f && observer.Velocity.Y < -1.0f; });
        Check((observer.Axes & 0x00ff0000u) == 0, "Aircraft strafe was not replicated");
        for (int i = 0; i < 15; ++i) {
            session.Advance(100ms);
        }
        pump([&] {
            return observer.Velocity.Length2() < 0.0005f && observer.AngularVelocity.Length2() < 0.0005f &&
                std::abs(observer.Pitch) < 0.01f && std::abs(observer.Roll) < 0.01f;
        });
        Check(observer.Position.X < before_strafe.X - 0.35f && observer.Position.Y < before_strafe.Y - 0.35f &&
            observer.Position.Z == hover_height && SecondJoinClient.VehicleDriver.at(vehicle) == driver,
            "Aircraft did not strafe, hover on input timeout, or retain its occupant during flight");

        for (int i = 0; i < 75; ++i) {
            send_control(first, driver, false, 0, false, 128, false, 0);
        }
        pump([&] { return observer.Position.Z < 0.42f && std::abs(observer.Velocity.Z) < 0.015f; });
        Check(observer.Position.Z > 0.18f, "Aircraft crossed the ground while landing");
        send_control(first, driver, false, action);
        pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == -1 && !observer.Engine; });
        session.Advance(100ms);
        send_control(first, driver, false, action);
        pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == driver; });
        ascend(24);
        for (int i = 0; i < 6; ++i) {
            send_control(first, driver, false, 0, true);
        }
        pump([&] {
            const auto &pilot = FirstJoinClient.VehicleFrames.at(vehicle);
            return observer.Position.Z > 3 && observer.Pitch > 0.08f && observer.Pitch < attitude.Pitch.Limit &&
                std::abs(observer.Roll) < 0.01f && observer.AngularVelocity.Y > 0.12f &&
                pilot.Pitch == observer.Pitch && pilot.AngularVelocity == observer.AngularVelocity;
        });

        Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
        pump([&] { return LateJoinClient.OptionsTime.has_value(); });
        Send_Bio(late, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
        pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.VehicleDriver.count(vehicle); });
        const auto &late_frame = LateJoinClient.VehicleFrames.at(vehicle);
        Check(LateJoinClient.SeatedSoldiers.count(driver) && LateJoinClient.VehicleDriver.at(vehicle) == driver &&
            late_frame.Position == observer.Position && late_frame.Pitch == observer.Pitch &&
            late_frame.AngularVelocity == observer.AngularVelocity,
            "Late join missed the aircraft's pitch, angular velocity or seated pilot");

        for (int i = 0; i < 9; ++i) {
            send_control(first, driver, false, 0, true, 0, true);
        }
        pump([&] {
            const auto &rate = observer.AngularVelocity;
            const float forward_rate = rate.X * std::cos(observer.Yaw) + rate.Y * std::sin(observer.Yaw);
            return observer.Pitch < -0.07f && observer.Roll > 0.15f && observer.Roll < attitude.Roll.Limit &&
                forward_rate > 0.15f && rate.Z < -0.5f;
        });
        join.Disconnected(1);
        pump([&] { return SecondJoinClient.Deleted.count(driver) && !observer.Engine; });
        const auto abandoned_pose = observer.Position;
        float descent_speed = 0;
        for (int i = 0; i < 30; ++i) {
            session.Advance(100ms);
            pump([&] { return true; });
            descent_speed = std::min(descent_speed, observer.Velocity.Z);
        }
        pump([&] { return observer.Position.Z < 0.42f && std::abs(observer.Velocity.Z) < 0.015f; });
        Check(descent_speed < -2 && observer.Position.Z > 0.18f && SecondJoinClient.VehicleDriver.at(vehicle) == -1 &&
            observer.AngularVelocity.Length2() < 0.0005f && std::abs(observer.Pitch) < 0.04f && std::abs(observer.Roll) < 0.04f,
            "Unpiloted aircraft failed to come down to the floor");
        Check(observer.Position.X == abandoned_pose.X && observer.Position.Y == abandoned_pose.Y,
            "Unpiloted aircraft drifted from its landing position");
        return;
    }

    for (int i = 0; i < 30; ++i) {
        send_control(first, driver, false, 0, true);
    }
    session.Advance(100ms);
    pump([&] { return observer.Position.X > -5.2f && std::abs(observer.Velocity.X) < 0.08f; });
    Check(observer.Position.X < -4.8f && observer.Position.X > start.X + 0.9f,
        "Vehicle hull did not stop at the static vehicle-only wall");
    Check((observer.Axes & 0x00ffff00u) == 0x00808000u, "Ground vehicle replicated strafe or lift");
    const auto at_wall = observer.Position;
    const auto at_wall_yaw = observer.Yaw;

    Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
    pump([&] { return LateJoinClient.OptionsTime.has_value(); });
    Send_Bio(late, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.VehicleDriver.count(vehicle); });
    Check(LateJoinClient.VehicleDriver.at(vehicle) == driver && LateJoinClient.SeatedSoldiers.count(driver),
        "A later client did not receive the occupied driver seat");
    Check(LateJoinClient.VehicleFrames.at(vehicle).Position == at_wall,
        "A later client did not receive the vehicle's current position");
    const int passenger = LateJoinClient.Soldiers.at(3);
    send_control(late, passenger, true, action);
    pump([&] { return LateJoinClient.VehiclePassenger.at(vehicle) == passenger; });
    Check(LateJoinClient.VehicleDriver.at(vehicle) == driver, "An ally displaced the current driver");
    send_control(late, passenger, false, 0, true, 0);
    for (int i = 0; i < 5; ++i) {
        session.Advance(100ms);
    }
    pump([&] { return LateJoinClient.SeatedSoldiers.count(passenger); });
    Check(observer.Position == at_wall && observer.Yaw == at_wall_yaw && std::abs(observer.AngularVelocity.Z) < 0.015f,
        "A passenger steered the vehicle");

    LoadingJoinClient = {};
    Connect_Join_Client(full_vehicle_observer, u"Loading", u"testpass", JoinKey, Receive_Loading_Join);
    pump([&] { return LoadingJoinClient.OptionsTime.has_value(); });
    Send_Bio(full_vehicle_observer, u"Loading", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LoadingJoinClient.GameDataTime && LoadingJoinClient.VehiclePassenger.count(vehicle); });
    const int third_ally = LoadingJoinClient.Soldiers.at(4);
    send_control(full_vehicle_observer, third_ally, true, action);
    Check(LoadingJoinClient.VehicleDriver.at(vehicle) == driver &&
        LoadingJoinClient.VehiclePassenger.at(vehicle) == passenger &&
        LoadingJoinClient.SeatedSoldiers.count(passenger) && !LoadingJoinClient.SeatedSoldiers.count(third_ally),
        "The later client did not receive both seats or entered a full vehicle");
    join.Disconnected(4);
    pump([&] { return SecondJoinClient.Deleted.count(third_ally); });

    for (int i = 0; i < 7; ++i) {
        send_control(first, driver, false, 0, true, 255, true);
    }
    pump([&] {
        return observer.Position.X < at_wall.X - 0.22f && observer.Yaw < -0.08f && observer.AngularVelocity.Z < -0.1f;
    });
    for (int i = 0; i < 13; ++i) {
        session.Advance(100ms);
    }
    pump([&] { return observer.Velocity.Length2() < 0.0005f && std::abs(observer.AngularVelocity.Z) < 0.015f; });
    const auto stopped = observer.Position;
    const float stopped_yaw = observer.Yaw;
    send_control(second, driver, false, 0, true, 0);
    session.Advance(100ms);
    pump([&] { return FirstJoinClient.VehicleFrames.at(vehicle).Position == stopped; });
    Check(observer.Position == stopped && observer.Yaw == stopped_yaw, "A different peer moved the parked vehicle");

    send_control(first, driver, false, action);
    const float exit_y = stopped.Y + 0.5f * std::sin(stopped_yaw) - 0.65f * std::cos(stopped_yaw);
    pump([&] { return LateJoinClient.VehicleDriver.at(vehicle) == -1 &&
        std::abs(LateJoinClient.Y.at(driver) - exit_y) <= 0.18f; });
    Check(!observer.Engine && observer.Position == stopped && LateJoinClient.VehiclePassenger.at(vehicle) == passenger &&
        LateJoinClient.VehicleTeam.at(vehicle) == PLAYERTYPE_NOD, "Driver exit changed the passenger seat, team or pose");
    send_control(late, passenger, false, 0, true);
    Check(!observer.Engine && observer.Position == stopped, "An unpiloted vehicle accepted passenger input");
    send_control(first, driver, false, action);
    pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == driver; });
    join.Disconnected(1);
    pump([&] { return SecondJoinClient.Deleted.count(driver) && SecondJoinClient.VehicleDriver.at(vehicle) == -1 &&
        SecondJoinClient.VehiclePassenger.at(vehicle) == passenger; });
    send_control(late, passenger, false, action);
    pump([&] { return SecondJoinClient.VehiclePassenger.at(vehicle) == -1; });
    Check(SecondJoinClient.VehicleTeam.at(vehicle) == PLAYERTYPE_NEUTRAL && !observer.Engine,
        "The vehicle did not become neutral after the last passenger left");
    session.Reset_Map(maps.front().Collision);
    pump([&] { return SecondJoinClient.Deleted.count(vehicle); });
}

void Check_Vtol_Latency_Correction()
{
    const Vector3 vertical(0, 0, 1);
    const auto yaw = [&](float angle) { return Axis_To_Quat(vertical, angle * WWMATH_PI / 180); };
    const Vector3 server(-54.932f, 74.973f, 11.775f);
    const Vector3 predicted(-54.926f, 74.974f, 11.876f);
    const auto orientation = yaw(41.8f);
    const auto old_pose = Match_Rigid_Body_History_Pose(server, orientation, predicted, yaw(-2), predicted, yaw(3));
    const auto turn = Match_Rigid_Body_History_Pose(server, orientation, predicted, yaw(38), predicted, -yaw(46));
    Check(turn.Fraction > 0.45f && turn.Fraction < 0.50f && turn.ErrorSquared < old_pose.ErrorSquared,
        "VTOL history did not match the angle of a turn in place");

    const auto error = orientation / yaw(-2);
    const float distance = (server - predicted).Length2();
    Check(distance > 0.01f && Rigid_Body_Needs_Rotation_Correction(error) &&
        Rigid_Body_Should_Snap(distance, 0, error, true) && !Rigid_Body_Should_Snap(distance, 0, error, false),
        "A small position error and large turn should use smooth VTOL correction");
    Check(Rigid_Body_Should_Snap(9.1f, 0, yaw(0), false) && !Rigid_Body_Needs_Rotation_Correction(yaw(0.06f)),
        "A VTOL must still recover from a large position error and ignore quaternion quantization noise");
}

void Check_Authored_Aircraft_Flight(const HeadlessCollision &collision)
{
    const auto &definition = collision.Level().Vehicles().front();
    Check(definition.Flight && definition.Flight->Mass == 1500 && definition.Flight->GravityScale == 1.25f &&
        definition.Flight->AirDrag == 75 && definition.Flight->VerticalForce == 35000 &&
        definition.Flight->HorizontalForce == 30000 && definition.Flight->MaxYawRate == 2.2f &&
        definition.Flight->YawGain == 6, "VTOL did not load the saved flight forces and yaw response");
    HeadlessSimulation simulation(collision);
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "Could not spawn the VTOL flight test pilot");
    simulation.Set_Vehicle_Seat(0, 0, 1, definition.Transform.Get_Translation());
    const auto &state = simulation.Vehicle_State(0);
    const auto advance = [&](int ticks) {
        for (int tick = 0; tick < ticks; ++tick) {
            simulation.Advance(HeadlessSimulation::TickInterval);
        }
    };

    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 1));
    advance(1);
    Check(state.Velocity.Z > 0.45f && state.Velocity.Z < 0.47f, "VTOL takeoff ignored lift divided by mass");
    advance(69);
    const float climb_speed = state.Velocity.Z;
    const float release_height = state.Transform.Get_Translation().Z;
    Check(climb_speed > 10 && climb_speed < 11.3f, "VTOL climb did not follow preset thrust, damping and drag");
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    advance(12);
    Check(state.Velocity.Z > 6 && state.Velocity.Z < climb_speed &&
        state.Transform.Get_Translation().Z > release_height + 1.7f,
        "VTOL should ease into a hover with the original vertical damping");
    float height = state.Transform.Get_Translation().Z;
    for (int i = 0; i < 160; ++i) {
        advance(1);
        const float next = state.Transform.Get_Translation().Z;
        Check(next >= height && state.Velocity.Z >= 0, "VTOL reversed during the climb-to-hover transition");
        height = next;
    }
    Check(height < 19 && state.Velocity.Z < 0.08f, "VTOL did not settle into a hover below the ceiling");

    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0), 1);
    advance(1);
    Check(state.AngularVelocity.Z > 0.20f && state.AngularVelocity.Z < 0.28f,
        "VTOL yaw did not accelerate toward the preset rate");
    advance(19);
    const float yaw_rate = state.AngularVelocity.Z;
    const float heading = state.Transform.Get_Z_Rotation();
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    advance(1);
    Check(yaw_rate > 1.8f && yaw_rate < 2.2f && state.AngularVelocity.Z < yaw_rate &&
        state.AngularVelocity.Z > 1.5f && state.Transform.Get_Z_Rotation() > heading,
        "VTOL yaw should decay when the pilot releases the control");
    advance(110);

    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0), 1);
    advance(65);
    const auto body_yaw = [&] { return Vector3::Dot_Product(state.AngularVelocity, state.Transform.Get_Z_Vector()); };
    const float banked_rate = body_yaw();
    Check(state.Transform.Get_Y_Vector().Z < -0.20f && banked_rate > 2.16f && banked_rate < 2.25f &&
        std::abs(state.AngularVelocity.Z - banked_rate) > 0.02f,
        "VTOL yaw should use the banked fuselage axis and the preset rate on that axis, bank " +
        std::to_string(state.Transform.Get_Y_Vector().Z) + ", body rate " + std::to_string(banked_rate) +
        ", world rate " + std::to_string(state.AngularVelocity.Z));
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    for (int tick = 0; tick < 35; ++tick) {
        const float previous_heading = state.Transform.Get_Z_Rotation();
        advance(1);
        const float turn = std::remainder(state.Transform.Get_Z_Rotation() - previous_heading, 2 * WWMATH_PI);
        Check(turn >= 0, "A banked VTOL reversed heading while coasting out of a turn");
    }
    Check(body_yaw() > 0 && body_yaw() < 0.15f, "The body-axis yaw did not decay after steering release");
    advance(95);

    simulation.Set_Vehicle_Input(0, Vector3(1, 0, 0));
    advance(1);
    Check(std::hypot(state.Velocity.X, state.Velocity.Y) < 0.01f,
        "A level VTOL applied forward thrust before pitching");
    advance(24);
    const float forward_speed = std::hypot(state.Velocity.X, state.Velocity.Y);
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    advance(10);
    const float coasting = std::hypot(state.Velocity.X, state.Velocity.Y);
    Check(forward_speed > 2.5f && coasting > 0.9f * forward_speed && coasting < forward_speed,
        "VTOL forward speed did not follow tilt-scaled thrust and air drag");
}

void Check_Vehicle_Contacts(const HeadlessCollision &collision)
{
    const auto &definitions = collision.Level().Vehicles();
    Check(definitions.size() == 3 && definitions[2].Aircraft && definitions[2].UsesVehiclePhysics,
        "The parked aircraft needs an original vehicle hull and packet type");
    HeadlessSimulation simulation(collision);
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD) && simulation.Spawn_Soldier(2, PLAYERTYPE_NOD) &&
        simulation.Spawn_Soldier(3, PLAYERTYPE_GDI), "Could not spawn the dynamic collision test actors");
    const auto advance = [&](int ticks) {
        for (int tick = 0; tick < ticks; ++tick) {
            simulation.Advance(HeadlessSimulation::TickInterval);
        }
    };
    const auto &first = simulation.Vehicle_State(0);
    const auto &second = simulation.Vehicle_State(1);
    const auto &aircraft = simulation.Vehicle_State(2);
    simulation.Set_Vehicle_Seat(0, 0, 1, first.Transform.Get_Translation());

    simulation.Set_Move_Input(2, Vector2(-1, 0));
    advance(35);
    const auto soldier_x = simulation.Find_Soldier(2)->Position.X;
    Check(soldier_x > -6.22f && soldier_x < -6.12f, "Infantry moved through the parked chassis");
    simulation.Set_Move_Input(2, Vector2(0, 0));
    simulation.Set_Vehicle_Input(0, Vector3(1, 0, 0));
    advance(32);
    Check(std::abs(first.Transform.Get_Translation().X + 7.02f) < 0.03f &&
        std::abs(simulation.Find_Soldier(2)->Position.X - soldier_x) < 0.001f,
        "Driving through a standing soldier was not blocked");

    simulation.Set_Soldier_Solid(2, false);
    advance(70);
    const auto at_car = first.Transform.Get_Translation();
    Check(at_car.X > -6.21f && at_car.X < -6.06f && std::abs(first.Velocity.X) < 0.01f,
        "A non-solid soldier blocked traffic or the first car crossed the second hull");

    simulation.Set_Vehicle_Input(0, Vector3(-1, 0, 0));
    advance(18);
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    advance(18);
    const float first_start = first.Transform.Get_Translation().X;
    const float second_start = second.Transform.Get_Translation().X;
    simulation.Set_Vehicle_Seat(1, 0, 3, second.Transform.Get_Translation());
    simulation.Set_Vehicle_Input(0, Vector3(1, 0, 0));
    simulation.Set_Vehicle_Input(1, Vector3(-1, 0, 0));
    advance(45);
    const float first_end = first.Transform.Get_Translation().X;
    const float second_end = second.Transform.Get_Translation().X;
    Check(first_end > first_start + 0.2f && second_end < second_start - 0.2f &&
        second_end - first_end > 1.10f && second_end - first_end < 1.18f,
        "Opposing traffic interpenetrated during the same tick");

    simulation.Set_Vehicle_Input(1, Vector3(0, 0, 0));
    simulation.Set_Vehicle_Input(0, Vector3(-1, 0, 0));
    advance(100);
    const auto at_aircraft = first.Transform.Get_Translation();
    Check(at_aircraft.X > -7.82f && at_aircraft.X < -7.63f && std::abs(first.Velocity.X) < 0.01f &&
        aircraft.Transform.Get_Translation() == definitions[2].Transform.Get_Translation(),
        "The parked aircraft did not block the ground vehicle without moving");
}

void Check_Ground_Suspension(const HeadlessCollision &collision)
{
    const auto &definition = collision.Level().Vehicles().front();
    Check(definition.Suspension && definition.Suspension->Mass == 200 && definition.Suspension->GravityScale == 1.2f &&
        definition.Suspension->Spring == 3000 && definition.Suspension->Damping == 350 &&
        definition.Suspension->Travel == 0.50f && definition.Suspension->MomentArm == 0.07f,
        "Ground vehicle did not load the saved suspension physics definition");
    const auto &springs = collision.Vehicle_Springs(0);
    Check(springs.size() == 4 && springs.front().Transform.Get_Translation() == Vector3(0.42f, 0.24f, -0.22f),
        "Ground suspension lost its W3D spring pivots or loaded a fake wheel");
    Check(springs[0].Steering == 1 && springs[1].Steering == 0, "Wheel steering flags were not loaded");
    Check(definition.Drive.EngineTorque == 900 && definition.Drive.Drag == 6 &&
        definition.Drive.GearCount == 1 && definition.Drive.GearRatios.front() == 2 &&
        springs.front().Driven && std::abs(springs.front().Radius - 0.25f) < 0.0001f,
        "The original ground drivetrain or wheel radius was not loaded");

    HeadlessSimulation simulation(collision);
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "Could not spawn the suspension test driver");
    simulation.Set_Vehicle_Seat(0, 0, 1, definition.Transform.Get_Translation());
    const auto &vehicle = simulation.Vehicle_State(0);
    const auto advance = [&](int ticks) {
        for (int tick = 0; tick < ticks; ++tick) {
            simulation.Advance(HeadlessSimulation::TickInterval);
        }
    };
    advance(9);
    Check(vehicle.Velocity.Z > 0.1f && vehicle.AngularVelocity.Length2() > 0.01f,
        "The wheel contacts did not lift or rotate the chassis");
    advance(120);
    const auto settled = vehicle.Transform.Get_Translation();
    const auto nose = vehicle.Transform.Get_X_Vector();
    const auto left = vehicle.Transform.Get_Y_Vector();
    Check(settled.Z > 0.75f && settled.Z < 0.95f && nose.Z > 0.13f && nose.Z < 0.23f &&
        left.Z > 0.08f && left.Z < 0.18f, "The suspension failed to align the chassis with the incline");
    Check(std::abs(vehicle.Velocity.Z) < 0.005f && vehicle.AngularVelocity.Length2() < 0.0001f,
        "Damping did not settle the chassis");

    simulation.Set_Vehicle_Input(0, Vector3(0.35f, 0, 0));
    advance(33);
    const auto uphill = vehicle.Transform.Get_Translation();
    Check(uphill.X > settled.X + 1 && uphill.Z > settled.Z + 0.15f,
        "The suspended chassis failed to follow the uphill road");
    const auto &hull = simulation.Vehicle_Bounds(0);
    Check(!collision.Sweep_Box(hull, Vector3(0, 0, 0), COLLISION_TYPE_VEHICLE | COLLISION_TYPE_PHYSICAL),
        "The rotated suspension hull penetrated the incline");
    const float speed = vehicle.Velocity.X;
    simulation.Set_Vehicle_Input(0, Vector3(0, 0, 0));
    advance(4);
    const float coasting = vehicle.Velocity.X;
    Check(coasting > 0.9f * speed && coasting < speed, "Releasing the accelerator should allow the car to coast");
    simulation.Set_Vehicle_Input(0, Vector3(-1, 0, 0));
    advance(4);
    Check(vehicle.Velocity.X > 0 && vehicle.Velocity.X < coasting - 0.1f,
        "Opposite throttle should brake the car before engaging reverse");
}

void Check_Track_Steering(const HeadlessCollision &collision)
{
    const auto &definition = collision.Level().Vehicles().front();
    Check(definition.Tracked && definition.Drive.EngineTorque == 500 && definition.Drive.TrackTurnTorqueScale == 0.5f,
        "The tracked vehicle lost its differential drive definition");
    const auto &springs = collision.Vehicle_Springs(0);
    Check(springs.size() == 4 && springs[0].Track == 1 && springs[3].Track == -1,
        "Left and right track flags were not loaded");

    HeadlessSimulation simulation(collision);
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "Could not spawn the track steering test driver");
    simulation.Set_Vehicle_Seat(0, 0, 1, definition.Transform.Get_Translation());
    for (int step = 0; step < 15; ++step) {
        simulation.Advance(100ms);
    }
    const auto &vehicle = simulation.Vehicle_State(0);
    const auto start = vehicle.Transform.Get_Translation();
    simulation.Set_Vehicle_Input(0, Vector3(0, 1, 0));
    simulation.Advance(100ms);
    Check(vehicle.Transform.Get_Z_Rotation() > 0.05f && vehicle.AngularVelocity.Z > 0.1f &&
        std::hypot(vehicle.Transform.Get_Translation().X - start.X, vehicle.Transform.Get_Translation().Y - start.Y) < 0.04f,
        "An independent strafe input should rotate the tracks without forward throttle");
}

void Check_Ground_Impact(const HeadlessCollision &collision, bool glancing)
{
    const auto &definitions = collision.Level().Vehicles();
    Check(definitions.size() == 2 && definitions[0].Suspension && definitions[0].Suspension->Mass == 200 &&
        definitions[1].Suspension && definitions[1].Suspension->Mass == 400,
        "Impact test vehicles need different saved masses");
    HeadlessSimulation simulation(collision);
    Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "Could not spawn the collision test driver");
    const auto &first = simulation.Vehicle_State(0);
    const auto &second = simulation.Vehicle_State(1);
    simulation.Set_Vehicle_Seat(0, 0, 1, first.Transform.Get_Translation());
    const auto tick = [&] { simulation.Advance(HeadlessSimulation::TickInterval); };
    for (int step = 0; step < 50; ++step) {
        tick();
    }

    const float second_start = second.Transform.Get_Translation().X;
    simulation.Set_Vehicle_Input(0, Vector3(0.55f, 0, 0));
    float incoming = 0;
    for (int step = 0; step < 75 && !second.GroundMotion; ++step) {
        incoming = first.Velocity.X;
        tick();
    }
    Check(second.GroundMotion && second.Driver() == 0 && second.Velocity.X > 0.7f &&
        first.Velocity.X > 0 && first.Velocity.X < incoming,
        "A ground vehicle impact did not transfer momentum to the heavier parked body");
    Check(std::abs(200 * first.Velocity.X + 400 * second.Velocity.X - 200 * incoming) < 60,
        "The two ground bodies did not exchange equal and opposite linear impulses");
    if (glancing) {
        Check(first.AngularVelocity.Z > 0.1f && second.AngularVelocity.Z > 0.1f,
            "An off-center hit did not rotate both chassis around their centers");
    } else {
        Check(std::abs(first.AngularVelocity.Z) < 0.02f && std::abs(second.AngularVelocity.Z) < 0.02f,
            "A centered hit introduced spurious yaw");
    }

    const auto impact_revision = second.GroundMotionRevision;
    simulation.Set_Vehicle_Seat(0, 0, 0, first.Transform.Get_Translation());
    simulation.Set_Soldier_Solid(1, false);
    for (int step = 0; step < 250 && second.GroundMotion; ++step) {
        tick();
    }
    const auto parked = second.Transform.Get_Translation();
    Check(!second.GroundMotion && second.Velocity.Length2() == 0 && second.AngularVelocity.Length2() == 0 &&
        parked.X > second_start + 0.3f && second.GroundMotionRevision > impact_revision,
        "The unoccupied vehicle did not roll away and return to rest");
    const Vector3 still(0, 0, 0);
    CastResultStruct overlap;
    CollisionMath::Collide(simulation.Vehicle_Bounds(0), still, simulation.Vehicle_Bounds(1), still, &overlap);
    tick();
    Check(!overlap.StartBad && second.Transform.Get_Translation() == parked,
        "The vehicle hulls overlapped or the resting vehicle moved again");
}

void Check_Tire_Traction(const HeadlessCollision &firm, const HeadlessCollision &slippery,
    const HeadlessCollision &high_drag)
{
    const auto measure = [](const HeadlessCollision &collision) {
        HeadlessSimulation simulation(collision);
        Check(simulation.Spawn_Soldier(1, PLAYERTYPE_NOD), "Could not spawn the tire traction test driver");
        simulation.Set_Vehicle_Seat(0, 0, 1, collision.Level().Vehicles().front().Transform.Get_Translation());
        for (int step = 0; step < 15; ++step) {
            simulation.Advance(100ms);
        }
        simulation.Set_Vehicle_Input(0, Vector3(0.55f, 0, 0));
        for (int step = 0; step < 4; ++step) {
            simulation.Advance(100ms);
        }
        return simulation.Vehicle_State(0).Velocity.X;
    };
    const float firm_speed = measure(firm);
    Check(firm_speed > 2 && measure(slippery) < firm_speed * 0.5f && measure(high_drag) < firm_speed * 0.8f,
        "The contacted W3D surface did not control tire friction and rolling drag");
}

bool Has_Combat_Counts(const Join_Client_State &client, int killer, int victim, int killer_team, int victim_team)
{
    using Counts = std::pair<int, int>;
    return client.PlayerCounts.at(client.Players.at(killer)) == Counts{1, 0} &&
        client.PlayerCounts.at(client.Players.at(victim)) == Counts{0, 1} &&
        client.TeamCounts.at(killer_team) == Counts{1, killer_team == victim_team ? 1 : 0} &&
        client.TeamCounts.at(victim_team) == Counts{killer_team == victim_team ? 1 : 0, 1} &&
        client.KillMessages == std::vector<Counts>{{killer, victim}};
}

enum class InfantryContact { Enemy, Slow, Ally };

void Check_Vehicle_Infantry_Impact(const HeadlessCollision &collision, const HeadlessJoinData &data, InfantryContact test)
{
    Check(collision.Level().Vehicles().front().SquishVelocity == 3, "Vehicle lost the saved impact speed threshold");
    FirstJoinClient = {};
    SecondJoinClient = {};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.FriendlyFire = true;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the vehicle impact test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection first;
    cConnection second;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(first, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", test == InfantryContact::Ally ? PLAYERTYPE_NOD : PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.Soldiers.size() == 2 && SecondJoinClient.Soldiers.size() == 2; });
    const int driver = FirstJoinClient.Soldiers.at(1);
    const int victim = FirstJoinClient.Soldiers.at(2);
    const int vehicle = FirstJoinClient.VehicleFrames.begin()->first;
    const auto starting = FirstJoinClient.Vitals.at(victim);
    const float vehicle_start = FirstJoinClient.VehicleFrames.at(vehicle).Position.X;
    const auto send = [&](bool create, ULONG buttons, bool move, bool reverse = false) {
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject, create ? 1 : 0, driver, {6, 0, 1.62f}, 21, 8,
            buttons, 0, move, 128, reverse);
        first.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
    };
    if (test == InfantryContact::Ally) {
        // Both teammates spawn ahead of the car. Back the driver into the entry zone.
        for (int step = 0; step < 4; ++step) {
            send(step == 0, 0, true, true);
            session.Advance(100ms);
        }
        pump([&] { return FirstJoinClient.X.at(driver) < -5.7f; });
    }
    constexpr ULONG action = 1u << ControlClass::BOOLEAN_ACTION;
    send(test != InfantryContact::Ally, action, false);
    pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == driver; });
    for (int step = 0; step < 13; ++step) {
        send(false, 0, true);
        session.Advance(100ms);
        join.Update_Combat();
    }

    if (test == InfantryContact::Enemy) {
        const auto defeated = [&](const Join_Client_State &client) {
            const auto &vitals = client.Vitals.at(victim);
            return vitals.Dead && vitals.Health == 0 && vitals.Shield == 0 &&
                client.VehicleFrames.at(vehicle).Position.X > -5.4f &&
                Has_Combat_Counts(client, 1, 2, PLAYERTYPE_NOD, PLAYERTYPE_GDI);
        };
        pump([&] { return defeated(FirstJoinClient) && defeated(SecondJoinClient); });
        return;
    }

    const float stop = test == InfantryContact::Ally ? -5.8f : -6.84f;
    pump([&] { return std::abs(SecondJoinClient.VehicleFrames.at(vehicle).Position.X - stop) < 0.22f &&
        SecondJoinClient.VehicleFrames.at(vehicle).Position.X > vehicle_start + 0.1f &&
        std::abs(SecondJoinClient.VehicleFrames.at(vehicle).Velocity.X) < 0.1f; });
    for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        const auto &vitals = client->Vitals.at(victim);
        Check(!vitals.Dead && vitals.Health == starting.Health && vitals.Shield == starting.Shield &&
            client->KillMessages.empty() && client->PlayerCounts.at(client->Players.at(2)).second == 0,
            "A slow contact or friendly-fire setting allowed a vehicle to injure a protected soldier");
    }
}

void Check_Building_Combat(const HeadlessCollision &collision, bool ends_game,
    const HeadlessJoinData *charge_data = nullptr, bool remote = false)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    HeadlessJoinData data{42, 1, 2, {{17, {{0.5f, 0}}}, {23, {{2, 0}}}},
        {{{400, "soldier0", 100, 50, 1, Fixture_Weapons(0), 600},
          {401, "soldier1", 100, 50, 1, Fixture_Weapons(1), 601}}}};
    if (charge_data) {
        data = *charge_data;
    }
    data.Soldiers[PLAYERTYPE_NOD].Weapons[1].PrimaryFire->Bullet = HeadlessBulletDefinition{30, 0, 20, 400, 0};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.BaseDestructionEndsGame = ends_game;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the building test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    const auto round_time = HeadlessJoin::Clock::now() + 35s;
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection first;
    cConnection second;
    cConnection late;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second, &late}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Check(FirstJoinClient.BaseDestructionEndsGame == ends_game && SecondJoinClient.BaseDestructionEndsGame == ends_game,
        "The building victory setting did not reach both clients");
    Send_Bio(first, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    Check(FirstJoinClient.Buildings.size() == 2 && FirstJoinClient.Buildings == SecondJoinClient.Buildings,
        "Both clients must load the same buildings");
    const auto buildings = FirstJoinClient.Buildings;
    const int plant = buildings.at(300);
    const int terminal = buildings.at(301);
    int soldier = FirstJoinClient.Soldiers.at(1);
    const int player = FirstJoinClient.Players.at(1);
    const auto health_code = [](float health) { return static_cast<ULONG>(std::round(health * 2047 / 2000)); };
    Check(FirstJoinClient.BuildingVitals.at(plant).Health == health_code(30) &&
        FirstJoinClient.BuildingVitals.at(terminal).Health == health_code(80), "Incorrect initial building health");
    const auto advance = [&](int ticks = 12) {
        for (int tick = 0; tick < ticks; ++tick) {
            session.Advance(100ms);
            join.Update_Combat();
        }
    };
    advance();
    Check(join.Update_Round(round_time), "Round clock stopped before building combat");
    const auto controls = [&](int owner, const Vector3 &aim, ULONG buttons, ULONG trigger) {
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject, owner, soldier, aim, 21.0f, 8, buttons, trigger, false);
        first.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, owner ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
    };
    const auto fire = [&](int owner, const Vector3 &aim, int object, float health, float points, bool round_ends = false) {
        controls(owner, aim, 0, 1);
        advance();
        const auto updated = [&](const Join_Client_State &client) {
            return client.BuildingVitals.at(object).Health == health_code(health) &&
                client.BuildingDestroyed.at(object) == (health == 0) && client.PlayerScores.at(player) == points &&
                client.PlayerCredits.at(player) == points && client.Round == (round_ends ? 2 : 1);
        };
        pump([&] { return updated(FirstJoinClient) && updated(SecondJoinClient); });
    };
    fire(1, {8, 0, 1.62f}, plant, 15, 15);
    fire(0, {8, 0, 1.62f}, plant, 0, 40);
    if (!charge_data) {
        fire(0, {0, -8, 1.62f}, terminal, 20, 100);
        fire(0, {0, -8, 1.62f}, terminal, 0, 130, ends_game);
    } else {
        const Vector3 aim(0, -8, 1.62f);
        constexpr ULONG select_charge = 1u << ControlClass::BOOLEAN_SELECT_WEAPON_7;
        constexpr ULONG use_weapon = 1u << ControlClass::BOOLEAN_WEAPON_USE;
        const int charge_weapon = remote ? 624 : 620;
        const int charge_count = remote ? 2 : 1;
        controls(0, aim, select_charge | (remote ? 0 : use_weapon), 0);
        advance();
        pump([&] { return FirstJoinClient.SelectedWeapon.at(soldier) == charge_weapon &&
            SecondJoinClient.SelectedWeapon.at(soldier) == charge_weapon; });
        for (int index = 0; index < charge_count; ++index) {
            if (index > 0) {
                advance(); // Reload the engineer's second charge.
            }
            controls(0, aim, 0, 1);
            advance(3);
            const auto placed = [&](const Join_Client_State &client) {
                return client.Charges.size() == static_cast<std::size_t>(index + 1) &&
                    std::all_of(client.Charges.begin(), client.Charges.end(), [](const auto &entry) {
                        return entry.second.Stuck;
                    }) && client.Rounds.at(soldier) == charge_count - index - 1;
            };
            pump([&] { return placed(FirstJoinClient) && placed(SecondJoinClient); });
        }
        const auto charges = FirstJoinClient.Charges;

        LateJoinClient.JoiningActiveCombat = true;
        Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
        pump([&] { return LateJoinClient.OptionsTime.has_value(); });
        Send_Bio(late, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
        pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.Charges.size() == charges.size(); });
        for (const auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient}) {
            for (const auto &[id, state] : client->Charges) {
                Check(charges.count(id) && state.Owner == soldier && state.MCT && state.AttachedObject == terminal,
                    "C4 did not stick to the terminal for all clients");
            }
        }
        if (remote) {
            session.Advance(35s);
            join.Update_Combat();
            const auto other_controls = [&](int owner, ULONG buttons, ULONG trigger) {
                const int before = received;
                cPacket packet;
                Write_Movement(packet, FirstControlObject + 100000, owner, SecondJoinClient.Soldiers.at(2),
                    aim, 21.0f, 8, buttons, trigger, false);
                second.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, owner ? SEND_RELIABLE : SEND_UNRELIABLE);
                pump([&] { return received > before; });
            };
            other_controls(2, select_charge, 0);
            advance();
            other_controls(0, use_weapon, 2); // Use and held secondary fire accompany the same button press.
            advance();
            controls(0, aim, (1u << ControlClass::BOOLEAN_SELECT_WEAPON_2) | use_weapon, 2);
            advance();
        } else {
            advance(11);
        }
        pump([&] { return true; });
        Check(FirstJoinClient.ExplosionOwners.empty() && SecondJoinClient.ExplosionOwners.empty() &&
            LateJoinClient.ExplosionOwners.empty() && FirstJoinClient.BuildingVitals.at(terminal).Health == health_code(80),
            "C4 detonated without its trigger");
        if (remote) {
            controls(0, aim, select_charge | use_weapon, 2);
        }
        advance(3);
        pump([&] {
            return FirstJoinClient.Round == 2 && SecondJoinClient.Round == 2 && LateJoinClient.Round == 2;
        });
        for (const auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient}) {
            const bool deleted = std::all_of(charges.begin(), charges.end(), [&](const auto &entry) {
                return client->Deleted.count(entry.first) != 0;
            });
            Check(client->ExplosionOwners == std::vector<int>(charge_count, soldier) && deleted &&
                client->Charges.empty() && client->BuildingDestroyed.at(terminal) &&
                client->Vitals.at(soldier).Health == health_code(remote ? 55 : 78) &&
                client->Vitals.at(client->Soldiers.at(3)).Health == health_code(100),
                "C4 damage, owner attribution, team protection or deletion did not reach all clients");
            Check(client->PlayerScores.at(player) == 130 && client->PlayerCredits.at(player) == 130,
                "C4 building damage did not award damage and destruction points");
        }
    }

    for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        Check(client->TeamScores.at(PLAYERTYPE_NOD) == (ends_game ? 5130 : 130) &&
            client->TeamScores.at(PLAYERTYPE_GDI) == 0 && client->KillMessages.empty() &&
            client->PlayerCounts.at(player) == std::pair<int, int>{0, 0},
            "Building combat yielded incorrect score or infantry statistics");
        Check(client->LastWinReason == (ends_game ? 3 : 0) && client->LastWinner == (ends_game ? PLAYERTYPE_NOD : -1) &&
            client->LastWinDuration == (ends_game ? 35u : 0u), "Incorrect base destruction result or round duration");
    }
    if (ends_game) {
        Check(join.Update_Round(round_time + 11s), "The round did not restart after base destruction");
        Send_Loading(first, 2, true);
        Send_Loading(second, 2, true);
        Send_Loading(first, 3, false);
        Send_Loading(second, 3, false);
        pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
        Check(FirstJoinClient.Buildings.size() == 2 && FirstJoinClient.Buildings == SecondJoinClient.Buildings &&
            FirstJoinClient.Deleted.count(plant) && FirstJoinClient.Deleted.count(terminal) &&
            FirstJoinClient.BuildingVitals.at(FirstJoinClient.Buildings.at(300)).Health == health_code(30) &&
            FirstJoinClient.BuildingVitals.at(FirstJoinClient.Buildings.at(301)).Health == health_code(80),
            "The next round did not restore both buildings");
        if (remote) {
            soldier = FirstJoinClient.Soldiers.at(1);
            const Vector3 aim(0, -8, 1.62f);
            controls(0, aim, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_7, 0);
            advance();
            controls(0, aim, 0, 1);
            advance(3);
            pump([&] { return SecondJoinClient.Charges.size() == 1; });
            const auto charge = SecondJoinClient.Charges.begin()->first;
            join.Disconnected(1);
            pump([&] { return SecondJoinClient.Deleted.count(charge); });
            Check(SecondJoinClient.ExplosionOwners.size() == 2 && SecondJoinClient.Charges.empty(),
                "The remote charge did not disarm when its owner left");
        }
    }
}

void Check_Proximity_Combat(const HeadlessCollision &collision, const HeadlessJoinData &data)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    LateJoinClient.JoiningActiveCombat = true;
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.FriendlyFire = true;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the proximity mine test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection first;
    cConnection second;
    cConnection late;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second, &late}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&](int ticks) {
        for (int i = 0; i < ticks; ++i) {
            session.Advance(100ms);
            join.Update_Combat();
        }
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(first, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.Soldiers.size() == 2 && SecondJoinClient.GameDataTime; });
    const int owner = FirstJoinClient.Soldiers.at(1);
    const int enemy = FirstJoinClient.Soldiers.at(2);
    const auto controls = [&](cConnection &client, int soldier, bool create, const Vector3 &aim,
                              ULONG buttons, ULONG trigger, bool moving) {
        const int peer = client.Get_Local_Id();
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject + (peer - 1) * 100000, create ? peer : 0, soldier,
            aim, 21.0f, 8, buttons, trigger, moving);
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
    };
    constexpr ULONG select_mine = 1u << ControlClass::BOOLEAN_SELECT_WEAPON_7;
    constexpr ULONG use_weapon = 1u << ControlClass::BOOLEAN_WEAPON_USE;
    const bool vehicle_case = !collision.Level().Vehicles().empty();
    // The ground aim lands near the parked vehicle and outside the opposing infantry's approach.
    const Vector3 aim = vehicle_case ? Vector3(-2.45f, -0.8f, -1) : Vector3(0, -8, 1.62f);
    controls(first, owner, true, aim, select_mine | use_weapon, 2, false); // Select the second proximity mode.
    advance(12);
    pump([&] { return FirstJoinClient.SelectedWeapon.at(owner) == 625 &&
        SecondJoinClient.SelectedWeapon.at(owner) == 625; });
    Check(FirstJoinClient.Rounds.at(owner) == 2, "The technician did not receive the original mine grant");
    controls(first, owner, false, aim, 0, 1, false);
    advance(vehicle_case ? 5 : 3);
    pump([&] {
        return FirstJoinClient.Charges.size() == 1 && FirstJoinClient.Charges.begin()->second.Stuck &&
            FirstJoinClient.Rounds.at(owner) == 1 && SecondJoinClient.Charges.size() == 1;
    });
    const int mine = FirstJoinClient.Charges.begin()->first;
    if (vehicle_case) {
        const int vehicle = FirstJoinClient.VehicleDriver.begin()->first;
        constexpr ULONG action = 1u << ControlClass::BOOLEAN_ACTION;
        const auto check_armed = [&] {
            advance(12);
            pump([&] { return true; });
            Check(SecondJoinClient.Charges.count(mine) && SecondJoinClient.ExplosionOwners.empty(),
                "The mine detonated before an opposing target entered its radius");
        };
        check_armed();
        controls(first, owner, false, aim, action, 0, false);
        pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == owner; });
        check_armed(); // Friendly fire is enabled for the fixture.
        controls(second, enemy, true, {-8, 0, 0}, 0, 0, true);
        advance(2);
        controls(second, enemy, false, {-8, 0, 0}, 0, 0, true);
        advance(2);
        controls(second, enemy, false, {-8, 0, 0}, 0, 0, false);
        check_armed(); // The opposing soldier can reach the seat from outside the radius.
        controls(second, enemy, false, {-8, 0, 0}, action, 0, false);
        check_armed();
        Check(SecondJoinClient.VehicleDriver.at(vehicle) == owner && SecondJoinClient.VehiclePassenger.at(vehicle) == -1,
            "An opposing soldier boarded a vehicle containing an ally of the mine owner");
        controls(first, owner, false, aim, action, 0, false);
        pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == -1; });
        controls(second, enemy, false, {-8, 0, 0}, action, 0, false);
        pump([&] { return FirstJoinClient.VehicleDriver.at(vehicle) == enemy; });
        advance(6);
        pump([&] {
            return FirstJoinClient.Deleted.count(mine) && SecondJoinClient.Deleted.count(mine) &&
                FirstJoinClient.VehicleVitals.at(vehicle).Health < 128 &&
                SecondJoinClient.VehicleVitals.at(vehicle).Health < 128 &&
                !FirstJoinClient.ExplosionOwners.empty() && !SecondJoinClient.ExplosionOwners.empty();
        });
        for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
            Check(client->ExplosionOwners == std::vector<int>{owner} && client->Charges.empty(),
                "The opposing vehicle must trigger exactly one explosion");
        }
        return;
    }
    const int terminal = FirstJoinClient.Buildings.at(301);
    Check(FirstJoinClient.Charges.at(mine).MCT && FirstJoinClient.Charges.at(mine).AttachedObject == terminal,
        "The proximity mine did not attach to the terminal");

    Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
    pump([&] { return LateJoinClient.OptionsTime.has_value(); });
    Send_Bio(late, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.Charges.count(mine); });
    const int ally = LateJoinClient.Soldiers.at(3);
    const auto still_placed = [&] {
        pump([&] { return true; });
        for (const auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient}) {
            Check(client->ExplosionOwners.empty() && client->Charges.count(mine),
                "The proximity mine detonated before its trigger conditions were met");
        }
    };

    controls(second, enemy, true, {-8, 0, 0}, 0, 0, true);
    advance(2); // The enemy enters the selected radius before the mine is armed.
    still_placed();
    controls(second, enemy, false, {8, 0, 0}, 0, 0, true);
    advance(2); // The enemy retreats before the first scan.
    controls(second, enemy, false, {8, 0, 0}, 0, 0, false);
    controls(first, owner, false, aim, use_weapon, 2, false);
    advance(7); // The mine is now armed, with only teammates in range.
    still_placed();

    controls(second, enemy, false, {-8, 0, 0}, 0, 0, true);
    advance(6);
    pump([&] {
        return FirstJoinClient.Deleted.count(mine) && SecondJoinClient.Deleted.count(mine) &&
            LateJoinClient.Deleted.count(mine) && FirstJoinClient.BuildingDestroyed.at(terminal) &&
            SecondJoinClient.Vitals.at(enemy).Health < 102 && LateJoinClient.Vitals.at(ally).Health < 102;
    });
    for (const auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient}) {
        Check(client->ExplosionOwners == std::vector<int>{owner} && client->Charges.empty() &&
            client->BuildingDestroyed.at(terminal), "The proximity mine did not detonate once for all clients");
    }
}

void Check_Repair_Combat(const HeadlessCollision &collision, HeadlessJoinData data, bool can_repair)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    for (auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        client->RepairFixture = true;
        client->ShieldArmorCode = 1;
    }
    data.Soldiers[PLAYERTYPE_NOD].Weapons[1].PrimaryFire->Bullet = HeadlessBulletDefinition{30, 0, 20, 400, 0};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, std::move(data)}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.CanRepairBuildings = can_repair;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the repair test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = maps.front().Join.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection nod;
    cConnection gdi;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&nod, &gdi}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&] {
        for (int i = 0; i < 12; ++i) {
            session.Advance(100ms);
            join.Update_Combat();
        }
    };
    Connect_Join_Client(nod, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(gdi, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Check(FirstJoinClient.CanRepairBuildings == can_repair && SecondJoinClient.CanRepairBuildings == can_repair,
        "The original game options did not advertise the building repair setting");
    Send_Bio(nod, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(gdi, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    const int thrower = FirstJoinClient.Soldiers.at(1);
    const int engineer = FirstJoinClient.Soldiers.at(2);
    const int repair_player = FirstJoinClient.Players.at(2);
    const int terminal = FirstJoinClient.Buildings.at(301);
    const auto health_code = [](float health) { return static_cast<ULONG>(std::round(health * 2047 / 2000)); };
    const auto controls = [&](cConnection &client, bool create, const Vector3 &aim, ULONG buttons, ULONG trigger) {
        const int peer = client.Get_Local_Id();
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject + (peer - 1) * 100000, create ? peer : 0,
            peer == 1 ? thrower : engineer, aim, 21.0f, 8, buttons, trigger, false);
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
        advance();
    };
    const auto building_health = [&](float expected) {
        return FirstJoinClient.BuildingVitals.at(terminal).Health == health_code(expected) &&
            SecondJoinClient.BuildingVitals.at(terminal).Health == health_code(expected);
    };
    const Vector3 nod_aim(0, -8, 1.62f);
    const Vector3 gdi_aim(-8, -8.5f, 1.62f);
    advance();
    controls(nod, true, nod_aim, 0, 1);
    pump([&] { return building_health(20); });

    controls(gdi, true, gdi_aim, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_4, 0);
    pump([&] { return SecondJoinClient.SelectedWeapon.at(engineer) == 626; });
    controls(gdi, false, gdi_aim, 1u << ControlClass::BOOLEAN_WEAPON_RELOAD, 1);
    pump([&] { return building_health(can_repair ? 40 : 20); });

    controls(nod, false, nod_aim, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_7, 0);
    controls(nod, false, nod_aim, 0, 1);
    pump([&] { return SecondJoinClient.Charges.size() == 1 && SecondJoinClient.Charges.begin()->second.Stuck; });
    const int charge = SecondJoinClient.Charges.begin()->first;
    for (int remaining = 80; remaining >= 20; remaining -= 20) {
        controls(gdi, false, gdi_aim, 0, 1);
        pump([&] {
            return FirstJoinClient.Charges.at(charge).Health == health_code(remaining) &&
                SecondJoinClient.Charges.at(charge).Health == health_code(remaining);
        });
    }
    controls(gdi, false, gdi_aim, 0, 1);
    pump([&] { return FirstJoinClient.Deleted.count(charge) && SecondJoinClient.Deleted.count(charge); });
    for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        Check(client->DisarmOwners == std::vector<int>{thrower} && client->ExplosionOwners.empty() &&
            client->Charges.empty() && client->Vitals.at(engineer).Health == 102 &&
            client->Vitals.at(thrower).Health == 102 && client->KillMessages.empty(),
            "Disarming C4 must publish the harmless effect without combat casualties");
    }
    Check(building_health(can_repair ? 40 : 20), "Disarming C4 changed building health");
    for (int i = 0; i < 3; ++i) {
        controls(gdi, false, gdi_aim, 0, 1);
    }
    const float points = can_repair ? 60.0f : 30.0f;
    pump([&] { return building_health(can_repair ? 80 : 20) && FirstJoinClient.PlayerScores.at(repair_player) == points; });
    Check(SecondJoinClient.PlayerCredits.at(repair_player) == points && SecondJoinClient.Rounds.at(engineer) == -1,
        "Repairs did not respect maximum health, award points, or preserve the unlimited clip");
    controls(nod, false, nod_aim, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_2, 0);
    controls(nod, false, nod_aim, 0, 1);
    controls(nod, false, nod_aim, 0, 1);
    pump([&] { return FirstJoinClient.BuildingDestroyed.at(terminal) && SecondJoinClient.BuildingDestroyed.at(terminal); });
    controls(gdi, false, gdi_aim, 0, 1);
    Check(building_health(0) && SecondJoinClient.PlayerCredits.at(repair_player) == points,
        "The repair beam revived a destroyed building");
}

void Check_Vehicle_Combat(const HeadlessCollision &collision, HeadlessJoinData data)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    LoadingJoinClient = {};
    for (auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient, &LoadingJoinClient}) {
        client->RepairFixture = true;
        client->ShieldArmorCode = 1;
    }
    LateJoinClient.JoiningActiveCombat = true;
    LoadingJoinClient.JoiningActiveCombat = true;
    auto &weapons = data.Soldiers[PLAYERTYPE_GDI].Weapons;
    auto &rifle = weapons[1];
    rifle.PrimaryFire->Bullet = HeadlessBulletDefinition{32, 0, 20, 400, 0};
    rifle.SecondaryFire->Bullet = HeadlessBulletDefinition{1000, 0, 20, 400, 0};
    // A narrow blast verifies direct damage even when the vehicle origin is outside the blast radius.
    weapons.back().PrimaryFire->Charge->Explosion = {643, 0.2f, 32, 0, true};
    data.Armor[1].Warheads[0].ShieldAbsorption = 0.5f;
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, std::move(data)}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.CanRepairBuildings = false;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the vehicle combat test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = maps.front().Join.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });
    cConnection nod;
    cConnection gdi;
    cConnection late;
    cConnection after_destruction;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&nod, &gdi, &late, &after_destruction}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&] {
        for (int step = 0; step < 12; ++step) {
            session.Advance(100ms);
            join.Update_Combat();
        }
    };
    Connect_Join_Client(nod, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(gdi, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(nod, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(gdi, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    const int driver = FirstJoinClient.Soldiers.at(1);
    const int shooter = SecondJoinClient.Soldiers.at(2);
    const int vehicle = SecondJoinClient.VehicleDriver.begin()->first;
    const Vector3 shooter_feet(-4.15f, 2, 0);
    auto aim = collision.Level().Vehicles().front().Transform.Get_Translation() - shooter_feet + Vector3(0, 0, 0.2f);
    const auto controls = [&](cConnection &client, int soldier, bool create, ULONG buttons, ULONG trigger,
                              bool moving = false) {
        const int peer = client.Get_Local_Id();
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject + (peer - 1) * 100000, create ? peer : 0,
            soldier, aim, 21.0f, 8, buttons, trigger, moving);
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
        advance();
    };
    const auto vitals = [&](float health, float shield) {
        const auto matches = [&](const Join_Client_State &client) {
            const auto &state = client.VehicleVitals.at(vehicle);
            return state.Health == std::round(health * 2047 / 2000) && state.Shield == std::round(shield * 2047 / 2000);
        };
        return matches(FirstJoinClient) && matches(SecondJoinClient);
    };
    advance();
    controls(nod, driver, true, 1u << ControlClass::BOOLEAN_ACTION, 0);
    pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == driver; });
    controls(gdi, shooter, true, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_2, 0);
    controls(gdi, shooter, false, 0, 1);
    pump([&] { return vitals(117, 18); });
    controls(gdi, shooter, false, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_4, 0);
    controls(gdi, shooter, false, 0, 1);
    pump([&] { return vitals(125, 18); });
    controls(gdi, shooter, false, 0, 1);
    pump([&] { return vitals(125, 38); });
    controls(gdi, shooter, false, 0, 1);
    pump([&] { return vitals(125, 50); });

    controls(gdi, shooter, false, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_7, 0);
    const auto attach_charge = [&] {
        controls(gdi, shooter, false, 0, 1);
        pump([&] {
            return SecondJoinClient.Charges.size() == 1 &&
                SecondJoinClient.Charges.begin()->second.AttachedObject == vehicle;
        });
        return SecondJoinClient.Charges.begin()->first;
    };
    const int moved_charge = attach_charge();
    const auto original_position = SecondJoinClient.Charges.at(moved_charge).Position;
    for (int i = 0; i < 3; ++i) {
        controls(nod, driver, false, 0, 0, true);
    }
    Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
    pump([&] { return LateJoinClient.OptionsTime.has_value(); });
    Send_Bio(late, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.Charges.count(moved_charge); });
    const auto moved = LateJoinClient.Charges.at(moved_charge);
    const auto vehicle_position = LateJoinClient.VehicleFrames.at(vehicle).Position;
    Check(moved.AttachedObject == vehicle && moved.AttachedOffset &&
        moved.Position.X - original_position.X > 0.4f &&
        (moved.Position - vehicle_position - *moved.AttachedOffset).Length() < 0.24f,
        "Late join did not receive the charge at its translated vehicle attachment");
    const int passenger = LateJoinClient.Soldiers.at(3);
    controls(late, passenger, true, 1u << ControlClass::BOOLEAN_ACTION, 0);
    pump([&] { return SecondJoinClient.VehiclePassenger.at(vehicle) == passenger; });

    controls(gdi, shooter, false, 1u << ControlClass::BOOLEAN_WEAPON_USE, 0);
    pump([&] { return vitals(117, 18) && LateJoinClient.Deleted.count(moved_charge) &&
        !FirstJoinClient.ExplosionPositions.empty() && !SecondJoinClient.ExplosionPositions.empty(); });
    for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        Check(client->ExplosionPositions.size() == 1 && client->ExplosionPositions.front() == moved.Position,
            "The explosion must use the moved charge's current position");
    }

    aim = vehicle_position - shooter_feet + Vector3(0, 0, 0.15f);
    const int orphaned_charge = attach_charge();
    aim = SecondJoinClient.Charges.at(orphaned_charge).Position - shooter_feet;
    controls(gdi, shooter, false, 1u << ControlClass::BOOLEAN_SELECT_WEAPON_2, 0);
    controls(gdi, shooter, false, 0, 2);
    pump([&] {
        return FirstJoinClient.Deleted.count(vehicle) && SecondJoinClient.Deleted.count(vehicle) &&
            FirstJoinClient.Deleted.count(orphaned_charge) && SecondJoinClient.Deleted.count(orphaned_charge) &&
            !SecondJoinClient.SeatedSoldiers.count(driver) && !SecondJoinClient.SeatedSoldiers.count(passenger) &&
            !FirstJoinClient.WreckOwners.empty() &&
            !SecondJoinClient.WreckOwners.empty() && SecondJoinClient.Vitals.at(shooter).Health < 102;
    });
    for (const auto *client : {&FirstJoinClient, &SecondJoinClient}) {
        Check(client->WreckOwners == std::vector<int>{shooter} && client->Vitals.at(driver).Health == 102 &&
            client->Vitals.at(passenger).Health == 102 &&
            std::abs(client->Y.at(driver) - client->Y.at(passenger)) > 0.5f && client->KillMessages.empty(),
            "Vehicle destruction must eject both occupants alive and play one explosion");
        Check(client->Charges.empty() && client->ExplosionOwners == std::vector<int>{shooter} &&
            client->DisarmOwners.empty(), "Charges on a destroyed vehicle must disappear silently");
    }
    Check(SecondJoinClient.Vitals.at(shooter).Health < 102, "An unshielded soldier in range did not take blast damage");
    Connect_Join_Client(after_destruction, u"Loading", u"testpass", JoinKey, Receive_Loading_Join);
    pump([&] { return LoadingJoinClient.OptionsTime.has_value(); });
    Send_Bio(after_destruction, u"Loading", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LoadingJoinClient.GameDataTime.has_value(); });
    Check(LoadingJoinClient.VehicleDriver.empty() && LoadingJoinClient.Charges.empty() &&
        LoadingJoinClient.Vitals.at(shooter).Health == SecondJoinClient.Vitals.at(shooter).Health,
        "The late joiner received an obsolete vehicle or soldier state");
}

void Check_Vehicle_Weapon_Mount(const HeadlessCollision &collision)
{
    const auto &vehicle = collision.Level().Vehicles().front();
    const auto &mount = collision.Vehicle_Weapon_Mount(0);
    Check(vehicle.WeaponTurn.Rate == 0.5f && vehicle.WeaponTurn.Minimum == -0.3f && vehicle.WeaponTurn.Maximum == 0.4f &&
        vehicle.WeaponTilt.Rate == 0.25f && vehicle.WeaponTilt.Minimum == -0.2f && vehicle.WeaponTilt.Maximum == 0.15f &&
        vehicle.SavedTurretTurn == 0.05f && vehicle.SavedBarrelTilt == -0.08f &&
        vehicle.SavedTarget == Vector3(0, 2, 1), "The placed vehicle lost its weapon limits or saved aim");

    Matrix3D pose(true);
    pose.Rotate_Z(0.5f);
    pose.Set_Translation(Vector3(3, -7, 2));
    const HeadlessCollision::VehicleWeaponMount::Angles angles{0.25f, 0.1f};
    Matrix3D expected = pose;
    expected.Translate(Vector3(0.2f, 0, 0.8f));
    expected.Rotate_Z(angles.Turn);
    expected.Translate(Vector3(0.4f, 0.2f, 0));
    expected.Rotate_Y(-angles.Tilt);
    expected.Translate(Vector3(0.4f, -0.2f, 0));
    const auto primary = mount.Muzzle_Transform(1, pose, angles);
    const auto fixed = mount.Muzzle_Transform(3, pose, angles);
    Check(primary && (primary->Get_Translation() - expected.Get_Translation()).Length() < 0.0001f &&
        (primary->Get_X_Vector() - expected.Get_X_Vector()).Length() < 0.0001f,
        "The primary muzzle did not follow both the turret and barrel");
    Check(fixed && (fixed->Get_Translation() - pose * Vector3(0.7f, -0.8f, 0.6f)).Length() < 0.0001f &&
        (fixed->Get_X_Vector() - pose.Get_X_Vector()).Length() < 0.0001f,
        "The fixed secondary muzzle followed a controlled bone");

    HeadlessCollision::VehicleWeaponMount::Angles tracked;
    const auto above = pose * Vector3(2, 5, 3);
    mount.Advance_Aim(vehicle, pose, above, 0.2f, tracked);
    Check(std::abs(tracked.Turn - 0.1f) < 0.0001f && std::abs(tracked.Tilt - 0.05f) < 0.0001f,
        "Turret turn or barrel tilt ignored its original speed");
    for (int step = 0; step < 10; ++step) {
        mount.Advance_Aim(vehicle, pose, above, 0.2f, tracked);
    }
    Check(tracked.Turn == vehicle.WeaponTurn.Maximum && tracked.Tilt == vehicle.WeaponTilt.Maximum,
        "The weapon mount exceeded the upper angle limits");
    for (int step = 0; step < 15; ++step) {
        mount.Advance_Aim(vehicle, pose, pose * Vector3(2, -5, -2), 0.2f, tracked);
    }
    Check(tracked.Turn == vehicle.WeaponTurn.Minimum && tracked.Tilt == vehicle.WeaponTilt.Minimum,
        "The weapon mount exceeded the lower angle limits");
}

void Check_Stationary_Defense(const HeadlessCollision &collision, const HeadlessJoinData &data)
{
    const auto &vehicles = collision.Level().Vehicles();
    const auto &script = vehicles[0].DefenseScript;
    Check(vehicles.size() == 2 && !vehicles[0].UsesVehiclePhysics && script &&
        script->MinimumRange == 1 && script->MaximumRange == 20 && script->AttackSeconds == 1 &&
        vehicles[0].SightRange == 15 && vehicles[0].SightDownMuzzle && !vehicles[1].DefenseScript,
        "Stationary defense lost the saved script or sight settings");

    FirstJoinClient = {};
    SecondJoinClient = {};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.FriendlyFire = true;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the stationary defense test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });
    cConnection ally, enemy;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&ally, &enemy}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&](int steps) {
        for (int step = 0; step < steps; ++step) {
            session.Advance(100ms);
        }
    };
    Connect_Join_Client(ally, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(enemy, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(ally, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(enemy, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    const int ally_object = FirstJoinClient.Soldiers.at(1);
    const int enemy_object = FirstJoinClient.Soldiers.at(2);
    const int turret = std::find_if(FirstJoinClient.VehicleFrames.begin(), FirstJoinClient.VehicleFrames.end(),
        [](const auto &entry) { return entry.second.Position.X > 0; })->first;
    const auto starting = FirstJoinClient.VehicleFrames.at(turret).Rounds;
    Check(starting == 6, "The active turret did not load its preset weapon");
    advance(12);
    Check(session.Take_Combat_Hits().empty(), "The turret fired on an ally or through cover");

    const int before = received;
    cPacket packet;
    Write_Movement(packet, FirstControlObject + 100000, 2, enemy_object, {0, 8.0f, 1.3f});
    enemy.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, SEND_RELIABLE);
    pump([&] { return received > before; });
    advance(11);
    const auto hits = session.Take_Combat_Hits();
    Check(!hits.empty(), "The turret failed to hit the enemy after they cleared cover");
    Check(std::all_of(hits.begin(), hits.end(), [&](const auto &hit) {
        return hit.ShooterSoldier == turret;
    }), "The autonomous weapon did not credit the turret object");
    pump([&] {
        const auto changed = [&](const Join_Client_State &client) {
            const auto &frame = client.VehicleFrames.at(turret);
            return frame.Rounds < starting && frame.Target.X > 4 &&
                client.Vitals.at(enemy_object).Health < 102 && client.Vitals.at(ally_object).Health == 102;
        };
        return changed(FirstJoinClient) && changed(SecondJoinClient);
    });
    join.Disconnected(2);
    advance(13);
    pump([&] { return FirstJoinClient.VehicleFrames.at(turret).Fire == 0; });
    Check(session.Take_Combat_Hits().empty(), "The turret continued to attack a disconnected target");
}

void Check_Obelisk(const HeadlessCollision &collision, const HeadlessJoinData &data)
{
    const auto &weapons = collision.Level().Vehicles();
    Check(weapons.size() == 1 && weapons.front().ParentBuilding == 1 &&
        weapons.front().Role == HeadlessLevel::BuildingWeapon::Obelisk &&
        weapons.front().Transform.Get_Translation() == Vector3(-19, 3.8f, 2),
        "The saved Obelisk script did not create its launcher at the original offset");
    const auto &primary = data.VehicleWeapons.at(82080086).PrimaryFire;
    Check(primary && primary->Bullet && primary->Bullet->Damage == 0 && primary->Bullet->Explosion == 643,
        "Explosion-only beam ammunition was rejected");

    FirstJoinClient = {};
    SecondJoinClient = {};
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.FriendlyFire = true;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the Obelisk test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });
    cConnection first, second;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&](int steps) {
        for (int step = 0; step < steps; ++step) {
            session.Advance(100ms);
        }
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(first, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    const int plant = FirstJoinClient.Buildings.at(300);
    const int obelisk = FirstJoinClient.Buildings.at(301);
    Check(FirstJoinClient.HiddenWeapons.size() == 1 && FirstJoinClient.ObeliskFrames.size() == 1,
        "Joining client did not receive the Obelisk weapon and its effect");
    const int launcher = *FirstJoinClient.HiddenWeapons.begin();
    const int effect = FirstJoinClient.ObeliskFrames.begin()->first;
    const auto frame_is = [&](int frame) {
        return FirstJoinClient.ObeliskFrames.at(effect) == frame && SecondJoinClient.ObeliskFrames.at(effect) == frame;
    };
    Check(frame_is(0) && FirstJoinClient.BuildingPowered.at(obelisk), "Invalid initial Obelisk state");
    advance(19);
    pump([&] { return frame_is(1); });
    Check(session.Take_Combat_Hits().empty(), "The beam fired before its two-second charge completed");
    advance(3);
    pump([&] {
        return FirstJoinClient.ExplosionOwners == std::vector<int>{launcher} &&
            SecondJoinClient.ExplosionOwners == std::vector<int>{launcher} &&
            FirstJoinClient.VehicleFrames.at(launcher).Fire == 1 && SecondJoinClient.VehicleFrames.at(launcher).Fire == 1;
    });
    const auto beam_hits = session.Take_Combat_Hits();
    Check(beam_hits.size() == 1 && beam_hits[0].VictimPeer == 2 && beam_hits[0].ShooterSoldier == launcher,
        "The Obelisk explosion did not damage the opposing soldier");

    const int before = received;
    cPacket input;
    Write_Movement(input, FirstControlObject, 1, FirstJoinClient.Soldiers.at(1),
        {4, 0, 1.62f}, 21.0f, 8, 0, 1, false);
    first.Send_Packet_To_Individual(input, SERVER_RHOST_ID, SEND_RELIABLE);
    pump([&] { return received > before; });
    advance(2);
    pump([&] {
        return FirstJoinClient.BuildingDestroyed.at(plant) && SecondJoinClient.BuildingDestroyed.at(plant) &&
            !FirstJoinClient.BuildingPowered.at(obelisk) && !SecondJoinClient.BuildingPowered.at(obelisk) && frame_is(0);
    });
    session.Take_Combat_Hits();
    advance(60);
    Check(session.Take_Combat_Hits().empty(), "The Obelisk continued firing after losing power");
}

void Check_Vehicle_Weapons(const HeadlessCollision &collision, const HeadlessJoinData &data, VehicleArmament armament)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    LoadingJoinClient = {};
    const auto &weapon = data.VehicleWeapons.at(310);
    const bool burst = armament == VehicleArmament::Burst;
    const bool piercing = armament == VehicleArmament::Piercing;
    const int starting_rounds = burst ? 16 : 6;
    Check(weapon.Total_Rounds() == starting_rounds && weapon.PrimaryFire && weapon.SecondaryFire &&
        weapon.SecondaryFire->Bullet->Explosion == 643, "Vehicle weapon loadout did not use the original presets");
    const auto &homing = weapon.SecondaryFire->Bullet->Homing;
    Check(homing && homing->TurnRate == 8 && homing->ExplodeOnTerrain && homing->ExplodeOnExpiry,
        "Vehicle rocket did not load its homing and detonation settings");
    if (burst) {
        Check(weapon.Burst && weapon.Burst->MaxShots == 2 && weapon.Burst->DelaySeconds == 1 &&
            weapon.PrimaryFire->RoundCost == 2 && weapon.PrimaryFire->Bullet->ProjectileCount == 2,
            "Vehicle ammo did not load its burst, projectile count and cost");
    } else {
        Check(weapon.ClipRounds == 2 && weapon.ReserveRounds == 4 && !weapon.Burst,
            "Vehicle weapon lost its standard magazine or reserve");
    }
    if (piercing) {
        Check(weapon.PrimaryFire->Bullet->SoftPierceLimit == 2, "Vehicle ammunition lost its piercing limit");
    }
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind the vehicle weapon test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });
    cConnection driver_client, target_client, gunner_client, far_client;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&driver_client, &target_client, &gunner_client, &far_client}, [&] {
            server.Service_Read();
            server.Service_Send(true);
            return ready();
        });
    };
    const auto advance = [&] {
        for (int step = 0; step < 10; ++step) {
            session.Advance(100ms);
            join.Update_Combat();
        }
    };
    Connect_Join_Client(driver_client, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(target_client, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime; });
    Send_Bio(driver_client, u"First", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Send_Bio(target_client, u"Second", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.GameDataTime; });
    const int driver = FirstJoinClient.Soldiers.at(1);
    const int target = FirstJoinClient.Soldiers.at(2);
    const int vehicle = FirstJoinClient.VehicleDriver.begin()->first;
    const auto controls = [&](cConnection &client, int soldier, bool create, ULONG buttons, ULONG triggers,
                              bool wait_for_shot = true, ULONG strafe = 128, Vector3 aim = {2.9f, 0, 1.3f},
                              bool moving = false) {
        const int peer = client.Get_Local_Id();
        const int before = received;
        cPacket packet;
        Write_Movement(packet, FirstControlObject + (peer - 1) * 100000, create ? peer : 0,
            soldier, aim, 21.0f, 8, buttons, triggers, moving, 128, false, 128, strafe);
        client.Send_Packet_To_Individual(packet, SERVER_RHOST_ID, create ? SEND_RELIABLE : SEND_UNRELIABLE);
        pump([&] { return received > before; });
        if (wait_for_shot) {
            advance();
        }
    };
    constexpr ULONG action = 1u << ControlClass::BOOLEAN_ACTION;
    constexpr ULONG toggle_gunner = 1u << ControlClass::BOOLEAN_VEHICLE_TOGGLE_GUNNER;
    const auto state = [&](int rounds, int health, bool override = false, ULONG fire = 0) {
        const auto synced = [&](const Join_Client_State &client) {
            const auto &frame = client.VehicleFrames.at(vehicle);
            return frame.Rounds == rounds && frame.DriverIsGunner == override && frame.Fire == fire &&
                client.Vitals.at(target).Health == std::round(health * 2047.0 / 2000.0);
        };
        return synced(FirstJoinClient) && synced(SecondJoinClient);
    };
    if (armament == VehicleArmament::Turret) {
        const auto target = SecondJoinClient.VehicleFrames.at(vehicle).Target;
        Check((target - Vector3(0, 2, 1)).Length() < 0.2f, "The client did not receive the parked turret target");
    }
    advance();
    controls(driver_client, driver, true, action, 0);
    pump([&] { return SecondJoinClient.VehicleDriver.at(vehicle) == driver && state(starting_rounds, 100); });
    if (armament == VehicleArmament::Turret) {
        controls(driver_client, driver, false, 0, 0, true, 128, {2.9f, 8, 3});
        pump([&] {
            const auto aim = SecondJoinClient.VehicleFrames.at(vehicle).Target;
            return aim.Y > 9 && FirstJoinClient.VehicleFrames.at(vehicle).Target == aim;
        });
        controls(driver_client, driver, false, 0, 1);
        pump([&] { return state(5, 100); }); // The aiming command arrived before the turret could turn.
        advance();
        controls(driver_client, driver, false, 0, 1);
        pump([&] { return state(4, 90); });
        return;
    }
    if (armament == VehicleArmament::SpecialDamage || armament == VehicleArmament::SpecialDamageImmune) {
        const auto has_damage_mode = [&](int mode) {
            return FirstJoinClient.SpecialDamageModes.at(target) == mode && SecondJoinClient.SpecialDamageModes.at(target) == mode;
        };
        const auto &rule = data.SpecialDamageRules.at(0);
        const int damage_mode = static_cast<int>(rule.Mode);
        controls(driver_client, driver, false, 0, 1, false);
        session.Advance(20ms);
        for (int tick = 0; tick < 30; ++tick) {
            session.Advance(20ms);
        }
        if (armament == VehicleArmament::SpecialDamageImmune) {
            pump([&] { return state(5, 90) && has_damage_mode(0); });
            Check(session.Take_Combat_Hits().size() == 1, "Skin immunity blocked the direct hit or allowed special damage");
            return;
        }
        if (rule.PeriodicExplosion) {
            pump([&] { return state(5, 88) && has_damage_mode(damage_mode); });
            const auto hits = session.Take_Combat_Hits();
            Check(hits.size() == 2 && hits.front().ShooterSoldier == driver && hits.back().ShooterSoldier == 0 &&
                hits.back().VictimPeer == 2, "The periodic explosion did not apply one unowned hit");
            advance();
            pump([&] { return state(5, 88) && has_damage_mode(0); });
            Check(session.Take_Combat_Hits().empty(), "Periodic damage continued after expiry");
            return;
        }
        pump([&] { return state(5, 84) && has_damage_mode(damage_mode); });
        LateJoinClient.JoiningActiveCombat = true;
        Connect_Join_Client(gunner_client, u"Late", u"testpass", JoinKey, Receive_Late_Join);
        pump([&] { return LateJoinClient.OptionsTime.has_value(); });
        Send_Bio(gunner_client, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
        pump([&] { return LateJoinClient.GameDataTime.has_value(); });
        Check(LateJoinClient.SpecialDamageModes.at(target) == damage_mode, "A late joiner did not see the current special damage mode");

        const int gunner = LateJoinClient.Soldiers.at(3);
        controls(gunner_client, gunner, true, action, 0, false);
        controls(gunner_client, gunner, false, 0, 1, false);
        session.Advance(20ms);
        for (int tick = 0; tick < 55; ++tick) {
            session.Advance(20ms);
        }
        pump([&] { return state(4, 64) && has_damage_mode(0) && LateJoinClient.SpecialDamageModes.at(target) == 0; });
        const auto hits = session.Take_Combat_Hits();
        Check(std::count_if(hits.begin(), hits.end(), [=](const auto &hit) { return hit.ShooterSoldier == gunner; }) == 1 &&
            std::all_of(hits.begin(), hits.end(), [=](const auto &hit) {
                return hit.VictimPeer == 2 && !hit.Fatal && (hit.ShooterSoldier == driver || hit.ShooterSoldier == gunner);
            }), "Refreshing special damage changed its owner or victim");
        for (int step = 0; step < 5; ++step) {
            session.Advance(100ms);
        }
        Check(session.Take_Combat_Hits().empty(), "Special damage continued after the timer expired");
        return;
    }
    if (piercing) {
        Connect_Join_Client(gunner_client, u"Late", u"testpass", JoinKey, Receive_Late_Join);
        pump([&] { return LateJoinClient.OptionsTime.has_value(); });
        Send_Bio(gunner_client, u"Late", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
        pump([&] { return LateJoinClient.GameDataTime && FirstJoinClient.Soldiers.count(3); });
        Connect_Join_Client(far_client, u"Loading", u"testpass", JoinKey, Receive_Loading_Join);
        pump([&] { return LoadingJoinClient.OptionsTime.has_value(); });
        Send_Bio(far_client, u"Loading", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
        pump([&] { return LoadingJoinClient.GameDataTime && FirstJoinClient.Soldiers.count(4); });
        const int middle = FirstJoinClient.Soldiers.at(3);
        const int far = FirstJoinClient.Soldiers.at(4);
        const auto walk_forward = [&](cConnection &client, int soldier, int inputs) {
            for (int input = 0; input < inputs; ++input) {
                controls(client, soldier, input == 0, 0, 0, false, 128, {2.9f, 0, 1.3f}, true);
                for (int tick = 0; tick < 8; ++tick) {
                    session.Advance(20ms);
                }
            }
            controls(client, soldier, false, 0, 0, false);
            session.Advance(100ms);
        };
        walk_forward(far_client, far, 4);
        walk_forward(gunner_client, middle, 2);
        pump([&] {
            const auto &x = FirstJoinClient.X;
            return x.at(middle) - x.at(target) > 1 && x.at(far) - x.at(middle) > 1;
        });
        const auto shield_code = [](int points) { return std::round(points * 2047.0 / 2000.0); };
        const auto fire = [&](const std::vector<int> &expected, int near_shield, int middle_shield) {
            controls(driver_client, driver, false, 0, 1, false);
            for (int tick = 0; tick < 50; ++tick) {
                session.Advance(20ms);
            }
            std::vector<int> victims;
            for (const auto &hit : session.Take_Combat_Hits()) {
                Check(hit.ShooterSoldier == driver && !hit.Fatal, "Piercing shot lost its gunner or killed its target");
                victims.push_back(hit.VictimPeer);
            }
            Check(victims == expected, "A piercing shot hit the wrong targets or damaged a target more than once");
            pump([&] {
                return FirstJoinClient.Vitals.at(target).Shield == shield_code(near_shield) &&
                    FirstJoinClient.Vitals.at(middle).Shield == shield_code(middle_shield);
            });
            const auto &behind = FirstJoinClient.Vitals.at(far);
            Check(behind.Health == shield_code(100) && behind.Shield == shield_code(50),
                "A piercing shot continued past the configured target limit");
        };
        fire({2}, 10, 50); // A hard shield remains on the first target.
        fire({2, 3}, 0, 10); // The first target's shield breaks on this hit.
        fire({2, 3}, 0, 0);
        fire({2, 3}, 0, 0); // Both targets are soft, so the ammunition limit stops the projectile.
        return;
    }
    if (burst) {
        controls(driver_client, driver, false, 0, 1, false);
        for (int step = 0; step < 4; ++step) {
            session.Advance(50ms);
        }
        Check(session.Take_Combat_Hits().size() == 4, "The first burst did not fire two projectiles per shot");
        pump([&] { return state(12, 80, false, 1); });

        controls(driver_client, driver, false, 0, 2, false);
        session.Advance(100ms);
        pump([&] { return state(12, 80, false, 2); });
        Check(session.Take_Combat_Hits().empty(), "Changing triggers bypassed the shared burst counter");

        auto elapsed = 300ms;
        std::size_t resumed_hits = 0;
        while (elapsed < 1100ms && resumed_hits == 0) {
            controls(driver_client, driver, false, 0, 1, false);
            session.Advance(50ms);
            elapsed += 50ms;
            resumed_hits = session.Take_Combat_Hits().size();
        }
        Check(elapsed >= 500ms && resumed_hits == 2, "Held fire did not resume within the original burst interval");
        for (int step = 0; step < 3; ++step) {
            session.Advance(50ms);
        }
        Check(session.Take_Combat_Hits().size() == 2, "The resumed burst fired the wrong number of projectiles");
        pump([&] { return state(8, 60, false, 1); });

        controls(driver_client, driver, false, 0, 0, false);
        session.Advance(20ms);
        controls(driver_client, driver, false, 0, 1, false);
        session.Advance(50ms);
        Check(session.Take_Combat_Hits().size() == 2, "Releasing both triggers did not rearm the burst");
        controls(driver_client, driver, false, 0, 0);
        pump([&] { return state(6, 50); });
        return;
    }
    controls(driver_client, driver, false, 0, 1);
    pump([&] { return state(5, 90); });

    LateJoinClient.JoiningActiveCombat = true;
    Connect_Join_Client(gunner_client, u"Late", u"testpass", JoinKey, Receive_Late_Join);
    pump([&] { return LateJoinClient.OptionsTime.has_value(); });
    Send_Bio(gunner_client, u"Late", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return LateJoinClient.GameDataTime && LateJoinClient.VehicleFrames.count(vehicle); });
    Check(LateJoinClient.VehicleFrames.at(vehicle).Rounds == 5, "Late join did not receive remaining vehicle ammo");
    const int gunner = LateJoinClient.Soldiers.at(3);
    controls(gunner_client, gunner, true, action, 0);
    pump([&] { return SecondJoinClient.VehiclePassenger.at(vehicle) == gunner; });
    controls(driver_client, driver, false, 0, 1);
    Check(state(5, 90), "Driver fired while the gunner controlled the weapon");
    controls(gunner_client, gunner, false, 0, 1);
    pump([&] { return state(4, 80); });
    controls(driver_client, driver, false, toggle_gunner, 1);
    pump([&] { return state(3, 70, true); });
    controls(driver_client, driver, false, 0, 2);
    pump([&] { return state(2, 38, true) && !SecondJoinClient.ExplosionOwners.empty(); });
    Check(SecondJoinClient.ExplosionOwners == std::vector<int>{driver}, "Vehicle shell did not credit the active gunner");

    controls(driver_client, driver, false, 0, 2, false);
    session.Advance(20ms);
    Check(session.Take_Combat_Hits().empty(), "The rocket dealt damage before travelling to the target");
    controls(target_client, target, true, 0, 0, false, 255);
    for (int step = 0; step < 30; ++step) {
        session.Advance(20ms);
    }
    pump([&] { return state(1, 5, true) && SecondJoinClient.ExplosionOwners.size() == 2; });
    Check(SecondJoinClient.ExplosionPositions.back().Y > 2.55f &&
        SecondJoinClient.ExplosionOwners.back() == driver, "Rocket did not follow the target out of its launch line");

    advance();
    controls(driver_client, driver, false, 0, 2, false, 128, {15, 0, 15});
    for (int step = 0; step < 40; ++step) {
        session.Advance(100ms);
    }
    pump([&] { return FirstJoinClient.ExplosionOwners.size() == 3 && SecondJoinClient.ExplosionOwners.size() == 3; });
    Check(SecondJoinClient.ExplosionPositions.back().Z > 5 && SecondJoinClient.ExplosionOwners.back() == driver,
        "A missed rocket did not detonate at the end of its flight");
}

void Check_Map_Rotation(const HeadlessCollision &collision, const HeadlessCollision &next_collision, bool loop)
{
    FirstJoinClient = {};
    SecondJoinClient = {};
    LateJoinClient = {};
    LoadingJoinClient = {};
    const std::vector<HeadlessDamageRule> rules{{1, 0}};
    const HeadlessJoinData data{42, 1, 2, {{17, rules}, {23, rules}}, {{{400, "soldier0", 100, 50, 1, Fixture_Weapons(0), 600},
        {401, "soldier1", 100, 50, 1, Fixture_Weapons(1), 601}}}};
    auto next_data = data;
    next_data.Soldiers[PLAYERTYPE_NOD].DefinitionId = 410;
    next_data.Soldiers[PLAYERTYPE_GDI].DefinitionId = 411;
    // Test a points lead over more kills when looping, and the kill tiebreaker when ending the cycle.
    const int combat_team = loop ? PLAYERTYPE_NOD : PLAYERTYPE_GDI;
    auto &combat_preset = next_data.Soldiers[combat_team];
    combat_preset.Weapons[1].PrimaryFire->Bullet = HeadlessBulletDefinition{200, 0, 20, 400, 0};
    combat_preset.DamagePoints = loop ? 0.5f : 0.0f;
    combat_preset.DeathPoints = loop ? 4.0f : 0.0f;
    const std::vector<HeadlessMap> maps{{"C&C_Test.mix", collision, data}, {"C&C_Next.mix", next_collision, next_data}};
    HeadlessJoinOptions options;
    options.Owner = u"FixtureHost";
    options.Title = u"Join fixture";
    options.Motd = u"Ready";
    options.Password = u"testpass";
    options.Address = htonl(INADDR_LOOPBACK);
    options.TimeLimit = 23;
    options.LoopMaps = loop;
    options.FriendlyFire = true;
    cConnection server;
    Check(server.Init_As_Server(0, 16, true, INADDR_LOOPBACK), "Could not bind round test server");
    server.Set_Bandwidth_Budget_Out(TestBandwidth);
    JoinPort = server.Get_Local_Port();
    JoinKey = data.VersionKey;
    HeadlessPlayerSession session(maps.front().Collision, server);
    HeadlessJoin join(server, session, maps, options);
    server.Install_Application_Acceptance_Handler([&](cPacket &packet) { return join.Accept(packet); });
    server.Install_Conn_Handler([&](int id) { join.Connected(id); });
    int received = 0;
    server.Install_Server_Packet_Handler([&](cPacket &packet, int id) {
        join.Receive(packet, id);
        ++received;
    });

    cConnection first;
    cConnection second;
    cConnection late;
    cConnection loading;
    const auto pump = [&](const auto &ready) {
        Pump_Clients({&first, &second, &late, &loading}, [&] {
            server.Service_Read();
            join.Close_Pending();
            server.Service_Send(true);
            return ready();
        });
    };
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    Connect_Join_Client(late, u"Late", u"testpass", JoinKey, Receive_Late_Join);
    Connect_Join_Client(loading, u"Loading", u"testpass", JoinKey, Receive_Loading_Join);
    pump([&] { return FirstJoinClient.OptionsTime && SecondJoinClient.OptionsTime && LateJoinClient.OptionsTime &&
        LoadingJoinClient.OptionsTime; });
    Check(first.Get_Local_Id() == 1 && second.Get_Local_Id() == 2, "Unexpected round test peer IDs");
    cPacket control;
    Write_Movement(control, FirstControlObject, 1, -1, {0, 0, 0});
    first.Send_Packet_To_Individual(control, SERVER_RHOST_ID, SEND_RELIABLE);
    Send_Bio(first, u"First", PLAYERTYPE_GDI, 1, "C&C_Test.mix");
    Send_Bio(second, u"Second", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    pump([&] { return FirstJoinClient.Soldiers.size() == 2 && SecondJoinClient.Soldiers.size() == 2; });
    const auto old_soldiers = FirstJoinClient.Soldiers;
    const auto players = FirstJoinClient.Players;

    const auto expired = HeadlessJoin::Clock::now() + 23min;
    Check(join.Update_Round(expired), "The first map must continue into intermission");
    pump([&] { return FirstJoinClient.Round == 2 && SecondJoinClient.Round == 2; });
    Check(FirstJoinClient.MapCRC == NextMapCRC && SecondJoinClient.MapCRC == NextMapCRC &&
        !FirstJoinClient.CycleEnded && !SecondJoinClient.CycleEnded, "Round result did not name the next map");
    Check(FirstJoinClient.LastWinner == PLAYERTYPE_NOD && SecondJoinClient.LastWinner == PLAYERTYPE_NOD,
        "An exact tie did not use the first team in the original order");
    cPacket announcement;
    join.Write_Lan_Announcement(announcement, options.Address, 1, true);
    Check(Field<BYTE>(announcement) == 0, "Unexpected LAN announcement type");
    WCHAR owner[64];
    announcement.Get_Wide_Terminated_String(owner, 64);
    Check(Field<uint32>(announcement) == 1 && Field<bool>(announcement) && Field<int>(announcement) == 2 &&
        Check_Game_Info(announcement, NextMapCRC) == 4, "LAN discovery must advertise the incoming map");

    const auto finish_loading = [&](cConnection &client, int offset = 2) {
        const int before = received;
        Send_Loading(client, offset, true);
        Send_Loading(client, offset + 1, false);
        pump([&] { return received >= before + 2; });
    };
    join.Update_Round(expired + 9s);
    finish_loading(first);
    Check(FirstJoinClient.Soldiers == old_soldiers && !FirstJoinClient.GameDataTime,
        "A client that loaded early must wait for intermission to end");

    join.Update_Round(expired + 10s);
    pump([&] { return FirstJoinClient.GameDataTime && SecondJoinClient.Soldiers.empty(); });
    Check(*FirstJoinClient.GameDataTime == 1380 && FirstJoinClient.Soldiers.size() == 1 &&
        FirstJoinClient.Soldiers.at(1) != old_soldiers.at(1) && !SecondJoinClient.GameDataTime,
        "Only the ready player should respawn with a reset clock when the next round starts");

    join.Update_Round(expired + 11s);
    finish_loading(second);
    pump([&] { return SecondJoinClient.GameDataTime && FirstJoinClient.Soldiers.size() == 2 &&
        SecondJoinClient.Soldiers.size() == 2; });
    Check(*SecondJoinClient.GameDataTime == 1379 && SecondJoinClient.Soldiers.at(2) != old_soldiers.at(2) &&
        FirstJoinClient.Soldiers == SecondJoinClient.Soldiers && FirstJoinClient.Players == players &&
        SecondJoinClient.Players == players, "Round restart did not preserve the players and replace their soldiers");

    const int new_soldier = FirstJoinClient.Soldiers.at(1);
    Check(std::abs(FirstJoinClient.Y.at(new_soldier) - 1.2f) < 0.1f,
        "The restarted player did not use the next map's spawn position and coordinate precision");
    const int before = received;
    cPacket movement;
    Write_Movement(movement, FirstControlObject, 0, new_soldier, {0, 8, 0}, 61.0f, 10);
    first.Send_Packet_To_Individual(movement, SERVER_RHOST_ID, SEND_UNRELIABLE);
    pump([&] { return received > before; });
    session.Advance(100ms);
    pump([&] { return FirstJoinClient.Y[new_soldier] > 1.5f && SecondJoinClient.Y[new_soldier] > 1.5f; });

    Send_Bio(late, u"Late", combat_team, 1, "C&C_Test.mix");
    pump([&] { return LateJoinClient.Round == 2; });
    Check(LateJoinClient.MapCRC == NextMapCRC && LateJoinClient.Players.count(3) == 1 &&
        LateJoinClient.Soldiers.empty(), "A join finishing on the previous map must be redirected before spawning");
    finish_loading(late);
    pump([&] { return LateJoinClient.GameDataTime && FirstJoinClient.Soldiers.count(3); });

    for (int i = 0; i < 11; ++i) {
        session.Advance(100ms); // Wait out the automatic weapon switch after spawning.
    }
    const int before_shot = received;
    const int shooter = loop ? 2 : 1;
    cPacket friendly_shot;
    if (loop) {
        Write_Movement(friendly_shot, FirstControlObject + 100000, 2, SecondJoinClient.Soldiers.at(2),
            {12, 0, 1.62f}, 61.0f, 10, 0, 1, false);
        second.Send_Packet_To_Individual(friendly_shot, SERVER_RHOST_ID, SEND_RELIABLE);
    } else {
        Write_Movement(friendly_shot, FirstControlObject, 0, new_soldier, {0, -4, 1.62f}, 61.0f, 10, 0, 1, false);
        first.Send_Packet_To_Individual(friendly_shot, SERVER_RHOST_ID, SEND_UNRELIABLE);
    }
    pump([&] { return received > before_shot; });
    session.Advance(50ms);
    join.Update_Combat();
    const float expected_score = loop ? -54 : 0;
    const auto scored = [&](const Join_Client_State &client) {
        const int object = client.Players.at(shooter);
        return Has_Combat_Counts(client, shooter, 3, combat_team, combat_team) &&
            client.PlayerScores.at(object) == expected_score && client.PlayerCredits.at(object) == 0 &&
            client.TeamScores.at(combat_team) == expected_score;
    };
    pump([&] {
        return scored(FirstJoinClient) && scored(SecondJoinClient) && scored(LateJoinClient) &&
            LoadingJoinClient.TeamCounts.at(combat_team) == std::pair<int, int>{1, 1} &&
            LoadingJoinClient.TeamScores.at(combat_team) == expected_score;
    });
    Check(LoadingJoinClient.KillMessages.empty() && LoadingJoinClient.PlayerCounts.empty(),
        "A peer still loading received player statistics or a kill message before the player objects");

    const auto cycle_end = expired + 10s + 23min;
    Check(join.Update_Round(cycle_end), "The last map must send a result before finishing the cycle");
    pump([&] { return FirstJoinClient.Round == 3 && SecondJoinClient.Round == 3 && LateJoinClient.Round == 3; });
    Check(FirstJoinClient.CycleEnded == !loop && FirstJoinClient.MapCRC == (loop ? TestMapCRC : NextMapCRC),
        "The last map did not honor DoMapsLoop");
    Check(FirstJoinClient.LastWinner == PLAYERTYPE_GDI && SecondJoinClient.LastWinner == PLAYERTYPE_GDI &&
        LateJoinClient.LastWinner == PLAYERTYPE_GDI, "The timed result did not rank by score and then kills");
    cPacket final_announcement;
    join.Write_Lan_Announcement(final_announcement, options.Address, 2, true);
    Check(Field<BYTE>(final_announcement) == 0, "Unexpected LAN announcement type after the last map");
    final_announcement.Get_Wide_Terminated_String(owner, 64);
    Check(Field<uint32>(final_announcement) == 2 && Field<bool>(final_announcement) == loop,
        "A finished map cycle must withdraw its LAN entry");
    Check(join.Update_Round(cycle_end + 10s) == loop, "Final intermission must honor DoMapsLoop");
    if (loop) {
        finish_loading(first, 4);
        pump([&] { return FirstJoinClient.GameDataTime && FirstJoinClient.Soldiers.count(1); });
        Check(std::abs(FirstJoinClient.Y.at(FirstJoinClient.Soldiers.at(1)) - 2.0f) < 0.1f,
            "Wrapping the map cycle did not restore the first map's spawn and coordinate precision");
        for (const auto *client : {&FirstJoinClient, &SecondJoinClient, &LateJoinClient, &LoadingJoinClient}) {
            const auto zero = [](const auto &entry) { return entry.second == std::pair<int, int>{0, 0}; };
            const auto zero_points = [](const auto &entry) { return entry.second == 0; };
            Check(std::all_of(client->PlayerCounts.begin(), client->PlayerCounts.end(), zero) &&
                std::all_of(client->TeamCounts.begin(), client->TeamCounts.end(), zero) &&
                std::all_of(client->PlayerScores.begin(), client->PlayerScores.end(), zero_points) &&
                std::all_of(client->PlayerCredits.begin(), client->PlayerCredits.end(), zero_points) &&
                std::all_of(client->TeamScores.begin(), client->TeamScores.end(), zero_points),
                "The next round did not reset player and team combat statistics");
        }
    }
}

void Check_Original_Join(unsigned short port, const std::string &definitions, const std::string &armor,
    LanReceiver &lan)
{
    Check(cNetUtil::Protocol_Init(false), "IPv4 unavailable for the join test");
    FirstJoinClient = {};
    SecondJoinClient = {};
    JoinPort = port;
    const std::string version = "RENEGADE 1234 strings.tdb 145 ";
    auto ddb_crc = CRC::Memory(reinterpret_cast<const unsigned char *>(definitions.data()), definitions.size());
    const auto data_crc = CRC::Memory(reinterpret_cast<const unsigned char *>(armor.data()), armor.size(), ddb_crc);
    JoinKey = static_cast<uint32>(CRCEngine()(version.data(), version.size())) ^ data_crc;
    lan.Expect(true, 0);

    auto refuse = [&](const WCHAR *name, const WCHAR *password, uint32 key, REFUSAL_CODE expected) {
        cConnection client;
        refusal = REFUSAL_CLIENT_ACCEPTED;
        Connect_Join_Client(client, name, password, key, Receive_First_Join);
        Pump_Clients({&client}, [&] { return client.Is_Destroy(); });
        Check(refusal == expected && !client.Is_Established(), "Wrong refusal code for a join request");
    };
    refuse(u"WrongKey", u"testpass", JoinKey ^ 1, REFUSAL_VERSION_MISMATCH);
    refuse(u"WrongPassword", u"wrong", JoinKey, REFUSAL_BAD_PASSWORD);

    cConnection first;
    Connect_Join_Client(first, u"First", u"testpass", JoinKey, Receive_First_Join);
    Pump_Clients({&first}, [&] { return FirstJoinClient.OptionsTime.has_value(); });
    Check(first.Is_Established() && FirstJoinClient.Players.empty(), "Player objects arrived before map load");
    refuse(u"first", u"testpass", JoinKey, REFUSAL_PLAYER_EXISTS);

    cPacket control;
    Write_Movement(control, FirstControlObject, 1, -1, {0, 0, 0});
    first.Send_Packet_To_Individual(control, SERVER_RHOST_ID, SEND_RELIABLE);
    Send_Bio(first, u"First", PLAYERTYPE_GDI, 1, "Wrong.mix");
    const auto deadline = std::chrono::steady_clock::now() + 50ms;
    Pump_Clients({&first}, [&] { return std::chrono::steady_clock::now() >= deadline; });
    Check(FirstJoinClient.Players.empty(), "A bio from a different map spawned a soldier");
    Send_Bio(first, u"First", PLAYERTYPE_GDI, 2, "C&C_Test.mix");
    Pump_Clients({&first}, [&] { return FirstJoinClient.GameDataTime.has_value(); });
    const int first_soldier = FirstJoinClient.Soldiers.at(1);

    const auto late_join = std::chrono::steady_clock::now() + 1100ms;
    Pump_Clients({&first}, [&] { return std::chrono::steady_clock::now() >= late_join; });
    cConnection second;
    Connect_Join_Client(second, u"Second", u"testpass", JoinKey, Receive_Second_Join);
    Pump_Clients({&first, &second}, [&] { return SecondJoinClient.OptionsTime.has_value(); });
    Send_Bio(second, u"Second", PLAYERTYPE_NOD, 1, "C&C_Test.mix");
    Pump_Clients({&first, &second}, [&] {
        return SecondJoinClient.GameDataTime && FirstJoinClient.Soldiers.size() == 2 && SecondJoinClient.Soldiers.size() == 2;
    });
    Check(*FirstJoinClient.OptionsTime - *SecondJoinClient.OptionsTime >= 1.0f &&
        *FirstJoinClient.GameDataTime > *SecondJoinClient.GameDataTime,
        "A later player must receive the time remaining in the same round");
    lan.Expect(true, 2);

    cPacket movement;
    Write_Movement(movement, FirstControlObject, 0, first_soldier, {0, 8, 0});
    first.Send_Packet_To_Individual(movement, SERVER_RHOST_ID, SEND_UNRELIABLE);
    Pump_Clients({&first, &second}, [&] {
        return FirstJoinClient.Y[first_soldier] > 2.25f && SecondJoinClient.Y[first_soldier] > 2.25f;
    });

    const auto send_controls = [&](ULONG buttons, ULONG triggers, const Vector3 &target = Vector3(0, 8, 0)) {
        cPacket input;
        Write_Movement(input, FirstControlObject, 0, first_soldier, target, 21.0f, 8, buttons, triggers, false);
        first.Send_Packet_To_Individual(input, SERVER_RHOST_ID, SEND_UNRELIABLE);
    };
    const auto wait = [&](auto elapsed) {
        const auto until = std::chrono::steady_clock::now() + elapsed;
        Pump_Clients({&first, &second}, [&] { return std::chrono::steady_clock::now() >= until; });
    };
    const auto replicated = [&](int rounds, ULONG triggers) {
        return FirstJoinClient.Rounds.at(first_soldier) == rounds &&
            SecondJoinClient.Rounds.at(first_soldier) == rounds &&
            FirstJoinClient.FireControls.at(first_soldier) == triggers &&
            SecondJoinClient.FireControls.at(first_soldier) == triggers;
    };
    const auto fire = [&](ULONG trigger, int remaining, const Vector3 &target = Vector3(0, 8, 0)) {
        send_controls(0, trigger, target);
        Pump_Clients({&first, &second}, [&] { return replicated(remaining, trigger); });
    };
    constexpr ULONG primary = 1;
    constexpr ULONG secondary = 2;
    fire(primary, 220);
    Pump_Clients({&first, &second}, [&] { return replicated(220, 0); });
    wait(300ms); // The first shot's half-second cooldown must finish before reloading.
    send_controls(1u << ControlClass::BOOLEAN_WEAPON_RELOAD, primary);
    Pump_Clients({&first, &second}, [&] { return replicated(220, primary); });
    Pump_Clients({&first, &second}, [&] { return replicated(220, 0); });
    wait(150ms); // The held trigger timed out before the reload could complete.
    fire(secondary, 213);
    wait(550ms);
    fire(primary, 193); // Without the manual reload only 13 of the required 20 rounds would remain in the clip.
    wait(550ms);
    fire(primary, 180); // Empty the clip.
    wait(900ms);
    fire(primary, 160); // The server automatically refilled the clip from the remaining reserve.
    send_controls(0, 0);
    Pump_Clients({&first, &second}, [&] { return replicated(160, 0); });

    const int second_soldier = SecondJoinClient.Soldiers.at(2);
    const auto score = [&](float points) {
        const auto meets = [&](const Join_Client_State &client) {
            const int attacker = client.Players.at(1);
            const int victim = client.Players.at(2);
            return std::abs(client.PlayerScores.at(attacker) - points) < 0.001f &&
                std::abs(client.PlayerCredits.at(attacker) - points) < 0.001f &&
                std::abs(client.TeamScores.at(PLAYERTYPE_GDI) - points) < 0.001f &&
                client.TeamScores.at(PLAYERTYPE_NOD) == 0 &&
                client.PlayerScores.at(victim) == 0 && client.PlayerCredits.at(victim) == 0;
        };
        return meets(FirstJoinClient) && meets(SecondJoinClient);
    };
    const auto defense = [&](int hp, int shield) {
        cEncoderTypeEntry encoder;
        encoder.Init(0, 2000, 1);
        ULONG health_code, shield_code;
        encoder.Scale(hp, health_code);
        encoder.Scale(shield, shield_code);
        const auto matches = [&](const Join_Client_State &client) {
            const auto &vital = client.Vitals.at(second_soldier);
            return vital.Dead == (hp == 0) && vital.Health == health_code && vital.Shield == shield_code;
        };
        return matches(FirstJoinClient) && matches(SecondJoinClient);
    };
    const auto aim_at_second = [&] {
        return Vector3(-12, SecondJoinClient.Y.at(second_soldier) - FirstJoinClient.Y.at(first_soldier), 1.62f);
    };
    wait(550ms);
    fire(primary, 140, aim_at_second());
    wait(900ms);
    Check(defense(100, 50), "Static projectile cover did not block the rifle shot");
    Check(score(0), "A blocked projectile earned points");

    const int second_control_id = FirstControlObject + 100000;
    cPacket sidestep;
    Write_Movement(sidestep, second_control_id, 2, second_soldier, {0, -8, 0}, 21.0f, 8, 0, secondary);
    second.Send_Packet_To_Individual(sidestep, SERVER_RHOST_ID, SEND_RELIABLE);
    wait(300ms);
    Check(SecondJoinClient.Y.at(second_soldier) <= 1.25f, "The target could not leave cover");
    Check(SecondJoinClient.Rounds.at(second_soldier) == 233, "The target did not spend ammunition before dying");
    fire(primary, 120, aim_at_second());
    Check(defense(100, 50), "The rifle projectile arrived before its travel time");
    Pump_Clients({&first, &second}, [&] { return defense(82, 14); });
    Pump_Clients({&first, &second}, [&] { return score(18.0f); });
    wait(550ms);
    fire(primary, 100, aim_at_second());
    Pump_Clients({&first, &second}, [&] { return defense(48, 0); });
    Pump_Clients({&first, &second}, [&] { return score(38.75f); });
    wait(550ms);
    fire(secondary, 93, aim_at_second());
    Pump_Clients({&first, &second}, [&] { return defense(3, 0); });
    Check(FirstJoinClient.KillMessages.empty() && SecondJoinClient.KillMessages.empty() &&
        FirstJoinClient.PlayerCounts.at(FirstJoinClient.Players.at(1)) == std::pair<int, int>{0, 0},
        "A nonlethal hit was counted as a kill");
    wait(550ms);
    fire(secondary, 86, aim_at_second());
    Pump_Clients({&first, &second}, [&] { return defense(0, 0); });
    const auto counted = [&] {
        return Has_Combat_Counts(FirstJoinClient, 1, 2, PLAYERTYPE_GDI, PLAYERTYPE_NOD) &&
            Has_Combat_Counts(SecondJoinClient, 1, 2, PLAYERTYPE_GDI, PLAYERTYPE_NOD);
    };
    Pump_Clients({&first, &second}, counted);
    Pump_Clients({&first, &second}, [&] { return score(66.5f); });

    const float dead_position = SecondJoinClient.Y.at(second_soldier);
    cPacket dead_input;
    Write_Movement(dead_input, second_control_id, 0, second_soldier, {12, 0, 1.62f}, 21.0f, 8,
        1u << ControlClass::BOOLEAN_SELECT_WEAPON_1, primary);
    second.Send_Packet_To_Individual(dead_input, SERVER_RHOST_ID, SEND_UNRELIABLE);
    wait(300ms);
    Check(SecondJoinClient.Y.at(second_soldier) == dead_position &&
        FirstJoinClient.FireControls.at(second_soldier) == 0 && SecondJoinClient.SelectedWeapon.at(second_soldier) == 600,
        "A defeated soldier could still move, change weapons or fire");
    Check(SecondJoinClient.Soldiers.at(2) == second_soldier && !SecondJoinClient.Deleted.count(second_soldier),
        "The server removed the defeated soldier before the respawn delay");

    const auto players = SecondJoinClient.Players;
    const auto round_time = SecondJoinClient.GameDataTime;
    const auto respawned = [&](const Join_Client_State &client) {
        const auto soldier = client.Soldiers.find(2);
        return client.Deleted.count(second_soldier) && soldier != client.Soldiers.end() && soldier->second != second_soldier;
    };
    Pump_Clients({&first, &second}, [&] { return respawned(FirstJoinClient) && respawned(SecondJoinClient); });
    const int replacement = SecondJoinClient.Soldiers.at(2);
    const float spawn_y = SecondJoinClient.Y.at(replacement);
    Check(FirstJoinClient.Soldiers == SecondJoinClient.Soldiers && FirstJoinClient.Players == players &&
        SecondJoinClient.Players == players && SecondJoinClient.Round == 1 && SecondJoinClient.GameDataTime == round_time,
        "Replacing a soldier changed players or reloaded the round");
    Check(std::abs(spawn_y - 2.0f) < 0.1f && SecondJoinClient.Rounds.at(replacement) == 240 &&
        SecondJoinClient.SelectedWeapon.at(replacement) == 600,
        "The replacement did not spawn with the same team's original health, position and loadout");
    Check(counted() && score(66.5f), "Respawning cleared or duplicated combat statistics");

    cPacket stale;
    Write_Movement(stale, second_control_id, 0, second_soldier, {0, -8, 0});
    second.Send_Packet_To_Individual(stale, SERVER_RHOST_ID, SEND_UNRELIABLE);
    wait(300ms);
    Check(SecondJoinClient.Y.at(replacement) == spawn_y, "Old soldier input reached the replacement");
    cPacket resumed;
    Write_Movement(resumed, second_control_id, 0, replacement, {0, -8, 0});
    second.Send_Packet_To_Individual(resumed, SERVER_RHOST_ID, SEND_UNRELIABLE);
    Pump_Clients({&first, &second}, [&] {
        return FirstJoinClient.Y.at(replacement) < spawn_y - 0.4f && SecondJoinClient.Y.at(replacement) < spawn_y - 0.4f;
    });

    const auto select = [&](ControlClass::BooleanControl button, int expected) {
        send_controls(1u << button, 0);
        Pump_Clients({&first, &second}, [&] {
            return FirstJoinClient.SelectedWeapon.at(first_soldier) == expected &&
                SecondJoinClient.SelectedWeapon.at(first_soldier) == expected;
        });
    };
    select(ControlClass::BOOLEAN_WEAPON_NEXT, 620);
    select(ControlClass::BOOLEAN_WEAPON_PREV, 601);
    select(ControlClass::BOOLEAN_SELECT_WEAPON_1, 610);
    select(ControlClass::BOOLEAN_SELECT_NO_WEAPON, 0);
    select(ControlClass::BOOLEAN_WEAPON_NEXT, 610);

    cPacket goodbye;
    goodbye.Add(FirstControlObject + 3);
    goodbye.Add(static_cast<BYTE>(15));
    goodbye.Add(false);
    goodbye.Add(1025); // NETCLASSID_CLIENTGOODBYEEVENT.
    goodbye.Add(1);
    first.Send_Packet_To_Individual(goodbye, SERVER_RHOST_ID, SEND_RELIABLE);
    Pump_Clients({&first, &second}, [&] {
        return SecondJoinClient.Deleted.count(first_soldier) && SecondJoinClient.Deleted.count(FirstJoinClient.Players.at(1));
    });
    lan.Expect(true, 1);
}

} // namespace

int main(int argc, char **argv)
{
    try {
        Check(argc == 2, "Expected the path to renegade_fds");
        TestDirectory fixture;
        const auto data = fixture.Path / "Data";
        fs::create_directory(data);
        const auto settings = data / "Settings.ini";
        const auto master = fixture.Path / "server.ini";

        const auto static_data = Static_Data();
        const auto dynamic_data = Dynamic_Data();
        const auto definitions = Definitions();
        const auto translations = Chunk(0x90000, Chunk(0x07141200, Micro(1, uint32{145}), false));
        const std::string armor = "[Armor_Types]\n2=Flesh\n1=Kevlar\n[Warhead_Types]\n3=None\n2=Bullets\n"
            "[Armor_Save_IDs]\nFlesh=17\nKevlar=23\n[Scale_Flesh]\nBullets=1.5\n"
            "[Scale_Kevlar]\nBullets=2\n[Shield_Kevlar]\nBullets=0.6\n";
        Write_Archive(data / "always.dbs", {{"STRINGS.TDB", translations}, {"OBJECTS.DDB", definitions}});
        std::ofstream(data / "ARMOR.ini") << armor;
        const auto dependencies = Chunk(0x04020527, Micro(1, "D:\\levels\\COLLIDERS.W3D"), false);
        const auto collision_data = Collision_Data();
        Write_Archive(data / "C&C_Test.mix", {{"C&C_TEST.LDD", dynamic_data}, {"C&C_TEST.LSD", static_data},
            {"C&C_TEST.DEP", dependencies}, {"COLLIDERS.W3D", collision_data}});
        std::ofstream(master) << "[Server]\r\nConfig=settings.ini\r\nGameType=LAN\r\nPort=0\r\nNickname=FixtureHost\r\n";
        std::ofstream(settings) << "[settings]\nMapName=c&c_test.MIX ; first map\nMaxPlayers=16\n";

        const MixArchive archive(data / "C&C_Test.mix");
        const MixArchive core(data / "always.dbs");
        const auto level = HeadlessLevel::Load(archive.Find("c&c_test.lsd").value(),
            archive.Find("c&c_test.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        Check(level.Static_Objects().size() == 3 && level.Node_Count() == 3 &&
            level.World_Bounds().Extent == Vector3(20, 20, 20) &&
            level.Find_Static_Candidates(Vector3(6, 0, 0)) == std::vector<std::size_t>{0, 1} &&
            level.Find_Static_Candidates(Vector3(-6, 0, 0)) == std::vector<std::size_t>{2} &&
            level.Find_Static_Candidates(Vector3(40, 0, 0)).empty(),
            "Legacy preorder AAB tree links or point query are incorrect");
        Check(level.Static_Objects()[1].InstanceId == 31 && level.Static_Objects()[1].Flags == 15 &&
            level.Static_Objects()[1].AssetName == "TESTMESH" &&
            level.Static_Objects()[1].Transform.Get_Translation() == Vector3(6, 0, 0),
            "Static physics model reference, flags or transform are incorrect");
        Check(level.Count_Player_Spawns(PLAYERTYPE_NOD) == 1 && level.Count_Player_Spawns(PLAYERTYPE_GDI) == 1 &&
            level.Spawners()[0].Transform.Get_Translation() == Vector3(-6, 2, 3),
            "Spawner definitions did not resolve to the correct team and position");
        Check(level.Buildings().size() == 1 && level.Buildings()[0].Id == 42 &&
            level.Buildings()[0].DefinitionId == 300 && level.Buildings()[0].PlayerType == PLAYERTYPE_GDI &&
            level.Buildings()[0].Position == Vector3(5, 1, 2) && !level.Buildings()[0].Powered,
            "Building placement and state did not survive loading");

        const auto collision = HeadlessCollision::Load(level,
            [&](const std::string &name) { return archive.Find(name); }, archive.Find("c&c_test.dep"));
        Check(collision.Collider_Count() == 15 && collision.Incomplete_Object_Count() == 0,
            "HLOD dependencies, top LOD or aggregate parts failed to load");
        const Vector3 start(6.5f, 0.125f, 3), end(6.5f, 0.125f, -1);
        const auto ground = collision.Cast_Ray(start, end, COLLISION_TYPE_PHYSICAL);
        Check(ground && ground->ObjectIndex == 0 && ground->Fraction == 0.75f &&
            ground->Point == Vector3(6.5f, 0.125f, 0) && ground->Normal == Vector3(0, 0, 1) &&
            ground->Surface == SURFACE_TYPE_DIRT && !ground->StartsInside,
            "Physical ray did not return the terrain triangle and its surface");
        const auto cover = collision.Cast_Ray(start, end, COLLISION_TYPE_PROJECTILE);
        Check(cover && std::abs(cover->Point.Z - 1.75f) < 0.0001f && !cover->StartsInside,
            "Projectile ray missed the nearer rotated box");
        const auto inside = collision.Cast_Ray(Vector3(6.5f, 0.125f, 1.5f), end, COLLISION_TYPE_PROJECTILE);
        Check(inside && inside->StartsInside && inside->Fraction == 0,
            "Projectile ray did not report that it started inside the collider");
        const auto camera = collision.Cast_Ray(Vector3(7.5f, 0.125f, 3), Vector3(7.5f, 0.125f, -1),
            COLLISION_TYPE_CAMERA);
        Check(camera && std::abs(camera->Point.Z - 1.75f) < 0.0001f,
            "Aligned aggregate box lost its translated center or world-aligned extents");
        Check(!collision.Cast_Ray(Vector3(7.9f, 2, 3), Vector3(7.9f, 2, -1), COLLISION_TYPE_PHYSICAL),
            "A ray that misses the terrain triangle but passes through its bounds must not hit");
        Check_Box_Sweeps(collision);
        Check_Soldier_Simulation(collision);
        Check_Player_Transport(collision);
        Write_Archive(data / "C&C_Buildings.mix", {{"BUILDINGS.LDD", Dynamic_Data(2, true)},
            {"BUILDINGS.LSD", Static_Data(2, 20, true)}, {"BUILDINGS.DEP", dependencies}, {"COLLIDERS.W3D", collision_data}});
        const MixArchive buildings_archive(data / "C&C_Buildings.mix");
        auto buildings_level = HeadlessLevel::Load(buildings_archive.Find("buildings.lsd").value(),
            buildings_archive.Find("buildings.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto buildings_collision = HeadlessCollision::Load(std::move(buildings_level),
            [&](const std::string &name) { return buildings_archive.Find(name); }, buildings_archive.Find("buildings.dep"));
        Check(buildings_collision.Building_For_Object(3) == 0 && buildings_collision.Building_For_Object(4) == 1 &&
            buildings_collision.Level().Static_Objects()[4].MCT, "Building parts were not associated with their owners");
        Check_Building_Combat(buildings_collision, true);
        Check_Building_Combat(buildings_collision, false);
        const HeadlessArmorTable charge_armor{{17, {{0.5f, 0}}}, {23, {{2, 0}}}};
        const auto charge_join_data = Load_Headless_Join_Data(838, charge_armor, core.Find("strings.tdb").value(),
            core.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        Write_Archive(data / "C&C_Vehicles.mix", {{"VEHICLES.LDD", Dynamic_Data(2, false, 6, VehicleFixture::Ground)},
            {"VEHICLES.LSD", Static_Data()}, {"VEHICLES.DEP", dependencies}, {"COLLIDERS.W3D", Collision_Data(2, true)}});
        const MixArchive vehicles_archive(data / "C&C_Vehicles.mix");
        auto vehicles_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            vehicles_archive.Find("vehicles.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto vehicles_collision = HeadlessCollision::Load(std::move(vehicles_level),
            [&](const std::string &name) { return vehicles_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Vehicle_Transport(vehicles_collision, charge_join_data);
        Write_Archive(data / "infantrycontacts.mix", {
            {"ENEMY.LDD", Dynamic_Data(2, false, -5, VehicleFixture::Ground)},
            {"SLOW.LDD", Dynamic_Data(2, false, -6.05f, VehicleFixture::Ground)},
            {"ALLY.LDD", Dynamic_Data(2, false, 6, VehicleFixture::AlliedImpact)}});
        const MixArchive infantry_contacts(data / "infantrycontacts.mix");
        const HeadlessArmorTable impact_armor{{17, {{0.5f, 0}, {1, 0}}}, {23, {{2, 0}, {1, 1}}}};
        const auto impact_join_data = Load_Headless_Join_Data(838, impact_armor, core.Find("strings.tdb").value(),
            core.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        for (const auto &[name, test] : {std::pair{"enemy.ldd", InfantryContact::Enemy},
                std::pair{"slow.ldd", InfantryContact::Slow}, std::pair{"ally.ldd", InfantryContact::Ally}}) {
            auto impact_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
                infantry_contacts.Find(name).value(), core.Find("objects.ddb").value(), std::nullopt);
            const auto impact_collision = HeadlessCollision::Load(std::move(impact_level),
                [&](const std::string &asset) { return vehicles_archive.Find(asset); }, vehicles_archive.Find("vehicles.dep"));
            Check_Vehicle_Infantry_Impact(impact_collision, impact_join_data, test);
        }
        Write_Archive(data / "C&C_Traffic.mix", {{"TRAFFIC.LDD", Dynamic_Data(2, false, 6, VehicleFixture::Traffic)},
            {"FLIGHT.LDD", Dynamic_Data(2, false, 6, VehicleFixture::Flight)},
            {"AUTHORED.LDD", Dynamic_Data(2, false, 6, VehicleFixture::AuthoredFlight)}});
        const MixArchive traffic_archive(data / "C&C_Traffic.mix");
        auto traffic_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            traffic_archive.Find("traffic.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto traffic_collision = HeadlessCollision::Load(std::move(traffic_level),
            [&](const std::string &name) { return vehicles_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Vehicle_Contacts(traffic_collision);
        auto flight_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            traffic_archive.Find("flight.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto flight_collision = HeadlessCollision::Load(std::move(flight_level),
            [&](const std::string &name) { return vehicles_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check(flight_collision.Level().Vehicles().front().SquishVelocity == 1.5f,
            "The default impact speed changed for a saved vehicle without the field");
        Check_Vehicle_Transport(flight_collision, charge_join_data);
        auto authored_flight_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            traffic_archive.Find("authored.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto authored_flight_collision = HeadlessCollision::Load(std::move(authored_flight_level),
            [&](const std::string &name) { return vehicles_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Vtol_Latency_Correction();
        Check_Authored_Aircraft_Flight(authored_flight_collision);
        Write_Archive(data / "suspension.mix", {{"SUSPENSION.LDD", Dynamic_Data(2, false, 6, VehicleFixture::Suspension)},
            {"TRACKS.LDD", Dynamic_Data(2, false, 6, VehicleFixture::Tracks)},
            {"COLLIDERS.W3D", Collision_Data(2, true, false, true)}});
        const MixArchive suspension_archive(data / "suspension.mix");
        const auto suspension_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            suspension_archive.Find("suspension.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto suspension_scene = [&](const HeadlessCollision::TireSurfaces *surfaces = nullptr) {
            return HeadlessCollision::Load(suspension_level, [&](const std::string &name) {
                return suspension_archive.Find(name);
            }, vehicles_archive.Find("vehicles.dep"), surfaces);
        };
        const auto suspension_collision = suspension_scene();
        Check_Ground_Suspension(suspension_collision);
        HeadlessCollision::TireSurfaces slippery, high_drag;
        slippery[SURFACE_TYPE_DIRT].Friction = 0.04f;
        high_drag[SURFACE_TYPE_DIRT].Drag = 180;
        Check_Tire_Traction(suspension_collision, suspension_scene(&slippery), suspension_scene(&high_drag));
        auto track_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            suspension_archive.Find("tracks.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto track_collision = HeadlessCollision::Load(std::move(track_level),
            [&](const std::string &name) { return suspension_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Track_Steering(track_collision);
        Write_Archive(data / "groundimpacts.mix", {
            {"CENTERED.LDD", Dynamic_Data(2, false, 6, VehicleFixture::GroundImpact)},
            {"GLANCING.LDD", Dynamic_Data(2, false, 6, VehicleFixture::GroundImpact, false, 0.24f)},
            {"COLLIDERS.W3D", Collision_Data(2, true, false, true, true)}});
        const MixArchive ground_impacts_archive(data / "groundimpacts.mix");
        for (const bool glancing : {false, true}) {
            auto impact_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
                ground_impacts_archive.Find(glancing ? "glancing.ldd" : "centered.ldd").value(),
                core.Find("objects.ddb").value(), std::nullopt);
            const auto impact_collision = HeadlessCollision::Load(std::move(impact_level),
                [&](const std::string &name) { return ground_impacts_archive.Find(name); },
                vehicles_archive.Find("vehicles.dep"));
            Check_Ground_Impact(impact_collision, glancing);
        }
        Check_Building_Combat(buildings_collision, true, &charge_join_data);
        const auto remote_join_data = Load_Headless_Join_Data(838, charge_armor, core.Find("strings.tdb").value(),
            core.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; },
            HeadlessSpawnCharacter::Engineer);
        Check_Building_Combat(buildings_collision, true, &remote_join_data, true);
        Write_Archive(data / "C&C_Proximity.mix", {{"PROXIMITY.LDD", Dynamic_Data(2, true, -5.15f)},
            {"PROXIMITY.LSD", Static_Data(2, 20, true)}, {"PROXIMITY.DEP", dependencies}, {"COLLIDERS.W3D", collision_data}});
        const MixArchive proximity_archive(data / "C&C_Proximity.mix");
        auto proximity_level = HeadlessLevel::Load(proximity_archive.Find("proximity.lsd").value(),
            proximity_archive.Find("proximity.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto proximity_collision = HeadlessCollision::Load(std::move(proximity_level),
            [&](const std::string &name) { return proximity_archive.Find(name); }, proximity_archive.Find("proximity.dep"));
        const auto proximity_join_data = Load_Headless_Join_Data(838, charge_armor, core.Find("strings.tdb").value(),
            core.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; },
            HeadlessSpawnCharacter::Technician);
        Check_Proximity_Combat(proximity_collision, proximity_join_data);
        Write_Archive(data / "repair-fixture.dbs", {{"OBJECTS.DDB", Definitions(true)}});
        const MixArchive repair_archive(data / "repair-fixture.dbs");
        const HeadlessArmorTable repair_armor{{17, {{0.5f, 0}, {1, 0}}}, {23, {{2, 0}, {1, 0}}},
            {25, {{0, 0}, {-1, 0}}}};
        const auto repair_join_data = Load_Headless_Join_Data(838, repair_armor, core.Find("strings.tdb").value(),
            repair_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; },
            HeadlessSpawnCharacter::Engineer);
        Check_Repair_Combat(proximity_collision, repair_join_data, true);
        Write_Archive(data / "vehicle-combat.mix", {{"COMBAT.LDD", Dynamic_Data(2, false, -4.15f, VehicleFixture::Ground)}});
        const MixArchive vehicle_combat_archive(data / "vehicle-combat.mix");
        auto vehicle_combat_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            vehicle_combat_archive.Find("combat.ldd").value(), repair_archive.Find("objects.ddb").value(), std::nullopt);
        const auto vehicle_combat_collision = HeadlessCollision::Load(std::move(vehicle_combat_level),
            [&](const std::string &name) { return vehicles_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Vehicle_Combat(vehicle_combat_collision, repair_join_data);
        const HeadlessArmorTable piercing_armor{{17, {{0.5f, 0}}, true}, {23, {{2, 1}}}};
        for (const auto armament : {VehicleArmament::Standard, VehicleArmament::Burst, VehicleArmament::Piercing}) {
            Write_Archive(data / "vehicle-weapons.dbs", {{"OBJECTS.DDB", Definitions(false, armament)}});
            const MixArchive vehicle_weapons_archive(data / "vehicle-weapons.dbs");
            const auto &armor_rules = armament == VehicleArmament::Piercing ? piercing_armor : charge_armor;
            const auto vehicle_weapons_data = Load_Headless_Join_Data(838, armor_rules, core.Find("strings.tdb").value(),
                vehicle_weapons_archive.Find("objects.ddb").value(), std::nullopt,
                [](const std::string &) { return std::nullopt; });
            Check_Vehicle_Weapons(vehicle_combat_collision, vehicle_weapons_data, armament);
        }
        Write_Archive(data / "special-damage.dbs", {{"OBJECTS.DDB", Definitions(false, VehicleArmament::SpecialDamage)}});
        const MixArchive special_damage_archive(data / "special-damage.dbs");
        const HeadlessArmorTable special_armor{{17, {{0.5f, 0}, {1, 0}}}, {23, {{2, 0}, {1, 0}}}};
        auto special_data = Load_Headless_Join_Data(838, special_armor, core.Find("strings.tdb").value(),
            special_damage_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        const auto &starting_weapons = special_data.Soldiers[PLAYERTYPE_GDI].Weapons;
        const auto sprayer = std::find_if(starting_weapons.begin(), starting_weapons.end(),
            [](const HeadlessSpawnWeapon &weapon) { return weapon.DefinitionId == 601; });
        Check(sprayer != starting_weapons.end() && sprayer->PrimaryFire && sprayer->PrimaryFire->Bullet &&
            sprayer->PrimaryFire->Bullet->ProjectileCount == 5 && sprayer->PrimaryFire->Bullet->SoftPierceLimit == 3,
            "Hip-fired chemical ammunition lost its projectile count or soft armor penetration");
        using Mode = HeadlessSpecialDamageMode;
        for (const auto mode : {Mode::Fire, Mode::CncFire, Mode::Chem, Mode::Electric, Mode::CncChem}) {
            special_data.SpecialDamageRules[0] = {mode, 1, 10, 1, 1, {false}};
            Check_Vehicle_Weapons(vehicle_combat_collision, special_data, VehicleArmament::SpecialDamage);
            special_data.SpecialDamageRules[0].ImmuneSkins[0] = true;
            Check_Vehicle_Weapons(vehicle_combat_collision, special_data, VehicleArmament::SpecialDamageImmune);
        }
        special_data.Explosions.emplace(654, HeadlessExplosionDefinition{654, 0.75f, 2, 1, false});
        special_data.SpecialDamageRules[0] = {Mode::Electric, 1, 0, 1, 1, {false}, 654};
        Check_Vehicle_Weapons(vehicle_combat_collision, special_data, VehicleArmament::SpecialDamage);
        Write_Archive(data / "vehicle-turret.mix", {{"OBJECTS.DDB", Definitions(false, VehicleArmament::Turret)},
            {"TURRET.LDD", Dynamic_Data(2, false, -4.15f, VehicleFixture::Ground, true)},
            {"COLLIDERS.W3D", Collision_Data(2, true, true)}});
        const MixArchive turret_archive(data / "vehicle-turret.mix");
        auto turret_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            turret_archive.Find("turret.ldd").value(), turret_archive.Find("objects.ddb").value(), std::nullopt);
        const auto turret_collision = HeadlessCollision::Load(std::move(turret_level),
            [&](const std::string &name) { return turret_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        Check_Vehicle_Weapon_Mount(turret_collision);
        const auto turret_join_data = Load_Headless_Join_Data(838, charge_armor, core.Find("strings.tdb").value(),
            turret_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        Check_Vehicle_Weapons(turret_collision, turret_join_data, VehicleArmament::Turret);
        Write_Archive(data / "stationary-defense.mix", {{"OBJECTS.DDB", Definitions(false, VehicleArmament::Standard)},
            {"DEFENSE.LDD", Dynamic_Data(2.65f, false, 5.6f, VehicleFixture::Defense)},
            {"COLLIDERS.W3D", Collision_Data(2, true, true)}});
        const MixArchive defense_archive(data / "stationary-defense.mix");
        auto defense_level = HeadlessLevel::Load(vehicles_archive.Find("vehicles.lsd").value(),
            defense_archive.Find("defense.ldd").value(), defense_archive.Find("objects.ddb").value(), std::nullopt);
        const auto defense_collision = HeadlessCollision::Load(std::move(defense_level),
            [&](const std::string &name) { return defense_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        const auto defense_join_data = Load_Headless_Join_Data(838, charge_armor, core.Find("strings.tdb").value(),
            defense_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        Check_Stationary_Defense(defense_collision, defense_join_data);
        Write_Archive(data / "obelisk.mix", {{"OBJECTS.DDB", Definitions(false, VehicleArmament::Obelisk)},
            {"OBELISK.LDD", Dynamic_Data(2.95f, false, 6, VehicleFixture::BuildingDefense)},
            {"OBELISK.LSD", Static_Data(2, 20, true)}, {"COLLIDERS.W3D", Collision_Data(2, true)}});
        const MixArchive obelisk_archive(data / "obelisk.mix");
        auto obelisk_level = HeadlessLevel::Load(obelisk_archive.Find("obelisk.lsd").value(),
            obelisk_archive.Find("obelisk.ldd").value(), obelisk_archive.Find("objects.ddb").value(), std::nullopt);
        const auto obelisk_collision = HeadlessCollision::Load(std::move(obelisk_level),
            [&](const std::string &name) { return obelisk_archive.Find(name); }, vehicles_archive.Find("vehicles.dep"));
        const HeadlessArmorTable obelisk_armor{{17, {{0.5f, 0}, {1, 0}}}, {23, {{2, 0}, {1, 0}}}};
        const auto obelisk_join_data = Load_Headless_Join_Data(838, obelisk_armor, core.Find("strings.tdb").value(),
            obelisk_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; });
        Check_Obelisk(obelisk_collision, obelisk_join_data);
        Check_Proximity_Combat(vehicle_combat_collision, proximity_join_data);
        const auto repair_mine_data = Load_Headless_Join_Data(838, repair_armor, core.Find("strings.tdb").value(),
            repair_archive.Find("objects.ddb").value(), std::nullopt, [](const std::string &) { return std::nullopt; },
            HeadlessSpawnCharacter::Technician);
        Check_Repair_Combat(proximity_collision, repair_mine_data, false);
        Write_Archive(data / "C&C_Next.mix", {{"C&C_NEXT.LDD", Dynamic_Data(1.2f)},
            {"C&C_NEXT.LSD", Static_Data(2, 60)}, {"C&C_NEXT.DEP", dependencies}, {"COLLIDERS.W3D", collision_data}});
        const MixArchive next_archive(data / "C&C_Next.mix");
        auto next_level = HeadlessLevel::Load(next_archive.Find("c&c_next.lsd").value(),
            next_archive.Find("c&c_next.ldd").value(), core.Find("objects.ddb").value(), std::nullopt);
        const auto next_collision = HeadlessCollision::Load(std::move(next_level),
            [&](const std::string &name) { return next_archive.Find(name); }, next_archive.Find("c&c_next.dep"));
        Check_Map_Rotation(collision, next_collision, true);
        Check_Map_Rotation(collision, next_collision, false);

        FdsProcess check(argv[1], fixture.Path, master, "--check");
        const auto check_status = check.Wait();
        Check(check_status == 0, "FDS rejected valid fixture: " + check.Output());
        Check(check.Output().find("Validated game data for 1 map(s)") != std::string::npos,
            "FDS did not validate the configured map");
        Check(check.Output().find("3 static objects in 3 spatial nodes, 1 buildings, 0 vehicles, 2 spawners") !=
            std::string::npos,
            "FDS did not load the headless scene before startup");
        Check(check.Output().find("15 colliders, 0 static objects with incomplete geometry; "
            "2/2 soldier-start ground rays hit; 2/2 ground box sweeps hit (0 initial overlaps)") != std::string::npos,
            "FDS did not load W3D collision from the selected map");
        Check(check.Output().find("Headless soldier spawns: Nod ready, GDI ready") != std::string::npos,
            "FDS did not validate grounded spawns for both teams");

        FdsProcess server(argv[1], fixture.Path, master);
        const auto port = server.Wait_For_Port();
        Check_Join_Refused(port);
        FdsProcess occupied(argv[1], fixture.Path, master, "--port", std::to_string(port).c_str());
        Check(occupied.Wait() == 1 && occupied.Output().find("Cannot bind UDP") != std::string::npos,
            "FDS must report an occupied port instead of silently choosing another");
        server.Stop();

        std::ofstream(settings, std::ios::app) << "ClientBuildNumber=1234\nbGameTitle=Join fixture\nbMotd=Ready\n"
            "TimeLimitMinutes=23\nIsPassworded=yes\nbPassword=testpass\n"
            "MapName00=C&C_Test.mix\nMapName01=C&C_Next.mix\nDoMapsLoop=yes\n";
        LanReceiver lan;
        FdsProcess joining(argv[1], fixture.Path, master, "--lan-destination", "127.0.0.1");
        try {
            Check_Original_Join(joining.Wait_For_Port(), definitions, armor, lan);
        } catch (const std::exception &error) {
            throw std::runtime_error(std::string(error.what()) + "\n" + joining.Output());
        }
        joining.Stop();
        lan.Expect(false);

        // The first entry claims an offset outside the archive's data section.
        {
            std::fstream broken(data / "C&C_Test.mix", std::ios::in | std::ios::out | std::ios::binary);
            broken.seekp(16 + static_data.size() + dynamic_data.size() + dependencies.size() + collision_data.size() + 8);
            Write_U32(broken, 0xffffff00u);
        }
        FdsProcess bad_mix(argv[1], fixture.Path, master, "--check");
        Check(bad_mix.Wait() == 1 && bad_mix.Output().find("Invalid MIX1 index entry") != std::string::npos,
            "FDS accepted an invalid map archive");

        Write_Archive(data / "C&C_Test.mix", {{"C&C_TEST.LDD", dynamic_data}, {"C&C_TEST.LSD", static_data},
            {"C&C_TEST.DEP", dependencies}, {"COLLIDERS.W3D", collision_data}});
        Write_Archive(data / "C&C_Next.mix", {{"C&C_NEXT.LDD", Dynamic_Data(1.2f)}, {"C&C_NEXT.LSD", Static_Data(300, 60)}});
        FdsProcess bad_level(argv[1], fixture.Path, master, "--check");
        Check(bad_level.Wait() == 1 && bad_level.Output().find("C&C_Next.mix: ") != std::string::npos &&
            bad_level.Output().find("invalid AAB tree node") != std::string::npos,
            "FDS accepted an invalid static object link on a later map in the cycle");

        Write_Archive(data / "C&C_Test.mix", {{"C&C_TEST.LDD", dynamic_data}, {"C&C_TEST.LSD", static_data},
            {"C&C_TEST.DEP", dependencies}, {"COLLIDERS.W3D", Collision_Data(999)}});
        FdsProcess bad_triangle(argv[1], fixture.Path, master, "--check");
        Check(bad_triangle.Wait() == 1 && bad_triangle.Output().find("Invalid W3D triangle") != std::string::npos,
            "FDS accepted an out-of-range W3D triangle index");
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
