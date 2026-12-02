// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef HEADLESS_LEVEL_H
#define HEADLESS_LEVEL_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "matrix3d.h"
#include "mixarchive.h"
#include "obbox.h"

class HeadlessLevel {
public:
    struct Bounds {
        Vector3 Center;
        Vector3 Extent;
        bool Contains(const Vector3 &point) const;
    };

    struct Spawner {
        int Id = 0;
        int DefinitionId = 0;
        int PlayerType = 0;
        bool Enabled = true;
        bool Primary = false;
        bool SoldierStartup = false;
        Matrix3D Transform{true};
    };

    enum class BuildingDefense { Obelisk, AdvancedGuardTower };
    enum class BuildingWeapon { Obelisk, GuardGun, GuardMissile };

    struct SoldierMovement {
        float Speed = 4;
        float JumpSpeed = 2;
        float GravityScale = 1;
        float WalkScale = 0.25f;
        float CrouchScale = 0.25f;
    };

    struct Building {
        std::uint32_t FactoryId = 0;
        int Id = 0;
        int DefinitionId = 0;
        int PlayerType = 0;
        bool Powered = true;
        Vector3 Position{0, 0, 0};
        Vector3 CollectionCenter{0, 0, 0};
        float CollectionRadius = 50;
        std::string MeshPrefix;
        float Health = 0;
        float HealthMax = 0;
        float Shield = 0;
        int SkinSaveId = 0;
        int ShieldSaveId = 0;
        unsigned MCTSkin = 0;
        float DamagePoints = 0;
        float DeathPoints = 0;
        std::optional<BuildingDefense> DefenseScript;
    };

    struct VehicleWeaponAxis {
        float Rate = 1;
        float Minimum = -10000;
        float Maximum = 10000;
    };

    struct AircraftAttitude {
        struct Axis {
            float Limit; // Radians.
            float Gain = 45.5f;
            float Damping = 12.75f;
        };
        // VTOLVehicleDefClass defaults for maps without a saved physics definition.
        Axis Pitch{0.2617994f};
        Axis Roll{0.3490659f};
    };

    struct AircraftFlight {
        float Mass = 1;
        float GravityScale = 1;
        float AirDrag = 0;
        float VerticalForce = 0;
        float HorizontalForce = 0;
        float MaxYawRate = 3.1415927f;
        float YawGain = 5;
    };

    struct GroundSuspension {
        float Mass = 1;
        float GravityScale = 1;
        float Spring = 3;
        float Damping = 0.75f;
        float Travel = 1;
        float MomentArm = 0;
        bool Fake = false;
    };

    struct GroundDrive {
        float EngineTorque = 0;
        std::string TorqueTable;
        std::array<float, 6> GearRatios{12.01f, 7.82f, 5.16f, 3.81f, 2.79f, 1};
        int GearCount = 4;
        float FinalDrive = 2.92f;
        float ShiftUpRpm = 7000;
        float ShiftDownRpm = 2000;
        float SteeringLimit = 0.7853982f; // Radians.
        float TrackTurnTorqueScale = 1;
        float Drag = 0;
        float TractionMultiplier = 2;
    };

    struct StationaryDefense {
        float MinimumRange = 0;
        float MaximumRange = 300;
        float AttackSeconds = 10;
        bool AimAtGround = false;
    };

    struct Vehicle {
        int DefinitionId = 0;
        int PlayerType = 0;
        int Seats = 0;
        bool UsesVehiclePhysics = false;
        bool Tracked = false;
        bool Aircraft = false;
        float Health = 0;
        float HealthMax = 0;
        float Shield = 0;
        float ShieldMax = 0;
        int SkinSaveId = 0;
        int ShieldSaveId = 0;
        float DamagePoints = 0;
        float DeathPoints = 0;
        int KilledExplosion = 0;
        float SquishVelocity = 1.5f;
        std::string Model;
        Matrix3D Transform{true};
        std::vector<OBBoxClass> Entrances;
        std::vector<Vector3> Exits;
        VehicleWeaponAxis WeaponTurn;
        VehicleWeaponAxis WeaponTilt;
        float SavedTurretTurn = 0;
        float SavedBarrelTilt = 0;
        std::optional<Vector3> SavedTarget;
        float SightRange = 0;
        float SightArc = 0;
        bool SightDownMuzzle = false;
        std::optional<StationaryDefense> DefenseScript;
        std::optional<std::size_t> ParentBuilding;
        BuildingWeapon Role = BuildingWeapon::GuardGun;
        AircraftAttitude Attitude;
        std::optional<AircraftFlight> Flight;
        std::optional<GroundSuspension> Suspension;
        GroundDrive Drive;
    };

    struct StaticObject {
        std::uint32_t FactoryId = 0;
        std::uint32_t InstanceId = 0;
        std::uint32_t Flags = 0;
        std::string AssetName;
        Matrix3D Transform{true};
        int DefinitionId = 0;
        bool BuildingAggregate = false;
        bool MCT = false;
    };

    static HeadlessLevel Load(const GameDataFile &static_data, const GameDataFile &dynamic_data,
        const GameDataFile &definitions, const std::optional<GameDataFile> &map_definitions);

    const Bounds &World_Bounds() const { return Nodes.front().Box; }
    std::size_t Node_Count() const { return Nodes.size(); }
    const std::vector<StaticObject> &Static_Objects() const { return LevelStaticObjects; }
    const std::vector<Spawner> &Spawners() const { return LevelSpawners; }
    const std::vector<Building> &Buildings() const { return LevelBuildings; }
    const std::vector<Vehicle> &Vehicles() const { return LevelVehicles; }
    std::size_t Count_Player_Spawns(int player_type) const;

    // Returns indices into Static_Objects() for the intersected tree nodes.
    // It does not test individual mesh geometry or collision flags.
    std::vector<std::size_t> Find_Static_Candidates(const Vector3 &point) const;
    std::vector<std::size_t> Find_Static_Candidates(const Vector3 &start, const Vector3 &end) const;
    std::vector<std::size_t> Find_Static_Candidates(const Vector3 &start, const Vector3 &end,
        const Vector3 &extent) const;

private:
    HeadlessLevel() = default;

    enum : std::size_t { NoNode = static_cast<std::size_t>(-1) };
    struct Node {
        Bounds Box;
        std::size_t Front = NoNode;
        std::size_t Back = NoNode;
        std::vector<std::size_t> Objects;
    };

    void Load_Static(const GameDataFile &data);
    void Load_Dynamic(const GameDataFile &data, const GameDataFile &definitions,
        const std::optional<GameDataFile> &map_definitions);
    template<class Intersects> std::vector<std::size_t> Collect_Static_Candidates(Intersects intersects) const;

    std::vector<Node> Nodes;
    std::vector<StaticObject> LevelStaticObjects;
    std::vector<Spawner> LevelSpawners;
    std::vector<Building> LevelBuildings;
    std::vector<Vehicle> LevelVehicles;
};

#endif // HEADLESS_LEVEL_H
