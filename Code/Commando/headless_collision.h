// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef HEADLESS_COLLISION_H
#define HEADLESS_COLLISION_H

#include <array>
#include <functional>
#include <memory>

#include "headless_level.h"
#include "w3d_file.h"

class AABoxClass;
class OBBoxClass;

class HeadlessCollision {
public:
    using FindAsset = std::function<std::optional<GameDataFile>(const std::string &)>;

    struct RayHit {
        std::size_t ObjectIndex;
        float Fraction;
        Vector3 Point;
        Vector3 Normal;
        std::uint32_t Surface;
        bool StartsInside;
    };

    struct BoxHit {
        std::size_t ObjectIndex;
        float Fraction;
        Vector3 Normal;
        std::optional<Vector3> ContactPoint;
        std::uint32_t Surface;
        bool StartsInside;
    };

    struct VehicleWeaponMount {
        enum class Joint { Turret, Barrel };

        struct Pivot {
            Matrix3D Transform; // Relative to the nearest controlled bone, or the vehicle root.
            std::optional<Joint> Parent;
        };

        struct Angles {
            float Turn = 0;
            float Tilt = 0;
        };

        std::array<std::optional<Pivot>, 2> Joints;
        std::array<std::optional<Pivot>, 4> Muzzles;
        std::vector<Vector3> Seats;
        float BarrelOffset = 0;

        bool Advance_Aim(const HeadlessLevel::Vehicle &definition, const Matrix3D &pose, const Vector3 &target,
            float seconds, Angles &angles) const;
        std::optional<Matrix3D> Muzzle_Transform(std::size_t index, const Matrix3D &pose, const Angles &angles) const;

    private:
        Matrix3D Pivot_Transform(const Pivot &pivot, const Matrix3D &pose, const Angles &angles) const;
        Matrix3D Joint_Transform(Joint joint, const Matrix3D &pose, const Angles &angles) const;
    };

    struct VehicleSpring {
        Matrix3D Transform;
        float Radius = 1;
        bool Driven = false;
        int Track = 0; // +1 for left, -1 for right.
        int Steering = 0; // +1 for steering, -1 for inverse steering.
    };

    struct TireSurface {
        float Friction = 0.5f;
        float Drag = 0;
    };

    using TireSurfaces = std::array<TireSurface, SURFACE_TYPE_MAX>;

    struct TorqueKey {
        float Output;
        float AngularSpeed;
        uint32 Extra;
    };

    static HeadlessCollision Load(HeadlessLevel level, const FindAsset &find_asset,
        const std::optional<GameDataFile> &map_dependencies, const TireSurfaces *tire_surfaces = nullptr);

    const HeadlessLevel &Level() const { return Scene; }
    std::size_t Collider_Count() const { return ColliderCount; }
    std::size_t Incomplete_Object_Count() const { return IncompleteObjects; }
    const OBBoxClass &Vehicle_Hull(std::size_t index) const { return VehicleHulls[index]; }
    const VehicleWeaponMount &Vehicle_Weapon_Mount(std::size_t index) const { return VehicleWeaponMounts[index]; }
    const std::vector<VehicleSpring> &Vehicle_Springs(std::size_t index) const { return VehicleSprings[index]; }
    const std::vector<TorqueKey> &Vehicle_Torque_Curve(std::size_t index) const { return VehicleTorqueCurves[index]; }
    const TireSurface &Tire_Surface(uint32 surface) const
    {
        return SurfaceTraction[surface < SurfaceTraction.size() ? surface : SURFACE_TYPE_DEFAULT];
    }

    // Cast against static W3D geometry, using a mask from coltype.h.
    std::optional<RayHit> Cast_Ray(const Vector3 &start, const Vector3 &end, unsigned mask,
        bool skip_permeable_terrain = false) const;
    std::optional<std::size_t> Building_For_Object(std::size_t object) const { return BuildingOwners[object]; }

    // Translate a box with its orthonormal basis held fixed, using a mask from coltype.h.
    // Zero displacement checks for penetration, which has no unique contact point.
    std::optional<BoxHit> Sweep_Box(const AABoxClass &box, const Vector3 &move, unsigned mask) const;
    std::optional<BoxHit> Sweep_Box(const OBBoxClass &box, const Vector3 &move, unsigned mask) const;

private:
    struct Geometry;
    struct Loader;

    struct Collider {
        std::shared_ptr<const Geometry> Shape;
        Matrix3D Transform;
        Matrix3D Inverse;

        AABoxClass Aligned_Box() const;
    };

    explicit HeadlessCollision(HeadlessLevel level);

    HeadlessLevel Scene;
    std::vector<std::vector<Collider>> Objects;
    std::vector<std::optional<std::size_t>> BuildingOwners;
    std::vector<OBBoxClass> VehicleHulls;
    std::vector<VehicleWeaponMount> VehicleWeaponMounts;
    std::vector<std::vector<VehicleSpring>> VehicleSprings;
    std::vector<std::vector<TorqueKey>> VehicleTorqueCurves;
    TireSurfaces SurfaceTraction{};
    std::size_t ColliderCount = 0;
    std::size_t IncompleteObjects = 0;
};

#endif // HEADLESS_COLLISION_H
