// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef HEADLESS_SIMULATION_H
#define HEADLESS_SIMULATION_H

#include <chrono>
#include <functional>
#include <map>
#include <optional>
#include <vector>

#include "headless_level.h"
#include "matrix3d.h"
#include "vector2.h"
#include "vector3.h"

class HeadlessCollision;
class AABoxClass;
class OBBoxClass;
struct CastResultStruct;

class HeadlessSimulation {
public:
    using Clock = std::chrono::steady_clock;
    using VehicleContactHandler = std::function<void(std::size_t vehicle, int soldier)>;
    static constexpr std::chrono::milliseconds TickInterval{20};

    struct Soldier {
        int PlayerType;
        int SpawnerId;
        Vector3 Position; // Feet in world space.
        Vector3 Velocity;
        float SpawnHeading;
        bool Grounded;
    };

    struct Vehicle {
        Matrix3D Transform;
        std::vector<int> Seats; // Peer IDs. An empty seat contains zero.
        Vector3 Velocity{0, 0, 0};
        Vector3 AngularVelocity{0, 0, 0}; // World-space radians per second.
        Vector3 Input{0, 0, 0}; // Forward, left and up in vehicle space.
        float Steering = 0;
        bool Falling = false;
        bool GroundMotion = false; // An unoccupied ground vehicle moving after an impact.
        std::uint64_t GroundMotionRevision = 0;

        int Driver() const { return Seats.empty() ? 0 : Seats.front(); }
    };

    explicit HeadlessSimulation(const HeadlessCollision &collision);

    enum class SoldierPace { Run, Walk, Crouch };

    bool Spawn_Soldier(int player_id, int player_type, const HeadlessLevel::SoldierMovement &movement = {});
    void Remove_Soldier(int player_id);
    const Soldier *Find_Soldier(int player_id) const;
    static AABoxClass Soldier_Bounds(const Vector3 &feet);
    const HeadlessCollision &Map_Collision() const { return Collision.get(); }

    // World-space movement axes in [-1, 1], held until the next input.
    bool Set_Move_Input(int player_id, const Vector2 &direction, SoldierPace pace = SoldierPace::Run, bool jump = false);
    void Set_Soldier_Solid(int player_id, bool solid);
    const Vehicle &Vehicle_State(std::size_t index) const { return Vehicles[index].State; }
    void Set_Vehicle_Seat(std::size_t index, std::size_t seat, int player_id, const Vector3 &position,
        bool grounded_exit = true);
    void Set_Vehicle_Input(std::size_t index, const Vector3 &input, float turn = 0);
    std::optional<Vector3> Find_Vehicle_Exit(std::size_t index, bool check_infantry = true) const;
    Vector3 Find_Wreck_Exit(std::size_t index, std::size_t seat) const;
    void Deactivate_Vehicle(std::size_t index);
    OBBoxClass Vehicle_Bounds(std::size_t index) const;
    void Advance(Clock::duration elapsed, const VehicleContactHandler &on_vehicle_contact = {});

private:
    struct Actor {
        Soldier State;
        HeadlessLevel::SoldierMovement Movement;
        Vector2 MoveInput{0, 0};
        float VerticalSpeed = 0;
        bool JumpRequested = false;
        bool Jumping = false;
        bool Seated = false;
        bool Solid = true;
    };

    struct VehicleActor {
        Vehicle State;
        float Speed = 0;
        bool Settled = false;
        bool Active = true;
        Vector2 TiltRates{0, 0}; // Roll and pitch rates.
        std::size_t Gear = 0;
        float ShiftRemaining = 0;
        float YawRate = 0;
    };

    struct GroundDriveStep {
        std::optional<Vector3> Velocity;
        float YawRate;
    };

    struct GroundImpact {
        std::size_t Vehicle;
        std::size_t Other;
        Vector3 Normal;
        Vector3 Point;
    };

    struct ActorHit {
        std::optional<std::size_t> Vehicle;
        int Soldier = 0;
    };

    OBBoxClass Vehicle_Box(std::size_t index, const Matrix3D &pose) const;
    CastResultStruct Sweep_Actors(const OBBoxClass &box, const Vector3 &move,
        std::optional<std::size_t> driver_vehicle = std::nullopt, ActorHit *actor = nullptr) const;
    CastResultStruct Sweep_Solid(const OBBoxClass &box, const Vector3 &move, unsigned mask,
        std::optional<std::size_t> driver_vehicle = std::nullopt, ActorHit *actor = nullptr) const;
    CastResultStruct Sweep_Moving_Vehicle(const OBBoxClass &box, const Vector3 &move, std::size_t index,
        const Vector3 &velocity, unsigned mask, const VehicleContactHandler &on_vehicle_contact, ActorHit &actor);
    bool Hit_Soldier(std::size_t vehicle, int soldier, const Vector3 &velocity,
        const VehicleContactHandler &on_vehicle_contact);
    std::optional<Matrix3D> Find_Vehicle_Ground(std::size_t index, Matrix3D pose, float drop) const;
    void Tick_Aircraft(std::size_t index, VehicleActor &actor, const VehicleContactHandler &on_vehicle_contact);
    GroundDriveStep Step_Ground_Drive(std::size_t index, VehicleActor &actor, const Vector3 &previous_velocity);
    Matrix3D Step_Ground_Suspension(std::size_t index, VehicleActor &actor, const Matrix3D &ground,
        float raised_height, const Vector3 &previous_velocity, float yaw_rate);
    bool Can_Transfer_Ground_Impact(std::size_t index) const;
    static void Check_Ground_Rest(VehicleActor &actor);
    void Resolve_Ground_Impacts(const std::vector<GroundImpact> &impacts);
    void Tick_Vehicle(std::size_t index, VehicleActor &actor, std::vector<GroundImpact> &impacts,
        const VehicleContactHandler &on_vehicle_contact);
    bool Exit_Blocked_By_Infantry(const AABoxClass &bounds) const;
    std::optional<Vector3> Find_Stand_Position(const Vector3 &position, float drop) const;
    void Slide_Soldier(int id, Soldier &soldier, Vector3 move, const VehicleContactHandler &on_vehicle_contact);
    void Tick(const VehicleContactHandler &on_vehicle_contact);

    std::reference_wrapper<const HeadlessCollision> Collision;
    std::map<int, Actor> Soldiers;
    std::vector<VehicleActor> Vehicles;
    Clock::duration TimeAccumulated = Clock::duration::zero();
};

#endif // HEADLESS_SIMULATION_H
