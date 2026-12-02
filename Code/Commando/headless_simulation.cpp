// SPDX-License-Identifier: GPL-3.0-or-later
#include "headless_simulation.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "aabox.h"
#include "colmath.h"
#include "coltype.h"
#include "headless_collision.h"
#include "playertype.h"
#include "quat.h"

namespace {

constexpr auto MaxCatchUp = HeadlessSimulation::TickInterval * 5;
constexpr float TickSeconds = std::chrono::duration<float>(HeadlessSimulation::TickInterval).count();
constexpr float Gravity = 9.8f;
constexpr float AirMoveScale = 0.1f; // HumanPhysClass::Ballistic_Move.
constexpr float SpawnDrop = 5.0f;
constexpr float GroundProbeDistance = 0.10f;
constexpr float WalkableNormalZ = 0.70710678f; // 45 degrees, the default in Phys3Class.
constexpr float ContactClearance = 0.002f;
constexpr float MinMove = 0.00001f;
const Vector3 Still(0, 0, 0);
constexpr int MaxSlideContacts = 4;
constexpr unsigned VehicleMask = COLLISION_TYPE_PHYSICAL | COLLISION_TYPE_VEHICLE;
constexpr float VehicleClearance = 0.03f;
constexpr float VehicleStepHeight = 0.23f;
constexpr float VehicleGroundDrop = 0.35f;
constexpr float InitialVehicleLift = 0.55f;
constexpr float GroundVehicleSpeed = 15.0f;
constexpr float TrackedVehicleSpeed = 10.0f;
constexpr float ReverseSpeed = 6.0f;
constexpr float VehicleAcceleration = 8.0f;
constexpr float VehicleBraking = 12.0f;
constexpr float WheeledTurnRate = 1.65f;
constexpr float TrackedTurnRate = 1.35f;
constexpr float FullSteeringSpeed = 4.0f;
constexpr float ReverseBrakeSpeed = 1.5f; // MotorVehicleClass.
constexpr float GearShiftDelay = 1.0f;
constexpr float RpmToRadians = WWMATH_PI / 30;
constexpr float FlightSpeed = 22.0f;
constexpr float FlightClimbSpeed = 7.0f;
constexpr float FlightAcceleration = 15.0f;
constexpr float FlightVerticalAcceleration = 13.0f;
constexpr float FlightTurnRate = 1.8f;
constexpr float VtolVerticalDamping = 1.5f;
constexpr float VtolLateralDamping = 1.0f;
constexpr float RigidBodyAngularDamping = 0.05f; // PhysicsConstants::AngularDamping.
constexpr float AircraftLandingProbe = 0.22f;
constexpr float MaxSuspensionAcceleration = 50.0f; // WheelClass::Compute_Suspension_Force.
constexpr float MaxGroundTilt = 0.65f;
constexpr float MaxGroundTiltRate = 3.0f;
constexpr float GroundImpactRestitution = 0.01f; // RigidBodyClass contact response.
constexpr float GroundRestSpeed = 0.05f;
constexpr float GroundRestYawRate = 0.05f;

OBBoxClass Oriented(const AABoxClass &box)
{
    return OBBoxClass(box.Center, box.Extent);
}

float Travel_Fraction(const Vector3 &move, float fraction, const Vector3 &normal, float clearance)
{
    const float toward = -Vector3::Dot_Product(move, normal);
    return toward > MinMove ? std::max(0.0f, fraction - clearance / toward) : 0.0f;
}

std::optional<HeadlessCollision::RayHit> Ground_Wheel_Contact(const HeadlessCollision &collision,
    const Matrix3D &wheel, float travel)
{
    const auto anchor = wheel.Get_Translation();
    const auto axis = wheel.Get_Z_Vector();
    // Include contacts at full compression, where a model pivot can lie on the surface.
    const auto hit = collision.Cast_Ray(anchor + ContactClearance * axis, anchor - travel * axis, VehicleMask);
    return hit && !hit->StartsInside && hit->Normal.Z >= WalkableNormalZ ? hit : std::nullopt;
}

float Ground_Yaw_Inertia(const OBBoxClass &hull, float mass)
{
    const auto &extent = hull.Extent;
    return mass * std::max(0.01f, (extent.X * extent.X + extent.Y * extent.Y) / 3);
}

Vector3 Ground_Contact_Center(const OBBoxClass &first, const OBBoxClass &second, const Vector3 &normal)
{
    // Use the midpoint across the overlapping faces so a centered hit does not add corner torque.
    const Vector3 tangent(-normal.Y, normal.X, 0);
    const auto range = [&](const OBBoxClass &box) {
        float radius = 0;
        const std::array axes{box.Basis.Get_X_Vector(), box.Basis.Get_Y_Vector(), box.Basis.Get_Z_Vector()};
        for (int axis = 0; axis < 3; ++axis) {
            radius += box.Extent[axis] * std::abs(Vector3::Dot_Product(tangent, axes[axis]));
        }
        const float center = Vector3::Dot_Product(tangent, box.Center);
        return Vector2(center - radius, center + radius);
    };
    const auto a = range(first);
    const auto b = range(second);
    const auto center = 0.5f * (first.Center + second.Center);
    const float mid = 0.5f * (std::max(a.X, b.X) + std::min(a.Y, b.Y));
    return center + (mid - Vector3::Dot_Product(center, tangent)) * tangent;
}

Vector3 Limit_Aircraft_Motion(const HeadlessLevel::Bounds &world, const OBBoxClass &hull, Vector3 motion)
{
    Vector3 extent;
    hull.Compute_Axis_Aligned_Extent(&extent);
    const Vector3 low = world.Center - world.Extent + extent - hull.Center;
    const Vector3 high = world.Center + world.Extent - extent - hull.Center;
    for (int axis = 0; axis < 3; ++axis) {
        // An authored hull partly outside the bounds can still move back in.
        motion[axis] = std::clamp(motion[axis], std::min(0.0f, low[axis]), std::max(0.0f, high[axis]));
    }
    return motion;
}

bool Allows_Aircraft_Rotation(const HeadlessLevel::Bounds &world, const OBBoxClass &before, const OBBoxClass &after)
{
    Vector3 old_extent, new_extent;
    before.Compute_Axis_Aligned_Extent(&old_extent);
    after.Compute_Axis_Aligned_Extent(&new_extent);
    for (int axis = 0; axis < 3; ++axis) {
        const float low = std::min(before.Center[axis] - old_extent[axis],
            world.Center[axis] - world.Extent[axis] - ContactClearance);
        const float high = std::max(before.Center[axis] + old_extent[axis],
            world.Center[axis] + world.Extent[axis] + ContactClearance);
        if (after.Center[axis] - new_extent[axis] < low || after.Center[axis] + new_extent[axis] > high) {
            return false;
        }
    }
    return true;
}

float Step_Aircraft_Tilt(const HeadlessLevel::AircraftAttitude::Axis &axis, float angle, float rate, float target)
{
    // Implicit integration keeps the spring and damping stable at the server's 50 Hz tick.
    const float gain_step = axis.Gain * TickSeconds;
    return (rate + gain_step * (target - angle)) / (1 + TickSeconds * (axis.Damping + gain_step));
}

Vector3 Aircraft_Acceleration(const HeadlessLevel::AircraftFlight &flight, const Vector3 &velocity,
    const Vector3 &powered_acceleration, const Vector3 &left, bool piloted)
{
    auto acceleration = powered_acceleration;
    if (piloted) {
        const float lateral = VtolLateralDamping * Vector3::Dot_Product(velocity, left);
        acceleration -= lateral * Vector3(left.X, left.Y, 0);
        acceleration.Z -= VtolVerticalDamping * velocity.Z;
    } else {
        acceleration.Z = -flight.GravityScale * Gravity;
    }
    return acceleration - (flight.AirDrag / flight.Mass * velocity.Length()) * velocity;
}

float Engine_Torque_Fraction(const std::vector<HeadlessCollision::TorqueKey> &curve, float angular_speed)
{
    if (curve.empty()) {
        return 0.5f; // LookupTableMgrClass::DefaultTable.
    }
    const auto next = std::upper_bound(curve.begin(), curve.end(), angular_speed,
        [](float speed, const auto &key) { return speed < key.AngularSpeed; });
    if (next == curve.begin()) {
        return next->Output;
    }
    if (next == curve.end()) {
        return curve.back().Output;
    }
    const auto previous = next - 1;
    const float fraction = (angular_speed - previous->AngularSpeed) /
        (next->AngularSpeed - previous->AngularSpeed);
    return previous->Output + fraction * (next->Output - previous->Output);
}

Vector2 Vehicle_Tilt(const Matrix3D &pose)
{
    const auto nose = pose.Get_X_Vector();
    return Vector2(std::atan2(pose.Get_Y_Vector().Z, pose.Get_Z_Vector().Z),
        std::atan2(-nose.Z, std::hypot(nose.X, nose.Y)));
}

Matrix3D Tilted_Vehicle_Pose(const Vector3 &position, float yaw, const Vector2 &tilt)
{
    Matrix3D pose(true);
    pose.Rotate_Z(yaw);
    pose.Rotate_Y(tilt.Y);
    pose.Rotate_X(tilt.X);
    pose.Set_Translation(position);
    return pose;
}

struct AircraftRotation {
    Matrix3D Midpoint;
    Matrix3D Pose;
    Vector3 AngularVelocity;
};

AircraftRotation Step_Aircraft_Rotation(const HeadlessLevel::Vehicle &definition, const OBBoxClass &hull,
    const HeadlessSimulation::Vehicle &state)
{
    const auto &flight = *definition.Flight;
    const auto &attitude = definition.Attitude;
    const auto &pose = state.Transform;
    Vector3 extent;
    hull.Compute_Axis_Aligned_Extent(&extent);
    // RigidBodyClass::Compute_Inertia models the offset WorldBox as a box centered on the origin.
    const Vector3 size(2 * extent.X + std::abs(hull.Center.X), 2 * extent.Y + std::abs(hull.Center.Y),
        2 * extent.Z + std::abs(hull.Center.Z));
    const float mass_factor = flight.Mass / 12;
    const Vector3 inertia(std::max(0.01f, mass_factor * (size.Y * size.Y + size.Z * size.Z)),
        std::max(0.01f, mass_factor * (size.X * size.X + size.Z * size.Z)),
        std::max(0.01f, mass_factor * (size.X * size.X + size.Y * size.Y)));
    const Vector3 target(-std::clamp(state.Input.Y + state.Steering, -1.0f, 1.0f) * attitude.Roll.Limit,
        state.Input.X * attitude.Pitch.Limit, state.Steering * flight.MaxYawRate);
    const auto torque = [&](const Matrix3D &basis, const Vector3 &rate) {
        const auto local_rate = basis.Inverse_Rotate_Vector(rate);
        const auto tilt = Vehicle_Tilt(basis);
        const Vector3 local(inertia.X * (attitude.Roll.Gain * (target.X - tilt.X) - attitude.Roll.Damping * local_rate.X),
            inertia.Y * (attitude.Pitch.Gain * (target.Y - tilt.Y) - attitude.Pitch.Damping * local_rate.Y),
            inertia.Z * flight.YawGain * (target.Z - local_rate.Z));
        return basis.Rotate_Vector(local) - (RigidBodyAngularDamping * rate.Length()) * rate;
    };
    const auto rate_from_momentum = [&](const Matrix3D &basis, const Vector3 &momentum) {
        const auto local = basis.Inverse_Rotate_Vector(momentum);
        return basis.Rotate_Vector(Vector3(local.X / inertia.X, local.Y / inertia.Y, local.Z / inertia.Z));
    };
    const auto derivative = [](const Quaternion &orientation, const Vector3 &rate) {
        return 0.5f * (Quaternion(rate.X, rate.Y, rate.Z, 0) * orientation);
    };

    // Integrate orientation and angular momentum together, as in the original rigid body.
    const auto rate = state.AngularVelocity;
    const auto local_rate = pose.Inverse_Rotate_Vector(rate);
    const auto momentum = pose.Rotate_Vector(Vector3(inertia.X * local_rate.X, inertia.Y * local_rate.Y,
        inertia.Z * local_rate.Z));
    const auto orientation = Build_Quaternion(pose);
    const auto midpoint_q = Normalize(orientation + (0.5f * TickSeconds) * derivative(orientation, rate));
    const auto midpoint = Build_Matrix3D(midpoint_q);
    const auto midpoint_rate = rate_from_momentum(midpoint, momentum + (0.5f * TickSeconds) * torque(pose, rate));
    auto next = Build_Matrix3D(Normalize(orientation + TickSeconds * derivative(midpoint_q, midpoint_rate)));
    next.Set_Translation(pose.Get_Translation());
    return {midpoint, next, rate_from_momentum(next, momentum + TickSeconds * torque(midpoint, midpoint_rate))};
}

} // namespace

AABoxClass HeadlessSimulation::Soldier_Bounds(const Vector3 &feet)
{
    // Use the soldier debug box until character-specific hulls are loaded.
    const Vector3 extent(0.3f, 0.3f, 1.0f);
    return AABoxClass(feet + Vector3(0, 0, extent.Z), extent);
}

HeadlessSimulation::HeadlessSimulation(const HeadlessCollision &collision) : Collision(collision)
{
    Vehicles.reserve(collision.Level().Vehicles().size());
    for (const auto &vehicle : collision.Level().Vehicles()) {
        Vehicles.push_back({{vehicle.Transform, std::vector<int>(vehicle.Seats)}, 0, false, vehicle.Health > 0});
    }
}

bool HeadlessSimulation::Spawn_Soldier(int player_id, int player_type, const HeadlessLevel::SoldierMovement &movement)
{
    if (player_id <= 0 || (player_type != PLAYERTYPE_GDI && player_type != PLAYERTYPE_NOD) ||
        Soldiers.find(player_id) != Soldiers.end()) {
        return false;
    }

    for (const auto &spawner : Collision.get().Level().Spawners()) {
        if (!spawner.Enabled || !spawner.SoldierStartup || spawner.Primary || spawner.PlayerType != player_type) {
            continue;
        }
        if (const auto position = Find_Stand_Position(spawner.Transform.Get_Translation(), SpawnDrop);
            position && !Sweep_Actors(Oriented(Soldier_Bounds(*position)), Still).StartBad) {
            const auto forward = spawner.Transform.Get_X_Vector();
            Soldiers.emplace(player_id, Actor{Soldier{player_type, spawner.Id, *position, Vector3(0, 0, 0),
                std::atan2(forward.Y, forward.X), true}, movement});
            return true;
        }
    }
    return false;
}

void HeadlessSimulation::Remove_Soldier(int player_id)
{
    Soldiers.erase(player_id);
}

const HeadlessSimulation::Soldier *HeadlessSimulation::Find_Soldier(int player_id) const
{
    const auto found = Soldiers.find(player_id);
    return found == Soldiers.end() ? nullptr : &found->second.State;
}

bool HeadlessSimulation::Set_Move_Input(int player_id, const Vector2 &direction, SoldierPace pace, bool jump)
{
    const auto found = Soldiers.find(player_id);
    if (found == Soldiers.end() || !std::isfinite(direction.X) || !std::isfinite(direction.Y) ||
        std::abs(direction.X) > 1.0f || std::abs(direction.Y) > 1.0f) {
        return false;
    }
    auto &actor = found->second;
    auto &input = actor.MoveInput;
    input = direction;
    if (input.Length2() > 1.0f) {
        input.Normalize();
    }
    if (pace == SoldierPace::Crouch) {
        input *= actor.Movement.CrouchScale;
    } else if (pace == SoldierPace::Walk) {
        input *= actor.Movement.WalkScale;
    }
    actor.JumpRequested |= jump && actor.State.Grounded && !actor.Seated;
    return true;
}

void HeadlessSimulation::Set_Soldier_Solid(int player_id, bool solid)
{
    if (const auto found = Soldiers.find(player_id); found != Soldiers.end()) {
        found->second.Solid = solid;
        if (!solid) {
            found->second.JumpRequested = false;
        }
    }
}

void HeadlessSimulation::Set_Vehicle_Seat(std::size_t index, std::size_t seat, int player_id, const Vector3 &position,
    bool grounded_exit)
{
    auto &vehicle = Vehicles[index];
    const bool seated = player_id != 0;
    auto &soldier = Soldiers.at(seated ? player_id : vehicle.State.Seats[seat]);
    soldier.State.Position = seated ?
        vehicle.State.Transform * Collision.get().Vehicle_Weapon_Mount(index).Seats[seat] : position;
    soldier.State.Velocity.Set(0, 0, 0);
    soldier.State.Grounded = !seated && grounded_exit;
    soldier.MoveInput.Set(0, 0);
    soldier.VerticalSpeed = 0;
    soldier.JumpRequested = false;
    soldier.Jumping = false;
    soldier.Seated = seated;
    vehicle.State.Seats[seat] = player_id;
    if (seat != 0) {
        return;
    }
    vehicle.State.Input.Set(0, 0, 0);
    vehicle.State.Steering = 0;
    if (!seated || !vehicle.State.GroundMotion) {
        vehicle.State.Velocity.Set(0, 0, 0);
        vehicle.State.AngularVelocity.Set(0, 0, 0);
        vehicle.TiltRates.Set(0, 0);
        vehicle.YawRate = 0;
    }
    vehicle.State.GroundMotion = false;
    vehicle.State.Falling = vehicle.Active && !seated && Collision.get().Level().Vehicles()[index].Aircraft;
    vehicle.Speed = 0;
    vehicle.Gear = 0;
    vehicle.ShiftRemaining = 0;
}

void HeadlessSimulation::Set_Vehicle_Input(std::size_t index, const Vector3 &input, float turn)
{
    auto &control = Vehicles[index].State;
    const auto &definition = Collision.get().Level().Vehicles()[index];
    control.Input = definition.Aircraft ? input : Vector3(input.X, definition.Tracked ? input.Y : 0, 0);
    control.Steering = turn;
}

OBBoxClass HeadlessSimulation::Vehicle_Box(std::size_t index, const Matrix3D &pose) const
{
    OBBoxClass world;
    OBBoxClass::Transform(pose, Collision.get().Vehicle_Hull(index), &world);
    return world;
}

OBBoxClass HeadlessSimulation::Vehicle_Bounds(std::size_t index) const
{
    return Vehicle_Box(index, Vehicles[index].State.Transform);
}

void HeadlessSimulation::Deactivate_Vehicle(std::size_t index)
{
    Vehicles[index].Active = false;
    Vehicles[index].State.Falling = false;
    Vehicles[index].State.GroundMotion = false;
}

CastResultStruct HeadlessSimulation::Sweep_Actors(const OBBoxClass &box, const Vector3 &move,
    std::optional<std::size_t> driver_vehicle, ActorHit *actor) const
{
    CastResultStruct contact;
    if (actor) {
        *actor = {};
    }
    const auto &definitions = Collision.get().Level().Vehicles();
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        if (index != driver_vehicle && definitions[index].UsesVehiclePhysics && Vehicles[index].Active) {
            if (CollisionMath::Collide(box, move, Vehicle_Bounds(index), Still, &contact) && actor) {
                *actor = {index, 0};
            }
            if (contact.StartBad) {
                return contact;
            }
        }
    }
    if (driver_vehicle) {
        for (const auto &[id, soldier] : Soldiers) {
            if (soldier.Solid && !soldier.Seated) {
                if (CollisionMath::Collide(box, move, Soldier_Bounds(soldier.State.Position), Still, &contact) && actor) {
                    *actor = {std::nullopt, id};
                }
                if (contact.StartBad) {
                    break;
                }
            }
        }
    }
    return contact;
}

CastResultStruct HeadlessSimulation::Sweep_Solid(const OBBoxClass &box, const Vector3 &move, unsigned mask,
    std::optional<std::size_t> driver_vehicle, ActorHit *actor) const
{
    auto contact = Sweep_Actors(box, move, driver_vehicle, actor);
    if (mask == 0 || contact.StartBad) {
        return contact;
    }
    if (const auto surface = Collision.get().Sweep_Box(box, move, mask);
        surface && (surface->StartsInside || surface->Fraction <= contact.Fraction)) {
        contact.StartBad = surface->StartsInside;
        contact.Fraction = surface->Fraction;
        contact.Normal = surface->Normal;
        if (actor) {
            *actor = {};
        }
    }
    return contact;
}

bool HeadlessSimulation::Hit_Soldier(std::size_t vehicle, int soldier, const Vector3 &velocity,
    const VehicleContactHandler &on_vehicle_contact)
{
    auto &target = Soldiers.at(soldier);
    const auto toward = target.State.Position - Vehicles[vehicle].State.Transform.Get_Translation();
    const float minimum = Collision.get().Level().Vehicles()[vehicle].SquishVelocity;
    if (!on_vehicle_contact || !target.Solid || velocity.Length() <= minimum ||
        Vector3::Dot_Product(velocity, toward) <= 0) {
        return false;
    }
    on_vehicle_contact(vehicle, soldier);
    return !target.Solid;
}

CastResultStruct HeadlessSimulation::Sweep_Moving_Vehicle(const OBBoxClass &box, const Vector3 &move, std::size_t index,
    const Vector3 &velocity, unsigned mask, const VehicleContactHandler &on_vehicle_contact, ActorHit &actor)
{
    auto contact = Sweep_Solid(box, move, mask, index, &actor);
    // A fatal hit removes the soldier from collision. Check the rest of the sweep for further blockers.
    while (actor.Soldier != 0 && !contact.StartBad && Hit_Soldier(index, actor.Soldier, velocity, on_vehicle_contact)) {
        contact = Sweep_Solid(box, move, mask, index, &actor);
    }
    return contact;
}

bool HeadlessSimulation::Exit_Blocked_By_Infantry(const AABoxClass &bounds) const
{
    const auto hull = Oriented(bounds);
    return std::any_of(Soldiers.begin(), Soldiers.end(), [&](const auto &entry) {
        const auto &soldier = entry.second;
        if (!soldier.Solid || soldier.Seated) {
            return false;
        }
        CastResultStruct overlap;
        CollisionMath::Collide(hull, Still, Soldier_Bounds(soldier.State.Position), Still, &overlap);
        return overlap.StartBad;
    });
}

std::optional<Vector3> HeadlessSimulation::Find_Vehicle_Exit(std::size_t index, bool check_infantry) const
{
    const auto &collision = Collision.get();
    const auto &definition = collision.Level().Vehicles()[index];
    const auto &vehicle = Vehicles[index].State;
    const auto &pose = vehicle.Transform;
    if (definition.Aircraft && (vehicle.Falling || vehicle.Velocity.Length2() > 1.0f ||
        !Find_Vehicle_Ground(index, pose, AircraftLandingProbe))) {
        return std::nullopt;
    }
    const Vector3 eye(0, 0, 0.8f);
    // Orca exit markers sit below their model origin, even when on level ground.
    const Vector3 lift(0, 0, definition.Aircraft ? 1.25f : 0.5f);
    for (const auto &offset : definition.Exits) {
        const auto feet = Find_Stand_Position(pose * offset + lift, 2.0f);
        if (feet) {
            const auto bounds = Soldier_Bounds(*feet);
            if (!Sweep_Actors(Oriented(bounds), Still).StartBad && (!check_infantry || !Exit_Blocked_By_Infantry(bounds)) &&
                !collision.Cast_Ray(pose.Get_Translation() + eye, *feet + eye, COLLISION_TYPE_PHYSICAL)) {
                return feet;
            }
        }
    }
    return std::nullopt;
}

Vector3 HeadlessSimulation::Find_Wreck_Exit(std::size_t index, std::size_t seat) const
{
    const auto origin = Vehicles[index].State.Transform.Get_Translation();
    const Vector3 offsets[] = {{-1, -1, 0}, {-1, 1, 0}, {1, -1, 0}, {1, 1, 0}};
    for (float width : {0.33f, 0.99f, 1.65f}) {
        for (std::size_t attempt = 0; attempt < std::size(offsets); ++attempt) {
            const auto feet = origin + width * offsets[(seat + attempt) % std::size(offsets)];
            const auto bounds = Soldier_Bounds(feet);
            if (!Sweep_Solid(Oriented(bounds), Still, COLLISION_TYPE_PHYSICAL).StartBad &&
                !Exit_Blocked_By_Infantry(bounds)) {
                return feet;
            }
        }
    }
    const auto raised = origin + Vector3(0, 0, 0.5f);
    return Sweep_Solid(Oriented(Soldier_Bounds(raised)), Still, COLLISION_TYPE_PHYSICAL).StartBad ? origin : raised;
}

std::optional<Matrix3D> HeadlessSimulation::Find_Vehicle_Ground(std::size_t index, Matrix3D pose, float drop) const
{
    const auto ground = Collision.get().Sweep_Box(Vehicle_Box(index, pose), Vector3(0, 0, -drop), VehicleMask);
    if (!ground || ground->StartsInside || ground->Normal.Z < WalkableNormalZ) {
        return std::nullopt;
    }
    pose.Set_Translation(pose.Get_Translation() - Vector3(0, 0, drop * ground->Fraction - VehicleClearance));
    return pose;
}

void HeadlessSimulation::Tick_Aircraft(std::size_t index, VehicleActor &actor,
    const VehicleContactHandler &on_vehicle_contact)
{
    auto &aircraft = actor.State;
    const bool piloted = aircraft.Driver() != 0;
    if (!piloted && !aircraft.Falling) {
        return;
    }
    const auto &level = Collision.get().Level();
    const auto &definition = level.Vehicles()[index];
    const auto &flight = definition.Flight;
    const auto &attitude = definition.Attitude;
    const bool powered_rotation = flight && piloted;
    const auto &world = level.World_Bounds();
    const auto origin = aircraft.Transform.Get_Translation();
    auto pose = aircraft.Transform;
    const auto can_rotate = [&](const Matrix3D &candidate) {
        const auto hull = Vehicle_Box(index, candidate);
        return Allows_Aircraft_Rotation(world, Vehicle_Box(index, pose), hull) &&
            !Sweep_Solid(hull, Still, VehicleMask, index).StartBad;
    };
    auto midpoint_pose = pose;
    Vector3 angular_velocity(0, 0, 0);
    if (powered_rotation) {
        const auto rotation = Step_Aircraft_Rotation(definition, Collision.get().Vehicle_Hull(index), aircraft);
        if (can_rotate(rotation.Pose)) {
            midpoint_pose = rotation.Midpoint;
            pose = rotation.Pose;
            angular_velocity = rotation.AngularVelocity;
        }
    } else if (aircraft.Steering != 0) {
        auto turned = pose;
        turned.In_Place_Pre_Rotate_Z(aircraft.Steering * FlightTurnRate * TickSeconds);
        if (can_rotate(turned)) {
            pose = turned;
            angular_velocity.Z = aircraft.Steering * FlightTurnRate;
        }
    }

    const float yaw = pose.Get_Z_Rotation();
    const Vector3 forward(std::cos(yaw), std::sin(yaw), 0);
    const Vector3 left(-forward.Y, forward.X, 0);
    auto velocity = aircraft.Velocity;
    Vector3 motion;
    if (flight) {
        const auto acceleration = [&](const Matrix3D &basis, const Vector3 &speed) {
            const auto side = basis.Get_Y_Vector();
            Vector3 thrust(0, 0, 0);
            if (piloted) {
                const auto thrust_fraction = [](const Vector3 &axis, float limit) {
                    const float angle = std::atan2(std::abs(axis.Z), std::hypot(axis.X, axis.Y));
                    return limit > 0 ? std::min(1.0f, angle / limit) : 1.0f;
                };
                const auto nose = basis.Get_X_Vector();
                const float horizontal = flight->HorizontalForce / flight->Mass;
                thrust = (aircraft.Input.X * thrust_fraction(nose, attitude.Pitch.Limit) * horizontal) *
                        Vector3(nose.X, nose.Y, 0) +
                    (aircraft.Input.Y * thrust_fraction(side, attitude.Roll.Limit) * horizontal) *
                        Vector3(side.X, side.Y, 0);
                // Powered lift offsets gravity before applying the pilot's vertical input.
                thrust.Z = aircraft.Input.Z * (flight->VerticalForce / flight->Mass);
            }
            return Aircraft_Acceleration(*flight, speed, thrust, side, piloted);
        };
        const auto midpoint = velocity + (0.5f * TickSeconds) * acceleration(aircraft.Transform, velocity);
        motion = midpoint * TickSeconds;
        velocity += TickSeconds * acceleration(midpoint_pose, midpoint);
    } else if (piloted) {
        const auto horizontal_target = FlightSpeed * (aircraft.Input.X * forward + aircraft.Input.Y * left);
        const auto change = horizontal_target - Vector3(velocity.X, velocity.Y, 0);
        const float distance = change.Length();
        if (distance > 0) {
            velocity += change * std::min(1.0f, FlightAcceleration * TickSeconds / distance);
        }
        const float vertical_step = FlightVerticalAcceleration * TickSeconds;
        velocity.Z += std::clamp(FlightClimbSpeed * aircraft.Input.Z - velocity.Z, -vertical_step, vertical_step);
        motion = velocity * TickSeconds;
    } else {
        velocity.Set(0, 0, std::max(-FlightClimbSpeed, velocity.Z - Gravity * TickSeconds));
        motion = velocity * TickSeconds;
    }

    bool landed = false;
    for (int attempt = 0; attempt < MaxSlideContacts && motion.Length2() > MinMove * MinMove; ++attempt) {
        const auto hull = Vehicle_Box(index, pose);
        const auto limited = Limit_Aircraft_Motion(world, hull, motion);
        for (int axis = 0; axis < 3; ++axis) {
            if (limited[axis] != motion[axis]) {
                velocity[axis] = 0;
            }
        }
        motion = limited;
        ActorHit contacted;
        const auto hit = Sweep_Moving_Vehicle(hull, motion, index, velocity, VehicleMask, on_vehicle_contact, contacted);
        if (hit.StartBad) {
            velocity.Set(0, 0, 0);
            break;
        }
        if (hit.Fraction >= 1.0f) {
            pose.Set_Translation(pose.Get_Translation() + motion);
            break;
        }
        const float travel = Travel_Fraction(motion, hit.Fraction, hit.Normal, VehicleClearance);
        const float toward = -Vector3::Dot_Product(motion, hit.Normal);
        if (toward <= MinMove) {
            break;
        }
        pose.Set_Translation(pose.Get_Translation() + travel * motion);
        velocity -= std::min(0.0f, Vector3::Dot_Product(velocity, hit.Normal)) * hit.Normal;
        if (!piloted) {
            // Park against the first support instead of building lateral speed down a slope.
            landed = true;
            break;
        }
        motion = (1.0f - travel) * (motion + toward * hit.Normal);
    }

    if (!powered_rotation) {
        const auto tilt = Vehicle_Tilt(pose);
        const float target_pitch = aircraft.Input.X * attitude.Pitch.Limit;
        const float target_roll = -std::clamp(aircraft.Input.Y + aircraft.Steering, -1.0f, 1.0f) * attitude.Roll.Limit;
        actor.TiltRates.Set(Step_Aircraft_Tilt(attitude.Roll, tilt.X, actor.TiltRates.X, target_roll),
            Step_Aircraft_Tilt(attitude.Pitch, tilt.Y, actor.TiltRates.Y, target_pitch));
        if (actor.TiltRates.X != 0 || actor.TiltRates.Y != 0) {
            const auto tilted = Tilted_Vehicle_Pose(pose.Get_Translation(), yaw, tilt + TickSeconds * actor.TiltRates);
            if (can_rotate(tilted)) {
                pose = tilted;
                angular_velocity += actor.TiltRates.X * pose.Get_X_Vector() + actor.TiltRates.Y * left;
            } else {
                actor.TiltRates.Set(0, 0);
            }
        }
    }

    aircraft.Transform = pose;
    aircraft.Velocity = flight ? velocity : (pose.Get_Translation() - origin) / TickSeconds;
    aircraft.AngularVelocity = angular_velocity;
    aircraft.Falling = !piloted && !landed && aircraft.Velocity.Z < -MinMove;
    if (!piloted && !aircraft.Falling) {
        aircraft.Velocity.Set(0, 0, 0);
        aircraft.AngularVelocity.Set(0, 0, 0);
        actor.TiltRates.Set(0, 0);
    }
}

Matrix3D HeadlessSimulation::Step_Ground_Suspension(std::size_t index, VehicleActor &actor, const Matrix3D &ground,
    float raised_height, const Vector3 &previous_velocity, float yaw_rate)
{
    const auto &collision = Collision.get();
    const auto &settings = *collision.Level().Vehicles()[index].Suspension;
    const auto &springs = collision.Vehicle_Springs(index);
    const auto floor = ground.Get_Translation();
    auto position = floor;
    position.Z = std::max(floor.Z, actor.State.Transform.Get_Translation().Z);
    auto pose = ground;
    pose.Set_Translation(position);

    const float yaw = pose.Get_Z_Rotation();
    const auto forward = pose.Get_X_Vector();
    const Vector3 left(-std::sin(yaw), std::cos(yaw), 0);
    const auto angular_velocity = actor.TiltRates.X * forward + actor.TiltRates.Y * left + Vector3(0, 0, yaw_rate);
    auto velocity = (position - actor.State.Transform.Get_Translation()) / TickSeconds;
    velocity.Z = previous_velocity.Z;

    float vertical_acceleration = -Gravity * settings.GravityScale;
    Vector3 torque(0, 0, 0); // Torque divided by mass.
    const float limit = MaxSuspensionAcceleration / static_cast<float>(springs.size());
    for (const auto &spring : springs) {
        const auto world_spring = pose * spring.Transform;
        const auto anchor = world_spring.Get_Translation();
        const auto axis = world_spring.Get_Z_Vector();
        const auto contact = Ground_Wheel_Contact(collision, world_spring, settings.Travel);
        if (!contact) {
            continue;
        }
        const float extension = std::max(0.0f, Vector3::Dot_Product(anchor - contact->Point, axis));
        const auto point_velocity = velocity + Vector3::Cross_Product(angular_velocity, contact->Point - position);
        const double force = static_cast<double>(settings.Spring) * (settings.Travel - extension) -
            static_cast<double>(settings.Damping) * Vector3::Dot_Product(point_velocity, axis);
        const auto acceleration = static_cast<float>(std::clamp(force / settings.Mass,
            -static_cast<double>(limit), static_cast<double>(limit))) * contact->Normal;
        auto lever = spring.Transform.Get_Translation();
        lever.Z = -settings.MomentArm;
        Matrix3D::Rotate_Vector(pose, lever, &lever);
        torque += Vector3::Cross_Product(lever, acceleration);
        vertical_acceleration += acceleration.Z;
    }

    // The existing hull sweep provides hard limits below and above the chassis.
    position.Z = std::clamp(position.Z + TickSeconds * (velocity.Z + TickSeconds * vertical_acceleration),
        floor.Z, std::max(floor.Z, raised_height));
    pose.Set_Translation(position);
    // RigidBodyClass uses the box dimensions to approximate rotational inertia.
    const auto extent = collision.Vehicle_Hull(index).Extent;
    const float roll_inertia = std::max(0.01f, (extent.Y * extent.Y + extent.Z * extent.Z) / 3);
    const float pitch_inertia = std::max(0.01f, (extent.X * extent.X + extent.Z * extent.Z) / 3);
    actor.TiltRates += TickSeconds * Vector2(Vector3::Dot_Product(torque, forward) / roll_inertia,
        Vector3::Dot_Product(torque, left) / pitch_inertia);
    const auto tilt = Vehicle_Tilt(pose);
    Vector2 next_tilt;
    for (int axis = 0; axis < 2; ++axis) {
        const float step = TickSeconds * std::clamp(actor.TiltRates[axis], -MaxGroundTiltRate, MaxGroundTiltRate);
        next_tilt[axis] = std::clamp(tilt[axis] + step, std::min(-MaxGroundTilt, tilt[axis]),
            std::max(MaxGroundTilt, tilt[axis]));
    }
    if (next_tilt != tilt) {
        const auto tilted = Tilted_Vehicle_Pose(position, yaw, next_tilt);
        if (!Sweep_Solid(Vehicle_Box(index, tilted), Still, VehicleMask, index).StartBad) {
            actor.TiltRates = (next_tilt - tilt) / TickSeconds;
            return tilted;
        }
    }
    actor.TiltRates.Set(0, 0);
    return pose;
}

HeadlessSimulation::GroundDriveStep HeadlessSimulation::Step_Ground_Drive(std::size_t index, VehicleActor &actor,
    const Vector3 &previous_velocity)
{
    const auto &collision = Collision.get();
    const auto &vehicle = collision.Level().Vehicles()[index];
    const auto &drive = vehicle.Drive;
    const auto &springs = collision.Vehicle_Springs(index);
    const float throttle = actor.State.Input.X;
    const float strafe = vehicle.Tracked ? actor.State.Input.Y : 0;
    const float steering = std::abs(strafe) >= std::abs(actor.State.Steering) ? strafe : actor.State.Steering;
    if (springs.empty() || drive.EngineTorque == 0) {
        const float target = throttle * (throttle < 0 ? ReverseSpeed :
            vehicle.Tracked ? TrackedVehicleSpeed : GroundVehicleSpeed);
        const bool braking = std::abs(target) < std::abs(actor.Speed) || actor.Speed * target < 0;
        const float step = (braking ? VehicleBraking : VehicleAcceleration) * TickSeconds;
        actor.Speed += std::clamp(target - actor.Speed, -step, step);
        const float scale = std::clamp(actor.Speed / FullSteeringSpeed, -1.0f, 1.0f);
        return {std::nullopt, steering * (vehicle.Tracked ? TrackedTurnRate : scale * WheeledTurnRate)};
    }

    const Vector3 planar_speed(previous_velocity.X, previous_velocity.Y, 0);
    const float speed = Vector3::Dot_Product(planar_speed, actor.State.Transform.Get_X_Vector());
    const float mass = vehicle.Suspension->Mass;
    // Distribute the static weight across the model's real wheels. Hull sweeps still resolve impacts.
    const float static_load = mass * Gravity * vehicle.Suspension->GravityScale *
        drive.TractionMultiplier / springs.size();
    const bool braking = !vehicle.Tracked && (actor.State.Driver() == 0 ||
        (speed * throttle < 0 && std::abs(speed) > ReverseBrakeSpeed));
    const float penalty_gain = vehicle.Tracked ? 1.0f / 5 : springs.size() < 4 ? 1.0f / 3 : 1.0f / 7.5f;
    const float turn_scale = 1 - std::abs(steering) * (1 - drive.TrackTurnTorqueScale);
    const float track_torque = drive.EngineTorque * turn_scale;
    const float wheel_angle = std::clamp(steering * drive.SteeringLimit, -1.55f, 1.55f);

    struct WheelContact {
        const HeadlessCollision::VehicleSpring *Spring;
        HeadlessCollision::TireSurface Surface;
        Vector3 Lever;
        Vector3 Forward;
        Vector3 Left;
        Vector2 Speed;
        float Load;
    };
    std::vector<WheelContact> contacts;
    contacts.reserve(springs.size());
    unsigned driven_wheels = 0;
    std::optional<float> axle_speed;
    const auto origin = actor.State.Transform.Get_Translation();
    for (const auto &spring : springs) {
        driven_wheels += spring.Driven;
        auto wheel = actor.State.Transform * spring.Transform;
        const auto hit = Ground_Wheel_Contact(collision, wheel, vehicle.Suspension->Travel);
        if (!hit) {
            continue;
        }
        if (!vehicle.Tracked && spring.Steering) {
            wheel.Rotate_Z(spring.Steering * wheel_angle);
        }
        const auto lever = hit->Point - origin;
        const auto point_velocity = previous_velocity + Vector3::Cross_Product(actor.State.AngularVelocity, lever);
        const auto tangent = point_velocity - Vector3::Dot_Product(point_velocity, hit->Normal) * hit->Normal;
        const auto forward = wheel.Get_X_Vector();
        const auto left = wheel.Get_Y_Vector();
        const Vector2 local_speed(Vector3::Dot_Product(tangent, forward), Vector3::Dot_Product(tangent, left));
        if (spring.Driven) {
            const float wheel_speed = local_speed.X / spring.Radius;
            axle_speed = axle_speed ? std::max(*axle_speed, wheel_speed) : wheel_speed;
        }
        contacts.push_back({&spring, collision.Tire_Surface(hit->Surface), lever, forward, left, local_speed,
            static_load * std::max(0.0f, wheel.Get_Z_Vector().Z)});
    }
    float wheel_torque = 0;
    if (!vehicle.Tracked && axle_speed) {
        const float engine_speed = drive.GearRatios[actor.Gear] * drive.FinalDrive * *axle_speed;
        if (actor.ShiftRemaining > 0) {
            actor.ShiftRemaining -= TickSeconds;
        } else if (engine_speed > drive.ShiftUpRpm * RpmToRadians && actor.Gear + 1 < std::size_t(drive.GearCount)) {
            ++actor.Gear;
            actor.ShiftRemaining = GearShiftDelay;
        } else if (engine_speed < drive.ShiftDownRpm * RpmToRadians && actor.Gear > 0) {
            --actor.Gear;
            actor.ShiftRemaining = GearShiftDelay;
        }
        const float ratio = drive.GearRatios[actor.Gear] * drive.FinalDrive;
        if (!braking) {
            wheel_torque = throttle * drive.EngineTorque * ratio *
                Engine_Torque_Fraction(collision.Vehicle_Torque_Curve(index), std::abs(ratio * *axle_speed)) / driven_wheels;
        }
    }

    Vector3 force = -(drive.Drag * planar_speed.Length()) * planar_speed;
    float yaw_torque = 0;
    for (const auto &contact : contacts) {
        const auto &spring = *contact.Spring;
        const auto &local_speed = contact.Speed;
        const float friction = vehicle.Tracked ? 0.9f : contact.Surface.Friction;
        const float grip_limit = contact.Load * friction;
        Vector2 grip = (-contact.Load * penalty_gain) * local_speed;
        if (vehicle.Tracked) {
            if (spring.Track) {
                grip.X += (throttle - spring.Track * steering) * track_torque / spring.Radius;
            }
        } else {
            const float brake_limit = braking ? grip_limit : std::min(grip_limit, 0.001f * contact.Load);
            grip.X = std::clamp(grip.X, -brake_limit, brake_limit);
            grip.Y = std::clamp(grip.Y, -grip_limit, grip_limit);
            grip.X -= std::copysign(contact.Surface.Drag * local_speed.X * local_speed.X, local_speed.X);
            if (spring.Driven) {
                grip.X += wheel_torque / spring.Radius;
            }
        }
        if (grip.Length2() > grip_limit * grip_limit) {
            grip *= grip_limit / grip.Length();
        }
        const auto wheel_force = grip.X * contact.Forward + grip.Y * contact.Left;
        force += wheel_force;
        yaw_torque += Vector3::Cross_Product(contact.Lever, wheel_force).Z;
    }
    const float inertia = Ground_Yaw_Inertia(collision.Vehicle_Hull(index), mass);
    const auto velocity = planar_speed + (TickSeconds / mass) * Vector3(force.X, force.Y, 0);
    const float yaw = actor.YawRate + TickSeconds * yaw_torque / inertia;
    return {velocity, std::clamp(yaw, -MaxGroundTiltRate, MaxGroundTiltRate)};
}

bool HeadlessSimulation::Can_Transfer_Ground_Impact(std::size_t index) const
{
    const auto &collision = Collision.get();
    const auto &vehicle = collision.Level().Vehicles()[index];
    return vehicle.Suspension && vehicle.Drive.EngineTorque > 0 && !collision.Vehicle_Springs(index).empty();
}

void HeadlessSimulation::Check_Ground_Rest(VehicleActor &actor)
{
    auto &state = actor.State;
    state.GroundMotion = std::hypot(state.Velocity.X, state.Velocity.Y) > GroundRestSpeed ||
        std::abs(actor.YawRate) > GroundRestYawRate;
    if (!state.GroundMotion) {
        state.Velocity.Set(0, 0, 0);
        state.AngularVelocity.Set(0, 0, 0);
        actor.YawRate = 0;
        actor.TiltRates.Set(0, 0);
    }
}

void HeadlessSimulation::Resolve_Ground_Impacts(const std::vector<GroundImpact> &impacts)
{
    const auto &collision = Collision.get();
    const auto &definitions = collision.Level().Vehicles();
    for (const auto &hit : impacts) {
        auto &first = Vehicles[hit.Vehicle];
        auto &second = Vehicles[hit.Other];
        const float mass_a = definitions[hit.Vehicle].Suspension->Mass;
        const float mass_b = definitions[hit.Other].Suspension->Mass;
        const float inverse_yaw_a = 1 / Ground_Yaw_Inertia(collision.Vehicle_Hull(hit.Vehicle), mass_a);
        const float inverse_yaw_b = 1 / Ground_Yaw_Inertia(collision.Vehicle_Hull(hit.Other), mass_b);
        const float lever_a = Vector3::Cross_Product(hit.Point - first.State.Transform.Get_Translation(), hit.Normal).Z;
        const float lever_b = Vector3::Cross_Product(hit.Point - second.State.Transform.Get_Translation(), hit.Normal).Z;
        const float relative = Vector3::Dot_Product(first.State.Velocity - second.State.Velocity, hit.Normal) +
            lever_a * first.YawRate - lever_b * second.YawRate;
        if (relative >= -MinMove) {
            continue;
        }
        const float impulse = -(1 + GroundImpactRestitution) * relative /
            (1 / mass_a + 1 / mass_b + lever_a * lever_a * inverse_yaw_a + lever_b * lever_b * inverse_yaw_b);
        const auto apply = [&](VehicleActor &actor, float delta_speed, float delta_yaw) {
            actor.State.Velocity += delta_speed * hit.Normal;
            const float previous_yaw = actor.YawRate;
            actor.YawRate = std::clamp(previous_yaw + delta_yaw, -MaxGroundTiltRate, MaxGroundTiltRate);
            actor.State.AngularVelocity.Z += actor.YawRate - previous_yaw;
            if (actor.State.Driver() == 0) {
                Check_Ground_Rest(actor);
                if (actor.State.GroundMotion) {
                    ++actor.State.GroundMotionRevision;
                }
            }
        };
        apply(first, impulse / mass_a, impulse * lever_a * inverse_yaw_a);
        apply(second, -impulse / mass_b, -impulse * lever_b * inverse_yaw_b);
    }
}

void HeadlessSimulation::Tick_Vehicle(std::size_t index, VehicleActor &actor, std::vector<GroundImpact> &impacts,
    const VehicleContactHandler &on_vehicle_contact)
{
    auto &vehicle = actor.State;
    const auto &collision = Collision.get();
    const auto &definition = collision.Level().Vehicles()[index];
    if (definition.Aircraft) {
        Tick_Aircraft(index, actor, on_vehicle_contact);
        return;
    }
    const auto previous_velocity = vehicle.Velocity;
    const bool suspended = !collision.Vehicle_Springs(index).empty();
    vehicle.Velocity.Set(0, 0, 0);
    const bool pushed = std::exchange(vehicle.GroundMotion, false);
    if ((vehicle.Driver() == 0 && !pushed) || (!suspended && vehicle.Input.X == 0 && vehicle.Input.Y == 0 &&
        vehicle.Steering == 0 && actor.Speed == 0)) {
        vehicle.AngularVelocity.Set(0, 0, 0);
        return;
    }
    if (pushed) {
        ++vehicle.GroundMotionRevision;
    }

    const float drop = suspended ? VehicleGroundDrop + definition.Suspension->Travel : VehicleGroundDrop;
    if (!actor.Settled) {
        auto ground = Find_Vehicle_Ground(index, vehicle.Transform, drop);
        if (!ground) {
            // Saved poses can put the chassis partly through the ground at startup.
            auto raised = vehicle.Transform;
            raised.Set_Translation(vehicle.Transform.Get_Translation() + Vector3(0, 0, InitialVehicleLift));
            ground = Find_Vehicle_Ground(index, raised, InitialVehicleLift + drop);
        } else if (suspended && vehicle.Transform.Get_Translation().Z >= ground->Get_Translation().Z) {
            // Start the spring response at the authored ride height when the hull already clears the terrain.
            ground = vehicle.Transform;
        }
        if (!ground || Sweep_Actors(Vehicle_Box(index, *ground), Still, index).StartBad) {
            return;
        }
        vehicle.Transform = *ground;
        actor.Settled = true;
    }

    const auto origin = vehicle.Transform.Get_Translation();
    auto drive = Step_Ground_Drive(index, actor, previous_velocity);
    float turn = drive.YawRate * TickSeconds;
    vehicle.AngularVelocity.Set(0, 0, 0);

    const Vector3 lift(0, 0, VehicleStepHeight);
    const auto ceiling = collision.Sweep_Box(Vehicle_Box(index, vehicle.Transform), lift, VehicleMask);
    const float lift_height = ceiling ? std::max(0.0f, lift.Z * ceiling->Fraction - VehicleClearance) : lift.Z;
    auto pose = vehicle.Transform;
    const auto raised_origin = origin + Vector3(0, 0, lift_height);
    if (turn != 0) {
        pose.In_Place_Pre_Rotate_Z(turn);
        auto raised = pose;
        raised.Set_Translation(raised_origin);
        if (Sweep_Actors(Vehicle_Box(index, pose), Still, index).StartBad ||
            collision.Sweep_Box(Vehicle_Box(index, raised), Still, VehicleMask)) {
            pose = vehicle.Transform;
            turn = 0;
        }
    }
    const auto chassis = Vehicle_Box(index, pose);
    pose.Set_Translation(raised_origin);

    const auto forward = pose.Get_X_Vector();
    Vector3 travel = TickSeconds * drive.Velocity.value_or(actor.Speed * Vector3(forward.X, forward.Y, 0));
    std::optional<GroundImpact> impact;
    if (travel.Length2() > MinMove * MinMove) {
        if (const auto obstacle = collision.Sweep_Box(Vehicle_Box(index, pose), travel, VehicleMask)) {
            travel *= Travel_Fraction(travel, obstacle->Fraction, obstacle->Normal, VehicleClearance);
            actor.Speed = 0;
            if (drive.Velocity) {
                const Vector3 normal(obstacle->Normal.X, obstacle->Normal.Y, 0);
                const float length_squared = normal.Length2();
                if (length_squared > MinMove) {
                    *drive.Velocity -= std::min(0.0f, Vector3::Dot_Product(*drive.Velocity, normal)) /
                        length_squared * normal;
                } else {
                    drive.Velocity->Set(0, 0, 0);
                }
            }
        }
        // The terrain step must never lift the chassis over a soldier or another vehicle.
        ActorHit contacted;
        const auto contact = Sweep_Moving_Vehicle(chassis, travel, index, drive.Velocity.value_or(travel / TickSeconds),
            0, on_vehicle_contact, contacted);
        if (contact.StartBad || contact.Fraction < 1.0f) {
            Vector3 normal(contact.Normal.X, contact.Normal.Y, 0);
            if (!contact.StartBad && drive.Velocity && contacted.Vehicle && Can_Transfer_Ground_Impact(*contacted.Vehicle) &&
                normal.Length2() > MinMove) {
                normal.Normalize();
                auto at_contact = chassis;
                at_contact.Center += contact.Fraction * travel;
                impact = GroundImpact{index, *contacted.Vehicle, normal,
                    Ground_Contact_Center(at_contact, Vehicle_Bounds(*contacted.Vehicle), normal)};
            }
            travel *= Travel_Fraction(travel, contact.Fraction, contact.Normal, VehicleClearance);
            actor.Speed = 0;
            if (drive.Velocity && !impact) {
                drive.Velocity->Set(0, 0, 0);
            }
        }
    }
    pose.Set_Translation(pose.Get_Translation() + travel);
    const auto ground = Find_Vehicle_Ground(index, pose, lift_height + drop);
    if (!ground) {
        actor.Speed = 0;
        actor.YawRate = 0;
        actor.TiltRates.Set(0, 0);
        return;
    }
    const float yaw_rate = turn / TickSeconds;
    const auto next_pose = suspended ?
        Step_Ground_Suspension(index, actor, *ground, raised_origin.Z, previous_velocity, yaw_rate) : *ground;
    const auto motion = next_pose.Get_Translation() - origin;
    ActorHit contacted;
    const auto contact = Sweep_Moving_Vehicle(chassis, motion, index, motion / TickSeconds, 0, on_vehicle_contact, contacted);
    if (contact.StartBad || contact.Fraction < 1.0f) {
        actor.Speed = 0;
        actor.YawRate = 0;
        actor.TiltRates.Set(0, 0);
        return;
    }
    vehicle.Transform = next_pose;
    vehicle.Velocity = motion / TickSeconds;
    if (drive.Velocity) {
        vehicle.Velocity.X = drive.Velocity->X;
        vehicle.Velocity.Y = drive.Velocity->Y;
    }
    actor.YawRate = yaw_rate;
    const float yaw = next_pose.Get_Z_Rotation();
    vehicle.AngularVelocity = actor.TiltRates.X * next_pose.Get_X_Vector() +
        actor.TiltRates.Y * Vector3(-std::sin(yaw), std::cos(yaw), 0) + Vector3(0, 0, yaw_rate);
    if (pushed) {
        Check_Ground_Rest(actor);
    }
    if (impact && std::none_of(impacts.begin(), impacts.end(), [&](const GroundImpact &other) {
        return (other.Vehicle == impact->Vehicle && other.Other == impact->Other) ||
            (other.Vehicle == impact->Other && other.Other == impact->Vehicle);
    })) {
        impacts.push_back(*impact);
    }
}

void HeadlessSimulation::Advance(Clock::duration elapsed, const VehicleContactHandler &on_vehicle_contact)
{
    if (elapsed <= Clock::duration::zero()) {
        return;
    }
    // Bound catch-up after a stalled server frame and preserve sub-tick time.
    TimeAccumulated += std::min(elapsed, std::chrono::duration_cast<Clock::duration>(MaxCatchUp));
    while (TimeAccumulated >= TickInterval) {
        Tick(on_vehicle_contact);
        TimeAccumulated -= TickInterval;
    }
}

std::optional<Vector3> HeadlessSimulation::Find_Stand_Position(const Vector3 &position, float drop) const
{
    const auto hit = Collision.get().Sweep_Box(Soldier_Bounds(position), Vector3(0, 0, -drop), COLLISION_TYPE_PHYSICAL);
    if (!hit || hit->StartsInside || hit->Normal.Z < WalkableNormalZ) {
        return std::nullopt;
    }
    return position - Vector3(0, 0, std::max(0.0f, drop * hit->Fraction - ContactClearance));
}

void HeadlessSimulation::Slide_Soldier(int id, Soldier &soldier, Vector3 move,
    const VehicleContactHandler &on_vehicle_contact)
{
    for (int contact = 0; contact < MaxSlideContacts && move.Length2() > MinMove * MinMove; ++contact) {
        ActorHit contacted;
        const auto hit = Sweep_Solid(Oriented(Soldier_Bounds(soldier.Position)), move, COLLISION_TYPE_PHYSICAL,
            std::nullopt, &contacted);
        if (hit.StartBad) {
            return;
        }
        if (contacted.Vehicle && Hit_Soldier(*contacted.Vehicle, id, Vehicles[*contacted.Vehicle].State.Velocity,
            on_vehicle_contact)) {
            return;
        }
        if (hit.Fraction >= 1.0f) {
            soldier.Position += move;
            return;
        }

        const float toward_surface = -Vector3::Dot_Product(move, hit.Normal);
        if (toward_surface <= MinMove) {
            return;
        }
        // Keep a small clearance measured along the blocking surface normal.
        const float travel = std::max(0.0f, hit.Fraction - ContactClearance / toward_surface);
        soldier.Position += travel * move;
        move = (1.0f - travel) * (move + toward_surface * hit.Normal);
    }
}

void HeadlessSimulation::Tick(const VehicleContactHandler &on_vehicle_contact)
{
    std::vector<GroundImpact> impacts;
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        if (Vehicles[index].Active) {
            auto &vehicle = Vehicles[index];
            Tick_Vehicle(index, vehicle, impacts, on_vehicle_contact);
            const auto &offsets = Collision.get().Vehicle_Weapon_Mount(index).Seats;
            for (std::size_t seat = 0; seat < vehicle.State.Seats.size(); ++seat) {
                const int occupant = vehicle.State.Seats[seat];
                if (occupant != 0) {
                    Soldiers.at(occupant).State.Position = vehicle.State.Transform * offsets[seat];
                }
            }
        }
    }
    // Resolve each pair once using both bodies' velocities for this tick.
    Resolve_Ground_Impacts(impacts);
    for (auto &entry : Soldiers) {
        auto &actor = entry.second;
        if (actor.Seated) {
            continue;
        }
        auto &soldier = actor.State;
        const auto previous_position = soldier.Position;
        const auto &movement = actor.Movement;
        const bool jump = std::exchange(actor.JumpRequested, false) && soldier.Grounded && movement.JumpSpeed > 0;
        actor.Jumping |= jump;
        const auto desired = movement.Speed * actor.MoveInput;
        const auto horizontal = actor.Jumping && !jump ? Vector2(soldier.Velocity.X, soldier.Velocity.Y) : desired;
        const float gravity = Gravity * movement.GravityScale;
        const float vertical_move = jump ? TickSeconds * movement.JumpSpeed :
            TickSeconds * (actor.VerticalSpeed - (soldier.Grounded ? 1.0f : 0.5f) * gravity * TickSeconds);
        actor.VerticalSpeed = jump ? movement.JumpSpeed : actor.VerticalSpeed - gravity * TickSeconds;
        Slide_Soldier(entry.first, soldier, Vector3(TickSeconds * horizontal.X, TickSeconds * horizontal.Y, vertical_move),
            on_vehicle_contact);

        soldier.Grounded = false;
        if (actor.VerticalSpeed <= 0) {
            const auto ground = Sweep_Solid(Oriented(Soldier_Bounds(soldier.Position)),
                Vector3(0, 0, -GroundProbeDistance), COLLISION_TYPE_PHYSICAL);
            if (!ground.StartBad && ground.Fraction < 1.0f && ground.Normal.Z >= WalkableNormalZ) {
                soldier.Position.Z -= std::max(0.0f, GroundProbeDistance * ground.Fraction - ContactClearance);
                soldier.Grounded = true;
                actor.VerticalSpeed = 0;
                actor.Jumping = false;
            }
        } else if (soldier.Position.Z - previous_position.Z < vertical_move - MinMove) {
            actor.VerticalSpeed = 0;
        }
        soldier.Velocity = (soldier.Position - previous_position) / TickSeconds;
        if (actor.Jumping && !jump) {
            auto air_speed = Vector2(soldier.Velocity.X, soldier.Velocity.Y) + AirMoveScale * desired;
            if (air_speed.Length2() > movement.Speed * movement.Speed) {
                air_speed *= movement.Speed / air_speed.Length();
            }
            soldier.Velocity.X = air_speed.X;
            soldier.Velocity.Y = air_speed.Y;
        }
        soldier.Velocity.Z = actor.VerticalSpeed;
    }
}
