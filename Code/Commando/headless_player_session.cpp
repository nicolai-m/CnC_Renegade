// SPDX-License-Identifier: GPL-3.0-or-later
#include "headless_player_session.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "aabox.h"
#include "buildingstate.h"
#include "colmath.h"
#include "coltype.h"
#include "combatchunkid.h"
#include "connect.h"
#include "control.h"
#include "headless_collision.h"
#include "headless_join_data.h"
#include "humanstate.h"
#include "lineseg.h"
#include "netclassids.h"
#include "networkobject.h"
#include "playertype.h"
#include "quat.h"
#include "sphere.h"

namespace {

using namespace std::chrono_literals;
constexpr auto InputTimeout = 250ms;
constexpr auto PublishInterval = 50ms;
constexpr float SoldierEyeHeight = 1.62f;
constexpr float Gravity = 9.8f;
// NetworkObjectMgrClass reserves 100,000 client object IDs per peer.
constexpr int ClientObjectBase = 2110000001;
constexpr int ClientObjectCount = 100000;
constexpr int ServerControlOwner = -99999; // SmartGameObj::SERVER_CONTROL_OWNER.
constexpr UINT ObjectHeaderBits = 32 + 8 + 1;
constexpr UINT HumanStateBits = 5;
constexpr UINT HumanSubStateBits = 9;
constexpr double PositionResolution = 0.2;
constexpr ULONG FirePrimary = 1u << (ControlClass::BOOLEAN_WEAPON_FIRE_PRIMARY - ControlClass::BOOLEAN_CONTINUOUS_FIRST);
constexpr ULONG FireSecondary = 1u << (ControlClass::BOOLEAN_WEAPON_FIRE_SECONDARY - ControlClass::BOOLEAN_CONTINUOUS_FIRST);
constexpr ULONG Walk = 1u << (ControlClass::BOOLEAN_WALK - ControlClass::BOOLEAN_CONTINUOUS_FIRST);
constexpr ULONG Crouch = 1u << (ControlClass::BOOLEAN_CROUCH - ControlClass::BOOLEAN_CONTINUOUS_FIRST);
constexpr float InstantBulletSpeed = 400.0f; // BulletManager::Create_Bullet.
constexpr float HomingAimTolerance = 0.25f; // The client's reticle position is quantized.
constexpr std::size_t MaxActiveBullets = 4096;
constexpr std::size_t MaxActiveCharges = 4096;
constexpr int TeamMineLimit = 30; // C4GameObj::Maintain_C4_Limit excludes timed charges.
constexpr double ProximityCheckInterval = 0.25; // C4GameObj::Think.
constexpr float ChargeHitRadius = 0.25f; // Approximate the bounding volume of the stock C4 models.

int Building_State(const HeadlessLevel::Building &building, float health, bool powered)
{
    return BuildingStateClass::Compose_State(
        BuildingStateClass::Percentage_To_Health_State(100.0f * health / building.HealthMax), powered);
}

Vector2 Left_Of(const Vector2 &forward)
{
    return Vector2(-forward.Y, forward.X);
}

} // namespace

HeadlessPlayerSession::HeadlessPlayerSession(const HeadlessCollision &collision, cConnection &connection)
    : Simulation(collision), Connection(connection)
{
    AnalogEncoder.Init(-1.0, 1.0, 0.01); // ControlClass::Set_Precision
    VitalsEncoder.Init(0, 2000, 1); // DefenseObjectClass::Set_Precision
    ArmorEncoder.Init(0, 1, 1);
    BuildingRadiusEncoder.Init(0, 50, 0.1);
    BuildingStateEncoder.Init(-1, BuildingStateClass::STATE_COUNT, 1);
    VelocityEncoder.Init(-90, 90, 0.01); // VehicleGameObj::Set_Precision.
    VehicleRotationEncoder.Init(-1, 1, 0.0005);
    VehicleAngularVelocityEncoder.Init(-20, 20, 0.01);
    Init_Position_Encoders(collision, PositionEncoders);
}

void HeadlessPlayerSession::Set_Combat_Rules(const HeadlessJoinData &data, bool friendly_fire, bool repair_buildings)
{
    Armor = &data.Armor;
    SpecialDamageRules = &data.SpecialDamageRules;
    Explosions = &data.Explosions;
    VehicleWeapons = &data.VehicleWeapons;
    FriendlyFire = friendly_fire;
    CanRepairBuildings = repair_buildings;
    ArmorEncoder.Init(0, std::max<std::size_t>(1, Armor->size()), 1);
}

void HeadlessPlayerSession::Validate_Map(const HeadlessCollision &collision)
{
    std::array<cEncoderTypeEntry, 3> encoders;
    Init_Position_Encoders(collision, encoders);
}

void HeadlessPlayerSession::Init_Position_Encoders(const HeadlessCollision &collision,
    std::array<cEncoderTypeEntry, 3> &encoders)
{
    const auto &bounds = collision.Level().World_Bounds();
    const auto minimum = bounds.Center - bounds.Extent;
    const auto maximum = bounds.Center + bounds.Extent;
    for (std::size_t axis = 0; axis < encoders.size(); ++axis) {
        const double min = static_cast<double>(minimum[axis]) - 1;
        const double max = static_cast<double>(maximum[axis]) + 1;
        // CombatGameModeClass::Compute_World_Size uses 32-bit position codes at most.
        if (!std::isfinite(min) || !std::isfinite(max) ||
            max - min > PositionResolution * std::numeric_limits<ULONG>::max()) {
            throw std::runtime_error("Map extents exceed the network position range");
        }
        encoders[axis].Invalidate();
        encoders[axis].Init(min, max, PositionResolution);
    }
}

bool HeadlessPlayerSession::Attach_Player(int peer_id, int player_type, int soldier_object_id,
    const HeadlessSoldierPreset &preset)
{
    if (peer_id <= SERVER_RHOST_ID || peer_id > Connection.Get_Max_RHost() ||
        !Connection.Get_Remote_Host(peer_id) || soldier_object_id <= 0 ||
        std::any_of(Peers.begin(), Peers.end(), [=](const auto &entry) {
            return entry.second.SoldierObject == soldier_object_id;
        }) || !Simulation.Spawn_Soldier(peer_id, player_type, preset.Movement)) {
        return false;
    }
    const auto &soldier = *Simulation.Find_Soldier(peer_id);
    const Vector2 forward(std::cos(soldier.SpawnHeading), std::sin(soldier.SpawnHeading));
    const auto target = soldier.Position + Vector3(forward.X, forward.Y, SoldierEyeHeight);
    const auto previous = Peers.find(peer_id);
    const int control = previous == Peers.end() ? 0 : previous->second.ControlObject;
    auto &peer = Peers.insert_or_assign(peer_id, Peer{soldier_object_id, forward, target, control}).first->second;
    peer.Health = preset.Health;
    Simulation.Set_Soldier_Solid(peer_id, peer.Health > 0);
    peer.Shield = preset.Shield;
    peer.HealthMax = std::max(preset.Health, preset.HealthMax);
    peer.ShieldMax = std::max(preset.Shield, preset.ShieldMax);
    peer.Skin = preset.Skin;
    peer.ShieldType = preset.ShieldType;
    peer.DamagePoints = preset.DamagePoints;
    peer.DeathPoints = preset.DeathPoints;
    peer.BullseyeHeight = preset.BullseyeHeight;
    peer.Weapons = preset.Weapons;
    const auto starting_weapon = std::find_if(peer.Weapons.begin(), peer.Weapons.end(), [&](const auto &weapon) {
        return weapon.DefinitionId == preset.StartingWeapon;
    });
    if (starting_weapon != peer.Weapons.end()) {
        peer.WeaponSlot = static_cast<int>(starting_weapon - peer.Weapons.begin()) + 1;
    }
    peer.Viewers.insert(peer_id);
    return true;
}

void HeadlessPlayerSession::Introduce_Soldier(int owner_id, int recipient, const HeadlessSoldierPreset &preset)
{
    const auto &soldier = *Simulation.Find_Soldier(owner_id);
    auto &peer = Peers.at(owner_id);
    cPacket packet;
    packet.Add(peer.SoldierObject);
    packet.Add(static_cast<BYTE>(NetworkObjectClass::BIT_CREATION));
    packet.Add(false);
    packet.Add(NETCLASSID_GAMEOBJ);
    packet.Add(preset.DefinitionId); // NetworkGameObjectFactoryClass::Prep_Packet.
    Write_Position(packet, soldier.Position);
    packet.Add(soldier.SpawnHeading);
    packet.Add(owner_id); // SmartGameObj::Export_Creation.

    packet.Add_Terminated_String(preset.Model.c_str());
    packet.Add_Terminated_String("", true); // Animation.
    packet.Add(0); // Current frame.
    packet.Add(0); // Target frame.
    packet.Add(3); // ANIM_MODE_TARGET.
    packet.Add(0); // Host object.
    packet.Add(0); // Host bone.
    packet.Add(soldier.PlayerType);
    packet.Add(false); // HUD poke indicator.
    packet.Add(preset.DefinitionId); // SoldierGameObj::Export_Rare.

    Write_Occasional(packet, peer);
    Write_Frequent(packet, owner_id, peer);
    Connection.Send_Packet_To_Individual(packet, recipient, SEND_RELIABLE);
    peer.Viewers.insert(recipient);
}

void HeadlessPlayerSession::Set_Player_Loading(int peer_id, bool loading)
{
    if (const auto found = Peers.find(peer_id); found != Peers.end()) {
        auto &peer = found->second;
        peer.Ready = !loading;
        Simulation.Set_Soldier_Solid(peer_id, !loading && peer.Health > 0);
        if (loading) {
            Release_Occupant(peer_id, peer);
            peer.MoveAxes.Set(0, 0);
            peer.InputRemaining = {};
            peer.FireControls = 0;
            peer.MovementControls = 0;
            peer.ReloadRequested = false;
            peer.DetonateRemoteCharges = false;
            Simulation.Set_Move_Input(peer_id, peer.MoveAxes);
        }
    }
}

bool HeadlessPlayerSession::Soldier_Is_Dead(int peer_id) const
{
    const auto peer = Peers.find(peer_id);
    return peer != Peers.end() && peer->second.SoldierObject != 0 && peer->second.Health == 0;
}

void HeadlessPlayerSession::Clear_Soldier(Peer &peer)
{
    // The client control object belongs to the connection and survives the body.
    peer = Peer{0, Vector2(0, 0), Vector3(0, 0, 0), peer.ControlObject};
    peer.Ready = false;
}

void HeadlessPlayerSession::Remove_Soldier(int peer_id)
{
    if (const auto peer = Peers.find(peer_id); peer != Peers.end()) {
        Release_Occupant(peer_id, peer->second);
        Clear_Soldier(peer->second);
    }
    Simulation.Remove_Soldier(peer_id);
}

void HeadlessPlayerSession::Remove_Player(int peer_id)
{
    MapViewers.erase(peer_id);
    Remove_Soldier(peer_id);
    Peers.erase(peer_id);
    Charges.erase(std::remove_if(Charges.begin(), Charges.end(), [&](const auto &charge) {
        if (charge.OwnerPeer != peer_id && charge.AttachedPeer != peer_id) {
            return false;
        }
        Send_Map_Object_Deletion(charge.ObjectId);
        return true;
    }), Charges.end());
    for (auto &[id, peer] : Peers) {
        peer.Viewers.erase(peer_id);
    }
}

void HeadlessPlayerSession::Reset_Map(const HeadlessCollision &collision)
{
    End_Combat();
    Clear_Map_Objects();
    Init_Position_Encoders(collision, PositionEncoders);
    Simulation = HeadlessSimulation(collision);
    Hits.clear();
    PublishElapsed = {};
    for (auto &[id, peer] : Peers) {
        Clear_Soldier(peer);
    }
}

void HeadlessPlayerSession::Initialize_Map_Objects()
{
    const auto &level = Simulation.Map_Collision().Level();
    const auto &definitions = level.Buildings();
    Buildings.resize(definitions.size());
    for (std::size_t index = 0; index < definitions.size(); ++index) {
        const auto &def = definitions[index];
        if (!Armor || Armor->empty() || def.HealthMax <= 0 || def.MeshPrefix.empty()) {
            continue;
        }
        Buildings[index] = {Allocate_Network_Object(), def.Health, Headless_Armor_Index(*Armor, def.SkinSaveId),
            Headless_Armor_Index(*Armor, def.ShieldSaveId), Building_State(def, def.Health, def.Powered), false, def.Powered};
    }
    for (const auto &vehicle : level.Vehicles()) {
        Vehicles.push_back({vehicle.Health > 0 ? Allocate_Network_Object() : 0, vehicle.PlayerType,
            vehicle.Health, vehicle.Shield, Armor ? Headless_Armor_Index(*Armor, vehicle.SkinSaveId) : 0,
            Armor ? Headless_Armor_Index(*Armor, vehicle.ShieldSaveId) : 0});
        auto &state = Vehicles.back();
        state.Aim = {vehicle.SavedTurretTurn, vehicle.SavedBarrelTilt};
        const auto &mount = Simulation.Map_Collision().Vehicle_Weapon_Mount(Vehicles.size() - 1);
        const auto muzzle = mount.Muzzle_Transform(0, vehicle.Transform, state.Aim).value_or(vehicle.Transform);
        state.Target = vehicle.SavedTarget.value_or(muzzle * Vector3(20, 0, 0));
        if ((vehicle.UsesVehiclePhysics || vehicle.DefenseScript) && VehicleWeapons) {
            const auto weapon = VehicleWeapons->find(vehicle.DefinitionId);
            if (weapon != VehicleWeapons->end()) {
                state.Weapon = weapon->second;
                if (vehicle.DefenseScript && state.Weapon->PrimaryFire && state.Weapon->PrimaryFire->Bullet) {
                    state.Defense.emplace();
                    if (vehicle.ParentBuilding) {
                        auto &building = Buildings[*vehicle.ParentBuilding];
                        if (vehicle.Role == HeadlessLevel::BuildingWeapon::GuardMissile) {
                            building.MissileLauncher = Vehicles.size() - 1;
                        } else if (vehicle.Role == HeadlessLevel::BuildingWeapon::Obelisk) {
                            building.ChargeEffect = Allocate_Network_Object();
                        }
                    }
                }
            }
        }
    }
}

void HeadlessPlayerSession::Introduce_Map_Objects(int recipient)
{
    if (!MapViewers.insert(recipient).second) {
        return;
    }
    const auto &definitions = Simulation.Map_Collision().Level().Buildings();
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        if (Buildings[index].ObjectId == 0) {
            continue;
        }
        Send_Building(index, recipient, NetworkObjectClass::BIT_CREATION);
        // The client imports the create packet's animation state before the defense fields.
        if (Buildings[index].State != Building_State(definitions[index], definitions[index].HealthMax,
                Buildings[index].Powered)) {
            Send_Building(index, recipient, NetworkObjectClass::BIT_RARE);
        }
        if (Buildings[index].ChargeEffect) {
            Send_Obelisk_Charge(index, recipient, NetworkObjectClass::BIT_CREATION);
        }
    }
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        if (Vehicles[index].ObjectId != 0) {
            Send_Vehicle(index, recipient, NetworkObjectClass::BIT_CREATION);
        }
    }
    for (const auto &charge : Charges) {
        Send_Charge(charge, recipient, NetworkObjectClass::BIT_CREATION);
    }
}

void HeadlessPlayerSession::Send_Map_Object_Deletion(int object)
{
    cPacket packet;
    packet.Add(object);
    packet.Add(static_cast<BYTE>(0));
    packet.Add(true);
    for (const int recipient : MapViewers) {
        if (Connection.Get_Remote_Host(recipient)) {
            Connection.Send_Packet_To_Individual(packet, recipient, SEND_RELIABLE);
        }
    }
}

void HeadlessPlayerSession::End_Combat()
{
    for (const auto &charge : Charges) {
        Send_Map_Object_Deletion(charge.ObjectId);
    }
    Charges.clear();
    Bullets.clear();
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        Set_Obelisk_Charge(index, false);
    }
    for (auto &[id, peer] : Peers) {
        Release_Occupant(id, peer);
        if (peer.SpecialDamage) {
            peer.SpecialDamage.reset();
            peer.DefenseChanged = true;
        }
        if (peer.DefenseChanged) {
            Publish_Player(id, peer);
        }
    }
}

void HeadlessPlayerSession::Clear_Map_Objects()
{
    for (const auto &building : Buildings) {
        if (building.ObjectId != 0) {
            Send_Map_Object_Deletion(building.ObjectId);
        }
        if (building.ChargeEffect) {
            Send_Map_Object_Deletion(building.ChargeEffect);
        }
    }
    Buildings.clear();
    for (const auto &vehicle : Vehicles) {
        if (vehicle.ObjectId != 0) {
            Send_Map_Object_Deletion(vehicle.ObjectId);
        }
    }
    Vehicles.clear();
    VehicleExplosions.clear();
    MapViewers.clear();
}

bool HeadlessPlayerSession::Base_Is_Destroyed(int team) const
{
    const auto &definitions = Simulation.Map_Collision().Level().Buildings();
    bool has_buildings = false;
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        if (definitions[index].PlayerType == team) {
            has_buildings = true;
            if (Buildings[index].ObjectId == 0 || Buildings[index].Health > 0) {
                return false;
            }
        }
    }
    return has_buildings;
}

void HeadlessPlayerSession::Receive_Control(cPacket &packet, int peer_id)
{
    const auto peer = Peers.find(peer_id);
    if (peer != Peers.end() && peer->second.Ready && peer->second.Health > 0) {
        Read_Control(packet, peer_id, peer->second);
    }
    packet.Flush();
}

bool HeadlessPlayerSession::Read_Control(cPacket &packet, int peer_id, Peer &peer)
{
    if (packet.Get_Bits_Remaining() < ObjectHeaderBits) {
        return false;
    }
    int object_id;
    BYTE dirty;
    bool deleting;
    packet.Get(object_id);
    packet.Get(dirty);
    packet.Get(deleting);

    const bool creating = dirty == NetworkObjectClass::BIT_CREATION;
    if (deleting || !Client_Owns_Object_Id(peer_id, object_id) ||
        (creating ? (peer.ControlObject != 0 || packet.Get_Type() != PACKETTYPE_RELIABLE) :
            (dirty != NetworkObjectClass::BIT_FREQUENT || object_id != peer.ControlObject))) {
        return false;
    }
    if (creating) {
        if (packet.Get_Bits_Remaining() < 64) {
            return false;
        }
        int class_id;
        int owner;
        if (packet.Get(class_id) != NETCLASSID_CLIENTCONTROL || packet.Get(owner) != peer_id) {
            return false;
        }
    }

    if (packet.Get_Bits_Remaining() < 32) {
        return false;
    }
    int soldier_id;
    packet.Get(soldier_id);
    if (soldier_id == -1 && packet.Is_Flushed()) {
        // The original control object can arrive before its first movement sample.
        peer.ControlObject = object_id;
        return true;
    }
    if (soldier_id != peer.SoldierObject) {
        return false;
    }

    constexpr UINT control_flags = ControlClass::NUM_BOOLEAN_ONE_TIME + ControlClass::NUM_BOOLEAN_CONTINUOUS;
    const UINT control_bits = control_flags + ControlClass::ANALOG_CONTROL_COUNT * AnalogEncoder.Get_Bit_Precision();
    const UINT target_bits = PositionEncoders[0].Get_Bit_Precision() + PositionEncoders[1].Get_Bit_Precision() +
        PositionEncoders[2].Get_Bit_Precision();
    if (packet.Get_Bits_Remaining() < control_bits + 2 + target_bits) {
        return false;
    }
    ULONG one_time;
    packet.Get_Bits(one_time, ControlClass::NUM_BOOLEAN_ONE_TIME);
    ULONG bits;
    packet.Get_Bits(bits, ControlClass::NUM_BOOLEAN_CONTINUOUS);
    const auto fire_controls = bits & (FirePrimary | FireSecondary);
    const auto movement_controls = bits & (Walk | Crouch);
    std::array<float, ControlClass::ANALOG_CONTROL_COUNT> analog;
    for (auto &value : analog) {
        packet.Get_Bits(bits, AnalogEncoder.Get_Bit_Precision());
        value = static_cast<float>(AnalogEncoder.Unscale(bits));
        if (std::abs(value) < 0.005f) {
            value = 0;
        }
    }
    packet.Get_Bits(bits, 1); // Sniping toggle.
    bool checking;
    packet.Get(checking);
    if (packet.Get_Bits_Remaining() != target_bits + (checking ? 32 : 0)) {
        return false;
    }
    if (checking) {
        packet.Get_Bits(bits, 32); // The original soldier packet can carry a checksum.
    }
    Vector3 relative_target;
    for (std::size_t axis = 0; axis < PositionEncoders.size(); ++axis) {
        auto &encoder = PositionEncoders[axis];
        packet.Get_Bits(bits, encoder.Get_Bit_Precision());
        relative_target[axis] = static_cast<float>(encoder.Unscale(bits));
    }

    peer.ControlObject = object_id;
    if ((one_time & (1u << ControlClass::BOOLEAN_ACTION)) && Use_Vehicle(peer_id, peer)) {
        return true;
    }
    if (peer.Vehicle) {
        const auto index = *peer.Vehicle;
        const auto &vehicle = Simulation.Vehicle_State(index);
        if (vehicle.Driver() == peer_id) {
            Simulation.Set_Vehicle_Input(index, Vector3(analog[ControlClass::ANALOG_MOVE_FORWARD],
                analog[ControlClass::ANALOG_MOVE_LEFT], analog[ControlClass::ANALOG_MOVE_UP]),
                analog[ControlClass::ANALOG_TURN_LEFT]);
            if (one_time & (1u << ControlClass::BOOLEAN_VEHICLE_TOGGLE_GUNNER)) {
                Vehicles[index].DriverIsGunner = !Vehicles[index].DriverIsGunner;
            }
        }
        peer.Target = Simulation.Find_Soldier(peer_id)->Position + relative_target;
        peer.InputRemaining = InputTimeout;
        peer.FireControls = fire_controls;
        peer.ReloadRequested |= Vehicle_Gunner(index) == peer_id &&
            (one_time & (1u << ControlClass::BOOLEAN_WEAPON_RELOAD));
        return true;
    }
    Vector2 forward(relative_target.X, relative_target.Y);
    if (forward.Length2() > 0.01f) {
        forward.Normalize();
        peer.Forward = forward;
    }
    peer.Target = Simulation.Find_Soldier(peer_id)->Position + relative_target;
    peer.MoveAxes.Set(analog[ControlClass::ANALOG_MOVE_FORWARD], analog[ControlClass::ANALOG_MOVE_LEFT]);
    peer.MovementControls = movement_controls;
    const auto world_move = peer.MoveAxes.X * peer.Forward + peer.MoveAxes.Y * Left_Of(peer.Forward);
    using Pace = HeadlessSimulation::SoldierPace;
    const auto pace = movement_controls & Crouch ? Pace::Crouch : (movement_controls & Walk ? Pace::Walk : Pace::Run);
    // Rotation and floating-point rounding can put one component just outside the input range.
    Simulation.Set_Move_Input(peer_id, Vector2(std::clamp(world_move.X, -1.0f, 1.0f),
        std::clamp(world_move.Y, -1.0f, 1.0f)), pace, (one_time & (1u << ControlClass::BOOLEAN_JUMP)) != 0);
    peer.InputRemaining = InputTimeout;
    const auto previous_slot = peer.WeaponSlot;
    Select_Weapon(peer, one_time);
    if (peer.WeaponSlot != previous_slot) {
        peer.WeaponAction = {WeaponState::Switching, WeaponSwitchSeconds};
        peer.ReloadRequested = false;
    }
    if (peer.WeaponSlot != 0 && (one_time & (1u << ControlClass::BOOLEAN_WEAPON_USE))) {
        auto &weapon = peer.Weapons[peer.WeaponSlot - 1];
        if (weapon.PrimaryFire && weapon.PrimaryFire->Charge) {
            const auto &charge = *weapon.PrimaryFire->Charge;
            peer.DetonateRemoteCharges = true;
            if (charge.Trigger != HeadlessChargeTrigger::Remote) {
                weapon.DetonationMode = (weapon.DetonationMode + 1) % charge.TriggerTimes.size();
            }
        }
    }
    peer.FireControls = fire_controls;
    peer.ReloadRequested |= (one_time & (1u << ControlClass::BOOLEAN_WEAPON_RELOAD)) != 0;
    return true;
}

bool HeadlessPlayerSession::Use_Vehicle(int peer_id, Peer &peer)
{
    if (peer.Vehicle) {
        return Release_Occupant(peer_id, peer, VehicleExit::Requested);
    }

    const auto &collision = Simulation.Map_Collision();
    const auto &definitions = collision.Level().Vehicles();
    const auto &soldier = *Simulation.Find_Soldier(peer_id);
    if (!soldier.Grounded) {
        return false;
    }
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        auto &vehicle = Vehicles[index];
        const auto &definition = definitions[index];
        const auto &state = Simulation.Vehicle_State(index);
        if (vehicle.ObjectId == 0 || definition.Entrances.empty() || definition.Exits.empty()) {
            continue;
        }
        const auto seat = std::find(state.Seats.begin(), state.Seats.end(), 0);
        if (seat == state.Seats.end() || (vehicle.PlayerType != soldier.PlayerType &&
            std::any_of(state.Seats.begin(), state.Seats.end(), [](int occupant) { return occupant != 0; }))) {
            continue;
        }
        Vector3 local;
        Matrix3D::Inverse_Transform_Vector(state.Transform, soldier.Position, &local);
        const bool in_zone = std::any_of(definition.Entrances.begin(), definition.Entrances.end(), [&](const auto &box) {
            Vector3 offset;
            Matrix3::Transpose_Rotate_Vector(box.Basis, local - box.Center, &offset);
            return std::abs(offset.X) <= box.Extent.X && std::abs(offset.Y) <= box.Extent.Y &&
                std::abs(offset.Z) <= box.Extent.Z;
        });
        const auto position = state.Transform.Get_Translation();
        if (!in_zone || collision.Cast_Ray(position, soldier.Position, COLLISION_TYPE_PHYSICAL)) {
            continue;
        }
        const auto exit = Simulation.Find_Vehicle_Exit(index, false);
        if (!exit) {
            continue;
        }
        peer.VehicleExit = *exit;
        peer.Vehicle = index;
        peer.MoveAxes.Set(0, 0);
        peer.FireControls = 0;
        peer.MovementControls = 0;
        peer.ReloadRequested = false;
        peer.DetonateRemoteCharges = false;
        peer.InputRemaining = {};
        vehicle.PlayerType = soldier.PlayerType;
        vehicle.PublishRest = false;
        if (seat == state.Seats.begin()) {
            vehicle.DriverIsGunner = false;
        }
        peer.Target = vehicle.Target;
        Simulation.Set_Vehicle_Seat(index, seat - state.Seats.begin(), peer_id, position);
        Broadcast_Vehicle(index, NetworkObjectClass::BIT_RARE);
        return true;
    }
    return false;
}

bool HeadlessPlayerSession::Release_Occupant(int peer_id, Peer &peer, VehicleExit reason)
{
    if (!peer.Vehicle) {
        return false;
    }
    const auto index = *peer.Vehicle;
    const auto &seats = Simulation.Vehicle_State(index).Seats;
    const auto seat = static_cast<std::size_t>(std::find(seats.begin(), seats.end(), peer_id) - seats.begin());
    const bool destroyed = reason == VehicleExit::Destroyed;
    const auto exit = destroyed ? std::nullopt : Simulation.Find_Vehicle_Exit(index);
    if (reason == VehicleExit::Requested && !exit) {
        return false;
    }
    const auto feet = destroyed ? Simulation.Find_Wreck_Exit(index, seat) : exit.value_or(peer.VehicleExit);
    peer.Vehicle.reset();
    peer.InputRemaining = {};
    peer.FireControls = 0;
    peer.MovementControls = 0;
    peer.ReloadRequested = false;
    peer.Target = feet + Vector3(peer.Forward.X, peer.Forward.Y, SoldierEyeHeight);
    Simulation.Set_Vehicle_Seat(index, seat, 0, feet, !destroyed);
    if (std::none_of(seats.begin(), seats.end(), [](int occupant) { return occupant != 0; })) {
        Vehicles[index].PlayerType = PLAYERTYPE_NEUTRAL;
    }
    if (destroyed) {
        // The client ejects the occupant when deleting the vehicle. Publish the resulting soldier pose reliably.
        peer.DefenseChanged = true;
        return true;
    }
    Vehicles[index].PublishRest = Simulation.Vehicle_State(index).Falling;
    Broadcast_Vehicle(index, NetworkObjectClass::BIT_RARE);
    return true;
}

void HeadlessPlayerSession::Broadcast_Vehicle(std::size_t index, BYTE dirty)
{
    for (const int recipient : MapViewers) {
        if ((dirty != NetworkObjectClass::BIT_FREQUENT || Peers.at(recipient).Ready) &&
            Connection.Get_Remote_Host(recipient)) {
            Send_Vehicle(index, recipient, dirty);
        }
    }
}

void HeadlessPlayerSession::Advance_Weapon(int player_id, Peer &peer, float seconds, ULONG fire_controls, bool reload)
{
    if (peer.WeaponSlot == 0) {
        return;
    }
    auto &weapon = peer.Weapons[peer.WeaponSlot - 1];
    Advance_Weapon(weapon, peer.WeaponAction, seconds, fire_controls, reload, [&](const auto &mode, bool) {
        if (mode.Bullet) {
            const auto &soldier = *Simulation.Find_Soldier(player_id);
            const auto start = soldier.Position + Vector3(0, 0, SoldierEyeHeight);
            Fire_Bullet(peer.SoldierObject, soldier.PlayerType, peer.Target, start, peer.Target - start, *mode.Bullet);
        } else if (mode.Charge) {
            Throw_Charge(player_id, peer, *mode.Charge, weapon.DetonationMode);
        }
    });
}

template<class Fire>
void HeadlessPlayerSession::Advance_Weapon(HeadlessSpawnWeapon &weapon, WeaponCycle &cycle, float seconds,
    ULONG fire_controls, bool reload, Fire fire)
{
    if (seconds <= 0 || (!weapon.PrimaryFire && !weapon.SecondaryFire)) {
        return;
    }
    const HeadlessFireMode *mode = nullptr;
    if ((fire_controls & FirePrimary) && weapon.PrimaryFire) {
        mode = &*weapon.PrimaryFire;
    } else if ((fire_controls & FireSecondary) && weapon.SecondaryFire) {
        mode = &*weapon.SecondaryFire;
    }
    if (weapon.Burst) {
        cycle.BurstRemaining -= seconds;
        if (!mode || cycle.BurstRemaining <= 0) {
            cycle.BurstShots = weapon.Burst->MaxShots;
            // The original refreshes the window at 50–100% of the preset delay.
            cycle.BurstRemaining = weapon.Burst->DelaySeconds *
                std::uniform_real_distribution<float>(0.5f, 1.0f)(SpreadRandom);
        }
    }
    const auto start_reload = [&] {
        cycle.Transition(WeaponState::Reloading, weapon.ReloadSeconds);
    };
    const bool can_reload = weapon.ClipSize > 0 && weapon.ReserveRounds != 0;
    if (reload && cycle.State == WeaponState::Ready && can_reload) {
        start_reload();
    }
    while (seconds > 0) {
        if (cycle.State == WeaponState::Ready) {
            if (weapon.ClipRounds == 0 && weapon.ReserveRounds != 0 && weapon.ClipSize > 0) {
                start_reload();
            } else if (mode && weapon.ClipRounds != 0 && (!weapon.Burst || cycle.BurstShots > 0)) {
                cycle.Transition(WeaponState::Charging, mode->ChargeSeconds);
            } else {
                return;
            }
        }
        if (cycle.Remaining > seconds) {
            cycle.Remaining -= seconds;
            return;
        }
        seconds -= cycle.Remaining;
        switch (cycle.State) {
        case WeaponState::Charging:
            cycle.Transition(WeaponState::Firing, mode ? mode->ShotInterval :
                (weapon.PrimaryFire ? weapon.PrimaryFire->ShotInterval : weapon.SecondaryFire->ShotInterval));
            if (mode) {
                if (weapon.Burst) {
                    --cycle.BurstShots;
                }
                if (weapon.ClipRounds > 0) {
                    weapon.ClipRounds = std::max(0, weapon.ClipRounds - mode->RoundCost);
                }
                fire(*mode, weapon.PrimaryFire && mode == &*weapon.PrimaryFire);
            }
            continue;
        case WeaponState::Reloading: {
            int added = weapon.ClipSize - weapon.ClipRounds;
            if (weapon.ReserveRounds >= 0) {
                added = std::min(added, weapon.ReserveRounds);
                weapon.ReserveRounds -= added;
            }
            weapon.ClipRounds += added;
            break;
        }
        default:
            break;
        }
        cycle.Transition(WeaponState::Ready);
    }
}

int HeadlessPlayerSession::Vehicle_Gunner(std::size_t index) const
{
    const auto &state = Simulation.Vehicle_State(index);
    if (state.Seats.size() > 1 && state.Seats[1] != 0 && !Vehicles[index].DriverIsGunner) {
        return state.Seats[1];
    }
    return state.Driver();
}

ULONG HeadlessPlayerSession::Vehicle_Triggers(const VehicleState &vehicle, const Peer *gunner)
{
    if (vehicle.Defense) {
        return vehicle.Defense->Firing ? FirePrimary : 0;
    }
    if (!vehicle.Weapon || !gunner || !gunner->Ready) {
        return 0;
    }
    const ULONG available = (vehicle.Weapon->PrimaryFire ? FirePrimary : 0) |
        (vehicle.Weapon->SecondaryFire ? FireSecondary : 0);
    return gunner->FireControls & available;
}

void HeadlessPlayerSession::Advance_Vehicle_Weapon(std::size_t index, HeadlessSimulation::Clock::duration elapsed)
{
    auto &vehicle = Vehicles[index];
    if (vehicle.ObjectId == 0) {
        return;
    }
    if (vehicle.Defense) {
        const auto seconds = std::chrono::duration<float>(elapsed).count();
        if (Simulation.Map_Collision().Level().Vehicles()[index].ParentBuilding) {
            Advance_Building_Weapon(index, seconds);
        } else {
            Advance_Stationary_Defense(index, seconds);
        }
        Advance_Weapon(*vehicle.Weapon, vehicle.WeaponAction, seconds, Vehicle_Triggers(vehicle, nullptr), false,
            [&](const HeadlessFireMode &mode, bool primary) {
                const auto &definition = Simulation.Map_Collision().Level().Vehicles()[index];
                if (definition.ParentBuilding && definition.Role == HeadlessLevel::BuildingWeapon::Obelisk) {
                    // An instant beam can kill before the next periodic client update.
                    vehicle.Defense->ReplicateBeamRemaining = 0.2f;
                }
                Fire_Vehicle_Bullet(index, vehicle.ObjectId, vehicle.Target, *mode.Bullet, primary);
            });
        return;
    }
    const auto found = Peers.find(Vehicle_Gunner(index));
    auto *gunner = found != Peers.end() && found->second.Ready ? &found->second : nullptr;
    if (gunner) {
        const auto &collision = Simulation.Map_Collision();
        const auto &mount = collision.Vehicle_Weapon_Mount(index);
        vehicle.Target = gunner->Target;
        mount.Advance_Aim(collision.Level().Vehicles()[index], Simulation.Vehicle_State(index).Transform,
            vehicle.Target, std::chrono::duration<float>(elapsed).count(), vehicle.Aim);
    }
    if (!vehicle.Weapon) {
        return;
    }
    const auto held = gunner ? std::min(elapsed, gunner->InputRemaining) : HeadlessSimulation::Clock::duration{};
    if (held > HeadlessSimulation::Clock::duration::zero()) {
        Advance_Weapon(*vehicle.Weapon, vehicle.WeaponAction, std::chrono::duration<float>(held).count(),
            Vehicle_Triggers(vehicle, gunner), std::exchange(gunner->ReloadRequested, false),
            [&](const HeadlessFireMode &mode, bool primary) {
                Fire_Vehicle_Bullet(index, gunner->SoldierObject, gunner->Target, *mode.Bullet, primary);
            });
    }
    Advance_Weapon(*vehicle.Weapon, vehicle.WeaponAction, std::chrono::duration<float>(elapsed - held).count(),
        0, false, [](const HeadlessFireMode &, bool) {});
}

std::optional<Vector3> HeadlessPlayerSession::Defense_Bullseye(const DefenseTarget &target, int team) const
{
    if (target.Vehicle) {
        const auto index = *target.Vehicle;
        const auto &vehicle = Vehicles[index];
        if (vehicle.ObjectId == target.ObjectId && Player_Types_Are_Enemies(team, vehicle.PlayerType)) {
            return Simulation.Vehicle_State(index).Transform.Get_Translation();
        }
    } else {
        const auto found = Peers.find(target.PeerId);
        if (found != Peers.end()) {
            const auto &peer = found->second;
            if (peer.Ready && peer.Health > 0 && !peer.Vehicle && peer.SoldierObject == target.ObjectId) {
                const auto &soldier = *Simulation.Find_Soldier(target.PeerId);
                if (Player_Types_Are_Enemies(team, soldier.PlayerType)) {
                    return soldier.Position + Vector3(0, 0, peer.BullseyeHeight);
                }
            }
        }
    }
    return std::nullopt;
}

std::optional<HeadlessPlayerSession::DefenseTarget> HeadlessPlayerSession::Find_Defense_Target(
    std::size_t index, std::optional<std::size_t> missile_launcher) const
{
    const auto &collision = Simulation.Map_Collision();
    const auto &def = collision.Level().Vehicles()[index];
    const auto &vehicle = Vehicles[index];
    const auto &pose = Simulation.Vehicle_State(index).Transform;
    const auto &mount = collision.Vehicle_Weapon_Mount(index);
    const auto look = def.SightDownMuzzle ? mount.Muzzle_Transform(0, pose, vehicle.Aim).value_or(pose) : pose;
    const auto origin = look.Get_Translation();
    const auto position = pose.Get_Translation();
    const auto &script = *def.DefenseScript;
    const bool obelisk = def.ParentBuilding && def.Role == HeadlessLevel::BuildingWeapon::Obelisk;
    const bool guard_gun = def.ParentBuilding && def.Role == HeadlessLevel::BuildingWeapon::GuardGun;
    const float minimum_distance = guard_gun && !missile_launcher ? 20 * 20 : script.MinimumRange * script.MinimumRange;
    const float cos_half_arc = std::cos(std::min(def.SightArc * 0.5f, 3.14159265358979323846f));
    float nearest = def.SightRange * def.SightRange;
    std::optional<DefenseTarget> selected;
    const auto consider = [&](DefenseTarget candidate) {
        const auto target = Defense_Bullseye(candidate, vehicle.PlayerType);
        if (!target) {
            return;
        }
        const auto offset = *target - origin;
        const float distance = offset.Length2();
        const auto root = candidate.Vehicle ? *target : Simulation.Find_Soldier(candidate.PeerId)->Position;
        if (distance >= nearest || (root - position).Length2() <= minimum_distance) {
            return;
        }
        if (obelisk) {
            const auto delta = root - position;
            if (std::hypot(delta.X, delta.Y) <= 15 || delta.Length2() >= 150 * 150) {
                return;
            }
        }
        if (missile_launcher && (root - Simulation.Vehicle_State(*missile_launcher).Transform.Get_Translation())
                .Length2() <= 30 * 30) {
            return;
        }
        Vector3 local;
        Matrix3D::Inverse_Transform_Vector(look, *target, &local);
        if (local.X <= cos_half_arc * std::hypot(local.X, local.Y)) {
            return;
        }
        if (!Defense_Line_Clear(index, candidate, origin, *target)) {
            return;
        }
        nearest = distance;
        selected = candidate;
    };
    for (const auto &[id, peer] : Peers) {
        consider({peer.SoldierObject, id, {}});
    }
    for (std::size_t other = 0; other < Vehicles.size(); ++other) {
        if (other != index && Vehicles[other].ObjectId != 0 && !collision.Level().Vehicles()[other].ParentBuilding) {
            consider({Vehicles[other].ObjectId, 0, other});
        }
    }
    return selected;
}

bool HeadlessPlayerSession::Defense_Line_Clear(std::size_t index, const DefenseTarget &candidate,
    const Vector3 &origin, const Vector3 &target) const
{
    const auto terrain = Simulation.Map_Collision().Cast_Ray(origin, target, COLLISION_TYPE_PROJECTILE);
    const float limit = terrain ? terrain->Fraction : 1;
    const LineSegClass ray(origin, target);
    const auto soldier = Cast_Soldiers(ray, Vehicles[index].ObjectId, limit);
    const auto obstacle = Cast_Vehicles(ray, soldier ? soldier->Fraction : limit, index);
    return obstacle ? obstacle->Index == candidate.Vehicle :
        (soldier ? soldier->PeerId == candidate.PeerId : !terrain);
}

void HeadlessPlayerSession::Advance_Building_Weapon(std::size_t index, float seconds)
{
    using Role = HeadlessLevel::BuildingWeapon;
    const auto &collision = Simulation.Map_Collision();
    const auto &definition = collision.Level().Vehicles()[index];
    const auto parent = *definition.ParentBuilding;
    const auto &building = Buildings[parent];
    auto &vehicle = Vehicles[index];
    auto &state = *vehicle.Defense;
    if (building.Health <= 0 || !building.Powered) {
        state = {};
        Set_Obelisk_Charge(parent, false);
        return;
    }

    const auto &pose = Simulation.Vehicle_State(index).Transform;
    const auto position = pose.Get_Translation();
    const auto &mount = collision.Vehicle_Weapon_Mount(index);
    const bool obelisk = definition.Role == Role::Obelisk;
    state.ReplicateBeamRemaining = std::max(0.0f, state.ReplicateBeamRemaining - seconds);
    const bool was_attacking = state.AttackRemaining > 0;
    state.AttackRemaining -= seconds;
    state.ScanRemaining -= seconds;
    if (obelisk && was_attacking && state.AttackRemaining <= 0) {
        state.Target.reset();
        state.Firing = false;
        state.ScanRemaining = std::uniform_real_distribution<float>(0.5f, 1)(SpreadRandom);
        Set_Obelisk_Charge(parent, false);
        return;
    }
    if (obelisk && state.WarmupRemaining > 0) {
        state.WarmupRemaining -= seconds;
        if (state.WarmupRemaining <= 0) {
            state.AttackRemaining = 2;
        }
    } else if (definition.Role != Role::GuardMissile && state.ScanRemaining <= 0 &&
        (!obelisk || state.AttackRemaining <= 0)) {
        state.ScanRemaining = std::uniform_real_distribution<float>(0.5f, 1)(SpreadRandom);
        if (auto target = Find_Defense_Target(index)) {
            state.Target = target;
            if (obelisk) {
                state.WarmupRemaining = 2;
                Set_Obelisk_Charge(parent, true);
            } else {
                state.AttackRemaining = 10;
            }
        }
        if (definition.Role == Role::GuardGun && building.MissileLauncher) {
            auto &missile = *Vehicles[*building.MissileLauncher].Defense;
            if (missile.AttackRemaining <= 0) {
                if (auto target = Find_Defense_Target(index, building.MissileLauncher)) {
                    missile.Target = target;
                    missile.AttackRemaining = 1;
                }
            }
        }
    }

    state.Firing = false;
    const auto bullseye = state.Target && (state.AttackRemaining > 0 || state.WarmupRemaining > 0) ?
        Defense_Bullseye(*state.Target, vehicle.PlayerType) : std::nullopt;
    if (!bullseye || (obelisk && !Defense_Line_Clear(index, *state.Target, position, *bullseye))) {
        state.Target.reset();
        state.WarmupRemaining = 0;
        state.AttackRemaining = 0;
        if (obelisk) {
            Set_Obelisk_Charge(parent, false);
        }
        return;
    }
    vehicle.Target = *bullseye;
    const auto delta = vehicle.Target - position;
    const float range = obelisk ? 150 : 300;
    const bool in_range = obelisk ?
        std::hypot(delta.X, delta.Y) > 15 && delta.Length2() < range * range :
        std::hypot(delta.X, delta.Y) < range;
    if (!in_range && obelisk) {
        state.Target.reset();
        state.WarmupRemaining = 0;
        state.AttackRemaining = 0;
        Set_Obelisk_Charge(parent, false);
        return;
    }
    const bool aligned = mount.Advance_Aim(definition, pose, vehicle.Target, seconds, vehicle.Aim);
    state.Firing = aligned && in_range && state.WarmupRemaining <= 0;
}

void HeadlessPlayerSession::Advance_Stationary_Defense(std::size_t index, float seconds)
{
    auto &vehicle = Vehicles[index];
    auto &state = *vehicle.Defense;
    const auto &collision = Simulation.Map_Collision();
    const auto &definition = collision.Level().Vehicles()[index];
    const auto &script = *definition.DefenseScript;
    const auto &pose = Simulation.Vehicle_State(index).Transform;
    const auto position = pose.Get_Translation();
    state.AttackRemaining -= seconds;
    state.ScanRemaining -= seconds;
    state.IdleRemaining -= seconds;
    if (state.ScanRemaining <= 0) {
        // SmartGameObj sees enemies independently of the weapon cycle.
        state.ScanRemaining = std::uniform_real_distribution<float>(0.5f, 1)(SpreadRandom);
        if (auto target = Find_Defense_Target(index)) {
            state.Target = target;
            state.AttackRemaining = script.AttackSeconds;
            if (script.AimAtGround) {
                vehicle.Target = target->Vehicle ? Simulation.Vehicle_State(*target->Vehicle).Transform.Get_Translation() :
                    Simulation.Find_Soldier(target->PeerId)->Position;
                vehicle.Target.Z -= 0.5f; // M00_Nod_Turret attacks a saved point just below the enemy.
            }
        }
    }
    auto bullseye = state.Target && state.AttackRemaining > 0 ?
        Defense_Bullseye(*state.Target, vehicle.PlayerType) : std::nullopt;
    if (bullseye && !script.AimAtGround) {
        vehicle.Target = *bullseye;
    }
    if (!bullseye) {
        state.Target.reset();
    }
    if (state.IdleRemaining <= 0) {
        state.IdleRemaining = 10;
        if (!state.Target) {
            const std::array<Vector3, 3> idle{Vector3(-10, -10, 2), Vector3(10, 0, 2), Vector3(10, -10, 2)};
            vehicle.Target = position + idle[std::uniform_int_distribution<int>(0, 2)(SpreadRandom)];
        }
    }
    const auto aligned = collision.Vehicle_Weapon_Mount(index).Advance_Aim(
        definition, pose, vehicle.Target, seconds, vehicle.Aim);
    const auto offset = vehicle.Target - position;
    state.Firing = state.Target && aligned && std::hypot(offset.X, offset.Y) < script.MaximumRange;
}

void HeadlessPlayerSession::Fire_Vehicle_Bullet(std::size_t index, int shooter, const Vector3 &aim,
    const HeadlessBulletDefinition &definition, bool primary)
{
    auto &vehicle = Vehicles[index];
    const auto &pose = Simulation.Vehicle_State(index).Transform;
    const auto &mount = Simulation.Map_Collision().Vehicle_Weapon_Mount(index);
    const std::size_t muzzle_index = (primary ? 0 : 2) + (vehicle.ShotsFired++ & 1u);
    const auto muzzle = mount.Muzzle_Transform(muzzle_index, pose, vehicle.Aim);
    const auto start = muzzle ? muzzle->Get_Translation() : pose * Vector3(0, 0, 0.8f);
    const auto direction = muzzle ? muzzle->Get_X_Vector() : aim - start;
    Fire_Bullet(shooter, vehicle.PlayerType, aim, start, direction, definition, index);
}

void HeadlessPlayerSession::Fire_Bullet(int shooter, int team, const Vector3 &aim, const Vector3 &start, Vector3 direction,
    const HeadlessBulletDefinition &definition, std::optional<std::size_t> vehicle)
{
    if (direction.Length2() < 0.0001f) {
        return;
    }
    direction.Normalize();
    Bullet launch{{shooter, team, definition.Damage, definition.Warhead},
        start, direction, definition.Speed, definition.Range * 1.2f, vehicle, definition.Explosion, {},
        definition.SoftPierceLimit, {}};
    if (definition.Homing) {
        launch.Homing = Acquire_Homing_Target(launch, *definition.Homing, aim);
    }
    for (int i = 0; i < definition.ProjectileCount; ++i) {
        auto bullet = launch;
        if (definition.Spread > 0) {
            auto random = std::uniform_real_distribution<float>(0, 1);
            const float theta = random(SpreadRandom) * 6.283185307f;
            const float angle = random(SpreadRandom) * definition.Spread;
            const Vector3 axis = std::abs(direction.Z) > 0.99f ? Vector3(0, 1, 0) : Vector3(0, 0, 1);
            auto right = Vector3::Cross_Product(direction, axis);
            right.Normalize();
            const auto up = Vector3::Cross_Product(right, direction);
            bullet.Direction = direction * std::cos(angle) +
                (right * std::cos(theta) + up * std::sin(theta)) * std::sin(angle);
        }
        if (definition.Speed >= InstantBulletSpeed) {
            Trace_Bullet(bullet, start + bullet.Direction * definition.Range);
        } else if (Bullets.size() < MaxActiveBullets) {
            Bullets.push_back(std::move(bullet));
        } else {
            break;
        }
    }
}

HeadlessPlayerSession::HomingFlight HeadlessPlayerSession::Acquire_Homing_Target(const Bullet &bullet,
    const HeadlessHomingDefinition &definition, const Vector3 &target) const
{
    HomingFlight homing{definition, target};
    const auto aim = target - bullet.Position;
    const float distance = aim.Length();
    if (distance < 0.001f) {
        return homing;
    }
    const auto end = target + (HomingAimTolerance / distance) * aim;
    const LineSegClass ray(bullet.Position, end);
    const auto terrain = Simulation.Map_Collision().Cast_Ray(bullet.Position, end, COLLISION_TYPE_PROJECTILE);
    if (terrain && terrain->StartsInside) {
        return homing;
    }
    const float terrain_fraction = terrain ? terrain->Fraction : 1.0f;
    const auto soldier = Cast_Soldiers(ray, bullet.Attack.ShooterObject, terrain_fraction);
    const auto vehicle = Cast_Vehicles(ray, soldier ? soldier->Fraction : terrain_fraction, bullet.FiringVehicle);
    if (vehicle) {
        homing.TargetVehicle = vehicle->Index;
        homing.TargetObject = Vehicles[vehicle->Index].ObjectId;
    } else if (soldier) {
        homing.TargetPeer = soldier->PeerId;
        homing.TargetObject = Peers.at(soldier->PeerId).SoldierObject;
    }
    if (vehicle || soldier || terrain) {
        ray.Compute_Point(vehicle ? vehicle->Fraction : (soldier ? soldier->Fraction : terrain_fraction), &homing.Target);
    }
    return homing;
}

void HeadlessPlayerSession::Steer_Bullet(Bullet &bullet, float seconds)
{
    auto &homing = *bullet.Homing;
    if (homing.TargetVehicle && Vehicles[*homing.TargetVehicle].ObjectId == homing.TargetObject) {
        homing.Target = Simulation.Vehicle_State(*homing.TargetVehicle).Transform.Get_Translation();
    } else if (homing.TargetPeer != 0) {
        const auto found = Peers.find(homing.TargetPeer);
        if (found != Peers.end() && found->second.SoldierObject == homing.TargetObject && found->second.Health > 0) {
            const auto &peer = found->second;
            homing.Target = peer.Vehicle ? Simulation.Vehicle_State(*peer.Vehicle).Transform.Get_Translation() :
                Simulation.Find_Soldier(found->first)->Position + Vector3(0, 0, peer.BullseyeHeight);
        }
    }

    auto desired = homing.Target - bullet.Position;
    if (homing.Definition.RandomScale > 0) {
        homing.ErrorRemaining -= seconds;
        if (homing.ErrorRemaining <= 0) {
            homing.ErrorRemaining = std::uniform_real_distribution<float>(0.1f, 0.4f)(SpreadRandom);
            const float spread = homing.Definition.RandomScale * desired.Length() * 0.5f;
            std::uniform_real_distribution<float> horizontal(-spread, spread), vertical(0, spread);
            const float x = horizontal(SpreadRandom);
            const float y = horizontal(SpreadRandom);
            homing.Error.Set(x, y, vertical(SpreadRandom));
        }
        desired += homing.Error;
    }
    if (desired.Length2() < 0.000001f) {
        return;
    }
    desired.Normalize();
    auto axis = Vector3::Cross_Product(bullet.Direction, desired);
    const float sine = axis.Length();
    if (sine > 0.000001f) {
        axis /= sine;
        const float turn = std::min(std::atan2(sine, Vector3::Dot_Product(bullet.Direction, desired)),
            homing.Definition.TurnRate * seconds);
        bullet.Direction = Matrix3D(axis, turn).Rotate_Vector(bullet.Direction);
        bullet.Direction.Normalize();
    }
}

void HeadlessPlayerSession::Detonate_Bullet(const Bullet &bullet, const Vector3 &position, int victim,
    const std::vector<int> &ejected_soldiers)
{
    if (bullet.Explosion > 0) {
        const auto &blast = Explosions->at(bullet.Explosion);
        Send_Explosion(blast.Id, position, bullet.Attack.ShooterObject);
        Apply_Blast(blast, position, bullet.Attack.ShooterObject, bullet.Attack.Team, victim, ejected_soldiers);
    }
}

bool HeadlessPlayerSession::Pierce_Soft_Target(Bullet &bullet, int object, unsigned skin,
    unsigned shield_type, float shield) const
{
    const auto soft = [&](unsigned type) { return type < Armor->size() && (*Armor)[type].Soft; };
    // DefenseObjectClass determines softness after applying the hit to the shield.
    if (bullet.SoftHitsRemaining <= 1 || !soft(skin) || (shield > 0 && !soft(shield_type))) {
        return false;
    }
    --bullet.SoftHitsRemaining;
    bullet.PiercedObjects.push_back(object);
    return true;
}

bool HeadlessPlayerSession::Trace_Bullet(Bullet &bullet, const Vector3 &end)
{
    const auto &collision = Simulation.Map_Collision();
    auto start = bullet.Position;
    while (start != end) {
        const auto terrain = collision.Cast_Ray(start, end, COLLISION_TYPE_PROJECTILE);
        if (terrain && terrain->StartsInside) {
            return true;
        }
        const LineSegClass ray(start, end);
        const float terrain_fraction = terrain ? terrain->Fraction : 1.0f;
        const auto target = Cast_Soldiers(ray, bullet.Attack.ShooterObject, terrain_fraction, bullet.PiercedObjects);
        const float solid_fraction = target ? target->Fraction : terrain_fraction;
        const auto vehicle = Cast_Vehicles(ray, solid_fraction, bullet.FiringVehicle, bullet.PiercedObjects);
        float charge_fraction = vehicle ? vehicle->Fraction : solid_fraction;
        auto charge = Charges.end();
        for (auto it = Charges.begin(); it != Charges.end(); ++it) {
            if (std::find(bullet.PiercedObjects.begin(), bullet.PiercedObjects.end(), it->ObjectId) !=
                bullet.PiercedObjects.end()) {
                continue;
            }
            CastResultStruct hit;
            hit.Fraction = charge_fraction;
            if (!CollisionMath::Collide(ray, SphereClass(it->Position, ChargeHitRadius), &hit)) {
                continue;
            }
            // A mine's approximate hit sphere can extend through the surface it is stuck to.
            if (collision.Cast_Ray(start, it->Position, COLLISION_TYPE_PROJECTILE)) {
                continue;
            }
            charge = it;
            charge_fraction = hit.Fraction;
        }
        const auto prior_wrecks = VehicleExplosions.size();
        const auto impact = [&](float fraction, int victim = 0) {
            if (bullet.Explosion > 0) {
                Vector3 position;
                ray.Compute_Point(fraction, &position);
                const auto ejected = VehicleExplosions.size() > prior_wrecks ?
                    VehicleExplosions[prior_wrecks].EjectedSoldiers : std::vector<int>{};
                Detonate_Bullet(bullet, position, victim, ejected);
            }
            return true;
        };
        if (charge != Charges.end()) {
            // An attached charge must not shield its host from a shot.
            if (charge->AttachedVehicle) {
                Apply_Vehicle_Damage(*charge->AttachedVehicle, bullet.Attack);
            } else if (const auto host = Peers.find(charge->AttachedPeer);
                host != Peers.end() && host->second.Ready && host->second.SoldierObject == charge->AttachedObject) {
                Apply_Soldier_Damage(host->first, host->second, bullet.Attack);
            }
            const bool defused = Apply_Charge_Damage(*charge, bullet.Attack);
            const bool pierced = Pierce_Soft_Target(bullet, charge->ObjectId,
                charge->Definition.Skin, charge->Definition.ShieldType, charge->Shield);
            if (defused) {
                Charges.erase(charge);
            }
            if (pierced) {
                ray.Compute_Point(charge_fraction, &start);
                continue;
            }
            return impact(charge_fraction);
        }
        if (vehicle) {
            const auto &state = Vehicles[vehicle->Index];
            const int victim = state.ObjectId;
            Apply_Vehicle_Damage(vehicle->Index, bullet.Attack);
            if (Pierce_Soft_Target(bullet, victim, state.Skin, state.ShieldType, state.Shield)) {
                ray.Compute_Point(vehicle->Fraction, &start);
                continue;
            }
            return impact(vehicle->Fraction, victim);
        }
        if (target) {
            auto &peer = Peers.at(target->PeerId);
            Apply_Soldier_Damage(target->PeerId, peer, bullet.Attack);
            if (Pierce_Soft_Target(bullet, peer.SoldierObject, peer.Skin, peer.ShieldType, peer.Shield)) {
                ray.Compute_Point(target->Fraction, &start);
                continue;
            }
            return impact(target->Fraction, peer.SoldierObject);
        }
        if (terrain) {
            if (const auto owner = collision.Building_For_Object(terrain->ObjectIndex)) {
                Apply_Building_Damage(*owner, collision.Level().Static_Objects()[terrain->ObjectIndex].MCT, bullet.Attack);
            }
            return bullet.Homing && !bullet.Homing->Definition.ExplodeOnTerrain ? true : impact(terrain->Fraction);
        }
        break;
    }
    return false;
}

std::optional<HeadlessPlayerSession::SoldierIntersection> HeadlessPlayerSession::Cast_Soldiers(
    const LineSegClass &ray, int ignore_object, float limit, const std::vector<int> &pierced_objects) const
{
    CastResultStruct hit;
    hit.Fraction = limit;
    std::optional<SoldierIntersection> intersection;
    for (const auto &[id, peer] : Peers) {
        if (!peer.Ready || peer.Health <= 0 || peer.Vehicle || peer.SoldierObject == ignore_object ||
            std::find(pierced_objects.begin(), pierced_objects.end(), peer.SoldierObject) != pierced_objects.end()) {
            continue;
        }
        const auto &soldier = *Simulation.Find_Soldier(id);
        if (CollisionMath::Collide(ray, HeadlessSimulation::Soldier_Bounds(soldier.Position), &hit)) {
            if (hit.StartBad) {
                return SoldierIntersection{id, 0};
            }
            intersection = SoldierIntersection{id, hit.Fraction};
        }
    }
    return intersection;
}

std::optional<HeadlessPlayerSession::VehicleIntersection> HeadlessPlayerSession::Cast_Vehicles(
    const LineSegClass &ray, float limit, std::optional<std::size_t> ignored_vehicle,
    const std::vector<int> &pierced_objects) const
{
    CastResultStruct hit;
    hit.Fraction = limit;
    std::optional<VehicleIntersection> intersection;
    const auto &definitions = Simulation.Map_Collision().Level().Vehicles();
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        if (index != ignored_vehicle && Vehicles[index].ObjectId != 0 && !definitions[index].ParentBuilding &&
            std::find(pierced_objects.begin(), pierced_objects.end(), Vehicles[index].ObjectId) == pierced_objects.end() &&
            CollisionMath::Collide(ray, Simulation.Vehicle_Bounds(index), &hit)) {
            if (hit.StartBad) {
                return VehicleIntersection{index, 0};
            }
            intersection = VehicleIntersection{index, hit.Fraction};
        }
    }
    return intersection;
}

void HeadlessPlayerSession::Apply_Building_Damage(std::size_t index, bool mct, const Offense &attack)
{
    if (index >= Buildings.size()) {
        return;
    }
    const auto &def = Simulation.Map_Collision().Level().Buildings()[index];
    auto &building = Buildings[index];
    if (building.ObjectId == 0 || building.Health <= 0) {
        return;
    }
    const unsigned skin = mct ? def.MCTSkin : building.Skin;
    if (skin >= Armor->size() || attack.Warhead >= (*Armor)[skin].Warheads.size()) {
        return;
    }
    // BuildingGameObj::Apply_Damage_Building bypasses shields and uses the component's skin.
    const float scaled = attack.Damage * (*Armor)[skin].Warheads[attack.Warhead].Scale;
    if (scaled < 0 ? !CanRepairBuildings : !FriendlyFire && def.PlayerType == attack.Team) {
        return;
    }
    const float damage = std::clamp(scaled, building.Health - def.HealthMax, building.Health);
    if (damage != 0) {
        building.Health -= damage;
        building.Changed = true;
        const double points = double(damage) * def.DamagePoints * (damage < 0 ? 0.5 : 1);
        Hits.push_back({0, def.PlayerType, attack.ShooterObject, points, def.DeathPoints, building.Health == 0, true});
        if (building.Health == 0 && def.FactoryId == CHUNKID_GAME_OBJECT_POWERPLANT) {
            Update_Building_Power(def.PlayerType);
        }
    }
}

double HeadlessPlayerSession::Apply_Physical_Damage(const Offense &attack, bool damage_allowed, unsigned skin,
    unsigned shield_type, float health_max, float shield_max, float &health, float &shield) const
{
    if (!Armor || skin >= Armor->size() || shield_type >= Armor->size()) {
        return 0;
    }
    const auto &health_rules = (*Armor)[skin].Warheads;
    const auto &shield_rules = (*Armor)[shield_type].Warheads;
    if (attack.Warhead >= health_rules.size() || attack.Warhead >= shield_rules.size()) {
        return 0;
    }
    const auto &health_rule = health_rules[attack.Warhead];
    const auto &shield_rule = shield_rules[attack.Warhead];
    const double scaled_health = double(attack.Damage) * health_rule.Scale;
    const double scaled_shield = double(attack.Damage) * shield_rule.Scale;
    if (scaled_health < 0 || scaled_shield < 0) {
        // The original repairs health first and awards half the damage rate.
        if (health < health_max && health_rule.Scale != 0) {
            const float repaired = static_cast<float>(std::clamp(-scaled_health, 0.0, double(health_max - health)));
            health += repaired;
            return -0.5 * repaired;
        }
        const float repaired = static_cast<float>(std::clamp(-scaled_shield, 0.0, double(shield_max - shield)));
        shield += repaired;
        return -0.5 * repaired;
    }
    if (!damage_allowed) {
        return 0;
    }
    double damage = attack.Damage;
    double shield_damage = 0;
    if (shield > 0) {
        const double absorbed = damage * std::clamp(shield_rule.ShieldAbsorption, 0.0f, 1.0f);
        const double shield_loss = std::min<double>(shield, absorbed * shield_rule.Scale);
        shield -= static_cast<float>(shield_loss);
        shield_damage = shield_rule.Scale != 0 ? shield_loss / shield_rule.Scale : 0;
        damage -= shield_rule.Scale != 0 ? shield_damage : absorbed;
    }
    const float health_damage = static_cast<float>(std::clamp(damage * health_rule.Scale, 0.0, double(health)));
    health -= health_damage;
    // Shield damage contributes its unscaled amount to the score.
    return health_damage + shield_damage;
}

void HeadlessPlayerSession::Apply_Vehicle_Damage(std::size_t index, const Offense &attack)
{
    auto &vehicle = Vehicles[index];
    if (vehicle.ObjectId == 0) {
        return;
    }
    const auto &def = Simulation.Map_Collision().Level().Vehicles()[index];
    const float previous_health = vehicle.Health;
    const float previous_shield = vehicle.Shield;
    const auto points = Apply_Physical_Damage(attack, FriendlyFire || vehicle.PlayerType != attack.Team,
        vehicle.Skin, vehicle.ShieldType, def.HealthMax, def.ShieldMax, vehicle.Health, vehicle.Shield);
    if (vehicle.Health == previous_health && vehicle.Shield == previous_shield) {
        return;
    }
    const bool destroyed = vehicle.Health == 0;
    Hits.push_back({0, vehicle.PlayerType, attack.ShooterObject, points * def.DamagePoints, def.DeathPoints, destroyed});
    if (!destroyed) {
        vehicle.DefenseChanged = true;
        return;
    }

    const auto &state = Simulation.Vehicle_State(index);
    Simulation.Deactivate_Vehicle(index);
    std::vector<int> ejected;
    for (const int occupant : state.Seats) {
        if (occupant != 0) {
            auto &peer = Peers.at(occupant);
            ejected.push_back(peer.SoldierObject);
            Release_Occupant(occupant, peer, VehicleExit::Destroyed);
        }
    }
    if (def.KilledExplosion > 0) {
        VehicleExplosions.push_back({def.KilledExplosion, state.Transform.Get_Translation(), attack.ShooterObject,
            attack.Team, std::move(ejected)});
    }
    Send_Map_Object_Deletion(std::exchange(vehicle.ObjectId, 0));
}

void HeadlessPlayerSession::Apply_Soldier_Damage(int player_id, Peer &peer, const Offense &attack, bool check_special_damage)
{
    if (peer.Vehicle) {
        return;
    }
    if (peer.Health <= 0) {
        return;
    }
    const int team = Simulation.Find_Soldier(player_id)->PlayerType;
    const float previous_health = peer.Health;
    const float previous_shield = peer.Shield;
    const bool damage_allowed = FriendlyFire || team != attack.Team || peer.SoldierObject == attack.ShooterObject;
    const double points = Apply_Physical_Damage(attack, damage_allowed, peer.Skin, peer.ShieldType,
        peer.HealthMax, peer.ShieldMax, peer.Health, peer.Shield) * peer.DamagePoints;
    peer.DefenseChanged |= peer.Health != previous_health || peer.Shield != previous_shield;
    if (check_special_damage && (peer.Health < previous_health || peer.Shield < previous_shield)) {
        Start_Special_Damage(peer, attack);
    }
    const bool fatal = peer.Health == 0;
    if (points != 0 || fatal) {
        Hits.push_back({player_id, team, attack.ShooterObject, points, peer.DeathPoints, fatal});
    }
    if (fatal) {
        peer.MoveAxes.Set(0, 0);
        peer.FireControls = 0;
        peer.MovementControls = 0;
        peer.InputRemaining = {};
        peer.ReloadRequested = false;
        Simulation.Set_Move_Input(player_id, peer.MoveAxes);
        Simulation.Set_Soldier_Solid(player_id, false);
    }
}

void HeadlessPlayerSession::Apply_Vehicle_Contact(std::size_t index, int player_id)
{
    const auto &vehicle = Vehicles[index];
    if (!Player_Types_Are_Enemies(vehicle.PlayerType, Simulation.Find_Soldier(player_id)->PlayerType)) {
        return;
    }
    const int driver = Simulation.Vehicle_State(index).Driver();
    const int owner = driver != 0 ? Peers.at(driver).SoldierObject : vehicle.ObjectId;
    // SoldierGameObj::Collision_Occurred applies warhead 1 at 10000 damage and a scale of 10000.
    Apply_Soldier_Damage(player_id, Peers.at(player_id), {owner, vehicle.PlayerType, 10000.0f * 10000.0f, 1});
}

void HeadlessPlayerSession::Start_Special_Damage(Peer &peer, const Offense &attack)
{
    if (!SpecialDamageRules) {
        return;
    }
    const auto found = SpecialDamageRules->find(attack.Warhead);
    if (found == SpecialDamageRules->end()) {
        return;
    }
    const auto &rule = found->second;
    if (peer.Skin < rule.ImmuneSkins.size() && rule.ImmuneSkins[peer.Skin]) {
        return;
    }
    if (peer.Health > 0 && (rule.Probability <= 0 ||
        (rule.Probability < 1 && std::uniform_real_distribution<float>(0, 1)(SpreadRandom) >= rule.Probability))) {
        return;
    }
    if (peer.SpecialDamage && peer.SpecialDamage->Rule->Mode == rule.Mode) {
        // A hit of the same mode renews the timer while preserving the original damager.
        peer.SpecialDamage->Remaining = rule.Duration;
    } else {
        peer.SpecialDamage = ActiveSpecialDamage{&rule, attack.ShooterObject, attack.Team, rule.Duration};
    }
}

void HeadlessPlayerSession::Advance_Special_Damage(double seconds)
{
    for (auto &[id, peer] : Peers) {
        if (!peer.Ready || !peer.SpecialDamage || peer.SpecialDamage->Remaining <= 0) {
            continue;
        }
        const auto state = *peer.SpecialDamage;
        const double active = std::min(seconds, state.Remaining);
        const double remaining = state.Remaining - active;
        peer.SpecialDamage->Remaining = remaining;
        if (state.Rule->PeriodicExplosion > 0 && std::floor(remaining) != std::floor(state.Remaining)) {
            const auto explosion = Explosions->find(state.Rule->PeriodicExplosion);
            if (explosion != Explosions->end()) {
                const auto position = peer.Vehicle ? Simulation.Vehicle_State(*peer.Vehicle).Transform.Get_Translation() :
                    Simulation.Find_Soldier(id)->Position + Vector3(0, 0, peer.BullseyeHeight);
                // Original clients play the effect themselves from the replicated damage mode.
                Apply_Blast(explosion->second, position, 0, PLAYERTYPE_NEUTRAL);
            }
        }
        const auto damage = static_cast<float>(active * state.Rule->DamagePerSecond);
        if (damage > 0 && !peer.Vehicle && peer.Health > 0) {
            Apply_Soldier_Damage(id, peer, {state.ShooterObject, state.ShooterTeam, damage, state.Rule->Warhead}, false);
        }
        if (peer.SpecialDamage->Remaining <= 0 && peer.Health > 0) {
            peer.SpecialDamage.reset();
            peer.DefenseChanged = true;
        }
    }
}

bool HeadlessPlayerSession::Apply_Charge_Damage(Charge &charge, const Offense &attack)
{
    const auto &def = charge.Definition;
    const float previous_health = charge.Health;
    const float previous_shield = charge.Shield;
    const double points = Apply_Physical_Damage(attack, FriendlyFire || charge.Team != attack.Team,
        def.Skin, def.ShieldType, def.HealthMax, def.ShieldMax, charge.Health, charge.Shield) * def.DamagePoints;
    const bool defused = charge.Health <= 0;
    if (points != 0 || defused) {
        Hits.push_back({0, charge.Team, attack.ShooterObject, points, def.DeathPoints, defused});
    }
    if (defused) {
        if (def.DefuseEffect != 0) {
            Send_Explosion(def.DefuseEffect, charge.Position, charge.OwnerObject);
        }
        Send_Map_Object_Deletion(charge.ObjectId);
    } else if (previous_health != charge.Health || previous_shield != charge.Shield) {
        for (const int recipient : MapViewers) {
            if (Connection.Get_Remote_Host(recipient)) {
                Send_Charge(charge, recipient, NetworkObjectClass::BIT_OCCASIONAL);
            }
        }
    }
    return defused;
}

std::vector<HeadlessPlayerSession::CombatHit> HeadlessPlayerSession::Take_Combat_Hits()
{
    return std::exchange(Hits, {});
}

void HeadlessPlayerSession::Advance_Bullets(float seconds)
{
    Bullets.erase(std::remove_if(Bullets.begin(), Bullets.end(), [&](Bullet &bullet) {
        const float travel = std::min(bullet.RemainingTravel, seconds * bullet.Speed);
        if (bullet.Homing) {
            Steer_Bullet(bullet, travel / bullet.Speed);
        }
        const auto end = bullet.Position + bullet.Direction * travel;
        if (Trace_Bullet(bullet, end)) {
            return true;
        }
        bullet.Position = end;
        bullet.RemainingTravel -= travel;
        if (bullet.RemainingTravel <= 0 && bullet.Homing && bullet.Homing->Definition.ExplodeOnExpiry) {
            Detonate_Bullet(bullet, end);
        }
        return bullet.RemainingTravel <= 0;
    }), Bullets.end());
}

void HeadlessPlayerSession::Throw_Charge(int owner, const Peer &peer,
    const HeadlessChargeDefinition &definition, unsigned mode)
{
    if (Charges.size() >= MaxActiveCharges) {
        return;
    }
    const auto &soldier = *Simulation.Find_Soldier(owner);
    if (definition.Trigger != HeadlessChargeTrigger::Timed) {
        const auto same_team_mine = [&](const auto &charge) {
            return charge.Team == soldier.PlayerType && charge.Definition.Trigger != HeadlessChargeTrigger::Timed;
        };
        if (std::count_if(Charges.begin(), Charges.end(), same_team_mine) >= TeamMineLimit) {
            const auto oldest = std::find_if(Charges.begin(), Charges.end(), same_team_mine);
            Send_Map_Object_Deletion(oldest->ObjectId);
            Charges.erase(oldest);
        }
    }
    const auto origin = soldier.Position + Vector3(0, 0, SoldierEyeHeight);
    auto direction = peer.Target - origin;
    if (direction.Length2() < 0.0001f) {
        direction.Set(peer.Forward.X, peer.Forward.Y, 0);
    }
    direction.Normalize();
    const float facing = std::atan2(peer.Forward.Y, peer.Forward.X);
    const auto &charge = Charges.emplace_back(Charge{Allocate_Network_Object(), owner, peer.SoldierObject,
        soldier.PlayerType, definition, origin, definition.ThrowSpeed * direction, facing,
        definition.TriggerTimes[mode], definition.TriggerRanges[mode], definition.Health, definition.Shield});
    for (const int recipient : MapViewers) {
        if (Connection.Get_Remote_Host(recipient)) {
            Send_Charge(charge, recipient, NetworkObjectClass::BIT_CREATION);
        }
    }
}

void HeadlessPlayerSession::Move_Charge(Charge &charge, float seconds, std::optional<std::size_t> owner_vehicle)
{
    const auto &collision = Simulation.Map_Collision();
    const float acceleration = -Gravity * charge.Definition.GravityScale;
    const auto end = charge.Position + seconds * charge.Velocity +
        Vector3(0, 0, 0.5f * acceleration * seconds * seconds);
    const auto surface = collision.Cast_Ray(charge.Position, end, COLLISION_TYPE_PROJECTILE, true);
    if (surface && surface->StartsInside) {
        charge.Position = end;
        charge.Velocity.Z += acceleration * seconds;
        return;
    }

    const LineSegClass ray(charge.Position, end);
    const float terrain_fraction = surface ? surface->Fraction : 1.0f;
    const auto target = Cast_Soldiers(ray, charge.OwnerObject, terrain_fraction);
    const float target_fraction = target ? target->Fraction : terrain_fraction;
    const auto vehicle = Cast_Vehicles(ray, target_fraction, owner_vehicle);
    if (!surface && !target && !vehicle) {
        charge.Position = end;
        charge.Velocity.Z += acceleration * seconds;
        return;
    }

    // ProjectileClass stops just short of the contact plane.
    ray.Compute_Point(0.99f * (vehicle ? vehicle->Fraction : target_fraction), &charge.Position);
    charge.Velocity.Set(0, 0, 0);
    charge.Stuck = true;
    if (vehicle) {
        const auto index = vehicle->Index;
        charge.AttachedVehicle = index;
        charge.AttachedObject = Vehicles[index].ObjectId;
        Matrix3D::Inverse_Transform_Vector(Simulation.Vehicle_State(index).Transform, charge.Position,
            &charge.AttachedOffset);
    } else if (target) {
        const auto &peer = Peers.at(target->PeerId);
        charge.AttachedPeer = target->PeerId;
        charge.AttachedObject = peer.SoldierObject;
        const auto delta = charge.Position - Simulation.Find_Soldier(target->PeerId)->Position;
        const auto &forward = peer.Forward;
        charge.AttachedOffset.Set(Vector2::Dot_Product(Vector2(delta.X, delta.Y), forward),
            Vector2::Dot_Product(Vector2(delta.X, delta.Y), Left_Of(forward)), delta.Z);
    } else {
        const auto building = collision.Building_For_Object(surface->ObjectIndex);
        if (building && *building < Buildings.size()) {
            charge.Building = building;
            charge.StuckMCT = collision.Level().Static_Objects()[surface->ObjectIndex].MCT;
        }
    }
}

bool HeadlessPlayerSession::Charge_Triggers(Charge &charge, const Peer &owner, double seconds) const
{
    const auto trigger = charge.Definition.Trigger;
    if (trigger == HeadlessChargeTrigger::Remote) {
        return owner.DetonateRemoteCharges;
    }
    charge.TriggerRemaining -= seconds;
    if (charge.TriggerRemaining > 0) {
        return false;
    }
    if (trigger == HeadlessChargeTrigger::Timed) {
        return true;
    }
    // A stalled frame checks the current positions once and retains the polling schedule.
    charge.TriggerRemaining = ProximityCheckInterval - std::fmod(-charge.TriggerRemaining, ProximityCheckInterval);
    const float range_squared = charge.TriggerRange * charge.TriggerRange;
    const auto is_nearby_enemy = [&](int team, const Vector3 &position) {
        return Player_Types_Are_Enemies(charge.Team, team) &&
            (position - charge.Position).Length2() <= range_squared;
    };
    if (std::any_of(Peers.begin(), Peers.end(), [&](const auto &entry) {
        const auto *soldier = Simulation.Find_Soldier(entry.first);
        return entry.second.Ready && !entry.second.Vehicle && soldier &&
            is_nearby_enemy(soldier->PlayerType, soldier->Position);
    })) {
        return true;
    }
    // The original scan includes vehicles and uses their current origin and team.
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        const auto &vehicle = Vehicles[index];
        if (vehicle.ObjectId != 0 &&
            is_nearby_enemy(vehicle.PlayerType, Simulation.Vehicle_State(index).Transform.Get_Translation())) {
            return true;
        }
    }
    return false;
}

void HeadlessPlayerSession::Advance_Charges(double seconds, float movement_seconds)
{
    const auto &bounds = Simulation.Map_Collision().Level().World_Bounds();
    const float world_floor = bounds.Center.Z - bounds.Extent.Z - 1;
    Charges.erase(std::remove_if(Charges.begin(), Charges.end(), [&](Charge &charge) {
        const auto owner = Peers.find(charge.OwnerPeer);
        const auto target = Peers.find(charge.AttachedPeer);
        const bool remote = charge.Definition.Trigger == HeadlessChargeTrigger::Remote;
        if (owner == Peers.end() || (remote && owner->second.SoldierObject != charge.OwnerObject) ||
            (charge.AttachedPeer != 0 &&
                (target == Peers.end() || target->second.SoldierObject != charge.AttachedObject)) ||
            (charge.AttachedVehicle && Vehicles[*charge.AttachedVehicle].ObjectId != charge.AttachedObject)) {
            Send_Map_Object_Deletion(charge.ObjectId);
            return true;
        }
        const bool was_stuck = charge.Stuck;
        const int previous_owner = charge.OwnerObject;
        charge.OwnerObject = owner->second.SoldierObject;
        if (!charge.Stuck) {
            const double flight_time = charge.Definition.Trigger == HeadlessChargeTrigger::Timed ?
                std::min<double>(movement_seconds, charge.TriggerRemaining) : movement_seconds;
            Move_Charge(charge, static_cast<float>(flight_time), owner->second.Vehicle);
            if (charge.Position.Z < world_floor) {
                Send_Map_Object_Deletion(charge.ObjectId);
                return true;
            }
        } else if (charge.AttachedPeer != 0) {
            const auto &forward = target->second.Forward;
            const auto xy = charge.AttachedOffset.X * forward + charge.AttachedOffset.Y * Left_Of(forward);
            charge.Position = Simulation.Find_Soldier(charge.AttachedPeer)->Position +
                Vector3(xy.X, xy.Y, charge.AttachedOffset.Z);
        }
        if (Charge_Triggers(charge, owner->second, seconds)) {
            Detonate_Charge(charge);
            Send_Map_Object_Deletion(charge.ObjectId);
            return true;
        }
        if (charge.Stuck != was_stuck || charge.OwnerObject != previous_owner) {
            for (const int recipient : MapViewers) {
                if (Connection.Get_Remote_Host(recipient)) {
                    Send_Charge(charge, recipient, NetworkObjectClass::BIT_RARE);
                }
            }
        }
        return false;
    }), Charges.end());
    for (auto &[id, peer] : Peers) {
        peer.DetonateRemoteCharges = false;
    }
}

void HeadlessPlayerSession::Update_Vehicle_Charges()
{
    Charges.erase(std::remove_if(Charges.begin(), Charges.end(), [&](Charge &charge) {
        if (!charge.AttachedVehicle) {
            return false;
        }
        const auto index = *charge.AttachedVehicle;
        if (Vehicles[index].ObjectId != charge.AttachedObject) {
            // The original discards attachments when the host disappears.
            Send_Map_Object_Deletion(charge.ObjectId);
            return true;
        }
        charge.Position = Simulation.Vehicle_State(index).Transform * charge.AttachedOffset;
        return false;
    }), Charges.end());
}

void HeadlessPlayerSession::Send_Explosion(int definition, const Vector3 &position, int owner)
{
    cPacket event;
    event.Add(Allocate_Network_Object());
    event.Add(static_cast<BYTE>(NetworkObjectClass::BIT_CREATION));
    event.Add(true);
    event.Add(NETCLASSID_SCEXPLOSIONEVENT);
    event.Add(definition);
    Write_Position(event, position);
    event.Add(owner);
    for (const int recipient : MapViewers) {
        if (Connection.Get_Remote_Host(recipient) && Peers.at(recipient).Ready) {
            Connection.Send_Packet_To_Individual(event, recipient, SEND_RELIABLE);
        }
    }
}

void HeadlessPlayerSession::Detonate_Charge(const Charge &charge)
{
    const auto &blast = charge.Definition.Explosion;
    Send_Explosion(blast.Id, charge.Position, charge.OwnerObject);
    Apply_Blast(blast, charge.Position, charge.OwnerObject, charge.Team, charge.AttachedObject);
    if (charge.Building) {
        Apply_Building_Damage(*charge.Building, charge.StuckMCT,
            {charge.OwnerObject, charge.Team, blast.Damage, blast.Warhead});
    }
}

void HeadlessPlayerSession::Apply_Blast(const HeadlessExplosionDefinition &blast, const Vector3 &position, int owner,
    int team, int forced_victim, const std::vector<int> &ejected_soldiers)
{
    if (blast.Radius <= 0 || !std::isfinite(blast.Radius) || !std::isfinite(blast.Damage)) {
        return;
    }
    const auto &collision = Simulation.Map_Collision();
    const auto damage_at = [&](const Vector3 &bullseye) {
        const float distance = (bullseye - position).Length();
        if (distance > blast.Radius) {
            return 0.0f;
        }
        float damage = blast.Scaled ? blast.Damage * (1.0f - distance / blast.Radius) : blast.Damage;
        const auto cover = collision.Cast_Ray(bullseye, position, COLLISION_TYPE_PROJECTILE);
        if (cover && cover->Fraction < 1.0f - 0.00001f) {
            damage *= 0.25f;
        }
        return damage;
    };
    for (auto &[id, peer] : Peers) {
        if (!peer.Ready || peer.Health <= 0 || peer.Vehicle ||
            std::find(ejected_soldiers.begin(), ejected_soldiers.end(), peer.SoldierObject) != ejected_soldiers.end()) {
            continue;
        }
        const auto &soldier = *Simulation.Find_Soldier(id);
        const auto bullseye = soldier.Position + Vector3(0, 0, peer.BullseyeHeight);
        const float damage = peer.SoldierObject == forced_victim ? blast.Damage : damage_at(bullseye);
        if (damage != 0) {
            Apply_Soldier_Damage(id, peer, {owner, team, damage, blast.Warhead});
        }
    }
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        if (Vehicles[index].ObjectId == 0) {
            continue;
        }
        const float damage = Vehicles[index].ObjectId == forced_victim ? blast.Damage :
            damage_at(Simulation.Vehicle_State(index).Transform.Get_Translation());
        if (damage != 0) {
            Apply_Vehicle_Damage(index, {owner, team, damage, blast.Warhead});
        }
    }
}

void HeadlessPlayerSession::Detonate_Destroyed_Vehicles()
{
    // A blast can destroy more vehicles. Process those explosions without recursive damage calls.
    for (std::size_t index = 0; index < VehicleExplosions.size(); ++index) {
        const auto event = std::move(VehicleExplosions[index]);
        Send_Explosion(event.Definition, event.Position, event.ShooterObject);
        if (const auto blast = Explosions->find(event.Definition); blast != Explosions->end()) {
            Apply_Blast(blast->second, event.Position, event.ShooterObject, event.Team, 0, event.EjectedSoldiers);
        }
    }
    VehicleExplosions.clear();
}

void HeadlessPlayerSession::Send_Charge(const Charge &charge, int recipient, BYTE dirty)
{
    cPacket packet;
    packet.Add(charge.ObjectId);
    packet.Add(dirty);
    packet.Add(false);
    if (dirty == NetworkObjectClass::BIT_CREATION) {
        packet.Add(NETCLASSID_GAMEOBJ);
        packet.Add(charge.Definition.ObjectPreset);
        Write_Position(packet, charge.Position);
        packet.Add(charge.Facing);
    }
    if ((dirty & NetworkObjectClass::BIT_RARE) == NetworkObjectClass::BIT_RARE) {
        Write_Charge_Rare(packet, charge);
    }
    Write_Defense(packet, charge.Health, charge.Shield, charge.Definition.ShieldType);
    Connection.Send_Packet_To_Individual(packet, recipient, SEND_RELIABLE);
}

void HeadlessPlayerSession::Write_Charge_Rare(cPacket &packet, const Charge &charge)
{
    packet.Add_Terminated_String(charge.Definition.Model.c_str(), true); // PhysicalGameObj::Export_Rare.
    packet.Add_Terminated_String("", true); // Animation.
    packet.Add(0); // Current frame.
    packet.Add(0); // Target frame.
    packet.Add(3); // ANIM_MODE_TARGET.
    packet.Add(0); // Host object.
    packet.Add(0); // Host bone.
    packet.Add(charge.Team);
    packet.Add(false); // HUD poke indicator.
    packet.Add(charge.Definition.AmmoPreset);
    packet.Add(charge.OwnerObject);
    const auto write_velocity = [&](const Vector3 &value) {
        for (int axis = 0; axis < 3; ++axis) {
            ULONG code;
            VelocityEncoder.Scale(value[axis], code);
            packet.Add_Bits(code, VelocityEncoder.Get_Bit_Precision());
        }
    };
    write_velocity(charge.Velocity);
    packet.Add(charge.Stuck);
    if (charge.Stuck) {
        Write_Position(packet, charge.Position);
        packet.Add(charge.StuckMCT);
        packet.Add(charge.AttachedObject != 0);
        packet.Add(charge.Building ? Buildings[*charge.Building].ObjectId : charge.AttachedObject);
        if (charge.AttachedObject != 0) {
            write_velocity(charge.AttachedOffset);
            packet.Add(0); // Attach to the host model's root.
        }
        packet.Add(false); // No animated static object attachment.
    }
}

void HeadlessPlayerSession::Select_Weapon(Peer &peer, ULONG controls)
{
    const auto slots = static_cast<int>(peer.Weapons.size()) + 1;
    const auto select = [&](int direction, int key) {
        for (int step = 1; step < slots; ++step) {
            const int slot = (peer.WeaponSlot + direction * step + slots) % slots;
            if (slot != 0) {
                const float number = peer.Weapons[slot - 1].KeyNumber;
                if (key < 0 || (number > -1 && number < 10 && static_cast<int>(number) == key)) {
                    peer.WeaponSlot = slot;
                    return;
                }
            }
        }
    };
    const auto pressed = [controls](int button) { return (controls & (1u << button)) != 0; };
    if (pressed(ControlClass::BOOLEAN_WEAPON_NEXT)) {
        select(1, -1);
    }
    if (pressed(ControlClass::BOOLEAN_WEAPON_PREV)) {
        select(-1, -1);
    }
    if (pressed(ControlClass::BOOLEAN_SELECT_NO_WEAPON)) {
        peer.WeaponSlot = 0;
    }
    for (int key = 0; key <= 9; ++key) {
        if (pressed(ControlClass::BOOLEAN_SELECT_WEAPON_0 + key)) {
            select(1, key);
        }
    }
}

bool HeadlessPlayerSession::Client_Owns_Object_Id(int peer_id, int object_id)
{
    if (peer_id <= SERVER_RHOST_ID || peer_id > cConnection::MAX_PEER_ID) {
        return false;
    }
    const auto first = ClientObjectBase + (peer_id - 1) * ClientObjectCount;
    return object_id >= first && object_id < first + ClientObjectCount;
}

void HeadlessPlayerSession::Advance(HeadlessSimulation::Clock::duration elapsed)
{
    using Duration = HeadlessSimulation::Clock::duration;
    if (elapsed <= Duration::zero()) {
        return;
    }
    const auto weapon_elapsed = std::min(elapsed, std::chrono::duration_cast<Duration>(100ms));
    const float movement_seconds = std::chrono::duration<float>(weapon_elapsed).count();
    Advance_Special_Damage(std::chrono::duration<double>(elapsed).count());
    Advance_Bullets(movement_seconds);
    Advance_Charges(std::chrono::duration<double>(elapsed).count(), movement_seconds);
    for (std::size_t index = 0; index < Vehicles.size(); ++index) {
        Advance_Vehicle_Weapon(index, weapon_elapsed);
    }
    for (auto &[id, peer] : Peers) {
        if (peer.Ready && peer.Health > 0 && !peer.Vehicle) {
            const auto held = std::min(weapon_elapsed, peer.InputRemaining);
            const bool reload = std::exchange(peer.ReloadRequested, false);
            Advance_Weapon(id, peer, std::chrono::duration<float>(held).count(), peer.FireControls, reload);
            Advance_Weapon(id, peer, std::chrono::duration<float>(weapon_elapsed - held).count(), 0, false);
        }
        if (peer.InputRemaining > Duration::zero()) {
            peer.InputRemaining -= std::min(elapsed, peer.InputRemaining);
            if (peer.InputRemaining == Duration::zero()) {
                peer.MoveAxes.Set(0, 0);
                peer.FireControls = 0;
                peer.MovementControls = 0;
                peer.ReloadRequested = false;
                if (!peer.Vehicle) {
                    Simulation.Set_Move_Input(id, peer.MoveAxes);
                } else if (Simulation.Vehicle_State(*peer.Vehicle).Driver() == id) {
                    Simulation.Set_Vehicle_Input(*peer.Vehicle, Vector3(0, 0, 0));
                }
            }
        }
    }
    Detonate_Destroyed_Vehicles();
    Simulation.Advance(elapsed, [this](std::size_t vehicle, int soldier) { Apply_Vehicle_Contact(vehicle, soldier); });
    Update_Vehicle_Charges();
    Publish_Buildings();
    PublishElapsed += std::min(elapsed, std::chrono::duration_cast<Duration>(PublishInterval));
    if (PublishElapsed >= PublishInterval) {
        PublishElapsed -= PublishInterval;
        for (std::size_t index = 0; index < Vehicles.size(); ++index) {
            auto &vehicle = Vehicles[index];
            if (vehicle.ObjectId == 0) {
                continue;
            }
            const auto &state = Simulation.Vehicle_State(index);
            if (std::exchange(vehicle.DefenseChanged, false)) {
                Broadcast_Vehicle(index, NetworkObjectClass::BIT_OCCASIONAL);
            }
            const bool unpiloted_motion = state.Falling || state.GroundMotion;
            const bool moved_on_ground = std::exchange(vehicle.GroundMotionRevision, state.GroundMotionRevision) !=
                state.GroundMotionRevision;
            vehicle.PublishRest |= unpiloted_motion;
            if (state.Driver() != 0 || unpiloted_motion || vehicle.Defense ||
                (vehicle.Weapon && Vehicle_Gunner(index) != 0)) {
                Broadcast_Vehicle(index, NetworkObjectClass::BIT_FREQUENT);
            } else if (std::exchange(vehicle.PublishRest, false) || moved_on_ground) {
                // Finish the unreliable motion stream as well as reliably publishing the parked pose.
                Broadcast_Vehicle(index, NetworkObjectClass::BIT_FREQUENT);
                Broadcast_Vehicle(index, NetworkObjectClass::BIT_RARE);
            }
        }
        for (auto &[id, peer] : Peers) {
            Publish_Player(id, peer);
        }
    }
}

void HeadlessPlayerSession::Write_Defense(cPacket &packet, float health, float shield, unsigned shield_type)
{
    packet.Add(health == 0);
    ULONG code;
    VitalsEncoder.Scale(std::lround(health), code);
    packet.Add_Bits(code, VitalsEncoder.Get_Bit_Precision());
    VitalsEncoder.Scale(std::lround(shield), code);
    packet.Add_Bits(code, VitalsEncoder.Get_Bit_Precision());
    ArmorEncoder.Scale(shield_type, code);
    packet.Add_Bits(code, ArmorEncoder.Get_Bit_Precision());
}

void HeadlessPlayerSession::Write_Occasional(cPacket &packet, const Peer &peer)
{
    Write_Defense(packet, peer.Health, peer.Shield, peer.ShieldType);
    packet.Add(static_cast<int>(peer.Weapons.size()));
    for (const auto &weapon : peer.Weapons) {
        packet.Add(weapon.DefinitionId);
        packet.Add(weapon.Total_Rounds());
    }
}

void HeadlessPlayerSession::Send_Vehicle(std::size_t index, int recipient, BYTE dirty)
{
    const auto &vehicle = Vehicles[index];
    const auto &definition = Simulation.Map_Collision().Level().Vehicles()[index];
    const auto &state = Simulation.Vehicle_State(index);
    const auto position = state.Transform.Get_Translation();
    cPacket packet;
    packet.Add(vehicle.ObjectId);
    packet.Add(dirty);
    packet.Add(false);
    if (dirty == NetworkObjectClass::BIT_CREATION) {
        packet.Add(NETCLASSID_GAMEOBJ);
        packet.Add(definition.DefinitionId);
        Write_Position(packet, position);
        packet.Add(state.Transform.Get_Z_Rotation());
        packet.Add(ServerControlOwner);
        packet.Add(0); // VehicleGameObj lock owner.
    }
    const auto *driver = state.Driver() != 0 ? &Peers.at(state.Driver()) : nullptr;
    if ((dirty & NetworkObjectClass::BIT_RARE) == NetworkObjectClass::BIT_RARE) {
        packet.Add_Terminated_String(definition.Model.c_str(), true);
        packet.Add_Terminated_String("", true); // Animation.
        packet.Add(0); // Current frame.
        packet.Add(0); // Target frame.
        packet.Add(3); // ANIM_MODE_TARGET.
        packet.Add(0); // Host object.
        packet.Add(0); // Host bone.
        packet.Add(vehicle.PlayerType);
        packet.Add(false); // HUD poke indicator.
        packet.Add(definition.ParentBuilding && definition.Role != HeadlessLevel::BuildingWeapon::GuardGun);
        for (const int occupant : state.Seats) {
            packet.Add(occupant != 0 ? Peers.at(occupant).SoldierObject : -1);
        }
        packet.Add(false); // Vehicle delivered by a factory.
    }
    if ((dirty & NetworkObjectClass::BIT_OCCASIONAL) == NetworkObjectClass::BIT_OCCASIONAL) {
        Write_Defense(packet, vehicle.Health, vehicle.Shield, vehicle.ShieldType);
    }
    packet.Add(vehicle.Weapon ? vehicle.Weapon->Total_Rounds() : 0);
    if (definition.UsesVehiclePhysics) {
        packet.Add(driver != nullptr);
        Write_Position(packet, position);
        const auto rotation = Build_Quaternion(state.Transform);
        const auto write_scaled = [&](cEncoderTypeEntry &encoder, float component) {
            ULONG bits;
            encoder.Scale(component, bits);
            packet.Add_Bits(bits, encoder.Get_Bit_Precision());
        };
        for (int axis = 0; axis < 4; ++axis) {
            write_scaled(VehicleRotationEncoder, rotation[axis]);
        }
        for (int axis = 0; axis < 3; ++axis) {
            write_scaled(VelocityEncoder, state.Velocity[axis]);
        }
        for (int axis = 0; axis < 3; ++axis) {
            write_scaled(VehicleAngularVelocityEncoder, state.AngularVelocity[axis]);
        }
    }
    packet.Add(vehicle.DriverIsGunner);
    const int gunner_id = Vehicle_Gunner(index);
    const auto *gunner = gunner_id != 0 ? &Peers.at(gunner_id) : nullptr;
    auto triggers = Vehicle_Triggers(vehicle, gunner);
    if (vehicle.Defense && vehicle.Defense->ReplicateBeamRemaining > 0) {
        triggers |= FirePrimary;
    }
    Write_Smart_Frequent(packet, vehicle.Target, triggers, state.Input, state.Steering);
    Connection.Send_Packet_To_Individual(packet, recipient,
        dirty == NetworkObjectClass::BIT_FREQUENT ? SEND_UNRELIABLE : SEND_RELIABLE);
}

void HeadlessPlayerSession::Send_Building(std::size_t index, int recipient, BYTE dirty)
{
    const auto &building = Buildings[index];
    const auto &def = Simulation.Map_Collision().Level().Buildings()[index];
    cPacket packet;
    packet.Add(building.ObjectId);
    packet.Add(dirty);
    packet.Add(false);
    ULONG code;
    if (dirty == NetworkObjectClass::BIT_CREATION) {
        packet.Add(NETCLASSID_GAMEOBJ);
        packet.Add(def.DefinitionId);
        Write_Position(packet, def.Position);
        Write_Position(packet, def.CollectionCenter);
        BuildingRadiusEncoder.Scale(def.CollectionRadius, code);
        packet.Add_Bits(code, BuildingRadiusEncoder.Get_Bit_Precision());
    }
    if ((dirty & NetworkObjectClass::BIT_RARE) == NetworkObjectClass::BIT_RARE) {
        packet.Add(building.Health == 0);
        packet.Add(building.Powered);
        BuildingStateEncoder.Scale(building.State, code);
        packet.Add_Bits(code, BuildingStateEncoder.Get_Bit_Precision());
    }
    Write_Defense(packet, building.Health, def.Shield, building.ShieldType);
    Connection.Send_Packet_To_Individual(packet, recipient, SEND_RELIABLE);
}

void HeadlessPlayerSession::Update_Building_Power(int team)
{
    const auto &definitions = Simulation.Map_Collision().Level().Buildings();
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        if (definitions[index].PlayerType == team && definitions[index].FactoryId == CHUNKID_GAME_OBJECT_POWERPLANT &&
            Buildings[index].Health > 0) {
            return; // A surviving power plant keeps the base powered.
        }
    }
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        auto &building = Buildings[index];
        if (definitions[index].PlayerType == team && building.Powered) {
            building.Powered = false;
            building.Changed = true;
        }
    }
}

void HeadlessPlayerSession::Set_Obelisk_Charge(std::size_t index, bool charging)
{
    auto &building = Buildings[index];
    if (!building.ChargeEffect || std::exchange(building.Charging, charging) == charging) {
        return;
    }
    for (const int recipient : MapViewers) {
        if (Connection.Get_Remote_Host(recipient) && Peers.at(recipient).Ready) {
            Send_Obelisk_Charge(index, recipient, NetworkObjectClass::BIT_RARE);
        }
    }
}

void HeadlessPlayerSession::Send_Obelisk_Charge(std::size_t index, int recipient, BYTE dirty)
{
    const auto &building = Buildings[index];
    const auto &def = Simulation.Map_Collision().Level().Buildings()[index];
    cPacket packet;
    packet.Add(building.ChargeEffect);
    packet.Add(dirty);
    packet.Add(false);
    if (dirty == NetworkObjectClass::BIT_CREATION) {
        packet.Add(NETCLASSID_GAMEOBJ);
        packet.Add(81960139); // Obelisk Effect (SimpleGameObj).
        Write_Position(packet, def.Position + Vector3(0, 0, 45));
        packet.Add(0.0f);
    }
    packet.Add_Terminated_String("OBL_POWERUP", true);
    packet.Add_Terminated_String("OBL_POWERUP.OBL_POWERUP", true);
    packet.Add(building.Charging ? 1 : 0);
    packet.Add(0); // Target frame.
    packet.Add(2); // ANIM_MODE_STOP.
    packet.Add(0); // Host object.
    packet.Add(0); // Host bone.
    packet.Add(PLAYERTYPE_NEUTRAL);
    packet.Add(false); // HUD poke indicator.
    Write_Defense(packet, 500, 0, Headless_Armor_Index(*Armor, 1));
    packet.Add(false); // Not attached to a host bone.
    Connection.Send_Packet_To_Individual(packet, recipient, SEND_RELIABLE);
}

void HeadlessPlayerSession::Publish_Buildings()
{
    const auto &definitions = Simulation.Map_Collision().Level().Buildings();
    for (std::size_t index = 0; index < Buildings.size(); ++index) {
        auto &building = Buildings[index];
        if (!building.Changed) {
            continue;
        }
        const int old = building.State;
        building.State = Building_State(definitions[index], building.Health, building.Powered);
        for (const int recipient : MapViewers) {
            if (Connection.Get_Remote_Host(recipient)) {
                Send_Building(index, recipient, NetworkObjectClass::BIT_OCCASIONAL);
                if (building.State != old) {
                    Send_Building(index, recipient, NetworkObjectClass::BIT_RARE);
                }
            }
        }
        building.Changed = false;
    }
}

void HeadlessPlayerSession::Write_Position(cPacket &packet, const Vector3 &position)
{
    for (std::size_t axis = 0; axis < PositionEncoders.size(); ++axis) {
        auto &encoder = PositionEncoders[axis];
        ULONG encoded;
        encoder.Scale(position[axis], encoded);
        packet.Add_Bits(encoded, encoder.Get_Bit_Precision());
    }
}

void HeadlessPlayerSession::Write_Frequent(cPacket &packet, int peer_id, const Peer &peer)
{
    const auto &soldier = *Simulation.Find_Soldier(peer_id);
    packet.Add(peer.Vehicle.has_value());
    if (peer.Vehicle) {
        const auto index = *peer.Vehicle;
        const auto &vehicle = Simulation.Vehicle_State(index);
        const ULONG triggers = Vehicle_Triggers(Vehicles[index], Vehicle_Gunner(index) == peer_id ? &peer : nullptr);
        if (vehicle.Driver() == peer_id) {
            Write_Smart_Frequent(packet, peer.Target, triggers, vehicle.Input, vehicle.Steering);
        } else {
            Write_Smart_Frequent(packet, peer.Target, triggers, Vector3(0, 0, 0));
        }
        return;
    }
    packet.Add(peer.WeaponSlot != 0);
    ULONG fire_controls = 0;
    if (peer.WeaponSlot != 0) {
        const auto &weapon = peer.Weapons[peer.WeaponSlot - 1];
        packet.Add(weapon.DefinitionId);
        packet.Add(weapon.Total_Rounds());
        if (weapon.PrimaryFire) { fire_controls |= peer.FireControls & FirePrimary; }
        if (weapon.SecondaryFire) { fire_controls |= peer.FireControls & FireSecondary; }
    }
    Write_Position(packet, soldier.Position);
    const bool dead = peer.Health == 0;
    const auto state = dead ? HumanStateClass::DEATH :
        (soldier.Grounded ? HumanStateClass::UPRIGHT : HumanStateClass::AIRBORNE);
    packet.Add_Bits(state, HumanStateBits);
    const auto left = Left_Of(peer.Forward);
    const float forward_speed = soldier.Velocity.X * peer.Forward.X + soldier.Velocity.Y * peer.Forward.Y;
    const float left_speed = soldier.Velocity.X * left.X + soldier.Velocity.Y * left.Y;
    ULONG stance = 0;
    if (forward_speed > 0.01f) { stance |= HumanStateClass::SUB_STATE_FORWARD; }
    if (forward_speed < -0.01f) { stance |= HumanStateClass::SUB_STATE_BACKWARD; }
    if (left_speed > 0.01f) { stance |= HumanStateClass::SUB_STATE_LEFT; }
    if (left_speed < -0.01f) { stance |= HumanStateClass::SUB_STATE_RIGHT; }
    packet.Add_Bits(dead ? HumanStateClass::TORSO_FROM_FRONT : stance, HumanSubStateBits);
    if (state == HumanStateClass::AIRBORNE) {
        packet.Add(soldier.Velocity.X);
        packet.Add(soldier.Velocity.Y);
        packet.Add(soldier.Velocity.Z);
    }
    packet.Add(peer.SpecialDamage.has_value());
    if (peer.SpecialDamage) {
        packet.Add(static_cast<int>(peer.SpecialDamage->Rule->Mode));
    }
    Write_Smart_Frequent(packet, peer.Target, fire_controls | peer.MovementControls,
        Vector3(peer.MoveAxes.X, peer.MoveAxes.Y, 0));
}

void HeadlessPlayerSession::Write_Smart_Frequent(cPacket &packet, const Vector3 &target, ULONG controls,
    const Vector3 &move, float turn)
{
    packet.Add(false); // Attached to a host bone.
    Write_Position(packet, target);
    packet.Add_Bits(controls, ControlClass::NUM_BOOLEAN_CONTINUOUS);
    const float analog[] = {move.X, move.Y, move.Z, turn};
    for (const auto value : analog) {
        ULONG bits;
        AnalogEncoder.Scale(value, bits);
        packet.Add_Bits(bits, AnalogEncoder.Get_Bit_Precision());
    }
}

void HeadlessPlayerSession::Publish_Player(int peer_id, Peer &peer)
{
    if (!peer.Ready) {
        return;
    }
    cPacket packet;
    packet.Add(peer.SoldierObject);
    packet.Add(static_cast<BYTE>(peer.DefenseChanged ? NetworkObjectClass::BIT_OCCASIONAL : NetworkObjectClass::BIT_FREQUENT));
    packet.Add(false);
    if (peer.DefenseChanged) {
        Write_Occasional(packet, peer);
    }
    Write_Frequent(packet, peer_id, peer);
    for (const int recipient : peer.Viewers) {
        const auto viewer = Peers.find(recipient);
        if (viewer != Peers.end() && viewer->second.Ready && Connection.Get_Remote_Host(recipient)) {
            Connection.Send_Packet_To_Individual(packet, recipient, peer.DefenseChanged ? SEND_RELIABLE : SEND_UNRELIABLE);
        }
    }
    peer.DefenseChanged = false;
}
