// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef HEADLESS_PLAYER_SESSION_H
#define HEADLESS_PLAYER_SESSION_H

#include <array>
#include <map>
#include <random>
#include <set>
#include <vector>

#include "encodertypeentry.h"
#include "headless_join_data.h"
#include "headless_simulation.h"

class cConnection;
class cPacket;
class LineSegClass;

class HeadlessPlayerSession {
public:
    struct CombatHit {
        int VictimPeer;
        int VictimTeam;
        int ShooterSoldier; // Network ID of the soldier or autonomous weapon.
        double DamagePoints;
        float DeathPoints;
        bool Fatal;
        bool Building = false;
    };

    HeadlessPlayerSession(const HeadlessCollision &collision, cConnection &connection);
    static void Validate_Map(const HeadlessCollision &collision);

    // The joining client must know the soldier's network object before the first update.
    bool Attach_Player(int peer_id, int player_type, int soldier_object_id, const HeadlessSoldierPreset &preset);
    void Introduce_Soldier(int owner_id, int recipient, const HeadlessSoldierPreset &preset);
    int Allocate_Network_Object() { return NextObject--; }
    void Initialize_Map_Objects();
    void Introduce_Map_Objects(int recipient);
    bool Base_Is_Destroyed(int team) const;
    void End_Combat();
    void Set_Combat_Rules(const HeadlessJoinData &data, bool friendly_fire, bool repair_buildings);
    void Set_Player_Loading(int peer_id, bool loading);
    bool Soldier_Is_Dead(int peer_id) const;
    void Remove_Soldier(int peer_id);
    void Remove_Player(int peer_id);
    void Reset_Map(const HeadlessCollision &collision);
    void Receive_Control(cPacket &packet, int peer_id);
    void Advance(HeadlessSimulation::Clock::duration elapsed);
    std::vector<CombatHit> Take_Combat_Hits();
    static bool Client_Owns_Object_Id(int peer_id, int object_id);

private:
    static constexpr float WeaponSwitchSeconds = 1.0f; // WeaponClass::Select uses two half-second switch states.
    enum class WeaponState { Switching, Ready, Charging, Firing, Reloading };
    enum class VehicleExit { Requested, Forced, Destroyed };

    struct WeaponCycle {
        WeaponState State;
        float Remaining = 0;
        int BurstShots = 0;
        float BurstRemaining = 0;

        void Transition(WeaponState state, float remaining = 0)
        {
            State = state;
            Remaining = remaining;
        }
    };

    struct ActiveSpecialDamage {
        const HeadlessSpecialDamageRule *Rule;
        int ShooterObject;
        int ShooterTeam;
        double Remaining;
    };

    struct Peer {
        int SoldierObject;
        Vector2 Forward;
        Vector3 Target;
        int ControlObject = 0;
        Vector2 MoveAxes{0, 0};
        HeadlessSimulation::Clock::duration InputRemaining{};
        std::set<int> Viewers;
        bool Ready = true;
        std::vector<HeadlessSpawnWeapon> Weapons;
        int WeaponSlot = 0; // Slot zero is holstered, as in WeaponBagClass.
        ULONG FireControls = 0;
        ULONG MovementControls = 0;
        bool ReloadRequested = false;
        bool DetonateRemoteCharges = false;
        WeaponCycle WeaponAction{WeaponState::Switching, WeaponSwitchSeconds};
        float Health = 0;
        float Shield = 0;
        float HealthMax = 0;
        float ShieldMax = 0;
        unsigned Skin = 0;
        unsigned ShieldType = 0;
        float DamagePoints = 0;
        float DeathPoints = 0;
        float BullseyeHeight = 0;
        bool DefenseChanged = false;
        std::optional<std::size_t> Vehicle;
        Vector3 VehicleExit{0, 0, 0};
        std::optional<ActiveSpecialDamage> SpecialDamage;
    };

    struct Offense {
        int ShooterObject;
        int Team;
        float Damage;
        unsigned Warhead;
    };

    struct HomingFlight {
        HeadlessHomingDefinition Definition;
        Vector3 Target;
        int TargetObject = 0;
        int TargetPeer = 0;
        std::optional<std::size_t> TargetVehicle;
        Vector3 Error{0, 0, 0};
        float ErrorRemaining = 0;
    };

    struct Bullet {
        Offense Attack;
        Vector3 Position;
        Vector3 Direction;
        float Speed;
        float RemainingTravel;
        std::optional<std::size_t> FiringVehicle;
        int Explosion = 0;
        std::optional<HomingFlight> Homing;
        int SoftHitsRemaining = 1;
        std::vector<int> PiercedObjects;
    };

    struct SoldierIntersection {
        int PeerId;
        float Fraction;
    };

    struct VehicleIntersection {
        std::size_t Index;
        float Fraction;
    };

    struct Charge {
        int ObjectId;
        int OwnerPeer;
        int OwnerObject;
        int Team;
        HeadlessChargeDefinition Definition;
        Vector3 Position;
        Vector3 Velocity;
        float Facing;
        double TriggerRemaining;
        float TriggerRange;
        float Health;
        float Shield;
        bool Stuck = false;
        std::optional<std::size_t> Building;
        bool StuckMCT = false;
        int AttachedPeer = 0;
        std::optional<std::size_t> AttachedVehicle;
        int AttachedObject = 0;
        Vector3 AttachedOffset{0, 0, 0};
    };

    struct BuildingState {
        int ObjectId = 0;
        float Health = 0;
        unsigned Skin = 0;
        unsigned ShieldType = 0;
        int State = -1;
        bool Changed = false;
        bool Powered = true;
        std::optional<std::size_t> MissileLauncher;
        int ChargeEffect = 0;
        bool Charging = false;
    };

    struct DefenseTarget {
        int ObjectId;
        int PeerId = 0;
        std::optional<std::size_t> Vehicle;
    };

    struct StationaryDefenseState {
        std::optional<DefenseTarget> Target;
        float ScanRemaining = 0;
        float AttackRemaining = 0;
        float IdleRemaining = 10;
        bool Firing = false;
        float WarmupRemaining = 0;
        float ReplicateBeamRemaining = 0;
    };

    struct VehicleState {
        int ObjectId;
        int PlayerType;
        float Health;
        float Shield;
        unsigned Skin;
        unsigned ShieldType;
        bool DefenseChanged = false;
        bool PublishRest = false;
        std::uint64_t GroundMotionRevision = 0;
        std::optional<HeadlessSpawnWeapon> Weapon;
        WeaponCycle WeaponAction{WeaponState::Ready};
        bool DriverIsGunner = false;
        unsigned ShotsFired = 0;
        HeadlessCollision::VehicleWeaponMount::Angles Aim;
        Vector3 Target{0, 0, 0};
        std::optional<StationaryDefenseState> Defense;
    };

    struct VehicleExplosion {
        int Definition;
        Vector3 Position;
        int ShooterObject;
        int Team;
        std::vector<int> EjectedSoldiers;
    };

    bool Read_Control(cPacket &packet, int peer_id, Peer &peer);
    bool Use_Vehicle(int peer_id, Peer &peer);
    bool Release_Occupant(int peer_id, Peer &peer, VehicleExit reason = VehicleExit::Forced);
    void Broadcast_Vehicle(std::size_t index, BYTE dirty);
    void Send_Vehicle(std::size_t index, int recipient, BYTE dirty);
    static void Clear_Soldier(Peer &peer);
    static void Select_Weapon(Peer &peer, ULONG controls);
    void Advance_Weapon(int player_id, Peer &peer, float seconds, ULONG fire_controls, bool reload);
    template<class Fire>
    void Advance_Weapon(HeadlessSpawnWeapon &weapon, WeaponCycle &cycle, float seconds,
        ULONG fire_controls, bool reload, Fire fire);
    int Vehicle_Gunner(std::size_t index) const;
    static ULONG Vehicle_Triggers(const VehicleState &vehicle, const Peer *gunner);
    void Advance_Vehicle_Weapon(std::size_t index, HeadlessSimulation::Clock::duration elapsed);
    void Advance_Stationary_Defense(std::size_t index, float seconds);
    void Advance_Building_Weapon(std::size_t index, float seconds);
    std::optional<DefenseTarget> Find_Defense_Target(std::size_t index,
        std::optional<std::size_t> missile_launcher = std::nullopt) const;
    std::optional<Vector3> Defense_Bullseye(const DefenseTarget &target, int team) const;
    bool Defense_Line_Clear(std::size_t index, const DefenseTarget &candidate,
        const Vector3 &origin, const Vector3 &target) const;
    void Fire_Vehicle_Bullet(std::size_t index, int shooter, const Vector3 &aim, const HeadlessBulletDefinition &definition,
        bool primary);
    void Fire_Bullet(int shooter, int team, const Vector3 &aim, const Vector3 &start, Vector3 direction,
        const HeadlessBulletDefinition &definition, std::optional<std::size_t> vehicle = std::nullopt);
    HomingFlight Acquire_Homing_Target(const Bullet &bullet, const HeadlessHomingDefinition &definition,
        const Vector3 &target) const;
    void Steer_Bullet(Bullet &bullet, float seconds);
    bool Trace_Bullet(Bullet &bullet, const Vector3 &end);
    bool Pierce_Soft_Target(Bullet &bullet, int object, unsigned skin, unsigned shield_type, float shield) const;
    void Detonate_Bullet(const Bullet &bullet, const Vector3 &position, int victim = 0,
        const std::vector<int> &ejected_soldiers = {});
    std::optional<SoldierIntersection> Cast_Soldiers(const LineSegClass &ray, int ignore_object, float limit,
        const std::vector<int> &pierced_objects = {}) const;
    std::optional<VehicleIntersection> Cast_Vehicles(const LineSegClass &ray, float limit,
        std::optional<std::size_t> ignored_vehicle = std::nullopt, const std::vector<int> &pierced_objects = {}) const;
    void Apply_Soldier_Damage(int player_id, Peer &peer, const Offense &attack, bool check_special_damage = true);
    void Apply_Vehicle_Contact(std::size_t index, int player_id);
    void Start_Special_Damage(Peer &peer, const Offense &attack);
    void Advance_Special_Damage(double seconds);
    void Apply_Vehicle_Damage(std::size_t index, const Offense &attack);
    void Apply_Building_Damage(std::size_t index, bool mct, const Offense &attack);
    bool Apply_Charge_Damage(Charge &charge, const Offense &attack);
    double Apply_Physical_Damage(const Offense &attack, bool damage_allowed, unsigned skin, unsigned shield_type,
        float health_max, float shield_max, float &health, float &shield) const;
    void Advance_Bullets(float seconds);
    void Throw_Charge(int owner, const Peer &peer, const HeadlessChargeDefinition &definition, unsigned mode);
    void Advance_Charges(double seconds, float movement_seconds);
    void Move_Charge(Charge &charge, float seconds, std::optional<std::size_t> owner_vehicle);
    void Update_Vehicle_Charges();
    bool Charge_Triggers(Charge &charge, const Peer &owner, double seconds) const;
    void Detonate_Charge(const Charge &charge);
    void Apply_Blast(const HeadlessExplosionDefinition &blast, const Vector3 &position, int owner, int team,
        int forced_victim = 0, const std::vector<int> &ejected_soldiers = {});
    void Detonate_Destroyed_Vehicles();
    void Send_Explosion(int definition, const Vector3 &position, int owner);
    void Send_Charge(const Charge &charge, int recipient, BYTE dirty);
    void Write_Charge_Rare(cPacket &packet, const Charge &charge);
    void Send_Map_Object_Deletion(int object);
    static void Init_Position_Encoders(const HeadlessCollision &collision, std::array<cEncoderTypeEntry, 3> &encoders);
    void Write_Position(cPacket &packet, const Vector3 &position);
    void Write_Defense(cPacket &packet, float health, float shield, unsigned shield_type);
    void Write_Occasional(cPacket &packet, const Peer &peer);
    void Write_Frequent(cPacket &packet, int peer_id, const Peer &peer);
    void Write_Smart_Frequent(cPacket &packet, const Vector3 &target, ULONG controls, const Vector3 &move,
        float turn = 0);
    void Publish_Player(int peer_id, Peer &peer);
    void Send_Building(std::size_t index, int recipient, BYTE dirty);
    void Update_Building_Power(int team);
    void Set_Obelisk_Charge(std::size_t building, bool charging);
    void Send_Obelisk_Charge(std::size_t building, int recipient, BYTE dirty);
    void Publish_Buildings();
    void Clear_Map_Objects();

    HeadlessSimulation Simulation;
    cConnection &Connection;
    // Allocate from the high end of the original dynamic object range.
    int NextObject = 2100000000;
    cEncoderTypeEntry AnalogEncoder;
    std::array<cEncoderTypeEntry, 3> PositionEncoders;
    std::map<int, Peer> Peers;
    const HeadlessArmorTable *Armor = nullptr;
    const std::map<unsigned, HeadlessSpecialDamageRule> *SpecialDamageRules = nullptr;
    const std::map<int, HeadlessExplosionDefinition> *Explosions = nullptr;
    const std::map<int, HeadlessSpawnWeapon> *VehicleWeapons = nullptr;
    bool FriendlyFire = false;
    bool CanRepairBuildings = true;
    cEncoderTypeEntry VitalsEncoder;
    cEncoderTypeEntry ArmorEncoder;
    std::mt19937 SpreadRandom;
    std::vector<Bullet> Bullets;
    std::vector<Charge> Charges;
    std::vector<CombatHit> Hits;
    std::vector<BuildingState> Buildings;
    std::vector<VehicleState> Vehicles;
    std::vector<VehicleExplosion> VehicleExplosions;
    std::set<int> MapViewers;
    cEncoderTypeEntry BuildingRadiusEncoder;
    cEncoderTypeEntry BuildingStateEncoder;
    cEncoderTypeEntry VelocityEncoder;
    cEncoderTypeEntry VehicleRotationEncoder;
    cEncoderTypeEntry VehicleAngularVelocityEncoder;
    HeadlessSimulation::Clock::duration PublishElapsed{};
};

#endif // HEADLESS_PLAYER_SESSION_H
