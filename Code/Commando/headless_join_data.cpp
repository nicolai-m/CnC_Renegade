// SPDX-License-Identifier: GPL-3.0-or-later
#include "headless_join_data.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "bounded_chunk_reader.h"
#include "combatchunkid.h"
#include "crc.h"
#include "playertype.h"
#include "renegade_version_files.h"
#include "saveloadids.h"
#include "wwpacket.h"
#include "wwphysids.h"

namespace {

// DefinitionMgrClass stores the original persist factory records.
constexpr uint32 DefinitionObjects = 0x101;
constexpr uint32 FactoryData = 0x00100101;
constexpr uint32 DefinitionIdentity = 0x100;
constexpr uint32 HumanPhysicsFactory = 0x20501;
constexpr uint32 HumanPhysicsParent = 0x00516000;
constexpr uint32 PhysicsModelVariables = 0x055ffe08;
constexpr uint32 ArmedPhysicalParent = 418001829;
constexpr uint32 SoldierVariables = 909991657;
constexpr uint32 GlobalSettingsVariables = 803001813;
constexpr uint32 ArmedVariables = 418001830;
constexpr uint32 PhysicalVariables = 909991657;
constexpr uint32 DefenseVariables = 7311607;
constexpr uint32 ScriptList = 627001057;
constexpr uint32 WeaponVariables = 1205091654;
constexpr uint32 WeaponParent = 1205091655;
constexpr uint32 AmmoVariables = 1206091429;
constexpr uint32 AmmoParent = 1206091430;
constexpr uint32 TossedChargeParent = 930991700;
constexpr uint32 TossedChargeVariables = TossedChargeParent + 1;
constexpr uint32 MoveablePhysicsVariables = 0x04486001;
constexpr uint32 ExplosionVariables = 0317001525;
constexpr uint32 ExplosionParent = ExplosionVariables + 1;
constexpr uint32 PowerupVariables = 909991657;
constexpr uint32 TranslateVariables = 0x07141200;
constexpr float MaxDefense = 2000.0f;
// Reserve the fixed soldier fields, including 32-bit position codes and airborne velocity.
constexpr std::size_t SoldierPacketFixedBytes = 128;

std::string Fold_Ascii(std::string name)
{
    for (char &c : name) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c + 'a' - 'A');
        }
    }
    return name;
}

struct Record {
    HeadlessSoldierPreset Soldier;
    std::string Name;
    int PhysicsId = 0;
    std::array<int, 2> WeaponIds{};
    int WeaponRounds = -1;
    int SkinSaveId = 0;
    int ShieldSaveId = 0;
    std::vector<std::string> SpawnPowerups;
    float ThrowSpeed = 5;
    float GravityScale = 1;
};

struct HumanPhysics {
    std::string Model;
    float Speed;
    float GravityScale;
};

struct WeaponDefinition {
    int Style = 1;
    float KeyNumber = 0;
    int ClipSize = 0;
    int MaxInventoryRounds = 100;
    float ReloadSeconds = 0;
    int PrimaryAmmo = 0;
    int SecondaryAmmo = 0;
    bool CanSnipe = false;
};

struct AmmoDefinition {
    int Type = 0;
    int BurstMax = 0;
    float BurstDelay = 0;
    int RoundCost = 1;
    float RateOfFire = 1;
    float ChargeSeconds = 0;
    int Warhead = 0;
    float Damage = 1;
    float Range = 10;
    float Speed = 1;
    float Gravity = 0;
    float Spread = 0;
    int SprayCount = 1;
    int SoftPierceLimit = 0;
    float TurnRate = 0;
    float RandomTrackingScale = 0;
    bool TimeActivated = false;
    bool TerrainActivated = false;
    bool Tracking = false;
    bool Beam = false;
    int Explosion = 0;
    std::string Model;
    std::array<float, 3> TriggerTimes{};
    std::array<float, 3> TriggerRanges{};
};

struct WeaponGrant {
    int DefinitionId = 0;
    int Rounds = 0;
    bool GiveWeapon = true;
};

struct EquipmentDefinitions {
    std::map<int, WeaponDefinition> Weapons;
    std::map<int, AmmoDefinition> Ammo;
    std::map<std::string, WeaponGrant> Powerups;
    std::map<int, HeadlessExplosionDefinition> Explosions;
    std::map<int, float> ProjectileGravity;
    Record TossedCharge;
    int DefuseEffect = 0;
};

std::string Model_Name(const std::string &path)
{
    const auto basename = path.substr(path.find_last_of("/\\") + 1);
    return basename.substr(0, basename.find_last_of('.'));
}

void Read_Identity(BoundedChunkReader &reader, int &definition_id, std::string &name)
{
    reader.Each_Micro([&](uint32 field) {
        if (field == 1) {
            definition_id = reader.Value<sint32>();
        } else if (field == 3) {
            name = reader.Read_String();
        }
    });
}

float Read_Defense_Value(BoundedChunkReader &reader)
{
    const float value = reader.Value<float>();
    reader.Require(std::isfinite(value) && value >= 0 && value <= MaxDefense, "Invalid soldier defense value");
    return value;
}

void Read_Record(BoundedChunkReader &reader, Record &record, uint32 parent, bool soldier_definition, unsigned depth = 0)
{
    reader.Require(depth < 20, "Game object definition is nested too deeply");
    reader.Each_Chunk([&](uint32 id) {
        if (id == DefinitionIdentity) {
            Read_Identity(reader, record.Soldier.DefinitionId, record.Name);
        } else if (id == ArmedVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 11) {
                    record.WeaponIds[0] = reader.Value<sint32>();
                } else if (field == 12) {
                    record.WeaponRounds = reader.Value<sint32>();
                } else if (field == 14) {
                    record.WeaponIds[1] = reader.Value<sint32>();
                }
            });
        } else if (id == ScriptList) {
            std::string script;
            reader.Each_Micro([&](uint32 field) {
                if (field == 2) {
                    script = Fold_Ascii(reader.Read_String());
                } else if (field == 3 && script == "m00_grantpowerup_created") {
                    record.SpawnPowerups.push_back(Fold_Ascii(reader.Read_String()));
                }
            });
        } else if (id == PhysicalVariables && (parent == ArmedPhysicalParent || parent == TossedChargeParent)) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 18) {
                    record.PhysicsId = reader.Value<sint32>();
                } else if (field == 2) {
                    const auto height = reader.Value<float>();
                    reader.Require(std::isfinite(height), "Invalid game object bullseye offset");
                    record.Soldier.BullseyeHeight = height;
                }
            });
        } else if (id == SoldierVariables && parent == FactoryData && soldier_definition) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 2) {
                    record.Soldier.Movement.JumpSpeed = reader.Value<float>();
                }
            });
        } else if (id == DefenseVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 0) {
                    record.Soldier.Health = Read_Defense_Value(reader);
                } else if (field == 1) {
                    record.Soldier.HealthMax = Read_Defense_Value(reader);
                } else if (field == 2) {
                    record.SkinSaveId = reader.Value<sint32>();
                } else if (field == 3) {
                    record.Soldier.Shield = Read_Defense_Value(reader);
                } else if (field == 4) {
                    record.Soldier.ShieldMax = Read_Defense_Value(reader);
                } else if (field == 5) {
                    record.ShieldSaveId = reader.Value<sint32>();
                } else if (field == 6 || field == 7) {
                    const float points = reader.Value<float>();
                    reader.Require(std::isfinite(points), "Invalid soldier score coefficient");
                    if (field == 6) {
                        record.Soldier.DamagePoints = points;
                    } else {
                        record.Soldier.DeathPoints = points;
                    }
                }
            });
        } else if (id == PhysicsModelVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 1) {
                    record.Soldier.Model = Model_Name(reader.Read_String());
                }
            });
        } else if (id == MoveablePhysicsVariables && parent == HumanPhysicsParent) {
            // Phys3Def and its MoveablePhysDef parent use the same chunk number.
            reader.Each_Micro([&](uint32 field) {
                if (field == 0) {
                    record.Soldier.Movement.Speed = reader.Value<float>();
                }
            });
        } else if (id == TossedChargeVariables || id == MoveablePhysicsVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 1) {
                    auto &value = id == TossedChargeVariables ? record.ThrowSpeed : record.GravityScale;
                    value = reader.Value<float>();
                }
            });
        } else if (reader.Has_Children()) {
            Read_Record(reader, record, id, soldier_definition, depth + 1);
        }
    });
}

void Read_Weapon(BoundedChunkReader &reader, EquipmentDefinitions &equipment)
{
    int definition_id = 0;
    std::string name;
    WeaponDefinition weapon;
    reader.Each_Chunk([&](uint32 id) {
        if (id == WeaponParent) {
            reader.In_Chunk(DefinitionIdentity, [&] { Read_Identity(reader, definition_id, name); });
        } else if (id == WeaponVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 1) {
                    weapon.Style = reader.Value<sint32>();
                } else if (field == 9) {
                    weapon.ReloadSeconds = reader.Value<float>();
                } else if (field == 16) {
                    weapon.CanSnipe = reader.Value<uint8>() != 0;
                } else if (field == 27) {
                    weapon.PrimaryAmmo = reader.Value<sint32>();
                } else if (field == 28) {
                    weapon.SecondaryAmmo = reader.Value<sint32>();
                } else if (field == 29) {
                    weapon.ClipSize = reader.Value<sint32>();
                } else if (field == 35) {
                    weapon.MaxInventoryRounds = reader.Value<sint32>();
                } else if (field == 37) {
                    const float key = reader.Value<float>();
                    weapon.KeyNumber = std::isfinite(key) ? key : 0;
                }
            });
        }
    });
    if (definition_id > 0) {
        equipment.Weapons[definition_id] = weapon;
    }
}

void Read_Ammo(BoundedChunkReader &reader, EquipmentDefinitions &equipment)
{
    int definition_id = 0;
    std::string name;
    AmmoDefinition ammo;
    reader.Each_Chunk([&](uint32 id) {
        if (id == AmmoParent) {
            reader.In_Chunk(DefinitionIdentity, [&] { Read_Identity(reader, definition_id, name); });
        } else if (id == AmmoVariables) {
            reader.Each_Micro([&](uint32 field) {
                switch (field) {
                case 2: ammo.Model = Model_Name(reader.Read_String()); break;
                case 3: ammo.Warhead = reader.Value<sint32>(); break;
                case 4: ammo.Damage = reader.Value<float>(); break;
                case 5: ammo.Range = reader.Value<float>(); break;
                case 6: ammo.Speed = reader.Value<float>(); break;
                case 7: ammo.Gravity = reader.Value<float>(); break;
                case 10: ammo.Spread = reader.Value<float>(); break;
                case 11: ammo.SprayCount = reader.Value<sint32>(); break;
                case 14: ammo.BurstDelay = reader.Value<float>(); break;
                case 15: ammo.BurstMax = reader.Value<sint32>(); break;
                case 17: ammo.SoftPierceLimit = reader.Value<sint32>(); break;
                case 18: ammo.TurnRate = reader.Value<float>(); break;
                case 19: ammo.TimeActivated = reader.Value<uint8>() != 0; break;
                case 20: ammo.TerrainActivated = reader.Value<uint8>() != 0; break;
                case 21: ammo.Tracking = reader.Value<uint8>() != 0; break;
                case 24: ammo.Explosion = reader.Value<sint32>(); break;
                case 25: ammo.RandomTrackingScale = reader.Value<float>(); break;
                case 27: ammo.ChargeSeconds = reader.Value<float>(); break;
                case 31: ammo.RoundCost = reader.Value<sint32>(); break;
                case 32: ammo.Type = reader.Value<sint32>(); break;
                case 35:
                case 36:
                case 37: ammo.TriggerTimes[field - 35] = reader.Value<float>(); break;
                case 38:
                case 39:
                case 40: ammo.TriggerRanges[field - 38] = reader.Value<float>(); break;
                case 48: ammo.RateOfFire = reader.Value<float>(); break;
                case 49: ammo.Beam = reader.Value<uint8>() != 0; break;
                }
            });
        }
    });
    if (definition_id > 0) {
        if (Fold_Ascii(name) == "killedc4") {
            equipment.DefuseEffect = ammo.Explosion;
        }
        equipment.Ammo[definition_id] = std::move(ammo);
    }
}

void Read_Explosion(BoundedChunkReader &reader, EquipmentDefinitions &equipment)
{
    HeadlessExplosionDefinition explosion;
    reader.Each_Chunk([&](uint32 id) {
        if (id == ExplosionParent) {
            reader.In_Chunk(DefinitionIdentity, [&] { Read_Identity(reader, explosion.Id, explosion.Name); });
        } else if (id == ExplosionVariables) {
            reader.Each_Micro([&](uint32 field) {
                switch (field) {
                case 3: explosion.Radius = reader.Value<float>(); break;
                case 4: explosion.Damage = reader.Value<float>(); break;
                case 5: explosion.Warhead = reader.Value<uint32>(); break;
                case 6: explosion.Scaled = reader.Value<uint8>() != 0; break;
                }
            });
        }
    });
    if (explosion.Id > 0) {
        equipment.Explosions[explosion.Id] = explosion;
    }
}

void Read_Powerup(BoundedChunkReader &reader, WeaponGrant &grant, std::string &name, unsigned depth = 0)
{
    reader.Require(depth < 20, "Powerup definition is nested too deeply");
    reader.Each_Chunk([&](uint32 id) {
        if (id == DefinitionIdentity) {
            int definition_id = 0;
            Read_Identity(reader, definition_id, name);
        } else if (depth == 0 && id == PowerupVariables) {
            reader.Each_Micro([&](uint32 field) {
                if (field == 8) {
                    grant.DefinitionId = reader.Value<sint32>();
                } else if (field == 9) {
                    grant.GiveWeapon = reader.Value<uint8>() != 0;
                } else if (field == 10) {
                    grant.Rounds = reader.Value<sint32>();
                }
            });
        } else if (reader.Has_Children()) {
            Read_Powerup(reader, grant, name, depth + 1);
        }
    });
}

std::array<std::string_view, 2> Soldier_Preset_Names(HeadlessSpawnCharacter character)
{
    switch (character) {
    case HeadlessSpawnCharacter::Engineer:
        return {"cnc_nod_engineer_0", "cnc_gdi_engineer_0"};
    case HeadlessSpawnCharacter::Technician:
        return {"cnc_nod_technician_0", "cnc_gdi_engineer_2sf"};
    default:
        return {"cnc_nod_minigunner_0", "cnc_gdi_minigunner_0"};
    }
}

void Load_Presets(const GameDataFile &source, std::map<int, HumanPhysics> &physics, std::array<Record, 2> &soldiers,
    std::map<int, Record> &vehicles, EquipmentDefinitions &equipment, HeadlessLevel::SoldierMovement &global_movement,
    const std::array<std::string_view, 2> &soldier_names)
{
    BoundedChunkReader reader(source);
    reader.In_Chunk(CHUNKID_SAVELOAD_DEFMGR, [&] {
        reader.In_Chunk(DefinitionObjects, [&] {
            reader.Each_Chunk([&](uint32 factory) {
                if (factory == CHUNKID_GLOBAL_SETTINGS_DEF_GENERAL) {
                    reader.In_Chunk(FactoryData, [&] {
                        reader.In_Chunk(GlobalSettingsVariables, [&] {
                            reader.Each_Micro([&](uint32 field) {
                                if (field == 6) {
                                    global_movement.WalkScale = reader.Value<float>();
                                } else if (field == 7) {
                                    global_movement.CrouchScale = reader.Value<float>();
                                }
                            });
                        });
                    });
                    return;
                }
                if (factory == CHUNKID_WEAPON_DEF) {
                    reader.In_Chunk(FactoryData, [&] { Read_Weapon(reader, equipment); });
                    return;
                }
                if (factory == CHUNKID_AMMO_DEF) {
                    reader.In_Chunk(FactoryData, [&] { Read_Ammo(reader, equipment); });
                    return;
                }
                if (factory == CHUNKID_EXPLOSION_DEF) {
                    reader.In_Chunk(FactoryData, [&] { Read_Explosion(reader, equipment); });
                    return;
                }
                if (factory == CHUNKID_GAME_OBJECT_DEF_POWERUP) {
                    std::string name;
                    WeaponGrant grant;
                    reader.In_Chunk(FactoryData, [&] { Read_Powerup(reader, grant, name); });
                    if (!name.empty()) {
                        equipment.Powerups[Fold_Ascii(std::move(name))] = grant;
                    }
                    return;
                }
                if (factory != CHUNKID_GAME_OBJECT_DEF_SOLDIER && factory != HumanPhysicsFactory &&
                    factory != CHUNKID_GAME_OBJECT_DEF_C4 && factory != PHYSICS_CHUNKID_PROJECTILEDEF &&
                    factory != CHUNKID_GAME_OBJECT_DEF_VEHICLE) {
                    return;
                }
                Record record;
                if (factory == HumanPhysicsFactory) {
                    record.Soldier.Movement.Speed = 10; // Phys3DefClass default.
                }
                reader.In_Chunk(FactoryData, [&] {
                    Read_Record(reader, record, FactoryData, factory == CHUNKID_GAME_OBJECT_DEF_SOLDIER);
                });
                if (factory == HumanPhysicsFactory) {
                    physics[record.Soldier.DefinitionId] = {std::move(record.Soldier.Model),
                        record.Soldier.Movement.Speed, record.GravityScale};
                } else if (factory == CHUNKID_GAME_OBJECT_DEF_VEHICLE) {
                    vehicles[record.Soldier.DefinitionId] = std::move(record);
                } else if (factory == PHYSICS_CHUNKID_PROJECTILEDEF) {
                    equipment.ProjectileGravity[record.Soldier.DefinitionId] = record.GravityScale;
                } else if (factory == CHUNKID_GAME_OBJECT_DEF_C4) {
                    if (Fold_Ascii(record.Name) == "tossed c4") {
                        equipment.TossedCharge = std::move(record);
                    }
                } else {
                    const auto name = Fold_Ascii(record.Name);
                    if (name == soldier_names[PLAYERTYPE_NOD]) {
                        soldiers[PLAYERTYPE_NOD] = std::move(record);
                    } else if (name == soldier_names[PLAYERTYPE_GDI]) {
                        soldiers[PLAYERTYPE_GDI] = std::move(record);
                    }
                }
            });
        });
    });
}

enum class FireStyle { Bullet, C4, RepairBeam, Vehicle };

std::optional<HeadlessFireMode> Get_Fire_Mode(const EquipmentDefinitions &equipment, const HeadlessArmorTable &armor,
    int id, float charge_seconds, FireStyle style)
{
    constexpr int NormalAmmo = 0;
    constexpr int RemoteC4Ammo = 1;
    constexpr int TimedC4Ammo = 2;
    constexpr int ProximityC4Ammo = 3;
    constexpr float MaxShotsPerSecond = 1000;
    constexpr int MaxProjectilesPerShot = 64;
    const auto def = equipment.Ammo.find(id);
    if (def == equipment.Ammo.end()) {
        return std::nullopt;
    }
    const auto &ammo = def->second;
    const bool c4 = style == FireStyle::C4;
    const bool vehicle = style == FireStyle::Vehicle;
    if ((c4 ? ammo.Type < RemoteC4Ammo || ammo.Type > ProximityC4Ammo : ammo.Type != NormalAmmo) ||
        (!vehicle && ammo.BurstMax != 0) || ammo.RoundCost < 0 ||
        !std::isfinite(ammo.RateOfFire) || ammo.RateOfFire <= 0 || ammo.RateOfFire > MaxShotsPerSecond ||
        !std::isfinite(charge_seconds) || charge_seconds < 0) {
        return std::nullopt;
    }
    const float interval = 1.0f / ammo.RateOfFire;
    if (!std::isfinite(interval)) {
        return std::nullopt;
    }
    HeadlessFireMode mode{interval, charge_seconds, ammo.RoundCost, {}};
    if (c4) {
        const bool timed = ammo.Type == TimedC4Ammo;
        const bool proximity = ammo.Type == ProximityC4Ammo;
        const auto trigger = proximity ? HeadlessChargeTrigger::Proximity :
            (timed ? HeadlessChargeTrigger::Timed : HeadlessChargeTrigger::Remote);
        const auto &tossed = equipment.TossedCharge;
        const auto projectile = equipment.ProjectileGravity.find(tossed.PhysicsId);
        const auto explosion = equipment.Explosions.find(ammo.Explosion);
        if (tossed.Soldier.DefinitionId <= 0 || projectile == equipment.ProjectileGravity.end() ||
            explosion == equipment.Explosions.end() || ammo.Model.empty() || ammo.Model.size() > 255 || ammo.RoundCost <= 0 ||
            !std::isfinite(tossed.ThrowSpeed) || tossed.ThrowSpeed <= 0 || tossed.ThrowSpeed > 90 ||
            !std::isfinite(projectile->second) || projectile->second < 0 ||
            ((timed || proximity) && std::any_of(ammo.TriggerTimes.begin(), ammo.TriggerTimes.end(), [timed](float seconds) {
                return !std::isfinite(seconds) || seconds < 0 || (timed && seconds == 0);
            })) ||
            (proximity && std::any_of(ammo.TriggerRanges.begin(), ammo.TriggerRanges.end(), [](float range) {
                return !std::isfinite(range) || range < 0;
            }))) {
            return std::nullopt;
        }
        const auto &blast = explosion->second;
        if (!std::isfinite(blast.Radius) || blast.Radius < 0 || !std::isfinite(blast.Damage) || blast.Damage <= 0 ||
            armor.empty() || blast.Warhead >= armor.front().Warheads.size()) {
            return std::nullopt;
        }
        const auto disarm = equipment.Explosions.find(equipment.DefuseEffect);
        const int defuse_effect = disarm != equipment.Explosions.end() &&
            (disarm->second.Damage == 0 || disarm->second.Radius == 0) ? disarm->first : 0;
        const auto &vitals = tossed.Soldier;
        mode.Charge = HeadlessChargeDefinition{trigger,
            tossed.Soldier.DefinitionId, id, ammo.Model, tossed.ThrowSpeed, projectile->second,
            ammo.TriggerTimes, ammo.TriggerRanges, vitals.Health, vitals.Shield,
            std::max(vitals.HealthMax, vitals.Health), std::max(vitals.ShieldMax, vitals.Shield),
            Headless_Armor_Index(armor, tossed.SkinSaveId), Headless_Armor_Index(armor, tossed.ShieldSaveId),
            vitals.DamagePoints, vitals.DeathPoints, defuse_effect, blast};
        return mode;
    }
    // Repair ammunition uses the instant bullet path with a signed damage value.
    const auto explosion = equipment.Explosions.find(ammo.Explosion);
    const bool projectile = vehicle || style == FireStyle::Bullet;
    const bool valid_explosion = ammo.Explosion == 0 || (projectile &&
        explosion != equipment.Explosions.end() && std::isfinite(explosion->second.Radius) &&
        explosion->second.Radius >= 0 && std::isfinite(explosion->second.Damage) && explosion->second.Damage >= 0 &&
        !armor.empty() && explosion->second.Warhead < armor.front().Warheads.size());
    // The Obelisk beam and Advanced Guard Tower missile deal damage through the impact explosion.
    const bool explosive_damage = vehicle && explosion != equipment.Explosions.end() &&
        explosion->second.Radius > 0 && explosion->second.Damage > 0;
    const bool valid_damage = style == FireStyle::RepairBeam ? ammo.Beam && ammo.Damage < 0 && ammo.Speed >= 400 :
        ammo.Damage > 0 || (ammo.Damage == 0 && explosive_damage);
    const bool valid_tracking = !ammo.Tracking || (vehicle && ammo.Speed < 400 &&
        std::isfinite(ammo.TurnRate) && ammo.TurnRate >= 0 &&
        std::isfinite(ammo.RandomTrackingScale) && ammo.RandomTrackingScale >= 0 && ammo.RandomTrackingScale <= 1);
    if (ammo.Warhead >= 0 && std::isfinite(ammo.Damage) && valid_damage &&
        std::isfinite(ammo.Range) && ammo.Range > 0 && ammo.Range <= 1000 &&
        std::isfinite(ammo.Speed) && ammo.Speed > 0 &&
        std::isfinite(ammo.Spread) && ammo.Spread >= 0 && ammo.Spread <= 1 &&
        ammo.Gravity == 0 && ammo.SprayCount <= (projectile ? MaxProjectilesPerShot : 1) &&
        (projectile || ammo.SoftPierceLimit <= 1) && valid_tracking && valid_explosion) {
        mode.Bullet = HeadlessBulletDefinition{ammo.Damage, static_cast<unsigned>(ammo.Warhead),
            ammo.Range, ammo.Speed, ammo.Spread, ammo.Explosion, {}, std::max(1, ammo.SprayCount),
            std::max(1, ammo.SoftPierceLimit)};
        if (ammo.Tracking) {
            mode.Bullet->Homing = HeadlessHomingDefinition{ammo.TurnRate, ammo.RandomTrackingScale,
                ammo.TerrainActivated, ammo.TimeActivated};
        }
    }
    if (style == FireStyle::RepairBeam && !mode.Bullet) {
        return std::nullopt;
    }
    return mode;
}

std::optional<HeadlessSpawnWeapon> Load_Vehicle_Weapon(const Record &vehicle, const EquipmentDefinitions &equipment,
    const HeadlessArmorTable &armor)
{
    const auto found = equipment.Weapons.find(vehicle.WeaponIds[0]);
    if (found == equipment.Weapons.end() || found->second.ClipSize == 0) {
        return std::nullopt;
    }
    const auto &[id, def] = *found;
    const int clip_size = std::max(-1, def.ClipSize);
    const int clip = vehicle.WeaponRounds < 0 || clip_size < 0 ? clip_size : std::min(clip_size, vehicle.WeaponRounds);
    int reserve = -1;
    if (vehicle.WeaponRounds >= 0 && clip_size > 0) {
        reserve = std::min(std::max(-1, def.MaxInventoryRounds), vehicle.WeaponRounds - clip);
    }
    const auto primary_ammo = equipment.Ammo.find(def.PrimaryAmmo);
    float charge = 0;
    std::optional<HeadlessBurstDefinition> burst;
    if (primary_ammo != equipment.Ammo.end()) {
        const auto &ammo = primary_ammo->second;
        charge = ammo.ChargeSeconds;
        // WeaponClass uses the primary ammo's burst counter for both triggers.
        if (ammo.BurstMax < 0 || (ammo.BurstMax > 0 && (!std::isfinite(ammo.BurstDelay) || ammo.BurstDelay < 0))) {
            return std::nullopt;
        }
        if (ammo.BurstMax > 0) {
            burst = HeadlessBurstDefinition{ammo.BurstMax, ammo.BurstDelay};
        }
    }
    const auto mode = [&](int ammo) -> std::optional<HeadlessFireMode> {
        auto fire = Get_Fire_Mode(equipment, armor, ammo, charge, FireStyle::Vehicle);
        return fire && fire->Bullet ? std::move(fire) : std::nullopt;
    };
    return HeadlessSpawnWeapon{id, def.KeyNumber, clip_size, clip, reserve,
        std::isfinite(def.ReloadSeconds) ? std::max(0.0f, def.ReloadSeconds) : 0.0f,
        mode(def.PrimaryAmmo), mode(def.SecondaryAmmo), 0, burst};
}

void Load_Starting_Weapons(const Record &record, const EquipmentDefinitions &equipment, const HeadlessArmorTable &armor,
    HeadlessSoldierPreset &soldier)
{
    struct LoadedWeapon {
        int DefinitionId;
        int Clip = 0;
        int Inventory = 0;
        bool Owned = false;
    };
    std::vector<LoadedWeapon> inventory;
    const auto grant_weapon = [&](const WeaponGrant &grant) {
        const auto def = equipment.Weapons.find(grant.DefinitionId);
        if (def == equipment.Weapons.end()) {
            return false;
        }
        auto found = std::find_if(inventory.begin(), inventory.end(), [&](const auto &weapon) {
            return weapon.DefinitionId == grant.DefinitionId;
        });
        if (found == inventory.end()) {
            inventory.push_back({grant.DefinitionId});
            found = std::prev(inventory.end());
        }
        found->Owned |= grant.GiveWeapon;
        if (def->second.ClipSize == -1) {
            found->Clip = -1;
            found->Inventory = -1;
            return true;
        }
        const int clip_size = std::max(0, def->second.ClipSize);
        if (grant.Rounds < 0) {
            if (found->Clip == 0) {
                found->Clip = clip_size;
            }
            found->Inventory = -1;
        } else if (found->Inventory >= 0) {
            const int loaded = found->Clip == 0 ? std::min(clip_size, grant.Rounds) : 0;
            found->Clip += loaded;
            const auto rounds = static_cast<std::int64_t>(found->Inventory) + grant.Rounds - loaded;
            found->Inventory = static_cast<int>(std::min<std::int64_t>(rounds,
                std::max(-1, def->second.MaxInventoryRounds)));
        }
        return true;
    };

    for (const int id : record.WeaponIds) {
        if (grant_weapon({id, record.WeaponRounds}) && soldier.StartingWeapon == 0) {
            soldier.StartingWeapon = id;
        }
    }
    for (const auto &name : record.SpawnPowerups) {
        if (const auto grant = equipment.Powerups.find(name); grant != equipment.Powerups.end()) {
            grant_weapon(grant->second);
        }
    }
    for (const auto &weapon : inventory) {
        if (weapon.Owned) {
            const auto &def = equipment.Weapons.at(weapon.DefinitionId);
            const float reload = std::isfinite(def.ReloadSeconds) ? std::max(0.0f, def.ReloadSeconds) : 0.0f;
            HeadlessSpawnWeapon spawn{weapon.DefinitionId, def.KeyNumber, std::max(-1, def.ClipSize),
                weapon.Clip, weapon.Inventory, reload, {}, {}};
            constexpr int RifleStyle = 2;
            constexpr int HipStyle = 3;
            constexpr int HandgunStyle = 5;
            constexpr int C4Style = 0;
            const bool c4 = def.Style == C4Style;
            const bool hip = def.Style == HipStyle;
            if (spawn.ClipSize != 0 && (def.Style == RifleStyle || def.Style == HandgunStyle || hip || c4)) {
                const auto ammo = equipment.Ammo.find(def.PrimaryAmmo);
                if (ammo != equipment.Ammo.end()) {
                    const bool repair = hip && ammo->second.Beam && ammo->second.Damage < 0;
                    const auto style = c4 ? FireStyle::C4 : (repair ? FireStyle::RepairBeam : FireStyle::Bullet);
                    const float charge = ammo->second.ChargeSeconds; // WeaponClass uses primary charge for both triggers.
                    spawn.PrimaryFire = Get_Fire_Mode(equipment, armor, def.PrimaryAmmo, charge, style);
                    // C4 uses secondary input for the one-shot weapon-use action.
                    if (spawn.PrimaryFire && !def.CanSnipe && !c4) {
                        spawn.SecondaryFire = Get_Fire_Mode(equipment, armor, def.SecondaryAmmo, charge, style);
                    }
                }
            }
            soldier.Weapons.push_back(spawn);
        }
    }
    std::stable_sort(soldier.Weapons.begin(), soldier.Weapons.end(), [](const auto &first, const auto &second) {
        return first.KeyNumber < second.KeyNumber;
    });
    if (cPacket::Get_Packet_Header_Size() + SoldierPacketFixedBytes + soldier.Model.size() +
        soldier.Weapons.size() * 2 * sizeof(int) > MAX_BUFFER_SIZE) {
        throw std::runtime_error("Starting inventory is too large for the soldier packet: " + record.Name);
    }
}

uint32 Read_Strings_Version(const GameDataFile &source)
{
    BoundedChunkReader reader(source);
    std::optional<uint32> version;
    reader.In_Chunk(CHUNKID_WWTRANSLATEDB_BEGIN, [&] {
        reader.In_Chunk(TranslateVariables, [&] {
            reader.Each_Micro([&](uint32 field) {
                if (field == 1) {
                    version = reader.Value<uint32>();
                }
            });
        });
    });
    reader.Require(version.has_value(), "Missing strings.tdb version");
    return *version;
}

uint32 Data_CRC(const HeadlessCollision::FindAsset &find_asset)
{
    uint32 crc = 0;
    for (const auto *name : RenegadeVersionFiles) {
        if (const auto source = find_asset(name)) {
            auto file = source->Open();
            std::array<unsigned char, 4096> buffer;
            for (int remaining = source->Length; remaining > 0;) {
                const auto count = std::min<int>(remaining, buffer.size());
                if (file->Read(buffer.data(), count) != count) {
                    throw std::runtime_error(std::string("Cannot read version asset: ") + name);
                }
                crc = CRC::Memory(buffer.data(), count, crc);
                remaining -= count;
            }
        }
    }
    return crc;
}

uint32 Build_CRC(const std::string &text)
{
    return static_cast<uint32>(CRCEngine()(text.data(), static_cast<int>(text.size())));
}

} // namespace

int HeadlessSpawnWeapon::Total_Rounds() const
{
    // WeaponBagClass and SoldierGameObj both send -1 for an unlimited reserve.
    const auto total = static_cast<std::int64_t>(ClipRounds) + ReserveRounds;
    return ReserveRounds < 0 ? -1 : static_cast<int>(std::min<std::int64_t>(total, std::numeric_limits<int>::max()));
}

unsigned Headless_Armor_Index(const HeadlessArmorTable &armor, int save_id)
{
    const auto found = std::find_if(armor.begin(), armor.end(), [=](const auto &type) { return type.SaveId == save_id; });
    return found == armor.end() ? 0 : static_cast<unsigned>(found - armor.begin());
}

HeadlessJoinData Load_Headless_Join_Data(uint32 client_build, const HeadlessArmorTable &armor,
    const GameDataFile &strings, const GameDataFile &definitions, const std::optional<GameDataFile> &map_definitions,
    const HeadlessCollision::FindAsset &find_core_asset, HeadlessSpawnCharacter character)
{
    HeadlessJoinData result;
    const auto exe = "RENEGADE " + std::to_string(client_build);
    const auto tdb = "strings.tdb " + std::to_string(Read_Strings_Version(strings));
    result.ExeCRC = Build_CRC(exe);
    result.StringsCRC = Build_CRC(tdb);
    result.VersionKey = Build_CRC(exe + " " + tdb + " ") ^ Data_CRC(find_core_asset);
    result.Armor = armor;

    std::array<Record, 2> soldiers;
    const auto soldier_names = Soldier_Preset_Names(character);
    std::map<int, HumanPhysics> physics;
    std::map<int, Record> vehicles;
    EquipmentDefinitions equipment;
    HeadlessLevel::SoldierMovement global_movement;
    Load_Presets(definitions, physics, soldiers, vehicles, equipment, global_movement, soldier_names);
    if (map_definitions) {
        Load_Presets(*map_definitions, physics, soldiers, vehicles, equipment, global_movement, soldier_names);
    }
    for (std::size_t team = 0; team < soldiers.size(); ++team) {
        const auto &record = soldiers[team];
        const auto model = physics.find(record.PhysicsId);
        if (record.Soldier.DefinitionId <= 0 || record.Soldier.Health <= 0 ||
            armor.empty() ||
            model == physics.end() || model->second.Model.empty()) {
            throw std::runtime_error("Missing or invalid soldier preset " + std::string(soldier_names[team]));
        }
        result.Soldiers[team] = record.Soldier;
        result.Soldiers[team].Model = model->second.Model;
        auto &movement = result.Soldiers[team].Movement;
        movement.Speed = model->second.Speed;
        movement.GravityScale = model->second.GravityScale;
        movement.WalkScale = global_movement.WalkScale;
        movement.CrouchScale = global_movement.CrouchScale;
        for (const float value : {movement.Speed, movement.GravityScale, movement.JumpSpeed,
                 movement.WalkScale, movement.CrouchScale}) {
            if (!std::isfinite(value) || value < 0) {
                throw std::runtime_error("Invalid soldier movement preset " + std::string(soldier_names[team]));
            }
        }
        result.Soldiers[team].Skin = Headless_Armor_Index(armor, record.SkinSaveId);
        result.Soldiers[team].ShieldType = Headless_Armor_Index(armor, record.ShieldSaveId);
        Load_Starting_Weapons(record, equipment, armor, result.Soldiers[team]);
    }
    for (const auto &[id, record] : vehicles) {
        if (auto weapon = Load_Vehicle_Weapon(record, equipment, armor)) {
            result.VehicleWeapons.emplace(id, std::move(*weapon));
        }
    }
    result.Explosions = std::move(equipment.Explosions);
    return result;
}
