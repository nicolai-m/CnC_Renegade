
# Command & Conquer Renegade

This repository includes source code for Command & Conquer Renegade. This release provides support to the [Steam Workshop](https://steamcommunity.com/workshop/browse/?appid=2229890) for the game.


## Dependencies

If you wish to rebuild the source code and tools successfully you will need to find or write new replacements (or remove the code using them entirely) for the following libraries;

- DirectX SDK (Version 8.0 or higher) (expected path `\Code\DirectX\`)
- RAD Bink SDK - (expected path `\Code\BinkMovie\`)
- RAD Miles Sound System SDK - (expected path `\Code\Miles6\`)
- NvDXTLib SDK - (expected path `\Code\NvDXTLib\`)
- Lightscape SDK - (expected path `\Code\Lightscape\`)
- Umbra SDK - (expected path `\Code\Umbra\`)
- GameSpy SDK - (expected path `\Code\GameSpy\`)
- GNU Regex - (expected path `\Code\WWLib\`)
- SafeDisk API - (expected path `\Code\Launcher\SafeDisk\`)
- Microsoft Cab Archive Library - (expected path `\Code\Installer\Cab\`)
- RTPatch Library - (expected path `\Code\Installer\`)
- Java Runtime Headers - (expected path `\Code\Tools\RenegadeGR\`)


## Building

To use the compiled binaries, you must own the game. The C&C Ultimate Collection is available for purchase on [EA App](https://www.ea.com/en-gb/games/command-and-conquer/command-and-conquer-the-ultimate-collection/buy/pc) or [Steam](https://store.steampowered.com/bundle/39394/Command__Conquer_The_Ultimate_Collection/).

### Renegade (Win32)

The quickest way to build all configurations in the project is to open `commando.dsw` in Microsoft Visual Studio C++ 6.0 (SP5 recommended for binary matching to patch 1.037) and select Build -> Batch Build, then hit the “Rebuild All” button.

If you wish to compile the code under a modern version of Microsoft Visual Studio, you can convert the legacy project file to a modern MSVC solution by opening the `commando.dsw` in Microsoft Visual Studio .NET 2003, and then opening the newly created project and solution file in MSVC 2015 or newer.

NOTE: As modern versions of MSVC enforce newer revisions of the C++ standard, you will need to make extensive changes to the codebase before it successfully compiles, even more so if you plan on compiling for the Win64 platform.

When the workspace has finished building, the compiled binaries will be copied to the `/Run/` directory found in the root of this repository. 


### Free Dedicated Server
It’s possible to build the Windows version of the FDS (Free Dedicated Server) for Command & Conquer Renegade from the source code in this repository, just uncomment `#define FREEDEDICATEDSERVER` in [Combat\specialbuilds.h](Combat\specialbuilds.h) and perform a “Rebuild All” action on the Release config.

### Linux Dedicated Server port (in progress)

Build the native `renegade_fds` bootstrap on amd64 or arm64 with CMake 3.20 or
newer and a C++17 compiler.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Use a locally installed copy of the game data. `--data-dir` accepts the game
directory or its `Data` directory. `--config` accepts an existing `[Settings]`
INI such as `svrcfg_cnc.ini`, or a `[Server]` INI with `GameType=LAN` and
`Config=<filename>` referring to a settings INI in the data directory.

```sh
./build/renegade_fds --data-dir /path/to/game --config /path/to/svrcfg_cnc.ini --check
./build/renegade_fds --data-dir /path/to/game --config /path/to/svrcfg_cnc.ini
```

The bootstrap loads the configured maps into headless scenes using the original
chunk reader. It restores map bounds and spatial trees, static object model
references and transforms, building state, and spawner placements with their
team definitions. With `--check` it exits after loading and validation.
Otherwise it listens for direct
UDP on `127.0.0.1` by default, with port `4848` if the INI does not specify one.
`--bind` and `--port` override the address and port. `SIGINT` and `SIGTERM` stop
it cleanly.

The server uses the spatial tree for rays and swept boxes against static W3D
triangles and collision boxes, including hierarchical models in their base pose.
Box sweeps take an axis-aligned or oriented hull and test translation at a fixed
orientation. The result includes the first contact or an initial overlap.
Startup reports both ground-ray and box-sweep results at enabled soldier starts.
The box probe uses the soldier debug box dimensions with its feet 0.25 m above
the saved position.
The server advances a headless simulation every 20 ms. It can place a soldier on
an enabled team spawn with walkable ground below it and apply movement input.
Soldiers use the debug-sized collision box and slide against static geometry.
Their presets set the run speed, gravity and jump velocity. Global settings
set the walk and crouch speed multipliers. With `--check`, the server also
reports whether it can place a grounded soldier for each team.

Add `ClientBuildNumber` to the server's `[Settings]` to enable experimental
direct UDP joins. Use the build number shown by the client and matching game
data. The server computes the original version key from the build number,
`strings.tdb`, and the compatibility file list. With `--check`, it prints the
computed key. Without `ClientBuildNumber`, the bootstrap refuses joins.

With joins enabled, the server announces the game on UDP port `3373` once per
second so it appears in the original client's LAN list. Use `--bind` with the
server's LAN IPv4 address, or `0.0.0.0` to announce on all broadcast-capable
IPv4 interfaces. The default loopback binding stays local. To send the
announcement to a specific broadcast or unicast address, use
`--lan-destination IPV4`. Give each server a distinct `[Server] Nickname` when
running multiple servers on the same LAN.

The join sends the original teams and game options and waits for the client's
post-load biography before creating its player and soldier objects. Connected
peers receive position and movement updates for the soldiers known to them.

Soldiers start with the weapons and ammunition in their original presets
and the weapon grants from `M00_GrantPowerup_Created`. The server sends the
inventory on spawn and synchronizes weapon selection, including number keys,
cycling, and holstering. For the stock rifles and pistol, the server tracks
magazine and reserve rounds, uses the original firing rates and reload times,
and synchronizes trigger state and remaining ammunition. Both manual and
automatic reloads use the weapon's reserve.

The server traces the stock minigunner's rifle and pistol shots against static
map geometry and soldier collision boxes. Rifles use projectile travel time.
The pistol resolves the hit immediately, as in the original game. Shield
absorption and skin multipliers come from `armor.ini`. At zero health the
server stops accepting the soldier's inputs. After two seconds it deletes
the old soldier and respawns the configured soldier class with the same team and fresh
health, shield, and starting inventory. The player and round stay active.
Set `IsFriendlyFirePermitted=yes` in `[Settings]` to enable damage to allies
and their buildings and vehicles. It defaults to off. Skeletal hit zones
remain open.

The server records kills and deaths on the player and team objects and sends
the original kill notification to players in the match. A respawn preserves the
counters. The next round resets them. Friendly-fire kills count when enabled,
as on the Windows server.

Minigunner hits award the damage points and kill bonus defined on the victim's
preset. Shield damage counts in unscaled units, as in the Windows damage
calculation. Points apply to the player and team. Positive awards also grant
credits to the player, and friendly fire deducts points.

Rifle and pistol hits also damage buildings. The server associates static map
components with their buildings and applies the armor defined for the target
component, including the alternate armor of the Master Control Terminal.
Clients receive the original building health and destruction updates.
Building damage and destruction award preset points and credits.

Timed, remote, and proximity C4 use the original weapon, projectile, and explosion
presets. A throw consumes one charge. The charge sticks to terrain, building
components, soldiers, and the collision hulls of ground vehicles and VTOL
aircraft. Vehicle attachments follow the position and rotation of the model
root and are synchronized to late joiners. An attached charge applies its
full blast to the vehicle before armor and friendly-fire rules. A charge
disappears if its vehicle is destroyed. Nearby soldiers and vehicles take
blast damage with reduced damage through cover. A charge stuck to a
building or its Master Control Terminal damages that building according to
the armor of the component it hit. Clients receive the charge and the original
explosion event. A round transition removes any remaining charges.

Set `SpawnCharacter=Engineer` in `[Settings]` to spawn both teams with
their original engineer loadouts, including two remote charges. The default
`SpawnCharacter=Minigunner` uses the original minigunner loadouts. Select
remote C4 and use primary fire to throw a charge. With C4 equipped, secondary
fire detonates all remote charges belonging to that soldier. Remote charges
have no fuse and are disarmed when the owner disconnects or their soldier
is removed.

Set `SpawnCharacter=Technician` to use the original Nod Technician and GDI
Hotwire loadouts. Both start with five proximity mines. Select proximity C4
and use primary fire to throw a mine. It uses the arming delay and trigger
range in its ammo preset. The stock mine arms immediately and checks for
opposing soldiers and vehicles within three meters every quarter second.
Vehicle triggers use the current position in three dimensions and the
current team. Allied and neutral vehicles leave the mine armed. Remote
charges and proximity mines share a limit of 30 per team. A new placement
at that limit disarms the team's oldest mine or remote charge. Purchase
terminals and animated attachments still need to be ported.

Engineers and technicians can use their original unlimited-ammunition repair
gun. The server applies the armor rules in `armor.ini` to its beam, including
the alternate armor of the Master Control Terminal. The original
`CanRepairBuildings=no` setting disables building repair in `[Settings]`.
With repair enabled, the beam restores standing buildings up to their
original maximum health. Repairs to allies award half the damage points for
the amount restored. A beam can also disarm enemy C4 and proximity mines.
The server sends the original harmless disarm effect and removes the charge.

Linux loads ground vehicles, aircraft, and stationary turrets placed
directly in a map's saved scene and sends them to clients. Use the action key
at an original entry zone to take the first free seat. Allies can share a
vehicle up to the preset capacity. The driver seat controls movement and
can be refilled while passengers stay aboard. The server processes
acceleration, reverse and steering from the original controls at 50 Hz.
Vehicles follow the ground and sweep against static obstacles and standing
soldiers. Infantry can walk around vehicle hulls. The server uses the
collision boxes from the W3D vehicle models and the infantry collision box
for those contacts. A vehicle moving toward an enemy soldier applies the
original collision damage when its speed exceeds the saved vehicle preset's
threshold. The server uses the original armor rules and credits the driver
for a kill. Teammates are protected even when friendly fire is enabled.
On occupied ground vehicles, the original W3D wheel and
track pivots probe the surface along their spring axes. The saved physics
preset supplies the spring travel, stiffness, damping, mass and gravity scale.
Suspension moves and tilts the chassis within its collision limits. The ground
drivetrain uses the saved torque, gearing, steering settings and air drag
with the model's wheel radii. Each contacting wheel limits its drive, braking
and lateral grip using the W3D surface and the tire rolling settings in
`surfaceeffects.ini`. Steered wheels rotate those forces and their torque
turns the chassis. Wheeled vehicles coast when input expires and brake before
reversing. Tracked vehicles use the original fixed grip limit and accept turn
or strafe to control the track torque. Ground vehicles with saved drivetrain
and suspension data exchange collision impulses based on their masses and
contact position. An empty vehicle can roll and turn after contact. Clients
receive its moving poses and its parked pose after it stops. Vehicles without
suspension data or spring pivots use the hull to follow the ground. The server
uses the vehicle's current position and heading to find a clear exit. It
replicates the current pose and all seats to clients, including late joins,
and clears each occupant's seat on exit or disconnect. The vehicle becomes
neutral when the last occupant leaves.

Map-placed stationary guns with the original `M00_Nod_Turret` or
`M00_Base_Defense` script automatically engage visible enemy soldiers and
vehicles. The server reads the saved script settings and the preset's sight
range and arc. Guns check cover, turn and elevate before firing, and send
their aim and trigger state in the original vehicle update. The Nod turret
script aims below the target for splash damage. The base defense script
tracks the target and honors its configured minimum range. Players can
damage and destroy both types using their original defense values.

The multiplayer Obelisk and Advanced Guard Tower load from their saved
building scripts. The Obelisk takes two seconds to charge and publishes
the original charge animation and beam trigger. The Advanced Guard Tower
spots targets with four corner machine guns and directs its roof launcher
against targets beyond the missile's minimum range. Both use the original
ammo and impact presets and stop acquiring targets and firing when destroyed
or unpowered. Destroying a team's last power plant cuts power to its buildings.

Placed VTOL aircraft use the original forward, strafe, lift, and turn inputs.
With the default keys, Space climbs and C descends. The 50 Hz simulation uses
the saved VTOL thrust, mass, air drag and attitude settings. The roll, pitch
and yaw controllers apply torque about the aircraft's body axes. The server
integrates angular momentum and orientation together using the W3D hull's
inertia. Pitch and bank scale the horizontal thrust. The original dampers ease
vertical and lateral motion as the pilot releases the controls.
The rotated W3D hull must clear static and dynamic objects and the map bounds.
Clients receive the full orientation and angular velocity in the original
vehicle update. Use the action key to disembark after landing. An aircraft
whose pilot disconnects descends with its engine off.

A Windows client built from this source matches its predicted VTOL history by
position and orientation. It smooths nearby corrections during turns and
can snap when the aircraft has moved far from its predicted position. The
shipped EA client retains its original position-based prediction correction.

Mobile vehicles load their weapons and starting ammunition from the original
presets. The driver fires when seat two is empty and can reclaim the weapon
using the original gunner toggle. Otherwise, the occupant of seat two fires.
Turret turn and barrel elevation follow the original preset speeds and
limits. The server reads the W3D turret and barrel hierarchy so each shot
leaves its actual muzzle. Fixed mounts, including the Orca's rocket tubes,
stay aligned with the chassis. Map-placed vehicles retain their saved weapon
angles and aim. The server sends the aim point in the original vehicle
update so clients can move the turret with their existing animation code.
The server tracks ammunition and reloads and resolves vehicle rounds
against map geometry, vehicles and soldiers, including explosive impacts.
Guided rounds use the original launch pivots and ammunition turn rates. At
launch, the server checks the line from the muzzle to the gunner's aim point.
The rocket follows a soldier or vehicle it acquires and otherwise steers toward
the selected point. Ammunition presets control detonation on terrain and at the
end of flight. A shot can launch several projectiles from the selected muzzle,
with independent spread and collision for each projectile. The server deducts
the preset ammunition cost once per shot. Both triggers share the burst limit
from the primary ammo preset. Holding a trigger refreshes the counter when its
randomized window expires. Releasing both triggers rearms the burst.
Clients receive the active gunner's aim, trigger state and the vehicle's
remaining ammunition. The Flame Tank uses its original projectile count and
soft-target penetration limit. After applying each hit, the server checks
the target's skin and remaining shield against `[Soft_Armor]` in
`armor.ini`. A hard target or static obstacle stops the projectile, and
the server tracks already penetrated objects across simulation ticks.

Infantry supports the original multiplayer special damage modes
`Fire`, `Chem`, `Electric`, `CNC_Fire` and `CNC_Chem`. The server reads
their probabilities, durations, damage rates, warheads, skin immunities and
configured periodic explosions from `armor.ini`. A hit of the same mode
renews the timer and retains the original damage owner. A new mode replaces
the current effect. The ordinary armor, scoring and kill rules apply to
damage over time. While a soldier is seated, the timer advances and the
vehicle protects the soldier from the periodic damage. The original soldier
update carries the current mode to active clients and late joiners. Infantry
weapons such as the Chem Sprayer use their preset projectile count and
soft-armor penetration.

Infantry weapons and nearby C4 explosions damage placed ground vehicles and
VTOL aircraft according to the vehicle's saved armor. Repair guns restore
the hull first and then the shield, even when `CanRepairBuildings=no`. At
zero hull health the server ejects the occupants near the wreck, sends the
original explosion, and removes the vehicle and its collision box.

Aircraft contacts use W3D hull sweeps. Physical pushing of surviving infantry
and rigid-body impulses involving aircraft still need to be ported.

`TimeLimitMinutes` starts counting down when the server starts the loaded map.
Clients receive the remaining round time when joining and after loading the
map. A value of `0` disables the time limit. When the timer expires, the server
sends the original results event with the next map and advertises that map for
new joins. After a ten-second intermission it starts the next round over the
existing connections and spawns players as each client finishes loading.
`MapName` selects the initial map. Subsequent maps come from `MapName00` through
`MapName99` in order, with a matching `MapName00` counted once. The default
`DoMapsLoop=yes` returns to the first map after the last. With `DoMapsLoop=no`,
the server withdraws its LAN entry and exits after the final intermission.
At the time limit the team with the highest score wins, with kills breaking a
points tie. An exact tie goes to Nod. Destroying the last building on an
opposing team wins the round and awards the original base destruction bonus.
Set `BaseDestructionEndsGame=no` in `[Settings]` to keep playing after a base is
destroyed. A new round clears scores and credits and restores the buildings.
Beacon victory, production and the effects of power loss on production timing
are still being ported.

The two-client UDP fixture covers login, map readiness, movement replication,
the remaining time for a late join, spawn inventory, weapon selection visible
to both peers, firing and reloads, cover, projectile travel, shield and health
damage, blocked input at zero health, respawn with the original player and
control objects, combat points, credits and kills, object removal, and LAN
announcements and withdrawal.
The round fixture advances the server clock through a timeout
and checks the timed result and tiebreakers, the announced map, its spawn and
position encoding, movement after a map reload, and the end of the map cycle.
The building fixture checks exterior and terminal armor, replicated damage
and destruction, points and credits, both settings for the base destruction
rule, and restored buildings in the next round. The timed C4 case verifies
ammunition usage, attachment to a terminal, replication for a late join,
the selected fuse, and a base destruction win after detonation.
The remote C4 case covers the engineer loadout, both charges surviving
until their owner triggers them, visibility for a late join, and disarming
when the owner disconnects.
The proximity fixture verifies the technician's ammunition grant, arming
delay, selected trigger radius, late-join replication, and a single detonation
when an opposing soldier or vehicle enters the radius. Allied and neutral
vehicles leave an armed mine in place.
The repair fixture verifies the unlimited clip, capped repairs, scoring,
the building repair setting, and disarming remote C4 and proximity mines.
The vehicle fixture checks the legacy save pointer and packet layout, entry
range, team and seat limits, driver-only movement, acceleration, reverse and steering,
collision with a vehicle-only wall, braking when input expires, current pose
on late joins, exit placement after driving, disconnects, and map reset.
The dynamic collision fixture checks infantry and vehicle contacts, cars
moving toward each other, and a car stopping at a parked aircraft.
The tire fixture checks that the contacted W3D surface changes traction and rolling drag.
The flight cases check thrust, the transition from climbing to hovering,
horizontal momentum, yaw response, strafe updates, the map ceiling, late
joins, landing, and pilot disconnects.
The vehicle combat case checks hull and shield damage, repair order and limits,
occupant ejection, explosion damage, and removal for late joiners. It also
checks C4 attachment and detonation on a moving vehicle and silent removal
when the host is destroyed.
The vehicle weapons fixture checks driver and gunner control, the driver
override, ammunition across reloads and late joins, direct hits, homing on a
moving target, and detonation at the end of flight. The burst case checks
shared trigger limits, resuming held fire, rearming after release, and exact
projectile and ammunition counts. The penetration case checks hard shields,
continued travel when a shield breaks, the per-projectile target limit, and
single-hit behavior across simulation ticks. The burn case checks skin
immunity, damage and ownership after re-ignition, replication to a late
joiner, and expiration. The turret case checks saved angles, the W3D muzzle
hierarchy, turn and elevation speeds and limits, and the path of a shot
while the turret is still turning. Two original EA 1.038
clients received the same damage updates when the Nod Buggy and GDI Humvee
fired in the open and the GDI Orca fired its rockets and secondary machine gun
while hovering on `C&C_Walls_Flying.mix`.

On Linux arm64 and with the Linux amd64 build running under QEMU, graphical EA
1.038 Windows clients loaded `C&C_Field.mix`, spawned and displayed another
player's movement. These tests used a separate client copy with
`C&C_Field.mix` as the only `.mix` in `Data`.

The tested EA 1.038 Windows executable (February 2025 build) computes the map
lookup CRC from the last file returned by the Windows `Data\*.mix` search on
every comparison. With all 26 installed maps, the LAN browser showed the
server running `Skirmish00.mix`, the last file returned, and omitted the
server running `C&C_Field.mix`. Both amd64 servers sent LAN announcements
under QEMU, and a direct connection to the `Skirmish00.mix` server loaded the
map and spawned the player. For testing other maps with this particular
client, use a separate client copy with only the target `.mix` in `Data`.
For the graphical rotation test, a separate copy registered the second map's
archive at startup under a filename sorting before the first map. The test
made each target map name the final `Data\*.mix` search result just before
its transition. The unchanged client switched from `C&C_Field.mix` to
`C&C_Under.mix` and back over the same connection.

Graphical testing on native Linux amd64, multiple-map testing with a client
that handles the full map set, combat, and match rules are still pending.


### Level Edit (Public Release)
To build the public release build of Level Edit, modify the LevelEdit project settings and add `PUBLIC_EDITOR_VER` to the preprocessor defines.


## Known Issues

The “Debug” configuration of the “Commando” project (the Renegade main project) will sometimes fail to link the final executable. This is due to Windows Defender incorrectly detecting RenegadeD.exe containing a virus (possibly due to the embedded browser code). Excluding the output `/Run/` folder found in the root of this repository in Windows Defender should resolve this for you.


## Contributing

This repository will not be accepting contributions (pull requests, issues, etc). If you wish to create changes to the source code and encourage collaboration, please create a fork of the repository under your GitHub user/organization space.


## Support

This repository is for preservation purposes only and is archived without support. 


## License

This repository and its contents are licensed under the GPL v3 license, with additional terms applied. Please see [LICENSE.md](LICENSE.md) for details.
