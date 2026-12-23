#include "hooks.h"

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <share.h>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <unordered_map>
#include <utility>

#include "cemu.h"
#include "chase_camera.h"
#include "drone.h"
#include "link_follower.h"
#include "log.h"
#include "radio_device.h"
#include "settings.h"
#include "strike.h"
#include "weather.h"

// Counterpart of resources/graphicPack/patch_BotwFpv.asm. Offsets are for BOTW v208.
namespace {
// Answers to the .asm, must match FPV_CAST_RAY and FPV_MOVE_LINK there
constexpr uint32_t kCastRay = 0x4650;
constexpr uint32_t kMoveLink = 0x4651;

// Scratch block on the game's stack, shared with the .asm
constexpr uint32_t kRayFrom = 0x00;
constexpr uint32_t kRayDelta = 0x0C;
constexpr uint32_t kRayHit = 0x18;
constexpr uint32_t kRayGroundHit = 0x24;
constexpr uint32_t kRayExtraLayers = 0x28; // added to what Link collides with
// Havok layers Link's own mask leaves out
constexpr uint32_t kLayerWater = 1u << 6;
constexpr uint32_t kDroneLayers = kLayerWater
    | 1u << 1    // small objects
    | 1u << 4    // characters: enemies, animals, people
    | 1u << 5    // ragdolls
    | 1u << 10   // rough ground
    | 1u << 13;  // characters Link goes through
constexpr uint32_t kGroundHitAll = 15;
// Variables shared with the .asm, from fpvActive
constexpr uint32_t kSharedActive = 0x00;
constexpr uint32_t kSharedProtectLink = 0x04;
constexpr uint32_t kSharedBlockEvents = 0x08;
constexpr uint32_t kSharedCold = 0x0C; // 0 = as the game says, 1 = cold enough for snow, 2 = not

// Link while others aim at the drone, else 0, then his replacement transform, aimed point and speed
constexpr uint32_t kSharedAimActor = 0x10, kSharedAimMatrix = 0x14, kSharedAimPoint = 0x44, kSharedAimSpeed = 0x50;

// ActorWiiU
constexpr uint32_t kActorName = 0x04;
constexpr uint32_t kActorMatrix = 0x1F8; // 3x4, position in the last column
constexpr uint32_t kActorAttention = 0x28C; // the point others aim at
constexpr uint32_t kActorScale = 0x274, kActorBox = 0x34C; // the box is along its axes, before scaling
constexpr uint32_t kActorPhysics = 0x3A0;
// Every actor of the game, as a linked list
constexpr uint32_t kActorMgrInstance = 0x1047C2B8;
constexpr uint32_t kActorListHead = 0x18, kActorListNode = 0x24; // where the node is in an actor
constexpr uint32_t kMaxActors = 2000;
constexpr uint32_t kPhysicsController = 0x50;
constexpr uint32_t kPhysicsSetCount = 0x24, kPhysicsSets = 0x2C; // sets of bodies: Body, Tgt, Atk...
constexpr uint32_t kSetName = 0x04, kSetBodyCount = 0x0C, kSetBodies = 0x14;
constexpr uint32_t kBodyFlags = 0x50, kBodyInWorld = 1u << 3, kBodyHavok = 0x5C, kHavokName = 0x78;
// The 3D model of an actor: its parts, and in the high half of their flags, the views that show them
constexpr uint32_t kActorModel = 0x330, kModelUnitCount = 0x1C, kModelUnits = 0x24, kUnitViews = 0x04;
constexpr uint32_t kActorOpacity = 0x33C;
constexpr uint32_t kActorOpacityChanged = 0x436;
constexpr uint32_t kPlayerMoveBits = 0x8DC;
// Event manager, and the event being played
constexpr uint32_t kEventMgrInstance = 0x1046D3AC;
constexpr uint32_t kActiveEvent = 0x175B0;
constexpr uint32_t kEventName = 0x34;
// Player: links to the actors he carries and wears
constexpr uint32_t kPlayerWeapons = 0x7CC, kWeaponStride = 0x10;
constexpr uint32_t kPlayerArmors = 0x1D94 + 0x08, kArmorStride = 0x0C;
constexpr uint32_t kLinkedActors = 6; // of each
constexpr uint32_t kProcLinkId = 0x04, kProcLinkAcquired = 0x08;
constexpr uint32_t kProcLinkDataId = 0x3C, kProcLinkDataActor = 0x40;
// ActCamera, final camera
constexpr uint32_t kCameraPos = 0x5C0;
constexpr uint32_t kCameraTarget = 0x5CC;
constexpr uint32_t kCameraFieldOfView = 0x5E4;
// sead::LookAtCamera
constexpr uint32_t kLookAtSize = 0x58;
constexpr uint32_t kLookAtPos = 0x34;
constexpr uint32_t kLookAtAt = 0x40;
constexpr uint32_t kLookAtUp = 0x4C;

// KPADStatus of a Wii U Pro Controller
constexpr uint32_t kPadSize = 0xF0, kPadDevice = 0x5C;
constexpr uint8_t kPadDevicePro = 31;
constexpr uint32_t kPadHold = 0x60, kPadPressed = 0x64, kPadReleased = 0x68, kPadLeft = 0x6C, kPadRight = 0x74;
constexpr uint32_t kPadUp = 0x1, kPadLeftKey = 0x2, kPadX = 0x8, kPadA = 0x10, kPadY = 0x20, kPadB = 0x40, kPadPlus = 0x400, kPadMinus = 0x1000, kPadDown = 0x4000, kPadRightKey = 0x8000;
constexpr uint32_t kPadStickDirections = 0x3FC0000; // sticks as buttons
// What the game's pad code keeps next to its 16 samples
constexpr uint32_t kPadCount = 0xF00, kPadError = 0xF04;

// Awareness: how actors notice each other
constexpr uint32_t kAwarenessActor = 0x220;   // the one who is looking
constexpr uint32_t kSensedActorLink = 0x04;   // of the description of what may be noticed
constexpr uint32_t kSenseSound = 1;           // 0 = sight, 2 = fear, 3 = touch
// Loudness: from 0.5 they come and look, above 10 they are sure it is an enemy. Fades with distance.
constexpr double kDroneNoise = 5.0;
constexpr uint32_t kSensorType = 0x38, kHearingSensor = 0x1028B590;

// World manager, and its weather and wind managers
constexpr uint32_t kWorldMgrInstance = 0x1047BE88;
constexpr uint32_t kWorldStage = 0x530, kWorldWeatherMgr = 0x670, kWorldWindMgr = 0x678;
constexpr uint32_t kWorldTimeMgr = 0x664, kWorldSkyMgr = 0x668;
constexpr uint32_t kTimeOfDay = 0x98;       // 15 per hour
constexpr uint32_t kLightDirection = 0x10;  // of the sun or the moon, downwards
constexpr uint32_t kStageMainField = 1;
constexpr uint32_t kWeatherCurrent = 0x18;
constexpr uint32_t kWindSpeed = 0x18, kWindDirection = 0x20, kWindGust = 0x64;

using Clock = std::chrono::steady_clock;

std::mutex s_mutex; // the game runs these hooks from several threads
Drone s_drone;
DronePose s_shown;  // last finished step, from the drone's own camera
struct { Vec3 from{ 0.35f, 0.85f, 0.4f }; float sun = 0.4f, day = 0.8f; } s_light; // on the drone seen from behind
DronePose s_view;   // what the renderer sees: the same, or from behind
DronePose s_body;   // the drone itself
ChaseCamera s_chase;
struct { DronePose view, body; } s_rendered; // in the last picture asked for
float s_fieldOfView = 1.1345f;
bool s_struck = false; // the last loss of control came from a blow, not from a crash
bool s_flying = false;
bool s_atEdge = false;
LinkFollower s_follower;
float s_protectLeft = 0;    // seconds of protection left once Link is back
DronePose s_takeOffPose;    // the game's camera at take-off, where the way back ends
float s_dt = 0;
Vec3 s_linkTarget;
enum class Step { Fly, Look, Done } s_step = Step::Done; // Look = placing the camera behind the drone
Clock::time_point s_lastTick;
Clock::time_point s_lastReport;
Vec3 s_gameCameraPos, s_gameCameraTarget;
bool s_haveGameCamera = false;
std::atomic<uint32_t> s_player = 0;

Settings s_settings;
Menu s_menu(s_settings);
Airflow s_airflow;
Conditions s_conditions;
enum class RayOwner { Drone, Air, Camera, Link } s_rayOwner = RayOwner::Drone;

// Pad 1, read where the game reads it
Sticks s_padRaw;
Sticks s_padSticks;             // calibrated
uint32_t s_padHold = 0;
uint32_t s_padPressed = 0;      // since the last flight step
bool s_padCaptured = false;     // the game doesn't see the pad
Clock::time_point s_padTime;
bool s_testLaunch = false;      // see injectTestPad

// The radio, read straight from USB
RadioMap s_radioMap;
uint32_t s_radioId = 0;         // the map is for this one
bool s_radioReady = false;
Sticks s_radioSticks;
RadioActions s_radioActions;
StickSource s_source;

RadioState pollRadio() {
    const RadioState state = readRadio();
    const uint32_t id = state.connected ? static_cast<uint32_t>(state.vendor) << 16 | state.product : 0;
    if (id != s_radioId) {
        s_radioId = id;
        s_radioActions.forget();
        s_radioMap = {};
        const bool known = id != 0 && knownRadio(state.vendor, state.product, state.name);
        s_radioReady = id != 0 && s_radioMap.load(radioFile(state).c_str());
        if (!s_radioReady && known) {
            s_radioMap = RadioMap::usual();
            s_radioReady = true;
        }
        if (id != 0) logLine("Radio %08x %s", id, s_radioReady ? "ready" : "must be set up in the menu");
    }
    return state;
}

// Keys are read by position on the keyboard, so WASD on QWERTY is ZQSD on AZERTY.
bool scanDown(UINT scanCode) {
    const UINT vk = MapVirtualKeyW(scanCode, MAPVK_VSC_TO_VK);
    return vk != 0 && (GetAsyncKeyState(static_cast<int>(vk)) & 0x8000) != 0;
}
bool keyDown(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }
float axis(bool positive, bool negative) { return (positive ? 1.0f : 0.0f) - (negative ? 1.0f : 0.0f); }

bool cemuHasFocus() {
    DWORD pid = 0;
    GetWindowThreadProcessId(GetForegroundWindow(), &pid);
    return pid == GetCurrentProcessId();
}

// Keys give full stick at once, too brutal for a drone: move towards it instead.
float eased(float& value, float target, float dt) {
    const float step = dt * (target == 0 ? 8.0f : 3.5f);
    value += std::clamp(target - value, -step, step);
    return value;
}

Sticks readSticks(float dt) {
    const bool keys = cemuHasFocus();
    static Sticks held;
    Sticks in;
    in.throttle = eased(held.throttle, keys ? axis(scanDown(0x11), scanDown(0x1F)) : 0, dt); // W / S
    in.yaw = eased(held.yaw, keys ? axis(scanDown(0x20), scanDown(0x1E)) : 0, dt);           // D / A
    in.pitch = eased(held.pitch, keys ? axis(keyDown(VK_UP), keyDown(VK_DOWN)) : 0, dt);
    in.roll = eased(held.roll, keys ? axis(keyDown(VK_RIGHT), keyDown(VK_LEFT)) : 0, dt);
    if (s_source.radio()) {
        in.throttle += s_radioSticks.throttle;
        in.yaw += s_radioSticks.yaw;
        in.pitch += s_radioSticks.pitch;
        in.roll += s_radioSticks.roll;
    } else if (Clock::now() - s_padTime < std::chrono::milliseconds(250)) {
        in.throttle += s_padSticks.throttle;
        in.yaw += s_padSticks.yaw;
        in.pitch += s_padSticks.pitch;
        in.roll += s_padSticks.roll;
    }
    const auto limit = [](float v) { return std::isfinite(v) ? std::clamp(v, -1.0f, 1.0f) : 0.0f; };
    return { limit(in.throttle), limit(in.yaw), limit(in.pitch), limit(in.roll) };
}

bool pressed(int vk, bool& wasDown) {
    const bool down = keyDown(vk) && cemuHasFocus();
    const bool result = down && !wasDown;
    wasDown = down;
    return result;
}

bool isPlayerController(uint32_t controller) {
    const uint32_t player = s_player;
    if (!cemu::isHeapPointer(player)) {
        return false;
    }
    const uint32_t physics = cemu::readU32(player + kActorPhysics);
    return cemu::isHeapPointer(physics) && cemu::readU32(physics + kPhysicsController) == controller;
}

Vec3 linkPosition() {
    const uint32_t matrix = s_player + kActorMatrix;
    return { cemu::readFloat(matrix + 12), cemu::readFloat(matrix + 28), cemu::readFloat(matrix + 44) };
}

bool linkHidden() { return s_follower.away() && s_flying; }

const char* gameString(uint32_t address) {
    return address >= 0x10000000 && address < 0x50000000 ? reinterpret_cast<const char*>(cemu::memoryBase + address) : "?";
}

// Name of the dialogue or cutscene being played, null when there is none.
const char* activeEvent() {
    const uint32_t manager = cemu::readU32(kEventMgrInstance);
    const uint32_t event = cemu::isHeapPointer(manager) ? cemu::readU32(manager + kActiveEvent) : 0;
    return cemu::isHeapPointer(event) ? gameString(cemu::readU32(event + kEventName)) : nullptr;
}

// Does this link between actors lead to Link?
bool linksToPlayer(uint32_t link) {
    const uint32_t data = cemu::readU32(link);
    return cemu::isHeapPointer(data) && cemu::readU32(data + kProcLinkDataId) == cemu::readU32(link + kProcLinkId)
        && cemu::readU32(data + kProcLinkDataActor) == s_player && s_player != 0;
}

// Is this actor Link, or something he wears or carries?
bool belongsToLink(uint32_t actor) {
    const uint32_t player = s_player;
    if (!cemu::isHeapPointer(player)) {
        return false;
    }
    if (actor == player) {
        return true;
    }
    const auto linked = [&](uint32_t link) {
        const uint32_t data = cemu::readU32(link);
        return cemu::isHeapPointer(data) && (cemu::readU32(link + kProcLinkAcquired) >> 24) != 0
            && cemu::readU32(data + kProcLinkDataId) == cemu::readU32(link + kProcLinkId)
            && cemu::readU32(data + kProcLinkDataActor) == actor;
    };
    for (uint32_t i = 0; i < kLinkedActors; ++i) {
        if (linked(player + kPlayerWeapons + i * kWeaponStride) || linked(player + kPlayerArmors + i * kArmorStride)) {
            return true;
        }
    }
    return false;
}

// Link's physics stops in menus and loading screens: give the camera back to the game there.
bool cameraIsOurs() {
    // On the way back it must stay with Link even then, or the game would wait forever for his surroundings.
    const auto limit = s_follower.returning() ? std::chrono::milliseconds(30000) : std::chrono::milliseconds(300);
    return s_flying && Clock::now() - s_lastTick < limit;
}

void saveSettings() {
    if (!s_settings.save(besideDll(L"BotwFpv.ini").c_str())) {
        logLine("Could not save the settings");
    }
}

void readConditions() {
    s_conditions = {};
    s_conditions.windSpeed = 0;
    s_conditions.outdoors = false;
    s_conditions.strength = s_settings.weatherEffect / 100.0f;
    const uint32_t world = cemu::readU32(kWorldMgrInstance);
    if (!cemu::isHeapPointer(world)) {
        return;
    }
    s_conditions.outdoors = cemu::readU32(world + kWorldStage) == kStageMainField;
    const uint32_t weather = cemu::readU32(world + kWorldWeatherMgr);
    if (cemu::isHeapPointer(weather)) {
        s_conditions.weather = static_cast<Weather>(cemu::memoryBase[weather + kWeatherCurrent]);
    }
    const uint32_t wind = cemu::readU32(world + kWorldWindMgr);
    if (cemu::isHeapPointer(wind)) {
        s_conditions.windSpeed = cemu::readFloat(wind + kWindSpeed) * cemu::readFloat(wind + kWindGust);
        s_conditions.windDirection = cemu::readVec3(wind + kWindDirection);
    }
}

// Light on the drone, close to the one of the game
void readLight() {
    s_light = {};
    const uint32_t world = cemu::readU32(kWorldMgrInstance);
    if (!cemu::isHeapPointer(world) || !s_conditions.outdoors) {
        return;
    }
    const uint32_t time = cemu::readU32(world + kWorldTimeMgr), sky = cemu::readU32(world + kWorldSkyMgr);
    if (!cemu::isHeapPointer(time) || !cemu::isHeapPointer(sky)) {
        return;
    }
    const float hour = cemu::readFloat(time + kTimeOfDay) / 15;
    if (!(hour >= 0 && hour <= 24)) {
        return;
    }
    const float day = std::clamp(std::min(hour - 4.5f, 19.5f - hour) / 2, 0.0f, 1.0f);
    float clear = 0.35f;
    switch (s_conditions.weather) {
        case Weather::BlueSky: case Weather::SunnyRain: clear = 1; break;
        case Weather::Cloudy: case Weather::Snow: clear = 0.55f; break;
        default: break;
    }
    s_light.day = (0.25f + 0.75f * day) * (0.75f + 0.25f * clear);
    s_light.sun = (0.15f + 0.85f * day) * clear;
    const Vec3 down = cemu::readVec3(sky + kLightDirection);
    if (isFinite(down) && down.y < -0.05f) {
        s_light.from = normalize(-down);
    }
}

// Others ask the game where Link is: tell them where the drone is. His feet are placed so that his
// body is at the drone, but not under the ground.
void shareAim(uint32_t shared) {
    const bool aim = s_flying && !s_follower.returning() && s_settings.enemies != Enemies::Ignore;
    if (aim) {
        const uint32_t player = s_player;
        const float body = std::clamp(cemu::readFloat(player + kActorAttention + 4) - linkPosition().y, 0.5f, 1.5f);
        const float ground = s_airflow.ground();
        const float feet = s_shown.pos.y - (ground >= 0 ? std::min(body, ground) : body);
        std::memcpy(cemu::memoryBase + shared + kSharedAimMatrix, cemu::memoryBase + player + kActorMatrix, 48);
        cemu::writeFloat(shared + kSharedAimMatrix + 12, s_shown.pos.x);
        cemu::writeFloat(shared + kSharedAimMatrix + 28, feet);
        cemu::writeFloat(shared + kSharedAimMatrix + 44, s_shown.pos.z);
        cemu::writeVec3(shared + kSharedAimPoint, s_shown.pos);
        cemu::writeVec3(shared + kSharedAimSpeed, s_menu.open() ? Vec3{} : s_drone.velocity());
    }
    cemu::writeU32(shared + kSharedAimActor, aim ? s_player.load() : 0);
}

// What can hit the drone, by the name the game gives it
bool attackOf(const char* name, Attack& out) {
    const auto has = [&](const char* part) { return std::strstr(name, part) != nullptr; };
    const auto starts = [&](const char* part) { return std::strncmp(name, part, std::strlen(part)) == 0; };
    if (has("Arrow")) {
        out = Attack::Arrow;
    } else if (starts("Weapon_")) {
        if (has("heath") || has("Quiver")) return false;
        out = Attack::Blade;
    } else if (starts("Enemy_") || starts("Animal_")) {
        out = Attack::Body;
    } else if (has("Bullet") || has("Beam") || has("IceBall") || has("FireBall") || has("ThunderBall") || has("WaterBall")
        || has("RockBall") || has("Rock_") || has("BarrelBomb") || has("RemoteBomb") || has("Bomb_Weapon") || has("ForThrowing")) {
        out = Attack::Heavy;
    } else {
        return false;
    }
    return true;
}

// Is this actor exploding? Whatever explodes in the game has a body for it, only in the world during the blast.
bool explodes(uint32_t actor) {
    const uint32_t physics = cemu::readU32(actor + kActorPhysics);
    if (!cemu::isHeapPointer(physics)) {
        return false;
    }
    const uint32_t count = std::min(cemu::readU32(physics + kPhysicsSetCount), 16u), sets = cemu::readU32(physics + kPhysicsSets);
    for (uint32_t i = 0; i < count && cemu::isHeapPointer(sets); ++i) {
        const uint32_t set = cemu::readU32(sets + i * 4);
        if (!cemu::isHeapPointer(set) || std::strcmp(gameString(cemu::readU32(set + kSetName)), "Atk") != 0) {
            continue;
        }
        const uint32_t bodyCount = std::min(cemu::readU32(set + kSetBodyCount), 16u), bodies = cemu::readU32(set + kSetBodies);
        for (uint32_t k = 0; k < bodyCount && cemu::isHeapPointer(bodies); ++k) {
            const uint32_t body = cemu::readU32(bodies + k * 4);
            if (!cemu::isHeapPointer(body) || !(cemu::readU32(body + kBodyFlags) & kBodyInWorld)) {
                continue;
            }
            const uint32_t havok = cemu::readU32(body + kBodyHavok);
            if (cemu::isHeapPointer(havok) && std::strstr(gameString(cemu::readU32(havok + kHavokName) & ~1u), "Explode")) {
                return true;
            }
        }
    }
    return false;
}

// Follows everything around the drone that could hit it, from one frame to the next.
struct Tracked {
    Placement place;
    uint32_t frame = 0;
    Clock::time_point lastHit;
};
std::unordered_map<uint32_t, Tracked> s_tracked;
std::unordered_map<uint32_t, uint32_t> s_exploding; // actor, and the last frame its blast was there
Vec3 s_trackedDrone;
uint32_t s_trackedFrame = 0;

void takeStrikes(float dt) {
    constexpr float kRange = 20, kMinSpeed = 5, kMaxSpeed = 150; // faster, it was moved by the game
    constexpr float kArrowReach = 0.35f;                         // any closer looks like a hit from the camera
    constexpr float kChargeSpeed = 6;                            // enemies running into the drone
    const uint32_t frame = ++s_trackedFrame;
    const Vec3 drone = s_drone.pose().pos, droneBefore = std::exchange(s_trackedDrone, drone);
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    if (!cemu::isHeapPointer(manager)) {
        return;
    }
    const auto now = Clock::now();
    const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
    uint32_t node = cemu::readU32(head + 4);
    float hardest = 0;
    Vec3 push, at;
    for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
        const uint32_t actor = node - nodeOffset;
        if (!cemu::isHeapPointer(actor)) {
            break;
        }
        const uint32_t matrix = actor + kActorMatrix;
        Placement place;
        for (uint32_t k = 0; k < 3; ++k) {
            place.axes[k] = { cemu::readFloat(matrix + k * 4), cemu::readFloat(matrix + 16 + k * 4), cemu::readFloat(matrix + 32 + k * 4) };
        }
        place.pos = { cemu::readFloat(matrix + 12), cemu::readFloat(matrix + 28), cemu::readFloat(matrix + 44) };
        Attack attack;
        const char* name = gameString(cemu::readU32(actor + kActorName));
        if (!(length(place.pos - drone) < kRange)) {
            continue;
        }
        if (explodes(actor)) {
            const uint32_t last = std::exchange(s_exploding[actor], frame);
            const Vec3 given = blastOf(place.pos, drone);
            if ((last == 0 || last < frame - 1) && length(given) > 0) { // it just started
                logLine("%.40s exploded %.1f m away, thrown at %.0f m/s", name, length(place.pos - drone), length(given));
                if (length(given) > hardest) {
                    hardest = length(given);
                    push = given;
                    at = normalize(place.pos - drone) * s_drone.radius();
                }
            }
            continue;
        }
        if (!attackOf(name, attack)) {
            continue;
        }
        Tracked& tracked = s_tracked[actor];
        const Placement before = std::exchange(tracked.place, place);
        const bool known = tracked.frame != 0 && tracked.frame == frame - 1;
        tracked.frame = frame;
        if (!known || now - tracked.lastHit < std::chrono::milliseconds(600)) {
            continue;
        }
        const Vec3 scale = cemu::readVec3(actor + kActorScale), low = cemu::readVec3(actor + kActorBox), high = cemu::readVec3(actor + kActorBox + 12);
        Box box{ { low.x * scale.x, low.y * scale.y, low.z * scale.z }, { high.x * scale.x, high.y * scale.y, high.z * scale.z } };
        float slowest = kMinSpeed;
        if (!isFinite(box.min) || !isFinite(box.max) || length(box.max - box.min) > 15
            || box.min.x > box.max.x || box.min.y > box.max.y || box.min.z > box.max.z) {
            box = { { -0.2f, -0.2f, -0.2f }, { 0.2f, 0.2f, 0.2f } };
        }
        if (attack == Attack::Body) { // the box has room for its arms
            const Vec3 centre = (box.min + box.max) * 0.5f;
            box.min.x = centre.x + (box.min.x - centre.x) * 0.6f;
            box.max.x = centre.x + (box.max.x - centre.x) * 0.6f;
            slowest = kChargeSpeed;
        }
        Hit hit;
        if (!sweptHit(before, place, box, droneBefore, drone, attack == Attack::Arrow ? kArrowReach : s_drone.radius(), dt, hit)) {
            continue;
        }
        const float speed = length(hit.velocity);
        const Vec3 closing = hit.velocity - s_drone.velocity();
        if (speed < slowest || speed > kMaxSpeed || dot(closing, hit.at) > 0.2f * length(closing) * length(hit.at) || belongsToLink(actor)) {
            continue; // too slow, or already going away
        }
        tracked.lastHit = now;
        const Vec3 given = pushOf(attack, hit.velocity);
        logLine("Hit by %.40s at %.0f m/s, thrown at %.0f m/s", name, speed, length(given));
        if (length(given) > hardest) {
            hardest = length(given);
            push = given;
            at = hit.at;
        }
    }
    if (hardest > 0) {
        s_drone.strike(push, at);
        s_struck = true;
    } else if (s_drone.stunned() <= 0) {
        s_struck = false;
    }
    if (s_exploding.size() > 50) {
        std::erase_if(s_exploding, [&](const auto& entry) { return entry.second != frame; });
    }
    if (s_tracked.size() > 200) {
        std::erase_if(s_tracked, [&](const auto& entry) { return entry.second.frame != frame; });
    }
}

// The step is over: from now on the renderer and the others see it.
void publish() {
    s_step = Step::Done;
    s_body = s_drone.pose();
    s_shown = s_drone.cameraPose();
    s_view = s_settings.chase ? s_chase.pose() : s_shown;
}

// Writes the next ray for the .asm to cast, or publishes the finished step.
uint32_t advance(uint32_t scratch) {
    Ray ray;
    bool haveRay = true;
    if (s_step == Step::Fly && s_drone.nextRay(ray)) {
        s_rayOwner = RayOwner::Drone;
    } else if (s_step == Step::Fly && s_airflow.nextRay(ray)) {
        s_rayOwner = RayOwner::Air;
    } else if (s_step == Step::Look) {
        s_rayOwner = RayOwner::Camera;
        ray = s_chase.ray();
    } else {
        s_rayOwner = RayOwner::Link;
        haveRay = s_follower.nextRay(ray);
    }
    if (haveRay) {
        cemu::writeU32(scratch + kRayExtraLayers, s_rayOwner == RayOwner::Drone ? kDroneLayers : kLayerWater); // never put Link under water
        cemu::writeVec3(scratch + kRayFrom, ray.from);
        cemu::writeVec3(scratch + kRayDelta, ray.delta);
        cemu::writeVec3(scratch + kRayHit, ray.from + ray.delta);
        cemu::writeU32(scratch + kRayGroundHit, kGroundHitAll);
        return kCastRay;
    }
    if (s_follower.takeMove(s_linkTarget)) {
        return kMoveLink; // the drone's step was already published
    }
    if (s_step == Step::Done) {
        return 0;
    }
    const bool atEdge = s_drone.keepInside(FlightArea::around(linkPosition()));
    if (atEdge && !s_atEdge) {
        const Vec3 pos = s_drone.pose().pos, link = linkPosition();
        logLine("Range limit at %.1f %.1f %.1f, Link at %.1f %.1f %.1f", pos.x, pos.y, pos.z, link.x, link.y, link.z);
    }
    s_atEdge = atEdge;
    if (s_settings.chase) {
        s_chase.beginStep(s_drone, s_dt);
        s_step = Step::Look; // published once the camera has its place
    } else {
        publish();
    }
    if (s_drone.impactSpeed() > 2.0f) {
        logLine("Impact at %.1f m/s, position %.1f %.1f %.1f", s_drone.impactSpeed(), s_drone.pose().pos.x, s_drone.pose().pos.y, s_drone.pose().pos.z);
    }
    if (s_settings.linkFollows) {
        s_follower.beginStep(linkPosition(), s_drone.pose().pos, s_dt,
            s_settings.enemies == Enemies::Ignore ? LinkFollower::kMaxDistance : LinkFollower::kNearDistance);
    }
    return advance(scratch);
}

void endFlight(const char* why) {
    logLine("%s at %.1f %.1f %.1f, Link %s", why, s_shown.pos.x, s_shown.pos.y, s_shown.pos.z,
        s_follower.away() ? "goes back to his place" : "didn't move");
    if (s_follower.away()) {
        s_follower.startReturn(s_shown.pos);
    } else {
        s_flying = false;
    }
}

// r3 = character controller, r4 = scratch, r5 = &fpvActive
void hook_FpvTick(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t controller = cpu->gpr[3];
    const uint32_t scratch = cpu->gpr[4];
    const uint32_t shared = cpu->gpr[5];
    cemu::writeU32(shared + kSharedActive, 1); // proves to the patches that this DLL is loaded
    cpu->gpr[3] = 0;

    std::scoped_lock lock(s_mutex);
    if (!isPlayerController(controller)) {
        return;
    }

    const auto now = Clock::now();
    const float dt = std::clamp(std::chrono::duration<float>(now - s_lastTick).count(), 0.0f, 0.05f);
    if (now - s_lastTick > std::chrono::milliseconds(300) || s_menu.open()) {
        s_radioActions.forget(); // what was flipped meanwhile doesn't count
    }
    s_lastTick = now;

    s_dt = dt;
    s_protectLeft = std::max(0.0f, s_protectLeft - dt);
    static bool flyKey = false, followKey = false;
    if (pressed(VK_F8, followKey)) {
        s_settings.linkFollows = !s_settings.linkFollows;
        saveSettings();
        logLine("Link %s", s_settings.linkFollows ? "follows the drone" : "stays where he is");
    }
    readConditions();
    readLight();
    const RadioState radio = pollRadio();
    s_radioSticks = s_radioReady ? s_radioMap.read(radio) : Sticks{};
    s_radioActions.update(s_radioMap, radio);
    s_source.update(s_settings.sticks.apply(s_padRaw), s_radioSticks, s_radioReady);
    using Wish = RadioActions::Wish;
    const Wish radioLaunch = s_radioActions.wish(RadioMap::Launch);
    const bool radioAsks = radioLaunch == Wish::Swap || radioLaunch == (s_flying ? Wish::Off : Wish::On);
    if (radioAsks) {
        s_source.useRadio();
    }
    const uint32_t pad = std::exchange(s_padPressed, 0);
    const bool landing = radioAsks || (s_flying && (pad & kPadMinus) != 0);
    if ((pressed(VK_F7, flyKey) || std::exchange(s_testLaunch, false) || landing) && s_haveGameCamera && !s_follower.returning()) {
        if (s_flying) {
            endFlight("Landing");
        } else if (const char* event = activeEvent()) {
            logLine("No take-off during event %.60s", event);
        } else {
            s_flying = true;
            s_takeOffPose = DronePose::lookingAt(s_gameCameraPos, s_gameCameraTarget);
            s_drone.cameraTilt = static_cast<float>(s_settings.cameraTilt);
            s_drone.choose(s_settings.model);
            s_drone.spawn(s_takeOffPose);
            s_airflow.reset();
            s_tracked.clear();
            s_struck = s_atEdge = false;
            s_chase.reset(s_drone.pose());
            s_chase.beginStep(s_drone, 0);
            publish();
            s_follower.takeOff(linkPosition());
            logLine("Take-off at %.1f %.1f %.1f", s_shown.pos.x, s_shown.pos.y, s_shown.pos.z);
        }
    }
    // Link was moved far away (warp, death...): don't drag the drone across the map.
    if (s_flying && !s_follower.returning()
        && length(FlightArea::around(linkPosition()).clamp(s_shown.pos) - s_shown.pos) > 50.0f) {
        endFlight("Link is too far away");
    }
    if (s_follower.returning() && !s_follower.beginReturnStep(dt)) {
        s_flying = false;
        s_protectLeft = 3.0f;
        const Vec3 link = linkPosition();
        logLine("Link is back at %.1f %.1f %.1f", link.x, link.y, link.z);
    }
    cemu::writeU32(shared + kSharedProtectLink, s_flying || s_protectLeft > 0 ? 1 : 0);
    cemu::writeU32(shared + kSharedBlockEvents, s_flying || s_protectLeft > 0 ? 1 : 0);
    const int weather = s_settings.weather;
    const bool snow = weather == static_cast<int>(Weather::Snow) || weather == static_cast<int>(Weather::HeavySnow);
    cemu::writeU32(shared + kSharedCold, weather < 0 ? 0 : snow ? 1 : 2);
    shareAim(shared);
    if (!s_flying) {
        return;
    }
    if (s_follower.returning()) {
        s_step = Step::Done;
        s_shown = s_takeOffPose;
        s_shown.pos = s_takeOffPose.pos + (s_follower.travelPosition() - s_follower.home());
        s_view = s_body = s_shown;
        cpu->gpr[3] = advance(scratch);
        return;
    }
    if (now - s_lastReport > std::chrono::seconds(5)) {
        s_lastReport = now;
        const Vec3 link = linkPosition();
        const char* event = activeEvent();
        logLine("Flying: position %.1f %.1f %.1f, speed %.1f m/s, step %.1f ms, Link at %.1f %.1f %.1f, state %08X, event %.60s",
            s_shown.pos.x, s_shown.pos.y, s_shown.pos.z, length(s_drone.velocity()), dt * 1000.0f,
            link.x, link.y, link.z, cemu::readU32(s_player + kPlayerMoveBits), event ? event : "none");
        const Air& air = s_drone.air;
        logLine("  weather %d, game wind %.1f, at the drone %.1f %.1f %.1f, rain %.2f", static_cast<int>(s_conditions.weather),
            s_conditions.windSpeed, air.wind.x, air.wind.y, air.wind.z, air.rain);
        const Sticks& used = s_source.radio() ? s_radioSticks : s_padRaw;
        logLine("  sticks: throttle %.2f yaw %.2f pitch %.2f roll %.2f, %s", used.throttle, used.yaw, used.pitch, used.roll,
            s_source.radio() ? "radio" : now - s_padTime < std::chrono::milliseconds(250) ? "pad ok" : "pad not seen");
    }
    if (s_menu.open()) { // the drone waits, frozen in place
        s_tracked.clear();
        s_drone.choose(s_settings.model);
        s_drone.cameraTilt = static_cast<float>(s_settings.cameraTilt);
        if (s_settings.chase) { // the camera still finds its place, to see the drone being chosen
            s_chase.beginStep(s_drone, dt);
            s_step = Step::Look;
            cpu->gpr[3] = advance(scratch);
        } else {
            publish();
        }
        return;
    }
    static bool modeKey = false, recoverKey = false, viewKey = false, tiltUpKey = false, tiltDownKey = false;
    const auto wanted = [](RadioMap::Action action, bool key, bool now) { // what a setting becomes
        const Wish wish = s_radioActions.wish(action);
        return wish == Wish::On || wish == Wish::Off ? wish == Wish::On : (key || wish == Wish::Swap) != now;
    };
    const bool chase = wanted(RadioMap::View, pressed('V', viewKey) || (pad & kPadY), s_settings.chase);
    if (chase != s_settings.chase) {
        s_settings.chase = chase;
        s_chase.reset(s_drone.pose());
        saveSettings();
        logLine("View %s", s_settings.chase ? "from behind" : "from the drone");
    }
    const bool acro = wanted(RadioMap::Mode, pressed('M', modeKey) || (pad & kPadA), s_settings.acro);
    if (acro != s_settings.acro && !s_drone.frame().assisted) {
        s_settings.acro = acro;
        saveSettings();
        logLine("Mode %s", s_settings.acro ? "Acro" : "Angle");
    }
    const Wish recover = s_radioActions.wish(RadioMap::Recover);
    if (pressed('R', recoverKey) || (pad & kPadX) || recover == Wish::On || recover == Wish::Swap) {
        s_drone.recover();
    }
    const float tilt = axis(pressed(VK_PRIOR, tiltUpKey) || (pad & kPadUp), pressed(VK_NEXT, tiltDownKey) || (pad & kPadDown));
    if (tilt != 0) {
        s_settings.cameraTilt += static_cast<int>(tilt) * 5;
        s_settings.clamp();
        saveSettings();
    }
    s_drone.choose(s_settings.model);
    s_drone.mode = s_settings.acro ? FlightMode::Acro : FlightMode::Angle;
    s_drone.cameraTilt = static_cast<float>(s_settings.cameraTilt);
    s_drone.maxTilt = static_cast<float>(s_settings.maxTilt);
    s_drone.maxRate = static_cast<float>(s_settings.maxRate);
    s_drone.speed = s_settings.flightSpeed / 100.0f;
    s_drone.realistic = s_settings.realistic;
    s_drone.realThrottle = s_settings.realThrottle;
    if (s_settings.realistic) {
        takeStrikes(dt);
    }
    s_step = Step::Fly;
    s_airflow.beginStep(s_drone.pose().pos, s_conditions, dt);
    s_drone.air = s_airflow.air();
    s_drone.beginStep(readSticks(dt), dt);
    cpu->gpr[3] = advance(scratch);
}

// For automatic tests: with BOTWFPV_TEST_PAD set, buttons and sticks come from that text file. Its top bit is F7.
void injectTestPad(uint32_t samples, uint32_t count) {
    static const std::wstring path = [] {
        wchar_t value[1024] = {};
        return std::wstring(value, GetEnvironmentVariableW(L"BOTWFPV_TEST_PAD", value, 1024));
    }();
    if (path.empty()) {
        return;
    }
    static uint32_t hold = 0, before = 0;
    static float sticks[4] = {};
    std::FILE* file = _wfsopen(path.c_str(), L"r", _SH_DENYNO);
    if (file) {
        uint32_t h;
        float s[4];
        if (fscanf_s(file, "%x %f %f %f %f", &h, &s[0], &s[1], &s[2], &s[3]) == 5) {
            hold = h;
            std::copy(s, s + 4, sticks);
        }
        std::fclose(file);
    }
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t sample = samples + i * kPadSize;
        cemu::writeU32(sample + kPadHold, hold);
        cemu::writeU32(sample + kPadPressed, i == count - 1 ? hold & ~before : 0);
        cemu::writeU32(sample + kPadReleased, i == count - 1 ? before & ~hold : 0);
        for (uint32_t k = 0; k < 4; ++k) cemu::writeFloat(sample + kPadLeft + k * 4, sticks[k]);
    }
    s_testLaunch = s_testLaunch || (hold & ~before) >> 31;
    before = hold;
}

// The game just read a pad: r3 = number of samples, r30 = samples, newest first. During a flight or
// with the menu open, the game is told nothing is touched.
void hook_FpvPad(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t samples = cpu->gpr[30];
    const uint32_t count = cpu->gpr[3];
    static uint32_t lastDevice = 0; // four pads are read one after the other, only report real ones
    if (count - 1 < 16 && cemu::readU32(samples + kPadError) == 0 && cemu::memoryBase[samples + kPadDevice] != lastDevice) {
        lastDevice = cemu::memoryBase[samples + kPadDevice];
        logLine("Pad found, type %u%s", lastDevice, lastDevice == kPadDevicePro ? "" : " (only the Wii U Pro Controller can fly)");
    }
    if (count == 0 || count > 16 || cemu::readU32(samples + kPadError) != 0
        || cemu::memoryBase[samples + kPadDevice] != kPadDevicePro) {
        return;
    }
    std::scoped_lock lock(s_mutex);
    const auto now = Clock::now();
    injectTestPad(samples, count);
    const uint32_t hold = cemu::readU32(samples + kPadHold);
    const bool flying = s_flying && now - s_lastTick < std::chrono::milliseconds(300);
    const uint32_t newKeys = s_padCaptured ? hold & ~s_padHold : 0;
    s_padRaw = { cemu::readFloat(samples + kPadLeft + 4), cemu::readFloat(samples + kPadLeft),
        cemu::readFloat(samples + kPadRight + 4), cemu::readFloat(samples + kPadRight) };
    s_menu.sample(s_padRaw);
    if (s_menu.open()) {
        const std::pair<uint32_t, Menu::Key> keys[] = { { kPadUp, Menu::Key::Up }, { kPadDown, Menu::Key::Down },
            { kPadLeftKey, Menu::Key::Left }, { kPadRightKey, Menu::Key::Right }, { kPadA, Menu::Key::Accept },
            { kPadB, Menu::Key::Back }, { kPadPlus, Menu::Key::Toggle } };
        for (const auto& [button, key] : keys) {
            if (newKeys & button) s_menu.key(key);
        }
    } else if (flying && (newKeys & kPadPlus)) {
        s_menu.key(Menu::Key::Toggle);
    } else if (flying) {
        s_padSticks = s_settings.sticks.apply(s_padRaw);
        s_padPressed |= newKeys;
        s_padTime = now;
    }
    s_padHold = hold;
    // After landing, wait until the buttons are released or the game would react to them.
    s_padCaptured = flying || s_menu.open() || (s_padCaptured && (hold & ~kPadStickDirections) != 0);
    if (s_padCaptured) {
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t sample = samples + i * kPadSize;
            std::memset(cemu::memoryBase + sample + kPadHold, 0, kPadRight + 8 - kPadHold);
        }
    }
}

// An actor may be about to notice something. r3 = its awareness, r4 = sense, r5 = position, r6 = what,
// r7 = its transform. r11 = room for a position and a transform. Returns 1 in r12 when nothing is noticed.
void hook_FpvSense(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    cpu->gpr[12] = 0;
    std::scoped_lock lock(s_mutex);
    if (!s_flying || !linksToPlayer(cpu->gpr[6] + kSensedActorLink)) {
        return;
    }
    // The game only checks hearing when Link makes a noise, but checks sight all the time: the curious ones
    // hear the drone each time they would have seen it.
    if (s_settings.enemies == Enemies::Curious && cpu->gpr[4] == 0) {
        cpu->gpr[4] = kSenseSound;
    }
    const bool noticed = !s_follower.returning()
        && (s_settings.enemies == Enemies::Attack || (s_settings.enemies == Enemies::Curious && cpu->gpr[4] == kSenseSound));
    static Clock::time_point lastLog[2][4];
    const auto now = Clock::now();
    if (auto& last = lastLog[noticed][cpu->gpr[4] & 3]; now - last > std::chrono::seconds(10)) {
        last = now;
        const uint32_t actor = cemu::readU32(cpu->gpr[3] + kAwarenessActor);
        logLine("%.40s %s the drone, sense %u", cemu::isHeapPointer(actor) ? gameString(cemu::readU32(actor + kActorName)) : "?",
            noticed ? "notices" : "ignores", cpu->gpr[4]);
    }
    if (!noticed) {
        cpu->gpr[12] = 1;
        return;
    }
    // They notice the drone where it is, not hidden Link.
    const uint32_t room = cpu->gpr[11];
    cemu::writeVec3(room, s_shown.pos);
    std::memcpy(cemu::memoryBase + room + 12, cemu::memoryBase + cpu->gpr[7], 48);
    cemu::writeFloat(room + 12 + 12, s_shown.pos.x);
    cemu::writeFloat(room + 12 + 28, s_shown.pos.y);
    cemu::writeFloat(room + 12 + 44, s_shown.pos.z);
    cpu->gpr[5] = room;
    cpu->gpr[7] = room + 12;
}

// Same, for the point they look at: r1 + 8, of what r26 describes
void hook_FpvSenseEye(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    std::scoped_lock lock(s_mutex);
    if (s_flying && linksToPlayer(cpu->gpr[26] + kSensedActorLink)) {
        cemu::writeVec3(cpu->gpr[1] + 8, s_shown.pos);
        if (cemu::readU32(cpu->gpr[25] + kSensorType) == kHearingSensor) { // the propellers, not Link's feet
            cpu->fpr[31].fp0 = kDroneNoise;
        }
    }
}

// The game just chose the weather: r26 = its choice, r30 = weather manager
void hook_FpvWeather(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    cpu->gpr[0] = cemu::memoryBase[cpu->gpr[30] + kWeatherCurrent]; // replaced instruction
    std::scoped_lock lock(s_mutex);
    if (s_settings.weather >= 0) {
        cpu->gpr[26] = static_cast<uint32_t>(s_settings.weather);
    }
    static uint32_t last = 0xFF;
    if (cpu->gpr[0] != last) {
        last = cpu->gpr[0];
        logLine("Weather is now %u, player's choice %d", last, s_settings.weather);
    }
}

// r3 = scratch, r4 = whether the ray hit
void hook_FpvRayResult(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t scratch = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    const bool hit = (cpu->gpr[4] & 0xFF) != 0;
    const Vec3 hitPos = cemu::readVec3(scratch + kRayHit);
    switch (s_rayOwner) {
        case RayOwner::Drone: s_drone.rayResult(hit, hitPos); break;
        case RayOwner::Air: s_airflow.rayResult(hit, hitPos); break;
        case RayOwner::Camera:
            s_chase.rayResult(hit, hitPos);
            publish();
            break;
        case RayOwner::Link: s_follower.rayResult(hit, hitPos); break;
    }
    cpu->gpr[3] = advance(scratch);
}

// r3 = transform of Link's physics body (3x4), changed to put his feet at s_linkTarget
void hook_FpvLinkTransform(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t transform = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    const Vec3 link = linkPosition();
    const Vec3 body{ cemu::readFloat(transform + 12), cemu::readFloat(transform + 28), cemu::readFloat(transform + 44) };
    // The body's origin may not be at his feet. A large difference only means he's still moving.
    Vec3 offset = body - link;
    if (!isFinite(offset) || length(offset) > 3.0f || s_follower.returning()) {
        offset = {};
    }
    const Vec3 pos = s_linkTarget + offset;
    cemu::writeFloat(transform + 12, pos.x);
    cemu::writeFloat(transform + 28, pos.y);
    cemu::writeFloat(transform + 44, pos.z);
    if (s_follower.returning()) {
        return; // every frame
    }
    static Clock::time_point lastLog;
    if (Clock::now() - lastLog < std::chrono::seconds(3)) {
        return;
    }
    lastLog = Clock::now();
    logLine("Link moved from %.1f %.1f %.1f to %.1f %.1f %.1f (body offset %.2f %.2f %.2f)",
        link.x, link.y, link.z, s_linkTarget.x, s_linkTarget.y, s_linkTarget.z, offset.x, offset.y, offset.z);
}

// An event (dialogue, cutscene...) is about to start while the drone flies. r29 = its description.
// Returns 1 in r3 to refuse it, the way the game does when it is busy.
void hook_FpvEventGate(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t info = cpu->gpr[29];
    std::scoped_lock lock(s_mutex);
    // No recent tick: Link isn't being played (loading, title screen), leave the game alone.
    const auto now = Clock::now();
    const bool block = now - s_lastTick < std::chrono::seconds(1);
    cpu->gpr[3] = block ? 1 : 0;
    static Clock::time_point lastLog;
    if (now - lastLog > std::chrono::seconds(20)) { // the game keeps trying
        lastLog = now;
        logLine("Event %s (%08X)", block ? "refused" : "allowed", info);
    }
}

// The model of an actor, its shadow included. A see-through model still has a shadow.
std::unordered_map<uint32_t, uint32_t> s_hiddenUnits; // and the views they had
void showModel(uint32_t actor, bool visible) {
    if (visible && s_hiddenUnits.empty()) {
        return;
    }
    const uint32_t model = cemu::readU32(actor + kActorModel);
    if (!cemu::isHeapPointer(model)) {
        return;
    }
    const uint32_t count = std::min(cemu::readU32(model + kModelUnitCount), 64u), units = cemu::readU32(model + kModelUnits);
    for (uint32_t i = 0; i < count && cemu::isHeapPointer(units); ++i) {
        const uint32_t entry = cemu::readU32(units + i * 4), unit = cemu::isHeapPointer(entry) ? cemu::readU32(entry) : 0;
        if (!cemu::isHeapPointer(unit)) {
            continue;
        }
        const uint32_t views = cemu::readU32(unit + kUnitViews);
        if (!visible && views >> 16) {
            s_hiddenUnits[unit] = views & 0xFFFF0000;
            cemu::writeU32(unit + kUnitViews, views & 0xFFFF);
        } else if (const auto hidden = s_hiddenUnits.find(unit); visible && hidden != s_hiddenUnits.end()) {
            cemu::writeU32(unit + kUnitViews, views | hidden->second);
            s_hiddenUnits.erase(hidden);
        }
    }
}

// Replaces Actor::setOpacity while Link is protected. r3 = actor, f1 = opacity
void hook_FpvSetOpacity(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t actor = cpu->gpr[3];
    float opacity = static_cast<float>(cpu->fpr[1].fp0);
    {
        std::scoped_lock lock(s_mutex);
        if (belongsToLink(actor)) {
            const bool hidden = linkHidden();
            if (hidden) {
                opacity = 0;
            }
            // The game also makes him see-through when he is far from the camera: no shadow on its own.
            showModel(actor, !s_flying || opacity > 0);
        }
    }
    if (cemu::readFloat(actor + kActorOpacity) != opacity) {
        cemu::writeFloat(actor + kActorOpacity, opacity);
        cemu::memoryBase[actor + kActorOpacityChanged] = 1;
    }
}

// r6 = an actor of the game's actor list
void hook_FpvActor(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t actor = cpu->gpr[6];
    if (!cemu::isHeapPointer(actor)) {
        return;
    }
    const uint32_t name = cemu::readU32(actor + kActorName);
    if (name < 0x10000000 || name >= 0x50000000) {
        return;
    }
    if (std::strncmp(gameString(name), "GameROMPlayer", 14) == 0 && s_player.exchange(actor) != actor) {
        std::scoped_lock lock(s_mutex);
        s_hiddenUnits.clear();
        s_flying = false; // another Link (save loaded): nothing to bring back
        s_follower.takeOff({});
        logLine("Found Link at %08X", actor);
    }
}

// r31 = camera actor. Runs before culling, so the game loads and draws what the drone looks at.
void hook_FpvGameplayCamera(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t camera = cpu->gpr[31];
    std::scoped_lock lock(s_mutex);
    if (cameraIsOurs()) {
        cemu::writeVec3(camera + kCameraPos, s_view.pos);
        cemu::writeVec3(camera + kCameraTarget, s_view.pos + s_view.fwd * 5.0f);
        const float fieldOfView = cemu::readFloat(camera + kCameraFieldOfView);
        s_fieldOfView = fieldOfView > 0.3f && fieldOfView < 2.2f ? fieldOfView : 1.1345f;
        return;
    }
    s_gameCameraPos = cemu::readVec3(camera + kCameraPos);
    s_gameCameraTarget = cemu::readVec3(camera + kCameraTarget);
    s_haveGameCamera = isFinite(s_gameCameraPos) && isFinite(s_gameCameraTarget);
}

// r3 = the game's render camera, r12 = our copy. Returns the one to use in r3.
void hook_FpvRenderCamera(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t in = cpu->gpr[3];
    const uint32_t out = cpu->gpr[12];
    std::scoped_lock lock(s_mutex);
    if (!cameraIsOurs()) {
        return;
    }
    std::memcpy(cemu::memoryBase + out, cemu::memoryBase + in, kLookAtSize);

    // View matrix, 3 rows of 4: the camera looks along -Z.
    s_rendered = { s_view, s_body };
    const Vec3 rows[3] = { s_view.right(), s_view.up, -s_view.fwd };
    for (uint32_t i = 0; i < 3; ++i) {
        cemu::writeVec3(out + i * 16, rows[i]);
        cemu::writeFloat(out + i * 16 + 12, -dot(rows[i], s_view.pos));
    }
    cemu::writeVec3(out + kLookAtPos, s_view.pos);
    cemu::writeVec3(out + kLookAtAt, s_view.pos + s_view.fwd);
    cemu::writeVec3(out + kLookAtUp, s_view.up);
    cpu->gpr[3] = out;
}
}

std::vector<Menu::Line> pollMenu() {
    std::scoped_lock lock(s_mutex);
    static bool toggleKey = false;
    if (pressed(VK_F6, toggleKey)) {
        s_menu.key(Menu::Key::Toggle);
    }
    static std::pair<int, Menu::Key> keys[] = { { VK_UP, Menu::Key::Up }, { VK_DOWN, Menu::Key::Down }, { VK_LEFT, Menu::Key::Left },
        { VK_RIGHT, Menu::Key::Right }, { VK_RETURN, Menu::Key::Accept }, { VK_BACK, Menu::Key::Back } };
    static bool down[std::size(keys)] = {};
    for (size_t i = 0; i < std::size(keys); ++i) {
        if (pressed(keys[i].first, down[i])) s_menu.key(keys[i].second); // ignored while it is closed
    }
    static Clock::time_point lastPicture;
    const auto picture = Clock::now();
    const RadioState radio = pollRadio();
    s_menu.radio(radio, s_radioReady, std::clamp(std::chrono::duration<float>(picture - lastPicture).count(), 0.0f, 0.1f));
    lastPicture = picture;
    if (RadioMap learnt; s_menu.takeRadio(learnt)) {
        s_radioMap = learnt;
        s_radioReady = learnt.complete();
        s_radioActions.forget();
        logLine("Radio set up%s", learnt.save(radioFile(radio).c_str()) ? "" : ", but it could not be saved");
    }
    if (s_menu.takeChanged()) {
        saveSettings();
    }
    if (!s_menu.open()) {
        return {};
    }
    static Clock::time_point lastStatus;
    const auto now = Clock::now();
    if (now - lastStatus > std::chrono::milliseconds(500)) {
        lastStatus = now;
        wchar_t text[128] = L"";
        if (now - s_lastTick < std::chrono::seconds(1)) {
            swprintf_s(text, L"Game wind: %.0f km/h", s_conditions.windSpeed * 3.6f);
            s_menu.status = text;
            if (s_flying) {
                swprintf_s(text, L"     At the drone: %.0f km/h", length(s_drone.air.wind) * 3.6f);
                s_menu.status += text;
            }
        } else {
            s_menu.status.clear();
        }
    }
    return s_menu.lines();
}

bool pollHud(HudData& out) {
    std::scoped_lock lock(s_mutex);
    if (!cameraIsOurs() || s_follower.returning() || s_menu.open() || !s_settings.display) {
        return false;
    }
    const Vec3 velocity = s_drone.velocity();
    out.weather = s_conditions.weather;
    out.speed = length(velocity);
    out.model = s_settings.model;
    out.acro = s_settings.acro;
    out.chase = s_settings.chase;
    out.realistic = s_settings.realistic;
    out.power = s_drone.motors();
    out.stunned = s_settings.realistic ? s_drone.stunned() : 0;
    out.struck = s_struck;
    out.atEdge = s_atEdge;
    out.topSpeed = s_drone.frame().topSpeed * s_settings.flightSpeed / 100.0f; // full forward, level
    out.climb = velocity.y;
    out.aboveGround = s_airflow.ground() >= 0;
    out.altitude = out.aboveGround ? s_airflow.ground() : s_shown.pos.y - s_takeOffPose.pos.y;
    const Vec3 wind = s_drone.air.wind;
    out.windSpeed = std::hypot(wind.x, wind.z);
    // Seen from above. Looking straight up or down there is no "ahead": keep the last one.
    static Vec3 ahead{ 0, 0, -1 };
    const Vec3 nose = s_drone.pose().fwd, flat{ nose.x, 0, nose.z };
    if (length(flat) > 0.15f) {
        ahead = normalize(flat);
    }
    if (out.windSpeed > 0.1f) {
        out.windAngle = std::atan2(wind.x * -ahead.z + wind.z * ahead.x, wind.x * ahead.x + wind.z * ahead.z);
    }
    return true;
}

bool pollDrone(DroneView& out) {
    std::scoped_lock lock(s_mutex);
    if (!cameraIsOurs() || s_follower.returning() || !s_settings.chase) {
        return false;
    }
    static Clock::time_point last;
    static float turned = 0;
    const auto now = Clock::now();
    turned = std::fmod(turned + std::min(0.1f, std::chrono::duration<float>(now - last).count()) * (20 + 45 * s_drone.motors()), 6.2831853f);
    last = now;
    out.model = s_settings.model;
    out.drone = s_rendered.body;
    out.camera = s_rendered.view;
    out.fieldOfView = s_fieldOfView;
    out.motors = s_drone.motors();
    out.turned = turned;
    out.ground = s_airflow.ground();
    out.sun = s_light.from;
    out.sunlight = s_light.sun;
    out.daylight = s_light.day;
    return true;
}

void installHooks() {
    static std::once_flag once;
    std::call_once(once, [] {
        logLine("BOTW FPV " BOTWFPV_VERSION);
        if (!cemu::init()) {
            logLine("This program isn't a compatible Cemu, nothing installed");
            return;
        }
        cemu::registerHle("hook_FpvTick", hook_FpvTick);
        s_settings.load(besideDll(L"BotwFpv.ini").c_str());
        cemu::registerHle("hook_FpvPad", hook_FpvPad);
        cemu::registerHle("hook_FpvWeather", hook_FpvWeather);
        cemu::registerHle("hook_FpvSense", hook_FpvSense);
        cemu::registerHle("hook_FpvSenseEye", hook_FpvSenseEye);
        cemu::registerHle("hook_FpvRayResult", hook_FpvRayResult);
        cemu::registerHle("hook_FpvLinkTransform", hook_FpvLinkTransform);
        cemu::registerHle("hook_FpvSetOpacity", hook_FpvSetOpacity);
        cemu::registerHle("hook_FpvEventGate", hook_FpvEventGate);
        cemu::registerHle("hook_FpvActor", hook_FpvActor);
        cemu::registerHle("hook_FpvGameplayCamera", hook_FpvGameplayCamera);
        cemu::registerHle("hook_FpvRenderCamera", hook_FpvRenderCamera);
        startRadio();
        logLine("Hooks registered");
    });
}
