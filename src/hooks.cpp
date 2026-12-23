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
#include "betaflight.h"
#include "chase_camera.h"
#include "drone.h"
#include "link_follower.h"
#include "log.h"
#include "radio_device.h"
#include "settings.h"
#include "sound.h"
#include "game_sound.h"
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
constexpr uint32_t kRayHitCollidable = 0x9C; // Havok's, in the query that follows. Only when the ray hit
constexpr uint32_t kCollidableOwner = 0x10, kHavokBody = 0x0C; // from it to its Havok body, then to the game's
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
// Where the maps show Link, and which way he looks
constexpr uint32_t kSharedMapPoint = 0x5C, kSharedMapAhead = 0x68;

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
constexpr uint32_t kPlayerPlaceInstance = 0x1046BDD8, kPlayerPlacePoint = 0x58; // what the maps read: position, then direction
// Event manager, and the event being played
constexpr uint32_t kEventMgrInstance = 0x1046D3AC;
constexpr uint32_t kActiveEvent = 0x175B0;
constexpr uint32_t kEventName = 0x34;
constexpr uint32_t kStartedFlow = 0x34, kStartedName = 0x14; // of the description of one about to start
// Player: links to the actors he carries and wears
constexpr uint32_t kPlayerWeapons = 0x7CC, kWeaponStride = 0x10;
constexpr uint32_t kPlayerArmors = 0x1D94 + 0x08, kArmorStride = 0x0C;
constexpr uint32_t kLinkedActors = 6; // of each
constexpr uint32_t kProcLinkId = 0x04, kProcLinkAcquired = 0x08;
constexpr uint32_t kProcLinkDataId = 0x3C, kProcLinkDataActor = 0x40;
// ActCamera, final camera
constexpr uint32_t kCameraPos = 0x5C0;
constexpr uint32_t kCameraTarget = 0x5CC;
// sead::LookAtCamera
constexpr uint32_t kLookAtSize = 0x58;
constexpr uint32_t kLookAtPos = 0x34;
constexpr uint32_t kLookAtAt = 0x40;
constexpr uint32_t kLookAtUp = 0x4C;
// agl::lyr::Layer, and its sead::PerspectiveProjection: near, far, field of view
constexpr uint32_t kLayerProjection = 0x4C, kProjectionNear = 0x94;

// KPADStatus of a Wii U Pro Controller
constexpr uint32_t kPadSize = 0xF0, kPadDevice = 0x5C;
constexpr uint8_t kPadDevicePro = 31;
constexpr uint32_t kPadHold = 0x60, kPadPressed = 0x64, kPadReleased = 0x68, kPadLeft = 0x6C, kPadRight = 0x74;
constexpr uint32_t kPadUp = 0x1, kPadLeftKey = 0x2, kPadX = 0x8, kPadA = 0x10, kPadY = 0x20, kPadB = 0x40, kPadPlus = 0x400, kPadMinus = 0x1000, kPadDown = 0x4000, kPadRightKey = 0x8000;
constexpr uint32_t kPadL = 0x2000, kPadR = 0x200, kPadZR = 0x4;
constexpr uint32_t kPadStickDirections = 0x3FC0000; // sticks as buttons
// Answers of the bombs hook and its block on the stack, must match FpvBomb in the .asm
constexpr uint32_t kBombDrop = 1, kBombDetonate = 2, kBombThrow = 3, kBombBeam = 4, kBombRead = 5;
constexpr uint32_t kBombThere = 0x00, kBombWait = 0x08, kBombSlot = 0x10, kBombActor = 0x14, kBombBody = 0x18, kBombSpeed = 0x1C, kBombMatrix = 0x28, kBeamActor = 0x58;

// An actor's damage manager
constexpr uint32_t kDamageActor = 0x08, kDamageDirection = 0xB0, kDamageFlags = 0x18E;
constexpr uint16_t kDamageHasDirection = 0x40; // thrown towards kDamageDirection
constexpr uint32_t kReactStagger = 1, kReactThrown = 2; // of the game's reactions to a blow

// What the game's pad code keeps next to its 16 samples
constexpr uint32_t kPadCount = 0xF00, kPadError = 0xF04;

// Awareness: how actors notice each other
constexpr uint32_t kAwarenessActor = 0x220;   // the one who is looking
constexpr uint32_t kSensedActorLink = 0x04;   // of the description of what may be noticed
constexpr uint32_t kSenseSound = 1;           // 0 = sight, 2 = fear, 3 = touch
// Loudness: from 0.5 they come and look, above 10 they are sure it is an enemy. Fades with distance.
constexpr double kDroneNoise = 5.0;
constexpr float kHuntDistance = 25.0f; // m, the game asks for those much further away too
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

constexpr float kDrawnSize = 1.4f; // the drone seen from behind: at its real size, it was hard to see

using Clock = std::chrono::steady_clock;

std::mutex s_mutex; // the game runs these hooks from several threads
Drone s_drone;
DronePose s_shown;  // last finished step, from the drone's own camera
struct { Vec3 from{ 0.35f, 0.85f, 0.4f }; float sun = 0.4f, day = 0.8f; } s_light; // on the drone seen from behind
DronePose s_view;   // what the renderer sees: the same, or from behind
DronePose s_body;   // the drone itself
ChaseCamera s_chase;
struct { DronePose view, body, eye; } s_rendered; // in the last picture asked for
float s_fieldOfView = 1.1345f;
float s_nearest = 1, s_farthest = 25000; // m, what the game draws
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
Betaflight& s_betaflight = *new Betaflight; // never destroyed, its thread may still use it
Airflow s_airflow;
Conditions s_conditions;
// The two Sheikah bombs, round then cube
struct BombSlot {
    BombState state = BombState::Ready;
    bool asked = false;         // its button was pressed
    uint32_t actor = 0;         // just dropped: still has to get the speed of the drone
    uint32_t out = 0;           // the drone goes through it for as long as it is there
    int tries = 0;
    Vec3 speed;
    Clock::time_point dropped;
};
BombSlot s_bombs[2];
Clock::time_point s_bombsSeen;  // the game asked what to do with them

// Enemies the drone ran into, until the game takes the blow into account
struct Rammed {
    int damage = 0; // 0 = taken
    Vec3 direction;
    Clock::time_point time;
};
std::unordered_map<uint32_t, Rammed> s_rammed;

// The laser of the Sheikah drone: the beam of the Guardians, shot where the camera looks
constexpr uint32_t kActorVtable = 0xE8, kBeamVtable = 0x10000C34, kBeamTail = 0x86C; // where its trail begins
struct Laser {
    static constexpr float kReach = 300, kChargeTime = 0.7f, kCoolTime = 0.9f; // m, s
    float charge = 0;          // 0 = idle, up to 1
    float cooling = 0;         // 1..0
    bool ready = false;        // to be shot, as soon as the game asks
    bool look = false;         // the aim has to be measured in this step
    float distance = -1;       // m from the camera, below 0 = nothing within reach
    int tries = 0;             // the game may still be loading it
    uint32_t beam = 0;         // the last one shot, while it flies
    Clock::time_point shot;
};
Laser s_laser;
enum class RayOwner { Drone, Air, Camera, Link, Aim } s_rayOwner = RayOwner::Drone;

// Pad 1, read where the game reads it
Sticks s_padRaw;
Sticks s_padSticks;             // calibrated
uint32_t s_padHold = 0;
uint32_t s_padPressed = 0;      // since the last flight step
bool s_padCaptured = false;     // the game doesn't see the pad
Clock::time_point s_padTime;
RadioActions::Wish s_recordWish = RadioActions::Wish::None;
bool s_launchAsked = false;     // outside of a flight step: while the game loads, or by a test
constexpr auto kLoadingLimit = std::chrono::seconds(30);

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
        s_radioMap.useDjiButtons(state.vendor, state.product);
        if (id != 0) logLine("Radio %08x %s", id, s_radioReady ? "ready" : "must be set up in the menu");
    }
    static uint32_t seen = 0;
    for (uint32_t fresh = state.buttons & ~seen, i = 0; i < 32; ++i) {
        if (fresh >> i & 1) logLine("Radio button %u, first press", i + 1);
    }
    seen |= state.buttons;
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

bool pressedScan(UINT scanCode, bool& wasDown) {
    return pressed(static_cast<int>(MapVirtualKeyW(scanCode, MAPVK_VSC_TO_VK)), wasDown);
}

bool isPlayerController(uint32_t controller) {
    const uint32_t player = s_player;
    if (!cemu::isHeapPointer(player)) {
        return false;
    }
    const uint32_t physics = cemu::readU32(player + kActorPhysics);
    return cemu::isHeapPointer(physics) && cemu::readU32(physics + kPhysicsController) == controller;
}

Vec3 positionOf(uint32_t actor) {
    const uint32_t matrix = actor + kActorMatrix;
    return { cemu::readFloat(matrix + 12), cemu::readFloat(matrix + 28), cemu::readFloat(matrix + 44) };
}

Vec3 linkPosition() { return positionOf(s_player); }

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

// The pupil of the Sheikah drone
Vec3 muzzle(const DronePose& body, float size) { return body.pos + (body.fwd * 0.076f + body.up * 0.0305f) * size; }

// Where the beam and the red light before it come from: the drone as it is drawn or, from inside, just under the picture.
Vec3 beamStart(const DronePose& body, const DronePose& eye) {
    return s_settings.chase ? muzzle(body, kDrawnSize) : eye.pos + eye.fwd * 0.8f - eye.up * 0.5f;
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

// In flight the game's menus can't be opened: it only stops Link to load what is around him, when the drone
// is faster than that. Past the limit, something else is going on: give everything back to the game.
bool inFlight() { return s_flying && Clock::now() - s_lastTick < kLoadingLimit; }
bool loading() { return inFlight() && Clock::now() - s_lastTick > std::chrono::milliseconds(300); }

void saveSettings() {
    if (!s_settings.save(besideDll(L"BotwFpv.ini").c_str())) {
        logLine("Could not save the settings");
    }
}

// Every picture: what is heard now
void pollSounds() {
    SoundScene scene;
    scene.volume = s_settings.sounds / 100.0f;
    scene.flying = inFlight() && !loading() && !s_follower.returning() && !s_menu.open();
    if (scene.flying) {
        scene.power = s_drone.motors();
        scene.reach = s_drone.frame().size * 0.8f; // props included
        scene.speed = length(s_drone.velocity() - s_drone.air.wind);
        scene.turn = std::min(1.0f, length(s_drone.spin()) / 9);
        scene.distance = s_settings.chase ? length(s_view.pos - s_body.pos) : 0;
    }
    sounds().scene(scene);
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
        || has("RockBall") || has("Rock_") || has("BarrelBomb") || has("Bomb_Weapon") || has("ForThrowing")) {
        out = Attack::Heavy;
    } else {
        return false;
    }
    return true;
}

// The first body of an actor that is in the world and that `wanted` accepts, from the name of its set and its own.
template <class Wanted>
uint32_t bodyInWorld(uint32_t actor, Wanted wanted) {
    const uint32_t physics = cemu::readU32(actor + kActorPhysics);
    if (!cemu::isHeapPointer(physics)) {
        return 0;
    }
    const uint32_t count = std::min(cemu::readU32(physics + kPhysicsSetCount), 16u), sets = cemu::readU32(physics + kPhysicsSets);
    for (uint32_t i = 0; i < count && cemu::isHeapPointer(sets); ++i) {
        const uint32_t set = cemu::readU32(sets + i * 4);
        if (!cemu::isHeapPointer(set)) {
            continue;
        }
        const char* setName = gameString(cemu::readU32(set + kSetName));
        const uint32_t bodyCount = std::min(cemu::readU32(set + kSetBodyCount), 16u), bodies = cemu::readU32(set + kSetBodies);
        for (uint32_t k = 0; k < bodyCount && cemu::isHeapPointer(bodies); ++k) {
            const uint32_t body = cemu::readU32(bodies + k * 4);
            if (!cemu::isHeapPointer(body) || !(cemu::readU32(body + kBodyFlags) & kBodyInWorld)) {
                continue;
            }
            const uint32_t havok = cemu::readU32(body + kBodyHavok);
            if (cemu::isHeapPointer(havok) && wanted(setName, gameString(cemu::readU32(havok + kHavokName) & ~1u), body)) {
                return body;
            }
        }
    }
    return 0;
}

// Is this actor exploding? Whatever explodes in the game has a body for it, only in the world during the blast.
bool explodes(uint32_t actor) {
    return bodyInWorld(actor, [](const char* set, const char* body, uint32_t) { return std::strcmp(set, "Atk") == 0 && std::strstr(body, "Explode"); }) != 0;
}

// Did the ray stop on a bomb the drone dropped?
bool hitOwnBomb(uint32_t scratch) {
    const uint32_t collidable = cemu::readU32(scratch + kRayHitCollidable);
    if (!cemu::isHeapPointer(collidable)) {
        return false;
    }
    const auto toOwner = static_cast<int8_t>(cemu::readU32(collidable + kCollidableOwner) >> 24);
    const uint32_t hit = cemu::readU32(collidable + toOwner + kHavokBody);
    return std::any_of(std::begin(s_bombs), std::end(s_bombs), [&](const BombSlot& bomb) {
        return bomb.out != 0 && bodyInWorld(bomb.out, [&](const char*, const char*, uint32_t body) { return body == hit; }) != 0;
    });
}

Placement placementOf(uint32_t actor) {
    const uint32_t matrix = actor + kActorMatrix;
    Placement place;
    for (uint32_t k = 0; k < 3; ++k) {
        place.axes[k] = { cemu::readFloat(matrix + k * 4), cemu::readFloat(matrix + 16 + k * 4), cemu::readFloat(matrix + 32 + k * 4) };
    }
    place.pos = positionOf(actor);
    return place;
}

// The room it takes, small when the game doesn't say.
Box boxOf(uint32_t actor) {
    const Vec3 scale = cemu::readVec3(actor + kActorScale), low = cemu::readVec3(actor + kActorBox), high = cemu::readVec3(actor + kActorBox + 12);
    const Box box{ { low.x * scale.x, low.y * scale.y, low.z * scale.z }, { high.x * scale.x, high.y * scale.y, high.z * scale.z } };
    if (!isFinite(box.min) || !isFinite(box.max) || length(box.max - box.min) > 15
        || box.min.x > box.max.x || box.min.y > box.max.y || box.min.z > box.max.z) {
        return { { -0.2f, -0.2f, -0.2f }, { 0.2f, 0.2f, 0.2f } };
    }
    return box;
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
        const Placement place = placementOf(actor);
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
        if (!attackOf(name, attack)
            || (now - s_laser.shot < std::chrono::seconds(2) && std::strcmp(name, "GuardianBeam") == 0)) {
            continue; // not what the drone just shot
        }
        Tracked& tracked = s_tracked[actor];
        const Placement before = std::exchange(tracked.place, place);
        const bool known = tracked.frame != 0 && tracked.frame == frame - 1;
        tracked.frame = frame;
        if (!known || now - tracked.lastHit < std::chrono::milliseconds(600)) {
            continue;
        }
        Box box = boxOf(actor);
        float slowest = kMinSpeed;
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
        sounds().play(Cue::Crash, hardest / 12);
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

// Which enemies will the drone run into during this step? They are hurt like by a horse.
void ramEnemies(float dt) {
    constexpr float kRange = 20, kLonger = 1.3f; // looks a little further than the step: its length changes
    const auto now = Clock::now();
    std::erase_if(s_rammed, [&](const auto& entry) { return now - entry.second.time > std::chrono::milliseconds(800); });
    const Vec3 drone = s_drone.pose().pos, velocity = s_drone.velocity();
    const float speed = length(velocity);
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    const int damage = ramDamage(s_drone.frame().mass, speed);
    if (damage == 0 || !cemu::isHeapPointer(manager)) {
        return;
    }
    const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
    uint32_t node = cemu::readU32(head + 4);
    for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
        const uint32_t actor = node - nodeOffset;
        if (!cemu::isHeapPointer(actor)) {
            break;
        }
        if (!(length(positionOf(actor) - drone) < kRange) || s_rammed.contains(actor)) {
            continue;
        }
        const char* name = gameString(cemu::readU32(actor + kActorName));
        if (std::strncmp(name, "Enemy_", 6) != 0) {
            continue;
        }
        const Placement place = placementOf(actor);
        const Box box = boxOf(actor);
        Hit hit;
        if (!sweptHit(place, place, box, drone, drone + velocity * (dt * kLonger), s_drone.radius(), dt, hit)) {
            continue;
        }
        s_rammed[actor] = { damage, velocity * (1 / speed), now };
        logLine("Rammed %.40s at %.0f m/s, damage %d", name, speed, damage);
        sounds().play(Cue::Ram, speed / 25);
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
    } else if (s_step == Step::Fly && std::exchange(s_laser.look, false)) {
        s_rayOwner = RayOwner::Aim;
        const DronePose eye = s_drone.cameraPose();
        ray = { eye.pos, eye.fwd * Laser::kReach };
    } else if (s_step == Step::Look) {
        s_rayOwner = RayOwner::Camera;
        ray = s_chase.ray();
    } else {
        s_rayOwner = RayOwner::Link;
        haveRay = s_follower.nextRay(ray);
    }
    if (haveRay) {
        cemu::writeU32(scratch + kRayExtraLayers, s_rayOwner == RayOwner::Drone || s_rayOwner == RayOwner::Aim ? kDroneLayers : kLayerWater); // never put Link under water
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
        sounds().play(Cue::Warning);
        logLine("Range limit at %.1f %.1f %.1f, Link at %.1f %.1f %.1f", pos.x, pos.y, pos.z, link.x, link.y, link.z);
    }
    s_atEdge = atEdge;
    if (s_settings.chase) {
        s_chase.beginStep(s_drone, s_dt);
        s_step = Step::Look; // published once the camera has its place
    } else {
        publish();
    }
    if (s_drone.impactSpeed() > 1.5f) {
        static Clock::time_point last;
        if (const auto now = Clock::now(); now - last > std::chrono::milliseconds(180)) {
            last = now;
            sounds().play(Cue::Crash, (s_drone.impactSpeed() - 1.5f) / 12);
        }
    }
    if (s_drone.impactSpeed() > 2.0f) {
        logLine("Impact at %.1f m/s, position %.1f %.1f %.1f", s_drone.impactSpeed(), s_drone.pose().pos.x, s_drone.pose().pos.y, s_drone.pose().pos.z);
    }
    if (s_settings.linkFollows) {
        s_follower.beginStep(linkPosition(), s_drone.pose().pos, s_dt);
    }
    return advance(scratch);
}

// The maps are centred on the drone. The arrow is its nose, the light its camera.
void shareMap(uint32_t shared) {
    const bool drone = s_flying && !s_follower.returning();
    static Vec3 ahead{ 0, 0, -1 }; // kept while the nose points straight up or down
    if (const Vec3 nose{ s_body.fwd.x, 0, s_body.fwd.z }; drone && length(nose) > 0.15f) {
        ahead = normalize(nose);
    }
    if (drone) {
        cemu::writeVec3(shared + kSharedMapPoint, s_body.pos);
        cemu::writeVec3(shared + kSharedMapAhead, ahead);
    } else { // on his way back, and just after
        const uint32_t place = cemu::readU32(kPlayerPlaceInstance);
        if (cemu::isHeapPointer(place)) {
            std::memcpy(cemu::memoryBase + shared + kSharedMapPoint, cemu::memoryBase + place + kPlayerPlacePoint, 24);
        }
    }
}

void endFlight(const char* why) {
    logLine("%s at %.1f %.1f %.1f, Link %s", why, s_shown.pos.x, s_shown.pos.y, s_shown.pos.z,
        s_follower.away() ? "goes back to his place" : "didn't move");
    sounds().play(Cue::Landing);
    if (s_follower.away()) {
        s_follower.startReturn(s_shown.pos);
    } else {
        s_flying = false;
        s_protectLeft = 1.0f; // the time to show him again: he may have been hidden, too far from the drone
    }
}

// Pressing is enough: it charges, then shoots. Held, it goes on.
void updateLaser(bool there, bool fire, float dt) {
    if (!there || s_drone.stunned() > 0) {
        s_laser.charge = 0;
        s_laser.ready = false;
        s_laser.look = there;
        return;
    }
    s_laser.look = true;
    s_laser.cooling = std::max(0.0f, s_laser.cooling - dt / Laser::kCoolTime);
    if (s_laser.charge == 0 && fire && s_laser.cooling == 0) {
        sounds().play(Cue::LaserCharge);
        s_laser.charge = 0.001f;
    } else if (s_laser.charge > 0 && !s_laser.ready) {
        s_laser.charge = std::min(1.0f, s_laser.charge + dt / Laser::kChargeTime);
        s_laser.ready = s_laser.charge >= 1;
        s_laser.tries = 0;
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
    if (s_settings.betaflight) { // ready long before the first flight
        s_betaflight.start(besideDll(L"libfpv\\libfpv.dll"), besideDll(L"Betaflight"), logLine);
    }
    s_menu.noBetaflight = s_betaflight.failed();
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
    const bool asked = pressed(VK_F7, flyKey) || std::exchange(s_launchAsked, false) || landing;
    if (asked && !s_haveGameCamera) {
        logLine("F7, but the game's camera was never seen: another graphic pack or mod may change it");
    }
    if (asked && s_haveGameCamera && !s_follower.returning()) {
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
            s_rammed.clear();
            for (BombSlot& bomb : s_bombs) bomb = {};
            s_laser = {};
            s_struck = s_atEdge = false;
            s_chase.reset(s_drone.pose());
            s_chase.beginStep(s_drone, 0);
            publish();
            s_follower.takeOff(linkPosition());
            sounds().play(Cue::TakeOff);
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
    shareMap(shared);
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
        logLine("  sticks: throttle %.2f yaw %.2f pitch %.2f roll %.2f, %s, %s", used.throttle, used.yaw, used.pitch, used.roll,
            s_drone.piloted() ? "Betaflight" : "simple model",
            s_source.radio() ? "radio" : now - s_padTime < std::chrono::milliseconds(250) ? "pad ok" : "pad not seen");
    }
    if (s_menu.open()) { // the drone waits, frozen in place
        s_laser = {};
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
        sounds().play(Cue::Switch);
        saveSettings();
        logLine("View %s", s_settings.chase ? "from behind" : "from the drone");
    }
    const bool acro = wanted(RadioMap::Mode, pressed('M', modeKey) || (pad & kPadA), s_settings.acro);
    if (acro != s_settings.acro && !s_drone.frame().assisted) {
        s_settings.acro = acro;
        sounds().play(Cue::Switch);
        saveSettings();
        logLine("Mode %s", s_settings.acro ? "Acro" : "Angle");
    }
    const Wish recover = s_radioActions.wish(RadioMap::Recover);
    if (pressed('R', recoverKey) || (pad & kPadX) || recover == Wish::On || recover == Wish::Swap) {
        s_drone.recover();
    }
    // A switch of the radio keeps tilting for as long as it is held.
    static float tiltWait = 0;
    const bool tiltUp = s_radioActions.held(RadioMap::TiltUp), tiltDown = s_radioActions.held(RadioMap::TiltDown);
    const bool tiltFirst = s_radioActions.wish(RadioMap::TiltUp) != Wish::None || s_radioActions.wish(RadioMap::TiltDown) != Wish::None;
    tiltWait -= dt;
    float tilt = axis(pressed(VK_PRIOR, tiltUpKey) || (pad & kPadUp), pressed(VK_NEXT, tiltDownKey) || (pad & kPadDown));
    if (tiltUp != tiltDown && (tiltFirst || tiltWait <= 0)) {
        tilt = tiltUp ? 1.0f : -1.0f;
        tiltWait = tiltFirst ? 0.4f : 0.15f;
    }
    if (const int before = s_settings.cameraTilt; tilt != 0) {
        s_settings.cameraTilt += static_cast<int>(tilt) * 5;
        s_settings.clamp();
        if (s_settings.cameraTilt != before) {
            sounds().play(Cue::Tilt);
            saveSettings();
        }
    }
    if (pad & kPadRightKey) s_recordWish = Wish::Swap;
    if (const Wish record = s_radioActions.wish(RadioMap::Record); record != Wish::None) s_recordWish = record;
    s_drone.choose(s_settings.model);
    s_drone.mode = s_settings.acro ? FlightMode::Acro : FlightMode::Angle;
    s_drone.cameraTilt = static_cast<float>(s_settings.cameraTilt);
    s_drone.maxTilt = static_cast<float>(s_settings.maxTilt);
    s_drone.maxRate = static_cast<float>(s_settings.maxRate);
    s_drone.speed = s_settings.flightSpeed / 100.0f;
    s_drone.realistic = s_settings.realistic;
    s_drone.realThrottle = s_settings.realThrottle;
    s_drone.pilot = s_settings.betaflight ? &s_betaflight : nullptr;
    if (s_settings.realistic) {
        takeStrikes(dt);
    }
    if (s_settings.ramming) {
        ramEnemies(dt);
    }
    static bool roundKey = false, cubeKey = false;
    // Radios without a button for the laser: the one of the round bomb shoots it.
    const RadioMap::Action trigger = s_radioMap.switches[RadioMap::Laser].used() ? RadioMap::Laser : RadioMap::RoundBomb;
    const bool laser = s_drone.frame().laser;
    const bool round = pressedScan(0x02, roundKey) || (pad & kPadL)
        || (s_radioActions.wish(RadioMap::RoundBomb) != Wish::None && !(laser && trigger == RadioMap::RoundBomb));
    const bool fire = (keyDown(VK_SPACE) && cemuHasFocus()) || (pad & kPadZR) || ((s_padHold & kPadZR) && now - s_padTime < std::chrono::milliseconds(250))
        || s_radioActions.held(trigger) || s_radioActions.wish(trigger) != Wish::None;
    updateLaser(laser, fire, dt);
    const bool cube = pressedScan(0x03, cubeKey) || (pad & kPadR) || s_radioActions.wish(RadioMap::CubeBomb) != Wish::None;
    s_bombs[0].asked = s_bombs[0].asked || round;
    s_bombs[1].asked = s_bombs[1].asked || cube;
    s_step = Step::Fly;
    s_airflow.beginStep(s_drone.pose().pos, s_conditions, dt);
    s_drone.air = s_airflow.air();
    s_drone.beginStep(readSticks(dt), dt);
    cpu->gpr[3] = advance(scratch);
}

// Where a bomb leaves the drone: under it, or behind when there is no room. Upright, turned like the drone.
void writeBombPlace(uint32_t matrix) {
    constexpr float kRoom = 0.5f; // of the biggest bomb, from its centre
    const DronePose& pose = s_drone.pose();
    const Vec3 ahead = normalize({ pose.fwd.x, 0, pose.fwd.z }, { 0, 0, 1 }), side = cross({ 0, 1, 0 }, ahead);
    const float below = s_drone.radius() + kRoom + 0.1f, ground = s_airflow.ground();
    Vec3 pos = pose.pos - Vec3{ 0, below, 0 };
    if (ground >= 0 && ground < below + kRoom) {
        pos = pose.pos - ahead * below + Vec3{ 0, std::max(0.0f, kRoom - ground), 0 };
    } else { // it stays still for its first frames: lower in a dive, or the drone would be on it already
        const float dive = std::max(0.0f, -s_drone.velocity().y) * 0.06f;
        pos.y -= ground >= 0 ? std::min(dive, ground - below - kRoom) : dive;
    }
    const Vec3 rows[3] = { { side.x, 0, ahead.x }, { side.y, 1, ahead.y }, { side.z, 0, ahead.z } };
    const float place[3] = { pos.x, pos.y, pos.z };
    for (uint32_t i = 0; i < 3; ++i) {
        cemu::writeVec3(matrix + i * 16, rows[i]);
        cemu::writeFloat(matrix + i * 16 + 12, place[i]);
    }
}


// The game shows what it is told here two steps later: where the drone will be by then.
DronePose soon(DronePose pose) {
    pose.pos = pose.pos + s_drone.velocity() * (2 * s_dt);
    return pose;
}

// The trail stays tied to the nose, or a fast drone would leave it behind.
void holdBeamTail(Vec3 start) {
    if (s_laser.beam == 0) return;
    if (Clock::now() - s_laser.shot > std::chrono::milliseconds(2500) || cemu::readU32(s_laser.beam + kActorVtable) != kBeamVtable) {
        s_laser.beam = 0;
        return;
    }
    cemu::writeVec3(s_laser.beam + kBeamTail, start);
}

// Where the beam starts and goes: its third axis points at what the camera has in the middle of its picture.
void writeBeamPlace(uint32_t matrix) {
    const DronePose eye = soon(s_drone.cameraPose());
    const Vec3 from = beamStart(soon(s_drone.pose()), eye), at = eye.pos + eye.fwd * (s_laser.distance > 0 ? s_laser.distance : Laser::kReach);
    const Vec3 ahead = length(at - from) > 1 ? normalize(at - from) : eye.fwd; // too close, it would go sideways
    const Vec3 side = normalize(cross(std::fabs(ahead.y) < 0.95f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 }, ahead)), up = cross(ahead, side);
    const Vec3 rows[3] = { { side.x, up.x, ahead.x }, { side.y, up.y, ahead.y }, { side.z, up.z, ahead.z } };
    // Its flash is as big as a Guardian: right at the nose, it would hide everything.
    const Vec3 start = from + ahead * std::min(14.0f, length(at - from) * 0.5f);
    const float place[3] = { start.x, start.y, start.z };
    for (uint32_t i = 0; i < 3; ++i) {
        cemu::writeVec3(matrix + i * 16, rows[i]);
        cemu::writeFloat(matrix + i * 16 + 12, place[i]);
    }
}

// The sounds of the laser are those of the Guardians, read from the player's game a piece per frame. The .asm has the same numbers.
class GuardianSounds {
public:
    // True when the game has something to do for it.
    bool next() {
        if (m_step == Step::Done) return false;
        const uint32_t result = cemu::readU32(kFile + kResult);
        switch (m_step) {
            case Step::Start: {
                MEMORY_BASIC_INFORMATION room;
                if (VirtualQuery(cemu::memoryBase + kFile, &room, sizeof room) == 0 || room.State != MEM_COMMIT || !(room.Protect & (PAGE_READWRITE | PAGE_EXECUTE_READWRITE))) {
                    logLine("No room to read the sounds of the Guardians");
                    m_step = Step::Done;
                    return false;
                }
                std::memset(cemu::memoryBase + kFile, 0, kData);
                const std::string path = std::string("/vol/content/Sound/Resource/") + kFiles[m_file] + ".bars";
                std::memcpy(cemu::memoryBase + kFile + kPath, path.c_str(), path.size() + 1);
                std::memcpy(cemu::memoryBase + kFile + kMode, "r", 2);
                m_bytes.clear();
                return ask(Step::Open);
            }
            case Step::Open:
                if (static_cast<int32_t>(result) < 0) {
                    logLine("%s can't be read, error %d", kFiles[m_file], static_cast<int32_t>(result));
                    cemu::writeU32(kFile + kHandle, 0);
                    return ask(Step::Close);
                }
                return ask(Step::Read);
            case Step::Read:
                if (const int32_t count = static_cast<int32_t>(result); count > 0 && count <= static_cast<int32_t>(kPart)) {
                    const uint8_t* part = cemu::memoryBase + kFile + kData;
                    m_bytes.insert(m_bytes.end(), part, part + count);
                    if (count == static_cast<int32_t>(kPart) && m_bytes.size() < 4 << 20) return ask(Step::Read);
                }
                return ask(Step::Close);
            default:
                take();
                m_step = ++m_file < static_cast<int>(std::size(kFiles)) ? Step::Start : Step::Done;
                return false;
        }
    }

private:
    enum class Step : uint32_t { Start, Open, Read, Close, Done } m_step = Step::Start;
    static constexpr const char* kFiles[] = { "GuardianBeam", "GuardianBeamCannon" };
    static constexpr uint32_t kFile = 0x01BF0000, kResult = 0x00, kHandle = 0x04, kStep = 0x08, kPath = 0x40, kMode = 0xC0, kData = 0x4000, kPart = 0x7FC0;
    int m_file = 0;
    std::vector<uint8_t> m_bytes;

    bool ask(Step step) {
        m_step = step;
        cemu::writeU32(kFile + kStep, static_cast<uint32_t>(step));
        return true;
    }
    void take() {
        const auto found = [&](const char* name, float level) {
            std::vector<float> sound = soundFromBars(m_bytes, name);
            for (float& v : sound) v *= level;
            logLine("Sound %s: %.2f s", name, sound.size() / static_cast<float>(SoundMixer::kRate));
            return sound;
        };
        if (m_file == 0) {
            sounds().record(Cue::LaserShot, found("SE_Guardian_Beam02", 0.85f));
        } else { // locked, and it charges
            std::vector<float> charge = found("SE_Guardian_Charge", 0.9f);
            const std::vector<float> locked = found("guardian_beamsightlocked", 0.5f);
            if (!charge.empty()) {
                for (size_t i = 0; i < std::min(charge.size(), locked.size()); ++i) charge[i] += locked[i];
            }
            sounds().record(Cue::LaserCharge, std::move(charge));
        }
        m_bytes = {};
    }
};
GuardianSounds s_guardianSounds;

// r3 = block shared with the .asm. Called again after every order, until the answer is 0.
void hook_FpvBombs(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t block = cpu->gpr[3];
    cpu->gpr[3] = 0;
    std::scoped_lock lock(s_mutex);
    if (const uint32_t made = cemu::readU32(block + kBombActor)) {
        BombSlot& bomb = s_bombs[cemu::readU32(block + kBombSlot) & 1];
        cemu::writeU32(block + kBombActor, 0);
        bomb.actor = bomb.out = made;
        bomb.tries = 0;
    }
    if (!inFlight()) {
        return;
    }
    s_bombsSeen = Clock::now();
    holdBeamTail(beamStart(soon(s_drone.pose()), soon(s_drone.cameraPose())));
    if (const uint32_t made = cemu::readU32(block + kBeamActor)) {
        cemu::writeU32(block + kBeamActor, 0);
        s_laser.ready = false;
        s_laser.charge = 0;
        s_laser.cooling = 1;
        s_laser.beam = made;
        s_laser.shot = s_bombsSeen;
        sounds().play(Cue::LaserShot);
        logLine("Laser %08X shot at %.1f m", made, s_laser.distance);
    } else if (s_laser.ready && !s_follower.returning()) {
        static Clock::time_point asked;
        if (s_bombsSeen - asked > std::chrono::milliseconds(15)) { // once per frame, not until the game can
            asked = s_bombsSeen;
            if (++s_laser.tries > 60) {
                logLine("The game has no beam to shoot");
                sounds().play(Cue::BombRefused);
                s_laser.ready = false;
                s_laser.charge = 0;
                s_laser.cooling = 1;
            } else {
                writeBeamPlace(block + kBombMatrix);
                cpu->gpr[3] = kBombBeam;
                return;
            }
        }
    }
    if (s_drone.frame().laser) {
        static Clock::time_point asked;
        if (s_bombsSeen - asked > std::chrono::milliseconds(10)) { // once per frame
            asked = s_bombsSeen;
            if (s_guardianSounds.next()) {
                cpu->gpr[3] = kBombRead;
                return;
            }
        }
    }
    for (uint32_t i = 0; i < 2; ++i) {
        BombSlot& bomb = s_bombs[i];
        const bool there = (cemu::readU32(block + kBombThere + i * 4) & 0xFF) != 0;
        const bool waiting = (cemu::readU32(block + kBombWait + i * 4) & 0xFF) != 0;
        bomb.state = there ? BombState::Out : waiting ? BombState::Recharging : BombState::Ready;
        if (!there && s_bombsSeen - bomb.dropped > std::chrono::seconds(1)) bomb.out = 0;
        if (bomb.actor != 0) { // its body enters the world a little later
            const uint32_t body = there ? bodyInWorld(bomb.actor, [](const char* set, const char*, uint32_t) { return std::strcmp(set, "Body") == 0; }) : 0;
            if (body != 0) {
                bomb.actor = 0;
                cemu::writeU32(block + kBombBody, body);
                cemu::writeVec3(block + kBombSpeed, bomb.speed);
                cpu->gpr[3] = kBombThrow;
                return;
            }
            if (++bomb.tries > 30) bomb.actor = 0;
        }
        if (!std::exchange(bomb.asked, false) || s_follower.returning()) {
            continue;
        }
        const char* name = i == 0 ? "round" : "cube";
        if (bomb.state == BombState::Recharging) {
            logLine("The %s bomb is recharging", name);
            sounds().play(Cue::BombRefused);
            continue;
        }
        cemu::writeU32(block + kBombSlot, i);
        if (bomb.state == BombState::Out) {
            logLine("Detonates the %s bomb", name);
            sounds().play(Cue::BombDetonate);
            cpu->gpr[3] = kBombDetonate;
            return;
        }
        sounds().play(Cue::BombRelease);
        bomb.speed = s_drone.velocity();
        bomb.dropped = s_bombsSeen;
        writeBombPlace(block + kBombMatrix);
        logLine("Drops the %s bomb at %.0f m/s", name, length(bomb.speed));
        cpu->gpr[3] = kBombDrop;
        return;
    }
}

// An enemy didn't hurt itself falling: did the drone hit it? r3 = its damage manager, then where to write the
// damage, two values left at 0, the kind of blow (a fall's), how it reacts, and how high its body
// goes when it dies (4 for a fall, that is 25 m up).
void hook_FpvRam(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t args = cpu->gpr[3];
    cpu->gpr[3] = 0;
    std::scoped_lock lock(s_mutex);
    if (s_rammed.empty()) {
        return;
    }
    const uint32_t manager = cemu::readU32(args);
    const auto found = s_rammed.find(cemu::readU32(manager + kDamageActor));
    if (found == s_rammed.end() || found->second.damage == 0) {
        return;
    }
    const uint32_t damage = std::exchange(found->second.damage, 0);
    const uint32_t values[] = { damage, 0, 0, 0xF, damage < 3 ? kReactStagger : kReactThrown, 0 };
    for (uint32_t i = 0; i < std::size(values); ++i) {
        cemu::writeU32(cemu::readU32(args + 4 + i * 4), values[i]);
    }
    cemu::writeVec3(manager + kDamageDirection, found->second.direction);
    const uint32_t flags = cemu::readU32(manager + kDamageFlags - 2);
    cemu::writeU32(manager + kDamageFlags - 2, flags | kDamageHasDirection);
    cpu->gpr[3] = 1;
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
    s_launchAsked = s_launchAsked || (hold & ~before) >> 31;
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
    const bool flying = inFlight();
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

// Would it go to Link? The others only look, or run away.
bool canHunt(const char* name) {
    return std::strncmp(name, "Enemy_", 6) == 0 || std::strncmp(name, "Animal_Bear", 11) == 0 || std::strncmp(name, "Animal_Wolf", 11) == 0;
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
    const uint32_t actor = cemu::readU32(cpu->gpr[3] + kAwarenessActor);
    const char* name = cemu::isHeapPointer(actor) ? gameString(cemu::readU32(actor + kActorName)) : "?";
    static Clock::time_point lastLog[2][4], lastHunt;
    const auto now = Clock::now();
    if (noticed && canHunt(name)) {
        const float distance = length(positionOf(actor) - s_shown.pos);
        const bool close = distance < kHuntDistance;
        if (close) s_follower.hunted();
        if (now - lastHunt > std::chrono::seconds(3)) {
            lastHunt = now;
            logLine("%.40s %.0f m away%s", name, distance, close ? ", after the drone" : "");
        }
    }
    if (auto& last = lastLog[noticed][cpu->gpr[4] & 3]; now - last > std::chrono::seconds(10)) {
        last = now;
        logLine("%.40s %s the drone, sense %u", name, noticed ? "notices" : "ignores", cpu->gpr[4]);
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
    bool hit = (cpu->gpr[4] & 0xFF) != 0;
    const Vec3 hitPos = cemu::readVec3(scratch + kRayHit);
    // The bombs it dropped don't stop the drone: look again from just behind. The laser does hit them.
    static int again = 0;
    if (hit && s_rayOwner != RayOwner::Aim && s_rayOwner != RayOwner::Link && again < 8 && hitOwnBomb(scratch)) {
        const Vec3 from = cemu::readVec3(scratch + kRayFrom), delta = cemu::readVec3(scratch + kRayDelta);
        const Vec3 next = hitPos + normalize(delta) * 0.02f, rest = from + delta - next;
        if (dot(rest, delta) > 0) {
            ++again;
            cemu::writeVec3(scratch + kRayFrom, next);
            cemu::writeVec3(scratch + kRayDelta, rest);
            cemu::writeVec3(scratch + kRayHit, next + rest);
            cpu->gpr[3] = kCastRay;
            return;
        }
        hit = false;
    }
    again = 0;
    switch (s_rayOwner) {
        case RayOwner::Drone: s_drone.rayResult(hit, hitPos); break;
        case RayOwner::Air: s_airflow.rayResult(hit, hitPos); break;
        case RayOwner::Camera:
            s_chase.rayResult(hit, hitPos);
            publish();
            break;
        case RayOwner::Link: s_follower.rayResult(hit, hitPos); break;
        case RayOwner::Aim: s_laser.distance = hit ? length(hitPos - s_drone.cameraPose().pos) : -1; break;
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
    const bool block = inFlight() || now - s_lastTick < std::chrono::seconds(1);
    cpu->gpr[3] = block ? 1 : 0;
    static Clock::time_point lastLog;
    if (now - lastLog > std::chrono::seconds(20)) { // the game keeps trying
        lastLog = now;
        const uint32_t flow = cemu::readU32(info + kStartedFlow);
        logLine("Event %s: %.60s", block ? "refused" : "allowed", flow != 0 ? gameString(cemu::readU32(flow + kStartedName)) : "?");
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
    if (inFlight()) {
        cemu::writeVec3(camera + kCameraPos, s_view.pos);
        cemu::writeVec3(camera + kCameraTarget, s_view.pos + s_view.fwd * 5.0f);
        return;
    }
    s_gameCameraPos = cemu::readVec3(camera + kCameraPos);
    s_gameCameraTarget = cemu::readVec3(camera + kCameraTarget);
    s_haveGameCamera = isFinite(s_gameCameraPos) && isFinite(s_gameCameraTarget);
}

// The game loads the world around its render camera, but stops moving it while it waits for the ground under
// Link. Too far from him, it would wait forever: bring that camera to him. The picture stays the drone's.
void helpLoading(uint32_t camera) {
    static bool waiting = false;
    static Clock::time_point since;
    if (loading() != waiting) {
        waiting = !waiting;
        const Vec3 link = linkPosition(), drone = s_shown.pos;
        if (waiting) {
            since = s_lastTick;
            logLine("The game loads around Link at %.1f %.1f %.1f, drone at %.1f %.1f %.1f, %.0f m/s", link.x, link.y, link.z, drone.x, drone.y, drone.z,
                length(s_drone.velocity()));
        } else {
            logLine("%s after %.1f s", s_flying ? "Loaded" : "Flight over", std::chrono::duration<float>(Clock::now() - since).count());
        }
    }
    if (waiting) {
        const Vec3 link = linkPosition();
        cemu::writeVec3(camera + kLookAtPos, link + Vec3{ 0, 3, 6 });
        cemu::writeVec3(camera + kLookAtAt, link + Vec3{ 0, 1, 0 });
    }
}

// r3 = the game's render camera, r11 = the layer it draws, r12 = our copy. Returns the one to use in r3.
void hook_FpvRenderCamera(PPCInterpreter* cpu) {
    cpu->returnToCaller();
    const uint32_t in = cpu->gpr[3];
    const uint32_t out = cpu->gpr[12];
    std::scoped_lock lock(s_mutex);
    helpLoading(in);
    if (!inFlight()) {
        return;
    }
    std::memcpy(cemu::memoryBase + out, cemu::memoryBase + in, kLookAtSize);
    if (const uint32_t projection = cemu::readU32(cpu->gpr[11] + kLayerProjection); cemu::isHeapPointer(projection)) {
        const float nearest = cemu::readFloat(projection + kProjectionNear), farthest = cemu::readFloat(projection + kProjectionNear + 4);
        const float fieldOfView = cemu::readFloat(projection + kProjectionNear + 8);
        if (nearest > 0.001f && farthest > nearest * 2 && farthest < 1e7f && fieldOfView > 0.3f && fieldOfView < 2.2f) {
            s_nearest = nearest;
            s_farthest = farthest;
            s_fieldOfView = fieldOfView;
        }
    }

    // View matrix, 3 rows of 4: the camera looks along -Z.
    s_rendered = { s_view, s_body, s_shown };
    holdBeamTail(beamStart(s_body, s_shown)); // the drone moved since the game last asked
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

namespace {
bool s_compatible = true; // with this Cemu
std::vector<Menu::Line> s_notice;
Clock::time_point s_noticeEnd;

void notice(const wchar_t* title, std::initializer_list<const wchar_t*> texts, int seconds) {
    s_notice = { { Menu::Style::Title, title, {} } };
    for (const wchar_t* text : texts) s_notice.push_back({ Menu::Style::Text, text, {} });
    s_noticeEnd = Clock::now() + std::chrono::seconds(seconds);
}

// Says that the mod is there, and why F7 does nothing. Needs nothing from the graphic pack.
void pollNotices() {
    static bool started = false, flyKey = false;
    if (!std::exchange(started, true)) {
        if (s_compatible) notice(L"BOTW FPV " BOTWFPV_VERSION L" is running", { L"F7: launch the drone, once Link is on screen", L"F6: options", L"F9: record a video" }, 12);
        else notice(L"BOTW FPV can't run", { L"This version of Cemu isn't supported.", L"The mod is made for Cemu 2.6." }, 30);
    }
    if (!pressed(VK_F7, flyKey) || !s_compatible) return;
    if (loading()) s_launchAsked = true; // lands as soon as the game goes on
    if (inFlight() || Clock::now() - s_lastTick < std::chrono::seconds(1)) return;
    if (s_lastTick == Clock::time_point{}) {
        logLine("F7, but the game never called the mod: graphic pack off, or no save loaded yet");
        notice(L"The drone can't take off yet", { L"Load your save first.", L"Link is already on screen? The graphic pack is off:", L"in Cemu, Options > Graphic packs, tick \"FPV Drone\"",
            L"(Breath of the Wild > Mods), then restart the game." }, 12);
    } else {
        notice(L"The drone can't take off now", { L"Go back to the game first." }, 4);
    }
}
}

std::vector<Menu::Line> pollMenu() {
    std::scoped_lock lock(s_mutex);
    pollNotices();
    pollSounds();
    static bool toggleKey = false, recordKey = false;
    if (pressed(VK_F9, recordKey)) {
        s_recordWish = RadioActions::Wish::Swap;
    }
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
        s_radioMap.useDjiButtons(radio.vendor, radio.product);
        s_radioReady = learnt.complete();
        s_radioActions.forget();
        logLine("Radio set up%s", learnt.save(radioFile(radio).c_str()) ? "" : ", but it could not be saved");
    }
    if (s_menu.takeChanged()) {
        saveSettings();
    }
    if (!s_menu.open()) {
        if (loading() && picture - s_lastTick > std::chrono::seconds(1)) {
            return { { Menu::Style::Title, L"Loading the world", {} }, { Menu::Style::Text, L"The drone goes on in a moment.", {} } };
        }
        return Clock::now() < s_noticeEnd ? s_notice : std::vector<Menu::Line>{};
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

RadioActions::Wish takeRecordWish() {
    std::scoped_lock lock(s_mutex);
    return std::exchange(s_recordWish, RadioActions::Wish::None);
}

void recordingStarted() {
    logLine("Records a video");
    sounds().play(Cue::RecordStart);
}

void recordingEnded(const std::wstring& path, const std::string& error) {
    std::scoped_lock lock(s_mutex);
    sounds().play(error.empty() ? Cue::RecordStop : Cue::BombRefused);
    if (error.empty()) {
        logLine("Video saved");
        notice(L"Video saved", { L"In your Videos folder:", path.substr(path.find_last_of(L'\\', path.find_last_of(L'\\') - 1) + 1).c_str() }, 6);
    } else {
        logLine("No video: %s", error.c_str());
        notice(L"The video could not be saved", { L"See BotwFpv.log." }, 6);
    }
}

bool pollHud(HudData& out) {
    std::scoped_lock lock(s_mutex);
    if (!inFlight() || s_follower.returning() || s_menu.open() || !s_settings.display) {
        return false;
    }
    const Vec3 velocity = s_drone.velocity();
    out.weather = s_conditions.weather;
    out.speed = length(velocity);
    out.model = s_settings.model;
    out.acro = s_settings.acro;
    out.chase = s_settings.chase;
    out.realistic = s_settings.realistic;
    out.cameraTilt = s_settings.cameraTilt;
    out.power = s_drone.motors();
    out.stunned = s_settings.realistic ? s_drone.stunned() : 0;
    out.struck = s_struck;
    out.atEdge = s_atEdge;
    const bool pad = Clock::now() - s_padTime < std::chrono::milliseconds(250);
    out.input = s_source.radio() ? HudData::Input::Radio : pad ? HudData::Input::Pad : HudData::Input::Keyboard;
    for (int i = 0; i < 2; ++i) out.bombs[i] = s_bombs[i].state;
    out.laser = s_drone.frame().laser;
    out.charge = s_laser.charge;
    out.cooling = s_laser.cooling;
    out.topSpeed = s_drone.frame().topSpeed * (s_drone.piloted() ? 1 : s_settings.flightSpeed / 100.0f); // full forward, level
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

bool pollAim(AimData& out) {
    std::scoped_lock lock(s_mutex);
    if (!inFlight() || s_follower.returning() || s_menu.open() || !s_drone.frame().laser) {
        return false;
    }
    const DronePose &view = s_rendered.view, &eye = s_rendered.eye;
    const auto seen = [&](Vec3 at) {
        const Vec3 away = at - view.pos;
        return Vec3{ dot(away, view.right()), dot(away, view.up), dot(away, view.fwd) };
    };
    out.target = seen(eye.pos + eye.fwd * (s_laser.distance > 0 ? s_laser.distance : Laser::kReach));
    out.muzzle = seen(beamStart(s_rendered.body, eye));
    out.fieldOfView = s_fieldOfView;
    out.distance = s_laser.distance;
    out.charge = s_laser.charge;
    out.cooling = s_laser.cooling;
    out.chase = s_settings.chase;
    return true;
}

bool pollDrone(DroneView& out) {
    std::scoped_lock lock(s_mutex);
    if (!inFlight() || s_follower.returning() || !s_settings.chase) {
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
    out.size = kDrawnSize;
    out.fieldOfView = s_fieldOfView;
    out.nearest = s_nearest;
    out.farthest = s_farthest;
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
            s_compatible = false;
            return;
        }
        cemu::registerHle("hook_FpvTick", hook_FpvTick);
        s_settings.load(besideDll(L"BotwFpv.ini").c_str());
        cemu::registerHle("hook_FpvPad", hook_FpvPad);
        cemu::registerHle("hook_FpvBombs", hook_FpvBombs);
        cemu::registerHle("hook_FpvRam", hook_FpvRam);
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
        startSounds(logLine);
        logLine("Hooks registered");
    });
}
