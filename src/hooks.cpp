#include "hooks.h"
#include "laser_shot.h"
#include "lightning.h"
#include "lock_on.h"
#include "magnet.h"
#include "button_guard.h"
#include "orbit.h"
#include "runes.h"

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <share.h>
#include <chrono>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "cemu.h"
#include "arm.h"
#include "platter.h"
#include "profile.h"
#include "blackout.h"
#include "betaflight.h"
#include "camera_tilt.h"
#include "chase_camera.h"
#include "drone.h"
#include "game_gear.h"
#include "gesture.h"
#include "link_follower.h"
#include "pilot_pose.h"
#include "log.h"
#include "push.h"
#include "radio_device.h"
#include "secret.h"
#include "settings.h"
#include "sound.h"
#include "game_sound.h"
#include "strike.h"
#include "updraft.h"
#include "weather.h"

// Counterpart of resources/graphicPack/patch_BotwFpv.asm. Offsets are for BOTW v208.
namespace {
// Answers to the .asm, must match FPV_CAST_RAY and FPV_MOVE_LINK there
constexpr uint32_t kCastRay = 0x4650;
constexpr uint32_t kMoveLink = 0x4651;
constexpr uint32_t kPushCharacter = 0x4652;

// Scratch block on the game's stack, shared with the .asm
constexpr uint32_t kRayFrom = 0x00;
constexpr uint32_t kRayDelta = 0x0C;
constexpr uint32_t kRayHit = 0x18;
constexpr uint32_t kRayGroundHit = 0x24;
constexpr uint32_t kRayExtraLayers = 0x28; // added to what Link collides with
constexpr uint32_t kMover = 0x5C, kMoved = 0x64; // who the transform that follows belongs to
constexpr uint32_t kRayHitCollidable = 0x9C; // Havok's, in the query that follows. Only when the ray hit
constexpr uint32_t kCollidableOwner = 0x10, kHavokBody = 0x0C; // from it to its Havok body, then to the game's
// Havok layers Link's own mask leaves out
constexpr uint32_t kCollidableFilter = 0x1C; // its layer is in the last 5 bits
constexpr uint32_t kLayerWater = 1u << 6;
constexpr uint32_t kDroneLayers = kLayerWater
    | 1u << 1    // small objects
    | 1u << 4    // characters: enemies, animals, people
    | 1u << 5    // ragdolls
    | 1u << 10   // rough ground
    | 1u << 13;  // characters Link goes through
// Who the ray stands for: some bodies let some of them through. A tree that was hit once becomes an object with an
// invisible shell around its leaves, that holds Link but not arrows or bombs: the drone would crash in mid-air.
constexpr uint32_t kWaterLayer = 6;
constexpr uint32_t kRayOfPlayer = 0, kRayOfCamera = 3, kRayOfArrow = 6, kRayOfBomb = 7;
// Variables shared with the .asm, from fpvActive
constexpr uint32_t kSharedActive = 0x00;
constexpr uint32_t kSharedProtectLink = 0x04;
constexpr uint32_t kSharedBlockEvents = 0x08;
constexpr uint32_t kSharedCold = 0x0C; // 0 = as the game says, 1 = cold enough for snow, 2 = not

// Link while others aim at the drone, else 0, then his replacement transform, aimed point and speed
constexpr uint32_t kSharedAimActor = 0x10, kSharedAimMatrix = 0x14, kSharedAimPoint = 0x44, kSharedAimSpeed = 0x50;
// Where the maps show Link, and which way he looks
constexpr uint32_t kSharedMapPoint = 0x5C, kSharedMapAhead = 0x68;
constexpr uint32_t kSharedInteract = 0x74, kSharedInReach = 0x78, kSharedCircling = 0x7C;

// ActorWiiU
constexpr uint32_t kActorName = 0x04;
constexpr uint32_t kActorMatrix = 0x1F8; // 3x4, position in the last column
constexpr uint32_t kSkeletonWorld = 0x10; // matrices of the bones, 3x4, in the world
constexpr uint32_t kSkeletonBones = 0x24, kBoneSize = 0x40; // in its resource: name, relative to itself, then index and parent
constexpr uint32_t kActorAttention = 0x28C; // the point others aim at
constexpr uint32_t kActorNearEnough = 0x284, kActorFarthest = 0x288; // m2 from Link, further away the game removes it
constexpr uint32_t kActorScale = 0x274, kActorBox = 0x34C; // the box is along its axes, before scaling
constexpr uint32_t kActorPhysics = 0x3A0;
constexpr uint32_t kChemicalOwner = 0x10, kChemicalOwnerActor = 0x04; // whose fire, ice or lightning it is
constexpr uint32_t kActorState = 0x54, kActorAwake = 1; // 2 = asleep
// Every actor of the game, as a linked list
constexpr uint32_t kActorMgrInstance = 0x1047C2B8;
constexpr uint32_t kActorListHead = 0x18, kActorListNode = 0x24; // where the node is in an actor
constexpr uint32_t kMaxActors = 2000;
constexpr uint32_t kChestContent = 0x704, kChestContentName = 0x10; // of a chest: what the map says is in it
constexpr uint32_t kPhysicsController = 0x50;
constexpr uint32_t kPhysicsSetCount = 0x24, kPhysicsSets = 0x2C; // sets of bodies: Body, Tgt, Atk...
constexpr uint32_t kSetName = 0x04, kSetBodyCount = 0x0C, kSetBodies = 0x14;
constexpr uint32_t kBodyFlags = 0x50, kBodyInWorld = 1u << 3, kBodyHavok = 0x5C, kHavokName = 0x78;
constexpr uint32_t kHavokFilter = 0x2C, kFilterGroup = 0x03FF0000; // bodies of one group don't touch each other: each actor has its own
// The 3D model of an actor: its parts, and in the high half of their flags, the views that show them
constexpr uint32_t kActorModel = 0x330, kModelUnitCount = 0x1C, kModelUnits = 0x24, kUnitViews = 0x04, kUnitSkeleton = 0x9C, kUnitSphere = 0x28;
constexpr uint32_t kActorOpacity = 0x33C;
constexpr uint32_t kActorOpacityChanged = 0x436;
constexpr uint32_t kActorLife = 0x540; // of those that can be hurt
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
constexpr uint32_t kCameraFieldOfView = 0x5E4; // rad, from top to bottom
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
constexpr uint32_t kPadUp = 0x1, kPadLeftKey = 0x2, kPadA = 0x10, kPadX = 0x8, kPadB = 0x40, kPadMinus = 0x1000, kPadZL = 0x80, kPadPlus = 0x400, kPadDown = 0x4000, kPadRightKey = 0x8000; // of the menu, see Controls for the others
constexpr uint32_t kPadStickDirections = 0x3FC0000; // sticks as buttons
// Answers of the bombs hook and its block on the stack, must match FpvBomb in the .asm
constexpr uint32_t kBombDrop = 1, kBombDetonate = 2, kBombThrow = 3, kBombBeam = 4, kBombRead = 5, kBombArrow = 6, kBombRemove = 7, kBombSign = 8, kBombSignMove = 9, kBombSignStop = 10, kBombLightning = 11, kBombSparks = 12, kBombPlay = 13, kBombStasis = 14, kBombPush = 15, kBombLoosen = 16, kBombSignal = 17, kBombOut = 18, kBombBack = 19, kBombPlace = 20, kBombFree = 21;
constexpr uint32_t kBombThere = 0x00, kBombWait = 0x08, kBombSlot = 0x10, kBombActor = 0x14, kBombBody = 0x18, kBombSpeed = 0x1C, kBombMatrix = 0x28, kBeamActor = 0x58;

// How an arrow flies, after the name of what is shot. Must match fpvArrowInfo in the .asm
constexpr uint32_t kShotNameSize = 0x30, kArrowSize = 0x70, kShotSpeed = kShotNameSize + kArrowSize, kShotThrown = kShotSpeed + 12, kShotPower = kShotThrown + 4, kShotGrowth = kShotPower + 4, kShotRange = kShotGrowth + 4;
constexpr uint32_t kArrowFrom = 0x00, kArrowTo = 0x0C, kArrowSpeed = 0x18, kArrowAimSpeed = 0x20, kArrowFallSpeed = 0x2C;
constexpr uint32_t kArrowScale = 0x30, kArrowPowerScale = 0x34, kArrowPower = 0x38, kArrowRange = 0x3C, kArrowCharge = 0x40, kArrowFlags = 0x48, kArrowLast = 0x6C;

// What an attack was, for those it hits: a link to the actor that did it
constexpr uint32_t kAttackBy = 0xB0;

// Where the game draws its hearts, minimap and so on
constexpr uint32_t kLayerRenderer = 0x14, kLayerIndex = 0x5C, kLayerFlags = 0x50, kRendererLayers = 0x24, kHudLayer = 8;
constexpr uint32_t kLayerVisible = 0x2, kLayerChanged = 0x20, kLayerDrawn = 1u << 16;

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

constexpr float kStandingSize = 2.1f;
constexpr float kDrawnSize = 1.4f; // the drone seen from behind: at its real size, it was hard to see

using Clock = std::chrono::steady_clock;

std::mutex s_mutex; // the game runs these hooks from several threads
Drone s_drone;
DronePose s_shown;  // last finished step, from the drone's own camera
struct { Vec3 from{ 0.35f, 0.85f, 0.4f }; float sun = 0.4f, day = 0.8f; } s_light; // on the drone seen from behind
DronePose s_view;   // what the renderer sees: the same, or from behind
DronePose s_body;   // the drone itself
ChaseCamera s_chase;
struct Gear { DronePose goggles, radio; Clock::time_point when; float share = 0; }; // what Link wears and holds
Gear s_gear;
// His gear is an object of the game, given other shapes. It stays there between two flights, hidden: the game doesn't
// draw a second one made after the first was removed
struct GearObject {
    std::atomic<uint32_t> actor = 0; // 0 = none
    bool asked = false;         // the game is making it
    Clock::time_point tried;
    bool there() const;
} s_gearObject, s_shadowObject; // the second one isn't seen, it only casts the shadow of the drone
GameGear s_gameGear;
struct { bool mada = false; float size = 0; Clock::time_point when; } s_drawn; // the drone, as it was last drawn from outside
PilotPose s_pilotPose;
struct Rendered { DronePose view, body, eye; Vec3 locked; Vec3 tip, otherTip, runeTip; }; // where things are in a picture
Rendered s_asked;     // the one being prepared by the game
std::deque<Rendered> s_waiting; // finished by the game, not on the screen yet: the graphics card is an image or two late
Rendered s_rendered;  // the one on the screen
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
Vec3 s_linkPut, s_linkLast; // where the mod moved him last, and where he was at the last step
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
constexpr uint32_t kActorFlags = 0x364, kActorTimeStopped = 0x40;
constexpr uint32_t kActorVtable = 0xE8, kBeamVtable = 0x10000C34, kBeamTail = 0x86C; // where its trail begins
struct Laser {
    static constexpr float kReach = 300, kChargeTime = 0.7f, kCoolTime = 0.9f; // m, s
    static constexpr float kArrowSpeed = 150; // m/s
    // The game counts these speeds in m per picture, 30 of them per second. Given m/s, a shot looks for its target
    // so far ahead that it hits the ground as soon as it leaves the drone.
    static constexpr float kPerPicture = 1 / 30.0f;
    static constexpr int kDamage = 52;        // of a Guardian
    float charge = 0;          // 0 = idle, up to 1
    float cooling = 0;         // 1..0
    bool ready = false;        // to be shot, as soon as the game asks
    bool look = false;         // the aim has to be measured in this step
    float distance = -1;       // m from the camera, below 0 = nothing within reach
    Vec3 at;                   // where it hits, when it does
    uint32_t layer = 0, body = 0; // what it hits
    int tries = 0;             // the game may still be loading it
    static constexpr int kMostAtOnce = 5;
    int left = 0, count = 1;   // still to be shot, of those shot at once
    uint32_t beams[kMostAtOnce] = {}; // the last ones shot, while they fly
    const char* actor = "";    // its name
    bool arrow = false, light = false, thrown = false, object = false, orbit = false; // see LaserShot
    int power = 100;           // %, when it was shot
    Clock::time_point shot;
};
Laser s_laser;
Orbit s_orbit; // the boomerangs around the drone
constexpr int kBoomerangDamage = 36; // the game's own
// The lightning called on the drone
Lightning s_lightning;
// The runes in flight
struct Runes {
    uint32_t held = 0;           // what Magnesis pulls
    float away = 0, time = 0, stuck = 0; // m from the drone, s
    Vec3 goal, speed;
    uint32_t stopped = 0;        // by Stasis
    uint32_t order = 0;          // a message for it, 0 = none
    uint32_t aimed = 0;          // what the rune would take
    float seen = 0;              // 0..1, its frame on the screen
    Clock::time_point stoppedAt;
    std::deque<uint32_t> ice;    // the blocks of Cryonis, oldest first
    Vec3 water;                  // where the drone looks at it, also under what floats there
    bool wet = false;
    float flash = 0;             // s, a beam that only touches
    Vec3 flashAt;
    float cooling = 0;           // 1..0
} s_runes;
RuneChoice s_rune;
Sight s_sight;
struct { uint32_t actor = 0; Vec3 to; float size = 0; } s_looked; // where the ray of s_sight goes
Arm s_runeArm;
bool runesReady() { return s_settings.interactions; }
uint32_t s_powers = 0; // those Link received, as in RuneChoice::Has::found
bool s_stasisPlus = false;
// Who the magnetic beam carries, 0 = nobody. What was let go keeps its speed.
struct Carried {
    uint32_t actor = 0, dropped = 0;
    bool link = false, move = false, push = false;
    bool object = false;        // a rock, a pot...: a body of its own, pushed around
    bool pull = false;          // it stays where it is, on its hinge or on the ground: the beam pulls it by a point, seen from it
    Vec3 grip;
    float height = 1.7f;        // m
    float stuck = 0;            // s, it doesn't come
    bool loosened = false;      // pulled out of the ground
    Vec3 to, speed, throwSpeed;
    Clock::time_point when; // it was dropped
    Clock::time_point played; // its animation
    Vec3 end;                 // of the beam, from the drone. It swings behind
    float wide = 0.5f;
} s_carried;
Magnet s_magnet;
uint32_t s_flung = 0;     // the enemy it threw
Magnet::Flight s_flungAt;
Clock::time_point s_flungLast;
bool s_flungMoves = false;
Clock::time_point s_prompted, s_interactUntil; // the game offers something, the pad's A is held for it
Clock::time_point s_bossTime;    // a boss is awake near the drone
Clock::time_point s_rideUntil, s_rideAt; // about to ride something: A is pressed as soon as the game offers it, then the drone lands
bool s_darkBeast = false;        // the last fight
Clock::time_point s_getOff;      // F7 on a horse: B is pressed for the player until then, and the drone takes off
Clock::time_point s_behindUntil; // just landed: ZL is pressed for the player, the camera goes behind Link
bool s_turnLink = false;
constexpr auto kBehindTime = std::chrono::milliseconds(120);
bool s_scene = false;
uint32_t s_shared = 0;    // the variables shared with the .asm
// What the beam does for Link: it brings things to the drone, opens chests, puts the slate on the pedestals
Arm s_arm, s_otherArm;
SceneDrone s_sceneDrone;
struct Errand {
    enum class Kind { None, Take, Open, Slate, Use } kind = Kind::None; // Use: everything else, see Gesture
    enum class Phase { Reach, Lift, Give, Back } phase = Phase::Reach;
    uint32_t actor = 0, number = 0;
    Vec3 at;                  // where it was
    bool shield = false;      // the monk's. It is gone before the end of its scene
    float time = 0;           // s, in this phase
    bool asked = false;       // the button was just pressed
    bool opened = false;      // the chest, in its scene
    float openTime = 0, sceneTime = 0;
    Vec3 lid;                 // which way its lid was turned
    uint32_t bone = 0;        // Use: the part of it that turns, like a door, and where it is touched, seen from there
    Vec3 local;
    bool lasts = false;       // Use: the beam stays until the scene is over
    bool door = false;        // Use: the beam opens it, and lets go once it has turned
    bool gate = false;        // Use: any door that opens, whatever it turns around
    bool cooks = false;       // Use: the food the beam carries goes in a pot
    bool dished = false;      // that dish is known
    bool flung = false;       // the pot throws it all up, and a dish comes out
    std::unordered_map<uint32_t, uint32_t> meals; // those Link had before
    float held = 0;           // Use: s since the beam holds it. The game's camera leaves at once, it has to be seen before
    float turned = 0, still = 0; // the door: rad since it was grabbed, and s since it last turned
    Vec3 leaf;                // which way it is
    Gesture::Kind gesture = Gesture::Kind::None; // Use: what goes with it
    void go(Phase next) { phase = next; time = 0; }
} s_errand;
Gesture s_gesture;
Clock::time_point s_scenePlayed; // the last picture of a scene with Link in it
DronePose s_sceneCamera;
float s_present = 0;      // 0 = where Link is, 1 = beside the panel
bool s_slateShown = false;
SlateWatch s_slateWatch;
HandOut s_handOut;
bool s_linkSeen = true;   // the scene shows him
Clock::time_point s_sceneBegan;
// The game brings him back little by little, the drone has no reason to blink.
bool linkSeen() { return s_linkSeen || Clock::now() - s_sceneBegan < std::chrono::milliseconds(300); }
struct LinkBones { int head = -1, handL = -1, handR = -1, waist = -1; } s_linkBones;
// Something of the game shown elsewhere than where it is, by moving the bones of its model. The game knows nothing of it.
struct Elsewhere {
    struct Bone { uint32_t at; float is[12]; };
    uint32_t actor = 0;
    std::vector<uint32_t> units;
    std::vector<Bone> bones;  // as the game placed them
    Vec3 origin, to;
    float size = 1, turn = 0, tilt = 0; // rad, around the vertical, and before that upright
    bool upright = false;     // however it lies there: it may be falling
    void take(uint32_t what);
    void learn(uint32_t unit);
    void show() const;
    void giveBack();
} s_lifted, s_slate;
// What Link holds in his arms, from his inventory: the beam carries it, until it is cooked, dropped or put away.
struct Food {
    Elsewhere model;
    float in = 0;     // 0 = where the game has it, 1 = in the beam
    bool held = true; // else he let go of it
    bool sunk = false; // in the pot
};
std::vector<Food> s_food;
// The dish that comes out of the pot. The game only has pictures of them: a lid, with a little of what was put in.
struct Dish {
    Elsewhere lid;
    std::vector<Elsewhere> on;
    uint32_t number = 0; // of the errand it is for
} s_dish;
bool holdsFood() { return std::ranges::any_of(s_food, [](const Food& food) { return food.held; }); }
Clock::time_point s_putAway; // the pad's B is held until then
uint32_t s_gift = 0;          // what is in the chest, made to be seen coming out of it
bool s_giftAsked = false;
std::vector<uint32_t> s_toRemove;
struct Spent {
    uint32_t actor;
    const char* name;
    Clock::time_point shot;
    bool arrow = false; // it stays where it hit, for Link to take it back
    Vec3 at{};
    Clock::time_point moved{};
};
std::vector<Spent> s_spent; // the beams and the arrows shot: the game would keep them all once they have hit something
Clock::time_point s_newLink;
bool s_resume = false;    // the drone takes off by itself, once nothing prevents it: the game has made a new Link, a scene has ended...
bool s_rode = false;      // on a horse since the last flight
CameraTilt s_cameraTilt;
bool s_signThere = false;       // the sparks before it are shown
bool s_strikeAsked = false;     // the game has to show it, there
Vec3 s_strikeAt;
Clock::time_point s_struckAt;
// The enemy the view stays on
LockOn s_lock;
struct Locked {
    uint32_t actor = 0, last = 0; // 0 = none
    uint32_t asked = 0;           // is this one in sight?
    bool cast = false;            // it was looked at in this step
    Vec3 to, ahead;               // where that one is, and which way the locked one
    Vec3 speed;                   // of the locked one
    float hidden = 0, dt = 0;     // s, behind something
    std::unordered_map<uint32_t, Clock::time_point> unseen; // tried in vain
} s_locked;
// The last ones, to know their damage
struct Shot {
    uint32_t actor = 0;
    const char* name = "";
    bool ownDamage = false; // the game's idea of it is not a Guardian's
    int power = 100; // %
} s_shots[40];
int s_nextShot = 0;
// The objects thrown (see LaserShot), until they are removed
struct Thrown {
    uint32_t actor = 0; // 0 = none
    const char* name = "";
    Clock::time_point time, jump;
    float ground = 0; // where it landed
    bool removed = false; // asked, the game still needs a moment
    uint32_t group = 0;   // of the first one shot with it, see keepApart. 0 = not known yet
    int volley = 0;
    bool there() const; // the game may use its memory again
    bool done() const;
} s_thrown[40];
int s_nextThrown = 0;
// Objects the game is asked to make, one after the other. `done` gets the actor, 0 = the game has none
struct ToMake {
    std::string name;
    Placement place;
    std::function<void(uint32_t)> done;
    int tries = 0; // it may still be loading it
};
std::deque<ToMake> s_toMake;
bool s_making = false; // the first one was asked for
bool s_testLink = false;
Clock::time_point s_testUntil;
enum class RayOwner { Drone, Air, Camera, Link, Aim, Lock, Flung, Sight, Wall } s_rayOwner = RayOwner::Drone;

// Pad 1, read where the game reads it
Sticks s_padRaw;
Clock::time_point s_padSeen; // the last time the game read the pad
Sticks s_padSticks;             // calibrated
uint32_t s_padHold = 0;
SecretCode s_secret;
bool s_mada = false;            // what the drone became
Clock::time_point s_madaAt;     // when it began to change
int s_tiltBefore = 0;
Sticks s_sticks;                // what flies, all devices together
int s_quietKey = 0;             // just chosen in the menu: does nothing until it is released
uint32_t s_padPressed = 0;      // since the last flight step
bool s_padCaptured = false;     // the game doesn't see the pad
ButtonGuard s_landing;
Clock::time_point s_padTime;
RadioActions::Wish s_recordWish = RadioActions::Wish::None;
bool s_filmingWorld = false;    // a video without the display is being made
bool s_launchAsked = false;     // outside of a flight step: while the game loads, or by a test
bool s_switchAsked = false;     // F8, by a test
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
    const auto pushed = [&](Controls::Fly more, Controls::Fly less) {
        const int* const key = s_settings.controls.key + Controls::kActions;
        return keys ? axis(keyDown(key[more]), keyDown(key[less])) : 0.0f;
    };
    in.throttle = eased(held.throttle, pushed(Controls::ThrottleUp, Controls::ThrottleDown), dt);
    in.yaw = eased(held.yaw, pushed(Controls::YawRight, Controls::YawLeft), dt);
    in.pitch = eased(held.pitch, pushed(Controls::PitchForward, Controls::PitchBack), dt);
    in.roll = eased(held.roll, pushed(Controls::RollRight, Controls::RollLeft), dt);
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

// The key the player chose for something. Quiet while keys are being chosen.
bool pressed(RadioMap::Action action, bool& wasDown) {
    const int vk = s_settings.controls.key[action];
    if (s_quietKey != 0 && !keyDown(s_quietKey)) s_quietKey = 0;
    const bool now = pressed(vk, wasDown);
    return now && vk != s_quietKey && !s_menu.mapping();
}
bool padPressed(uint32_t pad, RadioMap::Action action) { return (pad & s_settings.controls.pad[action]) != 0; }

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

const char* activeEvent();
// The drone does what Link would, and the game is playing a scene for it: the picture and the pad are the game's.
Clock::time_point s_mapSeen, s_travelUntil; // travelling with the map is a scene too, allowed even without the interactions
bool travels() { return Clock::now() < s_travelUntil; }
bool inScene() { return s_flying && (s_settings.interactions || travels()) && activeEvent() != nullptr; }

// Between two flights, the drone stands for him: the game has its own controls back, but nobody sees Link.
bool droneMode() { return s_settings.interactions && !s_settings.linkOnFoot; }
bool standsIn() { return !s_flying && droneMode() && s_player != 0; }
// When the drone plays his part, nobody ever sees him. Else he pilots from his place, and is hidden when the drone needs him elsewhere.
bool linkHidden() { return standsIn() || (s_flying && !s_follower.returning() && (droneMode() || (inScene() ? s_settings.interactions || travels() : s_follower.away()))); }

const char* gameString(uint32_t address) {
    return cemu::isGameText(address) ? reinterpret_cast<const char*>(cemu::memoryBase + address) : "?";
}

// Name of the dialogue or cutscene being played, null when there is none.
const char* activeEvent() {
    const uint32_t manager = cemu::readU32(kEventMgrInstance);
    const uint32_t event = cemu::isHeapPointer(manager) ? cemu::readU32(manager + kActiveEvent) : 0;
    return cemu::isHeapPointer(event) ? gameString(cemu::readU32(event + kEventName)) : nullptr;
}

// Shows a message on the screen for a while.
void notice(const wchar_t* title, std::initializer_list<const wchar_t*> texts, int seconds);

// The pupil of the Sheikah drone, the nose of the others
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

// Is this actor Link, or something he wears or carries? inUse = only count what the game is busy with, as it is when it
// draws him
bool belongsToLink(uint32_t actor, bool inUse = true) {
    const uint32_t player = s_player;
    if (!cemu::isHeapPointer(player)) {
        return false;
    }
    if (actor == player) {
        return true;
    }
    const auto linked = [&](uint32_t link) {
        const uint32_t data = cemu::readU32(link);
        return cemu::isHeapPointer(data) && (!inUse || (cemu::readU32(link + kProcLinkAcquired) >> 24) != 0)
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
bool inFlight() { return s_flying && Clock::now() - s_lastTick < kLoadingLimit && !inScene(); }
bool s_isUseful = false;  // something may be used near the drone
bool canInteract() { return inFlight() && s_settings.interactions && (s_isUseful || ((droneMode() || s_follower.away()) && s_shown.pos.y - linkPosition().y < LinkFollower::kReach)); }
bool busy() { return s_errand.kind != Errand::Kind::None; } // Link stays where he is
uint32_t s_offer = 0; // what the game offered last
constexpr uint32_t kOfferTalk = 18, kOfferTake = 22, kOfferEquip = 25, kOfferLift = 17, kOfferCook = 49;
bool prompted() { return canInteract() && Clock::now() - s_prompted < std::chrono::milliseconds(200); }
bool playsScene() { return (inScene() || standsIn()) && Clock::now() - s_scenePlayed < std::chrono::milliseconds(300); }
// The game knows its flags and the tags of its actors by the CRC-32 of their names.
constexpr uint32_t nameHash(std::string_view name) {
    uint32_t crc = ~0u;
    for (const char c : name) {
        crc ^= static_cast<uint8_t>(c);
        for (int i = 0; i < 8; ++i) crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320 : 0);
    }
    return ~crc;
}
// One of the yes/no flags of the save being played
bool gameFlag(std::string_view name) {
    constexpr uint32_t kGameDataInstance = 0x1046D5B0, kGameDataNow = 0x700, kBoolCount = 0x04, kBools = 0x0C, kFlagValue = 0x07, kFlagHash = 0x08;
    const uint32_t manager = cemu::readU32(kGameDataInstance), now = cemu::isHeapPointer(manager) ? cemu::readU32(manager + kGameDataNow) : 0;
    const uint32_t params = cemu::isHeapPointer(now) ? cemu::readU32(now) : 0, list = cemu::isHeapPointer(params) ? cemu::readU32(params + kBools) : 0;
    if (!cemu::isHeapPointer(list)) return false;
    const uint32_t hash = nameHash(name);
    uint32_t low = 0, high = std::min(cemu::readU32(params + kBoolCount), 0x20000u); // sorted
    while (low < high) {
        const uint32_t middle = (low + high) / 2, flag = cemu::readU32(list + middle * 4);
        if (!cemu::isHeapPointer(flag)) return false;
        const uint32_t its = cemu::readU32(flag + kFlagHash);
        if (its == hash) return cemu::memoryBase[flag + kFlagValue] & 1;
        its < hash ? low = middle + 1 : high = middle;
    }
    return false;
}
bool hasTag(uint32_t actor, uint32_t tag) {
    constexpr uint32_t kActorParam = 0x39C, kParamLink = 0x68, kLinkTagCount = 0x49C, kLinkTags = 0x4A0;
    const uint32_t param = cemu::readU32(actor + kActorParam), link = cemu::isHeapPointer(param) ? cemu::readU32(param + kParamLink) : 0;
    const uint32_t tags = cemu::isHeapPointer(link) ? cemu::readU32(link + kLinkTags) : 0;
    if (!cemu::isHeapPointer(tags)) return false;
    for (uint32_t i = 0, count = std::min(cemu::readU32(link + kLinkTagCount), 64u); i < count; ++i) if (cemu::readU32(tags + i * 4) == tag) return true;
    return false;
}
// What Stasis can stop, with the same rule as the game: some objects, and enemies once it was improved.
bool stoppable(uint32_t actor) {
    constexpr uint32_t kObject = 0xC2AC3213, kEnemy = 0x35960905, kStrongEnemy = 0x4806038D, kAlways = 0x6C5267D2;
    return hasTag(actor, kObject) || ((s_stasisPlus || hasTag(actor, kAlways)) && (hasTag(actor, kEnemy) || hasTag(actor, kStrongEnemy)));
}
// The powers received so far. A new one is chosen at once.
void readPowers() {
    TIMED("  readPowers");
    using Has = RuneChoice::Has;
    static Clock::time_point read;
    static uint32_t before = ~0u;
    const auto now = Clock::now();
    if (now - read < std::chrono::milliseconds(500)) return;
    read = now;
    const bool all = s_settings.allPowers;
    uint32_t found = 0;
    if (gameFlag("IsGet_Obj_RemoteBomb")) found |= Has::bit(Rune::RoundBomb) | Has::bit(Rune::CubeBomb);
    if (gameFlag("IsGet_Obj_RemoteBombBall")) found |= Has::bit(Rune::RoundBomb);
    if (gameFlag("IsGet_Obj_RemoteBombCube")) found |= Has::bit(Rune::CubeBomb);
    if (gameFlag("IsGet_Obj_Magnetglove")) found |= Has::bit(Rune::Magnesis);
    if (gameFlag("IsGet_Obj_StopTimer")) found |= Has::bit(Rune::Stasis);
    if (gameFlag("IsGet_Obj_IceMaker")) found |= Has::bit(Rune::Cryonis);
    s_stasisPlus = all || gameFlag("IsGet_Obj_StopTimerLv2");
    s_powers = all ? ~0u : found;
    const uint32_t gained = found & ~std::exchange(before, found);
    if (all || gained == 0 || !runesReady()) return;
    int first = 0;
    while (!(gained >> first & 1)) ++first;
    if (gained >> first > 3) return; // several at once: another save was loaded
    s_rune.rune = static_cast<Rune>(first);
    logLine("New power %d", first);
    notice(L"New Sheikah power", { runeInfo(s_rune.rune).name }, 4);
}
double seconds() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }

// The world isn't on the screen: a menu, the map or a loading screen hides it.
Clock::time_point s_worldDrawn;
Blackout s_blackout;
bool s_gameMenu = false; // its inventory, or the slate with its map. During a scene, the world is still drawn behind them, Link too
bool covered() { return s_gameMenu || Clock::now() - s_worldDrawn > std::chrono::milliseconds(150) || s_blackout.shown() <= 0; }
// The game's own black screens: the one of the scenes, and the one of the loadings
void readBlackout(float dt) {
    constexpr uint32_t kScreens = 0x1047E650, kCount = 0x14, kList = 0x18, kPhase = 0x96, kFadeDemo = 69, kFade = 78, kPauseMenu = 46, kSlateScreen = 44; // the first one: inventory, adventure log and system
    Blackout::Phase phase = Blackout::Phase::None;
    s_gameMenu = false;
    const uint32_t screens = cemu::readU32(kScreens), list = cemu::isHeapPointer(screens) && cemu::readU32(screens + kCount) > kFade ? cemu::readU32(screens + kList) : 0;
    if (cemu::isHeapPointer(list)) {
        const auto phaseOf = [&](uint32_t index) -> uint32_t {
            const uint32_t screen = cemu::readU32(list + index * 4);
            return cemu::isHeapPointer(screen) ? cemu::memoryBase[screen + kPhase] : 0;
        };
        s_gameMenu = phaseOf(kPauseMenu) != 0 || phaseOf(kSlateScreen) != 0;
        for (const uint32_t index : { kFadeDemo, kFade }) {
            const uint32_t now = phaseOf(index);
            if (now == 2 || (now > 0 && now < 4 && phase != Blackout::Phase::Shut)) phase = static_cast<Blackout::Phase>(now);
        }
    }
    s_blackout.update(phase, dt);
}
// The slate, during the flight: the game's own button opens it, and B closes it.
uint32_t s_mapButton = 0;
Clock::time_point s_mapUntil;
void askMap() {
    if (!s_flying || inScene() || (!s_gameMenu && (!inFlight() || covered() || busy()))) return;
    s_mapButton = s_gameMenu ? kPadB : kPadMinus;
    s_mapUntil = Clock::now() + std::chrono::milliseconds(120);
    if (!s_gameMenu) logLine("Opens the map");
}
bool loading() { return inFlight() && !s_gameMenu && Clock::now() - s_lastTick > std::chrono::milliseconds(300); }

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
    TIMED("  readConditions");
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

// Air rising above fires, as the game keeps it. See fpvUpdraft in the .asm
constexpr uint32_t kFireBase = 0x1C, kFirePower = 0x34, kFireHeight = 0x38, kFireRadius = 0x3C, kFireOn = 0x40;
struct Fire {
    Updraft air;
    Clock::time_point seen;
};
std::unordered_map<uint32_t, Fire> s_fires;

// The rising air the drone is in: above fires, and what the game makes itself.
void readUpdrafts(Vec3 drone) {
    TIMED("  readUpdrafts");
    static float told = 0;
    const auto now = Clock::now();
    std::erase_if(s_fires, [&](const auto& fire) { return now - fire.second.seen > std::chrono::milliseconds(300); });
    Vec3 lift;
    for (const auto& [object, fire] : s_fires) lift = strongest(lift, fire.air.at(drone));
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    if (cemu::isHeapPointer(manager)) {
        const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
        uint32_t node = cemu::readU32(head + 4);
        for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
            const uint32_t actor = node - nodeOffset;
            if (!cemu::isHeapPointer(actor)) break;
            const char* name = gameString(cemu::readU32(actor + kActorName));
            // Revali's Gale: always there, moved under Link and awake for about 13 seconds
            const bool gale = std::strcmp(name, "Obj_SupportApp_Wind") == 0;
            if (!gale && std::strncmp(name, "AscendingCurrent", 16) != 0) continue;
            if (cemu::memoryBase[actor + kActorState] != kActorAwake) continue;
            const Vec3 scale = cemu::readVec3(actor + kActorScale), up{ cemu::readFloat(actor + kActorMatrix + 4), cemu::readFloat(actor + kActorMatrix + 20), cemu::readFloat(actor + kActorMatrix + 36) };
            if (!isFinite(scale) || !isFinite(up)) continue;
            const float speed = gale ? 20.0f : std::strstr(name, "_Slow") ? 7.0f : 12.0f;
            lift = strongest(lift, Updraft{ positionOf(actor), normalize(up), scale.x, scale.y * 2, speed }.at(drone));
        }
    }
    s_conditions.updraft = lift;
    const float speed = length(lift);
    if ((speed > 1) != (told > 1)) logLine(speed > 1 ? "Rising air, %.0f m/s" : "Out of the rising air", speed);
    told = speed;
}

// Light on the drone, close to the one of the game
void readLight() {
    TIMED("  readLight");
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
    const bool fight = s_settings.interactions && Clock::now() - s_bossTime < std::chrono::seconds(5);
    const bool aim = s_flying && !s_follower.returning() && (fight || s_settings.enemies != Enemies::Ignore);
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
        || has("RockBall") || has("Rock_") || has("BarrelBomb") || has("Bomb_Weapon") || has("ForThrowing")
        || starts("GanonSeaOfFlame") || starts("GanonThunder") || starts("GanonTornado")) { // Ganon's own
        out = Attack::Heavy;
    } else {
        return false;
    }
    return true;
}

// The first body of an actor that is in the world and that `wanted` accepts, from the name of its set and its own.
template <class Wanted>
uint32_t bodyInWorld(uint32_t actor, Wanted wanted, bool orNotYet = false) {
    const uint32_t physics = cemu::isHeapPointer(actor) ? cemu::readU32(actor + kActorPhysics) : 0;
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
            if (!cemu::isHeapPointer(body) || !(orNotYet || cemu::readU32(body + kBodyFlags) & kBodyInWorld)) {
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

// Skeletons that come out of the ground at night: until then the game keeps them, unseen, right where it thinks Link is.
// That is under the drone, even high in the air. Nothing can hurt them yet: their "Tgt" bodies aren't in the world.
bool stillBuried(uint32_t actor, const char* name) {
    if (std::strncmp(name, "Enemy_", 6) != 0 || std::strstr(name, "_Bone") == nullptr) return false;
    const auto canBeHurt = [](const char* set, const char*, uint32_t) { return std::strcmp(set, "Tgt") == 0; };
    return bodyInWorld(actor, canBeHurt, true) != 0 && bodyInWorld(actor, canBeHurt) == 0;
}

// Is this actor exploding? Whatever explodes in the game has a body for it, only in the world during the blast.
bool explodes(uint32_t actor) {
    return bodyInWorld(actor, [](const char* set, const char* body, uint32_t) { return std::strcmp(set, "Atk") == 0 && std::strstr(body, "Explode"); }) != 0;
}

void writePlace(uint32_t matrix, const Placement& place) {
    for (uint32_t i = 0; i < 3; ++i) {
        for (uint32_t k = 0; k < 3; ++k) cemu::writeFloat(matrix + i * 16 + k * 4, (&place.axes[k].x)[i]);
        cemu::writeFloat(matrix + i * 16 + 12, (&place.pos.x)[i]);
    }
}
// Upright, facing `ahead`
Placement uprightAt(Vec3 pos, Vec3 ahead) {
    ahead = normalize({ ahead.x, 0, ahead.z }, { 0, 0, 1 });
    return { { cross({ 0, 1, 0 }, ahead), { 0, 1, 0 }, ahead }, pos };
}

// The game's body a ray stopped on, 0 when it isn't known
uint32_t bodyHit(uint32_t scratch) {
    const uint32_t collidable = cemu::readU32(scratch + kRayHitCollidable);
    if (!cemu::isHeapPointer(collidable)) {
        return 0;
    }
    const auto toOwner = static_cast<int8_t>(cemu::readU32(collidable + kCollidableOwner) >> 24);
    return cemu::readU32(collidable + toOwner + kHavokBody);
}

// For the log: what the drone touched in this step
struct Touched {
    uint32_t body = 0, filter = 0;
};
std::vector<Touched> s_touched;

std::string nameOfTouched(const Touched& touched) {
    std::string owner = "the world";
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    if (cemu::isHeapPointer(manager)) {
        const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
        uint32_t node = cemu::readU32(head + 4);
        for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
            const uint32_t actor = node - nodeOffset;
            if (cemu::isHeapPointer(actor) && bodyInWorld(actor, [&](const char*, const char*, uint32_t body) { return body == touched.body; })) {
                owner = gameString(cemu::readU32(actor + kActorName));
                break;
            }
        }
    }
    const uint32_t havok = cemu::isHeapPointer(touched.body) ? cemu::readU32(touched.body + kBodyHavok) : 0;
    char text[200];
    std::snprintf(text, sizeof text, "%.60s (%.40s, layer %u)", owner.c_str(), cemu::isHeapPointer(havok) ? gameString(cemu::readU32(havok + kHavokName) & ~1u) : "?", touched.filter >> 31 ? touched.filter >> 25 & 0x1F : touched.filter & 0x1F);
    return text;
}

// What was thrown at once would collide and explode right in front of the drone: one group for all.
void keepApart() {
    TIMED("  keepApart");
    for (Thrown& object : s_thrown) {
        if (!object.there() || object.removed || Clock::now() - object.time > std::chrono::seconds(5)) continue;
        const uint32_t body = bodyInWorld(object.actor, [](const char* set, const char*, uint32_t) { return std::strcmp(set, "Body") == 0; }, true);
        if (body == 0) continue;
        const uint32_t at = cemu::readU32(body + kBodyHavok) + kHavokFilter, filter = cemu::readU32(at);
        if (object.group == 0) {
            object.group = filter & kFilterGroup;
            for (const Thrown& other : s_thrown) if (&other != &object && other.volley == object.volley && other.group != 0 && other.there()) object.group = other.group;
        }
        if (object.group != 0 && (filter & kFilterGroup) != object.group) cemu::writeU32(at, (filter & ~kFilterGroup) | object.group);
    }
}

bool Thrown::there() const {
    return actor != 0 && Clock::now() - time < std::chrono::seconds(20) && std::strcmp(gameString(cemu::readU32(actor + kActorName)), name) == 0;
}

// It would stay for good, or fall for good under the ground: is it time to remove it?
bool Thrown::done() const {
    const auto now = Clock::now();
    if (!inFlight() || now - time > std::chrono::seconds(12)) return true;
    if (jump == Clock::time_point{}) return false;
    return now - jump > std::chrono::milliseconds(2500)
        || (now - jump > std::chrono::milliseconds(500) && positionOf(actor).y < ground);
}
// Did the ray stop on something the drone dropped or threw?
bool hitOwnBomb(uint32_t scratch) {
    const uint32_t hit = bodyHit(scratch);
    const auto isPartOf = [&](uint32_t actor) {
        return actor != 0 && bodyInWorld(actor, [&](const char*, const char*, uint32_t body) { return body == hit; }) != 0;
    };
    return hit != 0 && ((s_rayOwner == RayOwner::Flung && isPartOf(s_flung)) || (!s_carried.pull && isPartOf(s_carried.actor)) || isPartOf(s_bombs[0].out) || isPartOf(s_bombs[1].out)
        || std::any_of(std::begin(s_thrown), std::end(s_thrown), [&](const Thrown& object) { return object.there() && isPartOf(object.actor); })
        || std::any_of(s_orbit.ones.begin(), s_orbit.ones.end(), [&](const Orbit::One& one) { return isPartOf(one.actor); }));
}

// Collisions with the ground only: did the ray stop on something else? The ground of the big map is on its own, rocks
// and buildings are in bodies named after their square ("E-6-2_EntityGround_0"). Shrines have no such ground: there,
// their own walls and floors stay.
bool hitOtherThanGround(uint32_t scratch) {
    const uint32_t body = bodyHit(scratch), havok = cemu::isHeapPointer(body) ? cemu::readU32(body + kBodyHavok) : 0;
    if (!cemu::isHeapPointer(havok)) return false;
    const std::string_view name = gameString(cemu::readU32(havok + kHavokName) & ~1u);
    if (name.starts_with("Tera") || name.starts_with("Terrain")) return false;
    const bool ofBigMap = name.size() > 6 && name[1] == '-' && name[3] == '-' && name[5] == '_';
    return ofBigMap || name.find("_Entity") == name.npos;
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

// Does the game still have this actor? Its memory keeps its name after it is gone.
bool isListed(uint32_t actor) {
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    if (!cemu::isHeapPointer(manager)) return false;
    const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
    uint32_t node = cemu::readU32(head + 4);
    for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
        if (node - nodeOffset == actor) return true;
    }
    return false;
}

bool GearObject::there() const {
    return actor != 0 && std::strcmp(gameString(cemu::readU32(actor + kActorName)), GameGear::kActor) == 0;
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

bool isCarried(uint32_t actor) { // or just let go
    return actor == s_carried.actor || (actor == s_carried.dropped && Clock::now() - s_carried.when < std::chrono::milliseconds(900));
}

void takeStrikes(float dt) {
    TIMED("  takeStrikes");
    constexpr float kRange = 20, kMinSpeed = 5, kMaxSpeed = 150; // faster, it was moved by the game
    constexpr float kArrowReach = 0.35f;                         // any closer looks like a hit from the camera
    constexpr float kChargeSpeed = 6;                            // enemies running into the drone
    if (Clock::now() - s_struckAt < std::chrono::milliseconds(1500)) return; // its own lightning already threw it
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
        if (!(length(place.pos - drone) < kRange) || isCarried(actor) || s_orbit.has(actor) || stillBuried(actor, name)) {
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
            || (now - s_laser.shot < std::chrono::seconds(2) && std::strcmp(name, s_laser.actor) == 0)) {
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
        if (speed < slowest || speed > kMaxSpeed || dot(closing, hit.at) > 0.2f * length(closing) * length(hit.at) || belongsToLink(actor, false)) {
            continue; // too slow, already going away, or what Link carries: it jumps with him when he follows the drone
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

// Calls `with` for everything the game has around the drone, what is asleep aside
template <class With>
void forEachActor(With with) {
    const uint32_t manager = cemu::readU32(kActorMgrInstance);
    if (!cemu::isHeapPointer(manager)) {
        return;
    }
    const uint32_t head = manager + kActorListHead, nodeOffset = cemu::readU32(manager + kActorListNode);
    uint32_t node = cemu::readU32(head + 4);
    for (uint32_t i = 0; i < kMaxActors && node != head && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + 4)) {
        const uint32_t actor = node - nodeOffset;
        if (!cemu::isHeapPointer(actor)) {
            break;
        }
        const char* name = gameString(cemu::readU32(actor + kActorName));
        if (cemu::memoryBase[actor + kActorState] == kActorAwake && !s_orbit.has(actor)) with(actor, name);
    }
}
// What the drone fights: the enemies, and the bosses, weak points and machines that have other names
bool isPart(const char* name) { // of a boss: what it holds or throws, and the pictures it leaves behind
    for (const char* part : { "_Weapon", "AfterImage", "Bullet", "Spear_Ganon", "Arrow", "_Attention", "_ChildDevice" }) if (std::strstr(name, part) != nullptr) return true;
    return false;
}
bool isBoss(const char* name) {
    for (const char* start : { "Enemy_SiteBoss_", "Enemy_Ganon", "Priest_Boss_Normal", "Priest_Boss_Giant", "Priest_Boss_ShadowClone" }) if (std::strncmp(name, start, std::strlen(start)) == 0) return !isPart(name);
    return false;
}
bool isFoe(const char* name) {
    if (std::strncmp(name, "Enemy_", 6) == 0) return !isPart(name);
    for (const char* start : { "RemainsWater_WeakPoint", "RemainsElectric_WeakPoint", "RemainsWind_Battery", "RemainsFire_Drone", "RemainsElectricCannon", "TwnObj_GanonGrudgeSolid_Eyeball" }) if (std::strncmp(name, start, std::strlen(start)) == 0) return true;
    return isBoss(name);
}
template <class With>
void forEachEnemy(With with) {
    forEachActor([&](uint32_t actor, const char* name) { if (isFoe(name) && !stillBuried(actor, name)) with(actor, name); });
}

// What an actor offers to Link: each of its offers has a name, like Talk, Open or Pick.
bool offers(uint32_t actor, std::initializer_list<const char*> names) {
    constexpr uint32_t kOffers = 0x3D0, kOfferCount = 0x08, kOfferList = 0x0C, kOfferSize = 0x48, kOfferData = 0x04, kOfferName = 0x0C;
    const uint32_t all = cemu::isHeapPointer(actor) ? cemu::readU32(actor + kOffers) : 0, list = cemu::isHeapPointer(all) ? cemu::readU32(all + kOfferList) : 0;
    if (!cemu::isHeapPointer(list)) return false;
    for (uint32_t i = 0, count = std::min(cemu::readU32(all + kOfferCount), 16u); i < count; ++i) {
        const uint32_t offer = list + i * kOfferSize, data = cemu::readU32(offer + kOfferData);
        if (cemu::readU32(offer) != actor || !cemu::isHeapPointer(data)) continue;
        const char* name = gameString(cemu::readU32(data + kOfferName));
        for (const char* wanted : names) if (std::strcmp(name, wanted) == 0) return true;
    }
    return false;
}

bool isDarkBeast(uint32_t actor) { return actor != 0 && std::strcmp(gameString(cemu::readU32(actor + kActorName)), "Enemy_GanonBeast") == 0; }

// The middle of the part of an actor that is hurt, by the first of these names it has. The game puts one on each weak point.
bool hurtPart(uint32_t actor, std::initializer_list<const char*> names, Vec3& at) {
    constexpr uint32_t kHavokMiddle = 0x140;
    for (const char* wanted : names) {
        const uint32_t body = bodyInWorld(actor, [&](const char* set, const char* name, uint32_t) { return std::strcmp(set, "Tgt") == 0 && std::strcmp(name, wanted) == 0; });
        if (body == 0) continue;
        at = cemu::readVec3(cemu::readU32(body + kBodyHavok) + kHavokMiddle);
        if (isFinite(at) && length(at - positionOf(actor)) < 60) return true;
    }
    return false;
}
DronePose eyePose();
struct Bones;
void placesOfBones(uint32_t actor, const char* start, std::vector<Vec3>& places);
// Dark Beast Ganon has sixteen, and only those Zelda lights up can be hurt: the game moves the others to a layer nothing touches.
// The one the pilot looks at, on this side of him.
bool litPoint(uint32_t beast, Vec3& at) {
    constexpr uint32_t kHavokMiddle = 0x140, kHavokCollidable = 0x10, kNothingTouches = 17;
    const DronePose eye = eyePose();
    const Vec3 middle = positionOf(beast) + Vec3{ 0, 30, 0 };
    float best = 1e9f;
    static std::vector<Vec3> marks; // where the circles are drawn, on his skin. The bodies are deep under it
    marks.clear();
    placesOfBones(beast, "Eff_Weakness", marks);
    bodyInWorld(beast, [&](const char* set, const char* name, uint32_t body) {
        if (std::strcmp(set, "Tgt") != 0 || std::strncmp(name, "WeakPoint", 9) != 0) return false;
        const uint32_t havok = cemu::readU32(body + kBodyHavok);
        Vec3 here = cemu::readVec3(havok + kHavokMiddle);
        if ((cemu::readU32(havok + kHavokCollidable + kCollidableFilter) & 0x1F) == kNothingTouches || !isFinite(here) || length(here - middle) > 120) return false;
        const Vec3 inside = here;
        float closest = 12;
        for (const Vec3 mark : marks) if (const float away = length(mark - inside); away < closest) closest = away, here = mark;
        const Vec3 to = normalize(here - eye.pos);
        const float rank = 1 - dot(to, eye.fwd) + (dot(to, here - middle) > 5 ? 2.0f : 0.0f);
        if (rank < best) best = rank, at = here;
        return false; // all of them
    });
    return best < 1e9f;
}
// The weak point of an enemy: the eye of Ganon's scourges and of the Hinoxes, the one of a Guardian, the glowing parts of the Divine Beasts...
bool weakPoint(uint32_t enemy, Vec3& at) {
    const char* name = gameString(cemu::readU32(enemy + kActorName));
    const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
    if (is("Enemy_Guardian")) { // another actor, on its head
        const Vec3 feet = positionOf(enemy);
        float nearest = 6;
        forEachActor([&](uint32_t actor, const char* other) {
            Vec3 middle;
            if (std::strcmp(other, "GuardianWeakPoint") != 0 || !(length(positionOf(actor) - feet) < 12) || !hurtPart(actor, { "TgtBody" }, middle)) return;
            const float away = std::hypot(middle.x - feet.x, middle.z - feet.z);
            if (away < nearest) nearest = away, at = middle;
        });
        return nearest < 6;
    }
    if (std::strcmp(name, "Enemy_GanonBeast") == 0) return litPoint(enemy, at);
    if (std::strncmp(name, "Enemy_", 6) != 0) return hurtPart(enemy, { "TgtHead", "TgtBody", "Tgt" }, at);
    if (std::strcmp(name, "Enemy_Ganon") == 0) return hurtPart(enemy, { "TgHead" }, at);
    return hurtPart(enemy, { "Eye_Tg", "TgtEye" }, at);
}

// Where to aim at it, and how big it is
Vec3 aimPoint(uint32_t enemy) {
    Vec3 weak;
    if (weakPoint(enemy, weak)) return weak;
    if (isDarkBeast(enemy)) return positionOf(enemy) + Vec3{ 0, 30, 0 }; // none for now: his body
    const Vec3 feet = positionOf(enemy), at = cemu::readVec3(enemy + kActorAttention);
    if (isFinite(at) && length(at - feet) < 12) return at;
    const Box box = boxOf(enemy);
    return placementOf(enemy).toWorld((box.min + box.max) * 0.5f);
}
float sizeOf(uint32_t enemy) {
    const Box box = boxOf(enemy);
    return std::clamp(length(box.max - box.min) * 0.35f, 0.5f, 6.0f);
}
int lifeOf(uint32_t enemy) { return static_cast<int>(cemu::readU32(enemy + kActorLife)); }
// Can it still be fought? What isn't an enemy, like the eyes of the malice, has no life of its own: it can be hurt or it can't.
bool standing(uint32_t enemy) {
    const char* name = gameString(cemu::readU32(enemy + kActorName));
    Vec3 at;
    return std::strncmp(name, "Enemy_", 6) == 0 || std::strncmp(name, "Priest_", 7) == 0 ? lifeOf(enemy) > 0 : weakPoint(enemy, at);
}

uint32_t follow(uint32_t address) { return cemu::isHeapPointer(address) ? cemu::readU32(address) : 0; }
// The first model an actor is made of
uint32_t unitOf(uint32_t actor) {
    const uint32_t model = follow(actor + kActorModel);
    return cemu::isHeapPointer(model) ? follow(follow(cemu::readU32(model + kModelUnits))) : 0;
}
// The matrices of its bones, and how many. Nothing when there are none
struct Bones { uint32_t matrices = 0, resource = 0, count = 0; };
Bones bonesOf(uint32_t unit) {
    const uint32_t skeleton = cemu::isHeapPointer(unit) ? cemu::readU32(unit + kUnitSkeleton) : 0, resource = follow(skeleton);
    const uint32_t matrices = resource != 0 ? cemu::readU32(skeleton + kSkeletonWorld) : 0;
    if (!cemu::isHeapPointer(resource) || !cemu::isHeapPointer(matrices)) return {};
    return { matrices, resource, std::min<uint32_t>(cemu::readU32(resource + 8) >> 16, 512) };
}
uint32_t boneNamed(const Bones& bones, const char* name) { // its matrix
    for (uint32_t i = 0; i < bones.count; ++i) {
        const uint32_t bone = bones.resource + kSkeletonBones + i * kBoneSize;
        if (std::strcmp(reinterpret_cast<const char*>(cemu::memoryBase + bone + cemu::readU32(bone)), name) == 0) return bones.matrices + i * 48;
    }
    return 0;
}
Vec3 bonePlace(uint32_t matrix) { return { cemu::readFloat(matrix + 12), cemu::readFloat(matrix + 28), cemu::readFloat(matrix + 44) }; }
void placesOfBones(uint32_t actor, const char* start, std::vector<Vec3>& places) { // those whose name starts like that
    const Bones bones = bonesOf(unitOf(actor));
    for (uint32_t i = 0; i < bones.count; ++i) {
        const uint32_t bone = bones.resource + kSkeletonBones + i * kBoneSize;
        if (std::strncmp(reinterpret_cast<const char*>(cemu::memoryBase + bone + cemu::readU32(bone)), start, std::strlen(start)) != 0) continue;
        if (const Vec3 at = bonePlace(bones.matrices + i * 48); isFinite(at)) places.push_back(at);
    }
}

void Elsewhere::learn(uint32_t unit) {
    const Bones now = bonesOf(unit);
    std::erase_if(bones, [&](const Bone& bone) { return bone.at >= now.matrices && bone.at < now.matrices + now.count * 48; });
    const bool first = !units.empty() && units.front() == unit;
    for (uint32_t i = 0; i < std::min(now.count, 200u); ++i) {
        Bone bone{ now.matrices + i * 48, {} };
        for (uint32_t k = 0; k < 12; ++k) bone.is[k] = cemu::readFloat(bone.at + k * 4);
        if (first && i == 0) origin = { bone.is[3], bone.is[7], bone.is[11] };
        bones.push_back(bone);
    }
    if (!upright || bones.empty() || !first) return;
    Vec3 axes[3]; // of its root
    for (uint32_t k = 0; k < 3; ++k) axes[k] = normalize({ bones[0].is[k], bones[0].is[4 + k], bones[0].is[8 + k] }, { k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f });
    for (Bone& bone : bones) for (uint32_t k = 0; k < 4; ++k) {
        Vec3 v{ bone.is[k], bone.is[4 + k], bone.is[8 + k] };
        if (k == 3) v = v - origin;
        v = { dot(v, axes[0]), dot(v, axes[1]), dot(v, axes[2]) };
        if (k == 3) v = v + origin;
        bone.is[k] = v.x, bone.is[4 + k] = v.y, bone.is[8 + k] = v.z;
    }
}
void Elsewhere::take(uint32_t what) {
    *this = {};
    actor = what;
    const uint32_t model = cemu::readU32(actor + kActorModel);
    if (!cemu::isHeapPointer(model)) return;
    const uint32_t count = std::min(cemu::readU32(model + kModelUnitCount), 6u), list = cemu::readU32(model + kModelUnits);
    for (uint32_t i = 0; i < count && cemu::isHeapPointer(list); ++i) {
        const uint32_t unit = follow(cemu::readU32(list + i * 4));
        if (!cemu::isHeapPointer(unit)) continue;
        units.push_back(unit);
        learn(unit);
    }
    to = origin;
}
void Elsewhere::show() const {
    const float c = std::cos(turn) * size, s = std::sin(turn) * size, stands = std::cos(tilt), lies = std::sin(tilt);
    for (const uint32_t unit : units) { // else the game believes it is out of sight, and doesn't draw it
        cemu::writeFloat(unit + kUnitSphere, to.x);
        cemu::writeFloat(unit + kUnitSphere + 4, to.y);
        cemu::writeFloat(unit + kUnitSphere + 8, to.z);
    }
    for (const Bone& bone : bones) {
        for (uint32_t k = 0; k < 4; ++k) {
            Vec3 v{ bone.is[k], bone.is[4 + k], bone.is[8 + k] };
            if (k == 3) v = v - origin;
            v = { v.x, v.y * stands - v.z * lies, v.y * lies + v.z * stands };
            v = { v.x * c + v.z * s, v.y * size, v.z * c - v.x * s };
            if (k == 3) v = v + to;
            for (uint32_t row = 0; row < 3; ++row) cemu::writeFloat(bone.at + row * 16 + k * 4, (&v.x)[row]);
        }
    }
}
void Elsewhere::giveBack() {
    if (actor != 0 && isListed(actor)) {
        size = 1;
        turn = tilt = 0;
        to = origin;
        show();
    }
    *this = {};
}

// The camera of the drone, turned to the enemy it is locked on
DronePose eyePose() { return s_lock.look(s_drone.cameraPose()); }

std::unordered_map<uint32_t, Clock::time_point> s_useless; // tried from everywhere, for nothing
// What a pair of hands, or a beam, can lift
bool liftable(uint32_t actor, const char* name) {
    if (std::strncmp(name, "Enemy_", 6) != 0 && offers(actor, { "Grab" })) return true;
    for (const char* part : { "LiftRock", "Pot_", "Kibako", "Barrel", "RemoteBomb", "BoxIron", "Obj_Boulder", "ArmorOctarock", "Animal_Cucco", "Snowball" }) if (std::strstr(name, part)) return true;
    return Magnet::isBall(name);
}

// What only moves the way it is made to, or is too heavy to leave the ground: it is pulled.
bool pullable(const char* name) {
    for (const char* part : { "Capstan", "GearHandle", "DoorIron", "DoorStone", "BoardSeesaw", "IronDoor" }) if (std::strstr(name, part)) return true;
    return false;
}
// A door stands in front of the drone, never below it
bool isGate(const char* name) { return std::strstr(name, "Door") != nullptr; }
// Where the beam would hold it, seen from it
Vec3 gripOf(uint32_t actor, const char* name, Vec3 drone) {
    const Box box = boxOf(actor);
    Vec3 at = placementOf(actor).toLocal(drone);
    if (isGate(name)) return { std::clamp(at.x, box.min.x * 0.85f, box.max.x * 0.85f), std::clamp(at.y - 0.25f, box.min.y * 0.85f, box.max.y * 0.85f), std::clamp(at.z, box.min.z, box.max.z) };
    at = { std::clamp(at.x, box.min.x * 0.85f, box.max.x * 0.85f), box.min.y + (box.max.y - box.min.y) * 0.7f, std::clamp(at.z, box.min.z * 0.85f, box.max.z * 0.85f) };
    if (std::strstr(name, "Capstan")) std::fabs(at.x) > std::fabs(at.z) ? at.z = 0 : at.x = 0; // one of its four arms
    return at;
}

// Lets go of what the magnetic beam carries.
void dropCarried(const char* why) {
    if (s_carried.actor != 0) {
        s_carried.speed = s_magnet.velocity();
        s_carried.push = !s_carried.pull;
        s_carried.dropped = s_carried.actor;
        s_carried.when = Clock::now();
        logLine("The beam lets go (%s) at %.1f m/s", why, length(s_carried.speed));
    }
    s_carried.actor = 0;
    s_carried.move = false;
    if (s_magnet.on()) sounds().play(Cue::MagnetOff);
    s_magnet.drop();
}

// Objects are thrown by their own body. "Body" is the one that touches the world.
uint32_t objectBody(uint32_t actor) {
    return bodyInWorld(actor, [](const char* set, const char*, uint32_t) { return std::strcmp(set, "Body") == 0; });
}
Vec3 middleOf(uint32_t actor);
// What someone holds only follows the hand
bool isHeld(uint32_t body) {
    constexpr uint32_t kMotionType = 0xE8, kFollows = 4; // of Havok's body
    const uint32_t havok = cemu::readU32(body + kBodyHavok);
    return !cemu::isHeapPointer(havok) || cemu::readU32(havok + kMotionType) >> 24 == kFollows;
}
// What the magnetic beam takes: weapons too, but nobody's
bool catchable(uint32_t actor, const char* name) {
    const bool weapon = std::strncmp(name, "Weapon_", 7) == 0;
    if (!weapon && !liftable(actor, name)) return false;
    const uint32_t body = objectBody(actor);
    return body != 0 && (!weapon || !isHeld(body));
}
// The material of a weapon burns red whatever lit it, unless it says that it can burn blue. The flame then lights the same things
// as in Link's hands: lanterns, furnaces.
void burnsBlueToo(uint32_t weapon) {
    constexpr uint32_t kChemistry = 0x448, kMaterial = 0xA0, kAttributeName = 0x190, kAttribute = 0x19C, kBurns = 1, kBurnsBlue = 0x200000;
    const uint32_t material = follow(follow(weapon + kChemistry) + kMaterial);
    if (!cemu::isHeapPointer(material) || cemu::readU32(material + kAttributeName) != nameHash("attribute")) return;
    const uint32_t attribute = cemu::readU32(material + kAttribute);
    if (attribute & kBurns) cemu::writeU32(material + kAttribute, attribute | kBurnsBlue);
}
// How tall it is the way it lies
float tallOf(uint32_t actor) {
    const Box box = boxOf(actor);
    const Placement place = placementOf(actor);
    const Vec3 size = box.max - box.min;
    return std::min(std::fabs(place.axes[0].y) * size.x + std::fabs(place.axes[1].y) * size.y + std::fabs(place.axes[2].y) * size.z, std::max({ size.x, size.y, size.z }));
}
// Whether it can be pushed: scenery can't.
bool movable(uint32_t actor) { return objectBody(actor) != 0; }
// The rocks that hide something can't move until Link pulls them out of the ground, nor some weapons until they are taken.
bool isFixed(uint32_t body) {
    constexpr uint32_t kMotionType = 0xE8, kFixed = 5; // of Havok's body
    const uint32_t havok = cemu::readU32(body + kBodyHavok);
    return cemu::isHeapPointer(havok) && cemu::readU32(havok + kMotionType) >> 24 == kFixed;
}
bool inGround(uint32_t actor, uint32_t body) {
    const char* name = gameString(cemu::readU32(actor + kActorName));
    return (std::strstr(name, "LiftRock") != nullptr || std::strncmp(name, "Weapon_", 7) == 0) && isFixed(body);
}
// Havok only looks for what a body touches when it moves into it, and never for what is fixed: a rock or a weapon that was
// fixed too would fall through the floor it lies on. So it leaves the world and comes back. The game also makes the weapons
// it has put somewhere ignore the ground and the walls, one bit per layer. The others only ignore the ragdolls.
constexpr uint32_t kBodyIgnores = 0x58, kIgnoresRagdolls = 1 << 5;
struct Loosened {
    uint32_t actor = 0, body = 0;
    bool out = false;
    Clock::time_point when;
} s_loosened;
// What such a rock hid, a Korok most of the time, comes out when the rock is lifted while Link is there, less than 3 m away.
struct Dug {
    uint32_t actor = 0;
    Vec3 at;
    Clock::time_point when, there; // Link is there since
} s_dug;
bool hides(uint32_t actor) {
    constexpr uint32_t kMapObject = 0x4FC, kMapLinks = 0x28, kLinksTo = 0x10;
    const uint32_t object = cemu::readU32(actor + kMapObject);
    const uint32_t links = cemu::isHeapPointer(object) ? cemu::readU32(object + kMapLinks) : 0;
    return cemu::isHeapPointer(links) && cemu::readU32(links + kLinksTo) != 0;
}
// The zone around the hole tells it when he is in. Just after a loading it sleeps for a few seconds. 0: no zone, 1: not yet, 2: yes
int zoneAt(Vec3 hole) {
    constexpr uint32_t kSignals = 0x498, kBasic = 1;
    int state = 0;
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strcmp(name, "Area") != 0 || length(positionOf(actor) - hole) > 2.5f) return;
        state = std::max(state, cemu::readU32(actor + kSignals) & kBasic ? 2 : 1);
    });
    return state;
}
// Link stands beside the hole, on the side of the drone
Vec3 besideHole() {
    const Vec3 ahead{ s_drone.pose().fwd.x, 0, s_drone.pose().fwd.z };
    return s_dug.at + Vec3{ 0, 1.5f, 0 } - normalize(ahead, { 0, 0, 1 }) * 1.7f;
}
Vec3 feetOf(uint32_t actor) { return s_carried.object ? middleOf(actor) - Vec3{ 0, s_carried.height * 0.5f, 0 } : positionOf(actor); }

// Throws what the beam holds straight ahead.
void throwCarried() {
    if (s_carried.pull) return dropCarried("asked");
    const bool heavy = s_carried.height > 2.5f;
    s_carried.throwSpeed = s_drone.velocity() + normalize({ s_drone.pose().fwd.x, 0, s_drone.pose().fwd.z }) * (heavy ? 15.0f : 24.0f) + Vec3{ 0, 4, 0 };
    sounds().play(Cue::LaserShot);
    const uint32_t enemy = s_carried.object || s_carried.link ? 0 : s_carried.actor;
    dropCarried("thrown");
    if (enemy != 0) {
        s_flung = enemy;
        s_flungAt = { positionOf(enemy), s_carried.throwSpeed };
        s_carried.push = false;
    }
    s_carried.speed = s_carried.throwSpeed;
}

uint32_t controllerOf(uint32_t actor) {
    const uint32_t physics = cemu::readU32(actor + kActorPhysics);
    const uint32_t controller = cemu::isHeapPointer(physics) ? cemu::readU32(physics + kPhysicsController) : 0;
    return cemu::isHeapPointer(controller) ? controller : 0;
}

float smooth(float share) { return share * share * (3 - 2 * share); }

// The magnetic beam: pressing turns it on, then off. Before the drone's step.
void updateMagnet(bool pressed, float dt) {
    TIMED("  updateMagnet");
    if (!s_settings.magnet) pressed = s_magnet.on();
    if (pressed && s_magnet.on()) {
        dropCarried("asked");
    } else if (pressed) {
        s_magnet.turn(true);
        sounds().play(Cue::MagnetOn);
    }
    s_magnet.update(dt);
    s_chase.beam = smooth(s_magnet.share());
    const Vec3 drone = s_drone.pose().pos;
    if (s_carried.actor != 0 && !s_carried.link && (!isListed(s_carried.actor) || (!s_carried.object && lifeOf(s_carried.actor) <= 0))) dropCarried("gone");
    { // the end of the beam
        const float ground = s_airflow.ground(), deep = (ground >= 0 ? std::min(ground, Magnet::kReach) : Magnet::kReach) * s_magnet.share();
        Vec3 end{ 0, -deep, 0 };
        float wide = Magnet::kTop + Magnet::kSpread * deep;
        if (s_carried.actor != 0) {
            const Box box = boxOf(s_carried.actor);
            end = placementOf(s_carried.actor).toWorld((box.min + box.max) * 0.5f) - drone;
            end.y -= s_carried.height * 0.4f;
            wide = std::clamp(std::max(box.max.x - box.min.x, box.max.z - box.min.z) * 0.75f, 0.45f, 3.8f);
            if (s_carried.object && std::strncmp(gameString(cemu::readU32(s_carried.actor + kActorName)), "Weapon_", 7) == 0) wide = std::min(wide, 0.8f);
            if (s_carried.pull) {
                end = placementOf(s_carried.actor).toWorld(s_carried.grip) - drone;
                wide = 0.5f;
            }
        } else {
            Vec3 behind = s_drone.velocity() * -0.09f; // light has some weight here
            if (const float far_ = length(behind); far_ > deep * 0.45f) behind = behind * (deep * 0.45f / far_);
            end = end + Vec3{ behind.x, 0, behind.z };
        }
        const float share = s_magnet.share() <= 0 ? 1 : 1 - std::exp(-(s_carried.actor != 0 ? 16.0f : 9.0f) * dt);
        s_carried.end = s_carried.end + (end - s_carried.end) * share;
        s_carried.wide += (wide - s_carried.wide) * share;
    }
    if (!s_magnet.on()) return;
    if (s_carried.actor == 0 && s_magnet.on()) {
        float best = 1e9f, height = 1.7f;
        uint32_t found = 0;
        const auto consider = [&](uint32_t actor, Vec3 feet, float tall) {
            const float rank = Magnet::rank(drone, feet, tall, s_airflow.ground());
            if (rank < 0 || rank >= best) return false;
            best = rank;
            found = actor;
            height = tall;
            return true;
        };
        if (!linkHidden()) consider(s_player, positionOf(s_player), 1.7f);
        forEachEnemy([&](uint32_t actor, const char*) {
            const Box box = boxOf(actor);
            if (lifeOf(actor) > 0 && controllerOf(actor) != 0) consider(actor, positionOf(actor), std::clamp(box.max.y, 0.5f, 6.0f));
        });
        bool object = false;
        forEachActor([&](uint32_t actor, const char* name) {
            if (!(length(positionOf(actor) - drone) < Magnet::kReach + 4) || s_useless.contains(actor) || !catchable(actor, name)) return;
            const Box box = boxOf(actor);
            const float tall = std::clamp(tallOf(actor), 0.2f, 6.0f), wide = std::min(box.max.x - box.min.x, box.max.z - box.min.z) * 0.35f;
            Vec3 feet = middleOf(actor) - Vec3{ 0, tall * 0.5f, 0 };
            feet.x += std::clamp(drone.x - feet.x, -wide, wide); // a big one is caught by its edge too
            feet.z += std::clamp(drone.z - feet.z, -wide, wide);
            if (Magnet::rank(drone, feet, tall, s_airflow.ground()) < 0 || !s_sight.sees(actor, seconds())) return; // not through a roof
            if (consider(actor, feet, tall)) object = true;
        });
        bool pull = false;
        forEachActor([&](uint32_t actor, const char* name) {
            if (!(length(positionOf(actor) - drone) < Magnet::kReach + 4) || !pullable(name) || s_useless.contains(actor) || objectBody(actor) == 0) return;
            const Vec3 grip = placementOf(actor).toWorld(gripOf(actor, name, drone));
            const float near_ = length(grip - drone);
            const float rank = !isGate(name) ? Magnet::rank(drone, grip, 0, s_airflow.ground()) : near_ < 3.5f ? near_ : -1;
            if (rank < 0 || rank >= best) return;
            best = rank;
            found = actor;
            object = pull = true;
        });
        if (found != 0) {
            const Vec3 end = s_carried.end;
            const float wide = s_carried.wide;
            s_carried = {};
            s_carried.actor = found;
            s_carried.link = found == s_player;
            s_carried.object = object;
            s_carried.pull = pull;
            if (pull) s_carried.grip = gripOf(found, gameString(cemu::readU32(found + kActorName)), drone);
            if (object && std::strncmp(gameString(cemu::readU32(found + kActorName)), "Weapon_", 7) == 0) burnsBlueToo(found);
            s_carried.height = height;
            s_carried.end = end;
            s_carried.wide = wide;
            s_magnet.take(feetOf(found));
            sounds().play(Cue::MagnetCatch);
            logLine("The beam catches %.40s, %.1f m tall, %.1f m below", gameString(cemu::readU32(found + kActorName)), height, drone.y - positionOf(found).y);
        }
    }
    if (s_carried.actor == 0) return;
    s_carried.to = s_magnet.carry(drone, s_drone.velocity(), s_drone.radius(), s_carried.height, dt);
    if (s_carried.pull) {
        const Vec3 gap = drone - placementOf(s_carried.actor).toWorld(s_carried.grip);
        if (std::hypot(gap.x, gap.z) > 4.5f || std::fabs(gap.y) > Magnet::kReach) dropCarried("it doesn't follow");
        return;
    }
    if (s_carried.object) { // see hook_FpvBombs
        const float left = length(s_carried.to - feetOf(s_carried.actor));
        s_carried.stuck = left > 1.5f ? s_carried.stuck + dt : 0;
        if (left > 12 || s_carried.stuck > 1.2f) {
            s_useless[s_carried.actor] = Clock::now();
            dropCarried("too heavy, or held by something");
        }
        return;
    }
    s_carried.move = true;
    if (s_carried.link) s_follower.takeOff(linkPosition()); // his place is where he is put down
}

void tellMoved(uint32_t scratch, uint32_t actor) {
    if (actor == s_player) s_linkPut = s_linkTarget;
    cemu::writeU32(scratch + kMoved, actor);
    cemu::writeU32(scratch + kMover, controllerOf(actor));
}

// Does the beam move someone now? The answer goes to the .asm, 0 = no.
uint32_t moveCarried(uint32_t scratch) {
    if (s_flung != 0 && std::exchange(s_flungMoves, false)) {
        const Vec3 speed = s_flungAt.speed;
        const uint32_t enemy = s_flung;
        if (!isListed(enemy) || lifeOf(enemy) <= 0) {
            s_flung = 0;
            return 0;
        }
        if (s_flungAt.landed) {
            const int damage = std::clamp(static_cast<int>(length(speed) * 0.35f), 1, 20);
            logLine("%.40s lands at %.0f m/s, damage %d", gameString(cemu::readU32(s_flung + kActorName)), length(speed), damage);
            s_rammed[s_flung] = { damage, normalize(normalize({ speed.x, 0, speed.z }) + Vec3{ 0, 0.35f, 0 }), Clock::now() };
            s_flung = 0;
        }
        s_linkTarget = s_flungAt.at;
        tellMoved(scratch, enemy);
        return kMoveLink;
    }
    if (s_carried.actor != 0 && std::exchange(s_carried.move, false)) {
        s_linkTarget = s_carried.to;
        tellMoved(scratch, s_carried.actor);
        return kMoveLink;
    }
    if (!s_carried.object && std::exchange(s_carried.push, false) && isListed(s_carried.dropped) && controllerOf(s_carried.dropped) != 0) {
        tellMoved(scratch, s_carried.dropped);
        cemu::writeVec3(scratch, s_carried.speed);
        return kPushCharacter;
    }
    return 0;
}

// The game only offers what is in front of Link. Nobody sees him: under the drone, he looks ahead of it, then all
// around, until the game offers something.
Vec3 s_linkAhead{ 0, 0, 1 }, s_homeAhead{ 0, 0, 1 }; // where Link looks, and where he did when the drone took off
Vec3 s_useful;            // what may be used near the drone: Link goes to it
uint32_t s_usefulActor = 0;
uint32_t s_inReach = 0;   // the same, when the drone doesn't have to be exactly where the game wants Link
int s_sides = 0;          // how many of its sides were tried without an offer

// The monk at the end of a shrine is called by touching his shield, a square box around him. Its root is under it.
bool isShield(const char* name) { return std::strncmp(name, "DgnObj_GoalShield", 17) == 0; }
constexpr float kShieldHalf = 3.4f;                                                        // m
Vec3 shieldMiddle(uint32_t actor) { return positionOf(actor) + Vec3{ 0, 4, 0 }; }
Vec3 shieldFace(uint32_t actor, Vec3 from) { // where it is touched from there
    const Placement place = placementOf(actor);
    const Vec3 middle = shieldMiddle(actor), to = from - middle;
    const float farthest = std::max(std::fabs(dot(to, place.axes[0])), std::fabs(dot(to, place.axes[2])));
    const Vec3 at = middle + to * (kShieldHalf / std::max(farthest, kShieldHalf));
    return { at.x, std::clamp(at.y, middle.y - 1.5f, middle.y + 1), at.z };
}
// Chests, the Sheikah terminals (towers, shrines) and that shield face the one who uses them.
bool opensFromFront(const char* name) {
    return isShield(name) || std::strncmp(name, "TBox_", 5) == 0 || (std::strstr(name, "Terminal") != nullptr && std::strstr(name, "Body") == nullptr);
}
// What Link would ride: the drone lands, and goes with it
// Is Link on a horse, or anything else that carries him?
bool mounted() {
    constexpr uint32_t kCarrier = 0x68;
    return s_player != 0 && isListed(s_player) && cemu::isHeapPointer(cemu::readU32(s_player + kCarrier));
}
bool pushes();
bool rideable(uint32_t actor) { return offers(actor, { "Ride", "Hang" }); }
// Everything Link could use with A: things to take, open, read, buy or pray to, people to talk to, beds, fires, horses...
bool usable(uint32_t actor, const char* name) {
    const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
    if (is("Item_Conductor") || is("Enemy_") || (is("Npc_DungeonPriest") && !is("Npc_DungeonPriestDlc")) || is("DgnObj_GoalExit")) return false; // the monks have their shield, and the way out works by itself
    if (!opensFromFront(name) && !offers(actor, { "Pick", "UsePick", "Catch", "CatchOnTree", "PickUp", "PickForGuardian", "Talk", "Check", "Boot", "BootPStop", "Open", "Buy", "Cook", "Sleep", "Pray", "PullOut", "Thrust",
        "Remind", "Leave", "Display", "KillTime", "Ride", "Hang" })) return false;
    return !is("Weapon_") || !belongsToLink(actor, false);
}
void lookAround() {
    const bool cooks = holdsFood(); // only a pot then
    // The game only offers what its camera sees: the drone reaches for what it looks at.
    constexpr float kFar = 8, kFarther = 12, kSeen = 0.4f; // m, those that have their own place to stand can be further
    const Vec3 drone = s_drone.pose().pos;
    constexpr float kFaithful = 1; // the last one stays, unless another is that much closer
    float best = 1e9f;
    Vec3 armed[8]; // enemies hold their weapons
    int count = 0;
    forEachEnemy([&](uint32_t actor, const char*) { if (count < 8 && length(positionOf(actor) - drone) < kFar + 2) armed[count++] = positionOf(actor); });
    s_isUseful = false;
    uint32_t found = 0;
    std::erase_if(s_useless, [](const auto& entry) { return Clock::now() - entry.second > std::chrono::seconds(20); });
    forEachActor([&](uint32_t actor, const char* name) {
        const Vec3 at = isShield(name) ? shieldFace(actor, drone) : positionOf(actor);
        if (!(length(at - drone) < kFarther) || (length(at - drone) >= kFar && !opensFromFront(name))) return;
        // A door is as close as its closest part
        const bool gate = isGate(name) && offers(actor, { "Open" });
        const Vec3 part = gate ? placementOf(actor).toWorld(gripOf(actor, name, drone)) : at;
        const Vec3 to = (gate ? part : at + Vec3{ 0, 0.4f, 0 }) - s_view.pos;
        const float ahead = dot(normalize(to), s_view.fwd), away = length(part - drone) + 8 * (1 - ahead) - (actor == s_usefulActor ? kFaithful : 0) + (offers(actor, { "KillTime", "Ride", "Hang" }) ? 3 : 0); // rarely what one came for
        if (ahead < kSeen || !(away < best) || !usable(actor, name) || s_useless.contains(actor)) return;
        if (cooks && !offers(actor, { "Cook" })) return;
        if (!s_sight.sees(actor, seconds())) return; // not through a wall
        if (std::strncmp(name, "Weapon_", 7) == 0 && std::any_of(armed, armed + count, [&](Vec3 e) { return length(e - at) < 2; })) return;
        best = away;
        s_useful = at;
        s_isUseful = true;
        found = actor;
    });
    if (std::exchange(s_usefulActor, found) != found) s_sides = 0;
    s_inReach = found != 0 && opensFromFront(gameString(cemu::readU32(found + kActorName))) ? found : 0;
}
// Does Link stand before the door the drone looks at? The game also wants its camera close to it, and the drone's is behind the drone.
bool beforeGate() {
    if (!s_isUseful || !isListed(s_usefulActor) || !isListed(s_player) || !isGate(gameString(cemu::readU32(s_usefulActor + kActorName))) || !offers(s_usefulActor, { "Open" })) return false;
    const Placement place = placementOf(s_usefulActor);
    const Box box = boxOf(s_usefulActor);
    const Vec3 link = place.toLocal(linkPosition()), ahead = placementOf(s_player).axes[2];
    return std::fabs(link.y) < 1 && link.x > box.min.x - 0.2f && link.x < box.max.x + 0.2f && link.z > box.min.z - 1.4f && link.z < box.max.z + 1.4f
        && dot(ahead, place.axes[2]) * link.z < -0.7f * std::fabs(link.z); // he looks at it
}
// What is a little far from the camera sleeps, or doesn't look at its offers any more: not what the drone reaches for.
void keepAwake(uint32_t actor) {
    TIMED("  keepAwake");
    constexpr uint32_t kSleep = 0x3B0, kSleepOptions = 0x10, kNeverSleeps = 0x40, kOffers = 0x3D0, kOffersReach = 0x30;
    constexpr float kReach = 30; // m, from the camera
    static uint32_t woken = 0;
    if (actor == woken) return;
    const auto options = [](uint32_t of) {
        const uint32_t sleep = isListed(of) ? cemu::readU32(of + kSleep) : 0;
        return cemu::isHeapPointer(sleep) ? sleep + kSleepOptions : 0;
    };
    if (const uint32_t at = woken != 0 ? options(woken) : 0; at != 0) cemu::writeU32(at, cemu::readU32(at) & ~kNeverSleeps);
    woken = 0;
    const uint32_t at = actor != 0 ? options(actor) : 0;
    if (at == 0) return;
    if (const uint32_t offers = cemu::readU32(actor + kOffers); cemu::isHeapPointer(offers) && cemu::readFloat(offers + kOffersReach) < kReach) cemu::writeFloat(offers + kOffersReach, kReach);
    if ((cemu::readU32(at) & kNeverSleeps) != 0) return; // the game wants it too
    cemu::writeU32(at, cemu::readU32(at) | kNeverSleeps);
    woken = actor;
}
// What is at the top of a spire or on a post has no ground beside it: Link stands on it, else he hangs there, as the player would.
struct Perch {
    enum class Place { Beside, On, Hanging }; // each is tried when there is no ground at the one before
    uint32_t actor = 0;
    Place place = Place::Beside;
    // The closest wall around it, for Link to climb: the game offers nothing to someone who falls
    static constexpr int kLooks = 120; // a spire is thin
    static constexpr float kFarthest = 4, kArm = 0.45f; // m
    static constexpr float kHeights[] = { -0.6f, -1.4f, -2.4f }; // m, from the thing: the top of a spire may be too thin to be climbed
    static constexpr int kFalls = 4; // he was put against it that many times: it can't be climbed
    int looked = 0, height = 0, falls = 0;
    float wallAway = kFarthest;
    Vec3 wall, out;
    Vec3 look() const { return Vec3{ std::sin(looked * 6.28319f / kLooks), 0, std::cos(looked * 6.28319f / kLooks) } * kFarthest; }
    Vec3 from(Vec3 thing) const { return thing + Vec3{ 0, kHeights[height], 0 }; }
    bool looks() const { return place == Place::Hanging && looked < kLooks; }
    void lower() {
        falls = 0;
        wallAway = kFarthest;
        if (height + 1 < static_cast<int>(std::size(kHeights))) looked = 0, ++height;
    }
    void seen(bool hit, Vec3 at, Vec3 from) {
        ++looked;
        if (!hit || !(length(at - from) < wallAway)) return;
        wallAway = length(at - from);
        wall = at;
        out = normalize({ from.x - at.x, 0, from.z - at.z }, { 0, 0, 1 });
    }
    bool onWall() const { return place == Place::Hanging && !looks() && wallAway < kFarthest; }
} s_perch;
Clock::time_point s_grabUntil; // the stick is pushed towards the wall
// How the player would push the stick there: towards the wall, up to the top of it, then towards the thing.
bool perchStick(float& x, float& y) {
    constexpr uint32_t kClimbs = 0x90, kOnTop = 0x1; // of the move bits. Nothing else when he stands on a post
    constexpr float kFaces = 0.95f;
    if (!s_follower.hanging() || !s_perch.onWall() || !isListed(s_player) || prompted()) return false;
    const uint32_t moves = cemu::readU32(s_player + kPlayerMoveBits);
    x = 0, y = 1;
    if (moves == kClimbs) return true;
    const Vec3 thing = s_useful - linkPosition(), wall = s_perch.out * -1.0f;
    const Vec3 to = moves == kOnTop ? normalize({ thing.x, 0, thing.z }, wall) : wall;
    if (moves == kOnTop ? dot(placementOf(s_player).axes[2], to) > kFaces : Clock::now() > s_grabUntil) return false;
    const Vec3 ahead = normalize({ s_view.fwd.x, 0, s_view.fwd.z }, to);
    x = dot(to, cross(ahead, { 0, 1, 0 })), y = dot(to, ahead);
    return true;
}
bool s_linkBefore = false; // Link is looking for the ground at standingPlace()
// Is that ground too far below what he goes to?
bool noFooting(Vec3 ground) {
    constexpr float kFarBelow = 2.5f; // m
    if (!s_linkBefore || s_follower.returning() || s_usefulActor == 0 || opensFromFront(gameString(cemu::readU32(s_usefulActor + kActorName)))) return false;
    if (rideable(s_usefulActor) || offers(s_usefulActor, { "Pick", "UsePick", "Catch", "CatchOnTree" })) return false; // the beam goes there without him
    if (s_perch.actor != s_usefulActor) s_perch = { s_usefulActor };
    if (s_perch.place == Perch::Place::Hanging || s_useful.y - ground.y < kFarBelow) return false;
    s_perch.place = s_perch.place == Perch::Place::Beside ? Perch::Place::On : Perch::Place::Hanging;
    logLine("No ground near %.40s: Link %s", gameString(cemu::readU32(s_usefulActor + kActorName)), s_perch.place == Perch::Place::On ? "stands on it" : "hangs there");
    return true;
}
// Where Link stands: before what may be used, else right under the drone
Vec3 standingPlace() {
    const Vec3 drone = s_drone.pose().pos;
    if (s_carried.actor != 0 || Clock::now() - s_carried.when < std::chrono::milliseconds(700)) { // what hangs under it would break on him
        return drone - normalize({ s_drone.pose().fwd.x, 0, s_drone.pose().fwd.z }) * 2.4f;
    }
    if (!s_isUseful || !canInteract()) return drone;
    const char* name = gameString(cemu::readU32(s_usefulActor + kActorName));
    const bool front = opensFromFront(name), chest = std::strncmp(name, "TBox_", 5) == 0;
    if (s_perch.actor == s_usefulActor && s_perch.place == Perch::Place::On) return s_useful + Vec3{ 0, 1.3f, 0 };
    if (isShield(name)) return positionOf(s_usefulActor) + placementOf(s_usefulActor).axes[2] * 3.65f + Vec3{ 0, 3.3f, 0 }; // the end of the stairs
    constexpr float kSides[] = { 0, 3.14159f, 1.5708f, -1.5708f };
    const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
    const Placement place = placementOf(s_usefulActor);
    const Box box = boxOf(s_usefulActor);
    if (!front && !is("Item_") && !is("Weapon_") && !is("Npc_") && !is("NPC_") && !is("Animal_") && !is("GameRom") && std::max(box.max.x - box.min.x, box.max.z - box.min.z) > 0.6f) {
        // Doors, beds, signs, statues: against one of their four sides, where the game wants to be asked
        const Vec3 asked = cemu::readVec3(s_usefulActor + kActorAttention);
        const Vec3 at = isFinite(asked) && length(asked - place.pos) < 4 ? place.toLocal(asked) : Vec3{};
        const Vec3 from = place.toLocal(drone) - at;
        if (is("TwnObj_") && isGate(gameString(cemu::readU32(s_usefulActor + kActorName))) && offers(s_usefulActor, { "Open" })) { // before it, never at its edges
            constexpr float kAlong[] = { 0, 0.5f, -0.5f, 1.1f, -1.1f };
            const float along = std::clamp(at.x + (at.x > 0 ? -1 : 1) * kAlong[s_sides % 5], box.min.x + 0.3f, box.max.x - 0.3f);
            const Vec3 to = place.toWorld({ along, 0, (from.z < 0 ? box.min.z : box.max.z) + (from.z < 0 ? -1 : 1) * (s_sides / 5 % 2 == 0 ? 0.6f : 0.95f) });
            return { to.x, std::max(place.pos.y + 1.3f, std::min(drone.y, place.pos.y + 2.5f)), to.z };
        }
        const bool across = std::fabs(from.x) / std::max(box.max.x - box.min.x, 0.1f) > std::fabs(from.z) / std::max(box.max.z - box.min.z, 0.1f);
        const Vec3 side = rotate(across ? Vec3{ from.x < 0 ? -1.0f : 1.0f, 0, 0 } : Vec3{ 0, 0, from.z < 0 ? -1.0f : 1.0f }, { 0, 1, 0 }, kSides[s_sides % 4]);
        const float edge = std::fabs(side.x) > 0.5f ? (side.x > 0 ? box.max.x - at.x : at.x - box.min.x) : side.z > 0 ? box.max.z - at.z : at.z - box.min.z;
        const Vec3 to = place.toWorld(at + side * std::clamp(edge + (s_sides / 4 % 2 == 0 ? 0.45f : 0.8f), 0.6f, 3.5f));
        return { to.x, std::max(place.pos.y + 1.3f, std::min(drone.y, place.pos.y + 2.5f)), to.z };
    }
    Vec3 back{ drone.x - s_useful.x, 0, drone.z - s_useful.z };
    constexpr float kFromFront[] = { 1.15f, 0.8f, 1.4f }, kFromChest[] = { 0.8f, 0.95f, 0.7f }; // chests have to be touched
    const float away = front ? (chest ? kFromChest : kFromFront)[s_sides / 2 % 3] : std::clamp(length(back), 0.6f, 0.95f);
    if (front) back = placementOf(s_usefulActor).axes[2];
    else if (length(back) < 0.3f) back = { -s_drone.pose().fwd.x, 0, -s_drone.pose().fwd.z };
    if (s_perch.actor == s_usefulActor && s_perch.onWall()) return s_perch.wall + s_perch.out * Perch::kArm + Vec3{ 0, -0.9f, 0 };
    const bool hangs = s_perch.actor == s_usefulActor && s_perch.place == Perch::Place::Hanging; // his feet then
    return Vec3{ s_useful.x, hangs ? s_useful.y - 0.9f : front || drone.y < s_useful.y + 1 ? s_useful.y + 1.3f : drone.y, s_useful.z } + rotate(normalize({ back.x, 0, back.z }, { 0, 0, 1 }), { 0, 1, 0 }, kSides[s_sides % 4]) * away;
}

// The model of an actor, its shadow included. A see-through model still has a shadow.
using HiddenUnits = std::unordered_map<uint32_t, uint32_t>; // and the views they had
HiddenUnits s_hiddenUnits, s_hiddenDoll; // in the world, in the inventory
void showModel(uint32_t actor, bool visible, HiddenUnits& all = s_hiddenUnits) {
    if (visible && all.empty()) {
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
            all[unit] = views & 0xFFFF0000;
            cemu::writeU32(unit + kUnitViews, views & 0xFFFF);
        } else if (const auto hidden = all.find(unit); visible && hidden != all.end()) {
            cemu::writeU32(unit + kUnitViews, views | hidden->second);
            all.erase(hidden);
        }
    }
}

// Only its shadow is left
void unseen(uint32_t actor) {
    if (cemu::readFloat(actor + kActorOpacity) == 0) return;
    cemu::writeFloat(actor + kActorOpacity, 0);
    cemu::memoryBase[actor + kActorOpacityChanged] = 1;
}

// The Link of the inventory is an actor of its own, with his own gear, near the origin of the world. In drone mode, the drone takes his place there.
struct Doll {
    uint32_t actor = 0;
    Vec3 ahead{ 0, 0, 1 }; // the player can turn him
    Clock::time_point seen;
    DronePose camera = DronePose::lookingAt({ -0.2f, 1.2f, 4.75f }, { 0, 0.95f, 0 }); // of the game, for him alone
    float fieldOfView = 0.5236f, aside = 0.295f;
    std::vector<Food> holds; // chosen in the inventory, to be held
    float beam = 0, dip = 0, sinks = 0; // 0..1; m and m/s, the weight of what it catches
    float time = 0;
    bool shown() const { return actor != 0 && Clock::now() - seen < std::chrono::milliseconds(200); }
    Vec3 place() const { return { 0, 1.42f + 0.012f * std::sin(time * 1.7f) - dip, 0 }; }
    Vec3 tip() const { return place() - Vec3{ 0, 0.52f, 0 }; }
} s_doll;

// The game puts them in the arms of its Link: they come up into the drone's beam instead.
void holdInMenu(float dt) {
    constexpr uint32_t kHolder = 0x328, kHeldFlags = 0x370, kHeldFlag = 0x20;
    auto& holds = s_doll.holds;
    for (Food& one : holds) one.held = false;
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strncmp(name, "Item_", 5) != 0 && std::strncmp(name, "Obj_", 4) != 0 && std::strncmp(name, "Animal_", 7) != 0 && std::strncmp(name, "BeeHome", 7) != 0) return;
        if (!(length(positionOf(actor) - Vec3{ 0, 1, 0 }) < 3) || !cemu::isHeapPointer(cemu::readU32(actor + kHolder)) || (cemu::readU32(actor + kHeldFlags) & kHeldFlag) == 0) return;
        for (Food& one : holds) if (one.model.actor == actor) { one.held = true; return; }
        if (holds.size() >= Platter::kMost) return;
        holds.emplace_back();
        holds.back().model.take(actor);
        s_doll.sinks += 0.35f;
        logLine("In the inventory, the beam takes %.40s, %zu", name, holds.size());
    });
    std::erase_if(holds, [&](Food& one) {
        one.in = std::clamp(one.in + (one.held ? dt / 0.55f : -dt / 0.3f), 0.0f, 1.0f);
        if (isListed(one.model.actor) && (one.held || one.in > 0)) return false;
        one.model.giveBack();
        return true;
    });
    s_doll.beam = std::clamp(s_doll.beam + (holds.empty() ? -dt / 0.3f : dt / 0.2f), 0.0f, 1.0f);
    s_doll.sinks += (-60 * s_doll.dip - 9 * s_doll.sinks) * dt; // as on a spring
    s_doll.dip += s_doll.sinks * dt;
    const float turned = std::fmod(s_doll.time * 1.1f, 6.2831853f) - std::atan2(s_doll.ahead.x, s_doll.ahead.z); // they turn with the drone
    for (int i = 0, count = static_cast<int>(holds.size()); i < count; ++i) {
        Elsewhere& model = holds[i].model;
        const Box box = boxOf(model.actor);
        const float in = holds[i].in, share = 1 - (1 - in) * (1 - in) * (1 - in);
        model.size = 1.25f * Platter::scale(length(box.max - box.min)) * (0.1f + 0.9f * share);
        model.turn = static_cast<float>(i) - turned - (1 - share) * 7; // it comes up spinning
        Vec3 around = Platter::seat(i, count, turned, s_doll.time) * 1.1f;
        around.y -= around.z * 0.55f; // the ring leans to the camera, or they would hide each other
        const Vec3 seat = s_doll.tip() + around * share - Vec3{ 0, 0.8f * (1 - share), 0 };
        model.to = seat - rotate((box.min + box.max) * 0.5f, { 0, 1, 0 }, model.turn) * model.size;
        model.show();
    }
}

// Any layer of the game's renderer
void dressDoll(uint32_t layer) {
    if (!s_gameMenu) {
        s_doll.holds.clear();
        s_doll.beam = 0;
        return;
    }
    static Clock::time_point last;
    const auto now = Clock::now();
    if (now - last < std::chrono::milliseconds(4)) return; // once for each picture
    const float dt = std::min(std::chrono::duration<float>(now - last).count(), 0.05f);
    last = now;
    const uint32_t before = std::exchange(s_doll.actor, 0);
    forEachActor([&](uint32_t actor, const char* name) {
        const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
        if (is("PauseMenuPlayer")) s_doll.actor = actor;
        else if (!(is("Weapon_") || is("Armor_") || is("Item_Conductor")) || length(positionOf(actor) - Vec3{ 0, 1, 0 }) > 3) return;
        showModel(actor, !droneMode(), s_hiddenDoll);
    });
    if (s_doll.actor == 0) return;
    if (before == 0) logLine("The inventory shows %s", droneMode() ? "the drone" : "Link");
    s_doll.seen = Clock::now();
    s_doll.ahead = placementOf(s_doll.actor).axes[2];
    s_doll.time = std::fmod(s_doll.time + dt, 1000.0f);
    if (droneMode()) {
        holdInMenu(dt);
    } else {
        for (Food& one : s_doll.holds) one.model.giveBack();
        s_doll.holds.clear();
    }

    constexpr uint32_t kDollLayer = 10, kLayerCamera = 0x48;
    const uint32_t renderer = cemu::readU32(layer + kLayerRenderer), layers = cemu::isHeapPointer(renderer) ? cemu::readU32(renderer + kRendererLayers) : 0;
    const uint32_t his = cemu::isHeapPointer(layers) ? cemu::readU32(layers + kDollLayer * 4) : 0;
    if (!cemu::isHeapPointer(his) || cemu::readU32(his + kLayerIndex) != kDollLayer) return;
    const uint32_t camera = cemu::readU32(his + kLayerCamera), projection = cemu::readU32(his + kLayerProjection);
    if (!cemu::isHeapPointer(camera) || !cemu::isHeapPointer(projection)) return;
    const Vec3 from = cemu::readVec3(camera + kLookAtPos), to = cemu::readVec3(camera + kLookAtAt);
    const float fieldOfView = cemu::readFloat(projection + kProjectionNear + 8), aside = cemu::readFloat(projection + kProjectionNear + 28);
    if (!isFinite(from) || !isFinite(to) || !(length(to - from) > 0.5f && length(to - from) < 50) || !(fieldOfView > 0.1f && fieldOfView < 2) || !(std::fabs(aside) < 1)) return;
    s_doll.camera = DronePose::lookingAt(from, to);
    s_doll.fieldOfView = fieldOfView;
    s_doll.aside = -aside;
}

// The game may have hidden it too, when it hid Link
void showAgain(uint32_t actor) {
    showModel(actor, true);
    if (const uint32_t unit = unitOf(actor); cemu::isHeapPointer(unit)) cemu::writeU32(unit + kUnitViews, cemu::readU32(unit + kUnitViews) | 0xFFFF0000);
}

// Everything he wears and holds
template <typename F> void forLinkAndHis(F&& f) {
    const uint32_t player = s_player;
    if (!cemu::isHeapPointer(player)) return;
    f(player);
    for (uint32_t i = 0; i < kLinkedActors; ++i) {
        for (const uint32_t link : { player + kPlayerWeapons + i * kWeaponStride, player + kPlayerArmors + i * kArmorStride }) {
            const uint32_t data = cemu::readU32(link);
            if (!cemu::isHeapPointer(data) || cemu::readU32(data + kProcLinkDataId) != cemu::readU32(link + kProcLinkId)) continue;
            if (const uint32_t actor = cemu::readU32(data + kProcLinkDataActor); cemu::isHeapPointer(actor)) f(actor);
        }
    }
}

// Where the beam comes out of the drone
Vec3 belly(const DronePose& pose) { return pose.pos - pose.up * 0.06f; }

void removeLater(uint32_t actor) {
    if (actor != 0) s_toRemove.push_back(actor);
}

uint32_t slateOf() {
    static uint32_t slate = 0;
    if (slate != 0 && std::strcmp(gameString(cemu::readU32(slate + kActorName)), "Item_Conductor") == 0 && isListed(slate)) return slate;
    slate = 0;
    forEachActor([&](uint32_t actor, const char* name) { if (std::strcmp(name, "Item_Conductor") == 0) slate = actor; });
    return slate;
}

Vec3 middleOf(uint32_t actor) {
    const Box box = boxOf(actor);
    return placementOf(actor).toWorld((box.min + box.max) * 0.5f);
}
float widthOf(uint32_t actor) {
    const Box box = boxOf(actor);
    return std::clamp(length(box.max - box.min) * 0.42f, 0.22f, 0.9f);
}
float acrossOf(uint32_t actor) { // m, its real size
    const Box box = boxOf(actor);
    return std::clamp(length(box.max - box.min) * 0.6f, 0.3f, 12.0f);
}
// The lock of a chest, the top of a pedestal, or the monk's shield
Vec3 handleOf(uint32_t actor, Errand::Kind kind) {
    if (isShield(gameString(cemu::readU32(actor + kActorName)))) return shieldFace(actor, s_drone.pose().pos);
    const Placement place = placementOf(actor);
    if (kind == Errand::Kind::Slate) return place.pos + Vec3{ 0, 1.2f, 0 } + place.axes[2] * 0.14f;
    const Box box = boxOf(actor);
    return place.toWorld({ 0, box.max.y * 0.72f, box.max.z * 0.95f });
}

// A direction as a bone turns it, or back
Vec3 turnedBy(uint32_t bone, Vec3 v, bool back) {
    Vec3 out;
    for (uint32_t row = 0; row < 3; ++row) for (uint32_t k = 0; k < 3; ++k) (&out.x)[back ? k : row] += cemu::readFloat(bone + row * 16 + k * 4) * (&v.x)[back ? row : k];
    return out;
}
// What the drone does while it uses this
Gesture::Kind gestureFor(uint32_t actor, const char* name) {
    using Kind = Gesture::Kind;
    if (s_offer == kOfferTalk && !offers(actor, { "Talk", "Listen" })) return Kind::Greet; // someone behind it
    if (offers(actor, { "Pray" }) || std::strstr(name, "GoddesStatue")) return Kind::Bow;
    if (offers(actor, { "Buy" })) return Kind::Show;
    if (offers(actor, { "Sleep" })) return Kind::Settle;
    if (offers(actor, { "Open", "SystemOnOpen", "Display", "PickUp", "Boot", "BootPStop", "Cook", "PullOut", "Thrust", "Leave" })) return Kind::Hold;
    if (offers(actor, { "Talk", "Listen", "SystemOnListen" })) return Kind::Greet;
    if (offers(actor, { "Check", "SystemOnCheck", "Remind" })) return Kind::Scan;
    return offers(actor, { "KillTime" }) ? Kind::Settle : Kind::None;
}
// Where the beam holds what the errand uses, even when it turns
Vec3 usedPoint(const Errand& errand) {
    return errand.bone != 0 && isListed(errand.actor) ? bonePlace(errand.bone) + turnedBy(errand.bone, errand.local, false) : errand.at;
}
void beginUse(uint32_t actor, const char* name) {
    s_errand.kind = Errand::Kind::Use;
    s_errand.actor = actor;
    s_errand.lasts = offers(actor, { "BootPStop" });
    s_errand.gate = s_errand.door = isGate(name) && s_offer != kOfferTalk && offers(actor, { "Open", "SystemOnOpen" });
    s_errand.gesture = gestureFor(actor, name);
    s_gesture.begin(s_errand.gesture);
    const Vec3 asked = cemu::readVec3(actor + kActorAttention), middle = middleOf(actor), drone = s_drone.pose().pos;
    const bool read = s_errand.gesture == Gesture::Kind::Scan || s_errand.gesture == Gesture::Kind::Show;
    s_errand.at = !read && isFinite(asked) && length(asked - middle) < 4 ? asked : middle;
    if (s_errand.lasts) { // its screen, the game aims at its foot
        const Placement place = placementOf(actor);
        s_errand.at = place.pos + Vec3{ 0, 1.2f, 0 } - place.axes[2] * 0.4f;
    }
    s_errand.at = s_errand.at + normalize(Vec3{ drone.x - s_errand.at.x, 0, drone.z - s_errand.at.z }) * 0.1f;
    if (const Bones bones = bonesOf(unitOf(actor)); s_errand.door && boneNamed(bones, "DoubleDoor_Left") != 0 && boneNamed(bones, "DoubleDoor_Right") != 0) {
        // Two leaves, each turns around its own bone: the handles are where they meet
        const Placement place = placementOf(actor);
        const Vec3 one = bonePlace(boneNamed(bones, "DoubleDoor_Left")), other = bonePlace(boneNamed(bones, "DoubleDoor_Right"));
        const bool left = length(drone - one) < length(drone - other);
        s_errand.bone = boneNamed(bones, left ? "DoubleDoor_Left" : "DoubleDoor_Right");
        const Vec3 leaf = left ? one : other, middle_ = (one + other) * 0.5f, out = place.axes[2] * (dot(drone - place.pos, place.axes[2]) < 0 ? -0.12f : 0.12f);
        s_errand.at = middle_ + (leaf - middle_) * 0.2f + Vec3{ 0, 1.15f, 0 } + out;
        s_errand.local = turnedBy(s_errand.bone, s_errand.at - leaf, true);
    } else if (bones.matrices != 0 && !read) {
        s_errand.bone = bones.matrices;
        s_errand.local = turnedBy(bones.matrices, s_errand.at - bonePlace(bones.matrices), true);
        // A door turns around that bone, and the game aims at its middle: the handle is on the other edge
        if (s_errand.door && std::fabs(s_errand.local.x) > 0.3f && std::fabs(s_errand.local.x) < 1.2f) s_errand.local.x *= 1.7f;
        else if (std::fabs(s_errand.local.x) < 0.3f) s_errand.door = false; // it slides, or has two leaves
    }
    if (Gesture::usesBeam(s_errand.gesture)) sounds().play(Cue::MagnetOn);
    logLine("Uses %.40s, gesture %d", name, static_cast<int>(s_errand.gesture));
}
// The beam of such a gesture. time = s since it began
void beamOfUse(const Errand& errand, Vec3 from, float time) {
    const bool scans = errand.gesture == Gesture::Kind::Scan;
    s_arm.straight = scans;
    s_arm.tint = scans ? Vec3{ 60, 150, 255 } : BeamView{}.tint;
    if (scans) {
        const Vec3 across = normalize(cross(Vec3{ 0, 1, 0 }, Vec3{ from.x - errand.at.x, 0, from.z - errand.at.z }), { 1, 0, 0 });
        s_arm.reach(Gesture::reads(errand.at, across, std::clamp(acrossOf(errand.actor) * 0.3f, 0.15f, 0.55f), time), 0.12f, false);
    } else if (errand.gesture == Gesture::Kind::Show && s_lifted.actor != 0) {
        const Vec3 to = Vec3{ from.x - errand.at.x, 0, from.z - errand.at.z };
        s_arm.reach(errand.at + normalize(to) * 0.15f + Vec3{ 0, 0.32f, 0 }, 0.26f, true);
    } else {
        s_arm.reach(usedPoint(errand), 0.24f, errand.held > 0);
    }
}

// What a chest holds. Clothes have no model of their own on the ground.
std::string contentOf(uint32_t chest) {
    const uint32_t entry = cemu::readU32(chest + kChestContent), name = cemu::isHeapPointer(entry) ? cemu::readU32(entry + kChestContentName) : 0;
    const char* text = cemu::isHeapPointer(name) ? gameString(name) : "";
    const auto is = [&](const char* start) { return std::strncmp(text, start, std::strlen(start)) == 0; };
    return is("Weapon_") || is("Item_") || is("Obj_") || is("PutRupee") || is("Animal_") ? std::string(text).substr(0, 40) : std::string();
}

// The game never shows what a chest holds, and hides what was found for the first time: another one is shown.
// It is made at once, the game stops everything in some scenes.
void prepareGift(const std::string& content, uint32_t from) {
    if (s_errand.kind == Errand::Kind::Open) logLine("It holds %s", content.empty() ? "something that can't be shown" : content.c_str());
    removeLater(std::exchange(s_gift, 0));
    if (content.empty()) return;
    static uint32_t errands = 0;
    s_errand.number = ++errands;
    s_toMake.push_back({ content, uprightAt(positionOf(from) - Vec3{ 0, 7, 0 }, { 0, 0, 1 }), [number = errands](uint32_t made) {
        if (busy() && s_errand.number == number) s_gift = made;
        else removeLater(made);
    } });
}

void endFlight(const char* why, bool stay);
void beginCooking();
void clearDish();
bool s_beamAsked = false; // the magnetic beam, by the game's own button
// Who Link would talk to: the closest to him
uint32_t talker() {
    uint32_t found = 0;
    float best = 5;
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strncmp(name, "GameRom", 7) == 0 || !offers(actor, { "Talk", "Listen" })) return;
        if (const float away = length(positionOf(actor) - linkPosition()); away < best) best = away, found = actor;
    });
    return found;
}
// The button of the game's offer was pressed: the beam goes there first.
void beginErrand() {
    s_errand = {};
    const auto now = Clock::now();
    const char* name = s_isUseful && isListed(s_usefulActor) ? gameString(cemu::readU32(s_usefulActor + kActorName)) : "";
    const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
    using Kind = Errand::Kind;
    if (holdsFood()) {
        if (!prompted()) sounds().play(Cue::BombRefused);
        else if (s_offer == kOfferCook && offers(s_usefulActor, { "Cook" })) beginUse(s_usefulActor, name), beginCooking();
        else s_interactUntil = now + std::chrono::milliseconds(120); // drops it
        return;
    }
    if (prompted() && s_offer == kOfferLift) { // what Link would carry over his head: a bomb, a rock, a pot...
        s_beamAsked = s_settings.magnet && !s_magnet.on();
        if (!s_beamAsked) sounds().play(Cue::BombRefused);
        return;
    }
    const Kind kind = is("TBox_") ? Kind::Open : offers(s_usefulActor, { "Pick", "UsePick", "Catch", "CatchOnTree" }) && !is("GameRom") ? Kind::Take : name[0] != 0 && opensFromFront(name) ? Kind::Slate : Kind::None;
    const bool another = prompted() && (s_offer == kOfferTalk || (kind == Kind::Take && s_offer != kOfferTake && s_offer != kOfferEquip)); // what lies next to it
    if (kind == Kind::None && !another && name[0] != 0 && rideable(s_usefulActor)) {
        logLine("To ride %.40s", name);
        s_rideUntil = now + std::chrono::seconds(3);
        return;
    }
    if (kind == Kind::None || another) { // people, beds, pots...
        if (prompted() && (kind == Kind::None || s_offer == kOfferTalk) && isListed(s_usefulActor)) {
            const uint32_t who = s_offer == kOfferTalk && !offers(s_usefulActor, { "Talk", "Listen" }) ? talker() : 0;
            who != 0 ? beginUse(who, gameString(cemu::readU32(who + kActorName))) : beginUse(s_usefulActor, name);
        }
        else s_interactUntil = now + std::chrono::milliseconds(120);
        return;
    }
    if (kind != Kind::Take && !prompted()) { // an open chest, a terminal that was already used
        sounds().play(Cue::BombRefused);
        return;
    }
    s_errand.kind = kind;
    s_errand.actor = s_usefulActor;
    s_errand.shield = isShield(name);
    s_errand.at = kind == Kind::Take ? middleOf(s_usefulActor) : handleOf(s_usefulActor, kind);
    sounds().play(Cue::MagnetOn);
    logLine("The beam goes to %.40s", name);
    if (kind == Kind::Open) prepareGift(contentOf(s_usefulActor), s_usefulActor);
    else if (kind == Kind::Take) prepareGift(name, s_usefulActor);
}

void endErrand(const char* how) {
    if (how) logLine("The beam comes back: %s", how);
    if (s_lifted.actor != 0 && s_lifted.actor != s_gift) s_lifted.giveBack();
    s_lifted = {};
    removeLater(std::exchange(s_gift, 0));
    clearDish();
    s_errand = {};
    s_gesture.end();
    s_arm.release();
}

// The food goes from where the game has it to the end of the beam, and back.
void placeFood(Vec3 tip, float dt) {
    static float turned = 0, time = 0;
    turned = std::fmod(turned + dt * 1.1f, 6.2831853f);
    time = std::fmod(time + dt, 1000.0f);
    std::erase_if(s_food, [&](Food& food) {
        food.in = std::clamp(food.in + (food.held && !food.sunk ? dt / 0.4f : -dt / 0.35f), 0.0f, 1.0f);
        if (isListed(food.model.actor) && (food.held || food.sunk || food.in > 0)) return false;
        food.model.giveBack();
        return true;
    });
    for (int i = 0, count = static_cast<int>(s_food.size()); i < count; ++i) {
        Elsewhere& model = s_food[i].model;
        const Box box = boxOf(model.actor);
        const float share = s_food[i].sunk ? 1 - (1 - s_food[i].in) * (1 - s_food[i].in) : smooth(s_food[i].in); // it falls
        model.size = 1 + (Platter::scale(length(box.max - box.min)) - 1) * share;
        model.turn = (turned * -1.0f + static_cast<float>(i)) * share;
        const Vec3 seat = tip + Platter::seat(i, count, turned, time) - rotate((box.min + box.max) * 0.5f, { 0, 1, 0 }, model.turn) * model.size;
        model.to = model.origin + (seat - model.origin) * share;
        model.show();
    }
}
void readFood() {
    static Clock::time_point looked;
    if (Clock::now() - looked < std::chrono::milliseconds(50)) return;
    looked = Clock::now();
    constexpr uint32_t kHolder = 0x328, kHeldFlags = 0x370, kHeldFlag = 0x20;
    for (Food& food : s_food) food.held = false;
    if (!cemu::isHeapPointer(s_player)) return;
    const Vec3 link = linkPosition();
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strncmp(name, "Item_", 5) != 0 || !cemu::isHeapPointer(cemu::readU32(actor + kHolder)) || (cemu::readU32(actor + kHeldFlags) & kHeldFlag) == 0) return;
        if (!(length(positionOf(actor) - link) < 4)) return;
        for (Food& food : s_food) if (food.model.actor == actor) { food.held = true; return; }
        if (s_food.size() >= Platter::kMost) return;
        s_food.emplace_back();
        s_food.back().model.take(actor);
        logLine("The beam holds %.40s, %zu", name, s_food.size());
    });
}
void makeDish() {
    static uint32_t dishes = 0;
    s_dish.number = ++dishes;
    const Placement place = uprightAt(positionOf(s_errand.actor) - Vec3{ 0, 7, 0 }, { 0, 0, 1 });
    const auto make = [&](const std::string& name, bool lid) {
        s_toMake.push_back({ name, place, [number = dishes, lid](uint32_t made) {
            if (made == 0) return;
            if (s_dish.number != number) return removeLater(made);
            (lid ? s_dish.lid : s_dish.on.emplace_back()).take(made);
        } });
    };
    make("Weapon_Shield_040", true);
    for (const Food& food : s_food) make(gameString(cemu::readU32(food.model.actor + kActorName)), false);
}
void clearDish() {
    removeLater(s_dish.lid.actor);
    for (const Elsewhere& piece : s_dish.on) removeLater(piece.actor);
    s_dish = {};
}
// share = 0..1, out of the pot
void placeDish(Vec3 at, float share, float time) {
    if (s_dish.lid.actor == 0 || !isListed(s_dish.lid.actor)) return;
    const auto ready = [](Elsewhere& model) { // its model comes a little after it
        if (model.units.empty() && isListed(model.actor)) model.take(model.actor);
        if (!model.units.empty() && !model.upright) {
            model.upright = true;
            for (const uint32_t unit : model.units) model.learn(unit);
        }
        return !model.units.empty() && isListed(model.actor);
    };
    const float turn = time * 1.3f, grown = 0.15f + 0.85f * share;
    float top = at.y;
    if (Elsewhere& lid = s_dish.lid; ready(lid)) {
        const Box box = boxOf(lid.actor);
        lid.size = Platter::kLid / std::max(0.2f, box.max.x - box.min.x) * grown;
        lid.tilt = 3.14159f; // its handle below
        lid.turn = turn;
        const Vec3 middle{ (box.min.x + box.max.x) * 0.5f, box.min.y, (box.min.z + box.max.z) * 0.5f };
        lid.to = at - rotate(rotate(middle, { 1, 0, 0 }, lid.tilt), { 0, 1, 0 }, turn) * lid.size;
        lid.show();
    }
    for (int i = 0, count = static_cast<int>(s_dish.on.size()); i < count; ++i) {
        Elsewhere& piece = s_dish.on[i];
        if (!ready(piece)) continue;
        const Box box = boxOf(piece.actor);
        piece.size = Platter::scale(length(box.max - box.min)) * Platter::kServed * grown;
        piece.turn = turn + static_cast<float>(i) * 1.9f;
        const Vec3 foot{ (box.min.x + box.max.x) * 0.5f, box.min.y, (box.min.z + box.max.z) * 0.5f };
        piece.to = Vec3{ at.x, top, at.z } + Platter::served(i, count, turn) * grown - rotate(foot, { 0, 1, 0 }, piece.turn) * piece.size;
        piece.show();
    }
}
void leaveFood() { // the game has it again
    for (Food& food : s_food) food.model.giveBack();
    s_food.clear();
}
constexpr float kPotMouth = 0.78f; // m, above its foot
Vec3 overPot(uint32_t pot) { return positionOf(pot) + Vec3{ 0, kPotMouth + 0.5f, 0 }; }
// The meals in Link's bag: where each one is, and how many
std::unordered_map<uint32_t, uint32_t> mealsOf(std::string* newest = nullptr, const std::unordered_map<uint32_t, uint32_t>* before = nullptr) {
    constexpr uint32_t kPouch = 0x1046997C, kItems = 0x4C, kNext = 0x04, kKind = 0x08, kCount = 0x10, kName = 0x18, kMeal = 8;
    std::unordered_map<uint32_t, uint32_t> meals;
    const uint32_t pouch = cemu::readU32(kPouch), end = pouch + kItems;
    if (!cemu::isHeapPointer(pouch)) return meals;
    uint32_t item = cemu::readU32(end + kNext);
    for (int i = 0; i < 500 && item != end && cemu::isHeapPointer(item); ++i, item = cemu::readU32(item + kNext)) {
        if (cemu::readU32(item + kKind) != kMeal) continue;
        const uint32_t count = cemu::readU32(item + kCount);
        meals[item] = count;
        if (newest == nullptr) continue;
        if (const auto old = before->find(item); old == before->end() || old->second < count) *newest = gameString(cemu::readU32(item + kName));
    }
    return meals;
}
void beginCooking() {
    s_errand.cooks = true;
    s_errand.meals = mealsOf();
}

// The beam in flight, before the drone's step
void updateErrand(float dt) {
    TIMED("  updateErrand");
    using Kind = Errand::Kind;
    using Phase = Errand::Phase;
    const auto now = Clock::now();
    s_settings.interactions ? readFood() : leaveFood();
    if (std::exchange(s_errand.asked, false) && !busy()) beginErrand();
    if (now < s_rideUntil && prompted()) {
        s_rideUntil = {};
        s_interactUntil = now + std::chrono::milliseconds(120);
        s_rideAt = now + std::chrono::milliseconds(200);
    }
    if (s_rideAt != Clock::time_point{} && now > s_rideAt + std::chrono::milliseconds(800)) s_rideAt = {}; // he didn't get on
    Errand& errand = s_errand;
    errand.time += dt;
    const Vec3 home = belly(s_drone.pose());
    if (busy() && (!canInteract() || (errand.phase != Phase::Give && !isListed(errand.actor)))) endErrand("it is gone");
    const auto give = [&] { // now the game may have it
        if (!prompted()) {
            if (errand.time > 1.4f) {
                sounds().play(Cue::BombRefused);
                endErrand("the game doesn't offer it any more");
            }
            return;
        }
        s_interactUntil = now + std::chrono::milliseconds(120);
        errand.go(Phase::Give);
    };
    if (errand.kind == Kind::Take) {
        const float wide = widthOf(errand.actor);
        const Vec3 offset = errand.at - s_lifted.origin; // from its root to its middle
        switch (errand.phase) {
            case Phase::Reach:
                s_arm.reach(errand.at, wide, false);
                if (s_arm.there() || errand.time > 0.7f) {
                    s_lifted.take(errand.actor);
                    sounds().play(Cue::MagnetCatch);
                    errand.go(Phase::Lift);
                }
                break;
            case Phase::Lift:
            case Phase::Give: {
                const float share = errand.phase == Phase::Lift ? smooth(std::min(1.0f, errand.time / 0.55f)) : 1.0f;
                s_arm.reach(errand.at + (home - Vec3{ 0, 0.35f, 0 } - errand.at) * share + Vec3{ 0, 0.5f * share * (1 - share), 0 }, wide * (1 - 0.4f * share), true);
                s_lifted.size = 1 - 0.5f * share;
                s_lifted.turn += dt * 5 * share;
                s_lifted.to = s_arm.tip() - offset * s_lifted.size;
                if (errand.phase == Phase::Lift) {
                    if (errand.time > 0.6f) give();
                } else if (!isListed(errand.actor) || cemu::memoryBase[errand.actor + kActorState] > 2) {
                    s_lifted = {};
                    endErrand(nullptr);
                } else if (errand.time > 1) {
                    sounds().play(Cue::BombRefused); // no room for it
                    errand.go(Phase::Back);
                }
                break;
            }
            case Phase::Back:
                s_arm.reach(errand.at, wide, true);
                s_lifted.size += (1 - s_lifted.size) * std::min(1.0f, dt * 8);
                s_lifted.turn *= 1 - std::min(1.0f, dt * 8);
                s_lifted.to = s_arm.tip() - offset * s_lifted.size;
                if (s_arm.there() || errand.time > 0.8f) endErrand("Link can't take it");
                break;
        }
    } else if (errand.kind == Kind::Use && errand.cooks) {
        s_arm.reach(overPot(errand.actor), 0.34f, true);
        if (errand.phase == Phase::Reach && (s_arm.there() || errand.time > 0.8f)) give();
        else if (errand.phase == Phase::Give && errand.time > 1.5f) endErrand("nothing is cooked");
    } else if (errand.kind == Kind::Use) {
        const Gesture::Kind gesture = errand.gesture;
        const bool beam = Gesture::usesBeam(gesture);
        if (beam) beamOfUse(errand, home, errand.phase == Phase::Give ? errand.time + 0.5f : errand.time);
        if (errand.phase == Phase::Reach) {
            if (errand.held > 0) errand.held += dt;
            else if (gesture == Gesture::Kind::Hold && (s_arm.there() || errand.time > 0.6f)) {
                errand.held = 0.001f;
                sounds().play(Cue::MagnetCatch);
            }
            if (!beam ? errand.time > Gesture::kBefore : gesture == Gesture::Kind::Scan ? errand.time > 0.5f : gesture == Gesture::Kind::Show ? s_arm.there() || errand.time > 0.6f : errand.held > (errand.door ? 0.05f : 0.35f)) give();
            if (errand.phase == Phase::Give && gesture == Gesture::Kind::Show) s_lifted.take(errand.actor);
            if (errand.phase == Phase::Give && gesture == Gesture::Kind::Show) sounds().play(Cue::MagnetCatch);
        } else {
            if (errand.door && isListed(errand.actor)) {
                const Vec3 leaf = turnedBy(errand.bone, { 1, 0, 0 }, false);
                if (errand.turned == 0 && errand.still == 0) errand.leaf = leaf;
                const float step = length(leaf - errand.leaf);
                errand.turned += step;
                errand.still = step > 0.001f ? 0.001f : errand.still + dt;
                errand.leaf = leaf;
            }
            const bool opens = pushes() || errand.door && (errand.turned < 0.3f ? errand.time < 2.5f : errand.still < 0.2f && errand.time < 5);
            if (!opens && errand.time > (errand.door ? 0.3f : gesture == Gesture::Kind::Hold ? 1.3f : 1.0f)) endErrand(nullptr);
        }
    } else if (busy()) {
        s_arm.reach(errand.at, errand.kind == Kind::Slate ? 0.3f : 0.45f, false); // the slate comes out in the scene
        if (errand.phase == Phase::Reach && (s_arm.there() || errand.time > 0.7f) && (s_gift != 0 || s_toMake.empty() || errand.time > 0.9f)) give();
        else if (errand.phase == Phase::Give && errand.time > 1.6f) endErrand("nothing happened");
    } else if (holdsFood()) {
        s_arm.reach(home - Vec3{ 0, 0.4f, 0 }, 0.34f, true);
    } else {
        s_arm.release();
    }
    if (errand.kind != Kind::Use && !s_arm.out()) s_arm.straight = false, s_arm.tint = BeamView{}.tint;
    s_gesture.update(dt);
    s_arm.update(home, dt);
    if (s_lifted.actor != 0 && isListed(s_lifted.actor)) s_lifted.show(); // what sleeps isn't animated any more
    placeFood(s_arm.tip(), dt);
}

bool ownsBody(uint32_t actor, uint32_t wanted) {
    return wanted != 0 && bodyInWorld(actor, [&](const char*, const char*, uint32_t body) { return body == wanted; }) != 0;
}
// The wind each thing of the game feels: it stays as it is until the game writes another one. 0 = it feels none
uint32_t windOn(uint32_t actor) {
    constexpr uint32_t kChemical = 0x448, kParts = 0x48, kFirstPart = 0x4C, kPartFlags = 0x30, kPartWind = 0xE0, kNoWind = 0x01000000;
    const uint32_t chemical = cemu::readU32(actor + kChemical);
    if (!cemu::isHeapPointer(chemical) || static_cast<int32_t>(cemu::readU32(chemical + kParts)) <= 0) return 0;
    const uint32_t part = cemu::readU32(chemical + kFirstPart);
    return cemu::isHeapPointer(part) && (cemu::readU32(part + kPartFlags) & kNoWind) == 0 ? part + kPartWind : 0;
}
// The propellers blow on the pinwheels and on the sails close to them.
void updateWash() {
    TIMED("  updateWash");
    struct Blown { uint32_t actor; Vec3 before, now; };
    static std::vector<Blown> blown;
    const Vec3 drone = s_drone.pose().pos;
    const auto near_ = [&](uint32_t actor) {
        const Vec3 gap = middleOf(actor) - drone;
        return length(gap) < 2.2f + acrossOf(actor) * 0.5f && gap.y < 1.5f; // they blow down
    };
    std::erase_if(blown, [&](Blown& one) {
        if (!isListed(one.actor)) return true;
        const uint32_t wind = windOn(one.actor);
        if (wind == 0) return true;
        const Vec3 feels = cemu::readVec3(wind);
        const bool ours = length(feels - one.now) < 0.01f;
        if (inFlight() && near_(one.actor)) {
            if (!ours) one.before = feels; // the game writes its own again, for some
            cemu::writeVec3(wind, one.now);
            return false;
        }
        if (ours) cemu::writeVec3(wind, one.before);
        return true;
    });
    static Clock::time_point looked;
    if (Clock::now() - looked < std::chrono::milliseconds(60)) return;
    looked = Clock::now();
    if (!inFlight() || !s_settings.interactions) return;
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strncmp(name, "SwitchWind", 10) != 0 && std::strstr(name, "Raft") == nullptr && std::strstr(name, "_Sail") == nullptr) return;
        if (!(length(positionOf(actor) - drone) < 9) || !near_(actor) || std::any_of(blown.begin(), blown.end(), [&](const Blown& one) { return one.actor == actor; })) return;
        const uint32_t wind = windOn(actor);
        if (wind == 0 || length(cemu::readVec3(wind)) > 6) return; // there is a better one
        const Vec3 way = middleOf(actor) - drone, ahead{ s_drone.pose().fwd.x, 0, s_drone.pose().fwd.z };
        const Blown one{ actor, cemu::readVec3(wind), normalize(Vec3{ way.x, 0, way.z } + normalize(ahead) * 0.5f) * 14.0f };
        cemu::writeVec3(wind, one.now);
        blown.push_back(one);
        logLine("The propellers blow on %.40s", name);
    });
}
// What the drone just ran into, if it is something that moves: see push.h
struct Shove { uint32_t body = 0; Vec3 at, speed; } s_shove;
// The actor of a body, if the drone may push it: not the living, they are rammed.
uint32_t pushedActor(uint32_t body) {
    static std::unordered_map<uint32_t, std::pair<uint32_t, Clock::time_point>> known; // looking for it takes time
    const auto now = Clock::now();
    if (const auto found = known.find(body); found != known.end() && now - found->second.second < std::chrono::seconds(2)
        && (found->second.first == 0 || (isListed(found->second.first) && ownsBody(found->second.first, body)))) return found->second.first;
    if (known.size() > 64) known.clear();
    uint32_t owner = 0;
    forEachActor([&](uint32_t actor, const char* name) {
        if (owner != 0 || !(length(positionOf(actor) - s_drone.pose().pos) < 40) || !ownsBody(actor, body)) return;
        const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
        if (!isFoe(name) && !is("Enemy_") && !is("GameR") && !is("Npc_") && !is("NPC_") && !is("Animal_") && !belongsToLink(actor)) owner = actor;
    });
    known[body] = { owner, now };
    return owner;
}
// false = nothing moves it
bool readSolid(uint32_t body, Solid& solid) {
    constexpr uint32_t kMotionType = 0xE8, kTurned = 0xF0, kCenter = 0x130, kInertia = 0x1A0, kSpeed = 0x1B0, kSpin = 0x1C0; // of Havok's body
    const uint32_t havok = cemu::readU32(body + kBodyHavok);
    if (!cemu::isHeapPointer(havok) || !(cemu::readU32(body + kBodyFlags) & kBodyInWorld)) return false;
    if (const uint32_t type = cemu::readU32(havok + kMotionType) >> 24; type == 0 || type > 3) return false; // it doesn't move by itself
    solid = { cemu::readVec3(havok + kCenter), {}, cemu::readVec3(havok + kInertia), cemu::readFloat(havok + kInertia + 12), cemu::readVec3(havok + kSpeed), cemu::readVec3(havok + kSpin) };
    for (uint32_t i = 0; i < 3; ++i) solid.axes[i] = cemu::readVec3(havok + kTurned + i * 16);
    return true;
}
void pushBody(PPCInterpreter* cpu, uint32_t block, uint32_t body, Vec3 at, Vec3 blow) {
    cemu::writeU32(block + kBombBody, body);
    cemu::writeVec3(block + kBombSpeed, blow);
    cemu::writeVec3(block + kBombMatrix, at);
    cpu->gpr[3] = kBombPush;
}
// The blow for it, 0 = none
Vec3 shoveNow(const Shove& shove) {
    Solid solid;
    if (!cemu::isHeapPointer(shove.body) || length(shove.speed) < 0.25f || pushedActor(shove.body) == 0 || !readSolid(shove.body, solid)) return {};
    const Vec3 blow = pushImpulse(solid, shove.at, normalize(shove.speed), pushSpeed(length(shove.speed)));
    if (!isFinite(blow)) return {};
    static Clock::time_point said;
    if (const auto now = Clock::now(); length(blow) > 0 && now - std::exchange(said, now) > std::chrono::seconds(1))
        logLine("The drone pushes %.40s, %.0f kg", gameString(cemu::readU32(pushedActor(shove.body) + kActorName)), 1 / solid.inverseMass);
    return blow;
}

// What the rune would work on, 0 = nothing
uint32_t runeTarget(Rune rune) {
    const RuneInfo& info = runeInfo(rune);
    const DronePose eye = eyePose();
    uint32_t found = 0;
    float best = 1e9f;
    if (rune == Rune::Magnesis || rune == Rune::Stasis) forEachActor([&](uint32_t actor, const char* name) {
        if (!(length(positionOf(actor) - eye.pos) < info.reach + 20)) return;
        const auto is = [&](const char* start) { return std::strncmp(name, start, std::strlen(start)) == 0; };
        const bool enemy = isFoe(name), metal = isMetal(name);
        if (stillBuried(actor, name)) return;
        if (rune == Rune::Magnesis ? !metal || enemy || !movable(actor) : !stoppable(actor) || (enemy && lifeOf(actor) <= 0)) return;
        const Vec3 at = middleOf(actor);
        const float size = acrossOf(actor), rank = aimRank(eye.pos, eye.fwd, at, size, info.reach);
        if (rank < 0 || rank >= best) return;
        if (!ownsBody(actor, s_laser.distance > 0 ? s_laser.body : 0) && !s_sight.sees(actor, seconds())) return; // behind a wall
        best = rank;
        found = actor;
    });
    return found;
}

// A rune starts, or stops: its button was pressed.
void useRune() {
    constexpr uint32_t kStopTime = 0x03000003, kMoveAgain = 0x03000004;
    Runes& runes = s_runes;
    const Rune rune = s_rune.rune;
    const RuneInfo& info = runeInfo(rune);
    const DronePose eye = eyePose();
    const auto refuse = [] { sounds().play(Cue::BombRefused); };
    const auto flash = [&](Vec3 at) {
        runes.flash = 0.45f;
        runes.flashAt = at;
        sounds().play(Cue::MagnetOn);
    };
    if (rune == Rune::Magnesis) {
        if (runes.held != 0) {
            runes.held = 0;
            sounds().play(Cue::MagnetOff);
            return;
        }
        runes.held = runeTarget(rune);
        if (runes.held == 0) return refuse();
        runes.time = runes.stuck = 0;
        runes.away = std::clamp(length(middleOf(runes.held) - eye.pos), acrossOf(runes.held) * 0.5f + 2.0f, info.reach);
        sounds().play(Cue::MagnetCatch);
        logLine("Magnesis pulls %.40s, %.1f m away", gameString(cemu::readU32(runes.held + kActorName)), runes.away);
    } else if (rune == Rune::Stasis) {
        if (runes.stopped != 0) { // it moves again, with all the blows it was given
            runes.order = kMoveAgain;
            sounds().play(Cue::MagnetOff);
            return;
        }
        if (runes.cooling > 0) return refuse();
        runes.stopped = runeTarget(rune);
        if (runes.stopped == 0) return refuse();
        runes.order = kStopTime;
        runes.stoppedAt = Clock::now();
        flash(middleOf(runes.stopped));
        logLine("Stasis on %.40s", gameString(cemu::readU32(runes.stopped + kActorName)));
    } else if (rune == Rune::Cryonis) {
        std::erase_if(runes.ice, [](uint32_t block) { return !isListed(block); });
        for (const uint32_t block : runes.ice) {
            if (s_laser.distance > 0 && s_laser.body != 0 && bodyInWorld(block, [](const char*, const char*, uint32_t body) { return body == s_laser.body; }) != 0) { // breaks it
                flash(s_laser.at);
                removeLater(block);
                return;
            }
        }
        if (!runes.wet || length(runes.water - eye.pos) > info.reach) {
            logLine("No ice there: %.1f m away, layer %u", s_laser.distance, s_laser.layer);
            return refuse();
        }
        while (runes.ice.size() >= 3) {
            removeLater(runes.ice.front());
            runes.ice.pop_front();
        }
        flash(runes.water);
        s_toMake.push_back({ "Obj_IceMakerBlock", uprightAt(iceUnder(runes.water), eye.fwd), [](uint32_t made) { if (made != 0) s_runes.ice.push_back(made); } });
    }
}

// The runes in flight, before the drone's step. The game is given their orders in hook_FpvBombs.
void updateRunes(float dt) {
    TIMED("  updateRunes");
    Runes& runes = s_runes;
    const DronePose eye = eyePose();
    runes.cooling = std::max(0.0f, runes.cooling - dt / 3);
    if (runes.held != 0) {
        const bool there = isListed(runes.held) && s_rune.rune == Rune::Magnesis;
        runes.time += dt;
        if (there && s_locked.actor != 0 && s_locked.actor == s_locked.asked && s_locked.hidden < 0.4f) { // the lock sends it to the enemy
            const float to = std::clamp(length(s_locked.to - eye.pos), acrossOf(runes.held) * 0.5f + 2.0f, runeInfo(Rune::Magnesis).reach);
            runes.away += std::clamp(to - runes.away, -dt * 15, dt * 15);
        }
        runes.goal = eye.pos + eye.fwd * runes.away;
        const float left = there ? length(runes.goal - middleOf(runes.held)) : 0;
        runes.stuck = left > 4 ? runes.stuck + dt : 0;
        if (!there || left > 25 || runes.stuck > 2) {
            logLine("Magnesis lets go: %s", there ? "it doesn't follow" : "it is gone, or another rune was chosen");
            sounds().play(Cue::MagnetOff);
            runes.held = 0;
        } else {
            runes.speed = magnesisPush(middleOf(runes.held), runes.goal, s_drone.velocity(), runes.time);
        }
    }
    if (runes.stopped != 0 && Clock::now() - runes.stoppedAt > std::chrono::milliseconds(400)
        && (!isListed(runes.stopped) || (cemu::readU32(runes.stopped + kActorFlags) & kActorTimeStopped) == 0)) {
        if (Clock::now() - runes.stoppedAt < std::chrono::milliseconds(600)) sounds().play(Cue::BombRefused);
        runes.stopped = 0;
        runes.cooling = 1;
    }
    if (static Clock::time_point looked; Clock::now() - looked > std::chrono::milliseconds(80)) {
        looked = Clock::now();
        runes.aimed = runes.held != 0 || runes.stopped != 0 || runes.cooling > 0 ? 0 : runeTarget(s_rune.rune);
    }
    runes.seen = runes.aimed != 0 ? std::min(1.0f, runes.seen + dt * 6) : 0;
    runes.flash = std::max(0.0f, runes.flash - dt);
    const RuneInfo& info = runeInfo(s_rune.rune);
    s_runeArm.straight = true;
    s_runeArm.strength = runes.held != 0 ? 0.5f : 1.0f; // it covers a good part of the picture
    if (runes.held != 0) s_runeArm.reach(middleOf(runes.held), std::clamp(acrossOf(runes.held) * 0.75f, 0.4f, 4.0f), true, true);
    else if (runes.flash > 0) s_runeArm.reach(runes.flashAt, 0.9f, false, true);
    else s_runeArm.release();
    if (s_runeArm.on()) {
        s_runeArm.tint = info.tint;
        s_runeArm.held = info.held;
    }
    s_runeArm.update(belly(s_drone.pose()), dt);
}

// What Link has in his hands: the beams hold it for him.
struct Held { Vec3 at; float size; bool quick; };
uint32_t s_overHead = 0; // a rock, a pot... that he carries
void findHeld(std::vector<Held>& held, Vec3 head, Vec3 left, Vec3 right) {
    forLinkAndHis([&](uint32_t actor) {
        const bool weapon = actor != s_player && std::strncmp(gameString(cemu::readU32(actor + kActorName)), "Weapon_", 7) == 0;
        const Bones bones = weapon ? bonesOf(unitOf(actor)) : Bones{};
        const Vec3 at = bones.matrices != 0 ? bonePlace(bones.matrices) : Vec3{};
        const bool inHand = bones.matrices != 0 && std::min(length(at - left), length(at - right)) < 0.12f;
        if (inHand) held.push_back({ at, 0.16f, true });
        inHand ? showAgain(actor) : showModel(actor, false);
    });
    static Clock::time_point looked;
    uint32_t& carried = s_overHead;
    const Vec3 above = head + Vec3{ 0, 0.45f, 0 };
    if (Clock::now() - looked > std::chrono::milliseconds(50)) {
        looked = Clock::now();
        carried = 0;
        float best = 0.9f;
        forEachActor([&](uint32_t actor, const char* name) {
            if (!(length(positionOf(actor) - above) < 3) || !liftable(actor, name)) return;
            const Vec3 at = middleOf(actor);
            const bool lifts = std::max(length(at - left), length(at - right)) < acrossOf(actor) * 0.5f + 0.12f; // both his hands are on it
            if (const float away = lifts ? 0.0f : length(at - above); away < best) best = away, carried = actor;
        });
    }
    if (carried != 0 && !isListed(carried)) carried = 0;
    if (carried != 0) held.insert(held.begin(), { middleOf(carried), std::clamp(acrossOf(carried) * 0.7f, 0.3f, 1.6f), true });
}

// The game opens a chest by itself, Link was in front of it
void adoptScene(const char* event) {
    if (std::strncmp(event, "Demo001_", 8) == 0 && !s_food.empty()) { // he cooks
        s_errand = {};
        forEachActor([&](uint32_t actor, const char* name) {
            if (std::strstr(name, "Cook") != nullptr && length(positionOf(actor) - linkPosition()) < 3 && offers(actor, { "Cook" })) s_errand.actor = actor;
        });
        if (s_errand.actor == 0) return;
        s_errand.kind = Errand::Kind::Use;
        s_errand.gesture = Gesture::Kind::Hold;
        beginCooking();
        return;
    }
    if (std::strcmp(event, "Demo000_0") != 0) return;
    float best = 2.5f;
    uint32_t chest = 0;
    forEachActor([&](uint32_t actor, const char* name) {
        if (std::strncmp(name, "TBox_", 5) != 0) return;
        if (const float away = length(positionOf(actor) - linkPosition()); away < best) best = away, chest = actor;
    });
    if (chest == 0) return;
    s_errand = {};
    s_errand.kind = Errand::Kind::Open;
    s_errand.phase = Errand::Phase::Give;
    s_errand.actor = chest;
    s_errand.at = handleOf(chest, s_errand.kind);
    prepareGift(contentOf(chest), chest);
}

// Link leaves in threads of blue light, or comes out of them: with the map, or out of a shrine.
bool isWarp(const char* event) {
    if (event == nullptr) return false;
    for (const char* start : { "Demo005_", "Demo202_", "Demo204_", "Demo206_" }) if (std::strncmp(event, start, std::strlen(start)) == 0) return true;
    return false;
}

// The drone when it travels with the map: the light takes it away little by little, and makes it again over there.
float s_warpSize = 1;
float warpSize(const char* event, float time) {
    if (event == nullptr) return 1;
    const auto from = [&](float begins, float lasts) { return smooth(std::clamp((time - begins) / lasts, 0.0f, 1.0f)); };
    if (std::strncmp(event, "Demo005_0", 9) == 0) return 1 - from(3.5f, 1.0f);
    if (std::strncmp(event, "Demo005_1", 9) == 0) return from(2.9f, 0.8f);
    return 1;
}

// The game makes these threads from his bones: gathered on the drone, it is the one that leaves.
void gatherOn(const DronePose& drone, const Bones& link, Vec3 head) {
    constexpr float kShare = 0.3f, kMiddle = 0.75f; // of his size, and how far his middle is below his head
    const Vec3 middle = head - Vec3{ 0, kMiddle, 0 };
    const uint32_t count = std::min<uint32_t>(cemu::readU32(link.resource + 8) >> 16, 512);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t bone = link.matrices + i * 48;
        const Vec3 at = drone.pos + (bonePlace(bone) - middle) * kShare;
        if (!isFinite(at)) continue;
        for (uint32_t k = 0; k < 3; ++k) cemu::writeFloat(bone + 12 + k * 16, (&at.x)[k]);
    }
}

// A picture where the drone stands for Link, once the game has animated him: in the scenes, and between two flights. The drone is where his head is, the beam does what his hands do.
void playScene(const Bones& link, float dt) {
    if (s_linkBones.head < 0) return;
    const auto place = [&](int bone) { return bone < 0 ? Vec3{} : bonePlace(link.matrices + bone * 48); };
    const Vec3 head = place(s_linkBones.head), left = place(s_linkBones.handL), right = place(s_linkBones.handR), waist = place(s_linkBones.waist);
    if (!isFinite(head)) return;
    const auto now = Clock::now();
    const char* const event = activeEvent();
    static bool wasPlaying = false;
    if (standsIn()) {
        if (event && !wasPlaying) adoptScene(event);
        if (!event && busy()) endErrand(nullptr);
    }
    wasPlaying = event != nullptr;
    if (now - s_scenePlayed > std::chrono::milliseconds(400)) {
        s_sceneDrone.begin(s_body);
        s_arm.reset();
        s_errand.sceneTime = 0;
        s_present = 0;
        s_sceneCamera = {}; // the one of another scene
        s_sceneBegan = now;
    }
    s_scenePlayed = now;
    Errand& errand = s_errand;
    errand.sceneTime += dt;
    const bool filmed = length(s_sceneCamera.pos) > 0.01f;
    // It shows what it found next to the game's panel.
    const bool cooks = event && errand.kind == Errand::Kind::Use && errand.cooks && isListed(errand.actor);
    if (!cooks && event) leaveFood();
    else if (!event) readFood();
    const bool presents = filmed && ((cooks && errand.openTime > 0.9f) || (errand.kind == Errand::Kind::Open && errand.openTime > 0.85f) || (errand.kind == Errand::Kind::Take && s_lifted.actor != 0));
    s_present = std::clamp(s_present + (presents ? dt / 1.1f : -dt / 0.6f), 0.0f, 1.0f);
    const float side = smooth(s_present);
    std::vector<Held> hands;
    findHeld(hands, head, left, right);
    uint32_t vessel = 0; // the heart or the stamina that a statue gives
    Vec3 place_ = SceneDrone::over(head);
    if (s_overHead != 0) { // it hangs under the drone, like everything the beam lifts
        const Box box = boxOf(s_overHead);
        const float half = (box.max.y - box.min.y) * 0.5f;
        place_ = middleOf(s_overHead) + Vec3{ 0, half + 0.55f, 0 };
        const float below = std::clamp((place_.y - 0.15f - s_sceneDrone.pose().pos.y) / 0.5f, 0.0f, 1.0f); // it goes around it
        place_ = place_ - placementOf(s_player).axes[2] * ((acrossOf(s_overHead) * 0.5f + 0.35f) * below);
    }
    const Vec3 beside = SceneDrone::beside(s_sceneCamera, s_fieldOfView);
    // Where it talks, reads or bows, it stays at the side of the picture, and never hides who it talks to.
    Vec3 looks = placementOf(s_player).axes[2];
    if (cooks) { // close to the pot, it dances over it while it stirs
        const Vec3 pot = positionOf(errand.actor);
        const float beat = errand.openTime > 0 || errand.sceneTime < 1.4f ? 0.0f : std::sin(errand.sceneTime * 11.5f);
        place_ = pot + normalize(Vec3{ head.x - pot.x, 0, head.z - pot.z }, { 0, 0, 1 }) * 0.42f + Vec3{ 0, kPotMouth + (errand.flung ? 1.75f : 1.2f) + 0.05f * beat, 0 };
        looks = pot - place_;
    } else if (event && filmed && errand.kind == Errand::Kind::Use && errand.gesture != Gesture::Kind::Settle && isListed(errand.actor)) {
        if (errand.gesture == Gesture::Kind::Bow) { // the goddess gives it over his head
            forEachActor([&](uint32_t actor, const char* name) {
                if (std::strstr(name, "Utuwa") != nullptr && length(positionOf(actor) - head) < 4 && cemu::readFloat(actor + kActorOpacity) > 0.02f) vessel = actor;
            });
        }
        const DronePose camera = s_sceneCamera;
        const Vec3 person = cemu::readVec3(errand.actor + kActorAttention), gap = person - camera.pos;
        const float depth = dot(gap, camera.fwd);
        if (isFinite(person) && depth > 0.8f && depth < 7) {
            const bool prays = errand.gesture == Gesture::Kind::Bow;
            const float ahead = prays ? std::clamp(depth * 0.55f, 0.75f, 3.2f) : std::clamp(depth * 0.72f, 0.75f, 2.6f), half = std::tan(s_fieldOfView / 2) * ahead;
            const float middle = std::clamp(dot(gap, camera.right()) / depth * ahead, -half * 0.5f, half * 0.5f);
            static float aside = -0.95f; // where there is room for all of it, and it doesn't change its mind for nothing
            if (prays) aside = middle > half * 0.3f ? -0.95f : 0.95f;
            else if (middle < half * -0.25f) aside = 0.95f;
            else if (middle > half * -0.15f || errand.sceneTime < 0.3f) aside = -0.95f;
            place_ = camera.pos + camera.fwd * ahead + camera.right() * (middle + half * aside) + camera.up * (half * (prays ? 0.05f : 0.12f));
            looks = person - place_;
            if (vessel != 0) place_ = middleOf(vessel) + Vec3{ 0, 0.6f, 0 };
            static DronePose before; // the game cuts to another side
            if (errand.sceneTime > 0.5f && (length(before.pos - camera.pos) > 1 || dot(before.fwd, camera.fwd) < 0.8f)) s_sceneDrone.jump(place_);
            before = camera;
        } else if (vessel != 0) {
            place_ = middleOf(vessel) + Vec3{ 0, 0.6f, 0 };
        }
        if (errand.gesture == Gesture::Kind::Greet && s_gesture.kind() == Gesture::Kind::None && std::fmod(errand.sceneTime, 6.5f) > 5.7f) s_gesture.begin(Gesture::Kind::Greet); // it listens
    }
    s_sceneDrone.update(place_ + (beside - place_) * side, normalize(looks) * (1 - side) + (s_sceneCamera.pos - beside) * side, dt);
    s_gesture.update(dt);
    const DronePose drone = s_gesture.apply(s_sceneDrone.pose());
    const Vec3 home = belly(drone);
    const Vec3 shown = drone.pos - Vec3{ 0, 0.36f, 0 }; // what was found, hanging under it

    if (s_slate.actor != 0 && !isListed(s_slate.actor)) s_slate = {};
    if (s_slate.actor == 0) {
        if (const uint32_t slate = slateOf()) s_slate.take(slate);
    }
    // Some scenes put his slate aside, and give him another one.
    if (s_slate.actor != 0 && length(positionOf(s_slate.actor) - waist) > 1.5f) {
        uint32_t other = 0;
        forEachActor([&](uint32_t actor, const char* name) {
            if (actor == s_slate.actor || std::strstr(name, "Item_Conductor") == nullptr) return; // Dm_Item_Conductor
            const Vec3 at = positionOf(actor);
            if (std::min({ length(at - left), length(at - right), length(at - waist) }) < 0.45f) other = actor;
        });
        if (other != 0) {
            logLine("The scene gives Link another slate, %08X instead of %08X", other, s_slate.actor);
            s_slate.giveBack();
            s_slate.take(other);
            s_slateWatch = {};
        }
    }
    const bool warps = isWarp(event); // the slate goes with his bones
    const Vec3 slate = s_slate.origin;
    if (s_slate.actor != 0) s_slateWatch.update(slate, left, right, waist);
    const bool other = cooks || s_lifted.actor != 0; // his hands go up to show what he got
    const bool held = !warps && !other && s_slate.actor != 0 && s_slateWatch.held(), laid = !warps && !other && s_slate.actor != 0 && s_slateWatch.laid();
    if (held) hands.insert(hands.begin(), { slate, 0.26f, false });
    size_t next = 0; // of what is in his hands
    const HandOut::Hand out = s_handOut.update(left, right, waist, placementOf(s_player).axes[2]);
    const Vec3* const touches = out == HandOut::Left ? &left : out == HandOut::Right ? &right : nullptr;
    const bool atShield = event && errand.kind == Errand::Kind::Slate && errand.shield;
    if (cooks) {
        const Vec3 mouth = positionOf(errand.actor) + Vec3{ 0, kPotMouth, 0 };
        const float t = errand.sceneTime;
        for (size_t i = 0; i < s_food.size(); ++i) { // one after the other
            Food& food = s_food[i];
            if (!food.sunk && t > 0.3f + 0.2f * static_cast<float>(i)) food.sunk = true;
            if (t > 2 && food.model.origin.y > mouth.y + 0.4f) errand.flung = true;
        }
        if (!errand.dished) { // made at once, the game stops everything when it shows it
            std::string dish;
            mealsOf(&dish, &errand.meals);
            if (std::strncmp(dish.c_str(), "Item_", 5) == 0) {
                logLine("A dish after %.1f s: %s", t, dish.c_str());
                errand.dished = true;
                makeDish();
            }
        }
        if (errand.openTime > 0 || (t > 1.2f && s_food.empty())) { // it is ready
            errand.openTime += dt;
            if (errand.openTime == dt) sounds().play(Cue::MagnetCatch);
            const float share = smooth(std::clamp((errand.openTime - 0.5f) / 1.0f, 0.0f, 1.0f));
            s_arm.reach(mouth + (shown - mouth) * share + Vec3{ 0, 0.6f * share * (1 - share), 0 }, 0.4f - 0.14f * share, true);
        } else if (errand.flung) {
            s_arm.reach(mouth + Vec3{ 0, 0.75f, 0 }, 0.42f, true);
        } else if (t < 1.4f) {
            s_arm.reach(overPot(errand.actor), 0.34f, true);
        } else { // it stirs
            s_arm.reach(mouth + Vec3{ std::cos(t * 5.75f) * 0.17f, -0.1f, std::sin(t * 5.75f) * 0.17f }, 0.15f, false, true);
        }
    } else if (!event && holdsFood()) {
        s_arm.reach(home - Vec3{ 0, 0.5f, 0 }, 0.34f, true);
    } else if (errand.kind == Errand::Kind::Open) {
        const uint32_t lid = isListed(errand.actor) ? boneNamed(bonesOf(unitOf(errand.actor)), "Cover") : 0;
        Vec3 handle = errand.at;
        if (lid != 0) { // the beam holds its edge
            if (errand.sceneTime <= dt * 1.5f || length(errand.lid) == 0) errand.lid = turnedBy(lid, errand.at - bonePlace(lid), true);
            handle = bonePlace(lid) + turnedBy(lid, errand.lid, false);
            if (length(handle - errand.at) > 0.12f) errand.opened = true;
        }
        if (errand.sceneTime > 2.4f) errand.opened = true;
        if (!errand.opened) {
            s_arm.reach(handle, 0.45f, errand.sceneTime > 0.3f);
        } else {
            errand.openTime += dt;
            const float t = errand.openTime;
            const Vec3 inside = positionOf(errand.actor) + Vec3{ 0, 0.4f, 0 };
            if (t < 0.45f) {
                s_arm.reach(handle, 0.45f, true);
            } else if (t < 0.85f) {
                s_arm.reach(inside, 0.4f, false);
            } else {
                if (s_gift != 0 && s_lifted.actor == 0 && isListed(s_gift)) {
                    s_lifted.take(s_gift);
                    s_lifted.size = 0.05f;
                    sounds().play(Cue::MagnetCatch);
                }
                const float share = smooth(std::clamp((t - 0.85f) / 0.9f, 0.0f, 1.0f));
                s_arm.reach(inside + (shown - inside) * share + Vec3{ 0, 0.8f * share * (1 - share), 0 }, 0.45f - 0.19f * share, true);
            }
        }
    } else if (errand.kind == Errand::Kind::Take && s_lifted.actor != 0) {
        if (s_gift != 0 && s_lifted.actor != s_gift && isListed(s_gift)) {
            const Elsewhere before = s_lifted;
            s_lifted.take(s_gift);
            s_lifted.size = before.size;
            s_lifted.turn = before.turn;
        }
        s_arm.reach(shown, 0.26f, true);
    } else if (event && errand.kind == Errand::Kind::Use && Gesture::usesBeam(errand.gesture) && isListed(errand.actor) && hands.empty()
        && (errand.lasts || s_lifted.actor != 0 || errand.sceneTime < (errand.gesture == Gesture::Kind::Scan ? 2.4f : 1.0f))) {
        beamOfUse(errand, home, errand.sceneTime + 1);
    } else if (vessel != 0) {
        s_arm.reach(middleOf(vessel), 0.36f, true);
    } else if (next < hands.size()) {
        s_arm.reach(hands[next].at, hands[next].size, true, hands[next].quick);
        ++next;
    } else if (atShield && errand.sceneTime < 10 && isListed(errand.actor)) {
        // It touches the monk's shield until the eye on it lights up.
        if (errand.sceneTime > 4 && errand.sceneTime < 7.8f) s_arm.reach(shieldFace(errand.actor, head) + placementOf(s_player).axes[2] * 0.05f, 0.34f, errand.sceneTime > 5);
        else s_arm.release();
    } else if (event && touches && !laid && errand.gesture != Gesture::Kind::Bow) { // it touches what he would touch
        s_arm.reach(*touches + placementOf(s_player).axes[2] * 0.1f, 0.24f, atShield); // then the monk gives it his Spirit Orb
    } else {
        s_arm.release();
    }
    s_arm.update(home, dt);
    placeFood(s_arm.tip(), dt);
    if (cooks && errand.openTime > 0) placeDish(s_arm.tip(), smooth(std::min(1.0f, errand.openTime / 0.9f)), errand.sceneTime);
    if (next < hands.size()) s_otherArm.reach(hands[next].at, hands[next].size, true, hands[next].quick);
    else s_otherArm.release();
    s_otherArm.update(home, dt);
    if (s_lifted.actor != 0 && isListed(s_lifted.actor)) {
        const Box box = boxOf(s_lifted.actor);
        const float full = std::min(1.0f, 0.44f / std::max(0.1f, length(box.max - box.min))); // the big ones would hide everything
        s_lifted.size += (full - s_lifted.size) * std::min(1.0f, dt * 7);
        s_lifted.turn += dt * 1.8f;
        const bool weapon = std::strncmp(gameString(cemu::readU32(s_lifted.actor + kActorName)), "Weapon_", 7) == 0; // they lie flat
        s_lifted.tilt += ((weapon ? 1.25f : 0) - s_lifted.tilt) * std::min(1.0f, dt * 5);
        s_lifted.to = s_arm.tip() - rotate(rotate((box.min + box.max) * 0.5f, { 1, 0, 0 }, s_lifted.tilt), { 0, 1, 0 }, s_lifted.turn) * s_lifted.size;
        s_lifted.show();
    }
    s_slateShown = held || laid || (s_slateShown && !other && s_arm.out() && errand.kind != Errand::Kind::Open);
    s_slateWatch.move(s_arm.there(), dt);
    if (s_slate.actor != 0) s_slate.to = s_slateWatch.place(s_arm.tip());
    // The game doesn't always say again who is to be seen.
    s_linkSeen = cemu::readFloat(s_player + kActorOpacity) > 0.02f || (!event && s_protectLeft > 0);
    if (s_slate.actor != 0) {
        s_slateShown ? showAgain(s_slate.actor) : showModel(s_slate.actor, false);
    }
    if (warps && linkHidden()) gatherOn(drone, link, head);
    s_warpSize = warpSize(event, errand.sceneTime);
}

// The users of the game's effects that are weapons, by the hashes of their names
bool isWeaponEffects(uint32_t user) {
    static const std::unordered_set<uint32_t> all = [] {
        std::unordered_set<uint32_t> out;
        for (const char* name : { "WeaponSmallSword", "WeaponLsword", "WeaponSpear", "Weapon_Shield", "Weapon_Bow" }) out.insert(nameHash(name));
        for (const char* kind : { "Sword", "Lsword", "Spear", "Shield", "Bow" }) for (int i = 0; i < 1000; ++i) {
            char name[32];
            std::snprintf(name, sizeof(name), "Weapon_%s_%03d", kind, i);
            out.insert(nameHash(name));
        }
        return out;
    }();
    return all.contains(user);
}

// The effects hidden while they last, and what tells one from the next in the same place
struct HiddenEffect { uint32_t set, id; };
std::vector<HiddenEffect> s_hiddenEffects;
constexpr uint32_t kSetSeen = 0xFF, kSetId = 0x14; // the last byte of its first word

// An effect that began before Link was hidden goes on by itself, like the drops when he comes out of the water.
template <typename F> void hideEffects(F&& isHis) {
    constexpr uint32_t kActorEffects = 0x398, kEffectsUser = 0x40; // the user has a list of events, each with a list of effects
    constexpr uint32_t kNext = 0x04, kCount = 0x08, kEventCall = 0x14, kEventNode = 0x04, kEventEffects = 0x28, kEffectSet = 0x34, kEffectSetId = 0x38;
    forLinkAndHis([&](uint32_t actor) {
        const uint32_t link = cemu::readU32(actor + kActorEffects), user = cemu::isHeapPointer(link) ? cemu::readU32(link + kEffectsUser) : 0;
        if (!cemu::isHeapPointer(user) || cemu::readU32(user + kCount) > 200 || cemu::readU32(user + kCount + 4) != kEventNode) return;
        uint32_t node = cemu::readU32(user + kNext);
        for (int i = 0; i < 200 && node != user && cemu::isHeapPointer(node); ++i, node = cemu::readU32(node + kNext)) {
            const uint32_t event = node - kEventNode, effects = event + kEventEffects;
            if (!isHis(cemu::readU32(event + kEventCall))) continue;
            uint32_t effect = cemu::readU32(effects + kNext);
            for (int k = 0; k < 50 && effect != effects && cemu::isHeapPointer(effect); ++k, effect = cemu::readU32(effect + kNext)) {
                const uint32_t set = cemu::readU32(effect + kEffectSet), id = cemu::readU32(effect + kEffectSetId);
                if (!cemu::isHeapPointer(set) || cemu::readU32(set + kSetId) != id || (cemu::readU32(set) & kSetSeen) == 0) continue;
                cemu::writeU32(set, cemu::readU32(set) & ~kSetSeen);
                s_hiddenEffects.push_back({ set, id });
            }
        }
    });
}

void showEffects() {
    for (const HiddenEffect& hidden : s_hiddenEffects) if (cemu::readU32(hidden.set + kSetId) == hidden.id) cemu::writeU32(hidden.set, cemu::readU32(hidden.set) | 1);
    s_hiddenEffects.clear();
}

// What Link's body does would come out of the drone that takes his place: his breath in the cold, his sweat, the water
// that drips from him and from what he carries, the dust under his feet... The game finds these effects by their names
// in a file, always the same: while he is hidden, each of them is a list of nothing.
void quietBody(bool quiet) {
    constexpr uint32_t kEffects = 0x1047F01C, kEffectsFile = 0x90, kFileSize = 0x2C02D8;
    constexpr uint32_t kLinksCalls = 0x1B2144, kCallSize = 0x20, kCallKind = 0x04, kCallList = 0x18, kIsList = 0xFFFF0001;
    constexpr uint32_t kListFirst = 0x04, kListLast = 0x08;
    constexpr uint32_t kUserCount = 0x3C, kUsers = 0x48, kUserProperties = 0x04, kUserCalls = 0x08, kUserHeader = 0x30;
    constexpr struct { uint32_t number; const char* name; } kHis[] = { { 0, "Breath" }, { 17, "Chemical_Steam" }, { 26, "MaterialEnv" }, { 29, "ReactionWater_In" }, { 30, "ReactionWater_In_Slant" },
        { 36, "Demo029_0_Breath_Lv4" }, { 41, "Demo102_0_Drip" }, { 43, "Demo133_ShakeOffWater" }, { 79, "Demo_CheeksBlush" }, { 90, "Chemical_Wet" }, { 106, "Brake" }, { 107, "Climb" },
        { 110, "SwimAttack" }, { 111, "SwimDash" }, { 115, "Slip" }, { 124, "SideStep" }, { 125, "Jump" }, { 126, "Sweat_Dush" }, { 127, "Sweat_ClimbJump" }, { 128, "Sweat_Push" }, { 129, "Sweat_Climb" },
        { 130, "FallLandDamage" }, { 131, "FallLand" }, { 137, "InWater" }, { 138, "InWaterfall" } };
    struct Call { uint32_t at, kind, list; };
    static std::vector<Call> calls; // in the file
    static bool done = false;
    if (quiet == done) {
        if (quiet) hideEffects([](uint32_t call) { return std::ranges::any_of(calls, [&](const Call& own) { return own.at == call; }); });
        return;
    }
    if (!quiet) showEffects();
    const uint32_t effects = cemu::readU32(kEffects), file = cemu::isHeapPointer(effects) ? cemu::readU32(effects + kEffectsFile) : 0;
    if (!cemu::isHeapPointer(file) || cemu::readU32(file) != 0x584C4E4B || cemu::readU32(file + 4) != kFileSize) return;
    for (const auto& his : kHis) if (std::strcmp(gameString(cemu::readU32(file + kLinksCalls + his.number * kCallSize)), his.name) != 0) return;
    done = quiet;
    if (quiet) {
        calls.clear();
        const auto add = [&](uint32_t at) { calls.push_back({ at, cemu::readU32(at + kCallKind), cemu::readU32(at + kCallList) }); };
        for (const auto& his : kHis) add(file + kLinksCalls + his.number * kCallSize);
        const uint32_t users = std::min(cemu::readU32(file + kUserCount), 4096u);
        for (uint32_t i = 0; i < users; ++i) {
            if (!isWeaponEffects(cemu::readU32(file + kUsers + i * 4))) continue;
            const uint32_t user = cemu::readU32(file + kUsers + (users + i) * 4);
            if (user < file || user >= file + kFileSize) continue;
            const uint32_t count = std::min(cemu::readU32(user + kUserCalls), 1000u);
            const uint32_t first = user + kUserHeader + 4 * cemu::readU32(user + kUserProperties) + 4 + ((2 * count + 3) & ~3u);
            for (uint32_t k = 0; k < count && first + (k + 1) * kCallSize <= file + kFileSize; ++k) {
                if (std::strcmp(gameString(cemu::readU32(first + k * kCallSize)), "Chemical_Wet") == 0) add(first + k * kCallSize);
            }
        }
    }
    const uint32_t nothing = calls[0].list; // of his breath
    cemu::writeU32(nothing + kListLast, cemu::readU32(nothing + kListFirst) - (quiet ? 1 : 0)); // it has only one
    for (const Call& call : calls) {
        cemu::writeU32(call.at + kCallKind, quiet ? kIsList : call.kind);
        cemu::writeU32(call.at + kCallList, quiet ? nothing : call.list);
    }
    logLine("Link's own effects %s (%zu)", quiet ? "hidden" : "back", calls.size());
}

// Link is seen again: the option was turned off.
void showLink() {
    if (s_hiddenUnits.empty()) return;
    s_slate.giveBack();
    forLinkAndHis([](uint32_t actor) { showAgain(actor); });
    s_hiddenUnits.clear();
}

// Back to the flight
void endScene() {
    endErrand(nullptr);
    leaveFood();
    s_arm.reset();
    s_otherArm.reset();
    s_slate.giveBack();
    s_slateShown = false;
    s_slateWatch = {};
    s_handOut = {};
}

// Link opens a door: the game walks him through it, he must be left alone until he is done
bool pushes() {
    return s_errand.kind == Errand::Kind::Use && s_errand.gate && s_errand.phase == Errand::Phase::Give && s_errand.time < 7
        && (s_errand.time < 0.35f || (isListed(s_player) && cemu::readU32(s_player + kPlayerMoveBits) == 0));
}
uint32_t turnLink(uint32_t scratch) {
    static Clock::time_point last, offered;
    static int at = 0;
    const auto now = Clock::now();
    if (pushes()) return 0;
    if (!inFlight() || !s_settings.interactions || now < s_testUntil || now < s_interactUntil || now - last < std::chrono::milliseconds(170)) return 0;
    last = now;
    const uint32_t before = s_usefulActor;
    if (!busy() || (s_errand.kind == Errand::Kind::Use && s_errand.phase == Errand::Phase::Give)) lookAround(); // then Link may go on, to open a door
    if (!s_follower.away() && !s_isUseful) return 0; // he hasn't moved, and has no reason to
    if (!droneMode() && !s_follower.away()) return 0; // seen, at his place
    if (s_follower.hanging() && s_perch.onWall()) return 0; // he looks at the wall
    const bool fresh = s_usefulActor != before;
    const bool offers_ = prompted() && (!holdsFood() || s_offer == kOfferCook); // he may always drop his food
    if (fresh || offers_ || busy()) offered = now;
    if (s_inReach != 0 && now - offered > std::chrono::milliseconds(1500)) { // it was already used: something else, for a while
        s_useless[s_usefulActor] = now - std::chrono::seconds(12);
        s_inReach = 0;
        return 0;
    }
    // The game would rather have him talk to someone near the door
    const bool gate = s_isUseful && isListed(s_usefulActor) && isGate(gameString(cemu::readU32(s_usefulActor + kActorName))) && offers(s_usefulActor, { "Open" });
    if (offers_ && !(gate && s_offer == kOfferTalk)) { // is it for this one? He may still be beside another
        const Vec3 to = standingPlace() - linkPosition();
        if (!s_isUseful || gate || std::hypot(to.x, to.z) < 0.5f) return 0;
    }
    static Clock::time_point placed;
    if (gate && !fresh && now - placed < std::chrono::milliseconds(1000)) return 0; // the game takes its time before a door, and starts again when he moves
    placed = now;
    constexpr float kTurns[] = { 0, 0.9f, 0, -0.9f, 1.8f, 0, -1.8f, 3.14159f };
    at = fresh ? 0 : (at + 1) % static_cast<int>(std::size(kTurns));
    if (gate) at = 0; // straight at it, then from another place
    if (at == 0 && !fresh && s_isUseful && ++s_sides >= (gate ? 10 : 8)) s_useless[s_usefulActor] = now - std::chrono::seconds(gate ? 17 : 0); // an open chest, someone busy...
    Vec3 toward = s_isUseful && isListed(s_usefulActor) ? positionOf(s_usefulActor) : s_useful;
    if (gate) { // that is its hinge
        const Placement place = placementOf(s_usefulActor);
        const Vec3 out = place.axes[2] * dot(linkPosition() - place.pos, place.axes[2]);
        toward = linkPosition() - out;
    }
    s_linkAhead = rotate(normalize(s_isUseful ? Vec3{ toward.x - linkPosition().x, 0, toward.z - linkPosition().z } : Vec3{ s_drone.pose().fwd.x, 0, s_drone.pose().fwd.z }, s_linkAhead), { 0, 1, 0 }, gate ? 0 : kTurns[at]);
    s_linkTarget = s_follower.hanging() ? standingPlace() : linkPosition();
    tellMoved(scratch, s_player);
    return kMoveLink;
}

// Lightning just struck the drone: everything around is hurt, and the drone is thrown forward.
void strikeLightning() {
    const Vec3 drone = s_drone.pose().pos;
    s_strikeAsked = true;
    s_strikeAt = drone;
    s_struckAt = Clock::now();
    int hurt = 0;
    forEachEnemy([&](uint32_t actor, const char* name) {
        const Vec3 away = aimPoint(actor) - drone;
        const int damage = Lightning::damage(length(away), s_settings.lightningPower);
        if (damage == 0 || lifeOf(actor) <= 0) return;
        s_rammed[actor] = { damage, normalize(normalize(away) + Vec3{ 0, 0.3f, 0 }), s_struckAt };
        logLine("Lightning hits %.40s %.1f m away, damage %d of %d", name, length(away), damage, lifeOf(actor));
        ++hurt;
    });
    s_drone.bolt(Lightning::boost(s_settings.lightningPower));
    logLine("Lightning strikes the drone, %d enemies hit, now at %.0f m/s", hurt, length(s_drone.velocity()));
}

// Keeps the view on an enemy for as long as the button is held.
void updateLock(bool held, float dt) {
    TIMED("  updateLock");
    static bool before = false;
    static Clock::time_point released;
    const auto now = Clock::now();
    const bool pressed = held && !before;
    if (!held && before) released = now;
    before = held;
    if (pressed && now - released > std::chrono::milliseconds(600)) s_locked.last = 0; // twice in a row: another one
    if (static Clock::time_point looked; now - looked > std::chrono::milliseconds(500)) {
        looked = now;
        s_darkBeast = false;
        forEachEnemy([&](uint32_t actor, const char*) { s_darkBeast = s_darkBeast || (isDarkBeast(actor) && lifeOf(actor) > 0); });
    }
    Vec3 at;
    if (s_locked.actor != 0) {
        bool there = false;
        forEachEnemy([&](uint32_t actor, const char*) { there = there || (actor == s_locked.actor && standing(actor)); });
        at = there ? aimPoint(s_locked.actor) : Vec3{};
        if (!held || !there || length(at - s_drone.pose().pos) > LockOn::kReach * 1.2f || s_locked.hidden > 1.5f) {
            if (s_locked.hidden > 1.5f) s_locked.unseen[s_locked.actor] = now;
            logLine("Lock released%s", !held ? "" : there ? ", out of sight" : ", it is gone");
            s_locked.last = s_locked.actor;
            s_locked.actor = 0;
        }
    }
    s_locked.asked = 0;
    s_locked.cast = false;
    if (s_locked.actor != 0) {
        s_locked.asked = s_locked.actor; // still in sight?
    } else if (held) {
        std::erase_if(s_locked.unseen, [&](const auto& entry) { return now - entry.second > std::chrono::milliseconds(700); });
        // What the pilot sees now. From behind, that camera is further away.
        const DronePose eye = s_settings.chase ? s_view : eyePose();
        float best = 1e9f;
        forEachEnemy([&](uint32_t actor, const char* name) {
            if (!standing(actor) || s_locked.unseen.contains(actor)) return;
            float rank = LockOn::rank(eye, aimPoint(actor));
            if (rank < 0) return;
            if (isBoss(name)) rank -= 0.4f;
            if (actor == s_locked.last) rank += 1;
            if (rank < best) {
                best = rank;
                s_locked.asked = actor;
            }
        });
    }
    if (s_locked.asked != 0) {
        const Vec3 from = std::exchange(s_locked.to, aimPoint(s_locked.asked));
        static uint32_t same = 0;
        if (std::exchange(same, s_locked.asked) != s_locked.asked || dt <= 0) s_locked.speed = {};
        else if (const Vec3 speed = (s_locked.to - from) * (1 / dt); length(speed) < 60) s_locked.speed = s_locked.speed + (speed - s_locked.speed) * std::min(1.0f, dt / 0.08f);
        else s_locked.speed = {}; // it went elsewhere at once
    }
    s_locked.dt = dt;
    s_lock.update(s_drone.cameraPose(), s_locked.actor != 0 ? &at : nullptr, dt);
    s_locked.ahead = normalize(at - s_drone.pose().pos, s_drone.pose().fwd);
    s_chase.gaze = s_locked.actor != 0 ? &s_locked.ahead : nullptr;
}

// Whether the last ray to it found nothing in between
void lockSeen(bool seen) {
    if (s_locked.asked == s_locked.actor) {
        s_locked.hidden = seen ? 0 : s_locked.hidden + s_locked.dt;
    } else if (seen) {
        s_locked.actor = s_locked.asked;
        s_locked.hidden = 0;
        sounds().play(Cue::LockOn);
        logLine("Locked on %.40s, %.0f m away", gameString(cemu::readU32(s_locked.actor + kActorName)), length(s_locked.to - s_drone.pose().pos));
    } else {
        s_locked.unseen[s_locked.asked] = Clock::now();
    }
}

void stopLock() {
    s_lock.reset();
    s_locked = {};
    s_chase.gaze = nullptr;
}

// Which enemies will the drone run into during this step? They are hurt like by a horse.
void ramEnemies(float dt) {
    TIMED("  ramEnemies");
    constexpr float kRange = 20, kLonger = 1.3f; // looks a little further than the step: its length changes
    const auto now = Clock::now();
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
        if (!(length(positionOf(actor) - drone) < kRange) || s_rammed.contains(actor) || isCarried(actor)) {
            continue;
        }
        const char* name = gameString(cemu::readU32(actor + kActorName));
        if (!isFoe(name) || stillBuried(actor, name)) {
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
    s_body = s_gesture.apply(s_drone.pose());
    s_shown = eyePose();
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
        const DronePose eye = eyePose();
        ray = { eye.pos, eye.fwd * Laser::kReach };
    } else if (s_step == Step::Fly && s_locked.asked != 0 && !std::exchange(s_locked.cast, true)) {
        s_rayOwner = RayOwner::Lock;
        ray = { s_drone.pose().pos, s_locked.to - s_drone.pose().pos };
    } else if (s_step == Step::Fly && (s_looked.actor = s_sight.next()) != 0 && isListed(s_looked.actor)) {
        s_rayOwner = RayOwner::Sight;
        const bool shield = isShield(gameString(cemu::readU32(s_looked.actor + kActorName)));
        s_looked.to = shield ? shieldMiddle(s_looked.actor) : middleOf(s_looked.actor);
        s_looked.size = shield ? kShieldHalf * 1.3f : 0.7f;
        ray = { eyePose().pos, s_looked.to - eyePose().pos };
    } else if (s_step == Step::Fly && s_flung != 0 && s_flungLast != s_lastTick) {
        s_flungLast = s_lastTick;
        s_rayOwner = RayOwner::Flung;
        ray = { s_flungAt.from(), s_flungAt.look(s_dt) };
    } else if (s_step == Step::Fly && s_perch.looks() && s_perch.actor == s_usefulActor) {
        s_rayOwner = RayOwner::Wall;
        ray = { s_perch.from(s_useful), s_perch.look() };
    } else if (s_step == Step::Look) {
        s_rayOwner = RayOwner::Camera;
        ray = s_chase.ray();
    } else {
        s_rayOwner = RayOwner::Link;
        haveRay = s_follower.nextRay(ray);
    }
    if (haveRay) {
        cemu::writeU32(scratch + kRayExtraLayers, s_rayOwner == RayOwner::Drone || s_rayOwner == RayOwner::Aim || s_rayOwner == RayOwner::Flung ? kDroneLayers : s_rayOwner == RayOwner::Sight ? 0 : kLayerWater); // never put Link under water
        cemu::writeVec3(scratch + kRayFrom, ray.from);
        cemu::writeVec3(scratch + kRayDelta, ray.delta);
        cemu::writeVec3(scratch + kRayHit, ray.from + ray.delta);
        cemu::writeU32(scratch + kRayGroundHit, s_rayOwner == RayOwner::Aim || s_rayOwner == RayOwner::Lock || s_rayOwner == RayOwner::Sight ? kRayOfArrow : s_rayOwner == RayOwner::Camera ? kRayOfCamera
            : s_rayOwner == RayOwner::Link || s_rayOwner == RayOwner::Wall ? kRayOfPlayer : kRayOfBomb);
        return kCastRay;
    }
    if (s_follower.hanging()) { // held at each step: he still has to look around
        if (const uint32_t order = turnLink(scratch); order != 0) return order;
    }
    if (s_follower.takeMove(s_linkTarget)) {
        if (!s_follower.away()) s_linkAhead = s_homeAhead;
        if (s_follower.hanging() && s_perch.onWall()) {
            s_linkAhead = s_perch.out * -1.0f;
            s_grabUntil = Clock::now() + std::chrono::milliseconds(400);
            if (++s_perch.falls > Perch::kFalls) s_perch.lower();
        }
        tellMoved(scratch, s_player);
        return kMoveLink; // the drone's step was already published
    }
    if (std::exchange(s_testLink, false)) {
        tellMoved(scratch, s_player);
        return kMoveLink;
    }
    if (s_step == Step::Done) {
        if (const uint32_t order = moveCarried(scratch); order != 0) return order;
        return turnLink(scratch);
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
        std::string what;
        for (const Touched& touched : s_touched) what += (what.empty() ? "" : ", ") + nameOfTouched(touched);
        logLine("Impact at %.1f m/s, position %.1f %.1f %.1f, %.300s", s_drone.impactSpeed(), s_drone.pose().pos.x, s_drone.pose().pos.y, s_drone.pose().pos.z, what.c_str());
    }
    if ((s_settings.linkFollows || s_settings.interactions) && Clock::now() > s_testUntil && !pushes() && !(s_carried.actor != 0 && s_carried.link)) {
        if (busy()) s_follower.need();
        s_follower.called = !s_food.empty(); // what he holds is under the drone
        // Link leaves his place when the drone comes to something and slows down, not because he launched it there.
        const bool elsewhere = s_follower.left(s_drone.pose().pos) || length(s_useful - s_follower.home()) > LinkFollower::kBeside;
        const bool close = length(s_useful - s_drone.pose().pos) < LinkFollower::kClose; // else it only flies near something
        const bool comes = droneMode() || s_follower.away() || (elsewhere && close && length(s_drone.velocity()) < 5);
        const bool digs = s_dug.actor != 0;
        s_linkBefore = !digs && comes && s_isUseful && canInteract() && s_carried.actor == 0;
        s_follower.hangs = s_linkBefore && s_perch.actor == s_usefulActor && s_perch.place == Perch::Place::Hanging;
        s_follower.slack = s_perch.onWall() ? 0.9f : 0;
        s_follower.climb = s_perch.onWall() ? 3.0f : 0;
        s_follower.beginStep(linkPosition(), digs ? besideHole() : s_settings.interactions ? standingPlace() : s_drone.pose().pos, s_dt, digs || s_linkBefore);
    }
    return advance(scratch);
}

// The maps are centred on the drone. The arrow is its nose, the light its camera.
void shareMap(uint32_t shared) {
    TIMED("  shareMap");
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

// stay: Link is left where the drone is, even if he should go back
void endFlight(const char* why, bool stay = false) {
    logLine("%s at %.1f %.1f %.1f, Link %s", why, s_shown.pos.x, s_shown.pos.y, s_shown.pos.z,
        s_follower.away() ? "goes back to his place" : "didn't move");
    dropCarried("landing");
    leaveFood();
    sounds().play(Cue::Landing);
    if (s_settings.interactions && (stay || !s_settings.linkOnFoot)) { // the drone goes on from there, on foot. Link himself goes back to where he launched it
        s_follower.takeOff(linkPosition());
        const Vec3 nose = s_drone.pose().fwd;
        s_linkAhead = normalize({ nose.x, 0, nose.z }, s_linkAhead);
        s_turnLink = true;
        s_behindUntil = Clock::now() + std::chrono::milliseconds(200) + kBehindTime; // the game's camera goes where the drone's was looking
    }
    s_resume = false; // asked for: it stays there until something else happens
    if (s_follower.away()) {
        s_follower.startReturn(s_shown.pos);
    } else {
        s_flying = false;
        s_protectLeft = Clock::now() - s_carried.when < std::chrono::seconds(3) && s_carried.link ? 5.0f : 1.0f; // he may still be falling. Else the time to show him again: he may have been hidden, too far from the drone
    }
}

// What is shot now. Only the arrows of the Bow of Light hurt Dark Beast Ganon.
const LaserShot& shotNow() {
    constexpr int kLight = 8;
    static_assert(kLaserShots[kLight - 1].from == 1000);
    return laserShotOf(s_settings.laserPower, s_darkBeast ? kLight : s_settings.laserShot);
}

// Pressing is enough: it charges, then shoots. Held, it goes on.
void updateLaser(bool there, bool fire, float dt) {
    TIMED("  updateLaser");
    if (!there || s_drone.stunned() > 0) {
        s_laser.charge = 0;
        s_laser.ready = false;
        s_laser.look = there;
        return;
    }
    s_laser.look = true;
    s_laser.cooling = std::max(0.0f, s_laser.cooling - dt / (shotNow().orbit ? Orbit::kWait : Laser::kCoolTime));
    const bool orbit = shotNow().orbit; // nothing to aim: they follow each other quickly
    if (orbit) dt *= Laser::kChargeTime / Orbit::kCharge;
    if (s_laser.charge == 0 && fire && s_laser.cooling == 0 && !(orbit && s_orbit.full())) {
        if (!orbit) sounds().play(Cue::LaserCharge);
        s_laser.charge = 0.001f;
    } else if (s_laser.charge > 0 && !s_laser.ready) {
        s_laser.charge = std::min(1.0f, s_laser.charge + dt / Laser::kChargeTime);
        s_laser.ready = s_laser.charge >= 1;
        s_laser.tries = 0;
    }
}

// The drone doesn't lose hearts, on the ground and in the scenes either. Only the Master Sword still asks for them.
bool keepsLife() {
    if (!droneMode()) return false;
    static Clock::time_point looked;
    static bool sword = false;
    if (const auto now = Clock::now(); now - looked > std::chrono::seconds(1)) {
        looked = now;
        sword = false;
        forEachActor([&](uint32_t actor, const char* name) { sword = sword || (std::strcmp(name, "FldObj_MasterSwordBase") == 0 && length(positionOf(actor) - linkPosition()) < 6); });
    }
    return !sword;
}

// In drone mode the ground is only for those who ask for it: it takes off again after a loading, a scene or a ride.
void flyAgain() {
    static bool mode = false, scene = false;
    const auto now = Clock::now();
    const bool wasScene = std::exchange(scene, standsIn() && activeEvent() != nullptr), wasMode = std::exchange(mode, droneMode());
    if (!droneMode() || s_flying) {
        s_rode = false;
        return;
    }
    if (!wasMode || (wasScene && !scene) || (s_rode && !mounted())) {
        s_rode = false;
        if (!s_resume) s_newLink = now - std::chrono::milliseconds(1000); // a moment, another scene may follow
        s_resume = true;
    }
}

// The game plays a scene in the middle of a flight: Link is himself again until it ends.
void enterScene() {
    if (s_shared == 0) return;
    for (const uint32_t at : { kSharedBlockEvents, kSharedAimActor, kSharedInteract, kSharedInReach }) cemu::writeU32(s_shared + at, 0);
    cemu::writeU32(s_shared + kSharedProtectLink, keepsLife() ? 2 : 0);
    keepAwake(0);
    if (s_magnet.on()) dropCarried("scene");
    if (!std::exchange(s_scene, true)) logLine("Scene %.60s", activeEvent());
}

void takeOff(const DronePose& from) {
    endScene();
    s_flying = true;
    for (const Orbit::One& one : s_orbit.ones) s_toRemove.push_back(one.actor);
    s_orbit = {};
    s_takeOffPose = from;
    s_drone.cameraTilt = static_cast<float>(s_settings.cameraTilt);
    s_drone.choose(s_settings.model);
    s_drone.spawn(s_takeOffPose);
    s_airflow.reset();
    s_tracked.clear();
    s_rammed.clear();
    for (BombSlot& bomb : s_bombs) bomb = {};
    s_laser = {};
    s_lightning = {};
    s_strikeAsked = false;
    stopLock();
    s_magnet = {};
    s_carried = {};
    s_flung = 0;
    s_runes.held = s_runes.order = s_runes.stopped = 0;
    s_runeArm.reset();
    s_toMake.clear();
    s_making = false;
    s_struck = s_atEdge = false;
    s_gear.share = 0;
    s_chase.reset(s_drone.pose());
    s_chase.beginStep(s_drone, 0);
    publish();
    s_asked = s_rendered = { s_view, s_body, s_shown };
    for (Rendered& one : s_waiting) one = s_asked;
    s_follower.takeOff(linkPosition());
    if (const Vec3 ahead = placementOf(s_player).axes[2]; isFinite(ahead)) s_homeAhead = normalize({ ahead.x, 0, ahead.z }, { 0, 0, 1 });
    sounds().play(Cue::TakeOff);
    logLine("Take-off at %.1f %.1f %.1f", s_shown.pos.x, s_shown.pos.y, s_shown.pos.z);
}

// Behind Link, above his head, after the game put him somewhere else
DronePose besideLink() {
    const uint32_t matrix = s_player + kActorMatrix;
    const Vec3 ahead = normalize({ cemu::readFloat(matrix + 8), 0, cemu::readFloat(matrix + 40) }, { 0, 0, -1 }), at = linkPosition() + Vec3{ 0, 2.2f, 0 };
    return DronePose::lookingAt(at, at + ahead);
}

// Where the drone stands for Link
DronePose fromGround() {
    const Vec3 at = s_sceneDrone.pose().pos + Vec3{ 0, 0.2f, 0 }, ahead = s_gameCameraTarget - s_gameCameraPos;
    return DronePose::lookingAt(at, at + normalize({ ahead.x, 0, ahead.z }, { 0, 0, -1 }));
}

bool s_freeAsked = false; // the game is asked to forget the files it doesn't use
// For automatic tests: with BOTWFPV_TEST_ORDERS set, objects are made from that text file, "name x y z angle" per line.
void takeTestOrders() {
    static const std::wstring path = [] {
        wchar_t value[1024] = {};
        return std::wstring(value, GetEnvironmentVariableW(L"BOTWFPV_TEST_ORDERS", value, 1024));
    }();
    static Clock::time_point looked;
    if (path.empty() || Clock::now() - looked < std::chrono::milliseconds(200)) return;
    looked = Clock::now();
    std::FILE* file = _wfsopen(path.c_str(), L"r", _SH_DENYNO);
    if (!file) return;
    char name[64];
    Vec3 at;
    float angle;
    while (fscanf_s(file, "%63s %f %f %f %f", name, 64u, &at.x, &at.y, &at.z, &angle) == 5) {
        const Vec3 ahead{ std::sin(angle * 0.01745329f), 0, std::cos(angle * 0.01745329f) };
        if (std::strcmp(name, "@drone") == 0) { // the drone and Link are put there
            takeOff(DronePose::lookingAt(at, at + ahead));
            s_testLink = true;
            s_linkTarget = at;
            continue;
        }
        if (std::strcmp(name, "@free") == 0) {
            s_freeAsked = true;
            continue;
        }
        if (std::strcmp(name, "@link") == 0) { // Link alone, left there for a moment
            s_testLink = true;
            s_linkTarget = at;
            s_linkAhead = ahead;
            s_testUntil = Clock::now() + std::chrono::seconds(3);
            continue;
        }
        s_toMake.push_back({ name, uprightAt(at, { std::sin(angle * 0.01745329f), 0, std::cos(angle * 0.01745329f) }), {} });
    }
    std::fclose(file);
    DeleteFileW(path.c_str());
}

// What the drone is told: the pilot, and the lock-on
Sticks flownSticks() {
    Sticks flown = s_sticks;
    if (!s_settings.acro || s_drone.frame().assisted) flown.yaw = std::clamp(flown.yaw + s_lock.yaw(s_drone.pose()), -1.0f, 1.0f); // in Acro only the camera turns
    return flown;
}

// The pad was just read: the next step is worked out while the game gets to it.
bool s_ahead = false;
void flyAhead() {
    if (s_ahead || !inFlight() || s_menu.open() || s_follower.returning() || s_step != Step::Done || s_dt <= 0 || !s_drone.piloted()) return;
    if (s_source.radio()) s_radioSticks = s_radioMap.read(pollRadio());
    s_sticks = readSticks(s_dt);
    s_drone.prepare(flownSticks(), s_dt);
    s_ahead = true;
}

// r3 = character controller, r4 = scratch, r5 = &fpvActive
void hook_FpvTick(PPCInterpreter* cpu) {
    TIMED("Tick");
    cpu->returnToCaller();
    const uint32_t controller = cpu->gpr[3];
    const uint32_t scratch = cpu->gpr[4];
    const uint32_t shared = cpu->gpr[5];
    s_shared = shared;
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
    quietBody(linkHidden());
    static bool flyKey = false, followKey = false;
    if (pressed(VK_F8, followKey) || std::exchange(s_switchAsked, false)) {
        if (s_settings.interactions) {
            if (standsIn()) endScene();
            s_settings.linkOnFoot = !s_settings.linkOnFoot;
            if (!s_flying) s_resume = false;
            notice(s_settings.linkOnFoot ? L"Play as Link" : L"Play as the drone", { L"F8: change" }, 3);
            logLine("Plays as %s", s_settings.linkOnFoot ? "Link" : "the drone");
        } else {
            s_settings.linkFollows = !s_settings.linkFollows;
            logLine("Link %s", s_settings.linkFollows ? "follows the drone" : "stays where he is");
        }
        saveSettings();
    }
    if (s_settings.betaflight) { // ready long before the first flight
        s_betaflight.start(besideDll(L"libfpv\\libfpv.dll"), besideDll(L"Betaflight"), logLine);
    }
    s_menu.noBetaflight = s_betaflight.failed();
    readConditions();
    readLight();
    const RadioState radio = [] { TIMED("  pollRadio"); return pollRadio(); }();
    s_radioSticks = s_radioReady ? s_radioMap.read(radio) : Sticks{};
    if (s_menu.mapping() || s_menu.learning()) s_radioActions.forget(); // its switches are being chosen
    s_radioActions.update(s_radioMap, radio);
    s_source.update(s_settings.sticks.apply(s_padRaw), s_radioSticks, s_radioReady);
    using Wish = RadioActions::Wish;
    const Wish radioLaunch = s_radioActions.wish(RadioMap::Launch);
    const bool radioAsks = radioLaunch == Wish::Swap || radioLaunch == (s_flying ? Wish::Off : Wish::On);
    if (radioAsks) {
        s_source.useRadio();
    }
    const uint32_t pad = std::exchange(s_padPressed, 0);
    const bool landing = radioAsks || (s_flying && padPressed(pad, RadioMap::Launch));
    const bool asked = pressed(RadioMap::Launch, flyKey) || std::exchange(s_launchAsked, false) || landing;
    if (asked && !s_haveGameCamera) {
        logLine("F7, but the game's camera was never seen: another graphic pack or mod may change it");
    }
    if (asked && s_haveGameCamera && !s_follower.returning()) {
        if (s_flying) {
            endFlight("Landing");
        } else if (const char* event = activeEvent()) {
            logLine("No take-off during event %.60s", event);
        } else {
            takeOff(playsScene() ? fromGround() : DronePose::lookingAt(s_gameCameraPos, s_gameCameraTarget));
        }
    }
    flyAgain();
    if (activeEvent()) s_newLink = std::max(s_newLink, now - std::chrono::milliseconds(1000));
    else if (s_resume && !s_flying && s_haveGameCamera && !s_menu.open() && !mounted() && now - s_newLink > std::chrono::milliseconds(1500)) {
        s_resume = false;
        if (s_settings.interactions) takeOff(playsScene() ? fromGround() : besideLink());
    }
    if (inScene()) { // the drone waits
        enterScene();
        s_step = Step::Done;
        return;
    }
    const bool played = std::exchange(s_scene, false);
    if (played) endScene();
    const Vec3 fromLink = linkPosition() - s_shown.pos;
    if (played && s_flying && length(fromLink) > 8 && length(linkPosition() - s_linkLast) > 8) {
        logLine("The scene took Link elsewhere");
        takeOff(besideLink());
    }
    // He travelled with the map, and maybe not that far: the drone doesn't call him back.
    const Vec3 linkNow = linkPosition();
    if (s_flying && !played && !s_follower.returning() && length(linkNow - s_linkLast) > 25 && length(linkNow - s_linkPut) > 25) {
        logLine("Link travelled, the drone goes with him");
        if (travels()) s_travelUntil = now + std::chrono::seconds(12);
        takeOff(besideLink());
    }
    s_linkLast = linkNow;
    // Link was moved far away (warp, death...): don't drag the drone across the map.
    if (s_flying && !s_follower.returning()
        && length(FlightArea::around(linkPosition()).clamp(s_shown.pos) - s_shown.pos) > 50.0f) {
        if (s_settings.interactions) {
            logLine("Link went elsewhere, the drone goes with him");
            takeOff(besideLink());
        } else {
            endFlight("Link is too far away");
        }
    }
    if (s_follower.returning() && !s_follower.beginReturnStep(dt)) {
        s_flying = false;
        s_protectLeft = 3.0f;
        const Vec3 link = linkPosition();
        logLine("Link is back at %.1f %.1f %.1f", link.x, link.y, link.z);
    }
    cemu::writeU32(shared + kSharedProtectLink, s_flying || s_protectLeft > 0 ? 1 : keepsLife() ? 2 : 0);
    cemu::writeU32(shared + kSharedBlockEvents, s_flying || s_protectLeft > 0 ? 1 : 0);
    const int weather = s_settings.weather;
    const bool snow = weather == static_cast<int>(Weather::Snow) || weather == static_cast<int>(Weather::HeavySnow);
    cemu::writeU32(shared + kSharedCold, weather < 0 ? 0 : snow ? 1 : 2);
    s_follower.rides = s_settings.interactions;
    s_follower.waits = !droneMode();
    cemu::writeU32(shared + kSharedInteract, canInteract() ? 1 : 0);
    // What the beam takes is the drone's already, even out of the picture: the game wouldn't offer it there.
    const uint32_t inReach = !canInteract() ? 0 : s_errand.kind == Errand::Kind::Take && isListed(s_errand.actor) ? s_errand.actor : s_inReach != 0 ? s_inReach : beforeGate() ? s_usefulActor : 0;
    cemu::writeU32(shared + kSharedInReach, inReach);
    keepAwake(inReach);
    readPowers();
    shareAim(shared);
    shareMap(shared);
    if (!s_flying) {
        if (std::exchange(s_turnLink, false)) {
            s_linkTarget = linkPosition();
            s_testLink = true;
        }
        if (std::exchange(s_testLink, false)) {
            tellMoved(scratch, s_player);
            cpu->gpr[3] = kMoveLink;
        }
        takeTestOrders();
        return;
    }
    if (s_follower.returning()) {
        s_lightning = {};
        stopLock();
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
        s_lightning = {};
        stopLock();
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
    takeTestOrders();
    static bool modeKey = false, recoverKey = false, viewKey = false;
    const auto holding = [&](RadioMap::Action action) {
        return (keyDown(s_settings.controls.key[action]) && cemuHasFocus()) || (padPressed(s_padHold, action) && now - s_padTime < std::chrono::milliseconds(250));
    };
    const auto wanted = [](RadioMap::Action action, bool key, bool now) { // what a setting becomes
        const Wish wish = s_radioActions.wish(action);
        return wish == Wish::On || wish == Wish::Off ? wish == Wish::On : (key || wish == Wish::Swap) != now;
    };
    const bool chase = wanted(RadioMap::View, pressed(RadioMap::View, viewKey) || padPressed(pad, RadioMap::View), s_settings.chase);
    if (chase != s_settings.chase) {
        s_settings.chase = chase;
        s_chase.reset(s_drone.pose());
        sounds().play(Cue::Switch);
        saveSettings();
        logLine("View %s", s_settings.chase ? "from behind" : "from the drone");
    }
    const bool acro = wanted(RadioMap::Mode, pressed(RadioMap::Mode, modeKey) || padPressed(pad, RadioMap::Mode), s_settings.acro);
    if (acro != s_settings.acro && !s_drone.frame().assisted) {
        s_settings.acro = acro;
        sounds().play(Cue::Switch);
        saveSettings();
        logLine("Mode %s", s_settings.acro ? "Acro" : "Angle");
    }
    if (padPressed(pad, RadioMap::Map) || s_radioActions.wish(RadioMap::Map) != Wish::None) askMap();
    const Wish recover = s_radioActions.wish(RadioMap::Recover);
    if (pressed(RadioMap::Recover, recoverKey) || padPressed(pad, RadioMap::Recover) || recover == Wish::On || recover == Wish::Swap) {
        s_drone.recover();
    }
    const auto tilts = [&](RadioMap::Action action) { // a very short press counts too
        return holding(action) || padPressed(pad, action) || s_radioActions.held(action) || s_radioActions.wish(action) != Wish::None;
    };
    if (s_cameraTilt.update(axis(tilts(RadioMap::TiltUp), tilts(RadioMap::TiltDown)), s_settings.cameraTilt, Settings::kLowestTilt, Settings::kHighestTilt, dt)) {
        saveSettings();
    }
    if (padPressed(pad, RadioMap::Record)) s_recordWish = Wish::Swap;
    if (const Wish record = s_radioActions.wish(RadioMap::Record); record != Wish::None) s_recordWish = record;
    s_drone.choose(s_settings.model);
    s_drone.mode = s_settings.acro ? FlightMode::Acro : FlightMode::Angle;
    s_drone.cameraTilt = s_cameraTilt.angle();
    s_drone.maxTilt = static_cast<float>(s_settings.maxTilt);
    s_drone.maxRate = static_cast<float>(s_settings.maxRate);
    s_drone.speed = s_settings.flightSpeed / 100.0f;
    s_drone.realistic = s_settings.realistic;
    s_drone.realThrottle = s_settings.realThrottle;
    s_drone.pilot = s_settings.betaflight ? &s_betaflight : nullptr;
    if (s_settings.realistic) {
        takeStrikes(dt);
    }
    std::erase_if(s_rammed, [&](const auto& entry) { return now - entry.second.time > std::chrono::milliseconds(800); });
    if (s_settings.ramming && !s_settings.onlyGround) {
        ramEnemies(dt);
    }
    static bool useKey = false, otherKey = false, nextKey = false, magnetKey = false, interactKey = false;
    const bool armed = s_settings.armed(), radioAlone = s_source.radio() && !s_radioMap.switches[RadioMap::Laser].used();
    bool use = pressed(RadioMap::UseRune, useKey) || padPressed(pad, RadioMap::UseRune) || s_radioActions.wish(RadioMap::UseRune) != Wish::None;
    bool fire = holding(RadioMap::Laser) || padPressed(pad, RadioMap::Laser) || s_radioActions.held(RadioMap::Laser) || s_radioActions.wish(RadioMap::Laser) != Wish::None;
    const bool next = pressed(RadioMap::NextShot, nextKey) || padPressed(pad, RadioMap::NextShot) || s_radioActions.wish(RadioMap::NextShot) != Wish::None;
    const bool runes = runesReady();
    const RuneChoice::Has has{ armed, runes, { s_bombs[0].state == BombState::Out, s_bombs[1].state == BombState::Out }, radioAlone, s_powers };
    s_rune.settle(has);
    const bool other = pressed(RadioMap::NextRune, otherKey) || padPressed(pad, RadioMap::NextRune) || s_radioActions.wish(RadioMap::NextRune) != Wish::None;
    if (other && s_rune.rune != Rune::None) {
        s_rune.next(has);
        sounds().play(Cue::Tilt);
        if (!s_settings.display) notice(L"Sheikah power", { runeInfo(s_rune.rune).name }, 2);
    }
    if (next && armed) {
        s_settings.laserShot = (s_settings.laserShot + 1) % (kLaserShotCount + 1);
        saveSettings();
        sounds().play(Cue::Tilt);
        if (!s_settings.display) notice(L"Ammunition", { laserShotOf(s_settings.laserPower, s_settings.laserShot).name }, 2);
    }
    const Rune rune = s_rune.rune;
    if (use && radioAlone && s_magnet.holds()) fire = true, use = false; // it throws
    if (rune == Rune::Laser) fire = fire || use || holding(RadioMap::UseRune) || s_radioActions.held(RadioMap::UseRune);
    s_chase.aims = armed || runes;
    static bool threw = false; // the trigger throws what the beam holds, with any drone
    if (fire && s_magnet.holds() && !threw) {
        throwCarried();
        threw = true;
    }
    threw = threw && fire;
    if (threw) fire = false;
    bool refused = !armed && (fire || next || ((use || other) && rune == Rune::None));
    fire = fire && armed;
    if (use && isAimed(rune) && s_laser.charge == 0) useRune();
    updateRunes(dt);
    updateLaser(armed || runes, fire, dt);
    updateLock(holding(RadioMap::Lock) || s_radioActions.held(RadioMap::Lock), dt);
    if (!armed) s_lightning = {};
    else if (s_lightning.update(use && rune == Rune::Lightning, dt)) strikeLightning();
    if ((pressed(RadioMap::Interact, interactKey) || padPressed(pad, RadioMap::Interact) || s_radioActions.wish(RadioMap::Interact) != Wish::None) && canInteract()) {
        s_errand.asked = true;
    }
    updateMagnet(std::exchange(s_beamAsked, false) || pressed(RadioMap::Magnet, magnetKey) || padPressed(pad, RadioMap::Magnet) || s_radioActions.wish(RadioMap::Magnet) != Wish::None, dt);
    updateErrand(dt);
    const bool wants[] = { use && rune == Rune::RoundBomb, use && rune == Rune::CubeBomb };
    for (int i = 0; i < 2; ++i) s_bombs[i].asked = s_bombs[i].asked || wants[i];
    static Clock::time_point told;
    if (refused && now - told > std::chrono::seconds(8)) {
        told = now;
        sounds().play(Cue::BombRefused);
        if (runes && !armed && (use || other)) notice(L"No Sheikah power yet", { L"They come from the shrines, like Link's.", L"Options > More settings > Sheikah powers" }, 6);
        else notice(L"This drone has no weapons", { L"Take the Sheikah Guardian, or arm all drones:", L"Options > More settings > Weapons" }, 6);
    }
    s_step = Step::Fly;
    readUpdrafts(s_drone.pose().pos);
    s_airflow.beginStep(s_drone.pose().pos, s_conditions, dt);
    s_drone.air = s_airflow.air();
    if (!std::exchange(s_ahead, false)) s_sticks = readSticks(dt);
    s_touched.clear();
    {
        TIMED("  drone step");
        s_drone.beginStep(flownSticks(), dt);
    }
    TIMED("  advance");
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
    const bool over = Clock::now() - s_laser.shot > std::chrono::milliseconds(2500);
    for (uint32_t& beam : s_laser.beams) {
        if (beam == 0) continue;
        if (over || cemu::readU32(beam + kActorVtable) != kBeamVtable) beam = 0;
        else cemu::writeVec3(beam + kBeamTail, start);
    }
}

// What a shot goes to: the weak point of the locked enemy, where it will be in `later` seconds, or what the camera has in the middle of its picture.
Vec3 shotTarget(const DronePose& eye, float later = 0) {
    if (s_locked.actor != 0 && s_locked.actor == s_locked.asked && s_locked.hidden < 0.4f) return s_locked.to + s_locked.speed * later;
    return eye.pos + eye.fwd * (s_laser.distance > 0 ? s_laser.distance : Laser::kReach);
}
// Where the beam starts and goes: its third axis points at the target.
// side = its place among those shot at once, 0 in the middle. They leave side by side, "gap" m apart, and spread a little.
void writeBeamPlace(uint32_t matrix, float room, float aside, float gap, float speed) {
    const DronePose eye = soon(eyePose());
    const Vec3 from = beamStart(soon(s_drone.pose()), eye), at = shotTarget(eye, 2 * s_dt + (speed > 0 ? std::min(length(s_locked.to - from) / speed, 0.6f) : 0));
    const Vec3 middle = length(at - from) > (s_locked.actor != 0 ? 0.3f : 1.0f) ? normalize(at - from) : eye.fwd; // too close, it would go sideways
    const Vec3 across = eye.right(), ahead = normalize(middle + across * (aside * 0.01f));
    const Vec3 side = normalize(cross(std::fabs(ahead.y) < 0.95f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 }, ahead)), up = cross(ahead, side);
    const Vec3 rows[3] = { { side.x, up.x, ahead.x }, { side.y, up.y, ahead.y }, { side.z, up.z, ahead.z } };
    // Its flash is as big as a Guardian: right at the nose, it would hide everything.
    const Vec3 start = from + ahead * std::min(room, length(at - from) * 0.5f) + across * (aside * gap);
    const float place[3] = { start.x, start.y, start.z };
    for (uint32_t i = 0; i < 3; ++i) {
        cemu::writeVec3(matrix + i * 16, rows[i]);
        cemu::writeFloat(matrix + i * 16 + 12, place[i]);
    }
}

// The sounds of the laser are those of the Guardians, the one of the lock is Link's own, read from the player's game a piece per frame. The .asm has the same numbers.
class GameSounds {
public:
    // True when the game has something to do for it.
    bool next() {
        if (m_step == Step::Done) return false;
        const uint32_t result = cemu::readU32(kFile + kResult);
        switch (m_step) {
            case Step::Start: {
                MEMORY_BASIC_INFORMATION room;
                if (VirtualQuery(cemu::memoryBase + kFile, &room, sizeof room) == 0 || room.State != MEM_COMMIT || !(room.Protect & (PAGE_READWRITE | PAGE_EXECUTE_READWRITE))) {
                    logLine("No room to read the sounds of the game");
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
    static constexpr const char* kFiles[] = { "M_UI", "GuardianBeam", "GuardianBeamCannon" };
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
            sounds().record(Cue::LockOn, found("Sys_MainScreen_Lockon", 0.8f));
        } else if (m_file == 1) {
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
GameSounds s_gameSounds;

// What is shot now: its name, and for an arrow how it flies. `out` = fpvShotName
void writeShot(uint32_t out, uint32_t matrix) {
    const LaserShot& shot = shotNow();
    s_laser.actor = shot.actor;
    s_laser.arrow = shot.arrow;
    s_laser.light = shot.light;
    s_laser.thrown = shot.speed > 0 && !shot.object;
    s_laser.object = shot.object;
    s_laser.orbit = shot.orbit;
    s_laser.power = s_settings.laserPower;
    std::memset(cemu::memoryBase + out, 0, kShotRange + 4);
    std::memcpy(cemu::memoryBase + out, shot.actor, std::strlen(shot.actor));
    if (shot.orbit) {
        const DronePose drone = soon(s_drone.pose());
        writePlace(matrix, uprightAt(drone.pos - drone.up * 0.3f, drone.fwd));
        cemu::writeU32(out + kShotThrown, 2);
        return;
    }
    writeBeamPlace(matrix, shot.arrow || shot.speed > 0 ? 1.0f : 14.0f, (s_laser.count - 1) * 0.5f - (s_laser.left - 1), shot.object ? 3.1f : shot.arrow ? 0.3f : 0.6f, shot.arrow ? Laser::kArrowSpeed : shot.speed);
    Vec3 from, ahead;
    for (uint32_t i = 0; i < 3; ++i) {
        (&from.x)[i] = cemu::readFloat(matrix + i * 16 + 12);
        (&ahead.x)[i] = cemu::readFloat(matrix + i * 16 + 8);
    }
    if (shot.speed > 0) {
        cemu::writeVec3(out + kShotSpeed, throwAt(ahead, shot.speed, length(shotTarget(soon(eyePose())) - from), shot.drag) * Laser::kPerPicture);
        cemu::writeU32(out + kShotThrown, shot.object ? 2 : 1);
        cemu::writeU32(out + kShotPower, static_cast<uint32_t>(std::max(1, Laser::kDamage * s_laser.power / 100)));
        cemu::writeFloat(out + kShotGrowth, 1);
        cemu::writeFloat(out + kShotRange, Laser::kReach);
    }
    if (!shot.arrow) return;
    const uint32_t arrow = out + kShotNameSize;
    cemu::writeVec3(arrow + kArrowFrom, from);
    cemu::writeVec3(arrow + kArrowTo, from + ahead * 100);
    for (uint32_t at : { kArrowSpeed, kArrowAimSpeed, kArrowFallSpeed }) cemu::writeFloat(arrow + at, Laser::kArrowSpeed * Laser::kPerPicture);
    for (uint32_t at : { kArrowScale, kArrowPowerScale, kArrowCharge, kArrowLast }) cemu::writeFloat(arrow + at, 1);
    cemu::writeFloat(arrow + kArrowPower, static_cast<float>(Laser::kDamage * s_laser.power / 100));
    cemu::writeFloat(arrow + kArrowRange, Laser::kReach);
    cemu::writeU32(arrow + kArrowFlags, 0x00010100); // shot by Link
}

// The next object the game is asked to make. True when it has something to do
bool makeNext(PPCInterpreter* cpu, uint32_t block, uint32_t shotName) {
    const auto now = Clock::now();
    if (std::exchange(s_making, false)) {
        const uint32_t made = cemu::readU32(block + kBeamActor);
        cemu::writeU32(block + kBeamActor, 0);
        if (made != 0 || ++s_toMake.front().tries > 60) {
            const ToMake order = std::move(s_toMake.front());
            s_toMake.pop_front();
            logLine("Made %s: %08X", order.name.c_str(), made);
            if (order.done) order.done(made);
        }
    } else if (static Clock::time_point asked; !s_toMake.empty() && (s_toMake.front().tries == 0 || now - asked > std::chrono::milliseconds(15))) {
        asked = now;
        const ToMake& order = s_toMake.front();
        s_making = true;
        std::memset(cemu::memoryBase + shotName, 0, kShotRange + 4);
        std::memcpy(cemu::memoryBase + shotName, order.name.c_str(), std::min<size_t>(order.name.size(), kShotNameSize - 1));
        cemu::writeU32(shotName + kShotThrown, 2);
        writePlace(block + kBombMatrix, order.place);
        cpu->gpr[3] = kBombBeam;
        return true;
    }
    return false;
}

// The boomerangs, once per frame: where they are now, and who they hit. Those that are over leave.
void updateOrbit(float dt) {
    static uint32_t hits = 0;
    const bool flying = inFlight() && !s_follower.returning();
    std::erase_if(s_orbit.ones, [&](const Orbit::One& one) {
        if (!isListed(one.actor) || std::strncmp(gameString(cemu::readU32(one.actor + kActorName)), "Weapon_", 7) != 0) return true; // the game removed it
        if (flying && !one.over()) return false;
        s_toRemove.push_back(one.actor);
        return true;
    });
    if (s_orbit.ones.empty() || !flying) return;
    s_orbit.step(dt);
    const Vec3 drone = soon(s_drone.pose()).pos;
    const auto now = Clock::now();
    for (Orbit::One& one : s_orbit.ones) {
        const Placement before = std::exchange(one.place, s_orbit.placeOf(one, drone, boxOf(one.actor)));
        if (!std::exchange(one.placed, true) || length(before.pos - one.place.pos) > 8) continue;
        forEachEnemy([&](uint32_t actor, const char* name) {
            Hit hit;
            const Placement place = placementOf(actor);
            if (!(length(place.pos - drone) < 20) || s_rammed.contains(actor) || isCarried(actor) || !standing(actor)
                || !sweptHit(place, place, boxOf(actor), before.pos, one.place.pos, Orbit::kReach, dt, hit)) return;
            const Vec3 away = place.pos - drone;
            const int damage = std::max(1, kBoomerangDamage * s_settings.laserPower / 100);
            s_rammed[actor] = { damage, normalize(normalize({ away.x, 0, away.z }, { 0, 0, 1 }) + Vec3{ 0, 0.25f, 0 }), now };
            sounds().play(Cue::Ram, 0.35f);
            if (++hits < 400) logLine("A boomerang hits %.40s, damage %d", name, damage);
        });
    }
}

// r3 = block shared with the .asm, r4 = fpvShotName. Called again after every order, until the answer is 0.
Clock::time_point s_linkBombs; // Link's own handling of the bombs ran
void hook_FpvBombs(PPCInterpreter* cpu) {
    TIMED("Bombs");
    cpu->returnToCaller();
    const uint32_t block = cpu->gpr[3], shotName = cpu->gpr[4];
    cpu->gpr[3] = 0;
    std::scoped_lock lock(s_mutex);
    if (cemu::readU32(block - 0x10) != 0) s_linkBombs = Clock::now(); // who called: Link, or the camera for him
    if (const uint32_t made = cemu::readU32(block + kBombActor)) {
        BombSlot& bomb = s_bombs[cemu::readU32(block + kBombSlot) & 1];
        cemu::writeU32(block + kBombActor, 0);
        bomb.actor = bomb.out = made;
        bomb.tries = 0;
    }
    if (std::exchange(s_freeAsked, false)) {
        cpu->gpr[3] = kBombFree;
        return;
    }
    for (Thrown& object : s_thrown) {
        if (object.removed || !object.there() || !object.done()) continue;
        object.removed = true;
        cemu::writeU32(block + kBombBody, object.actor);
        cpu->gpr[3] = kBombRemove;
        return;
    }
    if (static Clock::time_point looked; (s_gearObject.actor != 0 || s_shadowObject.actor != 0) && Clock::now() - looked > std::chrono::milliseconds(10)) {
        looked = Clock::now();
        for (GearObject* one : { &s_gearObject, &s_shadowObject }) if (!one->there() || !isListed(one->actor)) one->actor = 0; // removed by the game: another place, another save
        if (s_gearObject.actor == 0 && s_shadowObject.actor == 0) s_gameGear.undress();
    }
    if (s_signThere && (s_lightning.charge() <= 0 || !inFlight())) {
        s_signThere = false;
        cpu->gpr[3] = kBombSignStop;
        return;
    }
    std::erase_if(s_spent, [](Spent& beam) {
        const auto now = Clock::now(), stopped = beam.moved;
        const auto age = now - beam.shot;
        if (beam.arrow && isListed(beam.actor) && std::strcmp(gameString(cemu::readU32(beam.actor + kActorName)), beam.name) == 0) { // those that a bow shoots in excess vanish too
            if (const Vec3 at = positionOf(beam.actor); length(at - beam.at) > 0.02f) beam.at = at, beam.moved = now;
            else if (age > std::chrono::milliseconds(400) && now - stopped > std::chrono::milliseconds(300)) {
                s_toRemove.push_back(beam.actor);
                return true;
            }
        }
        if (age < std::chrono::milliseconds(1500)) return false;
        if (!isListed(beam.actor) || std::strcmp(gameString(cemu::readU32(beam.actor + kActorName)), beam.name) != 0) return true; // gone by itself
        if (cemu::memoryBase[beam.actor + kActorState] == kActorAwake && age < std::chrono::seconds(8)) return false;
        s_toRemove.push_back(beam.actor);
        return true;
    });
    static size_t toPlace = 0; // of the boomerangs, in this frame
    if (static Clock::time_point moved; !s_orbit.ones.empty() && Clock::now() - moved > std::chrono::milliseconds(6)) {
        const auto now = Clock::now();
        updateOrbit(std::min(std::chrono::duration<float>(now - std::exchange(moved, now)).count(), 0.05f));
        toPlace = s_orbit.ones.size();
    }
    for (uint32_t i = 0; s_shared != 0 && i < Orbit::kMost; ++i) cemu::writeU32(s_shared + kSharedCircling + i * 4, i < s_orbit.ones.size() ? s_orbit.ones[i].actor : 0);
    while (!s_toRemove.empty()) {
        const uint32_t actor = s_toRemove.back();
        s_toRemove.pop_back();
        if (s_lifted.actor == actor) s_lifted = {};
        if (!isListed(actor)) continue;
        cemu::writeU32(block + kBombBody, actor);
        cpu->gpr[3] = kBombRemove;
        return;
    }
    updateWash();
    // The game makes one more of the objects that carry our shapes. True: it has to go on with this order.
    const auto makeOurs = [&](GearObject& object, bool wanted, Vec3 at, bool seen) {
        if (std::exchange(object.asked, false)) {
            if (const uint32_t made = cemu::readU32(block + kBeamActor)) {
                cemu::writeU32(block + kBeamActor, 0);
                object.actor = made;
                for (uint32_t limit : { kActorNearEnough, kActorFarthest }) cemu::writeFloat(made + limit, 1e8f); // it follows, wherever that is
                if (!seen) unseen(made);
            }
            return false;
        }
        if (object.actor != 0 || !wanted || Clock::now() - object.tried < std::chrono::milliseconds(500)) return false;
        object.asked = true;
        object.tried = Clock::now();
        std::memset(cemu::memoryBase + shotName, 0, kShotRange + 4);
        std::memcpy(cemu::memoryBase + shotName, GameGear::kActor, std::strlen(GameGear::kActor));
        cemu::writeU32(shotName + kShotThrown, 2);
        for (uint32_t i = 0; i < 12; ++i) cemu::writeFloat(block + kBombMatrix + i * 4, i % 5 == 0 ? 1.0f : i % 4 == 3 ? (&at.x)[i / 4] : 0.0f);
        cpu->gpr[3] = kBombBeam;
        return true;
    };
    if (!inFlight()) {
        if (playsScene() && !makeOurs(s_shadowObject, true, s_asked.body.pos, false)) makeNext(cpu, block, shotName);
        return;
    }
    s_bombsSeen = Clock::now();
    for (toPlace = std::min(toPlace, s_orbit.ones.size()); toPlace > 0;) {
        const Orbit::One& one = s_orbit.ones[--toPlace];
        const uint32_t body = objectBody(one.actor);
        if (body == 0 || !one.placed) continue;
        cemu::writeU32(body + kBodyIgnores, ~0u); // it goes through everything: who it hits is told by updateOrbit
        cemu::writeU32(block + kBombBody, body);
        cemu::writeVec3(block + kBombSpeed, {});
        writePlace(block + kBombMatrix, one.place);
        cpu->gpr[3] = kBombPlace;
        return;
    }
    keepApart();
    if (s_dug.actor != 0) {
        const float gap = length(linkPosition() - s_dug.at);
        if (gap > 2.8f || zoneAt(s_dug.at) == 1) s_dug.there = s_bombsSeen;
        const bool late = s_bombsSeen - s_dug.when > std::chrono::seconds(6);
        if (!isListed(s_dug.actor)) {
            s_dug.actor = 0;
        } else if (late || s_bombsSeen - s_dug.there > std::chrono::milliseconds(200)) { // the game has seen him there
            logLine("What was under the rock can come out, Link %.1f m away", gap);
            cemu::writeU32(block + kBombBody, std::exchange(s_dug.actor, 0));
            cpu->gpr[3] = kBombSignal;
            return;
        }
    }
    if (Loosened& it = s_loosened; it.actor != 0) {
        const bool in = cemu::readU32(it.body + kBodyFlags) & kBodyInWorld, late = s_bombsSeen - it.when > std::chrono::seconds(1);
        if (!isListed(it.actor)) {
            it = {};
        } else if (it.out ? !in : !isFixed(it.body)) {
            cemu::writeU32(block + kBombBody, it.body);
            cpu->gpr[3] = it.out ? kBombBack : kBombOut;
            if (it.out) it = {};
            else it.out = true;
            return;
        } else if (late) {
            it = {};
        }
    }
    if (static Clock::time_point moved; s_loosened.actor == 0 && s_carried.actor != 0 && s_carried.object && s_bombsSeen - moved > std::chrono::milliseconds(6)) { // once per frame
        moved = s_bombsSeen;
        if (const uint32_t body = objectBody(s_carried.actor); body != 0 && s_carried.pull) {
            const Vec3 at = placementOf(s_carried.actor).toWorld(s_carried.grip), way = s_drone.pose().pos + s_drone.velocity() * 0.1f - at;
            const float far_ = std::hypot(way.x, way.z);
            Solid solid;
            if (far_ > 0.15f && readSolid(body, solid)) {
                const Vec3 blow = pushImpulse(solid, at, Vec3{ way.x, 0, way.z } * (1 / far_), std::min(far_ * 4, 5.0f));
                if (isFinite(blow) && length(blow) > 0) return pushBody(cpu, block, body, at, blow);
            }
        } else if (body != 0 && inGround(s_carried.actor, body) && !std::exchange(s_carried.loosened, true)) {
            const char* name = gameString(cemu::readU32(s_carried.actor + kActorName));
            logLine("The beam pulls %.40s out of its place", name);
            if (std::strstr(name, "LiftRock") != nullptr && hides(s_carried.actor)) s_dug = { s_carried.actor, positionOf(s_carried.actor), s_bombsSeen, s_bombsSeen };
            s_loosened = { s_carried.actor, body, false, s_bombsSeen };
            if (std::strncmp(name, "Weapon_", 7) == 0) cemu::writeU32(body + kBodyIgnores, kIgnoresRagdolls);
            cemu::writeU32(block + kBombBody, body);
            cpu->gpr[3] = kBombLoosen;
            return;
        } else if (body != 0) {
            Vec3 speed = (s_carried.to - feetOf(s_carried.actor)) * 11 + s_drone.velocity();
            if (const float fast = length(speed); fast > 90) speed = speed * (90 / fast);
            cemu::writeU32(block + kBombBody, body);
            cemu::writeVec3(block + kBombSpeed, speed);
            cpu->gpr[3] = kBombThrow;
            return;
        }
    }
    if (s_carried.dropped != 0 && s_carried.object && std::exchange(s_carried.push, false) && isListed(s_carried.dropped)) {
        if (const uint32_t body = objectBody(s_carried.dropped)) {
            cemu::writeU32(block + kBombBody, body);
            cemu::writeVec3(block + kBombSpeed, s_carried.speed);
            cpu->gpr[3] = kBombThrow;
            return;
        }
    }
    if (const uint32_t falls = s_flung != 0 ? s_flung : s_carried.object || s_carried.link ? 0 : s_carried.actor; falls != 0 && s_bombsSeen - s_carried.played > std::chrono::milliseconds(120)) {
        s_carried.played = s_bombsSeen; // its own thoughts may have started something else
        std::memset(cemu::memoryBase + shotName, 0, kShotNameSize);
        std::memcpy(cemu::memoryBase + shotName, "Fall", 4);
        cemu::writeU32(block + kBombBody, falls);
        cpu->gpr[3] = kBombPlay;
        return;
    }
    if (static Clock::time_point moved; s_runes.held != 0 && s_bombsSeen - moved > std::chrono::milliseconds(6)) { // once per frame
        moved = s_bombsSeen;
        if (const uint32_t body = isListed(s_runes.held) ? objectBody(s_runes.held) : 0) {
            cemu::writeU32(block + kBombBody, body);
            cemu::writeVec3(block + kBombSpeed, s_runes.speed);
            cpu->gpr[3] = kBombThrow;
            return;
        }
    }
    if (const Shove shove = std::exchange(s_shove, {}); shove.body != 0) {
        if (const Vec3 blow = shoveNow(shove); length(blow) > 0) return pushBody(cpu, block, shove.body, shove.at, blow);
    }
    if (const uint32_t order = std::exchange(s_runes.order, 0); order != 0 && isListed(s_runes.stopped)) {
        cemu::writeU32(block + kBombBody, s_runes.stopped);
        cemu::writeU32(block + kBombSpeed, order);
        cpu->gpr[3] = kBombStasis;
        return;
    }
    if (std::exchange(s_strikeAsked, false)) {
        cemu::writeVec3(block + kBombSpeed, s_strikeAt);
        cpu->gpr[3] = kBombLightning;
        return;
    }
    if (static Clock::time_point moved; s_lightning.charge() > 0 && s_bombsSeen - moved > std::chrono::milliseconds(10)) { // once per frame
        moved = s_bombsSeen;
        const DronePose place = soon(s_drone.pose());
        const Vec3 rows[3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        const float at[3] = { place.pos.x, place.pos.y, place.pos.z };
        for (uint32_t i = 0; i < 3; ++i) {
            cemu::writeVec3(block + kBombMatrix + i * 16, rows[i]);
            cemu::writeFloat(block + kBombMatrix + i * 16 + 12, at[i]);
        }
        static Clock::time_point sparks;
        const bool started = !std::exchange(s_signThere, true), again = std::chrono::duration<float>(moved - sparks).count() > s_lightning.untilSparks();
        if (started || again) sparks = moved;
        cpu->gpr[3] = started ? kBombSign : again ? kBombSparks : kBombSignMove;
        return;
    }
    holdBeamTail(beamStart(soon(s_drone.pose()), soon(eyePose())));
    if (makeOurs(s_gearObject, !s_follower.returning() && !linkHidden(), linkPosition(), true)) return;
    if (makeOurs(s_shadowObject, !s_follower.returning(), s_drone.pose().pos, false)) return;
    if (makeNext(cpu, block, shotName)) return;
    if (const uint32_t made = cemu::readU32(block + kBeamActor)) {
        cemu::writeU32(block + kBeamActor, 0);
        const bool first = s_laser.left == s_laser.count;
        s_laser.beams[--s_laser.left % Laser::kMostAtOnce] = made;
        s_laser.tries = 0;
        if (s_laser.left <= 0) {
            s_laser.ready = false;
            s_laser.charge = 0;
            s_laser.cooling = 1;
        }
        s_laser.shot = s_bombsSeen;
        // It would vanish in the air 150 m away from Link, who may be much further from the drone already.
        const float limit = length(s_drone.pose().pos - linkPosition()) + Laser::kReach + 100;
        for (uint32_t at : { kActorNearEnough, kActorFarthest }) cemu::writeFloat(made + at, limit * limit);
        s_shots[s_nextShot++ % std::size(s_shots)] = { made, s_laser.actor, s_laser.arrow || s_laser.object, s_laser.thrown ? 100 : s_laser.power }; // what is thrown was told its power
        if (s_laser.orbit) s_orbit.add(made, s_drone.pose().fwd);
        if (!s_laser.object) s_spent.push_back({ made, s_laser.actor, s_bombsSeen, s_laser.arrow });
        for (Thrown& object : s_thrown) if (object.actor == made) object = {}; // an old one was there
        static int volley = 0;
        if (first) ++volley;
        if (s_laser.object && !s_laser.orbit) {
            Thrown& object = s_thrown[s_nextThrown++ % std::size(s_thrown)];
            object = { made, s_laser.actor, s_bombsSeen };
            object.volley = volley;
            keepApart();
        }
        if (first) sounds().play(s_laser.light ? Cue::BombRelease : Cue::LaserShot);
        logLine("Laser %s %08X shot at %.1f m, %d more", s_laser.actor, made, s_laser.distance, s_laser.left);
        if (s_laser.left > 0) { // the others at once
            writeShot(shotName, block + kBombMatrix);
            cpu->gpr[3] = s_laser.arrow ? kBombArrow : kBombBeam;
            return;
        }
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
                s_laser.left = 0;
            } else {
                if (s_laser.left <= 0) s_laser.left = s_laser.count = shotNow().orbit ? 1 : s_settings.volley;
                writeShot(shotName, block + kBombMatrix);
                cpu->gpr[3] = s_laser.arrow ? kBombArrow : kBombBeam;
                return;
            }
        }
    }
    if (static Clock::time_point asked; s_bombsSeen - asked > std::chrono::milliseconds(10)) { // once per frame
        asked = s_bombsSeen;
        if (s_gameSounds.next()) {
            cpu->gpr[3] = kBombRead;
            return;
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
    TIMED("Ram");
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

// r3 = the air rising above a fire
void hook_FpvUpdraft(PPCInterpreter* cpu) {
    TIMED("Updraft");
    cpu->returnToCaller();
    const uint32_t object = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    if (!cemu::isHeapPointer(object) || cemu::memoryBase[object + kFireOn] == 0) return;
    // Its power is 20 for burning grass
    const Updraft air{ cemu::readVec3(object + kFireBase), { 0, 1, 0 }, cemu::readFloat(object + kFireRadius), cemu::readFloat(object + kFireHeight),
        std::clamp(cemu::readFloat(object + kFirePower) * 0.5f, 0.0f, 20.0f) };
    if (isFinite(air.base) && air.radius > 0 && air.radius < 100) s_fires[object] = { air, Clock::now() };
}

// Someone was just hurt. r3 = the attack, r4 = where the damage is, r5 = its damage manager. Answer: 1 = forget it.
void hook_FpvDamage(PPCInterpreter* cpu) {
    TIMED("Damage");
    cpu->returnToCaller();
    const uint32_t attack = cpu->gpr[3], out = cpu->gpr[4], manager = cpu->gpr[5];
    cpu->gpr[3] = 0;
    std::scoped_lock lock(s_mutex);
    const uint32_t victim = cemu::readU32(manager + kDamageActor);
    const uint32_t data = cemu::isHeapPointer(attack) ? cemu::readU32(attack + kAttackBy) : 0;
    const uint32_t by = cemu::isHeapPointer(data) && cemu::readU32(data + kProcLinkDataId) == cemu::readU32(attack + kAttackBy + kProcLinkId) ? cemu::readU32(data + kProcLinkDataActor) : 0;
    const char* name = cemu::isHeapPointer(by) ? gameString(cemu::readU32(by + kActorName)) : "?";
    const int before = static_cast<int>(cemu::readU32(out));
    int after = before;
    bool ours = false;
    if (before > 0 && by != 0) {
        const auto shot = std::find_if(std::begin(s_shots), std::end(s_shots), [&](const Shot& s) { return s.actor == by && std::strcmp(s.name, name) == 0; });
        if (shot != std::end(s_shots)) {
            ours = true;
            after = (shot->ownDamage ? Laser::kDamage : before) * shot->power / 100;
        } else if (std::strncmp(name, "RemoteBomb", 10) == 0 && (by == s_bombs[0].out || by == s_bombs[1].out)) {
            ours = true;
            after = before * s_settings.bombPower / 100;
        }
        after = std::max(1, after);
        if (after != before) cemu::writeU32(out, static_cast<uint32_t>(after));
    }
    if (ours && victim == s_player && inFlight()) {
        cpu->gpr[3] = 1;
        return;
    }
    if (ours) logLine("%.40s takes %d from %.40s (%d in the game)", cemu::isHeapPointer(victim) ? gameString(cemu::readU32(victim + kActorName)) : "?", after, name, before);
}

// For automatic tests: with BOTWFPV_TEST_PAD set, buttons and sticks come from that text file. Its top bit is F7, the next one F8.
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
    bool unplugged = false; // the file says "-": the real pad is used
    std::FILE* file = _wfsopen(path.c_str(), L"r", _SH_DENYNO);
    if (file) {
        uint32_t h;
        float s[4];
        if (fscanf_s(file, "%x %f %f %f %f", &h, &s[0], &s[1], &s[2], &s[3]) == 5) {
            hold = h;
            std::copy(s, s + 4, sticks);
        } else {
            std::rewind(file);
            unplugged = std::fgetc(file) == '-';
        }
        std::fclose(file);
    }
    if (unplugged) return;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t sample = samples + i * kPadSize;
        cemu::writeU32(sample + kPadHold, hold);
        cemu::writeU32(sample + kPadPressed, i == count - 1 ? hold & ~before : 0);
        cemu::writeU32(sample + kPadReleased, i == count - 1 ? before & ~hold : 0);
        for (uint32_t k = 0; k < 4; ++k) cemu::writeFloat(sample + kPadLeft + k * 4, sticks[k]);
    }
    s_launchAsked = s_launchAsked || (hold & ~before) >> 31;
    s_switchAsked = s_switchAsked || ((hold & ~before) >> 30 & 1) != 0;
    before = hold;
}

// The game just read a pad: r3 = number of samples, r30 = samples, newest first. During a flight or
// with the menu open, the game is told nothing is touched.
void hook_FpvPad(PPCInterpreter* cpu) {
    TIMED("Pad");
    cpu->returnToCaller();
    const uint32_t samples = cpu->gpr[30];
    const uint32_t count = cpu->gpr[3];
    static uint32_t lastDevice = 0; // four pads are read one after the other, only report real ones
    if (count - 1 < 16 && cemu::readU32(samples + kPadError) == 0 && cemu::memoryBase[samples + kPadDevice] != lastDevice) {
        lastDevice = cemu::memoryBase[samples + kPadDevice];
        logLine("Pad found, type %u%s", lastDevice, lastDevice == kPadDevicePro ? "" : " (only the Wii U Pro Controller can fly)");
    }
    std::scoped_lock lock(s_mutex);
    if (count == 0 || count > 16 || cemu::readU32(samples + kPadError) != 0
        || cemu::memoryBase[samples + kPadDevice] != kPadDevicePro) {
        if (Clock::now() - s_padTime > std::chrono::milliseconds(250)) flyAhead(); // no pad: a radio, or the keyboard
        return;
    }
    const struct After { ~After() { flyAhead(); } } after;
    const auto now = Clock::now();
    injectTestPad(samples, count);
    if (s_flying && s_shared != 0 && now - s_lastTick > std::chrono::milliseconds(150) && (s_rideAt != Clock::time_point{} || (mounted() && !activeEvent()))) {
        s_rideAt = {}; // on its back, the game leaves the steps where the drone flies: the player rides. A scene can put him there too
        notice(L"Riding", { (keyName(s_settings.controls.key[RadioMap::Launch]) + L": take off again").c_str() }, 4);
        endFlight("Riding", true);
        s_rode = true;
        s_turnLink = false;
        s_behindUntil = {};
        for (const uint32_t at : { kSharedBlockEvents, kSharedAimActor, kSharedInteract, kSharedInReach }) cemu::writeU32(s_shared + at, 0);
        cemu::writeU32(s_shared + kSharedProtectLink, keepsLife() ? 2 : 0);
        keepAwake(0);
    }
    const uint32_t hold = cemu::readU32(samples + kPadHold);
    const bool flying = inFlight() && !s_gameMenu; // in the map, the pad is the game's
    const double clock = seconds();
    if (activeEvent() != nullptr || s_gameMenu || s_menu.open() || now - s_lastTick > std::chrono::milliseconds(300)) {
        s_landing.busy(clock);
        s_padPressed = 0;
    }
    uint32_t newKeys = s_padCaptured ? hold & ~s_padHold : 0;
    s_padRaw = { cemu::readFloat(samples + kPadLeft + 4), cemu::readFloat(samples + kPadLeft),
        cemu::readFloat(samples + kPadRight + 4), cemu::readFloat(samples + kPadRight) };
    s_padSeen = now;
    s_menu.sample(s_padRaw);
    if (s_menu.choosing()) {
        if (newKeys & kPadPlus) s_menu.key(Menu::Key::Back);
        for (uint32_t button = 1; button != 0; button <<= 1) {
            if (newKeys & button) s_menu.padButton(button);
        }
    } else if (s_menu.open()) {
        const std::pair<uint32_t, Menu::Key> keys[] = { { kPadUp, Menu::Key::Up }, { kPadDown, Menu::Key::Down },
            { kPadLeftKey, Menu::Key::Left }, { kPadRightKey, Menu::Key::Right }, { kPadA, Menu::Key::Accept },
            { kPadB, Menu::Key::Back }, { kPadX, Menu::Key::Clear }, { kPadPlus, Menu::Key::Toggle } };
        for (const auto& [button, key] : keys) {
            if (newKeys & button) s_menu.key(key);
        }
    } else if (flying && (newKeys & kPadPlus)) {
        s_menu.key(Menu::Key::Toggle);
    } else if (flying) {
        s_padSticks = s_settings.sticks.apply(s_padRaw);
        if (s_settings.model != Model::Cinewhoop) s_secret.forget();
        else {
            const int tilt = s_settings.cameraTilt;
            newKeys &= ~s_secret.take(newKeys & ~kPadStickDirections, std::chrono::duration<float>(now.time_since_epoch()).count());
            if (s_secret.begins() && newKeys != 0) s_tiltBefore = tilt;
            if (s_secret.done()) {
                s_mada = !s_mada;
                s_madaAt = now;
                s_settings.cameraTilt = s_tiltBefore; // the code moved it
                saveSettings();
                sounds().play(Cue::Secret);
            }
        }
        if ((newKeys & kPadB) != 0 && holdsFood()) { // the game says so on the screen
            s_putAway = now + std::chrono::milliseconds(120);
            newKeys &= ~kPadB;
        }
        if ((newKeys & kPadA) != 0 && (prompted() || (s_isUseful && (s_inReach == 0 || rideable(s_usefulActor)) && canInteract()))) { // for the game
            s_errand.asked = true;
            s_padPressed |= newKeys & ~kPadA;
        } else {
            s_padPressed |= newKeys;
        }
        s_padTime = now;
        if (padPressed(newKeys, RadioMap::Launch) && !s_landing.lets(clock)) {
            s_padPressed &= ~s_settings.controls.pad[RadioMap::Launch];
            logLine("The landing button was still for the game");
        }
    }
    if (s_launchAsked && now - s_lastTick > std::chrono::seconds(1) && mounted()) {
        s_launchAsked = false;
        s_getOff = now + std::chrono::seconds(4);
    }
    if (now < s_getOff) { // once to put the bow away, once to get off
        static bool given = false;
        const bool give = mounted() && !activeEvent() && (s_getOff - now) % std::chrono::milliseconds(700) < std::chrono::milliseconds(120);
        for (uint32_t i = 0; give && i < count; ++i) cemu::writeU32(samples + i * kPadSize + kPadHold, kPadB);
        if (give != given) cemu::writeU32(samples + (count - 1) * kPadSize + (give ? kPadPressed : kPadReleased), kPadB);
        given = give;
        if (!mounted() && now - s_lastTick < std::chrono::milliseconds(100)) {
            s_getOff = {};
            s_launchAsked = true;
        }
    }
    s_padHold = hold;
    // After landing, wait until the buttons are released or the game would react to them.
    s_padCaptured = flying || s_menu.open() || now < s_behindUntil || (s_padCaptured && (hold & ~kPadStickDirections) != 0);
    if (s_padCaptured) {
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t sample = samples + i * kPadSize;
            std::memset(cemu::memoryBase + sample + kPadHold, 0, kPadRight + 8 - kPadHold);
        }
    }
    if (float x, y; flying && perchStick(x, y)) {
        for (uint32_t i = 0; i < count; ++i) {
            cemu::writeFloat(samples + i * kPadSize + kPadLeft, x);
            cemu::writeFloat(samples + i * kPadSize + kPadLeft + 4, y);
        }
    }
    { // the buttons that the mod presses for the player
        static uint32_t given = 0;
        const uint32_t give = s_flying && now < s_mapUntil ? s_mapButton : flying && now < s_interactUntil ? kPadA : flying && now < s_putAway ? kPadB : !flying && now < s_behindUntil && now > s_behindUntil - kBehindTime ? kPadZL : 0;
        if (give != 0) {
            for (uint32_t i = 0; i < count; ++i) cemu::writeU32(samples + i * kPadSize + kPadHold, give);
            if (given != give) cemu::writeU32(samples + (count - 1) * kPadSize + kPadPressed, give);
        } else if (given != 0) {
            cemu::writeU32(samples + (count - 1) * kPadSize + kPadReleased, given);
        }
        given = give;
    }
}

// Would it go to Link? The others only look, or run away.
bool canHunt(const char* name) {
    return isFoe(name) || std::strncmp(name, "Animal_Bear", 11) == 0 || std::strncmp(name, "Animal_Wolf", 11) == 0;
}

// An actor may be about to notice something. r3 = its awareness, r4 = sense, r5 = position, r6 = what,
// r7 = its transform. r11 = room for a position and a transform. Returns 1 in r12 when nothing is noticed.
void hook_FpvSense(PPCInterpreter* cpu) {
    TIMED("Sense");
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
    const uint32_t actor = cemu::readU32(cpu->gpr[3] + kAwarenessActor);
    const char* name = cemu::isHeapPointer(actor) ? gameString(cemu::readU32(actor + kActorName)) : "?";
    const bool noticed = !s_follower.returning()
        && ((s_settings.interactions && isBoss(name)) // a fight needs two
            || s_settings.enemies == Enemies::Attack || (s_settings.enemies == Enemies::Curious && cpu->gpr[4] == kSenseSound));
    static Clock::time_point lastLog[2][4], lastHunt;
    const auto now = Clock::now();
    if (isBoss(name)) s_bossTime = now;
    if (noticed && canHunt(name) && !stillBuried(actor, name)) {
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
    TIMED("SenseEye");
    cpu->returnToCaller();
    std::scoped_lock lock(s_mutex);
    if (s_flying && linksToPlayer(cpu->gpr[26] + kSensedActorLink)) {
        cemu::writeVec3(cpu->gpr[1] + 8, s_shown.pos);
        if (cemu::readU32(cpu->gpr[25] + kSensorType) == kHearingSensor) { // the propellers, not Link's feet
            cpu->fpr[31].fp0 = kDroneNoise;
        }
    }
}

// Time stands still when the player asked for it, but not during a scene of the story.
void lockTime() {
    const uint32_t world = cemu::readU32(kWorldMgrInstance), time = cemu::isHeapPointer(world) ? cemu::readU32(world + kWorldTimeMgr) : 0;
    if (!cemu::isHeapPointer(time)) return;
    const float now = cemu::readFloat(time + kTimeOfDay);
    s_menu.timeNow = now >= 0 && now < 360 ? static_cast<int>(now * 4) : -1;
    if (s_settings.time >= 0 && s_menu.timeNow >= 0 && !activeEvent()) cemu::writeFloat(time + kTimeOfDay, (s_settings.time + 0.5f) / 4);
}

// The game just chose the weather: r26 = its choice, r30 = weather manager
void hook_FpvWeather(PPCInterpreter* cpu) {
    TIMED("Weather");
    cpu->returnToCaller();
    cpu->gpr[0] = cemu::memoryBase[cpu->gpr[30] + kWeatherCurrent]; // replaced instruction
    std::scoped_lock lock(s_mutex);
    lockTime();
    s_menu.weatherNow = cpu->gpr[0] <= 8 ? static_cast<int>(cpu->gpr[0]) : -1;
    if (s_settings.weather >= 0) {
        cpu->gpr[26] = static_cast<uint32_t>(s_settings.weather);
    }
    static uint32_t last = 0xFF;
    if (cpu->gpr[0] != last) {
        last = cpu->gpr[0];
        logLine("Weather is now %u, player's choice %d", last, s_settings.weather);
    }
}

void castFrom(uint32_t scratch, Vec3 from, Vec3 delta) {
    cemu::writeVec3(scratch + kRayFrom, from);
    cemu::writeVec3(scratch + kRayDelta, delta);
    cemu::writeVec3(scratch + kRayHit, from + delta);
}

// r3 = scratch, r4 = whether the ray hit
void hook_FpvRayResult(PPCInterpreter* cpu) {
    TIMED("RayResult");
    cpu->returnToCaller();
    const uint32_t scratch = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    bool hit = (cpu->gpr[4] & 0xFF) != 0;
    const Vec3 hitPos = cemu::readVec3(scratch + kRayHit);
    // The bombs it dropped don't stop the drone: look again from just behind. The laser does hit them.
    // With collisions with the ground only, nothing else stops it, nor the camera behind it.
    static int again = 0;
    static float under = 0; // m left to find the water under what floats on it, 0 = not looking for it
    if (under > 0) {
        const uint32_t collidable = hit ? cemu::readU32(scratch + kRayHitCollidable) : 0;
        const uint32_t layer = cemu::isHeapPointer(collidable) ? cemu::readU32(collidable + kCollidableFilter) & 0x1F : 31;
        s_runes.wet = layer == kWaterLayer;
        s_runes.water = hitPos;
        const Vec3 from = cemu::readVec3(scratch + kRayFrom), ahead = normalize(cemu::readVec3(scratch + kRayDelta));
        under -= length(hitPos - from) + 0.02f;
        if (layer >= kWaterLayer || under <= 0) {
            under = 0;
            cpu->gpr[3] = advance(scratch);
            return;
        }
        castFrom(scratch, hitPos + ahead * 0.02f, ahead * under);
        cpu->gpr[3] = kCastRay;
        return;
    }
    const bool through = s_settings.onlyGround && (s_rayOwner == RayOwner::Drone || s_rayOwner == RayOwner::Camera);
    if (hit && s_rayOwner != RayOwner::Aim && s_rayOwner != RayOwner::Link && again < (through ? 40 : 8)
        && ((through && hitOtherThanGround(scratch)) || hitOwnBomb(scratch))) {
        const Vec3 from = cemu::readVec3(scratch + kRayFrom), delta = cemu::readVec3(scratch + kRayDelta);
        const Vec3 next = hitPos + normalize(delta) * 0.02f, rest = from + delta - next;
        if (dot(rest, delta) > 0) {
            ++again;
            castFrom(scratch, next, rest);
            cpu->gpr[3] = kCastRay;
            return;
        }
        hit = false;
    }
    again = 0;
    if (hit && s_rayOwner == RayOwner::Drone) {
        const uint32_t body = bodyHit(scratch);
        if (s_shove.body == 0) s_shove = { body, hitPos, s_drone.velocity() };
        if (std::none_of(s_touched.begin(), s_touched.end(), [&](const Touched& t) { return t.body == body; })) {
            s_touched.push_back({ body, cemu::isHeapPointer(cemu::readU32(scratch + kRayHitCollidable)) ? cemu::readU32(cemu::readU32(scratch + kRayHitCollidable) + 0x1C) : 0 });
        }
    }
    switch (s_rayOwner) {
        case RayOwner::Drone: s_drone.rayResult(hit, hitPos); break;
        case RayOwner::Air: s_airflow.rayResult(hit, hitPos); break;
        case RayOwner::Camera:
            s_chase.rayResult(hit, hitPos);
            publish();
            break;
        case RayOwner::Link: s_follower.rayResult(hit && !noFooting(hitPos), hitPos); break;
        case RayOwner::Wall:
            s_perch.seen(hit, hitPos, s_perch.from(s_useful));
            if (s_perch.looks()) break;
            if (s_perch.onWall()) logLine("Link climbs a wall %.1f m away, at %.1f %.1f %.1f", s_perch.wallAway, s_perch.wall.x, s_perch.wall.y, s_perch.wall.z);
            else s_perch.lower();
            break;
        case RayOwner::Aim: {
            const uint32_t collidable = hit ? cemu::readU32(scratch + kRayHitCollidable) : 0;
            s_laser.distance = hit ? length(hitPos - s_drone.cameraPose().pos) : -1;
            s_laser.at = hitPos;
            s_laser.layer = cemu::isHeapPointer(collidable) ? cemu::readU32(collidable + kCollidableFilter) & 0x1F : 0;
            s_laser.body = hit ? bodyHit(scratch) : 0;
            s_runes.wet = s_laser.layer == kWaterLayer;
            s_runes.water = hitPos;
            // A chest, a raft... may float there: like Link's, the ice goes under it. Our own blocks are to be broken.
            if (s_rune.rune == Rune::Cryonis && hit && s_laser.layer < kWaterLayer) {
                constexpr float kUnder = 4;
                under = kUnder;
                const Vec3 ahead = normalize(cemu::readVec3(scratch + kRayDelta));
                castFrom(scratch, hitPos + ahead * 0.02f, ahead * under);
                cpu->gpr[3] = kCastRay;
                return;
            }
            break;
        }
        case RayOwner::Flung:
            s_flungAt.step(hit, hitPos, s_dt);
            s_flungMoves = true;
            break;
        case RayOwner::Sight:
            s_sight.tell(s_looked.actor, !hit || length(hitPos - s_looked.to) < s_looked.size || ownsBody(s_looked.actor, bodyHit(scratch)), seconds());
            break;
        case RayOwner::Lock: lockSeen(!hit || length(hitPos - s_locked.to) < (isDarkBeast(s_locked.asked) ? 10.0f : sizeOf(s_locked.asked) + 1.5f) || (s_runes.held != 0 && ownsBody(s_runes.held, bodyHit(scratch)))); break;
    }
    cpu->gpr[3] = advance(scratch);
}

// r3 = transform of Link's physics body (3x4), changed to put his feet at s_linkTarget
void hook_FpvLinkTransform(PPCInterpreter* cpu) {
    TIMED("LinkTransform");
    cpu->returnToCaller();
    const uint32_t transform = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    const uint32_t moved = cemu::readU32(transform + kMoved);
    const Vec3 link = positionOf(moved);
    const Vec3 body{ cemu::readFloat(transform + 12), cemu::readFloat(transform + 28), cemu::readFloat(transform + 44) };
    if (s_settings.interactions && moved == s_player && !s_follower.returning()) { // he looks where the drone does
        const Vec3 ahead = s_linkAhead, side = cross({ 0, 1, 0 }, ahead);
        const Vec3 rows[3] = { { side.x, 0, ahead.x }, { side.y, 1, ahead.y }, { side.z, 0, ahead.z } };
        for (uint32_t i = 0; i < 3; ++i) cemu::writeVec3(transform + i * 16, rows[i]);
    }
    // The body's origin may not be at his feet. A large difference only means he's still moving.
    Vec3 offset = body - link;
    if (!isFinite(offset) || length(offset) > 3.0f || s_follower.returning()) {
        offset = {};
    }
    const Vec3 pos = s_linkTarget + offset;
    cemu::writeFloat(transform + 12, pos.x);
    cemu::writeFloat(transform + 28, pos.y);
    cemu::writeFloat(transform + 44, pos.z);
    if (s_follower.returning() || moved == s_carried.actor) {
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

// Some scenes keep the place of the next one, like at the end of a shrine: until that one is played, the game starts nothing else.
bool sceneAwaited() {
    constexpr uint32_t kAwaitedName = 0x176AC;
    const uint32_t manager = cemu::readU32(kEventMgrInstance), name = cemu::isHeapPointer(manager) ? cemu::readU32(manager + kAwaitedName) : 0;
    return cemu::isHeapPointer(name) && cemu::memoryBase[name] != 0;
}
// An event (dialogue, cutscene...) is about to start while the drone flies. r29 = its description.
// Returns 1 in r3 to refuse it, the way the game does when it is busy.
void hook_FpvEventGate(PPCInterpreter* cpu) {
    TIMED("EventGate");
    cpu->returnToCaller();
    const uint32_t info = cpu->gpr[29];
    std::scoped_lock lock(s_mutex);
    // No recent tick: Link isn't being played (loading, title screen), leave the game alone.
    const auto now = Clock::now();
    if (s_flying && !s_settings.interactions && now - s_mapSeen < std::chrono::seconds(1)) s_travelUntil = now + std::chrono::seconds(60);
    const bool awaited = sceneAwaited();
    if (awaited && s_flying && !s_settings.interactions) s_travelUntil = now + std::chrono::seconds(60);
    const bool block = !s_settings.interactions && !awaited && !(s_flying && travels()) && (inFlight() || now - s_lastTick < std::chrono::seconds(1));
    cpu->gpr[3] = block ? 1 : 0;
    static Clock::time_point lastLog;
    if (now - lastLog > std::chrono::seconds(20)) { // the game keeps trying
        lastLog = now;
        const uint32_t flow = cemu::readU32(info + kStartedFlow);
        logLine("Event %s: %.60s", block ? "refused" : "allowed", flow != 0 ? gameString(cemu::readU32(flow + kStartedName)) : "?");
    }
}

// The game offers an action. r3 = the screen of the prompts, r4 = which one. Both are kept.
void hook_FpvPrompt(PPCInterpreter* cpu) {
    TIMED("Prompt");
    cpu->returnToCaller();
    std::scoped_lock lock(s_mutex);
    const auto now = Clock::now();
    uint32_t& last = s_offer;
    if (cpu->gpr[4] != last || now - s_prompted > std::chrono::seconds(1)) {
        last = cpu->gpr[4];
        logLine("The game offers action %u", last);
    }
    s_prompted = now;
}

// Once he has landed, Yunobo jumps back to his cannon. r3 = him, r4 = where to. The one the drone threw has none, and
// would leave for the middle of the map: he jumps a little further away from the drone, and disappears there.
void hook_FpvJumpBack(PPCInterpreter* cpu) {
    TIMED("JumpBack");
    cpu->returnToCaller();
    const uint32_t actor = cpu->gpr[3], target = cpu->gpr[4];
    std::scoped_lock lock(s_mutex);
    const auto object = std::find_if(std::begin(s_thrown), std::end(s_thrown), [&](const Thrown& o) { return o.actor == actor && o.there(); });
    if (object == std::end(s_thrown)) return;
    const Vec3 from = positionOf(actor);
    object->jump = Clock::now();
    object->ground = from.y;
    Vec3 away = from - s_drone.pose().pos;
    away.y = 0;
    const float gap = length(away);
    cemu::writeVec3(target, from + (gap > 0.1f ? away * (6 / gap) : Vec3{ 6, 0, 0 }));
}

// r3 = an actor. Answer: 1 = the drone threw it
void hook_FpvIsThrown(PPCInterpreter* cpu) {
    TIMED("IsThrown");
    cpu->returnToCaller();
    const uint32_t actor = cpu->gpr[3];
    std::scoped_lock lock(s_mutex);
    cpu->gpr[3] = std::any_of(std::begin(s_thrown), std::end(s_thrown), [&](const Thrown& o) { return o.actor == actor && o.there(); }) ? 1 : 0;
}

// The game is short of memory (r3 = its files, r4 = its actors, r5 = its physics) and would play a blood moon at any hour, to hide that it loads
// everything again. It says so at every picture. The files it keeps in case they are needed again are forgotten instead.
void hook_FpvPanic(PPCInterpreter* cpu) {
    TIMED("Panic");
    cpu->returnToCaller();
    const uint32_t files = cpu->gpr[3], actors = cpu->gpr[4], physics = cpu->gpr[5];
    std::scoped_lock lock(s_mutex);
    static Clock::time_point freed, seen;
    static bool told = false;
    const auto now = Clock::now();
    if (now - std::exchange(seen, now) > std::chrono::seconds(10)) logLine("The game is short of memory (%s%s%s)", files ? "files " : "", actors ? "actors " : "", physics ? "physics " : "");
    if (now - freed > std::chrono::seconds(5)) {
        freed = now;
        s_freeAsked = true;
    }
    if (!cemu::extendedMemory() && !std::exchange(told, true)) {
        notice(L"The game is short of memory", { L"Things may appear late. To give it more:", L"in Cemu, Options > Graphic packs, tick \"Extended Memory\"", L"(Breath of the Wild > Mods), then restart the game." }, 10);
    }
}

// Something is about to burn, or to attract lightning. r3 = what the game's chemistry knows about it.
// Answer: 1 = it is Link, or he carries it.
void hook_FpvShelter(PPCInterpreter* cpu) {
    TIMED("Shelter");
    cpu->returnToCaller();
    const uint32_t object = cpu->gpr[3];
    cpu->gpr[3] = 0;
    if (!cemu::isHeapPointer(object)) return;
    const uint32_t owner = cemu::readU32(object + kChemicalOwner);
    if (!cemu::isHeapPointer(owner)) return;
    std::scoped_lock lock(s_mutex);
    cpu->gpr[3] = belongsToLink(cemu::readU32(owner + kChemicalOwnerActor), false) ? 1 : 0;
}

// One of our two objects: its model and its bones, 0 if it isn't there
struct OurModel { uint32_t unit = 0, skeleton = 0; };
OurModel modelOf(const GearObject& object) {
    if (!object.there()) return {};
    const uint32_t unit = unitOf(object.actor), skeleton = follow(unit + kUnitSkeleton);
    return cemu::isHeapPointer(follow(skeleton)) ? OurModel{ unit, skeleton } : OurModel{};
}
void moveOurs(const GearObject& object, uint32_t skeleton, Vec3 at, const GameGear::Places& places) {
    GameGear::place(skeleton, at, places);
    for (uint32_t i = 0; i < 3; ++i) cemu::writeFloat(object.actor + kActorMatrix + 12 + i * 16, (&at.x)[i]); // or the game would believe it is out of sight
}

// Puts what he wears and holds where his bones are. Hidden while he raises his arms.
void placeGear() {
    const OurModel model = modelOf(s_gearObject);
    if (model.unit == 0) return;
    GameGear::Places places;
    if (s_gameGear.dress(model.unit, model.skeleton) && Clock::now() - s_gear.when < std::chrono::milliseconds(300) && s_gear.share > 0.6f) {
        places[GearShape::Goggles] = { s_gear.goggles, 1 };
        places[GearShape::Radio] = { s_gear.radio, 1 };
        places[GearShape::LeftStick] = { stickPose(s_gear.radio, true, s_sticks), 1 };
        places[GearShape::RightStick] = { stickPose(s_gear.radio, false, s_sticks), 1 };
    }
    moveOurs(s_gearObject, model.skeleton, linkPosition(), places);
}

// The shadow of the drone, on everything the game puts shadows on. Seen from its own camera too.
void placeShadow() {
    const OurModel model = modelOf(s_shadowObject);
    if (model.unit == 0) return;
    unseen(s_shadowObject.actor);
    GameGear::Places places;
    const bool there = playsScene() ? linkSeen() : inFlight() && !s_follower.returning();
    if (s_gameGear.shape(model.skeleton) && there) {
        const bool drawn = Clock::now() - s_drawn.when < std::chrono::milliseconds(300);
        const int bone = drawn && s_drawn.mada ? GearShape::Mada : GearShape::Drones + static_cast<int>(s_settings.model);
        places[bone] = { s_asked.body, drawn ? s_drawn.size : kDrawnSize };
    }
    moveOurs(s_shadowObject, model.skeleton, s_asked.body.pos, places);
}

// The bones of a model, once the game has animated it. r3 = the model. Link holds a radio during a flight.
void hook_FpvSkeleton(PPCInterpreter* cpu) {
    TIMED("Skeleton");
    cpu->returnToCaller();
    const uint32_t unit = cpu->gpr[3], player = s_player, gear = s_gearObject.actor;
    if (!cemu::isHeapPointer(player)) return;
    if (s_lifted.actor != 0 || s_slate.actor != 0 || !s_food.empty() || s_dish.lid.actor != 0 || !s_doll.holds.empty()) {
        std::scoped_lock lock(s_mutex);
        const auto animated = [&](Elsewhere& model) {
            if (std::ranges::find(model.units, unit) == model.units.end()) return false;
            model.learn(unit);
            model.show();
            return true;
        };
        for (Food& food : s_food) if (animated(food.model)) return;
        for (Food& one : s_doll.holds) if (animated(one.model)) return;
        for (Elsewhere& piece : s_dish.on) if (animated(piece)) return;
        if (animated(s_dish.lid)) return;
        for (Elsewhere* one : { &s_lifted, &s_slate }) {
            if (one->actor == 0 || std::find(one->units.begin(), one->units.end(), unit) == one->units.end()) continue;
            one->learn(unit);
            if (one == &s_slate && s_slateWatch.rests() && s_slateShown) one->to = one->origin; // the pedestal may rise with its tower
            one->show();
            return;
        }
    }
    if (gear != 0 && unitOf(gear) == unit) {
        std::scoped_lock lock(s_mutex);
        placeGear();
        return;
    }
    if (const uint32_t shadow = s_shadowObject.actor; shadow != 0 && unitOf(shadow) == unit) {
        std::scoped_lock lock(s_mutex);
        placeShadow();
        return;
    }
    if (unitOf(player) != unit) return;
    const uint32_t skeleton = cemu::readU32(unit + kUnitSkeleton), resource = follow(skeleton);
    const uint32_t matrices = resource != 0 ? cemu::readU32(skeleton + kSkeletonWorld) : 0;
    if (!cemu::isHeapPointer(resource) || !cemu::isHeapPointer(matrices)) return;

    std::scoped_lock lock(s_mutex);
    static uint32_t learnt = 0;
    if (learnt != resource) {
        learnt = resource;
        std::vector<std::string> names;
        std::vector<int> parents;
        const uint32_t count = std::min<uint32_t>(cemu::readU32(resource + 8) >> 16, 512);
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t bone = resource + kSkeletonBones + i * kBoneSize;
            const uint16_t parent = static_cast<uint16_t>(cemu::readU32(bone + 4));
            names.push_back(reinterpret_cast<const char*>(cemu::memoryBase + bone + cemu::readU32(bone)));
            parents.push_back(parent == 0xFFFF ? -1 : parent);
        }
        const bool known = s_pilotPose.learn(names, parents);
        const auto find = [&](const char* name) { return static_cast<int>(std::find(names.begin(), names.end(), name) - names.begin()); };
        s_linkBones = { find("Head"), find("Weapon_L"), find("Weapon_R"), find("Waist") };
        if (std::max({ s_linkBones.head, s_linkBones.handL, s_linkBones.handR, s_linkBones.waist }) >= static_cast<int>(names.size())) s_linkBones = {};
        logLine("Link's skeleton: %u bones%s", count, known ? "" : ", not the expected ones");
    }
    if (!s_flying && !standsIn()) showLink();
    if (inScene() || standsIn()) {
        static Clock::time_point last;
        const auto seen = Clock::now();
        playScene({ matrices, resource, 0 }, std::clamp(std::chrono::duration<float>(seen - std::exchange(last, seen)).count(), 0.0f, 0.05f));
        return;
    }
    if (s_pilotPose.bones() == 0) return;

    const auto now = Clock::now();
    if (now - s_gear.when > std::chrono::milliseconds(300)) s_gear.share = 0;
    const float passed = std::min(0.1f, std::chrono::duration<float>(now - s_gear.when).count());
    s_gear.when = now;
    const bool pilots = inFlight() && !s_follower.returning() && !linkHidden();
    s_gear.share = std::clamp(s_gear.share + (pilots ? passed : -passed) / 0.4f, 0.0f, 1.0f);
    if (s_gear.share <= 0) return;
    static std::vector<BoneFrame> bones;
    bones.resize(s_pilotPose.bones());
    const auto each = [&](auto&& what) {
        for (size_t i = 0; i < bones.size(); ++i) {
            Vec3* const columns[4] = { &bones[i].x, &bones[i].y, &bones[i].z, &bones[i].pos };
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t at = matrices + static_cast<uint32_t>(i) * 48 + c * 4;
                what(at, columns[c]->x);
                what(at + 16, columns[c]->y);
                what(at + 32, columns[c]->z);
            }
        }
    };
    each([](uint32_t at, float& value) { value = cemu::readFloat(at); });
    for (const BoneFrame& bone : bones) if (!isFinite(bone.pos) || !isFinite(bone.x)) return;
    s_pilotPose.hold(bones, s_sticks, s_gear.share);
    each([](uint32_t at, float& value) { cemu::writeFloat(at, value); });
    s_gear.goggles = s_pilotPose.goggles(bones);
    s_gear.radio = s_pilotPose.radio(bones);
    placeGear(); // his bones may come before or after those of his gear
}

// Replaces Actor::setOpacity while Link is protected. r3 = actor, f1 = opacity
void hook_FpvSetOpacity(PPCInterpreter* cpu) {
    TIMED("SetOpacity");
    cpu->returnToCaller();
    const uint32_t actor = cpu->gpr[3];
    float opacity = static_cast<float>(cpu->fpr[1].fp0);
    {
        std::scoped_lock lock(s_mutex);
        if (actor == s_shadowObject.actor) {
            opacity = 0;
        } else if (std::ranges::any_of(s_food, [&](const Food& food) { return food.model.actor == actor; })) {
            opacity = 1; // the game hides it with Link
        } else if (belongsToLink(actor)) {
            if (actor == s_player) {
                s_linkSeen = opacity > 0; // the game goes from what it is, 0, to what it wants, little by little
            }
            const bool slate = s_slate.actor == actor && s_slateShown;
            const bool hidden = linkHidden() && !slate;
            if (slate) opacity = 1;
            if (!hidden && inFlight() && !droneMode() && !s_follower.returning()) { // the game hides him when its camera is near: only when the drone is in him
                constexpr float kInside = 0.3f, kOutside = 0.55f, kTall = 1.7f; // m
                const Vec3 feet = linkPosition(), eye = s_view.pos;
                const float near_ = length(eye - Vec3{ feet.x, std::clamp(eye.y, feet.y, feet.y + kTall), feet.z });
                opacity = std::max(opacity, std::clamp((near_ - kInside) / (kOutside - kInside), 0.0f, 1.0f));
            }
            if (hidden) {
                opacity = 0;
            }
            // The game also makes him see-through when he is far from the camera: no shadow on its own.
            showModel(actor, slate || (!s_flying && !hidden) || opacity > 0);
        }
    }
    if (cemu::readFloat(actor + kActorOpacity) != opacity) {
        cemu::writeFloat(actor + kActorOpacity, opacity);
        cemu::memoryBase[actor + kActorOpacityChanged] = 1;
    }
}

// r6 = an actor of the game's actor list
void hook_FpvActor(PPCInterpreter* cpu) {
    TIMED("Actor");
    cpu->returnToCaller();
    static std::once_flag once;
    std::call_once(once, [] {
        cemu::findMemoryEnd();
        if (cemu::extendedMemory()) logLine("The game has extended memory, up to %08X", cemu::memoryEnd);
    });
    const uint32_t actor = cpu->gpr[6];
    if (!cemu::isHeapPointer(actor)) {
        return;
    }
    const uint32_t name = cemu::readU32(actor + kActorName);
    if (!cemu::isGameText(name)) {
        return;
    }
    if (std::strncmp(gameString(name), "GameROMPlayer", 14) == 0 && s_player.exchange(actor) != actor) {
        std::scoped_lock lock(s_mutex);
        s_hiddenUnits.clear();
        s_hiddenDoll.clear();
        s_doll = {};
        s_lifted = s_slate = {};
        s_food.clear();
        s_dish = {};
        s_errand = {};
        s_gift = 0;
        s_toRemove.clear();
    s_spent.clear();
        s_resume = ((s_flying || s_resume) && s_settings.interactions) || droneMode();
        s_newLink = Clock::now();
        s_flying = false; // another Link (save loaded): nothing to bring back
        s_follower.takeOff({});
        logLine("Found Link at %08X", actor);
    }
}

// r31 = camera actor. Runs before culling, so the game loads and draws what the drone looks at. Answer: 1 = do what
// hook_FpvBombs says from here, Link doesn't.
void hook_FpvGameplayCamera(PPCInterpreter* cpu) {
    TIMED("GameplayCamera");
    // The game's cameras at x = 0 or that look at z = 0 are those of its flat pictures: fpvGetRenderCamera leaves them
    // alone. The middle of the shrines is exactly there.
    const auto offAxis = [](Vec3 at) { return Vec3{ std::fabs(at.x) < 0.0005f ? 0.0005f : at.x, at.y, std::fabs(at.z) < 0.0005f ? 0.0005f : at.z }; };
    cpu->returnToCaller();
    const uint32_t camera = cpu->gpr[31];
    cpu->gpr[3] = 0;
    std::scoped_lock lock(s_mutex);
    if (s_errand.cooks && playsScene() && Clock::now() - s_linkBombs > std::chrono::milliseconds(100) && (!s_toMake.empty() || !s_toRemove.empty())) cpu->gpr[3] = 1;
    if (inFlight()) {
        cemu::writeVec3(camera + kCameraPos, offAxis(s_view.pos));
        cemu::writeVec3(camera + kCameraTarget, offAxis(s_view.pos + s_view.fwd * 5.0f));
        cemu::writeFloat(camera + kCameraFieldOfView, s_settings.fieldOfView * 0.01745329f);
        return;
    }
    s_gameCameraPos = cemu::readVec3(camera + kCameraPos);
    s_gameCameraTarget = cemu::readVec3(camera + kCameraTarget);
    s_haveGameCamera = isFinite(s_gameCameraPos) && isFinite(s_gameCameraTarget);
    if (!s_haveGameCamera || !playsScene()) return;
    cemu::writeVec3(camera + kCameraPos, offAxis(s_gameCameraPos));
    cemu::writeVec3(camera + kCameraTarget, offAxis(s_gameCameraTarget));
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

// The game finished a picture, the graphics card may still be drawing the one before.
void hook_FpvSwap(PPCInterpreter* cpu) {
    TIMED("Swap");
    cpu->returnToCaller();
    std::scoped_lock lock(s_mutex);
    if (inScene()) enterScene(); // Link's own steps often stop then
    s_waiting.push_back(s_asked);
    if (s_waiting.size() > 8) s_waiting.pop_front();
}

// Hearts and minimap stay out of the videos made without the display. `layer` = any layer of the game's renderer
void hideGameHud(uint32_t layer) {
    static uint32_t hidden = 0;
    const bool hide = s_filmingWorld && inFlight() && !s_menu.open();
    if (hide == (hidden != 0)) return;
    const uint32_t renderer = cemu::readU32(layer + kLayerRenderer);
    const uint32_t layers = cemu::isHeapPointer(renderer) ? cemu::readU32(renderer + kRendererLayers) : 0;
    const uint32_t hud = cemu::isHeapPointer(layers) ? cemu::readU32(layers + kHudLayer * 4) : 0;
    if (!cemu::isHeapPointer(hud) || cemu::readU32(hud + kLayerIndex) != kHudLayer) return;
    const uint32_t flags = cemu::readU32(hud + kLayerFlags); // in the high half
    cemu::writeU32(hud + kLayerFlags, (hide ? flags & ~(kLayerVisible << 16) : flags | kLayerVisible << 16) | kLayerChanged << 16);
    hidden = hide ? hud : 0;
}

// r3 = the game's render camera, r11 = the layer it draws, r12 = our copy. Returns the one to use in r3.
void hook_FpvRenderCamera(PPCInterpreter* cpu) {
    TIMED("RenderCamera");
    cpu->returnToCaller();
    const uint32_t in = cpu->gpr[3];
    const uint32_t out = cpu->gpr[12];
    std::scoped_lock lock(s_mutex);
    if (cemu::readU32(cpu->gpr[11] + kLayerFlags) & kLayerDrawn) s_worldDrawn = Clock::now();
    helpLoading(in);
    dressDoll(cpu->gpr[11]);
    hideGameHud(cpu->gpr[11]);
    if (!inFlight() && !playsScene()) {
        return;
    }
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
    if (!inFlight()) { // the game's own camera films the drone
        const auto row = [&](uint32_t i) { return cemu::readVec3(in + i * 16); };
        s_sceneCamera = { cemu::readVec3(in + kLookAtPos), normalize(-row(2), { 0, 0, -1 }), normalize(row(1)) };
        const DronePose drone = s_gesture.apply(s_sceneDrone.pose());
        s_asked = { s_sceneCamera, drone, drone, {}, s_arm.tip(), s_otherArm.tip() };
        placeShadow();
        return;
    }
    std::memcpy(cemu::memoryBase + out, cemu::memoryBase + in, kLookAtSize);
    s_asked = { s_view, s_body, s_shown, s_locked.to, s_arm.tip(), {}, s_runeArm.tip() };
    placeShadow(); // its bones may have been worked out before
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
        const std::wstring launch = keyName(s_settings.controls.key[RadioMap::Launch]) + L": launch the drone, once Link is on screen", record = s_settings.controls.key[RadioMap::Record] ? keyName(s_settings.controls.key[RadioMap::Record]) + L": record a video" : L"";
        if (s_compatible) notice(L"BOTW FPV " BOTWFPV_VERSION L" is running", { launch.c_str(), L"F6: options", record.c_str() }, 12);
        else notice(L"BOTW FPV can't run", { L"This version of Cemu isn't supported.", L"The mod is made for Cemu 2.6." }, 30);
    }
    if (!pressed(RadioMap::Launch, flyKey) || !s_compatible) return;
    if (loading()) s_launchAsked = true; // lands as soon as the game goes on
    if (inFlight() || Clock::now() - s_lastTick < std::chrono::seconds(1)) return;
    if (s_lastTick == Clock::time_point{}) {
        logLine("F7, but the game never called the mod: graphic pack off, or no save loaded yet");
        notice(L"The drone can't take off yet", { L"Load your save first.", L"Link is already on screen? The graphic pack is off:", L"in Cemu, Options > Graphic packs, tick \"FPV Drone\"",
            L"(Breath of the Wild > Mods), then restart the game." }, 12);
    } else {
        if (mounted() && !activeEvent()) s_launchAsked = true; // gets off first
        else notice(L"The drone can't take off now", { L"Go back to the game first." }, 4);
    }
}
}

namespace {
// The key pressed for what is being chosen in the menu. Those already down when it began don't count.
void pollChosenKey() {
    static bool began = false, down[256] = {};
    const bool choosing = s_menu.choosing(), first = choosing && !began;
    began = choosing;
    for (int vk = 1; choosing && vk < 256; ++vk) {
        const bool now = keyAllowed(vk) && keyDown(vk) && cemuHasFocus(), fresh = now && !down[vk] && !first;
        down[vk] = now;
        if (!fresh || !s_menu.choosing()) continue;
        s_menu.keyboardKey(vk);
        s_quietKey = vk;
    }
}
}

MenuPicture pollMenu() {
    std::scoped_lock lock(s_mutex);
    pollNotices();
    pollSounds();
    static bool toggleKey = false, recordKey = false;
    if (pressed(RadioMap::Record, recordKey)) {
        s_recordWish = RadioActions::Wish::Swap;
    }
    if (pressed(VK_F6, toggleKey)) {
        s_menu.key(Menu::Key::Toggle);
    }
    static std::pair<int, Menu::Key> keys[] = { { VK_UP, Menu::Key::Up }, { VK_DOWN, Menu::Key::Down }, { VK_LEFT, Menu::Key::Left },
        { VK_RIGHT, Menu::Key::Right }, { VK_RETURN, Menu::Key::Accept }, { VK_BACK, Menu::Key::Back }, { VK_DELETE, Menu::Key::Clear } };
    static bool down[std::size(keys)] = {};
    const bool choosing = s_menu.choosing();
    for (size_t i = 0; i < std::size(keys); ++i) {
        const bool now = pressed(keys[i].first, down[i]);
        if (now && (!choosing || keys[i].second == Menu::Key::Back)) s_menu.key(keys[i].second); // ignored while it is closed
    }
    pollChosenKey();
    static Clock::time_point lastPicture;
    const auto picture = Clock::now();
    const RadioState radio = pollRadio();
    s_menu.radioMap = s_radioMap;
    s_menu.radio(radio, s_radioReady, std::clamp(std::chrono::duration<float>(picture - lastPicture).count(), 0.0f, 0.1f));
    readBlackout(std::clamp(std::chrono::duration<float>(picture - lastPicture).count(), 0.0f, 0.1f));
    lastPicture = picture;
    if (s_gameMenu && s_flying && !inScene()) s_mapSeen = picture;
    static bool mapKey = false;
    if (pressed(RadioMap::Map, mapKey) && !s_menu.open()) askMap(); // here: the drone's steps stop while the map is open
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
        if (loading() && !covered() && picture - s_lastTick > std::chrono::seconds(1)) { // else the game says it
            return { { { Menu::Style::Title, L"Loading the world", {} }, { Menu::Style::Text, L"The drone goes on in a moment.", {} } }, {} };
        }
        return { Clock::now() < s_noticeEnd ? s_notice : std::vector<Menu::Line>{}, {} };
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
    if (s_menu.mapping()) {
        KeyMap map = s_menu.keyMap();
        const bool pad = now - s_padSeen < std::chrono::milliseconds(250);
        if (pad) {
            map.padHeld = s_padHold;
            map.padSticks = s_settings.sticks.apply(s_padRaw);
        }
        if (map.device == KeyMap::Device::Keyboard && cemuHasFocus()) {
            for (int vk = VK_BACK; vk < 256; ++vk) if (keyDown(vk)) map.keysDown.push_back(vk);
        }
        if (s_radioReady) map.radioSticks = s_radioMap.read(radio);
        return { {}, std::move(map) };
    }
    return { s_menu.lines(), {} };
}

RadioActions::Wish takeRecordWish() {
    std::scoped_lock lock(s_mutex);
    return std::exchange(s_recordWish, RadioActions::Wish::None);
}

Filmed filming(bool now) {
    std::scoped_lock lock(s_mutex);
    s_filmingWorld = now && s_settings.filmView != FilmView::Everything;
    return !now || s_settings.filmView == FilmView::Everything ? Filmed::Everything : s_settings.filmView == FilmView::Nothing ? Filmed::World : Filmed::Sticks;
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
    const StickView sticks = !s_filmingWorld || s_settings.filmView == FilmView::Nothing ? s_settings.stickView : s_settings.filmView == FilmView::Sticks ? StickView::Sticks : StickView::Buttons;
    if (!inFlight() || covered() || s_follower.returning() || s_menu.open() || (!s_settings.display && sticks == StickView::Off)) {
        return false;
    }
    const Vec3 velocity = s_drone.velocity();
    out.blocks = s_settings.display;
    out.weather = s_conditions.weather;
    out.speed = length(velocity);
    out.model = s_settings.model;
    out.acro = s_settings.acro;
    out.chase = s_settings.chase;
    out.realistic = s_settings.realistic;
    out.onlyGround = s_settings.onlyGround;
    out.cameraTilt = s_settings.cameraTilt;
    out.power = s_drone.motors();
    out.stunned = s_settings.realistic ? s_drone.stunned() : 0;
    out.struck = s_struck;
    out.atEdge = s_atEdge;
    const bool pad = Clock::now() - s_padTime < std::chrono::milliseconds(250);
    out.input = s_source.radio() ? HudData::Input::Radio : pad ? HudData::Input::Pad : HudData::Input::Keyboard;
    out.stickView = sticks;
    out.sticks = s_sticks;
    for (int i = 0; i < Controls::kActions; ++i) {
        const auto action = static_cast<RadioMap::Action>(i);
        const uint32_t button = s_settings.controls.pad[i];
        const int key = s_settings.controls.key[i];
        out.names[i] = out.input == HudData::Input::Radio ? switchName(s_radioMap.switches[i], true) : out.input == HudData::Input::Pad ? padButtonName(button, true) : keyName(key, true);
        out.held[i] = s_radioActions.on(action) || (pad && (s_padHold & button) != 0) || (keyDown(key) && cemuHasFocus());
    }
    for (int i = 0; i < 2; ++i) out.bombs[i] = s_bombs[i].state;
    out.armed = s_settings.armed();
    out.magnet = s_settings.magnet;
    out.interactions = s_settings.interactions;
    out.charge = s_laser.charge;
    out.cooling = s_laser.cooling;
    out.lightning = s_lightning.charge();
    out.lightningRest = s_lightning.cooling();
    const RuneChoice::Has has{ out.armed, runesReady(), { s_bombs[0].state == BombState::Out, s_bombs[1].state == BombState::Out }, s_source.radio() && !s_radioMap.switches[RadioMap::Laser].used(), s_powers };
    for (int i = 0; i < static_cast<int>(Rune::Count); ++i) if (has(static_cast<Rune>(i))) out.runes |= 1u << i;
    out.rune = has(s_rune.rune) ? s_rune.rune : Rune::None;
    out.runeAtWork = (out.rune == Rune::Magnesis && s_runes.held != 0) || (out.rune == Rune::Stasis && s_runes.stopped != 0);
    out.runeRest = out.rune == Rune::Stasis ? s_runes.cooling : 0;
    out.shot = shotNow().name;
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
    if (!inFlight() || covered() || s_follower.returning() || s_menu.open() || !(s_settings.armed() || isAimed(s_rune.rune))) {
        return false;
    }
    const DronePose &view = s_rendered.view, &eye = s_rendered.eye;
    const auto seen = [&](Vec3 at) {
        const Vec3 away = at - view.pos;
        return Vec3{ dot(away, view.right()), dot(away, view.up), dot(away, view.fwd) };
    };
    const bool locked = s_locked.actor != 0 && s_locked.actor == s_locked.asked && s_locked.hidden < 0.4f; // the shot goes there
    out.target = seen(locked ? s_rendered.locked : eye.pos + eye.fwd * (s_laser.distance > 0 ? s_laser.distance : Laser::kReach));
    out.muzzle = seen(beamStart(s_rendered.body, eye));
    out.fieldOfView = s_fieldOfView;
    out.distance = locked ? length(s_rendered.locked - s_rendered.body.pos) : s_laser.distance;
    out.charge = s_laser.charge;
    out.cooling = s_laser.cooling;
    out.chase = s_settings.chase;
    return true;
}

bool pollLock(LockData& out) {
    std::scoped_lock lock(s_mutex);
    if (!inFlight() || covered() || s_follower.returning() || s_menu.open()) {
        return false;
    }
    const uint32_t aimed = s_locked.actor == 0 && s_runes.seen > 0 ? s_runes.aimed : 0;
    if (s_locked.actor == 0 && (aimed == 0 || !isListed(aimed))) return false;
    const DronePose& view = s_rendered.view;
    const Vec3 at = aimed != 0 ? middleOf(aimed) : s_rendered.locked, away = at - view.pos;
    out.at = { dot(away, view.right()), dot(away, view.up), dot(away, view.fwd) };
    out.size = sizeOf(aimed != 0 ? aimed : s_locked.actor);
    if (Vec3 weak; aimed == 0 && weakPoint(s_locked.actor, weak)) out.size = isDarkBeast(s_locked.actor) ? 5.0f : std::min(out.size, 1.3f); // around it alone
    out.distance = length(at - s_rendered.body.pos);
    out.share = aimed != 0 ? s_runes.seen : s_lock.share();
    if (aimed != 0) out.tint = runeInfo(s_rune.rune).tint;
    out.fieldOfView = s_fieldOfView;
    return true;
}

// The drone in the inventory, where Link would be. False when it isn't there
bool dollView(DroneView& out) {
    if (!s_gameMenu || !droneMode() || !s_doll.shown()) return false;
    constexpr float kSize = 0.69f, kLean = 0.32f; // m, about; rad, seen a little from above
    out.model = s_settings.model;
    out.mada = s_mada && out.model == Model::Cinewhoop;
    out.size = kSize / s_drone.frame().size;
    out.camera = s_doll.camera;
    out.fieldOfView = s_doll.fieldOfView;
    out.aside = s_doll.aside;
    const Vec3 ahead = normalize({ s_doll.ahead.x, 0, s_doll.ahead.z }, { 0, 0, 1 }), side = out.camera.right();
    out.drone = { s_doll.place(), rotate(ahead, side, kLean), rotate({ 0, 1, 0 }, side, kLean) };
    out.nearest = 0.01f;
    out.ground = -1;
    out.sun = normalize({ -0.4f, 0.7f, 0.6f });
    out.sunlight = out.daylight = out.shown = 1;
    out.rim = 0.3f;
    out.alone = true;
    return true;
}

bool pollDrone(const void* window, DroneView& out, bool beforeShown) {
    std::scoped_lock lock(s_mutex);
    static const void* main = nullptr; // Cemu has a second window when the GamePad is shown apart
    static Clock::time_point shown;
    const auto now = Clock::now();
    if (window == main || now - shown > std::chrono::milliseconds(200)) {
        main = window;
        shown = now;
        // The game itself draws with what it worked out one picture earlier, and shows it one later. Meanwhile it has finished another.
        const size_t kLate = beforeShown ? 1 : 2;
        do {
            if (s_waiting.size() <= kLate) break;
            s_rendered = s_waiting.front();
            s_waiting.pop_front();
        } while (s_waiting.size() > kLate + 2); // some were never shown
    }
    if (dollView(out)) {
        out.motors = 0.35f;
        out.turned = std::fmod(s_doll.time * 34, 6.2831853f);
        return true;
    }
    const bool plays = playsScene();
    if (!plays && (!inFlight() || s_follower.returning() || !s_settings.chase)) {
        return false;
    }
    if (covered() || (plays && (!linkSeen() || s_warpSize < 0.03f))) return false;
    static Clock::time_point last;
    static float turned = 0;
    turned = std::fmod(turned + std::min(0.1f, std::chrono::duration<float>(now - last).count()) * (20 + 45 * s_drone.motors()), 6.2831853f);
    last = now;
    out.model = s_settings.model;
    out.drone = s_rendered.body;
    out.camera = s_rendered.view;
    static float size = kDrawnSize; // the game's camera is further from it
    size += ((standsIn() && !activeEvent() ? kStandingSize : kDrawnSize) - size) * 0.08f;
    out.size = plays ? size * s_warpSize : kDrawnSize;
    if (out.model != Model::Cinewhoop) s_mada = false;
    else if (const float t = std::chrono::duration<float>(now - s_madaAt).count(); s_mada || t < 2) { // spins, shrinks, and comes back as the other one
        constexpr float kSwap = 0.5f, kEnd = 1.25f;
        out.mada = t < kSwap ? !s_mada : s_mada;
        if (t < kEnd) {
            const float gone = t / kSwap, back = (t - kSwap) / (kEnd - kSwap) - 1, all = t / kEnd;
            out.size *= std::max(0.04f, t < kSwap ? 1 - gone * gone * gone : 1 + 2.7f * back * back * back + 1.7f * back * back);
            const float spin = 18.8496f * all * all * (3 - 2 * all);
            out.drone.fwd = out.drone.fwd * std::cos(spin) + out.drone.right() * std::sin(spin);
            out.rim += 1.2f * std::max(0.0f, 1 - std::fabs(t - kSwap) / 0.45f);
        }
    }
    out.fieldOfView = s_fieldOfView;
    out.nearest = s_nearest;
    out.farthest = s_farthest;
    out.shown = s_blackout.shown();
    out.motors = plays ? 0.35f : s_drone.motors();
    out.turned = turned;
    s_drawn = { out.mada, out.size, now };
    out.ground = plays ? std::max(0.0f, s_rendered.body.pos.y - linkPosition().y) : s_airflow.ground();
    if (s_shadowObject.there()) out.under = s_conditions.outdoors ? 1 - s_airflow.open() : 0; // the sun doesn't come into the houses, the shrines have a light of their own
    out.sun = s_light.from;
    out.sunlight = s_light.sun;
    out.daylight = s_light.day;
    if (plays) { // it has to be seen in the dark places too, like Link
        out.daylight = std::max(out.daylight, 0.6f);
        out.rim = 0.4f;
    }
    return true;
}

bool pollNextDrone(DroneView& view) {
    std::scoped_lock lock(s_mutex);
    if (view.alone || s_waiting.empty()) return false; // the game is always ahead
    view.turned = std::fmod(view.turned + s_dt * (20 + 45 * s_drone.motors()), 6.2831853f);
    view.drone = s_waiting.front().body;
    view.camera = s_waiting.front().view;
    return true;
}

void pollBeams(DroneView& out, std::vector<BeamView>& beams) {
    std::scoped_lock lock(s_mutex);
    if (dollView(out)) {
        if (s_doll.beam <= 0) return;
        BeamView beam;
        const float share = smooth(s_doll.beam);
        beam.from = s_doll.place() - Vec3{ 0, 0.05f, 0 };
        beam.to = beam.from + (s_doll.tip() - Vec3{ 0, 0.03f, 0 } - beam.from) * share;
        beam.leave = beam.arrive = {};
        beam.top = 0.07f;
        beam.end = 0.12f + 0.17f * share;
        beam.share = share * 0.7f;
        beam.grip = share;
        beam.time = s_doll.time;
        beams.push_back(beam);
        return;
    }
    const bool plays = playsScene();
    if (covered() || (!plays && (!inFlight() || s_follower.returning())) || (plays && !linkSeen()) || (s_magnet.share() <= 0 && !s_arm.out() && !s_otherArm.out() && !s_runeArm.out())) {
        return;
    }
    static Clock::time_point last;
    static float time = 0;
    const auto now = Clock::now();
    time = std::fmod(time + std::min(0.1f, std::chrono::duration<float>(now - last).count()), 1000.0f);
    last = now;
    out.camera = s_rendered.view;
    out.fieldOfView = s_fieldOfView;
    out.nearest = s_nearest;
    out.farthest = s_farthest;
    out.shown = s_blackout.shown();
    out.sunlight = s_light.sun;
    if (s_arm.out()) {
        beams.push_back(s_arm.shape(belly(s_rendered.body)));
        beams.back().to = s_rendered.tip;
    }
    if (s_otherArm.out() && plays) {
        beams.push_back(s_otherArm.shape(belly(s_rendered.body)));
        beams.back().to = s_rendered.otherTip;
    }
    if (plays) { // the camera goes to the slate the beam holds: not through its light
        for (BeamView& beam : beams) beam.share *= std::clamp((length(beam.to - out.camera.pos) - beam.end - 0.15f) / 0.4f, 0.0f, 1.0f);
    }
    if (s_runeArm.out() && !plays) {
        beams.push_back(s_runeArm.shape(belly(s_rendered.body)));
        beams.back().to = s_rendered.runeTip;
    }
    if (s_magnet.share() <= 0 || plays) return;
    BeamView beam;
    const float deep = length(s_carried.end);
    beam.from = belly(s_rendered.body);
    beam.to = beam.from + s_carried.end;
    beam.leave = s_rendered.body.up * (-deep * 0.35f);
    beam.arrive = { 0, deep * 0.3f, 0 };
    beam.top = 0.16f + 0.19f * (1 - s_magnet.grip());
    beam.end = s_carried.wide;
    beam.share = s_magnet.share();
    beam.grip = s_magnet.grip();
    beam.time = time;
    beams.push_back(beam);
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
        cemu::registerHle("hook_FpvDamage", hook_FpvDamage);
        cemu::registerHle("hook_FpvUpdraft", hook_FpvUpdraft);
        cemu::registerHle("hook_FpvWeather", hook_FpvWeather);
        cemu::registerHle("hook_FpvSense", hook_FpvSense);
        cemu::registerHle("hook_FpvSenseEye", hook_FpvSenseEye);
        cemu::registerHle("hook_FpvRayResult", hook_FpvRayResult);
        cemu::registerHle("hook_FpvLinkTransform", hook_FpvLinkTransform);
        cemu::registerHle("hook_FpvSwap", hook_FpvSwap);
        cemu::registerHle("hook_FpvSkeleton", hook_FpvSkeleton);
        cemu::registerHle("hook_FpvSetOpacity", hook_FpvSetOpacity);
        cemu::registerHle("hook_FpvShelter", hook_FpvShelter);
        cemu::registerHle("hook_FpvJumpBack", hook_FpvJumpBack);
        cemu::registerHle("hook_FpvIsThrown", hook_FpvIsThrown);
        cemu::registerHle("hook_FpvEventGate", hook_FpvEventGate);
        cemu::registerHle("hook_FpvPanic", hook_FpvPanic);
        cemu::registerHle("hook_FpvPrompt", hook_FpvPrompt);
        cemu::registerHle("hook_FpvActor", hook_FpvActor);
        cemu::registerHle("hook_FpvGameplayCamera", hook_FpvGameplayCamera);
        cemu::registerHle("hook_FpvRenderCamera", hook_FpvRenderCamera);
        startRadio();
        startSounds(logLine);
        logLine("Hooks registered");
    });
}
