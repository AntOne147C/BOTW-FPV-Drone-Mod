#pragma once
#include <chrono>
#include <condition_variable>
#include <mutex>

#include "airframe.h"
#include "panel.h"
#include "settings.h"
#include "weather.h"
#include "runes.h"

// A Sheikah bomb: on board, dropped, or recharging after it exploded
enum class BombState { Ready, Out, Recharging };

// What the flight display shows
struct HudData {
    Model model = Model::Freestyle;
    bool acro = false;
    bool chase = false;
    bool realistic = false, onlyGround = false;
    float power = 0;          // 0..1, of the motors
    float stunned = 0;        // seconds without control left, after a realistic crash or a blow
    bool struck = false;      // by something, else it crashed by itself
    bool atEdge = false;      // can't go further
    int cameraTilt = 20;      // degrees
    BombState bombs[2] = {};  // round, cube
    bool magnet = true, interactions = false; // what the options allow
    bool armed = false;       // it has the bombs and the laser
    uint32_t runes = 0;       // the powers it has, one bit per Rune
    Rune rune = Rune::None;   // the chosen one
    bool runeAtWork = false;  // it holds something
    float runeRest = 0;       // 1..0, before it can be used again
    float charge = 0;         // 0..1, of the shot being prepared
    float cooling = 0;        // 1..0, after a shot
    const wchar_t* shot = L""; // what it shoots
    float lightning = 0;      // 0..1, about to strike
    float lightningRest = 0;  // 1..0, after it did
    enum class Input { Pad, Keyboard, Radio } input = Input::Pad; // the names below are its own
    std::wstring names[Controls::kActions]; // what to press for each action, empty = nothing
    bool held[Controls::kActions] = {};
    Sticks sticks;            // what the pilot does now
    StickView stickView = StickView::Off;
    bool blocks = true;       // else only the sticks are shown
    Weather weather = Weather::BlueSky;
    float speed = 0;          // m/s
    float topSpeed = 45;      // m/s, end of the gauge
    float climb = 0;          // m/s, up is positive
    float altitude = 0;       // m
    bool aboveGround = true;  // else above the take-off point, when nothing is below
    float windSpeed = 0;      // m/s
    float windAngle = 0;      // rad, where it blows to: 0 = ahead of the drone, pi / 2 = to its right
};

// The animated flight display, in small blocks around the screen. Values glide towards the last
// update, the rest moves on its own.
class Hud {
public:
    void reset() { *this = {}; }
    void update(const HudData& data, float dt);
    // Pixels have straight (not premultiplied) alpha. A block is only painted again when it would look different.
    std::vector<Shown> paint(int screenWidth, int screenHeight);

private:
    enum Slot { Pilot, Speed, Altitude, Air, Top, Power, Warning, Slots };
    struct Kept { uint64_t key = 0; std::shared_ptr<const Panel> panel; };
    Kept m_kept[Slots];
    template <class Paint> Shown keep(Slot slot, uint64_t key, float x, float y, Paint paint);

    HudData m_shown;
    bool m_started = false;
    float m_time = 0;
    float m_appear = 0;     // 0..1, slides in after take-off
    float m_icon = 0;       // 0..1, the weather icon pops when it changes
    float m_windTravel = 0; // distance covered by the streaks
    float m_turned = 0;     // rad, propellers of the little drone
    float m_flash[4] = {};  // 1..0, what just changed lights up: drone, mode, collisions, view or camera tilt
    float m_bombFlash[2] = {}, m_runeFlash = 0; // the same for the bombs, and the chosen power
    float m_warning = 0;    // 0..1, the warning is in sight
    float m_worst = 1;      // s, how long this loss of control lasts
    bool m_lost = false;    // the last warning was a loss of control, not the edge
};

// Paints it on a thread of its own: the game doesn't wait for it.
class HudPainter {
public:
    using Blocks = std::vector<Shown>;
    // What to show from now on. Answers with what was painted last, null = nothing yet.
    std::shared_ptr<const Blocks> show(const HudData& data, int screenWidth, int screenHeight);

private:
    using Clock = std::chrono::steady_clock;
    void run();
    std::mutex m_mutex;
    std::condition_variable m_wake;
    bool m_running = false, m_asked = false, m_afresh = false;
    HudData m_data;
    int m_width = 0, m_height = 0;
    Clock::time_point m_shown;
    std::shared_ptr<const Blocks> m_painted;
};

// Where the laser will hit, as the camera of the picture sees it.
struct AimData {
    Vec3 target, muzzle;      // right, up, ahead, in metres
    float fieldOfView = 1.1345f; // rad, from top to bottom
    float distance = -1;      // m, below 0 = nothing within reach
    float charge = 0, cooling = 0;
    bool chase = false;
};
Placed paintAim(const AimData& aim, int screenWidth, int screenHeight);

// The enemy the view stays on
struct LockData {
    Vec3 at;                  // right, up, ahead of the camera of the picture, in metres
    float size = 1;           // m, from its middle to its edge
    float distance = 0;       // m, from the drone
    float share = 0;          // 0..1, 1 = locked
    Vec3 tint{ 255, 200, 72 }; // 0..255
    float fieldOfView = 1.1345f;
};
Placed paintLock(const LockData& lock, int screenWidth, int screenHeight);

// Says that a video is being recorded, and for how long. The HUD's hearts are above.
Placed paintRecording(int seconds, int screenWidth, int screenHeight);
