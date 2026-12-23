#pragma once
#include "airframe.h"
#include "panel.h"
#include "weather.h"

// A Sheikah bomb: on board, dropped, or recharging after it exploded
enum class BombState { Ready, Out, Recharging };

// What the flight display shows
struct HudData {
    Model model = Model::Freestyle;
    bool acro = false;
    bool chase = false;
    bool realistic = false;
    float power = 0;          // 0..1, of the motors
    float stunned = 0;        // seconds without control left, after a realistic crash or a blow
    bool struck = false;      // by something, else it crashed by itself
    bool atEdge = false;      // can't go further
    int cameraTilt = 20;      // degrees
    BombState bombs[2] = {};  // round, cube
    bool laser = false;       // it has one
    float charge = 0;         // 0..1, of the shot being prepared
    float cooling = 0;        // 1..0, after a shot
    enum class Input { Pad, Keyboard, Radio } input = Input::Pad; // names the buttons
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
    // Pixels have straight (not premultiplied) alpha.
    std::vector<Placed> paint(int screenWidth, int screenHeight) const;

private:
    HudData m_shown;
    bool m_started = false;
    float m_time = 0;
    float m_appear = 0;     // 0..1, slides in after take-off
    float m_icon = 0;       // 0..1, the weather icon pops when it changes
    float m_windTravel = 0; // distance covered by the streaks
    float m_turned = 0;     // rad, propellers of the little drone
    float m_flash[4] = {};  // 1..0, what just changed lights up: drone, mode, collisions, view or camera tilt
    float m_bombFlash[2] = {}; // the same for the bombs
    float m_warning = 0;    // 0..1, the warning is in sight
    float m_worst = 1;      // s, how long this loss of control lasts
    bool m_lost = false;    // the last warning was a loss of control, not the edge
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

// Says that a video is being recorded, and for how long. The HUD's hearts are above.
Placed paintRecording(int seconds, int screenWidth, int screenHeight);
