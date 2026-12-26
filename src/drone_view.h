#pragma once
#include <condition_variable>
#include <mutex>

#include "drone.h"
#include "panel.h"

// Draws a drone in 3D over the game's picture, on the processor: it only covers a small part of the screen.
struct DroneView {
    Model model = Model::Freestyle;
    bool mada = false;           // instead of the model
    DronePose drone, camera;
    float size = 1; // times the real one
    float fieldOfView = 1.1345f; // rad, from top to bottom
    float nearest = 1, farthest = 25000; // m, what the game's depth picture covers
    float motors = 0.35f;        // 0..1
    float turned = 0;            // rad, how far the propellers went
    float ground = -1;           // m below the drone, for its shadow. Negative = none
    float under = 1;             // how much there is of this shadow: outside, the game casts the real one
    Vec3 sun{ 0.35f, 0.85f, 0.4f };
    float sunlight = 1;          // 0..1, direct light
    float rim = 0.12f;           // light around its edges
    float daylight = 1;          // 0..1, light from everywhere
    float shown = 1;             // 0..1, less when the game hides the world
    float aside = 0;             // share of the picture's width, how far right of its middle the camera looks
    bool alone = false;          // in a menu: nothing of the world is in front of it
};

// What a pilot wears and holds
struct PilotView {
    DronePose goggles, radio;
    Sticks sticks;
};

// Empty when it is out of sight. Pixels have straight alpha.
Placed drawDrone(const DroneView& view, int screenWidth, int screenHeight);
// The drone of the next picture, drawn on another thread while the game still works on that picture: it doesn't wait for it.
class DrawnAhead {
public:
    void start(const DroneView& next, int screenWidth, int screenHeight);
    // The drone as `view` says: the one drawn ahead when it is the same, else drawn now
    Placed take(const DroneView& view, int screenWidth, int screenHeight);

private:
    enum class State { Idle, Asked, Drawing, Done };
    void run();
    std::mutex m_mutex;
    std::condition_variable m_changed;
    State m_state = State::Idle;
    bool m_running = false;
    DroneView m_view;
    int m_width = 0, m_height = 0;
    Placed m_drawn;
};
// To look at it without the game, which draws it itself (see game_gear.h)
Placed drawPilot(const DroneView& view, const PilotView& pilot, int screenWidth, int screenHeight);
// The magnetic beam: a tube of light that leaves the drone and bends to what it holds, with rings running along it
struct BeamView {
    Vec3 from, leave;            // m, where it starts, and how it leaves: the longer, the straighter
    Vec3 to, arrive;             // m, where it ends, and where it comes from there
    float top = 0.35f, end = 1.6f; // m, how wide at both ends
    float waist = 0;             // 0..1, thinner in the middle
    float sway = 0;              // m, a wave along it
    float share = 1, grip = 0;   // 0..1, lit, holding something
    float glow = 0;              // 0..1, a halo around its end
    float strength = 1;          // of its light
    float way = 1;               // rings: 1 = to the drone, -1 = away from it
    float time = 0;              // s
    Vec3 tint{ 45, 190, 255 }, held{ 70, 255, 165 }; // 0..255, free, then holding

    Vec3 at(float share) const;
    float radius(float share) const;
};
Placed drawBeam(const DroneView& view, const BeamView& beam, int screenWidth, int screenHeight);
Placed drawDroneShadow(const DroneView& view, int screenWidth, int screenHeight);
