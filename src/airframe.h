#pragma once
#include <iterator>

// The drones to choose from, with the figures of real ones of their kind. The Sheikah one flies like the best of them.
enum class Model { TinyWhoop, Cinewhoop, Freestyle, Racer, LongRange, CameraDrone, Sheikah, Count };

struct Airframe {
    const wchar_t* name;
    const wchar_t* about;
    float mass;           // kg, battery included
    float thrustToWeight;
    float topSpeed;       // m/s, level flight. Follows from the figures below, checked by the tests
    float size;           // m, from motor to motor, diagonally
    float radius;         // m, for collisions: a little more than the real one, the game's rays are sparse
    float pitchSpeed;     // m/s of air through the props where thrust reaches zero
    float motorLag;       // s
    float dragSide;       // 1/m
    float dragTop;        // 1/m
    float rotorDrag;      // 1/s, spinning props resist sideways motion. Slows down as fast as in libfpv
    float agility;        // of the player's rotation speed
    float gusts;          // how much turbulence turns it
    bool assisted;        // holds its place by itself, can't flip
    float climb, descent; // m/s, assisted ones only
    bool armed = false;   // comes with the bombs and the laser. The others can have them too, see Settings
};

inline constexpr Airframe kAirframes[] = {
    { L"Tiny whoop 65 mm", L"Tiny, with ducts. Goes anywhere, but the wind carries it away.",
        0.025f, 4.5f, 15, 0.065f, 0.10f, 21, 0.03f, 0.036f, 0.05f, 1.56f, 1.1f, 2.0f, false, 0, 0 },
    { L"Cinewhoop 3\"", L"Props in ducts, for smooth shots close to things.",
        0.35f, 5, 29, 0.142f, 0.15f, 61, 0.05f, 0.017f, 0.03f, 0.55f, 0.8f, 1.2f, false, 0, 0 },
    { L"Freestyle 5\"", L"The all-rounder: powerful, made for tricks.",
        0.65f, 8, 42, 0.225f, 0.20f, 71, 0.04f, 0.012f, 0.018f, 0.47f, 1, 1, false, 0, 0 },
    { L"Racer 5\"", L"Light and brutal, the fastest. Hard to hold.",
        0.55f, 12, 55, 0.21f, 0.18f, 94, 0.03f, 0.0085f, 0.016f, 0.58f, 1.25f, 1, false, 0, 0 },
    { L"Long range 7\"", L"Heavy and steady, for exploring far away. Slow to turn and to stop.",
        0.95f, 6, 36, 0.32f, 0.27f, 58, 0.06f, 0.0115f, 0.017f, 0.44f, 0.6f, 0.7f, false, 0, 0 },
    { L"Camera drone", L"Flies itself: let go of the sticks and it stops. The easiest, no flips.",
        0.9f, 3, 21, 0.38f, 0.22f, 45, 0.06f, 0.008f, 0.02f, 0.10f, 0.8f, 0.6f, true, 8, 6 },
    { L"Sheikah Guardian", L"As fast as the racer, steady in the wind. Armed with bombs and a Guardian laser.",
        0.6f, 12, 55, 0.24f, 0.20f, 94, 0.03f, 0.0085f, 0.016f, 0.58f, 1.1f, 0.4f, false, 0, 0, true },
};
static_assert(std::size(kAirframes) == static_cast<size_t>(Model::Count));

inline const Airframe& airframeOf(Model model) { return kAirframes[static_cast<int>(model)]; }
