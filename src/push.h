#pragma once
#include <algorithm>

#include "vec.h"

// Something solid of the game that can move, as its physics knows it
struct Solid {
    Vec3 center;             // of its mass
    Vec3 axes[3];            // which way its own X, Y and Z point
    Vec3 inverseInertia;     // around these
    float inverseMass = 0;   // 0 = nothing moves it
    Vec3 speed, spin;        // m/s, rad/s
};

// The blow that makes the touched point go that way at that speed, 0 if it already does. The game's hinges and rails then
// turn it into what they allow: a crank turns, a door opens, a stake goes down.
inline Vec3 pushImpulse(const Solid& solid, Vec3 at, Vec3 way, float speed) {
    constexpr float kShare = 0.6f; // a little less than needed: it is given again at the next step
    if (!(solid.inverseMass > 0)) return {};
    const Vec3 arm = at - solid.center;
    const float now = dot(solid.speed + cross(solid.spin, arm), way);
    if (now >= speed) return {};
    const Vec3 turn = cross(arm, way);
    Vec3 spins;
    for (int i = 0; i < 3; ++i) spins = spins + solid.axes[i] * (dot(turn, solid.axes[i]) * (&solid.inverseInertia.x)[i]);
    const float gives = solid.inverseMass + dot(cross(spins, arm), way);
    return way * ((speed - now) * kShare / std::max(gives, solid.inverseMass));
}

// How fast it is pushed by a drone that comes at that speed: at least like Link would, never like a cannon.
inline float pushSpeed(float drone) { return std::clamp(drone, 1.6f, 7.0f); }
