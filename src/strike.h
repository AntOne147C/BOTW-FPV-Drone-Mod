#pragma once
#include <algorithm>

#include "vec.h"

// Does something that moves and turns, like a club or an arrow, hit the drone? Without anything about Cemu.

// Where an object is: its three axes and its position.
struct Placement {
    Vec3 axes[3];
    Vec3 pos;

    Vec3 toLocal(Vec3 p) const { return { dot(p - pos, axes[0]), dot(p - pos, axes[1]), dot(p - pos, axes[2]) }; }
    Vec3 toWorld(Vec3 p) const { return pos + axes[0] * p.x + axes[1] * p.y + axes[2] * p.z; }
};

struct Box { // along the object's axes
    Vec3 min, max;
};

enum class Attack { Blade, Arrow, Heavy, Body };

struct Hit {
    Vec3 at;       // where it touches, from the centre of the drone
    Vec3 velocity; // of the object there, m/s
};

// Both moved in a straight line during dt, seen from the object: precise enough for one frame of a swing.
inline bool sweptHit(const Placement& before, const Placement& now, const Box& box, Vec3 droneBefore, Vec3 drone,
    float radius, float dt, Hit& hit) {
    const Vec3 from = before.toLocal(droneBefore), to = now.toLocal(drone), move = to - from;
    const float start[3] = { from.x, from.y, from.z }, step[3] = { move.x, move.y, move.z };
    const float low[3] = { box.min.x, box.min.y, box.min.z }, high[3] = { box.max.x, box.max.y, box.max.z };
    float enter = 0, leave = 1;
    for (int i = 0; i < 3; ++i) {
        const float a = low[i] - radius - start[i], b = high[i] + radius - start[i];
        if (std::fabs(step[i]) < 1e-6f) {
            if (a > 0 || b < 0) return false;
            continue;
        }
        enter = std::max(enter, std::min(a / step[i], b / step[i]));
        leave = std::min(leave, std::max(a / step[i], b / step[i]));
    }
    if (enter > leave || dt <= 0) {
        return false;
    }
    const Vec3 centre = from + move * enter;
    const Vec3 touch{ std::clamp(centre.x, low[0], high[0]), std::clamp(centre.y, low[1], high[1]), std::clamp(centre.z, low[2], high[2]) };
    hit.at = now.toWorld(touch) - now.toWorld(centre);
    hit.velocity = (now.toWorld(touch) - before.toWorld(touch)) * (1 / dt);
    return isFinite(hit.at) && isFinite(hit.velocity);
}

// An explosion, from its centre. Beyond its flames the air still pushes. Zero when too far.
constexpr float kBlastReach = 12;
inline Vec3 blastOf(Vec3 centre, Vec3 drone) {
    const Vec3 away = drone - centre;
    const float force = 1 - length(away) / kBlastReach;
    return force > 0 ? normalize(normalize(away) + Vec3{ 0, 0.35f, 0 }) * (32 * force) : Vec3{};
}

// What an enemy hit by the drone loses, in the game's points: a red Bokoblin has 13. Grows with the energy
// of the blow, so with the weight of the drone and the square of its speed. 0 when it's only a touch.
constexpr float kRamSpeed = 6; // m/s
inline int ramDamage(float mass, float speed) {
    return speed < kRamSpeed ? 0 : std::min(30, 1 + static_cast<int>(0.5f * mass * speed * speed / 20));
}

// Speed given to a drone of 650 g. Harder than real for arrows, or they would hardly be felt.
inline Vec3 pushOf(Attack attack, Vec3 velocity) {
    const float speed = length(velocity);
    float push = 0;
    switch (attack) {
        case Attack::Blade: push = std::clamp(speed * 1.1f, 9.0f, 26.0f); break;
        case Attack::Arrow: push = std::clamp(speed * 0.25f, 8.0f, 14.0f); break;
        case Attack::Heavy: push = std::clamp(speed * 0.9f, 14.0f, 30.0f); break;
        case Attack::Body: push = std::clamp(speed * 1.2f, 8.0f, 24.0f); break;
    }
    return normalize(normalize(velocity) + Vec3{ 0, 0.2f, 0 }) * push;
}
