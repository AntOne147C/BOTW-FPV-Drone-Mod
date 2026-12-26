#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "strike.h"
#include "vec.h"

// The boomerangs that circle the drone: they leave it, share its ring, and come back to it at the end. Without anything about Cemu.
class Orbit {
public:
    static constexpr float kTime = 10, kLeaves = 0.35f; // s, and to reach the ring or to come back from it
    static constexpr float kRadius = 2.3f, kBelow = 0.4f; // m, low enough to see them from above
    static constexpr float kTurn = 7.5f, kSpin = 24; // rad/s, around the drone and around themselves
    static constexpr float kCharge = 0.1f, kWait = 0.35f; // s, between two of them
    static constexpr float kReach = 0.55f; // m, of a blade
    static constexpr int kMost = 8;

    struct One {
        uint32_t actor = 0;
        float age = 0;
        float angle = 0; // on the ring, before it turns
        Placement place;
        bool placed = false;
        float out() const { return std::clamp(std::min(age, kTime - age) / kLeaves, 0.0f, 1.0f); } // 0 = at the drone, 1 = on the ring
        bool over() const { return age >= kTime; }
    };
    std::vector<One> ones;

    bool full() const { return ones.size() >= kMost; }
    bool has(uint32_t actor) const { return std::any_of(ones.begin(), ones.end(), [&](const One& one) { return one.actor == actor; }); }
    // It leaves in the direction the drone looks at
    void add(uint32_t actor, Vec3 ahead) {
        One one;
        one.actor = actor;
        one.angle = around(std::atan2(ahead.x, ahead.z) - m_turned);
        ones.insert(std::upper_bound(ones.begin(), ones.end(), one, [](const One& a, const One& b) { return a.angle < b.angle; }), one);
    }
    void step(float dt) {
        m_turned = around(m_turned + kTurn * dt);
        m_spun = around(m_spun + kSpin * dt);
        for (One& one : ones) one.age += dt;
        if (ones.empty()) return;
        // The same room for each: every one goes slowly to its share of the ring, in the order they already have.
        const float share = kFull / ones.size();
        float base = 0;
        for (size_t i = 0; i < ones.size(); ++i) base += (ones[i].angle - i * share) / ones.size();
        for (size_t i = 0; i < ones.size(); ++i) ones[i].angle += (base + i * share - ones[i].angle) * std::min(1.0f, 5 * dt);
    }
    // Where it is: flat, its middle on the ring. box = its own
    Placement placeOf(const One& one, Vec3 drone, const Box& box) const {
        const float angle = one.angle + m_turned, out = one.out();
        const Vec3 away{ std::sin(angle), 0, std::cos(angle) }, size = box.max - box.min, middle = (box.min + box.max) * 0.5f;
        const int flat = size.x <= size.y && size.x <= size.z ? 0 : size.y <= size.z ? 1 : 2; // the axis it is thinnest along
        Placement place;
        const Vec3 up = normalize(Vec3{ 0, 1, 0 } - away * 0.25f), side = normalize(cross(up, away)), ahead = cross(side, up);
        place.axes[flat] = up;
        place.axes[(flat + 1) % 3] = side * std::cos(m_spun) + ahead * std::sin(m_spun);
        place.axes[(flat + 2) % 3] = cross(place.axes[flat], place.axes[(flat + 1) % 3]);
        place.pos = drone + away * (kRadius * out) - Vec3{ 0, kBelow * out, 0 };
        place.pos = place.pos - (place.axes[0] * middle.x + place.axes[1] * middle.y + place.axes[2] * middle.z);
        return place;
    }

private:
    static constexpr float kFull = 6.2831853f;
    static float around(float angle) { return angle - kFull * std::floor(angle / kFull); }
    float m_turned = 0, m_spun = 0;
};
