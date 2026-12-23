#pragma once
#include <algorithm>

#include "drone.h"
#include "drone_model.h"

// Follows the drone from behind, for the third-person view. It turns with the drone's heading but
// never flips with it, and comes closer when something stands in between.
class ChaseCamera {
public:
    void reset(const DronePose& drone) {
        m_ahead = flat(drone.fwd, { 0, 0, -1 });
        m_stretch = 0;
        m_free = 1;
        m_lag = {};
    }

    // Once the drone's step is finished. Then cast ray() and give its result.
    void beginStep(const Drone& drone, float dt) {
        const DronePose& pose = drone.pose();
        // Upside down or nose to the sky, the nose says nothing about where it goes.
        if (pose.up.y > 0.2f && std::hypot(pose.fwd.x, pose.fwd.z) > 0.2f && drone.control() > 0.5f) {
            const Vec3 target = flat(pose.fwd, m_ahead);
            const float angle = std::atan2(cross(m_ahead, target).y, dot(m_ahead, target));
            m_ahead = flat(rotate(m_ahead, { 0, 1, 0 }, angle * (1 - std::exp(-dt / 0.16f))), m_ahead);
        }
        const float share = std::min(1.0f, length(drone.velocity()) / std::max(1.0f, drone.frame().topSpeed));
        m_stretch += (share - m_stretch) * (1 - std::exp(-dt / 0.35f));
        m_reach = meshOf(modelOf(drone)).reach;
        // Sudden moves show: the camera needs a moment to follow.
        const Vec3 wanted = drone.velocity() * (-0.012f * std::min(1.0f, m_reach / 0.18f));
        m_lag = m_lag + (wanted - m_lag) * (1 - std::exp(-dt / 0.12f));
        const float limit = m_reach * 1.2f;
        if (length(m_lag) > limit) m_lag = normalize(m_lag) * limit;
        m_drone = pose.pos;
        m_offset = m_ahead * (-m_reach * (4.5f + 2.0f * m_stretch)) + Vec3{ 0, m_reach * 1.65f, 0 } + m_lag;
        m_dt = dt;
    }
    // A bit longer than needed, so that the camera doesn't touch the wall.
    Ray ray() const { return { m_drone, m_offset * (1 + kMargin / length(m_offset)) }; }
    void rayResult(bool hit, Vec3 hitPos) {
        const float whole = length(m_offset);
        const float room = hit && isFinite(hitPos) ? std::clamp((length(hitPos - m_drone) - kMargin) / whole, 0.12f, 1.0f) : 1.0f;
        // In at once, out slowly.
        m_free = room < m_free ? room : m_free + (room - m_free) * (1 - std::exp(-m_dt / 0.4f));
    }

    DronePose pose() const {
        const Vec3 pos = m_drone + m_offset * m_free;
        return DronePose::lookingAt(pos, m_drone + m_ahead * (m_reach * 3) + Vec3{ 0, m_reach * 0.9f, 0 });
    }

private:
    static constexpr float kMargin = 0.12f;
    static Vec3 flat(Vec3 v, Vec3 fallback) { return normalize({ v.x, 0, v.z }, fallback); }
    static Model modelOf(const Drone& drone) { return static_cast<Model>(&drone.frame() - kAirframes); }

    Vec3 m_ahead{ 0, 0, -1 };
    Vec3 m_drone, m_offset{ 0, 0.3f, 1 }, m_lag;
    float m_reach = 0.18f, m_stretch = 0, m_free = 1, m_dt = 0;
};
