#pragma once
#include <algorithm>

#include "drone.h"
#include "drone_model.h"

// Follows the drone from behind, for the third-person view. It turns with the drone's heading but
// never flips with it, and comes closer when something stands in between. Never very close:
// the game draws nothing closer than 1 m.
class ChaseCamera {
public:
    bool aims = false; // the drone has a laser
    float beam = 0; // 0..1, the magnetic beam is on: from further and higher, to see what hangs below
    const Vec3* gaze = nullptr; // where to look instead, while an enemy is locked

    void reset(const DronePose& drone) {
        m_ahead = flat(drone.fwd, { 0, 0, -1 });
        m_stretch = m_pitch = 0;
        m_free = 1;
        m_lag = {};
    }

    // Once the drone's step is finished. Then cast ray() and give its result.
    void beginStep(const Drone& drone, float dt) {
        const DronePose& pose = drone.pose();
        const auto turn = [&](Vec3 to, float seconds) {
            const Vec3 target = flat(to, m_ahead);
            const float angle = std::atan2(cross(m_ahead, target).y, dot(m_ahead, target));
            m_ahead = flat(rotate(m_ahead, { 0, 1, 0 }, angle * (1 - std::exp(-dt / seconds))), m_ahead);
        };
        const auto up = [](Vec3 v) { return std::asin(std::clamp(v.y, -1.0f, 1.0f)); };
        // Upside down or nose to the sky, the nose says nothing about where it goes.
        if (gaze) {
            if (std::hypot(gaze->x, gaze->z) > 0.15f) turn(*gaze, 0.1f);
            m_pitch += (std::clamp(up(*gaze), -1.35f, 0.9f) - m_pitch) * (1 - std::exp(-dt / 0.1f));
        } else if (pose.up.y > 0.2f && std::hypot(pose.fwd.x, pose.fwd.z) > 0.2f && drone.control() > 0.5f) {
            turn(pose.fwd, 0.16f);
            // One that shoots is followed where it aims, up and down too.
            const float aim = aims ? std::clamp(up(drone.cameraPose().fwd), -1.2f, 0.5f) : 0.0f;
            m_pitch += (aim - m_pitch) * (1 - std::exp(-dt / 0.16f));
        }
        const float share = std::min(1.0f, length(drone.velocity()) / std::max(1.0f, drone.frame().topSpeed));
        m_stretch += (share - m_stretch) * (1 - std::exp(-dt / 0.35f));
        m_reach = meshOf(modelOf(drone)).reach;
        // Sudden moves show: the camera needs a moment to follow.
        m_unit = 0.25f + m_reach * 1.1f;
        const Vec3 wanted = drone.velocity() * (-0.02f * std::min(1.5f, m_unit / 0.45f));
        m_lag = m_lag + (wanted - m_lag) * (1 - std::exp(-dt / 0.12f));
        const float limit = m_unit * 1.2f;
        if (length(m_lag) > limit) m_lag = normalize(m_lag) * limit;
        m_drone = pose.pos;
        const Vec3 right = normalize(cross(m_ahead, { 0, 1, 0 }));
        m_look = rotate(m_ahead, right, std::max(-1.35f, m_pitch - 0.42f * beam));
        m_above = cross(right, m_look);
        m_low = 1.9f * beam;
        m_offset = m_look * (-m_unit * (4.5f + 2.0f * m_stretch) - 4.5f * beam) + m_above * (m_unit * 1.5f) + m_lag;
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
        return DronePose::lookingAt(pos, m_drone + m_look * (m_unit * 3) + m_above * (m_unit * 0.8f) - Vec3{ 0, m_low, 0 });
    }

private:
    static constexpr float kMargin = 0.12f;
    static Vec3 flat(Vec3 v, Vec3 fallback) { return normalize({ v.x, 0, v.z }, fallback); }
    static Model modelOf(const Drone& drone) { return static_cast<Model>(&drone.frame() - kAirframes); }

    Vec3 m_ahead{ 0, 0, -1 };
    Vec3 m_drone, m_offset{ 0, 0.3f, 1 }, m_lag;
    float m_reach = 0.18f, m_unit = 0.45f, m_stretch = 0, m_free = 1, m_dt = 0, m_pitch = 0, m_low = 0;
    Vec3 m_look{ 0, 0, -1 }, m_above{ 0, 1, 0 };
};
