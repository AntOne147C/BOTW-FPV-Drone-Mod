#pragma once
#include <algorithm>

#include "drone.h"

// Keeps the view on an enemy, like Link's bow: the camera of the drone turns to it, and the nose follows. Without
// anything about Cemu.
class LockOn {
public:
    static constexpr float kReach = 120, kNarrow = 0.85f, kWide = 1.6f; // m, rad

    // About the whole picture. How good an enemy is to lock on, less is better: the closest to the middle of the picture. Negative = no.
    static float rank(const DronePose& eye, Vec3 at) {
        const Vec3 away = at - eye.pos;
        const float distance = length(away);
        if (!(distance > 0.5f && distance < kReach)) return -1;
        const float angle = std::acos(std::clamp(dot(away, eye.fwd) / distance, -1.0f, 1.0f));
        // Very near, it may be anywhere around: the drone went past it
        if (angle > (distance < 15 ? kWide : kNarrow)) return -1;
        return angle + distance * 0.003f;
    }

    void reset() { *this = {}; }
    // Every step. at = where the enemy is, null = none any more
    void update(const DronePose& camera, const Vec3* at, float dt) {
        if (at) {
            const Vec3 wanted = normalize(*at - camera.pos, camera.fwd);
            m_gaze = m_share > 0 ? toward(m_gaze, wanted, 1 - std::exp(-dt / 0.05f)) : wanted;
        }
        m_share = std::clamp(m_share + (at ? dt / 0.25f : -dt / 0.3f), 0.0f, 1.0f);
    }
    float share() const { return m_share * m_share * (3 - 2 * m_share); } // 0 = the camera is the drone's, 1 = on the enemy
    // The camera of the drone, turned
    DronePose look(DronePose camera) const {
        if (m_share <= 0) return camera;
        const float angle = std::acos(std::clamp(dot(camera.fwd, m_gaze), -1.0f, 1.0f)) * share();
        const Vec3 axis = normalize(cross(camera.fwd, m_gaze), camera.up);
        camera.fwd = normalize(rotate(camera.fwd, axis, angle));
        camera.up = rotate(camera.up, axis, angle);
        camera.up = normalize(camera.up - camera.fwd * dot(camera.up, camera.fwd));
        return camera;
    }
    // What the yaw stick has to do for the nose to follow. The pilot's own goes on top of it.
    float yaw(const DronePose& drone) const {
        const float ahead = std::hypot(drone.fwd.x, drone.fwd.z), flat = std::hypot(m_gaze.x, m_gaze.z);
        if (m_share <= 0 || ahead < 0.3f || flat < 0.15f) return 0; // it is right below: any heading will do
        const float turn = std::atan2(drone.fwd.x * m_gaze.z - drone.fwd.z * m_gaze.x, drone.fwd.x * m_gaze.x + drone.fwd.z * m_gaze.z);
        return std::clamp(turn * 1.8f, -1.0f, 1.0f) * m_share;
    }

private:
    static Vec3 toward(Vec3 from, Vec3 to, float part) {
        const float angle = std::acos(std::clamp(dot(from, to), -1.0f, 1.0f));
        return normalize(rotate(from, normalize(cross(from, to), { 0, 1, 0 }), angle * part));
    }

    Vec3 m_gaze{ 0, 0, -1 };
    float m_share = 0;
};
