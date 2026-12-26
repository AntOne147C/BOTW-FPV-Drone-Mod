#pragma once
#include <cmath>

#include "drone.h"
#include "vec.h"

// Keeps Link near the drone so the game keeps streaming the world around both of them, and brings him
// back exactly where he was. When the drone gets far enough, he is put on the ground (or the water)
// right below it. Without anything below he stays where he is and FlightArea holds the drone back.
class LinkFollower {
public:
    static constexpr float kMaxDistance = 60.0f;   // horizontal, before Link is moved
    static constexpr float kNearDistance = 3.0f;   // same, while an enemy is after the drone: the game sends it to Link
    static constexpr float kHuntTime = 15.0f;      // s, an enemy that stopped noticing the drone gives up
    static constexpr float kHomeShare = 0.75f;     // closer than this share of it to his place, Link goes back to it
    static constexpr float kProbeDepth = 1500.0f;
    static constexpr float kCooldown = 0.25f;      // lets the game catch up with the last move
    static constexpr float kClearance = 0.1f;
    static constexpr float kReturnStep = 100.0f;   // per frame; far below the 500 m the game tolerates
    static constexpr int kSolidFrames = 10;        // ground seen that many frames in a row: it is loaded
    static constexpr float kReturnTimeout = 10.0f; // game time, loading screens don't count

    // The drone acts for him: he stays right under it, and there when it lands. Else he goes back to his place.
    bool rides = false;
    static constexpr float kRideDistance = 0.45f, kRideHigh = 12.0f, kReach = 6.0f, kStep = 2.5f; // horizontal, near the ground and above kReach
    // With that, he still stays at his place, seen, until the drone needs him or goes too far. Then he goes back to it.
    bool waits = false;
    static constexpr float kNeeded = 0.4f, kIdle = 2.0f; // s, something to use is in front of the drone, then nothing any more
    static constexpr float kLeft = 8.0f, kBeside = 4.0f, kClose = 5.0f; // m, the drone is that close to what it came for
    bool called = false; // he is needed now, wherever the drone is
    bool hangs = false; // there is no ground at what he goes to: he is held right there, in the air
    float slack = 0, climb = 0; // m, how far from there he may be, and above it: he climbs a wall by himself

    void takeOff(Vec3 home) {
        *this = {};
        m_home = home;
    }

    // The drone has been somewhere else than above him.
    bool left(Vec3 drone) { return m_left = m_left || std::hypot(drone.x - m_home.x, drone.z - m_home.z) > kLeft; }

    // The drone is still using something.
    void need() { m_idle = 0; }

    // An enemy noticed the drone.
    void hunted() { m_hunt = kHuntTime; }

    // One frame of flight, after the drone's own step. Link stays visible at his place as long as he can.
    // before: `drone` is the place in front of something to use, maybe on a ledge high above him
    void beginStep(Vec3 link, Vec3 drone, float dt, bool before = false) {
        const float free = m_hunt > 0 ? kNearDistance : kMaxDistance;
        m_needed = before ? m_needed + dt : 0;
        m_idle = before || called ? 0 : m_idle + dt;
        const bool stays = waits && !called && (m_away ? m_idle > kIdle && length(drone - m_home) < free * kHomeShare : m_needed < kNeeded);
        const bool near_ = rides && !stays;
        before = before && !stays;
        m_hanging = before && hangs;
        const bool under = before && drone.y - link.y > kStep;
        const float maxDistance = near_ && before ? kRideDistance : near_ ? (drone.y - link.y < kReach ? kRideDistance : kRideHigh) : free;
        m_hunt -= dt;
        m_wait -= dt;
        m_probe = Probe::None;
        m_moving = false;
        if (m_hanging) {
            m_target = drone;
            const Vec3 off = link - drone;
            m_moving = length({ off.x, 0, off.z }) > slack || off.y < -slack || off.y > slack + climb;
            m_away = true;
            m_wait = 0;
            return;
        }
        if (m_wait > 0) return;
        if (m_away && !near_ && length(drone - m_home) < maxDistance * kHomeShare) {
            m_probe = Probe::Home;
        } else if (under || std::hypot(drone.x - link.x, drone.z - link.z) > maxDistance) {
            m_probe = Probe::Below;
            m_from = drone;
        } else {
            return;
        }
        m_wait = under ? 0.5f : near_ ? 0.08f : kCooldown; // there may be no ground up there
    }

    // End of a flight during which Link was moved: he and the camera travel back together, so the game
    // never sees them far apart. Then he is held in place until the ground under him is loaded.
    void startReturn(Vec3 from) {
        m_returning = true;
        m_travel = from;
        m_solid = 0;
        m_held = 0;
    }

    // One frame of the way back. False once Link can be released.
    bool beginReturnStep(float dt) {
        m_probe = Probe::None;
        const Vec3 rest = m_home - m_travel;
        const float distance = length(rest);
        if (distance > kReturnStep) {
            m_travel = m_travel + rest * (kReturnStep / distance);
        } else {
            m_travel = m_home;
            m_held += dt;
            if (m_solid >= kSolidFrames || m_held > kReturnTimeout) {
                m_returning = false;
                m_away = false;
                return false;
            }
            m_probe = Probe::Home;
        }
        m_target = m_travel + Vec3{ 0, kClearance, 0 };
        m_moving = true;
        return true;
    }

    bool nextRay(Ray& out) const {
        if (m_probe == Probe::Below) out = { m_from, { 0, -kProbeDepth, 0 } };
        if (m_probe == Probe::Home) out = { m_home + Vec3{ 0, 1, 0 }, { 0, -3, 0 } };
        return m_probe != Probe::None;
    }

    void rayResult(bool hit, Vec3 hitPos) {
        const Probe probe = m_probe;
        m_probe = Probe::None;
        hit = hit && isFinite(hitPos);
        if (m_returning) {
            m_solid = hit ? m_solid + 1 : 0;
        } else if (hit) {
            m_target = (probe == Probe::Home ? m_home : hitPos) + Vec3{ 0, kClearance, 0 };
            m_moving = true;
            m_away = probe != Probe::Home;
        }
    }

    // True when Link's feet have to be moved to `feet` this frame.
    bool takeMove(Vec3& feet) {
        const bool moving = m_moving;
        m_moving = false;
        if (moving) feet = m_target;
        return moving;
    }

    // Link isn't where the player left him: he must be hidden and protected.
    bool away() const { return m_away; }
    bool hanging() const { return m_hanging && !m_returning; }
    bool returning() const { return m_returning; }
    Vec3 home() const { return m_home; }
    Vec3 travelPosition() const { return m_travel; }

private:
    enum class Probe { None, Below, Home };

    Vec3 m_home, m_from, m_target, m_travel;
    float m_wait = 0, m_held = 0, m_hunt = 0, m_needed = 0, m_idle = 0;
    int m_solid = 0;
    Probe m_probe = Probe::None;
    bool m_moving = false, m_away = false, m_returning = false, m_left = false, m_hanging = false;
};
