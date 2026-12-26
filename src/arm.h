#pragma once
#include <algorithm>
#include <cmath>

#include "drone.h"
#include "drone_view.h"
#include "vec.h"

// The beam used as an arm: it comes out from under the drone, bends to something, holds it, and goes back in.
class Arm {
public:
    // size = m, how wide it has to be there
    // quick = it moves too fast for a soft arm, like a sword
    void reach(Vec3 at, float size, bool holds, bool quick = false) {
        m_on = true;
        m_quick = quick;
        m_goal = at;
        m_size = size;
        m_holds = holds;
    }
    void release() { m_on = m_holds = false; }
    void reset() { *this = {}; }
    Vec3 tint = BeamView{}.tint, held = BeamView{}.held; // its colours
    bool straight = false; // it goes right there, instead of hanging first
    float strength = 1;    // of its light

    void update(Vec3 from, float dt) {
        m_from = from;
        m_time = std::fmod(m_time + dt, 1000.0f);
        if (m_share <= 0) {
            m_tip = from;
            m_speed = {};
            m_wide = kThin;
            if (!m_on) return;
        }
        constexpr float kQuick = 15, kBack = 11; // of the spring that pulls its end
        const float w = !m_on ? kBack : m_quick ? kQuick + (90 - kQuick) * m_grip : kQuick;
        for (int i = 0; i < 4; ++i) {
            const float step = dt / 4;
            m_speed = m_speed + (((m_on ? m_goal : from) - m_tip) * (w * w) - m_speed * (2 * w)) * step;
            m_tip = m_tip + m_speed * step;
        }
        const float left = length(m_tip - from);
        m_share = std::clamp(m_share + (m_on ? dt / 0.12f : -dt / (left < 0.5f ? 0.12f : 0.7f)), 0.0f, 1.0f);
        m_wide += ((m_on ? m_size : kThin) - m_wide) * (1 - std::exp(-9 * dt));
        m_grip = std::clamp(m_grip + (m_holds ? dt / 0.25f : -dt / 0.25f), 0.0f, 1.0f);
    }

    bool on() const { return m_on; }
    bool out() const { return m_share > 0; }
    bool there() const { return m_on && length(m_tip - m_goal) < 0.1f + 0.15f * m_size; }
    Vec3 tip() const { return m_tip; }

    // For the picture. from = the drone, as it is drawn
    BeamView shape(Vec3 from) const {
        BeamView beam;
        const Vec3 gap = m_tip - from;
        const float far_ = length(gap);
        beam.from = from;
        beam.to = m_tip;
        beam.leave = Vec3{ 0, -0.5f * far_, 0 } + gap * 0.08f; // it hangs, then turns to what it wants
        beam.arrive = Vec3{ gap.x * -0.3f, 0.32f * far_, gap.z * -0.3f };
        if (straight) {
            beam.leave = gap * 0.35f + Vec3{ 0, -0.04f * far_, 0 };
            beam.arrive = gap * -0.35f + Vec3{ 0, 0.03f * far_, 0 };
        }
        beam.tint = tint;
        beam.held = held;
        beam.strength = strength;
        beam.top = 0.11f;
        beam.end = m_wide;
        beam.waist = std::min(0.3f, far_ * 0.08f);
        beam.sway = std::min(0.07f, far_ * 0.015f);
        beam.share = m_share;
        beam.grip = m_grip;
        beam.glow = 0.55f + 0.45f * m_grip;
        beam.way = m_holds ? 1.0f : -1.0f; // it sends its rings out, then pulls
        beam.time = m_time;
        return beam;
    }

private:
    static constexpr float kThin = 0.12f;
    bool m_on = false, m_holds = false, m_quick = false;
    Vec3 m_from, m_goal, m_tip, m_speed;
    float m_size = 0.4f, m_wide = kThin, m_share = 0, m_grip = 0, m_time = 0;
};

// The hand Link holds out in a scene: the beam goes there for him. A hand is never quite still, so it has to come well back
// before the beam does.
class HandOut {
public:
    enum Hand { None, Left, Right };
    Hand update(Vec3 left, Vec3 right, Vec3 waist, Vec3 ahead) {
        const auto far_ = [&](Hand hand) { return dot((hand == Left ? left : right) - waist, ahead); };
        const auto above = [&](Hand hand) { return (hand == Left ? left : right).y - waist.y; };
        if (m_hand != None && (far_(m_hand) < 0.28f || above(m_hand) < -0.1f)) m_hand = None;
        if (m_hand == None) for (const Hand hand : { Left, Right }) if (far_(hand) > 0.42f && above(hand) > 0) m_hand = hand;
        return m_hand;
    }

private:
    Hand m_hand = None;
};

// Where the slate is in a scene: at Link's belt, in his hand, or laid on a pedestal. Once laid, it stays there whatever
// he does, and the beam only comes back when he takes it again.
class SlateWatch {
public:
    void update(Vec3 slate, Vec3 left, Vec3 right, Vec3 waist) {
        const Vec3 hand = length(slate - left) < length(slate - right) ? left : right;
        const float far_ = length(slate - hand), step = length(slate - m_slate);
        const bool belt = length(slate - waist) < 0.45f;
        if (far_ < 0.06f || (belt && (!m_laid || step > 0.05f))) {
            m_laid = false;
            m_taken = !belt;
        } else if (far_ > 0.35f || (m_taken && far_ > 0.1f) || (step < 0.002f && length(hand - m_hand) > 0.003f)) {
            m_laid = true;
        }
        m_held = !m_laid && (far_ < 0.06f || !belt);
        m_slate = slate;
        m_hand = hand;
    }
    // From the beam to the pedestal, and back. there = the beam has reached it
    void move(bool there, float dt) {
        m_wait = m_held && m_grip < 1 ? m_wait + dt : 0;
        if (m_laid) m_grip = std::max(0.0f, m_grip - dt / 0.2f);
        else if (!m_held || there || m_wait > 0.6f) m_grip = std::min(1.0f, m_grip + dt / 0.15f);
    }
    bool laid() const { return m_laid; }
    bool held() const { return m_held; }
    bool rests() const { return m_laid && m_grip <= 0; }
    // rests = where the game has it when it doesn't follow the beam
    Vec3 place(Vec3 tip) {
        if (m_laid) m_rests = m_slate;
        return m_rests + (tip - m_rests) * (m_grip * m_grip * (3 - 2 * m_grip));
    }

private:
    bool m_laid = false, m_held = false;
    bool m_taken = false; // it was in his hand: any further, he let go of it. In some scenes he holds it by its edge
    float m_grip = 1, m_wait = 0;
    Vec3 m_slate, m_hand, m_rests;
};

// In the scenes of the game, the drone is where Link's head would be: that is where they look.
class SceneDrone {
public:
    void begin(const DronePose& from) {
        m_pos = from.pos;
        m_ahead = normalize({ from.fwd.x, 0, from.fwd.z }, { 0, 0, 1 });
        m_speed = {};
        m_time = 0;
    }
    void jump(Vec3 to) {
        m_pos = to;
        m_speed = {};
    }
    // Where Link's head would be
    static Vec3 over(Vec3 head) { return head + Vec3{ 0, 0.1f, 0 }; }
    // Beside the panel the game shows in the middle, close to its camera
    static Vec3 beside(const DronePose& camera, float fieldOfView) {
        const float far_ = 1.15f, half = std::tan(fieldOfView / 2) * far_;
        return camera.pos + camera.fwd * far_ - cross(camera.fwd, camera.up) * (half * 1.18f) + camera.up * (half * 0.3f);
    }
    void update(Vec3 goal, Vec3 ahead, float dt) {
        m_time += dt;
        if (!(length(goal - m_pos) < (m_time < 2 ? kFromSky : kFar))) { // the scene goes on somewhere else
            m_pos = goal;
            m_speed = {};
        }
        constexpr float w = 9;
        const Vec3 before = m_speed;
        for (int i = 0; i < 4; ++i) {
            const float step = dt / 4;
            m_speed = m_speed + ((goal - m_pos) * (w * w) - m_speed * (2 * w)) * step;
            m_pos = m_pos + m_speed * step;
        }
        if (dt > 1e-4f) m_push = m_push + ((m_speed - before) * (1 / dt) - m_push) * std::min(1.0f, dt * 6);
        const Vec3 flat = normalize({ ahead.x, 0, ahead.z }, m_ahead);
        m_ahead = normalize(m_ahead + (flat - m_ahead) * (1 - std::exp(-7 * dt)), flat);
    }
    // It never stands quite still, and leans the way it goes.
    DronePose pose() const {
        DronePose pose;
        const float t = m_time;
        pose.pos = m_pos + Vec3{ std::sin(t * 1.3f) * 0.02f, std::sin(t * 2.1f) * 0.03f, std::cos(t * 1.1f) * 0.02f };
        Vec3 lean = m_push * 0.05f;
        if (const float far_ = length(lean); far_ > 0.4f) lean = lean * (0.4f / far_);
        const Vec3 up = normalize(Vec3{ lean.x + std::sin(t * 1.7f) * 0.03f, 1, lean.z + std::cos(t * 1.9f) * 0.03f });
        pose.fwd = normalize(m_ahead - up * dot(m_ahead, up), m_ahead);
        pose.up = up;
        return pose;
    }

private:
    static constexpr float kFar = 9, kFromSky = 90;
    Vec3 m_pos, m_speed, m_push, m_ahead{ 0, 0, 1 };
    float m_time = 0;
};
