#pragma once
#include <algorithm>
#include <cmath>

#include "drone.h"
#include "vec.h"

// What the drone does with itself while it uses something: it greets people, bows to statues, settles on a bed.
// It only shows on the drone, never in the picture of its own camera.
class Gesture {
public:
    enum class Kind {
        None,
        Hold,   // the beam holds what is used: a handle, a stand, a console
        Scan,   // the beam reads it, line after line
        Show,   // the beam lifts it and turns it round, to see what is for sale
        Greet,  // two nods
        Bow,    // nose down, for as long as it lasts
        Settle, // it goes down, and stays there
    };
    static bool usesBeam(Kind kind) { return kind == Kind::Hold || kind == Kind::Scan || kind == Kind::Show; }

    void begin(Kind kind) {
        m_kind = kind;
        m_time = 0;
        m_on = kind != Kind::None;
    }
    void end() { if (m_kind != Kind::Greet) m_on = false; } // a nod is always finished
    Kind kind() const { return m_kind; }

    void update(float dt) {
        m_time += dt;
        const float goal = m_on && (m_kind == Kind::Bow || m_kind == Kind::Settle) ? 1.0f : 0.0f;
        m_share += (goal - m_share) * (1 - std::exp(-9 * dt));
        if (m_kind == Kind::Greet && m_time > kGreet) m_on = false;
        if (m_on || m_share > 0.01f) return;
        m_share = 0;
        m_kind = Kind::None;
    }

    // The drone as it is seen
    DronePose apply(DronePose pose) const {
        float dip = 0, down = 0; // rad, m
        if (m_kind == Kind::Greet && m_time < kGreet) {
            const float s = std::sin(m_time / kGreet * 2 * 3.14159f);
            dip = 0.42f * s * s * (m_time < kGreet / 2 ? 1.0f : 0.6f);
            down = 0.05f * s * s;
        } else if (m_kind == Kind::Bow) {
            const float breath = 0.5f - 0.5f * std::cos(std::max(0.0f, m_time - 0.6f) * 1.6f); // again and again, slowly
            dip = (0.5f + 0.25f * breath) * m_share;
            down = (0.16f + 0.1f * breath) * m_share;
        } else if (m_kind == Kind::Settle) {
            down = 0.3f * m_share;
        }
        if (dip == 0 && down == 0) return pose;
        const Vec3 fwd = pose.fwd * std::cos(dip) - pose.up * std::sin(dip), up = pose.up * std::cos(dip) + pose.fwd * std::sin(dip);
        pose.fwd = fwd;
        pose.up = up;
        pose.pos = pose.pos - Vec3{ 0, down, 0 };
        return pose;
    }

    // Where the beam reads now. across = the way the lines go, half = half their length, m
    static Vec3 reads(Vec3 middle, Vec3 across, float half, float time) {
        constexpr float kLine = 0.38f; // s
        const float line = std::floor(time / kLine), along = time / kLine - line;
        const float x = (std::fmod(line, 2.0f) < 1 ? along : 1 - along) * 2 - 1; // back and forth
        return middle + across * (x * half) + Vec3{ 0, half * (0.55f - 0.32f * std::fmod(line, 4.0f)), 0 };
    }

    static constexpr float kGreet = 0.75f; // s
    static constexpr float kBefore = 0.45f; // s before the game is told: its camera then goes elsewhere, often to where the drone is

private:
    Kind m_kind = Kind::None;
    bool m_on = false;
    float m_time = 0, m_share = 0;
};
