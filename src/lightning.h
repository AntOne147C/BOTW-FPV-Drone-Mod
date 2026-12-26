#pragma once
#include <algorithm>
#include <cmath>

#include "vec.h"

// The lightning the pilot calls on the drone: sparks first, as on Link's metal, then it strikes. The timing and what
// it does, without anything about Cemu.
class Lightning {
public:
    static constexpr float kChargeTime = 2.4f, kCoolTime = 5; // s

    // Every step, true when it strikes
    bool update(bool asked, float dt) {
        m_cooling = std::max(0.0f, m_cooling - dt / kCoolTime);
        if (m_charge <= 0) {
            if (asked && m_cooling <= 0) m_charge = 0.001f;
            return false;
        }
        m_charge += dt / kChargeTime;
        if (m_charge < 1) return false;
        m_charge = 0;
        m_cooling = 1;
        return true;
    }
    float untilSparks() const { return 0.42f - 0.32f * m_charge; } // s between two of them, faster and faster
    float charge() const { return m_charge; }   // 0 = idle, up to 1
    float cooling() const { return m_cooling; } // 1..0

    // Its power, in %, counts for everything: how far it hurts, how fast it throws the drone, and the damage.
    // A hundred times the damage is not a hundred times further.
    static float reach(int power) { return 15 * std::pow(power / 100.0f, 0.4f); }  // m: 6 at x 0.1, 95 at x 100
    static float boost(int power) { return 60 * std::pow(power / 100.0f, 0.4f); }  // m/s: 24 at x 0.1, 379 at x 100
    // What an enemy so far away loses, in the game's points: a red Bokoblin has 13.
    static int damage(float distance, int power) {
        if (!(distance < reach(power))) return 0;
        return std::max(1, static_cast<int>(std::lround((150 - 110 * distance / reach(power)) * power / 100)));
    }

private:
    float m_charge = 0, m_cooling = 0;
};
