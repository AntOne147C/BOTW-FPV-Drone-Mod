#pragma once
#include <algorithm>

// The game hides the world behind a black or white screen (between the shots of a scene, while it loads...), which is
// under what the mod draws: all of that has to go away with the world, and to come back with it.
class Blackout {
public:
    enum class Phase { None, Closing, Shut, Opening }; // as the game numbers them, seen from the world

    void update(Phase phase, float dt) {
        m_opening = phase == Phase::Opening ? m_opening + dt : 0;
        const bool there = phase == Phase::None || m_opening > kWait;
        m_shown = std::clamp(m_shown + (there ? dt : -dt) / kTime, 0.0f, 1.0f);
        if (phase == Phase::Shut) m_shown = 0;
    }
    float shown() const { return m_shown; } // 1 = nothing is hidden

private:
    static constexpr float kTime = 0.35f, kWait = 0.5f; // s
    float m_shown = 1, m_opening = 0;
};
