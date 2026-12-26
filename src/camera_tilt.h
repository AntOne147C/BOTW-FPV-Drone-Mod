#pragma once
#include <algorithm>
#include <cmath>

// The angle of the camera on the drone: it turns for as long as a button is held, and starts and stops softly.
class CameraTilt {
public:
    static constexpr float kFastest = 55, kSoft = 0.12f; // degrees/s, s

    // way: 1 = up, -1 = down, 0 = let go. setting = what the menu shows, it may have changed it. True once it has just stopped.
    bool update(float way, int& setting, int lowest, int highest, float dt) {
        if (setting != static_cast<int>(std::lround(m_angle))) {
            m_angle = static_cast<float>(setting);
            m_speed = 0;
        }
        const bool before = m_moving;
        m_speed += (way * kFastest - m_speed) * std::min(1.0f, dt / kSoft);
        if (way == 0 && std::fabs(m_speed) < 1) m_speed = 0;
        m_moving = m_speed != 0;
        m_angle = std::clamp(m_angle + m_speed * dt, static_cast<float>(lowest), static_cast<float>(highest));
        setting = static_cast<int>(std::lround(m_angle));
        return before && !m_moving;
    }
    float angle() const { return m_angle; }

private:
    float m_angle = 20, m_speed = 0;
    bool m_moving = false;
};
