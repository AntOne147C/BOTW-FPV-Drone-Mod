#pragma once

// The button that lands also skips the scenes and closes the map: pressed once too often there, it doesn't land.
class ButtonGuard {
public:
    static constexpr float kPause = 1.2f, kLongest = 3; // s

    // The buttons are the game's, or a menu's
    void busy(double now) { m_busy = m_pressed = now; }
    // It was pressed. True when it is meant for the drone. Someone who goes on pressing it has not seen yet that the scene is over.
    bool lets(double now) {
        if (now - m_busy < kLongest && now - m_pressed < kPause) {
            m_pressed = now;
            return false;
        }
        return true;
    }

private:
    double m_busy = -1000, m_pressed = -1000;
};
