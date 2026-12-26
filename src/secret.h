#pragma once
#include <cstdint>
#include <iterator>

// Up up down down left right left right B A
class SecretCode {
public:
    static constexpr uint32_t kKeys[] = { 0x1, 0x1, 0x4000, 0x4000, 0x2, 0x8000, 0x2, 0x8000, 0x40, 0x10 };
    static constexpr int kSure = 4;        // once these are right, the next ones do nothing else: no video, no map
    static constexpr float kPause = 1.5f;  // s, at most between two keys

    // `pressed`: the buttons that have just gone down. Returns those that the code keeps for itself.
    uint32_t take(uint32_t pressed, float time) {
        m_done = false;
        if (pressed == 0) return 0;
        if (time - m_last > kPause) m_at = 0;
        m_last = time;
        if (pressed != kKeys[m_at]) {
            m_at = pressed != kKeys[0] ? 0 : m_at == 2 ? 2 : 1; // three times up is still a good start
            return 0;
        }
        const bool kept = m_at >= kSure;
        m_done = ++m_at == static_cast<int>(std::size(kKeys));
        if (m_done) m_at = 0;
        return kept ? pressed : 0;
    }
    bool begins() const { return m_at == 1; }
    bool done() const { return m_done; }
    void forget() { m_at = 0, m_done = false; }

private:
    int m_at = 0;
    float m_last = 0;
    bool m_done = false;
};