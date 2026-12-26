#pragma once
#include <algorithm>
#include <cmath>
#include <cstring>

#include "vec.h"

// The magnetic beam under the drone: once on, it catches the first one below, lifts it and carries it until it is turned off.
class Magnet {
public:
    static constexpr float kReach = 16, kTop = 0.35f, kSpread = 0.16f; // m, m, m wider per metre
    static constexpr float kGap = 0.45f; // m, between the drone and what it carries

    static float width(float below) { return kTop + kSpread * below; }

    // How good someone is to catch, less is better. Negative = out of the beam. ground = m below the drone, negative = none
    static float rank(Vec3 drone, Vec3 feet, float height, float ground) {
        const float below = drone.y - (feet.y + height * 0.5f), away = std::hypot(feet.x - drone.x, feet.z - drone.z);
        if (!(below > 0.2f) || below > kReach || !(away < width(below) + 1.4f)) return -1;
        if (ground >= 0 && drone.y - feet.y > ground + height + 2) return -1; // under the floor
        return below + away * 2;
    }

    // The balls of the game, from the orbs of the shrines to the big iron, stone or spiked ones, and the round rocks above
    // the camps. Not what goes with them (BallSwitch, BallDoor...), nor what enemies throw or breathe.
    static bool isBall(const char* name) {
        if (std::strstr(name, "PushRock") || std::strstr(name, "RockRoll")) return true;
        for (const char* not_ : { "Assassin", "Priest", "YunBo", "Kakariko", "Flame", "Fire", "Ice", "Thunder", "Grudge", "Water", "Npc_", "Enemy_" }) if (std::strstr(name, not_)) return false;
        for (const char* at = std::strstr(name, "Ball"); at != nullptr; at = std::strstr(at + 4, "Ball")) if (at[4] == 0 || at[4] == '_') return true;
        return false;
    }

    void turn(bool on) {
        m_on = on;
        m_holds = false;
    }
    void take(Vec3 feet) {
        m_holds = true;
        m_feet = feet;
        m_vel = {};
        m_time = 0;
    }
    void drop() { turn(false); }

    // Where the feet of what it carries are now. radius and velocity = the drone's
    Vec3 carry(Vec3 drone, Vec3 velocity, float radius, float height, float dt) {
        m_time += dt;
        Vec3 behind = velocity * -0.05f; // it swings a little behind
        if (const float far_ = length(behind); far_ > 0.8f) behind = behind * (0.8f / far_);
        const Vec3 rest = drone + velocity * dt - Vec3{ 0, radius + kGap + height, 0 } + Vec3{ behind.x, 0, behind.z } - m_feet - velocity * dt;
        const float left = length(rest), fastest = (2 + 9 * m_time) * dt; // gently at first
        const float share = left > 1e-4f ? std::min(1 - std::exp(-7 * dt), fastest / left) : 0;
        const Vec3 before = m_feet;
        m_feet = m_feet + velocity * dt * std::min(1.0f, m_time * 2) + rest * share;
        if (dt > 1e-4f) m_vel = m_vel + ((m_feet - before) * (1 / dt) - m_vel) * std::min(1.0f, dt * 10);
        return m_feet;
    }
    // Who was thrown flies like a stone: their own thoughts would stop them at once. At most a step every 0.05 s
    struct Flight {
        static constexpr float kMiddle = 0.9f; // m, above the feet
        Vec3 at, speed;                        // of the feet
        float time = 0;
        bool landed = false;
        Vec3 from() const { return at + Vec3{ 0, kMiddle, 0 }; }
        Vec3 look(float dt) const { // from there: the next step, and half a body more
            const Vec3 ahead = normalize(speed, { 0, -1, 0 });
            return speed * dt + ahead * (0.4f + (kMiddle - 0.4f) * std::fabs(ahead.y));
        }
        void step(bool hit, Vec3 where, float dt) {
            const Vec3 ahead = normalize(speed, { 0, -1, 0 });
            time += dt;
            if (hit || time > 8) {
                landed = true;
                if (hit) at = ahead.y < -0.3f ? Vec3{ where.x, where.y + 0.02f, where.z } : where - ahead * 0.5f - Vec3{ 0, kMiddle, 0 };
                return;
            }
            speed.y = std::max(-40.0f, speed.y - 16 * dt);
            at = at + speed * dt;
        }
    };

    // Opens and closes softly, for the picture
    void update(float dt) {
        m_share = std::clamp(m_share + (m_on ? dt / 0.35f : -dt / 0.25f), 0.0f, 1.0f);
        m_grip = std::clamp(m_grip + (m_holds ? dt / 0.4f : -dt / 0.3f), 0.0f, 1.0f);
    }

    bool on() const { return m_on; }
    bool holds() const { return m_holds; }
    float share() const { return m_share; }
    float grip() const { return m_grip; }
    Vec3 velocity() const { return m_vel; }

private:
    bool m_on = false, m_holds = false;
    Vec3 m_feet, m_vel;
    float m_time = 0, m_share = 0, m_grip = 0;
};
