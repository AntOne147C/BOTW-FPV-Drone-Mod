#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <unordered_map>
#include <utility>

#include "vec.h"

// The Sheikah powers of the drone in flight: one button uses the chosen one, another goes to the next.
enum class Rune { None, RoundBomb, CubeBomb, Magnesis, Stasis, Cryonis, Lightning, Laser, Count };
struct RuneInfo {
    const wchar_t* name;
    float reach;     // m, of those that are aimed
    Vec3 tint, held; // 0..255, of its beam: on its way, then holding
};
inline const RuneInfo& runeInfo(Rune rune) {
    static const Vec3 kBlue{ 95, 215, 240 };
    static const RuneInfo kInfo[] = {
        { L"", 0, { 45, 190, 255 }, { 70, 255, 165 } },
        { L"Round bomb", 0, kBlue, kBlue },
        { L"Cube bomb", 0, kBlue, kBlue },
        { L"Magnesis", 28, { 255, 70, 80 }, { 255, 110, 60 } },
        { L"Stasis", 60, { 255, 205, 60 }, { 255, 225, 110 } },
        { L"Cryonis", 45, { 90, 220, 255 }, { 160, 240, 255 } },
        { L"Lightning", 0, { 255, 208, 92 }, { 255, 208, 92 } },
        { L"Laser", 0, kBlue, kBlue },
    };
    return kInfo[static_cast<int>(rune)];
}
// Where the game's own Cryonis puts its block: a little under the water, to come up below what floats on it.
inline Vec3 iceUnder(Vec3 water) { return water - Vec3{ 0, 0.45f, 0 }; }
inline bool isAimed(Rune rune) { return runeInfo(rune).reach > 0; }

// The power the button uses, among those the drone has
struct RuneChoice {
    struct Has {
        static constexpr uint32_t bit(Rune rune) { return 1u << static_cast<int>(rune); }
        bool weapons = false, runes = false; // the drone is armed, it plays with "Interactions"
        bool out[2] = {};                    // a bomb dropped before changing drones can still be detonated
        bool laser = false;                  // for the radios that have no button for it
        uint32_t found = ~0u;                // those Link received from the shrines
        bool operator()(Rune rune) const {
            const bool known = found & bit(rune);
            switch (rune) {
                case Rune::RoundBomb: return ((weapons || runes) && known) || out[0];
                case Rune::CubeBomb: return ((weapons || runes) && known) || out[1];
                case Rune::Magnesis:
                case Rune::Stasis:
                case Rune::Cryonis: return runes && known;
                case Rune::Lightning: return weapons;
                case Rune::Laser: return weapons && laser;
                default: return false;
            }
        }
    };
    Rune rune = Rune::None;

    void next(const Has& has) {
        constexpr int kCount = static_cast<int>(Rune::Count);
        for (int i = 1; i <= kCount; ++i) {
            const Rune other = static_cast<Rune>((static_cast<int>(rune) + i) % kCount);
            if (has(other)) {
                rune = other;
                return;
            }
        }
        rune = Rune::None;
    }
    // Another drone or other options: maybe it isn't there any more
    void settle(const Has& has) {
        if (!has(rune)) rune = Rune::None, next(has);
    }
};

// What is in plain sight: one ray at a time tells it, so the last answers are kept for a moment.
class Sight {
public:
    // Whether nothing hides it. Asks for a ray when the answer is getting old; a single miss isn't believed.
    bool sees(uint32_t actor, double now) {
        const auto known = m_known.find(actor);
        const double when = known == m_known.end() ? -1 : known->second.when;
        if (now - when > kFresh && (m_asked == 0 || when < m_oldest)) {
            m_asked = actor;
            m_oldest = when;
        }
        return known != m_known.end() && now - when < kKept && known->second.hidden < 2;
    }
    // Who the next ray should go to, 0 = nobody
    uint32_t next() {
        m_oldest = 0;
        return std::exchange(m_asked, 0);
    }
    void tell(uint32_t actor, bool clear, double now) {
        std::erase_if(m_known, [&](const auto& entry) { return now - entry.second.when > kKept; });
        const auto [entry, fresh] = m_known.try_emplace(actor);
        State& state = entry->second;
        state.hidden = clear ? 0 : fresh ? 2 : std::min(state.hidden + 1, 2);
        state.when = now;
    }

private:
    static constexpr double kFresh = 0.12, kKept = 2; // s
    struct State {
        double when = 0;
        int hidden = 0;
    };
    std::unordered_map<uint32_t, State> m_known;
    uint32_t m_asked = 0;
    double m_oldest = 0;
};

// How well something is aimed at, less is better. Negative = it isn't. size = m, across
inline float aimRank(Vec3 eye, Vec3 ahead, Vec3 at, float size, float reach) {
    const Vec3 to = at - eye;
    const float far_ = dot(to, ahead);
    if (!(far_ > 0.3f) || far_ - size * 0.5f > reach) return -1;
    const float beside = std::max(0.0f, length(to - ahead * far_) - size * 0.5f) / far_;
    return beside > 0.22f ? -1 : beside + far_ * 0.002f;
}

// What Magnesis pulls: the game says it with the names of its objects.
inline bool isMetal(const char* name) {
    for (const char* part : { "Iron", "Metal", "Magne", "Steel" }) if (std::strstr(name, part)) return true;
    return false;
}

// How fast to push what Magnesis holds so that it goes where the drone looks. It starts gently.
inline Vec3 magnesisPush(Vec3 now, Vec3 goal, Vec3 carrier, float held) {
    Vec3 speed = (goal - now) * 7;
    if (const float fast = length(speed); fast > 22) speed = speed * (22 / fast);
    return speed * std::min(1.0f, 0.15f + held * 1.7f) + carrier * std::min(1.0f, held * 2);
}