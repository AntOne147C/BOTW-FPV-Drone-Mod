#include "sound.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace {
constexpr float kTurn = 6.2831853f;
constexpr float kStep = 1.0f / SoundMixer::kRate;

float glide(float seconds) { return 1 - std::exp(-kStep / seconds); }
float decay(float t, float seconds) { return std::exp(-t / seconds); }
float tone(float t, float hertz) { return std::sin(kTurn * hertz * t); }
// A note with soft edges, silent outside of from..from + length
float note(float t, float from, float length, float hertz) {
    const float u = t - from;
    if (u < 0 || u > length) return 0;
    const float edge = std::min(1.0f, std::min(u / 0.004f, (length - u) / 0.012f));
    return edge * (tone(u, hertz) + 0.3f * tone(u, hertz * 2) + 0.12f * tone(u, hertz * 3));
}
}

float SoundMixer::noise() {
    m_seed = m_seed * 1664525u + 1013904223u;
    return static_cast<float>(static_cast<int32_t>(m_seed)) / 2147483648.0f;
}

void SoundMixer::scene(const SoundScene& scene) {
    std::scoped_lock lock(m_mutex);
    m_scene = scene;
    m_age = 0;
}

void SoundMixer::play(Cue cue, float strength) {
    std::scoped_lock lock(m_mutex);
    if (m_voices.size() < 12) m_voices.push_back({ cue, std::clamp(strength, 0.0f, 1.0f), 0, 1 + 0.12f * noise() });
}

void SoundMixer::record(Cue cue, std::vector<float> samples) {
    std::scoped_lock lock(m_mutex);
    std::erase_if(m_voices, [cue](const Voice& v) { return v.cue == cue; });
    m_recorded[static_cast<int>(cue)] = std::move(samples);
}

// One sample of a short sound.
float SoundMixer::voice(const Voice& v, bool& over) {
    if (const std::vector<float>& own = m_recorded[static_cast<int>(v.cue)]; !own.empty()) {
        over = static_cast<size_t>(v.at) + 1 >= own.size();
        return static_cast<size_t>(v.at) < own.size() ? own[v.at] : 0;
    }
    const float t = static_cast<float>(v.at) * kStep;
    float length = 0.3f, out = 0;
    switch (v.cue) {
        case Cue::TakeOff: // the motors sing when they get their power, like real ones
            length = 0.42f;
            out = 0.16f * (note(t, 0, 0.09f, 1046.5f) + note(t, 0.12f, 0.09f, 1318.5f) + note(t, 0.24f, 0.15f, 1568));
            break;
        case Cue::Landing:
            length = 0.36f;
            out = 0.14f * (note(t, 0, 0.1f, 1318.5f) + note(t, 0.14f, 0.18f, 880));
            break;
        case Cue::Crash: { // light and dry: a carbon frame that knocks, then its props and screws rattle
            length = 0.4f;
            constexpr float kKnock[][3] = { { 233, 0.024f, 1.0f }, { 587, 0.016f, 0.8f }, { 1129, 0.011f, 0.6f }, { 1873, 0.008f, 0.45f }, { 2917, 0.006f, 0.35f }, { 4391, 0.004f, 0.25f } };
            constexpr float kHits[][2] = { { 0, 1 }, { 0.031f, 0.32f }, { 0.074f, 0.24f }, { 0.109f, 0.13f }, { 0.163f, 0.07f } }; // when, how hard
            const float hard = v.strength;
            for (const auto& [from, share] : kHits) {
                const float u = t - from;
                if (u < 0) continue;
                const bool first = from == 0;
                const float force = first ? 1.0f : share * (0.3f + 1.2f * hard); // the rattle of the big ones
                float knock = 0;
                for (const auto& [hertz, seconds, level] : kKnock) {
                    if (first || hertz > 1000) knock += level * tone(u, hertz * v.pitch * (1 + from)) * decay(u, seconds * (0.8f + 0.7f * hard));
                }
                out += force * (0.34f * knock + 0.6f * noise() * decay(u, first ? 0.003f + 0.006f * hard : 0.002f));
            }
            out *= std::min(1.0f, t / 0.0005f) * (0.2f + 0.8f * hard);
            break;
        }
        case Cue::Ram:
            length = 0.5f;
            out = (0.4f + 0.6f * v.strength) * (0.9f * tone(t, 48 + 90 * decay(t, 0.04f)) * decay(t, 0.09f) + 0.45f * noise() * decay(t, 0.02f));
            break;
        case Cue::BombRelease: { // a latch opens, then it glows
            length = 0.6f;
            const float latch = 0.5f * noise() * decay(t, 0.006f) + 0.4f * tone(t, 190) * decay(t, 0.03f);
            const float glow = t < 0.05f ? 0 : (tone(t, 740) + 0.6f * tone(t, 1108.7f) + 0.35f * tone(t, 1480)) * std::min(1.0f, (t - 0.05f) / 0.02f) * decay(t - 0.05f, 0.11f);
            out = latch + 0.13f * glow;
            break;
        }
        case Cue::BombDetonate:
            length = 0.22f;
            out = 0.16f * (note(t, 0, 0.05f, 1480) + note(t, 0.07f, 0.12f, 1975.5f));
            break;
        case Cue::BombRefused:
            length = 0.26f;
            out = 0.2f * (note(t, 0, 0.09f, 196) + note(t, 0.13f, 0.11f, 164.8f));
            break;
        case Cue::LaserCharge: { // climbs, and beats faster and faster
            length = 0.68f;
            const float share = t / length, climb = std::log(5.0f);
            const float phase = kTurn * 330 * length / climb * (std::exp(climb * share) - 1);
            const float beat = 0.6f + 0.4f * std::sin(kTurn * (7 * t + 16 * t * t));
            const float edge = std::min(1.0f, std::min(t / 0.02f, std::max(0.0f, length - t) / 0.02f));
            out = 0.17f * edge * (0.35f + 0.65f * share) * beat * (std::sin(phase) + 0.35f * std::sin(2 * phase + 0.3f) + 0.25f * std::sin(3.01f * phase));
            break;
        }
        case Cue::LaserShot: { // a bright crack that falls, then it hums away
            length = 0.65f;
            const float fall = 14, phase = kTurn * (150 * t + 2300 / fall * (1 - std::exp(-fall * t)));
            const float ray = (std::sin(phase + 1.6f * std::sin(phase * 0.51f)) + 0.4f * std::sin(2.02f * phase)) * decay(t, 0.11f);
            out = std::min(1.0f, t / 0.001f) * (0.38f * ray + 0.35f * noise() * decay(t, 0.018f) + 0.25f * tone(t, 74) * decay(t, 0.1f));
            break;
        }
        case Cue::Tilt:
            length = 0.03f;
            out = 0.22f * (tone(t, 1900) * decay(t, 0.004f) + 0.4f * noise() * decay(t, 0.002f));
            break;
        case Cue::Switch:
            length = 0.09f;
            out = 0.13f * note(t, 0, 0.07f, 1174.7f);
            break;
        case Cue::LockOn:
            length = 0.14f;
            out = 0.14f * (note(t, 0, 0.04f, 1568) + note(t, 0.05f, 0.08f, 2093));
            break;
        case Cue::MagnetOn: // a coil that charges
        case Cue::MagnetOff: {
            length = 0.5f;
            const float share = t / length, up = v.cue == Cue::MagnetOn ? share : 1 - share;
            const float phase = kTurn * (v.cue == Cue::MagnetOn ? 90 * t + 260 * t * t : 350 * t - 260 * t * t);
            const float edge = std::min(1.0f, std::min(t / 0.03f, std::max(0.0f, length - t) / 0.12f));
            out = 0.2f * edge * (0.4f + 0.6f * up) * (std::sin(phase) + 0.5f * std::sin(2.01f * phase) + 0.25f * std::sin(5.03f * phase)) * (0.7f + 0.3f * std::sin(kTurn * 23 * t));
            break;
        }
        case Cue::MagnetCatch: // it grips
            length = 0.55f;
            out = 0.5f * tone(t, 82) * decay(t, 0.12f) + 0.12f * (tone(t, 622) + 0.7f * tone(t, 933)) * std::min(1.0f, t / 0.01f) * decay(t, 0.14f);
            break;
        case Cue::RecordStart:
            length = 0.24f;
            out = 0.16f * (note(t, 0, 0.07f, 880) + note(t, 0.1f, 0.12f, 1760));
            break;
        case Cue::RecordStop:
            length = 0.24f;
            out = 0.16f * (note(t, 0, 0.07f, 1760) + note(t, 0.1f, 0.12f, 880));
            break;
        case Cue::Secret: { // runs up, then rings
            length = 0.68f;
            constexpr float kRun[] = { 523.3f, 659.3f, 784, 1046.5f, 1318.5f, 1568, 2093 };
            for (int i = 0; i < 7; ++i) out += 0.12f * note(t, 0.045f * i, 0.05f, kRun[i]);
            if (t > 0.32f) out += 0.09f * (tone(t, 1046.5f) + tone(t, 1318.5f) + tone(t, 1568)) * std::min(1.0f, (t - 0.32f) / 0.01f) * decay(t - 0.32f, 0.075f);
            break;
        }
        case Cue::Warning:
            length = 0.3f;
            out = 0.13f * (note(t, 0, 0.08f, 2093) + note(t, 0.14f, 0.08f, 2093));
            break;
    }
    over = t >= length;
    return out;
}

void SoundMixer::render(float* out, int frames) {
    std::scoped_lock lock(m_mutex);
    m_age = std::min(m_age + frames, kRate);
    if (m_age > kRate / 2) m_scene.flying = false;
    const SoundScene s = m_scene;
    const float small = std::clamp(0.18f / std::max(0.03f, s.reach), 0.5f, 3.0f);
    const float blades = 610 * std::pow(small, 0.75f); // beats per second in a hover, about
    const float loud = 1 / std::sqrt(small);           // a whoop is no freestyle
    const float powerGlide = glide(0.05f), slow = glide(0.12f), wander = glide(0.4f);
    const float near = 1 / (1 + std::max(0.0f, s.distance) / 3);
    constexpr float kMistuned[4] = { 1, 1.017f, 0.986f, 1.008f };
    constexpr float kSide[4] = { 1, -1, -1, 1 };
    for (int i = 0; i < frames; ++i) {
        m_power += ((s.flying ? std::clamp(s.power, 0.0f, 1.0f) : 0) - m_power) * powerGlide;
        m_level += ((s.flying ? 1.0f : 0.0f) - m_level) * slow;
        m_speed += ((s.flying ? s.speed : 0) - m_speed) * slow;
        m_turn += (std::clamp(s.turn, 0.0f, 1.0f) - m_turn) * powerGlide;
        m_near += (near - m_near) * slow;
        m_volume += (std::clamp(s.volume, 0.0f, 1.0f) - m_volume) * slow;
        float left = 0, right = 0;
        const float white = noise();
        if (m_level > 0.001f) {
            const float beat = blades * (0.45f + 1.35f * m_power);
            float motors = 0, stereo = 0;
            for (int k = 0; k < 4; ++k) {
                if (i % 480 == 0) m_drift[k] = noise() * 0.012f;
                m_wander[k] += (m_drift[k] - m_wander[k]) * wander;
                m_phase[k] += kStep * beat * (kMistuned[k] + m_wander[k] + kSide[k] * 0.09f * m_turn);
                m_phase[k] -= std::floor(m_phase[k]);
                const float a = m_phase[k] * kTurn;
                // The blades and their overtones
                const float one = std::sin(a) + 0.55f * std::sin(2 * a + 0.4f) + (0.18f + 0.3f * m_power) * std::sin(3 * a + 1.1f)
                    + (0.08f + 0.22f * m_power) * std::sin(4 * a + 2) + 0.12f * m_power * std::sin(6 * a);
                motors += one;
                stereo += one * (k & 1 ? 1.0f : -1.0f);
            }
            // Air torn by the props: noise around the pitch of the blades and above
            const float open = std::clamp(beat * 2.6f * kTurn * kStep, 0.02f, 0.7f);
            m_hiss += (white - m_hiss) * open;
            m_hiss2 += (m_hiss - m_hiss2) * open * 0.35f;
            const float air = (m_hiss - m_hiss2) * (0.25f + 1.2f * m_power * m_power);
            const float strength = m_level * loud * (0.15f + 0.85f * m_power);
            left += strength * (0.05f * motors + 0.012f * stereo + 0.3f * air);
            right += strength * (0.05f * motors - 0.012f * stereo + 0.3f * air);
        }
        if (m_speed > 1) { // the wind, that never covers the motors: it hardly gets louder above 100 km/h
            const float fast = std::min(1.5f, m_speed / 35);
            const float open = std::clamp((250 + 1500 * fast) * kTurn * kStep, 0.0f, 0.6f);
            m_wind += (white - m_wind) * open;
            m_wind2 += (m_wind - m_wind2) * open;
            m_gust += (noise() - m_gust) * 0.0002f;
            const float wind = m_wind2 * fast * fast / (1 + 4 * fast * fast) * std::max(0.3f, 0.9f + 12 * m_gust) * (s.distance > 0 ? 0.35f : 1.0f);
            left += wind;
            right += wind;
        }
        // Further away: softer, and the high notes go first
        const float open = 0.25f + 0.75f * m_near;
        m_muffled[0] += (left - m_muffled[0]) * open;
        m_muffled[1] += (right - m_muffled[1]) * open;
        left = m_muffled[0] * m_near;
        right = m_muffled[1] * m_near;
        for (size_t v = 0; v < m_voices.size();) {
            bool over = false;
            const float sound = voice(m_voices[v], over);
            left += sound;
            right += sound;
            ++m_voices[v].at;
            if (over) m_voices.erase(m_voices.begin() + static_cast<std::ptrdiff_t>(v));
            else ++v;
        }
        out[i * 2] = std::tanh(left * m_volume);
        out[i * 2 + 1] = std::tanh(right * m_volume);
    }
}
