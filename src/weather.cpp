#include "weather.h"

#include <algorithm>

namespace {
struct Effect {
    float leastWind; // m/s, the game's own wind doesn't get stronger in bad weather
    float gusts;     // turbulence, as a share of the wind speed
    float rain;      // 0..1
};
constexpr Effect kEffects[static_cast<int>(Weather::Count)] = {
    { 0, 0.12f, 0 },         // blue sky
    { 3, 0.18f, 0 },         // cloudy
    { 5, 0.22f, 0.4f },      // rain
    { 9, 0.28f, 1 },         // heavy rain
    { 4, 0.18f, 0.2f },      // snow
    { 10, 0.30f, 0.6f },     // heavy snow
    { 12, 0.35f, 0 },        // thunderstorm
    { 13, 0.40f, 1 },        // thunderstorm with rain
    { 2, 0.15f, 0.3f },      // sunny rain
};
constexpr float kReach[4] = { 1500, 12, 25, 20 }; // m, probes below, upwind, above and around
constexpr float kWindHeight = 30;           // m, the wind doesn't change above that
constexpr float kMaxWind = 20;
constexpr float kTwist = 0.9f;              // rad/s of disturbance for 10 m/s of turbulence

// Share of the way to a target after dt, whatever the frame rate
float toward(float dt, float seconds) { return 1 - std::exp(-dt / seconds); }
}

const wchar_t* weatherName(Weather weather) {
    constexpr const wchar_t* kNames[static_cast<int>(Weather::Count)] = { L"Blue sky", L"Cloudy", L"Rain", L"Heavy rain", L"Snow",
        L"Heavy snow", L"Thunderstorm", L"Thunder and rain", L"Sun and rain" };
    const int index = static_cast<int>(weather);
    return index >= 0 && index < static_cast<int>(Weather::Count) ? kNames[index] : L"";
}

void Airflow::reset() {
    m_free[Below] = kWindHeight;
    m_ground = -1;
    m_free[Upwind] = kReach[Upwind];
    m_free[Above] = kReach[Above];
    m_height = 5;
    m_shelter = 1;
    m_roof = 1;
    m_open = 1;
    for (bool& wall : m_walls) wall = false;
    m_free[Around] = kReach[Around];
    m_speed = m_gusts = m_rain = 0;
    m_slow = m_fast = m_twist = m_updraft = {};
    m_pending = false;
    m_air = {};
}

float Airflow::gaussian() {
    float sum = 0;
    for (int i = 0; i < 6; ++i) {
        m_random ^= m_random << 13;
        m_random ^= m_random >> 17;
        m_random ^= m_random << 5;
        sum += static_cast<float>(m_random >> 8) / 16777216.0f;
    }
    return (sum - 3) * 1.41421356f;
}

void Airflow::beginStep(Vec3 drone, const Conditions& c, float dt) {
    m_pos = drone;
    m_probe = (m_probe + 1) % ProbeCount;
    if (m_probe == Around) m_side = (m_side + 1) % kSides;
    m_pending = true;

    const int kind = std::clamp(static_cast<int>(c.weather), 0, static_cast<int>(Weather::Count) - 1);
    const Effect effect = c.outdoors ? kEffects[kind] : Effect{};
    const float gameWind = c.outdoors && std::isfinite(c.windSpeed) ? std::clamp(c.windSpeed, 0.0f, kMaxWind) : 0.0f;
    const float change = toward(dt, 2.0f);
    m_speed += (std::max(gameWind, effect.leastWind) - m_speed) * change;
    m_gusts += (effect.gusts - m_gusts) * change;
    m_rain += (effect.rain - m_rain) * change;
    if (isFinite(c.windDirection)) {
        const Vec3 flat{ c.windDirection.x, 0, c.windDirection.z };
        m_direction = normalize(m_direction + normalize(flat, m_direction) * change, m_direction);
    }

    const float surroundings = toward(dt, 0.4f);
    m_height += (std::min(m_free[Below], kWindHeight) - m_height) * surroundings;
    m_shelter += (std::clamp(m_free[Upwind] / kReach[Upwind], 0.15f, 1.0f) - m_shelter) * surroundings;
    m_roof += ((m_free[Above] < kReach[Above] ? 0.0f : 1.0f) - m_roof) * surroundings;

    // A roof, and walls nearly all around: a house or a cave, even with its door open. A cliff that leans or a bridge isn't enough.
    const int walls = static_cast<int>(std::count(std::begin(m_walls), std::end(m_walls), true));
    const float closed = m_free[Above] < kReach[Above] ? std::clamp((walls - 4) / 2.0f, 0.0f, 1.0f) : 0.0f;
    m_open += (1 - closed - m_open) * surroundings;

    if (isFinite(c.updraft)) m_updraft = m_updraft + (c.updraft - m_updraft) * toward(dt, 0.25f);

    // Weaker near the ground, almost none under a roof with a wall upwind.
    const float profile = m_height < 10 ? 0.4f + 0.06f * m_height : 1.0f + 0.01f * (m_height - 10);
    const float wind = m_speed * profile * m_shelter * m_open * c.strength;

    const auto drift = [&](Vec3& v, float seconds) {
        const float keep = std::exp(-dt / seconds), add = std::sqrt(1 - keep * keep);
        v = v * keep + Vec3{ gaussian(), gaussian() * 0.6f, gaussian() } * add;
    };
    drift(m_slow, 1.8f);
    drift(m_fast, 0.25f);
    drift(m_twist, 0.12f);
    // Obstacles upwind slow the wind down but stir it.
    const float turbulence = m_speed * profile * m_open * c.strength * m_gusts * (0.4f + 0.6f * std::min(1.0f, m_shelter * 2));
    const float shaken = length(m_updraft) * 0.08f; // hot air isn't smooth either
    m_air.wind = m_direction * wind + m_updraft + (m_slow * 0.8f + m_fast * 0.6f) * (turbulence + shaken);
    m_air.lift = m_updraft.y;
    m_air.twist = m_twist * (kTwist * (turbulence + shaken) / 10);
    m_air.rain = m_rain * m_roof * std::min(1.0f, c.strength);
}

bool Airflow::nextRay(Ray& out) const {
    if (!m_pending) {
        return false;
    }
    const Vec3 directions[ProbeCount] = { { 0, -1, 0 }, -m_direction, { 0, 1, 0 }, { std::sin(m_side * 6.28319f / kSides), 0, std::cos(m_side * 6.28319f / kSides) } };
    out = { m_pos, directions[m_probe] * kReach[m_probe] };
    return true;
}

void Airflow::rayResult(bool hit, Vec3 hitPos) {
    m_pending = false;
    const float distance = hit && isFinite(hitPos) ? length(hitPos - m_pos) : kReach[m_probe];
    m_free[m_probe] = std::min(distance, kReach[m_probe]);
    if (m_probe == Around) m_walls[m_side] = distance < kReach[Around];
    if (m_probe == Below) {
        m_ground = hit && isFinite(hitPos) ? distance : -1;
    }
}
