#include "betaflight.h"

#include <windows.h>

#include <algorithm>
#include <cstdio>
#include <iterator>
#include <thread>

#include "libfpv.h"

namespace {
#define LIBFPV_FUNCTIONS(X) \
    X(fpv_global_config_defaults) X(fpv_coords_preset) X(fpv_global_init) X(fpv_last_error) X(fpv_version_string) \
    X(fpv_drone_desc_defaults) X(fpv_drone_create) X(fpv_drone_delete) X(fpv_drone_reset) X(fpv_drone_push) X(fpv_drone_tick) \
    X(fpv_step) X(fpv_input_set_channels) X(fpv_cli_exec) X(fpv_free) X(fpv_sim_set_options) X(fpv_wind_defaults) X(fpv_wind_set) \
    X(fpv_rc_link_config_defaults) X(fpv_rc_link_set_config)

struct {
#define X(name) decltype(&::name) name = nullptr;
    LIBFPV_FUNCTIONS(X)
#undef X
} s_api;
fpv_frame s_frame; // large

struct Preset {
    const char* name; // file in libfpv-presets/quad, null = no Betaflight
    float hover;      // throttle that holds its height, -1..1, measured
};
constexpr Preset kPresets[] = {
    { "betafpv-air65-ii", -0.424f }, { "botwfpv-cinewhoop-3", -0.529f }, { "freestyler-5", -0.561f },
    { "propeater-5", -0.607f }, { "nomade-7", -0.455f }, { nullptr, 0 }, { "propeater-5", -0.607f },
};
static_assert(std::size(kPresets) == static_cast<size_t>(Model::Count));
const Preset& presetOf(const Airframe& frame) { return kPresets[&frame - kAirframes]; }

constexpr float kPlace[3] = { 0, 1000, 0 };
constexpr float kSame = 1e-3f;
constexpr float kDisarmed = 0.05f, kArming = 0.01f, kSpinUp = 0.12f; // s

std::string utf8(const std::wstring& text) {
    std::string out(text.size() * 3 + 1, 0);
    out.resize(static_cast<size_t>(WideCharToMultiByte(CP_UTF8, 0, text.c_str(), static_cast<int>(text.size()), out.data(),
        static_cast<int>(out.size()), nullptr, nullptr)));
    return out;
}

bool turnedAlike(const Motion& a, const Motion& b) { return length(a.fwd - b.fwd) <= kSame && length(a.up - b.up) <= kSame; }
Vec3 vec(const float v[3]) { return { v[0], v[1], v[2] }; }

// Of axes right, up, back
void quaternion(Vec3 fwd, Vec3 up, float q[4]) {
    const Vec3 x = normalize(cross(fwd, up), { 1, 0, 0 }), y = up, z = -fwd;
    const float w2 = 1 + x.x + y.y + z.z, x2 = 1 + x.x - y.y - z.z, y2 = 1 - x.x + y.y - z.z, z2 = 1 - x.x - y.y + z.z;
    const float most = std::max({ w2, x2, y2, z2 }), s = 0.5f / std::sqrt(most);
    if (most == w2) { q[3] = most * s; q[0] = (y.z - z.y) * s; q[1] = (z.x - x.z) * s; q[2] = (x.y - y.x) * s; }
    else if (most == x2) { q[0] = most * s; q[3] = (y.z - z.y) * s; q[1] = (x.y + y.x) * s; q[2] = (z.x + x.z) * s; }
    else if (most == y2) { q[1] = most * s; q[3] = (z.x - x.z) * s; q[0] = (x.y + y.x) * s; q[2] = (y.z + z.y) * s; }
    else { q[2] = most * s; q[3] = (x.y - y.x) * s; q[0] = (z.x + x.z) * s; q[1] = (y.z + z.y) * s; }
}

void axes(const float q[4], Vec3& fwd, Vec3& up) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    fwd = normalize({ -2 * (x * z + w * y), -2 * (y * z - w * x), -1 + 2 * (x * x + y * y) }, { 0, 0, -1 });
    up = { 2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x) };
    up = normalize(up - fwd * dot(up, fwd));
}
}

void Betaflight::start(std::wstring library, std::wstring dataFolder, Log log) {
    if (m_state != State::Off) return;
    m_log = log;
    m_state = State::Starting;
    std::thread([this, library, dataFolder] { load(library, dataFolder); }).detach();
}

void Betaflight::load(const std::wstring& library, const std::wstring& dataFolder) {
    const HMODULE module = LoadLibraryExW(library.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (!module) {
        m_log("Betaflight: libfpv.dll can't be loaded, error %lu", GetLastError());
        m_state = State::Failed;
        return;
    }
    bool complete = true;
#define X(name) complete = (s_api.name = reinterpret_cast<decltype(&::name)>(GetProcAddress(module, #name))) != nullptr && complete;
    LIBFPV_FUNCTIONS(X)
#undef X
    if (!complete) {
        m_log("Betaflight: this isn't the libfpv.dll of the mod");
        m_state = State::Failed;
        return;
    }
    static Log log;
    log = m_log;
    const std::string data = utf8(dataFolder);
    fpv_global_config config;
    s_api.fpv_global_config_defaults(&config);
    config.data_dir = data.c_str();
    config.coords = s_api.fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    config.timing = FPV_TIMING_MANUAL;
    config.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | FPV_INIT_NO_AUTO_PAUSE | FPV_INIT_NO_LENS_DISTORTION;
    config.host_name = "botw-fpv";
    config.host_title = "BOTW FPV";
    config.log = [](void*, fpv_log_level level, const char* message) {
        if (level >= FPV_LOG_WARN) log("libfpv: %.300s", message);
    };
    if (s_api.fpv_global_init(&config) != FPV_OK) {
        m_log("Betaflight can't start: %.300s", s_api.fpv_last_error());
        m_state = State::Failed;
        return;
    }
    s_api.fpv_sim_set_options(FPV_SIM_NO_BATTERY_DRAIN | FPV_SIM_NO_DAMAGE);
    fpv_rc_link_config link; // no loss of signal: the drone flies kilometres away from where libfpv sees the pilot
    s_api.fpv_rc_link_config_defaults(&link);
    link.enabled = 0;
    s_api.fpv_rc_link_set_config(&link);
    m_log("Betaflight ready, libfpv %s", s_api.fpv_version_string());
    m_state = State::Ready;
}

bool Betaflight::choose(const Drone& drone) {
    if (m_frame == &drone.frame()) return m_drone != nullptr;
    m_frame = &drone.frame();
    if (m_drone) s_api.fpv_drone_delete(static_cast<fpv_drone*>(m_drone));
    m_drone = nullptr;
    m_placed = false;
    m_rate = m_tilt = 0;
    fpv_drone_desc desc;
    s_api.fpv_drone_desc_defaults(&desc);
    desc.preset = presetOf(*m_frame).name;
    std::copy(kPlace, kPlace + 3, desc.position);
    fpv_drone* created = nullptr;
    if (!desc.preset || s_api.fpv_drone_create(&desc, &created) != FPV_OK) {
        m_log("Betaflight: no drone %s, %.200s", desc.preset ? desc.preset : "?", s_api.fpv_last_error());
        return false;
    }
    if (!arm(created)) {
        m_log("Betaflight doesn't arm: %.90s", s_frame.arming_disable_text);
        s_api.fpv_drone_delete(created);
        return false;
    }
    m_log("Betaflight flies %s", desc.preset);
    m_drone = created;
    return true;
}

// Always read the drone after a step: libfpv only finishes it then, and would use the next sticks for it.
// True while it can fly.
bool Betaflight::run(void* drone, float seconds) {
    s_frame.struct_size = sizeof s_frame;
    return s_api.fpv_step(seconds) == FPV_OK && s_api.fpv_drone_tick(static_cast<fpv_drone*>(drone), seconds, &s_frame) == FPV_OK
        && (s_frame.flags & FPV_DRONE_ARMED) != 0;
}

// Like a real one: it only arms with the throttle down and the switch going from off to on.
bool Betaflight::arm(void* created) {
    for (int attempt = 1; attempt <= 6; ++attempt) {
        give({}, -1, false, false);
        run(created, kDisarmed * static_cast<float>(attempt));
        give({}, -1, false);
        for (int i = 0; i < 8; ++i) {
            if (run(created, kArming)) return true;
        }
    }
    return false;
}

// The rates and the angle limit of the options menu
void Betaflight::configure(const Drone& drone) {
    const int rate = static_cast<int>(drone.maxRate), tilt = static_cast<int>(drone.maxTilt);
    if (rate == m_rate && tilt == m_tilt) return;
    m_rate = rate;
    m_tilt = tilt;
    char commands[500];
    std::snprintf(commands, sizeof commands,
        "set rates_type = ACTUAL\nset roll_rc_rate = 9\nset pitch_rc_rate = 9\nset yaw_rc_rate = 9\n"
        "set roll_srate = %d\nset pitch_srate = %d\nset yaw_srate = %d\nset roll_expo = 30\nset pitch_expo = 30\nset yaw_expo = 30\n"
        "set angle_limit = %d\nsave", rate / 10, rate / 10, rate * 64 / 1000, std::clamp(tilt, 10, 80));
    char* answer = nullptr;
    if (s_api.fpv_cli_exec(commands, &answer) != FPV_OK) m_log("Betaflight refused the settings: %.200s", s_api.fpv_last_error());
    if (answer) s_api.fpv_free(answer);
}

float Betaflight::throttle(const Sticks& sticks, const Drone& drone, const Motion& motion) const {
    const float stick = sticks.throttle;
    if (drone.realThrottle) return stick;
    // For pads: the centre hovers.
    const float hover = presetOf(drone.frame()).hover;
    float out = stick < 0 ? hover + stick * (hover + 1) : hover + (1 - hover) * stick * (0.35f + 0.65f * stick);
    if (drone.mode == FlightMode::Angle) { // it holds its height there, leaning too. Acro is left to the player
        out = (out + 1) / std::sqrt(std::clamp(motion.up.y, 0.34f, 1.0f)) - 1;
        out += std::clamp((drone.air.lift * 0.7f - motion.vel.y) * 0.08f, -0.25f, 0.25f) * std::max(0.0f, 1 - std::fabs(stick) * 8);
    }
    return std::clamp(out, -1.0f, 1.0f);
}

void Betaflight::give(const Sticks& sticks, float throttle, bool level, bool armed) {
    // Betaflight's order, then its switches: armed, angle, beeper, turtle, air mode, no OSD
    const float channels[] = { sticks.roll, sticks.pitch, throttle, sticks.yaw, armed ? 1.0f : -1.0f, level ? 1.0f : -1.0f, -1, -1, 1, 1 };
    s_api.fpv_input_set_channels(channels, static_cast<uint32_t>(std::size(channels)));
}

// After a crash, a landing or a new flight: it goes on from what our own code made of the drone.
void Betaflight::place(const Motion& motion, float throttle) {
    fpv_drone* drone = static_cast<fpv_drone*>(m_drone);
    bool pushed = false;
    if (!m_placed || !turnedAlike(motion, m_last)) {
        float rotation[4];
        quaternion(motion.fwd, motion.up, rotation);
        // It still corrects what the last flight needed, and its motors will start from rest: it only
        // forgets by disarming, and they spin up before it is seen.
        arm(drone);
        s_api.fpv_drone_reset(drone, kPlace, rotation);
        give({}, throttle, false);
        run(drone, kSpinUp);
        m_placed = pushed = true;
    }
    if (pushed || length(motion.vel - m_last.vel) > kSame) {
        const float velocity[3] = { motion.vel.x, motion.vel.y, motion.vel.z };
        s_api.fpv_drone_push(drone, velocity, 1);
    }
}

bool Betaflight::step(const Drone& drone, const Sticks& sticks, float dt, Motion& motion) {
    const Airframe* const before = m_frame;
    const bool ahead = takeAhead() && before == &drone.frame();
    if (!ready() || !choose(drone)) return false;
    configure(drone);
    Vec3 since; // what it was given since the step was worked out: a blow, a gust...
    if (ahead && turnedAlike(m_order.from, motion)) {
        since = motion.vel - m_order.from.vel;
        m_owed = std::clamp(m_owed + dt - m_order.dt, -0.02f, 0.02f);
    } else {
        m_obeyed = obey(orderOf(drone, sticks, dt, motion));
        m_owed = 0;
    }
    if (!m_obeyed) {
        m_log("Betaflight stopped flying: flags %08X %.90s %.200s", s_frame.flags, s_frame.arming_disable_text, s_api.fpv_last_error());
        m_state = State::Failed; // the mod's own flight model goes on
        return false;
    }
    motion = m_last;
    motion.vel = motion.vel + since;
    return true;
}

Betaflight::Order Betaflight::orderOf(const Drone& drone, const Sticks& sticks, float dt, const Motion& motion) const {
    return { sticks, throttle(sticks, drone, motion), drone.mode == FlightMode::Angle, drone.air.wind, dt, motion };
}

bool Betaflight::obey(const Order& order) {
    place(order.from, order.power);
    give(order.sticks, order.power, order.level);
    fpv_wind wind;
    s_api.fpv_wind_defaults(&wind);
    wind.velocity[0] = order.wind.x;
    wind.velocity[1] = order.wind.y;
    wind.velocity[2] = order.wind.z;
    wind.turbulence = 0; // the gusts and the shelter are already in it
    wind.flags = FPV_WIND_NO_SHELTER;
    s_api.fpv_wind_set(&wind);
    if (!run(m_drone, order.dt)) return false;
    Motion motion;
    axes(s_frame.rotation, motion.fwd, motion.up);
    motion.vel = vec(s_frame.velocity);
    motion.spin = vec(s_frame.angular_velocity);
    for (const fpv_motor_state& motor : s_frame.motors) motion.motors += std::clamp(motor.command, 0.0f, 1.0f) / 4;
    m_last = motion;
    return true;
}

void Betaflight::prepare(const Drone& drone, const Sticks& sticks, float dt, const Motion& motion) {
    // Only an ordinary step: what takes longer, like being placed, is for step()
    if (!ready() || m_frame != &drone.frame() || !m_drone || !m_placed || !turnedAlike(motion, m_last)) return;
    std::scoped_lock lock(m_mutex);
    if (m_ahead != Ahead::None) return;
    if (!m_working) std::thread(&Betaflight::work, this).detach(); // for as long as the game runs
    m_working = true;
    m_order = orderOf(drone, sticks, std::clamp(dt + m_owed, 0.001f, 0.05f), motion);
    m_ahead = Ahead::Asked;
    m_changed.notify_all();
}

void Betaflight::work() {
    std::unique_lock lock(m_mutex);
    for (;;) {
        m_changed.wait(lock, [&] { return m_ahead == Ahead::Asked; });
        lock.unlock();
        const bool obeyed = obey(m_order);
        lock.lock();
        m_obeyed = obeyed;
        m_ahead = Ahead::Done;
        m_changed.notify_all();
    }
}

bool Betaflight::takeAhead() {
    std::unique_lock lock(m_mutex);
    if (m_ahead == Ahead::None) return false;
    m_changed.wait(lock, [&] { return m_ahead == Ahead::Done; });
    m_ahead = Ahead::None;
    return true;
}
