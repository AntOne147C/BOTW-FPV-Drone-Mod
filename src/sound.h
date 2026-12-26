#pragma once
#include <cstdint>
#include <mutex>
#include <vector>

// The sounds of the drone, computed here: no recording to ship. Only the laser and the lock prefer those of the player's own game.

enum class Cue {
    TakeOff, Landing,
    Crash,            // strength 0..1
    Ram,              // into an enemy, strength 0..1
    BombRelease, BombDetonate, BombRefused,
    LaserCharge, LaserShot,
    Tilt, Switch,     // small clicks of the settings changed in flight
    RecordStart, RecordStop,
    LockOn,           // on an enemy
    MagnetOn, MagnetCatch, MagnetOff,
    Secret,
    Warning,
};

// What is heard all the time
struct SoundScene {
    float volume = 0.7f; // 0..1
    float power = 0;     // 0..1, of the motors
    bool flying = false;
    float reach = 0.18f; // m, from the centre of the drone to the tips: small drones whine, big ones hum
    float speed = 0;     // m/s through the air
    float turn = 0;      // 0..1, how much the motors work against each other
    float distance = 0;  // m, from the ear. 0 = on board
};

class SoundMixer {
public:
    void scene(const SoundScene& scene);
    void play(Cue cue, float strength = 1);
    // From now on this cue is that recording, at kRate.
    void record(Cue cue, std::vector<float> samples);
    // Adds nothing, replaces: `frames` pairs of left and right, 48000 per second.
    void render(float* out, int frames);
    static constexpr int kRate = 48000;

private:
    struct Voice { Cue cue; float strength; int at; float pitch; };
    float voice(const Voice& v, bool& over);
    float noise();

    std::mutex m_mutex;
    SoundScene m_scene;
    std::vector<Voice> m_voices;
    std::vector<float> m_recorded[static_cast<int>(Cue::Warning) + 1];
    // What it hears now, gliding towards the scene
    float m_power = 0, m_level = 0, m_speed = 0, m_turn = 0, m_near = 1, m_volume = 0;
    float m_phase[4] = {}, m_wander[4] = {}, m_drift[4] = {};
    float m_hiss = 0, m_hiss2 = 0, m_wind = 0, m_wind2 = 0, m_gust = 0, m_muffled[2] = {};
    int m_age = 0; // frames since the last scene: the game may stop without a word
    uint32_t m_seed = 1;
};

// The one that is heard
SoundMixer& sounds();
// Plays it on the default output of Windows, from its own thread. Started once, never stopped.
void startSounds(void (*log)(const char* format, ...));
