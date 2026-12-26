// Sounds and videos.
#include <windows.h>

#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "game_sound.h"
#include "recorder.h"
#include "sound.h"

namespace {
int s_failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", what);
    if (!ok) ++s_failures;
}

struct Heard {
    float loud = 0, peak = 0, pitch = 0; // pitch: times it goes through zero per second, about
};
Heard listen(SoundMixer& mixer, const SoundScene* scene, float seconds, std::vector<float>* all = nullptr) {
    constexpr int kFrames = 480;
    float out[kFrames * 2];
    Heard h;
    double sum = 0;
    int count = 0, turns = 0;
    float before = 0;
    for (float t = 0; t < seconds; t += 0.01f) {
        if (scene) mixer.scene(*scene);
        mixer.render(out, kFrames);
        if (all) all->insert(all->end(), out, out + kFrames * 2);
        for (int i = 0; i < kFrames; ++i) {
            const float v = out[i * 2];
            if (!std::isfinite(v)) return { NAN, NAN, NAN };
            sum += v * v;
            h.peak = std::max(h.peak, std::fabs(v));
            turns += (v > 0) != (before > 0);
            before = v;
            ++count;
        }
    }
    h.loud = static_cast<float>(std::sqrt(sum / count));
    h.pitch = turns * 48000.0f / count / 2;
    return h;
}

void saveWave(const std::vector<float>& samples, const std::string& path) {
    std::FILE* file = nullptr;
    if (fopen_s(&file, path.c_str(), "wb") != 0) return;
    const auto u32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, file); };
    const auto u16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, file); };
    const uint32_t size = static_cast<uint32_t>(samples.size() * 2);
    std::fwrite("RIFF", 1, 4, file); u32(36 + size); std::fwrite("WAVEfmt ", 1, 8, file);
    u32(16); u16(1); u16(2); u32(48000); u32(192000); u16(4); u16(16);
    std::fwrite("data", 1, 4, file); u32(size);
    for (float v : samples) u16(static_cast<uint16_t>(static_cast<int16_t>(v * 32767)));
    std::fclose(file);
}

void testSounds(const char* directory) {
    SoundMixer mixer;
    std::vector<float> all;
    SoundScene scene;
    check(listen(mixer, &scene, 0.5f).peak < 0.001f, "no sound without a flight");
    scene.flying = true;
    scene.power = 0.35f;
    listen(mixer, &scene, 0.6f, &all);
    const Heard hover = listen(mixer, &scene, 1, &all);
    scene.power = 1;
    listen(mixer, &scene, 0.4f, &all);
    const Heard full = listen(mixer, &scene, 1, &all);
    std::printf("hover %.3f loud, full power %.3f, peak %.2f\n", hover.loud, full.loud, full.peak);
    check(hover.loud > 0.01f && full.loud > hover.loud * 1.4f && full.peak < 0.98f, "motors get louder with power, without clipping");
    scene.distance = 6;
    listen(mixer, &scene, 0.6f, &all);
    check(listen(mixer, &scene, 0.5f, &all).loud < full.loud * 0.5f, "and softer from further away");
    scene.distance = 0;
    scene.power = 0.35f;
    scene.reach = 0.05f;
    listen(mixer, &scene, 0.6f, &all);
    const Heard whoop = listen(mixer, &scene, 1, &all);
    check(whoop.pitch > hover.pitch * 1.3f, "small drones whine");
    scene.reach = 0.18f;
    scene.speed = 35;
    listen(mixer, &scene, 0.6f, &all);
    const float windy = listen(mixer, &scene, 1, &all).loud;
    scene.speed = 60;
    const float fastest = listen(mixer, &scene, 1, &all).loud;
    std::printf("wind over the motors at hover: x %.2f at 126 km/h, x %.2f at 216 km/h\n", windy / hover.loud, fastest / hover.loud);
    check(windy > hover.loud * 1.05f && fastest < hover.loud * 1.7f, "the wind is heard at speed, without covering the motors");
    listen(mixer, nullptr, 2, &all);
    check(listen(mixer, nullptr, 0.5f).peak < 0.002f, "silent when the game stops talking to it");
    scene.flying = false;
    bool heard = true, ends = true;
    for (int cue = 0; cue <= static_cast<int>(Cue::Warning); ++cue) {
        mixer.play(static_cast<Cue>(cue));
        const Heard h = listen(mixer, &scene, 0.7f, &all);
        heard = heard && h.peak > 0.03f && h.peak < 0.99f;
        ends = ends && listen(mixer, &scene, 0.2f, &all).peak < 0.002f;
    }
    check(heard && ends, "every short sound is heard, and ends");
    scene.volume = 0;
    scene.flying = true;
    listen(mixer, &scene, 1);
    check(listen(mixer, &scene, 0.3f).peak < 0.002f, "volume 0 is silent");
    if (directory) saveWave(all, std::string(directory) + "\\sounds.wav");
}

// A small .bars file made here, as the game writes them: nothing of it is in this repository.
void testGameSounds() {
    std::vector<uint8_t> file(0x200);
    const auto u32 = [&](size_t at, uint32_t v) { for (int i = 0; i < 4; ++i) file[at + i] = static_cast<uint8_t>(v >> (24 - 8 * i)); };
    const auto text = [&](size_t at, const char* t) { std::copy_n(t, std::strlen(t), file.begin() + static_cast<std::ptrdiff_t>(at)); };
    constexpr uint32_t kMeta = 0x40, kWave = 0x80, kInfo = 0x40, kData = 0xC0, kCount = 28;
    text(0, "BARS"); u32(12, 1); u32(20, kMeta); u32(24, kWave);
    text(kMeta, "AMTA"); u32(kMeta + 8, 0x40); text(kMeta + 0x20, "STRG"); u32(kMeta + 0x24, 6); text(kMeta + 0x28, "Laser");
    text(kWave, "FWAV"); u32(kWave + 24, kInfo); u32(kWave + 36, kData);
    const uint32_t info = kWave + kInfo;
    file[info + 8] = 2; u32(info + 12, 24000); u32(info + 20, kCount); u32(info + 28, 1); u32(info + 28 + 8, 0x10);
    u32(info + 28 + 0x10 + 4, 0); u32(info + 28 + 0x10 + 12, 0x14); // factors: all 0, each step is the sample itself
    const uint32_t data = kWave + kData + 8;
    for (uint32_t block = 0; block < 2; ++block) {
        file[data + block * 8] = 12; // steps of 4096
        for (uint32_t i = 1; i < 8; ++i) file[data + block * 8 + i] = 0x4C; // +4, -4
    }
    const std::vector<float> sound = soundFromBars(file, "Laser");
    check(sound.size() == 56 && std::fabs(sound[0] - 0.5f) < 0.01f && std::fabs(sound[1]) < 0.01f && std::fabs(sound[2] + 0.5f) < 0.01f, "a sound of the game is read");
    check(soundFromBars(file, "Lase").empty() && soundFromBars({}, "Laser").empty(), "and nothing when it isn't there");
    bool safe = true;
    for (size_t size = 0; size < file.size(); size += 3) safe = safe && soundFromBars({ file.data(), size }, "Laser").size() <= 56;
    std::vector<uint8_t> broken = file;
    for (uint32_t seed = 1, i = 0; i < 4000; ++i) {
        seed = seed * 1664525u + 1013904223u;
        broken[(seed >> 8) % broken.size()] = static_cast<uint8_t>(seed >> 24);
        safe = safe && soundFromBars(broken, "Laser").size() < 48000 * 60;
        if (i % 4 == 3) broken = file;
    }
    check(safe, "a cut or broken file does no harm");

    SoundMixer mixer;
    SoundScene scene;
    mixer.record(Cue::LaserShot, std::vector<float>(4800, 0.5f));
    listen(mixer, &scene, 1); // the volume settles
    mixer.play(Cue::LaserShot);
    const Heard h = listen(mixer, &scene, 0.09f);
    check(h.loud > 0.25f && h.loud < 0.4f && (listen(mixer, &scene, 0.05f), listen(mixer, &scene, 0.1f).peak < 0.002f), "it replaces the one of the mod");
}

void testColours() {
    const auto of = [](int red, int green, int blue, int y, int u, int v) {
        uint8_t in[16], out[6];
        for (int i = 0; i < 4; ++i) {
            in[i * 4] = static_cast<uint8_t>(blue);
            in[i * 4 + 1] = static_cast<uint8_t>(green);
            in[i * 4 + 2] = static_cast<uint8_t>(red);
            in[i * 4 + 3] = 255;
        }
        toNv12(in, 2, 2, out);
        return std::abs(out[0] - y) < 2 && std::abs(out[3] - y) < 2 && std::abs(out[4] - u) < 2 && std::abs(out[5] - v) < 2;
    };
    check(of(255, 255, 255, 235, 128, 128) && of(0, 0, 0, 16, 128, 128) && of(255, 0, 0, 63, 102, 240) && of(0, 255, 0, 173, 42, 26)
        && of(0, 0, 255, 32, 240, 118), "colours of the video");
}

// Writes a short video and reads it back.
void testRecorder() {
    using Microsoft::WRL::ComPtr;
    constexpr int kWidth = 640, kHeight = 360, kSlots = 4;
    wchar_t folder[MAX_PATH];
    GetTempPathW(MAX_PATH, folder);
    const std::wstring path = std::wstring(folder) + L"botwfpv_test.mp4";
    std::vector<uint8_t> pixels(kWidth * kHeight * 4);
    for (size_t i = 0; i < pixels.size(); i += 4) {
        pixels[i] = 40;
        pixels[i + 1] = 180;
        pixels[i + 2] = 220;
    }
    std::string error = "not finished";
    Recorder recorder;
    std::atomic<bool> busy[kSlots] = {};
    recorder.start(path, kWidth, kHeight, [&](const std::string& e) { error = e; });
    for (int i = 0; i < 500 && !recorder.ready() && recorder.busy(); ++i) Sleep(10);
    int sent = 0;
    for (int i = 0; i < 60 && recorder.ready(); ++i) {
        if (std::atomic<bool>& slot = busy[i % kSlots]; !slot.exchange(true)) {
            recorder.add({ pixels.data(), Recorder::now(), [] { return true; }, &slot });
            ++sent;
        }
        Sleep(16);
    }
    recorder.finish();
    bool freed = true;
    for (const auto& slot : busy) freed = freed && !slot;
    std::printf("video: %d pictures, %s%s\n", sent, recorder.sound() ? "with sound" : "without sound", error.empty() ? "" : (", " + error).c_str());
    check(error.empty() && sent > 30 && freed, "a video is recorded");

    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    MFStartup(MF_VERSION, MFSTARTUP_LITE);
    bool good = false;
    {
        ComPtr<IMFSourceReader> reader;
        ComPtr<IMFMediaType> type, real;
        if (SUCCEEDED(MFCreateSourceReaderFromURL(path.c_str(), nullptr, &reader))) {
            constexpr DWORD kVideo = static_cast<DWORD>(MF_SOURCE_READER_FIRST_VIDEO_STREAM);
            MFCreateMediaType(&type);
            type->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
            type->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12);
            reader->SetCurrentMediaType(kVideo, nullptr, type.Get());
            UINT32 width = 0, height = 0;
            if (SUCCEEDED(reader->GetCurrentMediaType(kVideo, &real))) MFGetAttributeSize(real.Get(), MF_MT_FRAME_SIZE, &width, &height);
            int count = 0, light = 0;
            LONGLONG last = 0;
            for (;;) {
                DWORD flags = 0;
                LONGLONG time = 0;
                ComPtr<IMFSample> sample;
                if (FAILED(reader->ReadSample(kVideo, 0, nullptr, &flags, &time, &sample)) || (flags & MF_SOURCE_READERF_ENDOFSTREAM)) break;
                if (!sample) continue;
                ++count;
                last = time;
                ComPtr<IMFMediaBuffer> buffer;
                BYTE* data = nullptr;
                DWORD size = 0;
                if (SUCCEEDED(sample->ConvertToContiguousBuffer(&buffer)) && SUCCEEDED(buffer->Lock(&data, nullptr, &size))) {
                    light = size > 100000 ? data[100 * kWidth + 300] : 0;
                    buffer->Unlock();
                }
            }
            std::printf("read back: %d pictures, %.2f s, %ux%u, light %d\n", count, last / 1e7, width, height, light);
            good = count >= sent - 2 && last > 5000000 && last < 30000000 && width == kWidth && (height == kHeight || height == 368) && std::abs(light - 168) < 8;
        }
    }
    MFShutdown();
    CoUninitialize();
    check(good, "and can be read back");
    DeleteFileW(path.c_str());
}
}

int testMedia() {
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES");
    testSounds(directory);
    testGameSounds();
    testColours();
    testRecorder();
    std::free(directory);
    return s_failures;
}
