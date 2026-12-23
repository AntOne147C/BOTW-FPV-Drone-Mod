#include <windows.h>

#include <xaudio2.h>

#include <atomic>
#include <mutex>
#include <thread>

#include "sound.h"

SoundMixer& sounds() {
    static SoundMixer& mixer = *new SoundMixer; // never destroyed, its thread may still use it
    return mixer;
}

namespace {
struct Events : IXAudio2VoiceCallback, IXAudio2EngineCallback {
    HANDLE wake = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    std::atomic<bool> lost = false;
    void STDMETHODCALLTYPE OnBufferEnd(void*) override { SetEvent(wake); }
    void STDMETHODCALLTYPE OnCriticalError(HRESULT) override { lost = true; SetEvent(wake); }
    void STDMETHODCALLTYPE OnBufferStart(void*) override {}
    void STDMETHODCALLTYPE OnLoopEnd(void*) override {}
    void STDMETHODCALLTYPE OnStreamEnd() override {}
    void STDMETHODCALLTYPE OnVoiceError(void*, HRESULT) override {}
    void STDMETHODCALLTYPE OnVoiceProcessingPassStart(UINT32) override {}
    void STDMETHODCALLTYPE OnVoiceProcessingPassEnd() override {}
    void STDMETHODCALLTYPE OnProcessingPassStart() override {}
    void STDMETHODCALLTYPE OnProcessingPassEnd() override {}
};

// Until the output is gone.
HRESULT playUntilLost(Events& events) {
    constexpr int kBuffers = 4, kFrames = SoundMixer::kRate / 100; // 40 ms ahead
    static float samples[kBuffers][kFrames * 2];
    events.lost = false;
    IXAudio2* engine = nullptr;
    HRESULT result = XAudio2Create(&engine);
    if (FAILED(result)) return result;
    engine->RegisterForCallbacks(&events);
    IXAudio2MasteringVoice* output = nullptr;
    result = engine->CreateMasteringVoice(&output, 2, SoundMixer::kRate);
    IXAudio2SourceVoice* voice = nullptr;
    const WAVEFORMATEX format{ WAVE_FORMAT_IEEE_FLOAT, 2, SoundMixer::kRate, SoundMixer::kRate * 8, 8, 32, 0 };
    if (SUCCEEDED(result)) result = engine->CreateSourceVoice(&voice, &format, 0, 1, &events);
    if (SUCCEEDED(result)) result = voice->Start();
    for (int next = 0; SUCCEEDED(result) && !events.lost;) {
        XAUDIO2_VOICE_STATE state;
        voice->GetState(&state, XAUDIO2_VOICE_NOSAMPLESPLAYED);
        if (state.BuffersQueued >= kBuffers) {
            WaitForSingleObject(events.wake, 200);
            continue;
        }
        sounds().render(samples[next], kFrames);
        XAUDIO2_BUFFER buffer{};
        buffer.AudioBytes = sizeof samples[next];
        buffer.pAudioData = reinterpret_cast<const BYTE*>(samples[next]);
        result = voice->SubmitSourceBuffer(&buffer);
        next = (next + 1) % kBuffers;
    }
    engine->Release(); // and its voices
    return result;
}
}

void startSounds(void (*log)(const char* format, ...)) {
    static std::once_flag once;
    std::call_once(once, [log] {
        std::thread([log] {
            CoInitializeEx(nullptr, COINIT_MULTITHREADED);
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
            Events& events = *new Events;
            HRESULT last = S_OK;
            for (;;) { // no output yet, or it was unplugged: try again
                const HRESULT result = playUntilLost(events);
                if (result != last) log("No sound for the drone for now, error %08lx", static_cast<unsigned long>(result));
                last = result;
                Sleep(3000);
            }
        }).detach();
    });
}
