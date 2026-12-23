#include "recorder.h"

#include <windows.h>

#include <audioclient.h>
#include <audioclientactivationparams.h>
#include <codecapi.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mmdeviceapi.h>
#include <shlobj.h>
#include <wrl/client.h>
#include <wrl/implements.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

using Microsoft::WRL::ComPtr;

namespace {
constexpr int kRate = 48000, kChannels = 2;
constexpr long long kSecond = 10000000; // in units of 100 ns

struct Failed {
    const char* what;
    HRESULT result;
};
void need(HRESULT result, const char* what) {
    if (FAILED(result)) throw Failed{ what, result };
}

// What this program plays, everything together.
class ProgramSound {
public:
    struct Piece {
        long long time; // of its first sample
        std::vector<int16_t> samples;
    };

    bool start() {
        AUDIOCLIENT_ACTIVATION_PARAMS params{};
        params.ActivationType = AUDIOCLIENT_ACTIVATION_TYPE_PROCESS_LOOPBACK;
        params.ProcessLoopbackParams.TargetProcessId = GetCurrentProcessId();
        params.ProcessLoopbackParams.ProcessLoopbackMode = PROCESS_LOOPBACK_MODE_INCLUDE_TARGET_PROCESS_TREE;
        PROPVARIANT value{};
        value.vt = VT_BLOB;
        value.blob.cbSize = sizeof params;
        value.blob.pBlobData = reinterpret_cast<BYTE*>(&params);
        const auto handler = Microsoft::WRL::Make<Handler>();
        ComPtr<IActivateAudioInterfaceAsyncOperation> operation;
        if (!handler || FAILED(ActivateAudioInterfaceAsync(VIRTUAL_AUDIO_DEVICE_PROCESS_LOOPBACK, __uuidof(IAudioClient), &value, handler.Get(), &operation))
            || WaitForSingleObject(handler->done, 3000) != WAIT_OBJECT_0) {
            return false;
        }
        HRESULT result = E_FAIL;
        ComPtr<IUnknown> client;
        if (FAILED(operation->GetActivateResult(&result, &client)) || FAILED(result) || FAILED(client.As(&m_client))) return false;
        const WAVEFORMATEX format{ WAVE_FORMAT_PCM, kChannels, kRate, kRate * kChannels * 2, kChannels * 2, 16, 0 };
        return SUCCEEDED(m_client->Initialize(AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_LOOPBACK, 5 * kSecond / 10, 0, &format, nullptr))
            && SUCCEEDED(m_client->GetService(IID_PPV_ARGS(&m_capture))) && SUCCEEDED(m_client->Start());
    }
    void stop() {
        if (m_client) m_client->Stop();
    }
    // The next piece, if there is one
    bool read(Piece& out) {
        BYTE* data = nullptr;
        UINT32 frames = 0;
        DWORD flags = 0;
        UINT64 position = 0, time = 0;
        if (m_capture->GetBuffer(&data, &frames, &flags, &position, &time) != S_OK) return false;
        out.samples.assign(static_cast<size_t>(frames) * kChannels, 0);
        if (!(flags & AUDCLNT_BUFFERFLAGS_SILENT)) std::copy_n(reinterpret_cast<const int16_t*>(data), out.samples.size(), out.samples.begin());
        const long long length = frames * kSecond / kRate;
        out.time = time != 0 && !(flags & AUDCLNT_BUFFERFLAGS_TIMESTAMP_ERROR) ? static_cast<long long>(time) : Recorder::now() - length;
        m_capture->ReleaseBuffer(frames);
        return true;
    }

private:
    struct Handler : Microsoft::WRL::RuntimeClass<Microsoft::WRL::RuntimeClassFlags<Microsoft::WRL::ClassicCom>, Microsoft::WRL::FtmBase, IActivateAudioInterfaceCompletionHandler> {
        HANDLE done = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        ~Handler() { CloseHandle(done); }
        STDMETHODIMP ActivateCompleted(IActivateAudioInterfaceAsyncOperation*) override {
            SetEvent(done);
            return S_OK;
        }
    };
    ComPtr<IAudioClient> m_client;
    ComPtr<IAudioCaptureClient> m_capture;
};

class File {
public:
    File(const std::wstring& path, int width, int height, bool sound, bool hardware) : m_width(width), m_height(height) {
        ComPtr<IMFAttributes> options;
        need(MFCreateAttributes(&options, 2), "options");
        options->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, hardware);
        options->SetUINT32(MF_SINK_WRITER_DISABLE_THROTTLING, TRUE); // late pictures are left out before
        need(MFCreateSinkWriterFromURL(path.c_str(), nullptr, options.Get(), &m_writer), "file");

        const auto video = [&](const GUID& kind) {
            ComPtr<IMFMediaType> type;
            need(MFCreateMediaType(&type), "video type");
            type->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
            type->SetGUID(MF_MT_SUBTYPE, kind);
            type->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
            type->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT709);
            type->SetUINT32(MF_MT_TRANSFER_FUNCTION, MFVideoTransFunc_709);
            type->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT709);
            type->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, MFNominalRange_16_235);
            MFSetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, width, height);
            MFSetAttributeRatio(type.Get(), MF_MT_FRAME_RATE, 60, 1);
            MFSetAttributeRatio(type.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
            return type;
        };
        const auto out = video(MFVideoFormat_H264), in = video(MFVideoFormat_NV12);
        // 24 Mbit/s at 1080p: grass and trees passing by at full speed need it.
        out->SetUINT32(MF_MT_AVG_BITRATE, static_cast<UINT32>(std::max(4000000ll, 24000000ll * width * height / (1920 * 1080))));
        out->SetUINT32(MF_MT_MPEG2_PROFILE, eAVEncH264VProfile_High);
        in->SetUINT32(MF_MT_DEFAULT_STRIDE, width);
        need(m_writer->AddStream(out.Get(), &m_video), "H.264");
        need(m_writer->SetInputMediaType(m_video, in.Get(), nullptr), "H.264 encoder");

        if (sound) {
            const auto audio = [&](const GUID& kind) {
                ComPtr<IMFMediaType> type;
                need(MFCreateMediaType(&type), "sound type");
                type->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio);
                type->SetGUID(MF_MT_SUBTYPE, kind);
                type->SetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, kRate);
                type->SetUINT32(MF_MT_AUDIO_NUM_CHANNELS, kChannels);
                type->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16);
                return type;
            };
            const auto aac = audio(MFAudioFormat_AAC), pcm = audio(MFAudioFormat_PCM);
            aac->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, 24000); // 192 kbit/s
            pcm->SetUINT32(MF_MT_AUDIO_BLOCK_ALIGNMENT, kChannels * 2);
            pcm->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, kRate * kChannels * 2);
            need(m_writer->AddStream(aac.Get(), &m_audio), "AAC");
            need(m_writer->SetInputMediaType(m_audio, pcm.Get(), nullptr), "AAC encoder");
        }
        need(m_writer->BeginWriting(), "encoder");
    }

    void picture(const uint8_t* bgra, long long time) {
        if (time <= m_last) return;
        write(m_video, static_cast<DWORD>(m_width * m_height * 3 / 2), time, kSecond / 60, [&](BYTE* to) { toNv12(bgra, m_width, m_height, to); });
        m_last = time;
    }

    // Keeps the sound in step with the pictures: fills holes with silence, leaves out what comes twice.
    void sound(const int16_t* samples, long long frames, long long time) {
        constexpr long long kLoose = kRate / 20;
        const long long at = time * kRate / kSecond;
        long long skip = 0;
        if (at > m_played + kLoose) silence(at);
        else if (at < 0 || at < m_played - kLoose) skip = std::min(frames, m_played - at);
        if (frames > skip) sound(samples + skip * kChannels, frames - skip);
    }
    void silence(long long until) {
        const std::vector<int16_t> none(static_cast<size_t>(kRate / 10) * kChannels, 0);
        while (m_played < until) sound(none.data(), std::min<long long>(kRate / 10, until - m_played));
    }

    void close() { need(m_writer->Finalize(), "end of the file"); }

private:
    void sound(const int16_t* samples, long long frames) {
        const DWORD size = static_cast<DWORD>(frames * kChannels * 2);
        write(m_audio, size, m_played * kSecond / kRate, frames * kSecond / kRate, [&](BYTE* to) { memcpy(to, samples, size); });
        m_played += frames;
    }

    template <class Fill>
    void write(DWORD stream, DWORD size, long long time, long long length, Fill fill) {
        ComPtr<IMFMediaBuffer> buffer;
        ComPtr<IMFSample> sample;
        BYTE* data = nullptr;
        need(MFCreateMemoryBuffer(size, &buffer), "memory");
        need(buffer->Lock(&data, nullptr, nullptr), "memory");
        fill(data);
        buffer->Unlock();
        buffer->SetCurrentLength(size);
        need(MFCreateSample(&sample), "memory");
        sample->AddBuffer(buffer.Get());
        sample->SetSampleTime(time);
        sample->SetSampleDuration(length);
        need(m_writer->WriteSample(stream, sample.Get()), "writing");
    }

    ComPtr<IMFSinkWriter> m_writer;
    int m_width, m_height;
    DWORD m_video = 0, m_audio = 0;
    long long m_last = -1, m_played = 0; // time of the last picture, sound samples written
};
}

void toNv12(const uint8_t* bgra, int width, int height, uint8_t* out) {
    // 16.16 fixed point, from 0..255 to 16..235 and 16..240
    uint8_t* colours = out + static_cast<size_t>(width) * height;
    for (int y = 0; y < height; y += 2) {
        const uint8_t* rows[2] = { bgra + static_cast<size_t>(y) * width * 4, bgra + static_cast<size_t>(y + 1) * width * 4 };
        uint8_t* light[2] = { out + static_cast<size_t>(y) * width, out + static_cast<size_t>(y + 1) * width };
        uint8_t* uv = colours + static_cast<size_t>(y / 2) * width;
        for (int r = 0; r < 2; ++r) {
            const uint8_t* p = rows[r];
            uint8_t* to = light[r];
            for (int x = 0; x < width; ++x) {
                to[x] = static_cast<uint8_t>((p[x * 4 + 2] * 11966 + p[x * 4 + 1] * 40254 + p[x * 4] * 4064 + (16 << 16) + 32768) >> 16);
            }
        }
        for (int x = 0; x < width; x += 2) {
            const uint8_t* a = rows[0] + x * 4;
            const uint8_t* b = rows[1] + x * 4;
            const int blue = a[0] + a[4] + b[0] + b[4], green = a[1] + a[5] + b[1] + b[5], red = a[2] + a[6] + b[2] + b[6];
            uv[x] = static_cast<uint8_t>((red * -6596 + green * -22189 + blue * 28785 + (128 << 18) + 131072) >> 18);
            uv[x + 1] = static_cast<uint8_t>((red * 28785 + green * -26145 + blue * -2640 + (128 << 18) + 131072) >> 18);
        }
    }
}

long long Recorder::now() {
    LARGE_INTEGER count, frequency;
    QueryPerformanceCounter(&count);
    QueryPerformanceFrequency(&frequency);
    return count.QuadPart / frequency.QuadPart * kSecond + count.QuadPart % frequency.QuadPart * kSecond / frequency.QuadPart;
}

float Recorder::seconds() const { return m_ready ? static_cast<float>(now() - m_start) / kSecond : 0; }

void Recorder::start(const std::wstring& path, int width, int height, std::function<void(const std::string&)> done) {
    finish();
    m_width = width;
    m_height = height;
    m_stop = m_ready = m_sound = false;
    m_busy = true;
    m_thread = std::thread(&Recorder::run, this, path, std::move(done));
}

void Recorder::add(const Picture& picture) {
    {
        std::scoped_lock lock(m_mutex);
        if (ready()) {
            m_pictures.push_back(picture);
            m_wake.notify_one();
            return;
        }
    }
    *picture.busy = false;
}

void Recorder::finish() {
    if (m_thread.joinable()) {
        stop();
        m_thread.join();
    }
}

void Recorder::run(std::wstring path, std::function<void(const std::string&)> done) {
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    std::string error;
    try {
        error = record(path);
    } catch (const Failed& f) {
        char text[128];
        std::snprintf(text, sizeof text, "%s, error %08lx", f.what, static_cast<unsigned long>(f.result));
        error = text;
    } catch (const std::exception& e) {
        error = e.what();
    }
    {
        std::scoped_lock lock(m_mutex);
        m_ready = false;
        for (const Picture& picture : m_pictures) *picture.busy = false;
        m_pictures.clear();
    }
    CoUninitialize();
    done(error);
    m_busy = false;
}

std::string Recorder::record(const std::wstring& path) {
    if (!LoadLibraryW(L"mfplat.dll") || !LoadLibraryW(L"mfreadwrite.dll")) {
        return "this Windows has no Media Foundation: install its Media Feature Pack, in the optional features";
    }
    need(MFStartup(MF_VERSION, MFSTARTUP_LITE), "Media Foundation");
    struct Shutdown { ~Shutdown() { MFShutdown(); } } shutdown;
    ProgramSound program;
    const bool sound = program.start();
    m_sound = sound;
    std::unique_ptr<File> file;
    try {
        file = std::make_unique<File>(path, m_width, m_height, sound, true);
    } catch (const Failed&) { // the graphics card can't, or is busy
        file = std::make_unique<File>(path, m_width, m_height, sound, false);
    }
    const long long start = now();
    m_start = start;
    m_ready = true;
    bool any = false;
    for (;;) {
        Picture picture;
        bool last = false;
        {
            std::unique_lock lock(m_mutex);
            m_wake.wait_for(lock, std::chrono::milliseconds(20), [&] { return !m_pictures.empty() || m_stop; });
            if (!m_pictures.empty()) {
                picture = std::move(m_pictures.front());
                m_pictures.pop_front();
            } else {
                last = m_stop;
            }
        }
        if (picture.pixels) {
            struct Release { std::atomic<bool>& busy; ~Release() { busy = false; } } release{ *picture.busy };
            if (picture.ready()) {
                file->picture(picture.pixels, std::max(0ll, picture.time - start));
                any = true;
            }
        }
        if (sound) {
            for (ProgramSound::Piece piece; program.read(piece);) {
                file->sound(piece.samples.data(), static_cast<long long>(piece.samples.size() / kChannels), piece.time - start);
            }
            // Nothing comes while the program is silent.
            file->silence((now() - start - kSecond / 2) * kRate / kSecond);
        }
        if (last) break;
    }
    program.stop();
    if (!any) throw Failed{ "no picture", E_ABORT };
    file->close();
    return {};
}

std::wstring newVideoFile() {
    PWSTR videos = nullptr;
    std::wstring folder;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Videos, KF_FLAG_CREATE, nullptr, &videos))) folder = videos;
    CoTaskMemFree(videos);
    if (folder.empty()) return {};
    folder += L"\\BOTW FPV";
    if (!CreateDirectoryW(folder.c_str(), nullptr) && GetLastError() != ERROR_ALREADY_EXISTS) return {};
    SYSTEMTIME t;
    GetLocalTime(&t);
    wchar_t name[64];
    swprintf_s(name, L"\\BOTW FPV %04u-%02u-%02u %02u-%02u-%02u.mp4", t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond);
    return folder + name;
}
