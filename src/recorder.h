#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

// A picture of B G R A bytes, to the NV12 of video encoders, with the colours of HD video (BT.709). Both sizes even.
void toNv12(const uint8_t* bgra, int width, int height, uint8_t* out);

// Records pictures, and what this program plays, to an MP4 file (H.264 and AAC), with what comes with Windows.
class Recorder {
public:
    struct Picture {
        const uint8_t* pixels = nullptr; // B G R A
        long long time = 0;              // of now()
        std::function<bool()> ready;     // waits for the pixels, called from the thread of the recorder
        std::atomic<bool>* busy = nullptr; // set to false once the pixels aren't needed any more
    };

    ~Recorder() { finish(); }
    // `done` is called from another thread at the end, with nothing when it went well.
    void start(const std::wstring& path, int width, int height, std::function<void(const std::string& error)> done);
    bool ready() const { return m_ready && !m_stop; } // for pictures
    void add(const Picture& picture);
    void stop() { m_stop = true; m_wake.notify_one(); } // goes on in the background until busy() is false
    void finish();                                      // waits for the end
    bool busy() const { return m_busy; }
    int width() const { return m_width; }
    int height() const { return m_height; }
    float seconds() const;
    bool sound() const { return m_sound; }

    static long long now(); // 100 ns

private:
    void run(std::wstring path, std::function<void(const std::string&)> done);
    std::string record(const std::wstring& path);

    std::thread m_thread;
    std::atomic<bool> m_busy = false, m_ready = false, m_stop = false, m_sound = false;
    std::atomic<long long> m_start = 0;
    int m_width = 0, m_height = 0;
    std::mutex m_mutex;
    std::condition_variable m_wake;
    std::deque<Picture> m_pictures;
};

// A new file in the player's Videos folder, named after the time. Empty when it can't be made.
std::wstring newVideoFile();
