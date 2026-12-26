#pragma once
// Where the time goes, for development only: built with -DBOTWFPV_PROFILE=ON, the log says it every 5 seconds.
#ifdef BOTWFPV_PROFILE
#include <algorithm>
#include <atomic>
#include <chrono>

#include "log.h"

class Profile {
public:
    explicit Profile(const char* name) : m_name(name), m_next(s_first.exchange(this)) {}
    void add(long long ns) {
        ++m_calls;
        m_total += ns;
        long long most = m_most;
        while (ns > most && !m_most.compare_exchange_weak(most, ns)) {}
        tell();
    }

private:
    static void tell() {
        using Clock = std::chrono::steady_clock;
        static std::atomic<long long> s_last = 0;
        const long long now = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
        long long last = s_last;
        if (now - last < 5000 || !s_last.compare_exchange_strong(last, now) || last == 0) return;
        const double seconds = (now - last) / 1000.0;
        for (Profile* p = s_first; p != nullptr; p = p->m_next) {
            const long long calls = p->m_calls.exchange(0), total = p->m_total.exchange(0), most = p->m_most.exchange(0);
            if (calls > 0) logLine("PROFILE %-22s %8.0f calls/s %8.3f ms/s  most %.3f ms", p->m_name, calls / seconds, total / 1e6 / seconds, most / 1e6);
        }
    }
    const char* m_name;
    std::atomic<long long> m_calls = 0, m_total = 0, m_most = 0;
    Profile* m_next;
    static inline std::atomic<Profile*> s_first = nullptr;
};
class Timed {
public:
    explicit Timed(Profile& to) : m_to(to) {}
    ~Timed() { m_to.add(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - m_start).count()); }

private:
    Profile& m_to;
    std::chrono::steady_clock::time_point m_start = std::chrono::steady_clock::now();
};
#define TIMED_JOIN(a, b) a##b
#define TIMED_AS(name, line) static Profile TIMED_JOIN(profileOf, line)(name); const Timed TIMED_JOIN(timedAt, line)(TIMED_JOIN(profileOf, line))
#define TIMED(name) TIMED_AS(name, __LINE__)
#else
#define TIMED(name)
#endif
