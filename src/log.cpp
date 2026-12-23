#include "log.h"

#include <windows.h>
#include <share.h>

#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <string>

std::wstring besideDll(const wchar_t* name) {
    HMODULE self = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
        reinterpret_cast<LPCWSTR>(&besideDll), &self);
    wchar_t path[1024] = {};
    if (GetModuleFileNameW(self, path, 1024) == 0) {
        return name;
    }
    const std::wstring file(path);
    return file.substr(0, file.find_last_of(L'\\') + 1) + name;
}

static FILE* openLog() {
    return _wfsopen(besideDll(L"BotwFpv.log").c_str(), L"w", _SH_DENYWR);
}

void logLine(const char* format, ...) {
    static std::mutex mutex;
    std::scoped_lock lock(mutex);
    static FILE* file = openLog();
    if (!file) {
        return;
    }
    SYSTEMTIME t;
    GetLocalTime(&t);
    std::fprintf(file, "[%02d:%02d:%02d.%03d] ", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
    va_list args;
    va_start(args, format);
    std::vfprintf(file, format, args);
    va_end(args);
    std::fputc('\n', file);
    std::fflush(file);
}
