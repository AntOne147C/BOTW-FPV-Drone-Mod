#include "cemu.h"

#include <windows.h>

namespace cemu {
uint8_t* memoryBase = nullptr;

static void (*s_registerHle)(const char* library, const char* name, HleFunction function) = nullptr;

bool init() {
    const HMODULE exe = GetModuleHandleW(nullptr);
    const auto getBase = reinterpret_cast<void* (*)()>(GetProcAddress(exe, "memory_getBase"));
    s_registerHle = reinterpret_cast<decltype(s_registerHle)>(GetProcAddress(exe, "osLib_registerHLEFunction"));
    if (!getBase || !s_registerHle) {
        return false;
    }
    memoryBase = static_cast<uint8_t*>(getBase());
    return memoryBase != nullptr;
}

void registerHle(const char* name, HleFunction function) {
    s_registerHle("coreinit", name, function);
}
}
