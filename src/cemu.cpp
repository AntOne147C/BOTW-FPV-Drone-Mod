#include "cemu.h"

#include <windows.h>

namespace cemu {
uint8_t* memoryBase = nullptr;
uint32_t memoryEnd = 0x50000000;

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

void findMemoryEnd() {
    MEMORY_BASIC_INFORMATION area;
    uint32_t end = 0x50000000;
    while (end < 0xA0000000 && VirtualQuery(memoryBase + end, &area, sizeof area) != 0 && area.State == MEM_COMMIT && (area.Protect & (PAGE_READWRITE | PAGE_EXECUTE_READWRITE))) {
        const uint64_t next = static_cast<uint64_t>(static_cast<uint8_t*>(area.BaseAddress) + area.RegionSize - memoryBase);
        end = static_cast<uint32_t>(next < 0xA0000000 ? next : 0xA0000000);
    }
    memoryEnd = end;
}

void registerHle(const char* name, HleFunction function) {
    s_registerHle("coreinit", name, function);
}
}
