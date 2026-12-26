#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "vec.h"

// Cemu's CPU state, as passed to functions registered with osLib_registerHLEFunction.
// Layout from Cemu 2.x, as documented by BetterVR (MIT, (c) 2021 Crementif).
struct PPCInterpreter {
    uint32_t instructionPointer;
    uint32_t gpr[32];
    struct { double fp0, fp1; } fpr[32];
    uint32_t fpscr;
    uint8_t cr[32];
    uint8_t xer_ca;
    uint8_t LSQE;
    uint8_t PSE;
    int32_t remainingCycles;
    int32_t skippedCycles;
    struct {
        uint32_t LR;
        uint32_t CTR;
        uint32_t XER;
        uint32_t UPIR;
        uint32_t UGQR[8];
    } spr;

    void returnToCaller() { instructionPointer = spr.LR; }
};

namespace cemu {
using HleFunction = void (*)(PPCInterpreter*);

// Finds the functions Cemu.exe exports. False when the host isn't a compatible Cemu.
bool init();
void registerHle(const char* name, HleFunction function);

extern uint8_t* memoryBase;

// Game memory is big-endian.
inline uint32_t readU32(uint32_t address) {
    if (address < 0x1000000) return 0; // nothing of the game is there: a field of something that doesn't exist
    uint32_t v;
    std::memcpy(&v, memoryBase + address, 4);
    return _byteswap_ulong(v);
}
inline void writeU32(uint32_t address, uint32_t value) {
    if (address < 0x1000000) return;
    value = _byteswap_ulong(value);
    std::memcpy(memoryBase + address, &value, 4);
}
inline float readFloat(uint32_t address) {
    const uint32_t v = readU32(address);
    float f;
    std::memcpy(&f, &v, 4);
    return f;
}
inline void writeFloat(uint32_t address, float value) {
    uint32_t v;
    std::memcpy(&v, &value, 4);
    writeU32(address, v);
}
inline Vec3 readVec3(uint32_t address) {
    return { readFloat(address), readFloat(address + 4), readFloat(address + 8) };
}
inline void writeVec3(uint32_t address, Vec3 v) {
    writeFloat(address, v.x);
    writeFloat(address + 4, v.y);
    writeFloat(address + 8, v.z);
}
// Where the MEM2 area ends. The community's "Extended Memory" graphic pack makes it bigger, once the game is being loaded.
extern uint32_t memoryEnd;
void findMemoryEnd();
inline bool extendedMemory() { return memoryEnd > 0x50000000; }
inline bool isGameText(uint32_t address) { return address >= 0x10000000 && address < memoryEnd; }
// Game objects live in the MEM2 area; anything else is a null or garbage pointer.
inline bool isHeapPointer(uint32_t address) { return isGameText(address) && (address & 3) == 0; }
}
