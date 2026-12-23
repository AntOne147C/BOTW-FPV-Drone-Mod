#include "game_sound.h"

#include <algorithm>

namespace {
// Big-endian, and 0 past the end: the file may be cut or changed by another mod.
struct Bytes {
    std::span<const uint8_t> all;
    uint32_t u8(size_t at) const { return at < all.size() ? all[at] : 0; }
    uint32_t u16(size_t at) const { return u8(at) << 8 | u8(at + 1); }
    uint32_t u32(size_t at) const { return u16(at) << 16 | u16(at + 2); }
    int s16(size_t at) const { return static_cast<int16_t>(u16(at)); }
    bool is(size_t at, std::string_view text) const {
        if (at + text.size() > all.size()) return false;
        return std::equal(text.begin(), text.end(), all.begin() + static_cast<std::ptrdiff_t>(at), [](char a, uint8_t b) { return static_cast<uint8_t>(a) == b; });
    }
};

std::vector<float> decode(const Bytes& b, size_t wave) {
    constexpr uint32_t kDspAdpcm = 2, kLongest = 48000 * 10;
    const size_t info = wave + b.u32(wave + 24), data = wave + b.u32(wave + 36) + 8;
    const uint32_t rate = b.u32(info + 12), count = b.u32(info + 20);
    if (!b.is(wave, "FWAV") || b.u8(info + 8) != kDspAdpcm || rate < 8000 || rate > 48000 || count == 0 || count > kLongest) return {};
    const size_t channel = info + 28 + b.u32(info + 28 + 8); // the first one
    const size_t factors = channel + b.u32(channel + 12);
    size_t at = data + b.u32(channel + 4);
    if (at + (count + 13) / 14 * 8 > b.all.size() + 8) return {};
    std::vector<float> plain;
    plain.reserve(count + 14);
    for (int last = 0, before = 0; plain.size() < count; at += 8) {
        const uint32_t head = b.u8(at);
        const int scale = 1 << (head & 15), one = b.s16(factors + (head >> 4 & 7) * 4), two = b.s16(factors + (head >> 4 & 7) * 4 + 2);
        for (size_t i = 0; i < 14; ++i) {
            const uint32_t pair = b.u8(at + 1 + i / 2);
            const int nibble = static_cast<int>((i & 1 ? pair : pair >> 4) & 15), step = nibble > 7 ? nibble - 16 : nibble;
            const int64_t sum = static_cast<int64_t>(step) * scale * 2048 + 1024 + static_cast<int64_t>(one) * last + static_cast<int64_t>(two) * before;
            before = last;
            last = static_cast<int>(std::clamp<int64_t>(sum >> 11, -32768, 32767));
            plain.push_back(last / 32768.0f);
        }
    }
    plain.resize(count);
    std::vector<float> out(static_cast<size_t>(count) * 48000 / rate);
    for (size_t i = 0; i < out.size(); ++i) {
        const double place = static_cast<double>(i) * rate / 48000;
        const size_t k = std::min<size_t>(static_cast<size_t>(place), count - 1), next = std::min<size_t>(k + 1, count - 1);
        out[i] = plain[k] + (plain[next] - plain[k]) * static_cast<float>(place - static_cast<double>(k));
    }
    return out;
}
}

std::vector<float> soundFromBars(std::span<const uint8_t> file, std::string_view name) {
    const Bytes b{ file };
    if (!b.is(0, "BARS")) return {};
    const uint32_t count = std::min(b.u32(12), 4096u);
    for (uint32_t i = 0; i < count; ++i) {
        const size_t entry = 16 + 4 * static_cast<size_t>(count) + 8 * static_cast<size_t>(i);
        size_t at = b.u32(entry);
        if (!b.is(at, "AMTA")) continue;
        const size_t end = std::min(at + std::min(b.u32(at + 8), 0x10000u), file.size()); // its size, then its parts
        while (at + 8 < end && !b.is(at, "STRG")) at += 4;
        if (at + 8 < end && b.is(at + 8, name) && b.u8(at + 8 + name.size()) == 0) return decode(b, b.u32(entry + 4));
    }
    return {};
}