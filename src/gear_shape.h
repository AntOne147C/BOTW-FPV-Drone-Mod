#pragma once
#include <cstdint>
#include <vector>

#include "airframe.h"
#include "vec.h"

// Link's goggles and radio, and the drones for their shadows, as the game's own models are: big-endian, one buffer for each group of attributes.
// Without anything about Cemu, see game_gear.h for the rest.
struct GearShape {
    enum Bone : uint8_t { Goggles, Radio, LeftStick, RightStick, Drones, Mada = Drones + static_cast<int>(Model::Count), Bones }; // each part moves on its own
    static constexpr int kTextureSize = 64; // texels, RGBA. Small squares of one colour
    static constexpr uint32_t kStrides[4] = { 8, 1, 16, 4 }; // position; bone; normal, tangent, place in the texture, tint; bitangent

    std::vector<uint8_t> buffers[4];
    std::vector<uint8_t> indices; // 16 bits
    std::vector<uint8_t> texture;
    uint32_t vertices() const { return static_cast<uint32_t>(buffers[1].size()); }
    uint32_t corners() const { return static_cast<uint32_t>(indices.size() / 2); }
};

const GearShape& gearShape();
