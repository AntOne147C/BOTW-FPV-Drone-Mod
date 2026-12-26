#include "game_gear.h"

#include <windows.h>

#include <iterator>

#include "cemu.h"
#include "drone_model.h"
#include "gear_shape.h"
#include "log.h"

namespace {
// What Cemu keeps for the code of graphic packs. They fill it from the start, the sounds use its end (see hooks.cpp).
constexpr uint32_t kRoom = 0x01B00000, kRoomEnd = 0x01BF0000;

// The model in the game's memory (nw::g3d). Places in it are written relative to themselves.
constexpr uint32_t kSkeletonWorld = 0x10, kFmdl = 0x464D444C, kShapes = 0x14, kMaterials = 0x18;
constexpr uint32_t kShapeVertices = 0x20, kShapeLods = 0x24, kLodSize = 0x1C, kLodIndices = 0x14, kBufferData = 0x14, kBuffers = 0x18, kBufferSize = 0x18;
constexpr uint32_t kMaterialTextures = 0x28, kTexturePicture = 0x28, kTextureRegisters = 0x8C;
constexpr uint32_t kShapeCount = 4, kOurs = 2, kLodCount = 2; // its third shape becomes ours, the others vanish
constexpr uint32_t kResourceSize = 0x40000, kUnitSize = 0x10000;

// Orders for the graphics card, ready in memory
constexpr uint32_t kSetResource = 0xC0076D00, kDrawIndexed = 0xC0042701;

uint32_t follow(uint32_t at) {
    const uint32_t offset = cemu::readU32(at);
    return offset ? at + offset : 0;
}
uint32_t entry(uint32_t list, uint32_t index) { return follow(list + 8 + 16 * (index + 1) + 12); } // of a dictionary

struct Stored { uint32_t buffers[4], indices, nothing, colors, flat; };
// Copies our shapes where the game can draw them from. Once is enough.
const Stored* store() {
    static Stored stored;
    static int state = 0; // 1 = there, -1 = no room
    if (state != 0) return state > 0 ? &stored : nullptr;
    const GearShape& shape = gearShape();
    uint32_t next = kRoom;
    MEMORY_BASIC_INFORMATION room{};
    const auto usable = VirtualQuery(cemu::memoryBase + kRoom, &room, sizeof room) != 0 && room.State == MEM_COMMIT && (room.Protect & (PAGE_READWRITE | PAGE_EXECUTE_READWRITE));
    const auto put = [&](const std::vector<uint8_t>& bytes) {
        const uint32_t at = next, end = at + static_cast<uint32_t>(bytes.size());
        next = (end + 0xFF) & ~0xFFu;
        if (usable && end <= kRoomEnd) std::memcpy(cemu::memoryBase + at, bytes.data(), bytes.size());
        return at;
    };
    for (int i = 0; i < 4; ++i) stored.buffers[i] = put(shape.buffers[i]);
    stored.indices = put(shape.indices);
    stored.nothing = put(std::vector<uint8_t>(16));
    stored.colors = put(shape.texture);
    std::vector<uint8_t> flat;
    for (size_t i = 0; i < shape.texture.size(); i += 4) flat.insert(flat.end(), { 128, 128, 255, 255 });
    stored.flat = put(flat);
    state = usable && next <= kRoomEnd && shape.vertices() < 0x10000 ? 1 : -1;
    logLine("Gear and shadows: %u vertices, %u triangles, %u KB%s", shape.vertices(), shape.corners() / 3, (next - kRoom) / 1024, state > 0 ? "" : ", no room for them");
    return state > 0 ? &stored : nullptr;
}

template <typename Found>
void find(uint32_t from, uint32_t size, uint32_t order, Found found) {
    for (uint32_t at = from; at < from + size; at += 4) if (cemu::readU32(at) == order) found(at + 8);
}
}

void GameGear::change(uint32_t address, uint32_t value) {
    m_changes.push_back({ address, cemu::readU32(address), value });
    cemu::writeU32(address, value);
}

bool GameGear::dress(uint32_t unit, uint32_t skeleton) {
    if (!shape(skeleton)) return false;
    if (m_unit != unit) {
        const uint32_t textures = follow(entry(follow(m_model + kMaterials), kOurs) + kMaterialTextures);
        for (uint32_t i = 0; i < 2; ++i) m_textures[i] = { follow(textures + i * 8 + 4), (i ? store()->flat : store()->colors) >> 8 };
        m_unit = unit;
    }
    paint();
    return true;
}

bool GameGear::shape(uint32_t skeleton) {
    uint32_t model = cemu::readU32(skeleton);
    for (int i = 0; i < 0x400 && cemu::readU32(model) != kFmdl; ++i) model -= 4;
    if (cemu::readU32(model) != kFmdl) return false;
    if (m_model == model && !m_changes.empty() && cemu::readU32(m_changes.front().address) == m_changes.front().after) return true;
    constexpr int kMostTries = 240;
    const Stored* stored = m_tries < kMostTries ? store() : nullptr;
    if (!stored) return false;
    undress();
    ++m_tries;
    const GearShape& shape = gearShape();
    const uint32_t shapes = follow(model + kShapes), materials = follow(model + kMaterials);
    if (cemu::readU32(shapes + 4) != kShapeCount || cemu::readU32(materials + 4) != kShapeCount) return false;

    // What the orders have to be about: the floor's own buffers
    uint32_t buffers[4];
    for (uint32_t i = 0; i < 4; ++i) {
        const uint32_t buffer = follow(follow(entry(shapes, kOurs) + kShapeVertices) + kBuffers) + i * kBufferSize;
        if (cemu::readU32(buffer + 0x0C) >> 16 != GearShape::kStrides[i]) return false;
        buffers[i] = follow(buffer + kBufferData);
    }
    uint32_t indices[kShapeCount * kLodCount];
    for (uint32_t i = 0; i < std::size(indices); ++i) {
        indices[i] = follow(follow(follow(entry(shapes, i / kLodCount) + kShapeLods) + i % kLodCount * kLodSize + kLodIndices) + kBufferData);
    }
    int vertexOrders = 0, drawOrders = 0;
    find(model, kResourceSize, kSetResource, [&](uint32_t at) {
        const uint32_t address = cemu::readU32(at);
        for (uint32_t i = 0; i < 4; ++i) {
            if (address != buffers[i]) continue;
            change(at, stored->buffers[i]);
            change(at + 4, static_cast<uint32_t>(shape.buffers[i].size()) - 1);
            ++vertexOrders;
            break;
        }
    });
    find(model, kResourceSize, kDrawIndexed, [&](uint32_t at) {
        const uint32_t address = cemu::readU32(at);
        for (uint32_t i = 0; i < std::size(indices); ++i) {
            if (address != indices[i]) continue;
            const bool ours = i / kLodCount == kOurs;
            change(at, ours ? stored->indices : stored->nothing);
            change(at + 8, ours ? shape.corners() : 3);
            ++drawOrders;
            break;
        }
    });
    const bool all = vertexOrders >= 4 && drawOrders >= static_cast<int>(std::size(indices));
    if (all || m_tries == kMostTries) {
        logLine("Gear %s: %d vertex and %d draw orders", all ? "ready" : "can't be shown", vertexOrders, drawOrders);
    }
    if (!all) return false;
    m_model = model;
    m_tries = 0;
    return true;
}

void GameGear::paint() {
    // Read again each time: the game finishes loading them after it made the object
    uint32_t first[2], second[2], picture[2];
    for (uint32_t i = 0; i < 2; ++i) {
        first[i] = cemu::readU32(m_textures[i].from + kTextureRegisters);
        second[i] = cemu::readU32(m_textures[i].from + kTextureRegisters + 4);
        picture[i] = cemu::readU32(m_textures[i].from + kTexturePicture) >> 8;
    }
    find(m_unit & ~0xFFFu, kUnitSize, kSetResource, [&](uint32_t at) {
        for (uint32_t i = 0; i < 2; ++i) {
            if (cemu::readU32(at) != first[i] || cemu::readU32(at + 4) != second[i] || cemu::readU32(at + 8) != picture[i]) continue;
            constexpr uint32_t kSize = GearShape::kTextureSize, kLinear = 1, kRgba8 = 0x1A;
            cemu::writeU32(at, (first[i] & 0x87) | kLinear << 3 | (kSize / 8 - 1) << 8 | (kSize - 1) << 19);
            cemu::writeU32(at + 4, (kSize - 1) | kRgba8 << 26);
            cemu::writeU32(at + 8, m_textures[i].ours);
            cemu::writeU32(at + 12, m_textures[i].ours);
            cemu::writeU32(at + 20, cemu::readU32(at + 20) & ~0xFu); // no smaller ones
            break;
        }
    });
}

void GameGear::undress() {
    bool same = true; // the game may have put something else there
    for (const Change& c : m_changes) same = same && cemu::readU32(c.address) == c.after;
    if (same) for (const Change& c : m_changes) cemu::writeU32(c.address, c.before);
    m_changes.clear();
    m_model = m_unit = 0;
}

void GameGear::place(uint32_t skeleton, Vec3 where, const Places& places) {
    constexpr uint32_t kBones = 15, kFirst = 2; // its pieces come after two roots
    static_assert(kFirst + GearShape::Bones <= kBones);
    const uint32_t matrices = cemu::readU32(skeleton + kSkeletonWorld);
    if (!cemu::isHeapPointer(matrices)) return;
    for (uint32_t bone = 0; bone < kBones; ++bone) {
        const Place place = bone >= kFirst && bone < kFirst + GearShape::Bones ? places[bone - kFirst] : Place{};
        const DronePose& pose = place.pose;
        const Vec3 columns[4] = { pose.right() * place.size, pose.up * place.size, -pose.fwd * place.size, place.size > 0 ? pose.pos : where };
        for (uint32_t c = 0; c < 4; ++c) {
            const uint32_t at = matrices + bone * 48 + c * 4;
            cemu::writeFloat(at, columns[c].x);
            cemu::writeFloat(at + 16, columns[c].y);
            cemu::writeFloat(at + 32, columns[c].z);
        }
    }
}
