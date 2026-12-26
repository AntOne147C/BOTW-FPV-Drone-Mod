#include "gear_shape.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

#include "drone_model.h"

namespace {
void put16(std::vector<uint8_t>& out, uint32_t value) { out.insert(out.end(), { static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value) }); }
void put32(std::vector<uint8_t>& out, uint32_t value) {
    put16(out, value >> 16);
    put16(out, value & 0xFFFF);
}
// Half a float. Everything here is between 1/16000 and 1000, or as good as 0.
uint32_t half(float value) {
    const float size = std::fabs(value);
    if (size < 1 / 16000.0f) return 0;
    int power = 0;
    const int digits = static_cast<int>(std::lround(std::frexp(size, &power) * 2048));
    return (value < 0 ? 0x8000u : 0u) + (static_cast<uint32_t>(power + 14) << 10) + static_cast<uint32_t>(digits - 1024);
}
uint32_t packed10(Vec3 n) {
    const auto part = [](float v) { return static_cast<uint32_t>(std::lround(v * 511)) & 0x3FF; };
    return part(n.x) | part(n.y) << 10 | part(n.z) << 20;
}
uint32_t packed8(Vec3 v) {
    const auto part = [](float f) { return static_cast<uint32_t>(std::lround(f * 127)) & 0xFF; };
    return part(v.x) << 24 | part(v.y) << 16 | part(v.z) << 8 | 0x7F;
}

std::tuple<int, int, int> cellOf(Vec3 p, float size) {
    const auto part = [&](float f) { return static_cast<int>(std::lround(f / size)); };
    return { part(p.x), part(p.y), part(p.z) };
}

struct Writer {
    static constexpr int kCell = 4, kCells = GearShape::kTextureSize / kCell;
    GearShape out;
    std::vector<uint32_t> colors; // RGBA, one for each square

    int square(Vec3 color) {
        const auto part = [](float v) { return static_cast<uint32_t>(std::lround(std::clamp(v, 0.0f, 1.0f) * 51)) * 5; }; // close ones share theirs
        const uint32_t rgba = part(color.x) << 24 | part(color.y) << 16 | part(color.z) << 8 | 0xFF;
        const auto found = std::find(colors.begin(), colors.end(), rgba);
        if (found != colors.end()) return static_cast<int>(found - colors.begin());
        if (colors.size() < kCells * kCells) colors.push_back(rgba);
        return static_cast<int>(colors.size()) - 1;
    }
    void add(const Mesh& mesh, GearShape::Bone bone) {
        std::map<std::tuple<uint32_t, uint32_t, uint32_t, uint32_t, int>, uint32_t> known; // place, normal and colour: many corners are the same
        for (const Mesh::Triangle& triangle : mesh.triangles) {
            const int color = square(triangle.color);
            int corner[3] = { triangle.corner[0], triangle.corner[1], triangle.corner[2] };
            const Mesh::Vertex &a = mesh.vertices[corner[0]], &b = mesh.vertices[corner[1]], &c = mesh.vertices[corner[2]];
            const Vec3 flat = cross(b.pos - a.pos, c.pos - a.pos);
            if (length(flat) < 1e-9f) continue;
            if (dot(flat, a.normal + b.normal + c.normal) < 0) std::swap(corner[1], corner[2]); // the game doesn't draw their backs
            for (const int i : corner) {
                const Mesh::Vertex& v = mesh.vertices[i];
                const auto [at, fresh] = known.try_emplace({ half(v.pos.x), half(v.pos.y), half(v.pos.z), packed10(normalize(v.normal, { 0, 1, 0 })), color }, out.vertices());
                if (fresh) vertex(mesh.vertices[i], color, bone);
                put16(out.indices, at->second);
            }
        }
    }
    // Only for its shadow: without colours, and with the smallest details merged until it is light enough. The game's shadows are
    // all or nothing: thin slices of what the propellers sweep make it look half as dark.
    void addShadow(const Mesh& mesh, GearShape::Bone bone) {
        constexpr size_t kMostVertices = 1200;
        float cell = mesh.reach / 80;
        for (std::set<std::tuple<int, int, int>> places;; cell *= 1.1f, places.clear()) {
            for (const Mesh::Triangle& t : mesh.triangles) if (t.alpha >= 1) for (const int i : t.corner) places.insert(cellOf(mesh.vertices[i].pos, cell));
            if (places.size() <= kMostVertices) break;
        }
        std::map<std::tuple<int, int, int>, uint32_t> known;
        uint32_t hub = 0;
        Vec3 hubAt;
        for (const Mesh::Triangle& triangle : mesh.triangles) {
            if (triangle.alpha < 1) {
                if (triangle.alpha > 0.3f) continue; // the blades
                Mesh::Vertex centre = mesh.vertices[triangle.corner[0]], from = mesh.vertices[triangle.corner[1]], to = mesh.vertices[triangle.corner[2]];
                if (hub == 0 || length(centre.pos - hubAt) > 1e-5f) {
                    hub = out.vertices();
                    hubAt = centre.pos;
                    vertex(centre, 0, bone);
                }
                to.pos = (from.pos + to.pos) * 0.5f;
                const uint32_t rim = out.vertices();
                vertex(from, 0, bone);
                vertex(to, 0, bone);
                for (const uint32_t c : { hub, rim, rim + 1, hub, rim + 1, rim }) put16(out.indices, c); // seen from both sides
                continue;
            }
            const Mesh::Vertex* v[3] = { &mesh.vertices[triangle.corner[0]], &mesh.vertices[triangle.corner[1]], &mesh.vertices[triangle.corner[2]] };
            if (dot(cross(v[1]->pos - v[0]->pos, v[2]->pos - v[0]->pos), v[0]->normal + v[1]->normal + v[2]->normal) < 0) std::swap(v[1], v[2]);
            uint32_t corner[3];
            for (int i = 0; i < 3; ++i) {
                const auto [at, fresh] = known.try_emplace(cellOf(v[i]->pos, cell), out.vertices());
                if (fresh) vertex(*v[i], 0, bone);
                corner[i] = at->second;
            }
            if (corner[0] == corner[1] || corner[1] == corner[2] || corner[2] == corner[0]) continue;
            for (const uint32_t c : corner) put16(out.indices, c);
        }
    }
    void vertex(const Mesh::Vertex& v, int color, GearShape::Bone bone) {
        for (const float f : { v.pos.x, v.pos.y, v.pos.z, 1.0f }) put16(out.buffers[0], half(f));
        out.buffers[1].push_back(bone);
        const Vec3 n = normalize(v.normal, { 0, 1, 0 }), t = normalize(cross(n, std::fabs(n.y) < 0.9f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 }));
        put32(out.buffers[2], packed10(n));
        put32(out.buffers[2], packed8(t));
        put16(out.buffers[2], half((color % kCells + 0.5f) / kCells));
        put16(out.buffers[2], half((color / kCells + 0.5f) / kCells));
        put32(out.buffers[2], 0xFFFFFFFF);
        put32(out.buffers[3], packed8(cross(n, t)));
    }
    void paint() {
        colors.resize(kCells * kCells, 0xFF);
        for (int y = 0; y < GearShape::kTextureSize; ++y) for (int x = 0; x < GearShape::kTextureSize; ++x) put32(out.texture, colors[y / kCell * kCells + x / kCell]);
    }
};
}

const GearShape& gearShape() {
    static const GearShape shape = [] {
        Writer w;
        w.add(gogglesMesh(), GearShape::Goggles);
        w.add(radioMesh(), GearShape::Radio);
        w.add(stickMesh(), GearShape::LeftStick);
        w.add(stickMesh(), GearShape::RightStick);
        for (int i = 0; i < static_cast<int>(Model::Count); ++i) w.addShadow(meshOf(static_cast<Model>(i)), static_cast<GearShape::Bone>(GearShape::Drones + i));
        w.addShadow(madaMesh(), GearShape::Mada);
        w.paint();
        return std::move(w.out);
    }();
    return shape;
}
