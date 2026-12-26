#include "drone_model.h"

#include <windows.h>

#include <algorithm>
#include <cstring>
#include <span>
#include <tuple>

#include "../resources/models.h"

namespace {
constexpr float kPi = 3.14159265f;
constexpr Vec3 kCarbon{ 0.10f, 0.105f, 0.115f }, kMetal{ 0.62f, 0.64f, 0.67f }, kBlack{ 0.05f, 0.05f, 0.055f }, kGlass{ 0.10f, 0.16f, 0.24f };

struct Builder {
    Mesh mesh;
    float turn = 0;    // everything added is turned around Y first, then moved
    Vec3 move;
    int prop = -1;
    float alpha = 1, shine = 0.15f, glow = 0;

    int point(Vec3 p, Vec3 n) {
        const Vec3 y{ 0, 1, 0 };
        mesh.vertices.push_back({ rotate(p, y, turn) + move, rotate(n, y, turn), prop });
        return static_cast<int>(mesh.vertices.size()) - 1;
    }
    void face(int a, int b, int c, Vec3 color) { mesh.triangles.push_back({ { a, b, c }, color, alpha, shine, glow }); }
    void quad(Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 n, Vec3 color) {
        const int i = point(a, n);
        point(b, n);
        point(c, n);
        point(d, n);
        face(i, i + 1, i + 2, color);
        face(i, i + 2, i + 3, color);
    }

    // `lean` tips it nose up, in radians
    void box(Vec3 centre, Vec3 half, Vec3 color, float lean = 0) {
        const Vec3 x{ half.x, 0, 0 }, y = rotate({ 0, half.y, 0 }, { 1, 0, 0 }, lean), z = rotate({ 0, 0, half.z }, { 1, 0, 0 }, lean);
        const Vec3 axes[3] = { x, y, z };
        for (int i = 0; i < 3; ++i) {
            for (float s : { 1.0f, -1.0f }) {
                const Vec3 n = axes[i] * s, u = axes[(i + 1) % 3], v = axes[(i + 2) % 3];
                quad(centre + n - u - v, centre + n + u - v, centre + n + u + v, centre + n - u + v, normalize(n), color);
            }
        }
    }
    // A round bar from a to b, thinner at the end if wanted
    void bar(Vec3 a, Vec3 b, float radiusA, float radiusB, Vec3 color, int sides = 14) {
        const Vec3 way = normalize(b - a), u = normalize(cross(way, std::fabs(way.y) < 0.9f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 })), v = cross(way, u);
        const auto around = [&](int i) { const float t = 2 * kPi * i / sides; return u * std::cos(t) + v * std::sin(t); };
        for (int i = 0; i < sides; ++i) {
            const Vec3 p = around(i), q = around(i + 1);
            const int k = point(a + p * radiusA, p);
            point(b + p * radiusB, p);
            point(b + q * radiusB, q);
            point(a + q * radiusA, q);
            face(k, k + 1, k + 2, color);
            face(k, k + 2, k + 3, color);
            const int end = point(b, way);
            point(b + p * radiusB, way);
            point(b + q * radiusB, way);
            face(end, end + 1, end + 2, color);
            const int start = point(a, -way);
            point(a + p * radiusA, -way);
            point(a + q * radiusA, -way);
            face(start, start + 1, start + 2, color);
        }
    }
    // A box with round edges
    void pad(Vec3 centre, Vec3 half, float round, Vec3 color) {
        constexpr int kRings = 9, kSides = 16;
        const auto corner = [&](int ring, int side) {
            const float a = kPi / 2 - kPi * ring / kRings, b = 2 * kPi * (side + 0.5f) / kSides;
            const Vec3 way{ std::cos(a) * std::cos(b), std::sin(a), std::cos(a) * std::sin(b) };
            const Vec3 inner{ std::copysign(half.x - round, std::cos(b)), std::copysign(half.y - round, std::sin(a)), std::copysign(half.z - round, std::sin(b)) };
            return point(centre + inner + way * round, normalize(way));
        };
        for (int i = 0; i < kRings; ++i) {
            for (int j = 0; j < kSides; ++j) {
                const int k = corner(i, j);
                corner(i + 1, j);
                corner(i + 1, j + 1);
                corner(i, j + 1);
                face(k, k + 1, k + 2, color);
                face(k, k + 2, k + 3, color);
            }
        }
        for (float s : { 1.0f, -1.0f }) {
            const float x = half.x - round, z = half.z - round, y = centre.y + half.y * s;
            quad({ centre.x - x, y, centre.z - z }, { centre.x + x, y, centre.z - z }, { centre.x + x, y, centre.z + z }, { centre.x - x, y, centre.z + z }, { 0, s, 0 }, color);
        }
    }
    void ball(Vec3 centre, Vec3 radius, Vec3 color, int sides = 20, bool top = false) {
        const int rings = top ? sides / 4 : sides / 2;
        const auto at = [&](int ring, int side) {
            const float a = kPi / 2 - (top ? kPi / 2 : kPi) * ring / rings, b = 2 * kPi * side / sides;
            return Vec3{ std::cos(a) * std::cos(b), std::sin(a), std::cos(a) * std::sin(b) };
        };
        for (int i = 0; i < rings; ++i) {
            for (int j = 0; j < sides; ++j) {
                const Vec3 corners[4] = { at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1) };
                int k = 0;
                for (int c = 0; c < 4; ++c) {
                    const Vec3 p = corners[c];
                    const int added = point(centre + Vec3{ p.x * radius.x, p.y * radius.y, p.z * radius.z },
                        normalize({ p.x / radius.x, p.y / radius.y, p.z / radius.z }));
                    if (c == 0) k = added;
                }
                face(k, k + 1, k + 2, color);
                face(k, k + 2, k + 3, color);
            }
        }
    }
    // The guard around a propeller
    void duct(Vec3 centre, float inner, float outer, float half, Vec3 color, int sides = 36) {
        for (int i = 0; i < sides; ++i) {
            const auto way = [&](int k) { const float t = 2 * kPi * k / sides; return Vec3{ std::cos(t), 0, std::sin(t) }; };
            const Vec3 p = way(i), q = way(i + 1), up{ 0, half, 0 };
            const auto wall = [&](float radius, float side) {
                const int k = point(centre + p * radius - up, p * side);
                point(centre + p * radius + up, p * side);
                point(centre + q * radius + up, q * side);
                point(centre + q * radius - up, q * side);
                face(k, k + 1, k + 2, color);
                face(k, k + 2, k + 3, color);
            };
            wall(outer, 1);
            wall(inner, -1);
            for (float s : { 1.0f, -1.0f }) {
                quad(centre + p * inner + up * s, centre + p * outer + up * s, centre + q * outer + up * s, centre + q * inner + up * s, { 0, s, 0 }, color);
            }
        }
    }
    void motor(Vec3 base, float radius, float height, Vec3 bell) {
        bar(base, base + Vec3{ 0, height * 0.35f, 0 }, radius * 0.92f, radius * 0.92f, kBlack, 16);
        shine = 0.6f;
        bar(base + Vec3{ 0, height * 0.35f, 0 }, base + Vec3{ 0, height, 0 }, radius, radius * 0.94f, bell, 16);
        bar(base + Vec3{ 0, height, 0 }, base + Vec3{ 0, height * 1.45f, 0 }, radius * 0.3f, radius * 0.25f, kMetal, 8);
        shine = 0.15f;
    }
    void propeller(Vec3 centre, float radius, int blades, Vec3 color, float way) {
        prop = static_cast<int>(mesh.props.size());
        mesh.props.push_back({ centre, way });
        bar(centre - Vec3{ 0, radius * 0.05f, 0 }, centre + Vec3{ 0, radius * 0.05f, 0 }, radius * 0.11f, radius * 0.11f, color, 10);
        alpha = 0.5f;
        for (int b = 0; b < blades; ++b) {
            const float t = 2 * kPi * b / blades;
            const Vec3 out{ std::cos(t), 0, std::sin(t) }, side{ -std::sin(t), 0, std::cos(t) };
            constexpr int kPieces = 5;
            for (int i = 0; i < kPieces; ++i) {
                const auto edge = [&](int k, float s) {
                    const float f = static_cast<float>(k) / kPieces;
                    const float chord = radius * (0.09f + 0.13f * std::sin(std::min(1.0f, f * 1.25f) * kPi * 0.75f)) * (f > 0.95f ? 0.55f : 1.0f);
                    return centre + out * (radius * (0.1f + 0.9f * f)) + side * (s * chord) + Vec3{ 0, s * way * chord * (0.55f - 0.4f * f), 0 };
                };
                quad(edge(i, -1), edge(i + 1, -1), edge(i + 1, 1), edge(i, 1), { 0, 1, 0 }, color);
            }
        }
        prop = -1;
        blur(centre, radius, color);
    }
    // What they leave behind them
    void blur(Vec3 centre, float radius, Vec3 color) {
        alpha = 0.16f;
        constexpr int kSides = 40;
        for (int i = 0; i < kSides; ++i) {
            const auto rim = [&](int k) { const float t = 2 * kPi * k / kSides; return centre + Vec3{ std::cos(t) * radius, 0, std::sin(t) * radius }; };
            const int k = point(centre, { 0, 1, 0 });
            point(rim(i), { 0, 1, 0 });
            point(rim(i + 1), { 0, 1, 0 });
            face(k, k + 1, k + 2, color);
        }
        alpha = 1;
    }

    struct Rotor { float x, z, propRadius; int blades; Vec3 bell, blade; float motorRadius, motorHeight, base; };
    // Arms from the centre, a motor and a propeller at each end. `front` colours the front ones differently.
    void rotors(const Rotor& r, float armWidth, float armHeight, Vec3 arm, Vec3 front) {
        for (int i = 0; i < 4; ++i) {
            const float x = i & 1 ? r.x : -r.x, z = i & 2 ? r.z : -r.z;
            if (armWidth > 0) {
                turn = std::atan2(x, z);
                box({ 0, 0, std::hypot(x, z) / 2 }, { armWidth / 2, armHeight / 2, std::hypot(x, z) / 2 + r.motorRadius * 0.8f }, arm);
                turn = 0;
            }
            motor({ x, r.base, z }, r.motorRadius, r.motorHeight, r.bell);
            propeller({ x, r.base + r.motorHeight * 1.3f, z }, r.propRadius, r.blades, i & 2 ? r.blade : front, (i == 0 || i == 3) ? 1.0f : -1.0f);
        }
    }
    void lens(Vec3 centre, float size, Vec3 body, float lean) { // the camera, looking ahead
        box(centre, { size, size, size * 0.8f }, body, lean);
        const Vec3 ahead = rotate({ 0, 0, -1 }, { 1, 0, 0 }, lean);
        bar(centre + ahead * size * 0.8f, centre + ahead * size * 1.6f, size * 0.62f, size * 0.7f, kBlack);
        shine = 1;
        ball(centre + ahead * size * 1.55f, { size * 0.55f, size * 0.55f, size * 0.25f }, kGlass, 14);
        shine = 0.15f;
    }
};

Mesh tinyWhoop() {
    Builder b;
    const Vec3 frame{ 0.12f, 0.55f, 0.75f }, canopy{ 0.95f, 0.45f, 0.10f };
    b.rotors({ 0.023f, 0.023f, 0.0155f, 3, { 0.75f, 0.25f, 0.55f }, { 0.75f, 0.92f, 0.98f }, 0.0042f, 0.009f, -0.004f }, 0.006f, 0.002f, frame, { 0.98f, 0.75f, 0.35f });
    for (float x : { -0.023f, 0.023f }) {
        for (float z : { -0.023f, 0.023f }) b.duct({ x, 0.004f, z }, 0.0172f, 0.0188f, 0.0055f, frame);
    }
    b.box({ 0, 0.001f, 0 }, { 0.013f, 0.001f, 0.013f }, { 0.06f, 0.20f, 0.12f });
    b.shine = 0.4f;
    b.ball({ 0, 0.002f, 0.001f }, { 0.0125f, 0.017f, 0.0145f }, canopy, 24, true);
    b.shine = 0.15f;
    b.lens({ 0, 0.0105f, -0.0125f }, 0.0045f, kBlack, 0.4f);
    b.box({ 0, -0.007f, 0.002f }, { 0.0058f, 0.0035f, 0.0285f }, { 0.85f, 0.80f, 0.15f });
    b.bar({ 0, 0.012f, 0.012f }, { 0, 0.030f, 0.022f }, 0.0004f, 0.0004f, kBlack, 6);
    return b.mesh;
}

// Made like the ancient machines of Hyrule: worn stone, bronze, and blue light running in the carvings.
constexpr Vec3 kStone{ 0.36f, 0.31f, 0.27f }, kDarkStone{ 0.20f, 0.175f, 0.16f }, kBronze{ 0.62f, 0.44f, 0.25f }, kAncient{ 0.22f, 0.80f, 1.0f };

struct Ring { float radius, y; }; // of a shape turned on a lathe, from the bottom to the top
struct Turned {
    std::span<const Ring> rings;
    Vec3 centre;
    float longer = 1; // from front to back

    // On its surface: `along` counts rings, `angle` starts at the back
    Vec3 at(float along, float angle, float above = 0) const {
        const int i = std::clamp(static_cast<int>(along), 0, static_cast<int>(rings.size()) - 2);
        const float t = along - i, radius = rings[i].radius + (rings[i + 1].radius - rings[i].radius) * t, y = rings[i].y + (rings[i + 1].y - rings[i].y) * t;
        return centre + Vec3{ std::sin(angle) * radius, y, std::cos(angle) * radius * longer } + normal(along, angle) * above;
    }
    Vec3 normal(float along, float angle) const {
        const int last = static_cast<int>(rings.size()) - 1, i = std::clamp(static_cast<int>(along + 0.5f), 0, last);
        const Ring &a = rings[std::max(0, i - 1)], &b = rings[std::min(last, i + 1)];
        const Vec3 n = normalize({ b.y - a.y, a.radius - b.radius, 0 }, { 0, 1, 0 });
        return normalize({ std::sin(angle) * n.x, n.y, std::cos(angle) * n.x / longer }, { 0, 1, 0 });
    }
};

// `worn` makes each stone a little lighter or darker than the next.
void turnedShape(Builder& b, const Turned& shape, Vec3 color, int sides = 32, float worn = 0) {
    uint32_t seed = 7;
    for (int i = 0; i + 1 < static_cast<int>(shape.rings.size()); ++i) {
        for (int j = 0; j < sides; ++j) {
            const float from = 2 * kPi * j / sides, to = 2 * kPi * (j + 1) / sides;
            const int k = b.point(shape.at(static_cast<float>(i), from), shape.normal(static_cast<float>(i), from));
            const auto corner = [&](int ring, float angle) { b.point(shape.at(static_cast<float>(ring), angle), shape.normal(static_cast<float>(ring), angle)); };
            corner(i + 1, from);
            corner(i + 1, to);
            corner(i, to);
            seed = seed * 1664525u + 1013904223u;
            const Vec3 tint = color * (1 + worn * (static_cast<float>(seed >> 16 & 255) / 127.5f - 1));
            b.face(k, k + 1, k + 2, tint);
            b.face(k, k + 2, k + 3, tint);
        }
    }
}

// A band laid on the surface, as high as `raised`. `path` gives { along, angle } for 0..1
template <class Path>
void band(Builder& b, const Turned& shape, float width, float raised, Vec3 color, int pieces, Path path) {
    const auto edge = [&](int k, float side, float height) {
        const float t = static_cast<float>(k) / pieces, step = 0.02f;
        const auto on = [&](float u) { const auto [along, angle] = path(u); return shape.at(along, angle, height); };
        const auto [along, angle] = path(t);
        const Vec3 way = normalize(on(t + step) - on(t - step)), n = shape.normal(along, angle);
        return on(t) + normalize(cross(way, n)) * (side * width / 2);
    };
    for (int i = 0; i < pieces; ++i) {
        const auto [along, angle] = path((i + 0.5f) / pieces);
        const Vec3 up = shape.normal(along, angle);
        b.quad(edge(i, -1, raised), edge(i + 1, -1, raised), edge(i + 1, 1, raised), edge(i, 1, raised), up, color);
        if (raised < 0.0012f) continue; // too thin to have sides
        for (float side : { -1.0f, 1.0f }) {
            const Vec3 a = edge(i, side, raised), c = edge(i + 1, side, raised);
            b.quad(a, c, edge(i + 1, side * 1.15f, -0.001f), edge(i, side * 1.15f, -0.001f), normalize(cross(c - a, up)) * side, color);
        }
    }
}

// A line of light in a groove
template <class Path>
void carving(Builder& b, const Turned& shape, float width, int pieces, Path path, Vec3 border = kDarkStone) {
    band(b, shape, width * 2.1f, 0.0006f, border * 0.8f, pieces, path);
    b.glow = 1;
    band(b, shape, width, 0.0010f, kAncient, pieces, path);
    b.glow = 0;
}

Mesh sheikahGuardian() {
    Builder b;
    using Spot = std::pair<float, float>;
    constexpr float kLonger = 1.14f, kPolished = 0.5f, kRough = 0.12f;
    constexpr Vec3 kPale{ 0.45f, 0.39f, 0.33f }, kCore{ 0.72f, 0.97f, 1.0f };
    b.shine = kRough;

    // The body, from the bottom: a bowl, a wide bronze collar, a gap full of light, and the head
    constexpr Ring kBowl[] = { { 0, -0.036f }, { 0.012f, -0.0355f }, { 0.024f, -0.033f }, { 0.035f, -0.028f }, { 0.044f, -0.021f }, { 0.051f, -0.012f }, { 0.055f, -0.003f } };
    constexpr Ring kCollar[] = { { 0.053f, -0.007f }, { 0.061f, -0.0065f }, { 0.066f, -0.0035f }, { 0.068f, 0.000f }, { 0.068f, 0.0035f }, { 0.066f, 0.0065f }, { 0.061f, 0.009f }, { 0.048f, 0.0095f } };
    constexpr Ring kGap[] = { { 0.0515f, 0.008f }, { 0.0515f, 0.0165f } };
    constexpr Ring kHead[] = { { 0.049f, 0.0145f }, { 0.056f, 0.0148f }, { 0.0585f, 0.0175f }, { 0.0580f, 0.023f }, { 0.0555f, 0.030f }, { 0.0510f, 0.0368f }, { 0.0445f, 0.0428f },
        { 0.0360f, 0.0477f }, { 0.0260f, 0.0513f }, { 0.0150f, 0.0535f }, { 0, 0.0545f } };
    constexpr Ring kCrown[] = { { 0.0150f, 0.0525f }, { 0.0155f, 0.0550f }, { 0.0135f, 0.0568f }, { 0.0095f, 0.0572f }, { 0.0090f, 0.0590f }, { 0.0065f, 0.0605f }, { 0, 0.0610f } };
    const Turned bowl{ kBowl, {}, kLonger }, collar{ kCollar, {}, kLonger }, gap{ kGap, {}, kLonger }, head{ kHead, {}, kLonger }, crown{ kCrown, {} };
    turnedShape(b, bowl, kDarkStone, 40, 0.07f);
    turnedShape(b, head, kStone, 44, 0.06f);
    b.glow = 0.9f;
    turnedShape(b, gap, kAncient * 0.85f, 36);
    b.glow = 0;
    b.shine = kPolished;
    turnedShape(b, collar, kBronze, 44, 0.05f);
    turnedShape(b, crown, kBronze, 24);
    b.shine = kRough;
    carving(b, collar, 0.0016f, 56, [](float t) { return Spot{ 3.5f, 2 * kPi * t }; }, kBronze);
    for (int k = 0; k < 20; ++k) { // stone teeth hold the head above the light
        const float angle = 2 * kPi * (k + 0.5f) / 20;
        const Vec3 at = gap.at(0, angle, 0.0012f);
        b.bar(at, at + Vec3{ 0, 0.0085f, 0 }, 0.0022f, 0.0022f, k & 1 ? kDarkStone : kBronze * 0.8f, 6);
    }
    b.glow = 1;
    b.ball({ 0, 0.0608f, 0 }, { 0.0040f, 0.0022f, 0.0040f }, kCore, 12);
    b.glow = 0;

    // Four raised plates on the head, from the collar to the crown, around the panels
    for (float angle : { 0.60f, -0.60f, 2.42f, -2.42f }) {
        band(b, head, 0.0085f, 0.0018f, kPale, 14, [angle](float t) { return Spot{ 1.6f + 7.4f * t, angle * (1 + 0.10f * std::sin(kPi * t)) }; });
        b.shine = kPolished;
        for (float t : { 0.06f, 0.48f, 0.90f }) b.ball(head.at(1.6f + 7.4f * t, angle * (1 + 0.10f * std::sin(kPi * t)), 0.0018f), { 0.0016f, 0.0016f, 0.0016f }, kBronze, 8); // rivets
        b.shine = kRough;
    }
    for (float side : { -1.0f, 1.0f }) {
        // The whirl of the ancient machines, in the panel of each side, and the line that feeds it
        const auto whirl = [side](float t) {
            const float turn = 2.15f * 2 * kPi * t - 0.5f, reach = 0.22f + 1.75f * t;
            return Spot{ 4.6f + reach * std::cos(turn), side * (kPi * 0.485f + 0.215f * reach * std::sin(turn)) };
        };
        carving(b, head, 0.0021f, 60, whirl, kBronze);
        carving(b, head, 0.0019f, 14, [side](float t) { return Spot{ 7.4f + 1.5f * t, side * (kPi * 0.485f - 0.25f * t) }; }, kBronze);
        for (int k = 0; k < 3; ++k) carving(b, head, 0.0018f, 6, [side, k](float t) { return Spot{ 2.6f + 0.85f * k, side * (0.09f + (0.26f - 0.05f * k) * t) }; }); // the vents of the back
        for (float angle : { 0.22f, 0.50f, 0.78f }) carving(b, bowl, 0.0020f, 14, [side, angle](float t) { return Spot{ 1.6f + 3.9f * t, side * kPi * (angle + 0.05f * std::sin(kPi * t)) }; });

        // Two short horns that listen, swept back
        const Vec3 root = head.at(6.2f, side * 2.08f), bend = root + Vec3{ side * 0.007f, 0.011f, 0.004f }, tip = bend + Vec3{ side * 0.002f, 0.013f, 0.012f };
        b.shine = kPolished;
        b.bar(root - Vec3{ 0, 0.002f, 0 }, root + (bend - root) * 0.35f, 0.0046f, 0.0036f, kBronze, 12);
        b.shine = kRough;
        b.bar(root, bend, 0.0030f, 0.0024f, kDarkStone, 10);
        b.ball(bend, { 0.0026f, 0.0026f, 0.0026f }, kDarkStone, 10);
        b.bar(bend, tip, 0.0023f, 0.0011f, kPale, 10);
        b.glow = 1;
        b.ball(tip, { 0.0018f, 0.0018f, 0.0018f }, kCore, 10);
        b.glow = 0;
    }
    carving(b, head, 0.0016f, 44, [](float t) { return Spot{ 1.55f, 2 * kPi * t }; });

    // Its core, seen from below, in a bronze ring
    b.shine = kPolished;
    b.duct({ 0, -0.0350f, 0 }, 0.0125f, 0.0165f, 0.0028f, kBronze, 28);
    b.glow = 1;
    b.ball({ 0, -0.0345f, 0 }, { 0.0120f, 0.0050f, 0.0120f }, kAncient, 20);
    b.ball({ 0, -0.0370f, 0 }, { 0.0060f, 0.0035f, 0.0060f }, kCore, 14);
    b.glow = 0;

    // The engine at the back
    b.bar({ 0, 0.001f, 0.070f }, { 0, 0.001f, 0.084f }, 0.0125f, 0.0100f, kBronze, 22);
    b.shine = kRough;
    b.bar({ 0, 0.001f, 0.083f }, { 0, 0.001f, 0.0875f }, 0.0086f, 0.0092f, kDarkStone, 22);
    b.glow = 1;
    b.ball({ 0, 0.001f, 0.0872f }, { 0.0070f, 0.0070f, 0.0016f }, kAncient, 18);
    b.ball({ 0, 0.001f, 0.0880f }, { 0.0036f, 0.0036f, 0.0016f }, kCore, 12);
    b.glow = 0;

    // The eye, that shoots: a deep barrel, glass, an iris in pieces around the pupil
    const Vec3 eye{ 0, 0.0305f, -0.062f }; // see muzzle() in hooks.cpp
    const auto ahead = [&](float z) { return eye + Vec3{ 0, 0, -z }; };
    const auto around = [&](float angle, float radius, float z) { return ahead(z) + Vec3{ std::cos(angle) * radius, std::sin(angle) * radius, 0 }; };
    const auto ring = [&](float from, float fromZ, float to, float toZ, Vec3 color, float start = 0, float end = 2 * kPi, int pieces = 36) {
        const float lean = std::atan2(toZ - fromZ, to - from);
        for (int i = 0; i < pieces; ++i) {
            const float a = start + (end - start) * i / pieces, c = start + (end - start) * (i + 1) / pieces, m = (a + c) / 2;
            b.quad(around(a, from, fromZ), around(c, from, fromZ), around(c, to, toZ), around(a, to, toZ), { -std::sin(lean) * std::cos(m), -std::sin(lean) * std::sin(m), -std::cos(lean) }, color);
        }
    };
    const auto barrel = [&](float radius, float fromZ, float to, float toZ, Vec3 color) {
        for (int i = 0; i < 36; ++i) {
            const float a = 2 * kPi * i / 36, c = 2 * kPi * (i + 1) / 36, m = (a + c) / 2;
            b.quad(around(a, radius, fromZ), around(c, radius, fromZ), around(c, to, toZ), around(a, to, toZ), { std::cos(m), std::sin(m), 0 }, color);
        }
    };
    b.shine = kPolished;
    barrel(0.0175f, -0.036f, 0.0262f, -0.012f, kBronze);
    barrel(0.0262f, -0.012f, 0.0245f, 0.006f, kBronze);
    ring(0.0205f, 0.0065f, 0.0245f, 0.006f, kBronze);
    barrel(0.0205f, 0.006f, 0.0190f, 0.0165f, kDarkStone);
    ring(0.0165f, 0.0165f, 0.0190f, 0.0165f, kBronze);
    for (int k = 0; k < 8; ++k) b.ball(around(kPi * (k + 0.5f) / 4, 0.0226f, 0.0062f), { 0.0013f, 0.0013f, 0.0013f }, kPale, 8); // bolts
    ring(0.0135f, 0.0095f, 0.0165f, 0.0165f, kDarkStone * 0.6f); // down into the barrel
    b.shine = 1;
    ring(0.0001f, 0.0095f, 0.0135f, 0.0095f, kBlack);
    b.shine = kRough;
    b.glow = 1;
    for (int k = 0; k < 6; ++k) ring(0.0098f, 0.0102f, 0.0124f, 0.0106f, kAncient, kPi * k / 3 + 0.12f, kPi * (k + 1) / 3 - 0.12f, 6);
    ring(0.0072f, 0.0102f, 0.0080f, 0.0102f, kAncient);
    b.ball(ahead(0.0098f), { 0.0058f, 0.0058f, 0.0042f }, kCore, 18);
    ring(0.0176f, 0.0168f, 0.0183f, 0.0168f, kAncient);
    b.glow = 0;
    // Its brow and its jaw: arcs of stone around the barrel, thicker in the middle
    for (const auto& [middle, half, thick] : { std::tuple{ kPi / 2, 1.05f, 0.0062f }, std::tuple{ -kPi / 2, 0.70f, 0.0042f } }) {
        constexpr int kPieces = 12;
        const auto at = [&](int i, bool out, float z) {
            const float u = 2.0f * i / kPieces - 1;
            return around(middle + half * u, out ? 0.0250f + thick * (1 - 0.75f * u * u) : 0.0242f, z);
        };
        for (int i = 0; i < kPieces; ++i) {
            const float m = middle + half * (2 * (i + 0.5f) / kPieces - 1);
            const Vec3 out{ std::cos(m), std::sin(m), 0 };
            b.quad(at(i, true, -0.010f), at(i + 1, true, -0.010f), at(i + 1, true, 0.0105f), at(i, true, 0.0105f), out, kPale);
            b.quad(at(i, false, 0.0125f), at(i + 1, false, 0.0125f), at(i + 1, true, 0.0105f), at(i, true, 0.0105f), normalize({ out.x * 0.4f, out.y * 0.4f, -1 }), kStone);
            b.quad(at(i, false, -0.010f), at(i + 1, false, -0.010f), at(i + 1, false, 0.0125f), at(i, false, 0.0125f), -out, kDarkStone);
        }
    }

    // Four legs of jointed stone, that hold the motors
    constexpr float kSide = 0.085f;
    constexpr Ring kPod[] = { { 0, -0.017f }, { 0.0055f, -0.0162f }, { 0.0100f, -0.0125f }, { 0.0138f, -0.006f }, { 0.0152f, 0.000f }, { 0.0152f, 0.004f }, { 0.0128f, 0.0085f }, { 0.0090f, 0.0108f }, { 0, 0.0115f } };
    for (int i = 0; i < 4; ++i) {
        const float x = i & 1 ? kSide : -kSide, z = i & 2 ? kSide : -kSide;
        const Vec3 out = normalize({ x, 0, z }), across = cross(out, { 0, 1, 0 });
        const float from = 0.056f, to = std::hypot(x, z) - 0.012f;
        const auto along = [&](float t) { return out * (from + (to - from) * t) + Vec3{ 0, -0.001f + 0.021f * std::sin(kPi * std::min(1.0f, t * 1.03f)) + 0.004f * t, 0 }; };
        constexpr int kJoints = 6;
        for (int k = 0; k < kJoints; ++k) {
            const Vec3 a = along(static_cast<float>(k) / kJoints), c = along(static_cast<float>(k + 1) / kJoints), way = c - a;
            const float thick = 0.0094f - 0.0006f * k;
            // Each stone swells in the middle, with a joint that shines between two of them
            b.bar(a, a + way * 0.35f, thick * 0.78f, thick, k & 1 ? kDarkStone : kStone, 12);
            b.bar(a + way * 0.35f, a + way * 0.78f, thick, thick * 0.76f, k & 1 ? kDarkStone : kStone, 12);
            b.glow = 1;
            b.bar(a + way * 0.76f, c, thick * 0.55f, thick * 0.55f, kAncient, 10);
            b.glow = 0;
            b.shine = kPolished;
            b.bar(a + way * 0.84f, a + way * 0.94f, thick * 0.80f, thick * 0.80f, kBronze, 12);
            b.shine = kRough;
        }
        const Turned pod{ kPod, { x, 0.004f, z } };
        turnedShape(b, pod, kStone, 24, 0.06f);
        carving(b, pod, 0.0020f, 28, [](float t) { return Spot{ 4.5f, 2 * kPi * t }; }, kBronze);
        for (int k = 0; k < 4; ++k) carving(b, pod, 0.0016f, 7, [k](float t) { return Spot{ 1.6f + 1.9f * t, kPi * k / 2 + 0.7f * t }; });
        b.shine = kPolished;
        b.bar({ x, 0.0145f, z }, { x, 0.0175f, z }, 0.0078f, 0.0064f, kBronze, 16);
        b.bar({ x, 0.0170f, z }, { x, 0.0228f, z }, 0.0040f, 0.0032f, kBronze, 12);
        b.shine = kRough;
        // Three claws to stand on
        for (int k = 0; k < 3; ++k) {
            const float turn = 2 * kPi * k / 3;
            const Vec3 side = out * std::cos(turn) + across * std::sin(turn), pivot{ x, -0.0095f, z };
            const Vec3 root = pivot + side * 0.0060f, knee = pivot + side * 0.0135f + Vec3{ 0, -0.0075f, 0 }, tip = pivot + side * 0.0085f + Vec3{ 0, -0.0265f, 0 };
            b.bar(root, knee, 0.0030f, 0.0027f, kDarkStone, 8);
            b.shine = kPolished;
            b.ball(knee, { 0.0031f, 0.0031f, 0.0031f }, kBronze, 10);
            b.shine = kRough;
            b.bar(knee, tip, 0.0027f, 0.0004f, kPale, 8);
        }
        b.glow = 0.75f;
        b.propeller({ x, 0.0238f, z }, 0.0615f, 3, { 0.45f, 0.86f, 1.0f }, (i == 0 || i == 3) ? 1.0f : -1.0f);
        b.glow = 0;
    }
    return b.mesh;
}
// A real drone made light by tools/ModelImporter.cs, see Save() there. `blades` are for those that came without.
struct Blades { float radius; int count; Vec3 color; };
Mesh realDrone(int resource, const Blades* blades = nullptr) {
    Builder b;
    HMODULE module = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, reinterpret_cast<LPCWSTR>(&meshOf), &module);
    const HRSRC found = FindResourceW(module, MAKEINTRESOURCEW(resource), RT_RCDATA);
    if (!found) return b.mesh;
    const char* data = static_cast<const char*>(LockResource(LoadResource(module, found)));
    const auto read = [&](auto& out) {
        std::memcpy(&out, data, sizeof out);
        data += sizeof out;
    };
    struct { char magic[4]; uint16_t vertices, triangles, props, unused; } head;
    struct { int16_t pos[3], way; } prop;
    struct { int16_t pos[3]; int8_t normal[3], prop; } vertex;
    struct { uint16_t corner[3]; uint8_t color[3], shine, blade, unused; } triangle;
    static_assert(sizeof head == 12 && sizeof prop == 8 && sizeof vertex == 10 && sizeof triangle == 12);
    const auto place = [](const int16_t* p) { return Vec3{ p[0] * 1e-5f, p[1] * 1e-5f, p[2] * 1e-5f }; };
    read(head);
    for (int i = 0; i < head.props; ++i) {
        read(prop);
        b.mesh.props.push_back({ place(prop.pos), static_cast<float>(prop.way) });
    }
    std::vector<float> reach(head.props);
    for (int i = 0; i < head.vertices; ++i) {
        read(vertex);
        const Vec3 at = place(vertex.pos);
        b.mesh.vertices.push_back({ at, normalize({ vertex.normal[0] / 127.0f, vertex.normal[1] / 127.0f, vertex.normal[2] / 127.0f }), vertex.prop });
        if (vertex.prop >= 0) {
            const Vec3 away = at - b.mesh.props[vertex.prop].centre;
            reach[vertex.prop] = std::max(reach[vertex.prop], std::hypot(away.x, away.z));
        }
    }
    Vec3 blade = kBlack;
    for (int i = 0; i < head.triangles; ++i) {
        read(triangle);
        const Vec3 color{ triangle.color[0] / 255.0f, triangle.color[1] / 255.0f, triangle.color[2] / 255.0f };
        if (triangle.blade) blade = color;
        b.mesh.triangles.push_back({ { triangle.corner[0], triangle.corner[1], triangle.corner[2] }, color, triangle.blade ? 0.6f : 1.0f, triangle.shine / 255.0f });
    }
    const std::vector<Mesh::Prop> props = b.mesh.props;
    if (blades) b.mesh.props.clear();
    for (size_t i = 0; i < props.size(); ++i) {
        if (blades) b.propeller(props[i].centre, blades->radius, blades->count, blades->color, props[i].way);
        else b.blur(props[i].centre, reach[i], blade);
    }
    return b.mesh;
}

constexpr Vec3 kShell{ 0.78f, 0.79f, 0.80f }, kRubber{ 0.07f, 0.073f, 0.08f }, kGraphite{ 0.15f, 0.16f, 0.18f }, kPlate{ 0.27f, 0.285f, 0.31f }, kSteel{ 0.66f, 0.68f, 0.70f },
    kLit{ 0.25f, 0.85f, 1.0f }, kOrange{ 0.95f, 0.36f, 0.06f };

Vec3 between(Vec3 a, Vec3 b, float t) { return a + (b - a) * std::clamp(t, 0.0f, 1.0f); }
float smooth(float from, float to, float x) {
    const float t = std::clamp((x - from) / (to - from), 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

// A curved surface: at(u, v) with both from 0 to 1, its normals on the side of `outside`. color(u, v), at the middle of each piece.
template <typename At, typename Color>
void surface(Builder& b, int across, int along, Vec3 inside, At at, Color color) {
    const int first = static_cast<int>(b.mesh.vertices.size());
    for (int j = 0; j <= along; ++j) {
        for (int i = 0; i <= across; ++i) {
            const float u = static_cast<float>(i) / across, v = static_cast<float>(j) / along;
            constexpr float kStep = 0.004f;
            const Vec3 p = at(u, v), du = at(u + kStep, v) - at(u - kStep, v), dv = at(u, std::min(1.0f, v + kStep)) - at(u, std::max(0.0f, v - kStep));
            Vec3 n = normalize(cross(du, dv), p - inside);
            if (dot(n, p - inside) < 0) n = -n;
            b.point(p, n);
        }
    }
    for (int j = 0; j < along; ++j) {
        for (int i = 0; i < across; ++i) {
            const int k = first + j * (across + 1) + i;
            const Vec3 c = color((i + 0.5f) / across, (j + 0.5f) / along);
            b.face(k, k + 1, k + across + 2, c);
            b.face(k, k + across + 2, k + across + 1, c);
        }
    }
}
// A round square: 1 = a diamond, 2 = a circle, more = squarer
Vec3 squircle(float turn, float squareness) {
    const float c = std::cos(turn * 2 * kPi), s = std::sin(turn * 2 * kPi), e = 2 / squareness;
    return { std::copysign(std::pow(std::fabs(c), e), c), std::copysign(std::pow(std::fabs(s), e), s), 0 };
}
struct Slice { float at, x, y, square; }; // of a shape cut in slices, from one end to the other
Slice sliceAt(std::span<const Slice> slices, float v) {
    const float f = std::clamp(v, 0.0f, 1.0f) * (slices.size() - 1);
    const size_t i = std::min(slices.size() - 2, static_cast<size_t>(f));
    const Slice &a = slices[i], &b = slices[i + 1];
    const float t = f - i;
    return { a.at + (b.at - a.at) * t, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.square + (b.square - a.square) * t };
}

Mesh goggles() {
    Builder b;
    // It follows the curve of a face, with room for a nose.
    const auto bent = [](Vec3 p) {
        p.z += p.x * p.x * 3.6f;
        if (p.y < 0) p.y *= 1 - 0.45f * std::exp(-p.x * p.x / 0.0005f) * smooth(-0.045f, 0.01f, p.z);
        return p;
    };
    const auto shell = [&](std::span<const Slice> slices, int along, auto color) {
        surface(b, 44, along, { 0, 0, 0.0f }, [&](float u, float v) {
            const Slice s = sliceAt(slices, v);
            const Vec3 way = squircle(u, s.square);
            return bent({ way.x * s.x, way.y * s.y, s.at });
        }, color);
    };
    const auto plain = [](Vec3 color) { return [color](float, float) { return color; }; };

    constexpr Slice kFoam[] = { { 0.034f, 0.066f, 0.030f, 3 }, { 0.034f, 0.074f, 0.037f, 3 }, { 0.026f, 0.077f, 0.040f, 3 }, { 0.012f, 0.075f, 0.038f, 3 } };
    b.shine = 0.05f;
    shell(kFoam, 3, plain(kRubber));
    constexpr Slice kBody[] = { { 0.018f, 0.072f, 0.036f, 3.2f }, { 0.017f, 0.0800f, 0.0420f, 3.4f }, { 0.012f, 0.0815f, 0.0435f, 3.4f }, { -0.006f, 0.0815f, 0.0435f, 3.5f },
        { -0.022f, 0.0795f, 0.0420f, 3.6f }, { -0.034f, 0.0755f, 0.0390f, 3.6f }, { -0.041f, 0.0705f, 0.0345f, 3.6f }, { -0.0425f, 0.0640f, 0.0290f, 3.6f } };
    b.shine = 0.35f;
    shell(kBody, 14, [](float u, float v) { // light above, dark below, an orange line between them
        const float up = std::sin(u * 2 * kPi);
        return v < 0.17f ? kGraphite : std::fabs(up + 0.18f) < 0.10f ? kOrange : up > 0 ? kShell : up > -0.18f ? kShell : kGraphite;
    });
    constexpr Slice kFrame[] = { { -0.038f, 0.0665f, 0.0315f, 3.8f }, { -0.0455f, 0.0660f, 0.0310f, 3.8f }, { -0.0475f, 0.0640f, 0.0290f, 3.8f }, { -0.0470f, 0.0600f, 0.0250f, 3.8f } };
    shell(kFrame, 3, plain(kGraphite));
    // The glass, with the sky in it
    static constexpr Slice kVisor[] = { { -0.0455f, 0.0605f, 0.0255f, 3.8f }, { -0.0490f, 0.0570f, 0.0225f, 3.6f }, { -0.0515f, 0.0440f, 0.0160f, 3.0f }, { -0.0525f, 0.0220f, 0.0080f, 2.4f }, { -0.0528f, 0.0002f, 0.0001f, 2 } };
    b.shine = 1;
    shell(kVisor, 12, [&](float u, float v) {
        const Slice s = sliceAt(kVisor, v);
        const Vec3 way = squircle(u, s.square);
        const float x = way.x * s.x, y = way.y * s.y, slant = x + y * 0.7f;
        const Vec3 sky = between({ 0.015f, 0.03f, 0.055f }, { 0.05f, 0.21f, 0.33f }, y / 0.045f + 0.45f);
        return (slant > -0.036f && slant < -0.020f) || (slant > -0.014f && slant < -0.009f) ? between(sky, { 0.65f, 0.88f, 0.98f }, 0.45f + y * 12) : sky;
    });
    b.shine = 0.2f;
    for (float x : { -1.0f, 1.0f }) {
        // Air slots and the wheel that sets the focus
        for (int i = 0; i < 3; ++i) b.box(bent({ x * 0.0815f, 0.010f, 0.008f - i * 0.008f }), { 0.0012f, 0.010f, 0.0018f }, kBlack);
        b.bar({ x * 0.034f, -0.040f, -0.014f }, { x * 0.034f, -0.047f, -0.014f }, 0.0085f, 0.0080f, kRubber, 18);
        b.bar({ x * 0.034f, -0.047f, -0.014f }, { x * 0.034f, -0.0478f, -0.014f }, 0.0050f, 0.0050f, kOrange, 14);
        // An antenna: a brass foot, a stem and its round head
        const Vec3 foot = bent({ x * 0.062f, 0.037f, -0.012f }), way = normalize({ x * 0.42f, 1, 0.10f });
        const auto up = [&](float at) { return foot + way * at; };
        b.shine = 0.6f;
        b.bar(up(0), up(0.010f), 0.0050f, 0.0050f, { 0.80f, 0.60f, 0.24f }, 6);
        b.shine = 0.2f;
        b.bar(up(0.010f), up(0.040f), 0.0026f, 0.0022f, kBlack, 10);
        b.bar(up(0.038f), up(0.042f), 0.0060f, 0.0118f, kGraphite, 20);
        b.bar(up(0.042f), up(0.052f), 0.0118f, 0.0118f, kOrange, 20);
        b.bar(up(0.052f), up(0.056f), 0.0118f, 0.0070f, kOrange, 20);
        b.pad(bent({ x * 0.0835f, 0.001f, 0.010f }) + Vec3{ x * 0.001f, 0, 0.012f }, { 0.0045f, 0.0215f, 0.013f }, 0.004f, kGraphite); // where the strap starts
    }
    // The strap, all around his head
    const auto strap = [](float t) {
        const float a = kPi * t; // from his right ear to the left one, by the back
        return Vec3{ std::cos(a) * (0.0865f + 0.018f * std::sin(a)), 0.001f + 0.015f * std::sin(a), 0.036f + std::sin(a) * 0.189f };
    };
    const auto band = [&](float half, float thick, Vec3 color, float middle) {
        surface(b, 8, 40, {}, [&](float u, float v) {
            const Vec3 way = squircle(u, 6), p = strap(v), ahead = normalize(strap(v + 0.01f) - strap(v - 0.01f)), side = normalize(cross({ 0, 1, 0 }, ahead));
            return p + side * (way.x * thick) + Vec3{ 0, middle + way.y * half, 0 };
        }, plain(color));
    };
    b.shine = 0.05f;
    band(0.0190f, 0.0022f, kRubber, 0);
    band(0.0022f, 0.0029f, kOrange, 0.0115f);
    band(0.0022f, 0.0029f, kOrange, -0.0115f);
    return b.mesh;
}

constexpr float kStickX = 0.044f, kStickZ = -0.016f, kFaceY = 0.017f;
Builder radioBody() {
    Builder b;
    // Seen from above: a round square, with two grips towards the pilot
    const auto outline = [](float u, float grow, float y) {
        const Vec3 way = squircle(u, 4.2f);
        const float side = smooth(0.40f, 0.85f, std::fabs(way.x));
        Vec3 p{ way.x * (0.0870f + grow), y, way.y * (0.0560f + grow) };
        if (p.z > 0) {
            p.z *= 0.88f + 0.62f * side;
            const float grip = side * smooth(0.005f, 0.05f, p.z);
            p.x *= 1 + 0.05f * grip;
            p.y -= grip * (y < 0 ? 0.017f : 0.004f);
        }
        return p;
    };
    const auto shell = [&](std::span<const Slice> slices, int along, auto color) { // at = height, x = how much wider
        surface(b, 64, along, {}, [&](float u, float v) {
            const Slice s = sliceAt(slices, v);
            Vec3 p = outline(u, s.x, s.at);
            p.x *= s.y;
            p.z *= s.y;
            return p;
        }, color);
    };
    constexpr Slice kBody[] = { { -0.0180f, -0.012f, 0.0f, 0 }, { -0.0180f, -0.012f, 1, 0 }, { -0.0150f, -0.004f, 1, 0 }, { -0.0100f, 0, 1, 0 }, { 0.0000f, 0.0005f, 1, 0 },
        { 0.0060f, 0, 1, 0 }, { 0.0125f, -0.0025f, 1, 0 }, { 0.0160f, -0.007f, 1, 0 }, { 0.0162f, -0.010f, 1, 0 }, { 0.0162f, -0.010f, 0.0f, 0 } };
    b.shine = 0.2f;
    shell(kBody, 18, [&](float u, float v) {
        const Vec3 p = outline(u, 0, 0);
        const bool grip = p.z > 0.028f && std::fabs(p.x) > 0.050f;
        return v > 0.86f ? kPlate : v > 0.42f && v < 0.52f ? kOrange : grip ? kRubber : kGraphite;
    });
    for (float x : { -1.0f, 1.0f }) {
        // The gimbal: a metal ring around a deep black bowl
        const Vec3 centre{ x * kStickX, 0, kStickZ };
        const auto ring = [&](float from, float fromY, float to, float toY, Vec3 color) {
            surface(b, 36, 1, centre + Vec3{ 0, -0.05f, 0 }, [&](float u, float v) {
                const float radius = from + (to - from) * v;
                return centre + Vec3{ std::cos(u * 2 * kPi) * radius, fromY + (toY - fromY) * v, std::sin(u * 2 * kPi) * radius };
            }, [color](float, float) { return color; });
        };
        b.shine = 0.7f;
        ring(0.0275f, 0.0160f, 0.0265f, 0.0195f, kSteel);
        ring(0.0265f, 0.0195f, 0.0232f, 0.0195f, kSteel);
        b.shine = 0.15f;
        ring(0.0232f, 0.0195f, 0.0215f, 0.0168f, kBlack);
        ring(0.0215f, 0.0168f, 0.0f, 0.0168f, kBlack);
        ring(0.0150f, 0.0171f, 0.0136f, 0.0171f, kPlate);
        // Trims, beside and below
        b.pad({ x * 0.0125f, 0.0165f, -0.018f }, { 0.0022f, 0.0014f, 0.0105f }, 0.0012f, kBlack);
        b.pad({ x * 0.0125f, 0.0180f, -0.016f }, { 0.0026f, 0.0016f, 0.0024f }, 0.0012f, kSteel);
        b.pad({ x * 0.0440f, 0.0165f, 0.0165f }, { 0.0105f, 0.0014f, 0.0022f }, 0.0012f, kBlack);
        b.pad({ x * 0.0420f, 0.0180f, 0.0165f }, { 0.0024f, 0.0016f, 0.0026f }, 0.0012f, kSteel);
        // Switches on the top edge
        const float lean[2] = { 0.006f, -0.004f };
        for (int i = 0; i < 2; ++i) {
            const Vec3 foot{ x * (0.050f + i * 0.020f), 0.010f, -0.050f + i * 0.003f }, tip = foot + Vec3{ x * 0.001f, 0.0195f, lean[i] - 0.004f };
            b.shine = 0.6f;
            b.bar(foot, foot + Vec3{ 0, 0.0065f, 0 }, 0.0058f, 0.0052f, kSteel, 6);
            b.bar(foot, tip, 0.0019f, 0.0024f, kSteel, 10);
            b.ball(tip, { 0.0030f, 0.0030f, 0.0030f }, i ? kSteel : kOrange, 10);
        }
        b.shine = 0.3f;
        b.bar({ x * 0.080f, 0.001f, -0.040f }, { x * 0.0905f, 0.001f, -0.040f }, 0.0085f, 0.0080f, kRubber, 18); // a wheel on each side
        for (int i = 0; i < 2; ++i) b.pad({ x * 0.0395f, 0.0172f, 0.031f + i * 0.0095f }, { 0.0052f, 0.0016f, 0.0030f }, 0.0014f, i ? kPlate * 0.55f : kRubber); // buttons
    }
    // The screen: what the drone sees, with its display
    b.shine = 0.6f;
    b.pad({ 0, 0.0165f, 0.0335f }, { 0.0315f, 0.0024f, 0.0175f }, 0.0020f, kBlack);
    b.glow = 0.9f;
    surface(b, 28, 16, { 0, 0, 0.033f }, [](float u, float v) { return Vec3{ (u - 0.5f) * 0.056f, 0.0192f, 0.0335f + (v - 0.5f) * 0.030f }; }, [](float u, float v) {
        const float horizon = 0.50f + (u - 0.5f) * 0.22f, hill = horizon - 0.10f * std::exp(-std::pow((u - 0.72f) * 7, 2.0f));
        if (std::fabs(v - 0.5f) < 0.035f && std::fabs(u - 0.5f) > 0.08f && std::fabs(u - 0.5f) < 0.22f) return Vec3{ 1, 1, 1 };
        if (v < 0.13f && (u < 0.24f || u > 0.80f)) return Vec3{ 1, 1, 1 };
        if (v > 0.86f && u < 0.30f) return kOrange;
        return v < hill ? between({ 0.16f, 0.45f, 0.85f }, { 0.62f, 0.85f, 0.95f }, v / 0.5f) : v < horizon ? Vec3{ 0.25f, 0.42f, 0.38f } : between({ 0.42f, 0.66f, 0.20f }, { 0.20f, 0.42f, 0.12f }, (v - horizon) * 2);
    });
    b.glow = 0.6f;
    b.bar({ 0, 0.0160f, 0.0040f }, { 0, 0.0185f, 0.0040f }, 0.0062f, 0.0056f, kOrange, 18); // the power button
    b.glow = 0;
    // The handle, and the antenna folded over it
    b.shine = 0.6f;
    for (float x : { -1.0f, 1.0f }) b.bar({ x * 0.030f, 0.006f, -0.052f }, { x * 0.026f, 0.012f, -0.070f }, 0.0034f, 0.0032f, kSteel, 10);
    b.bar({ -0.027f, 0.012f, -0.070f }, { 0.027f, 0.012f, -0.070f }, 0.0034f, 0.0034f, kSteel, 12);
    b.shine = 0.15f;
    b.bar({ 0, 0.002f, -0.052f }, { 0, 0.002f, -0.076f }, 0.0058f, 0.0050f, kRubber, 14);
    b.pad({ 0, 0.004f, -0.082f }, { 0.040f, 0.0036f, 0.0070f }, 0.0034f, kRubber);
    for (float x : { -1.0f, 1.0f }) b.pad({ x * 0.036f, 0.004f, -0.082f }, { 0.0030f, 0.0040f, 0.0074f }, 0.0030f, kOrange);
    return b;
}

// A stick along Y, from its pivot. `length` = up to the thumb
Builder stick(float length) {
    Builder b;
    b.shine = 0.6f;
    b.ball({ 0, 0, 0 }, { 0.0088f, 0.0052f, 0.0088f }, kGraphite, 16, true);
    b.bar({ 0, 0, 0 }, { 0, length * 0.70f, 0 }, 0.0022f, 0.0022f, kSteel, 10);
    b.bar({ 0, length * 0.62f, 0 }, { 0, length * 0.94f, 0 }, 0.0036f, 0.0046f, kOrange, 14);
    b.bar({ 0, length * 0.94f, 0 }, { 0, length, 0 }, 0.0046f, 0.0036f, kOrange, 14);
    return b;
}
Mesh finish(Mesh mesh) {
    std::stable_partition(mesh.triangles.begin(), mesh.triangles.end(), [](const Mesh::Triangle& t) { return t.alpha >= 1; });
    for (const Mesh::Vertex& v : mesh.vertices) mesh.reach = std::max(mesh.reach, length(v.pos));
    return mesh;
}
}

const Mesh& meshOf(Model model) {
    static const Blades racing{ 0.0635f, 3, { 0.98f, 0.35f, 0.20f } };
    static const Mesh meshes[] = { finish(tinyWhoop()), finish(realDrone(MESH_CINEWHOOP)), finish(realDrone(MESH_FREESTYLE)),
        finish(realDrone(MESH_RACER, &racing)), finish(realDrone(MESH_LONG_RANGE)), finish(realDrone(MESH_CAMERA_DRONE)), finish(sheikahGuardian()) };
    static_assert(std::size(meshes) == static_cast<size_t>(Model::Count));
    return meshes[static_cast<int>(model)];
}

const Mesh& madaMesh() {
    static const Mesh mesh = finish(realDrone(MESH_MADA));
    return mesh;
}

const Mesh& gogglesMesh() {
    static const Mesh mesh = finish(goggles());
    return mesh;
}

static Vec3 stickFoot(bool left) { return { left ? -kStickX : kStickX, kFaceY, kStickZ }; }

Vec3 stickTip(bool left, const Sticks& sticks) {
    constexpr float kLean = 0.013f;
    const float x = std::clamp(left ? sticks.yaw : sticks.roll, -1.0f, 1.0f), y = std::clamp(left ? sticks.throttle : sticks.pitch, -1.0f, 1.0f);
    return { (left ? -kStickX : kStickX) + x * kLean, kFaceY + 0.021f, kStickZ - y * kLean };
}

const Mesh& radioMesh() {
    static const Mesh mesh = finish(radioBody().mesh);
    return mesh;
}

const Mesh& stickMesh() {
    static const Mesh mesh = finish(stick(length(stickTip(true, {}) - stickFoot(true))).mesh);
    return mesh;
}

DronePose stickPose(const DronePose& radio, bool left, const Sticks& sticks) {
    const auto place = [&](Vec3 p) { return radio.right() * p.x + radio.up * p.y - radio.fwd * p.z; };
    DronePose out;
    out.pos = radio.pos + place(stickFoot(left));
    out.up = normalize(place(stickTip(left, sticks) - stickFoot(left)));
    out.fwd = normalize(cross(out.up, radio.right()));
    return out;
}
