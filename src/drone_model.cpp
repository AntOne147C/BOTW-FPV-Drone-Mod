#include "drone_model.h"

#include <windows.h>

#include <algorithm>
#include <cstring>

#include "../resources/models.h"

namespace {
constexpr float kPi = 3.14159265f;
constexpr Vec3 kCarbon{ 0.10f, 0.105f, 0.115f }, kMetal{ 0.62f, 0.64f, 0.67f }, kBlack{ 0.05f, 0.05f, 0.055f }, kGlass{ 0.10f, 0.16f, 0.24f };

struct Builder {
    Mesh mesh;
    float turn = 0;    // everything added is turned around Y first, then moved
    Vec3 move;
    int prop = -1;
    float alpha = 1, shine = 0.15f;

    int point(Vec3 p, Vec3 n) {
        const Vec3 y{ 0, 1, 0 };
        mesh.vertices.push_back({ rotate(p, y, turn) + move, rotate(n, y, turn), prop });
        return static_cast<int>(mesh.vertices.size()) - 1;
    }
    void face(int a, int b, int c, Vec3 color) { mesh.triangles.push_back({ { a, b, c }, color, alpha, shine }); }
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

Mesh finish(Mesh mesh) {
    std::stable_partition(mesh.triangles.begin(), mesh.triangles.end(), [](const Mesh::Triangle& t) { return t.alpha >= 1; });
    for (const Mesh::Vertex& v : mesh.vertices) mesh.reach = std::max(mesh.reach, length(v.pos));
    return mesh;
}
}

const Mesh& meshOf(Model model) {
    static const Blades racing{ 0.0635f, 3, { 0.98f, 0.35f, 0.20f } };
    static const Mesh meshes[] = { finish(tinyWhoop()), finish(realDrone(MESH_CINEWHOOP)), finish(realDrone(MESH_FREESTYLE)),
        finish(realDrone(MESH_RACER, &racing)), finish(realDrone(MESH_LONG_RANGE)), finish(realDrone(MESH_CAMERA_DRONE)) };
    static_assert(std::size(meshes) == static_cast<size_t>(Model::Count));
    return meshes[static_cast<int>(model)];
}
