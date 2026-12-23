#include "drone_view.h"

#include <algorithm>

#include "drone_model.h"

namespace {
constexpr float kNear = 0.03f;

struct Lens {
    DronePose camera;
    Vec3 right;
    float scale, middleX, middleY;

    Lens(const DronePose& pose, float fieldOfView, int width, int height)
        : camera(pose), right(pose.right()), scale(height * 0.5f / std::tan(fieldOfView * 0.5f)), middleX(width * 0.5f), middleY(height * 0.5f) {}
    // x and y in pixels, z = distance ahead
    Vec3 project(Vec3 world) const {
        const Vec3 p = world - camera.pos;
        const float ahead = dot(p, camera.fwd), k = scale / std::max(ahead, kNear);
        return { middleX + dot(p, right) * k, middleY - dot(p, camera.up) * k, ahead };
    }
};

struct Bounds { int left, top, right, bottom; };
bool around(const std::vector<Vec3>& points, int width, int height, Bounds& out) {
    float l = 1e9f, t = 1e9f, r = -1e9f, b = -1e9f;
    for (const Vec3& p : points) {
        if (p.z < kNear) continue;
        l = std::min(l, p.x);
        r = std::max(r, p.x);
        t = std::min(t, p.y);
        b = std::max(b, p.y);
    }
    if (r < 0 || b < 0 || l > width || t > height) return false;
    out = { std::max(0, static_cast<int>(l) - 1), std::max(0, static_cast<int>(t) - 1),
        std::min(width, static_cast<int>(r) + 2), std::min(height, static_cast<int>(b) + 2) };
    return out.right > out.left && out.bottom > out.top;
}
}

Placed drawDrone(const DroneView& view, int screenWidth, int screenHeight) {
    const Mesh& mesh = meshOf(view.model);
    const Lens lens(view.camera, view.fieldOfView, screenWidth, screenHeight);
    const Vec3 right = view.drone.right(), up = view.drone.up, back = -view.drone.fwd;
    const Vec3 sun = normalize(view.sun);

    static thread_local std::vector<Vec3> screen;
    static thread_local std::vector<float> light, glint;
    screen.resize(mesh.vertices.size());
    light.resize(mesh.vertices.size());
    glint.resize(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        Vec3 p = mesh.vertices[i].pos, n = mesh.vertices[i].normal;
        if (const int prop = mesh.vertices[i].prop; prop >= 0) {
            const Mesh::Prop& around = mesh.props[prop];
            p = around.centre + rotate(p - around.centre, { 0, 1, 0 }, view.turned * around.way + prop);
        }
        const Vec3 world = view.drone.pos + right * p.x + up * p.y + back * p.z;
        Vec3 normal = right * n.x + up * n.y + back * n.z;
        const Vec3 toEye = normalize(view.camera.pos - world);
        if (mesh.vertices[i].prop >= 0 && dot(normal, toEye) < 0) normal = -normal; // blades are seen from both sides
        screen[i] = lens.project(world);
        light[i] = view.daylight * (0.5f + 0.24f * normal.y) + view.sunlight * 0.75f * std::max(0.0f, dot(normal, sun));
        const float mirror = std::max(0.0f, dot(normal, normalize(sun + toEye)));
        glint[i] = view.sunlight * std::pow(mirror, 28.0f) + 0.12f * view.daylight * std::pow(1 - std::max(0.0f, dot(normal, toEye)), 3.0f);
    }

    Placed out;
    Bounds box;
    if (!around(screen, screenWidth, screenHeight, box)) return out;
    const int width = box.right - box.left, height = box.bottom - box.top;
    const int fine = static_cast<long long>(width) * height > 500000 ? 1 : 2; // points per pixel, each way
    const int w = width * fine, h = height * fine;
    static thread_local std::vector<float> depth;
    static thread_local std::vector<uint32_t> color; // premultiplied, 8 bits each: alpha, red, green, blue
    depth.assign(static_cast<size_t>(w) * h, 0);
    color.assign(static_cast<size_t>(w) * h, 0);

    for (const Mesh::Triangle& t : mesh.triangles) {
        const Vec3 &a = screen[t.corner[0]], &b = screen[t.corner[1]], &c = screen[t.corner[2]];
        if (a.z < kNear || b.z < kNear || c.z < kNear) continue;
        const auto fx = [&](float x) { return (x - box.left) * fine; };
        const auto fy = [&](float y) { return (y - box.top) * fine; };
        const float ax = fx(a.x), ay = fy(a.y), bx = fx(b.x), by = fy(b.y), cx = fx(c.x), cy = fy(c.y);
        const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if (std::fabs(area) < 1e-4f) continue;
        const int x0 = std::max(0, static_cast<int>(std::ceil(std::min({ ax, bx, cx }) - 0.5f))), x1 = std::min(w - 1, static_cast<int>(std::max({ ax, bx, cx }) - 0.5f));
        const int y0 = std::max(0, static_cast<int>(std::ceil(std::min({ ay, by, cy }) - 0.5f))), y1 = std::min(h - 1, static_cast<int>(std::max({ ay, by, cy }) - 0.5f));
        const float k = 1 / area, za = 1 / a.z, zb = 1 / b.z, zc = 1 / c.z;
        const float *l = light.data(), *g = glint.data();
        const int alpha = static_cast<int>(t.alpha * 255);
        for (int y = y0; y <= y1; ++y) {
            const float py = y + 0.5f;
            float u = ((bx - (x0 + 0.5f)) * (cy - py) - (by - py) * (cx - (x0 + 0.5f))) * k;
            float v = ((cx - (x0 + 0.5f)) * (ay - py) - (cy - py) * (ax - (x0 + 0.5f))) * k;
            const float du = (by - cy) * k, dv = (cy - ay) * k;
            for (int x = x0; x <= x1; ++x, u += du, v += dv) {
                const float s = 1 - u - v;
                if (u < 0 || v < 0 || s < 0) continue;
                const float z = u * za + v * zb + s * zc;
                float& nearest = depth[static_cast<size_t>(y) * w + x];
                if (z <= nearest) continue;
                const float bright = u * l[t.corner[0]] + v * l[t.corner[1]] + s * l[t.corner[2]];
                const float shine = t.shine * (u * g[t.corner[0]] + v * g[t.corner[1]] + s * g[t.corner[2]]) * 255;
                const auto tone = [&](float c8) { return static_cast<uint32_t>(std::clamp(c8 * bright * 255 + shine, 0.0f, 255.0f)); };
                const uint32_t red = tone(t.color.x), green = tone(t.color.y), blue = tone(t.color.z);
                uint32_t& pixel = color[static_cast<size_t>(y) * w + x];
                if (alpha >= 255) {
                    nearest = z;
                    pixel = 0xFF000000u | red << 16 | green << 8 | blue;
                } else {
                    const uint32_t rest = 255 - alpha;
                    const auto over = [&](uint32_t added, int shift) { return (added * alpha + (pixel >> shift & 255) * rest) / 255 << shift; };
                    pixel = over(255, 24) | over(red, 16) | over(green, 8) | over(blue, 0);
                }
            }
        }
    }

    out.x = box.left;
    out.y = box.top;
    out.panel.width = width;
    out.panel.height = height;
    out.panel.pixels.assign(static_cast<size_t>(width) * height, 0);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            uint32_t sum[4] = {};
            for (int j = 0; j < fine; ++j) {
                for (int i = 0; i < fine; ++i) {
                    const uint32_t p = color[static_cast<size_t>(y * fine + j) * w + x * fine + i];
                    for (int c = 0; c < 4; ++c) sum[c] += p >> (c * 8) & 255;
                }
            }
            if (!sum[3]) continue;
            uint32_t pixel = sum[3] / (fine * fine) << 24;
            for (int c = 0; c < 3; ++c) pixel |= std::min(255u, sum[c] * 255 / sum[3]) << (c * 8);
            out.panel.pixels[static_cast<size_t>(y) * width + x] = pixel;
        }
    }
    return out;
}

Placed drawDroneShadow(const DroneView& view, int screenWidth, int screenHeight) {
    Placed out;
    constexpr float kHighest = 12;
    if (view.ground < 0 || view.ground > kHighest) return out;
    const Lens lens(view.camera, view.fieldOfView, screenWidth, screenHeight);
    const float height = view.ground, reach = meshOf(view.model).reach * (0.9f + height * 0.06f);
    const Vec3 centre = view.drone.pos - Vec3{ 0, height - 0.01f, 0 };
    std::vector<Vec3> rim;
    for (int i = 0; i < 24; ++i) {
        const float a = i * 6.2831853f / 24;
        rim.push_back(lens.project(centre + Vec3{ std::cos(a), 0, std::sin(a) } * reach));
        if (rim.back().z < kNear) return out;
    }
    Bounds box;
    if (!around(rim, screenWidth, screenHeight, box)) return out;
    const float dark = 150 * (0.35f + 0.65f * view.sunlight) * (1 - height / kHighest);
    out.x = box.left;
    out.y = box.top;
    out.panel.width = box.right - box.left;
    out.panel.height = box.bottom - box.top;
    out.panel.pixels.assign(static_cast<size_t>(out.panel.width) * out.panel.height, 0);
    for (int y = 0; y < out.panel.height; ++y) {
        for (int x = 0; x < out.panel.width; ++x) { // where does this pixel look at the ground?
            const Vec3 look = lens.camera.fwd + lens.right * ((box.left + x + 0.5f - lens.middleX) / lens.scale)
                - lens.camera.up * ((box.top + y + 0.5f - lens.middleY) / lens.scale);
            if (look.y > -1e-4f) continue;
            const Vec3 hit = lens.camera.pos + look * ((centre.y - lens.camera.pos.y) / look.y) - centre;
            const float edge = length(hit) / reach;
            if (edge >= 1) continue;
            const float soft = std::min(1.0f, (1 - edge) / (0.35f + 0.05f * height));
            out.panel.pixels[static_cast<size_t>(y) * out.panel.width + x] = static_cast<uint32_t>(dark * soft * soft * (3 - 2 * soft)) << 24 | 0x060A10;
        }
    }
    return out;
}
