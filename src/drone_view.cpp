#include "drone_view.h"

#include <algorithm>
#include <execution>
#include <thread>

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

static uint32_t distanceCode(float distance, const Depths& depths) {
    return static_cast<uint32_t>(std::clamp((distance - depths.middle) / depths.range + 0.5f, 0.0f, 1.0f) * 255 + 0.5f);
}

Placed drawDrone(const DroneView& view, int screenWidth, int screenHeight) {
    const Mesh& mesh = meshOf(view.model);
    const Lens lens(view.camera, view.fieldOfView, screenWidth, screenHeight);
    const Vec3 right = view.drone.right(), up = view.drone.up, back = -view.drone.fwd;
    const Vec3 sun = normalize(view.sun);

    // Kept from one picture to the next. By reference: the threads below have to see these ones, not their own.
    static thread_local std::vector<Vec3> t_screen;
    static thread_local std::vector<float> t_light, t_glint, t_depth, t_front;
    static thread_local std::vector<uint32_t> t_color;
    std::vector<Vec3>& screen = t_screen;
    std::vector<float> &light = t_light, &glint = t_glint;
    screen.resize(mesh.vertices.size());
    light.resize(mesh.vertices.size());
    glint.resize(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        Vec3 p = mesh.vertices[i].pos, n = mesh.vertices[i].normal;
        if (const int prop = mesh.vertices[i].prop; prop >= 0) {
            const Mesh::Prop& around = mesh.props[prop];
            p = around.centre + rotate(p - around.centre, { 0, 1, 0 }, view.turned * around.way + prop);
        }
        p = p * view.size;
        const Vec3 world = view.drone.pos + right * p.x + up * p.y + back * p.z;
        Vec3 normal = right * n.x + up * n.y + back * n.z;
        const Vec3 toEye = normalize(view.camera.pos - world);
        if (mesh.vertices[i].prop >= 0 && dot(normal, toEye) < 0) normal = -normal; // blades are seen from both sides
        screen[i] = lens.project(world);
        light[i] = view.daylight * (0.5f + 0.24f * normal.y) + view.sunlight * 0.75f * std::max(0.0f, dot(normal, sun));
        const float mirror = std::max(0.0f, dot(normal, normalize(sun + toEye)));
        // To the power of 28 and of 3, without std::pow: there are thousands of these
        const float m4 = mirror * mirror * mirror * mirror, m8 = m4 * m4, side = 1 - std::max(0.0f, dot(normal, toEye));
        glint[i] = view.sunlight * m4 * m8 * m8 * m8 + 0.12f * view.daylight * side * side * side;
    }

    Placed out;
    Bounds box;
    if (!around(screen, screenWidth, screenHeight, box)) return out;
    const int width = box.right - box.left, height = box.bottom - box.top;
    const long long covered = static_cast<long long>(width) * height;
    const int fine = covered > 500000 ? 1 : covered > 60000 ? 2 : covered > 25000 ? 3 : 4; // points per pixel, each way
    const int w = width * fine, h = height * fine;
    std::vector<float> &depth = t_depth, &front = t_front; // 1 / distance, front counts see-through blades too
    std::vector<uint32_t>& color = t_color; // premultiplied, 8 bits each: alpha, red, green, blue
    depth.assign(static_cast<size_t>(w) * h, 0);
    front.assign(static_cast<size_t>(w) * h, 0);
    color.assign(static_cast<size_t>(w) * h, 0);

    // Cut in bands, drawn at the same time
    static const int kThreads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()) / 2, 1, 8);
    struct Band { int top, bottom; } bands[8];
    const int count = static_cast<long long>(w) * h < 60000 ? 1 : kThreads;
    for (int i = 0; i < count; ++i) bands[i] = { h * i / count, h * (i + 1) / count };
    const auto fill = [&](const Band& band) {
        for (const Mesh::Triangle& t : mesh.triangles) {
            const Vec3 &a = screen[t.corner[0]], &b = screen[t.corner[1]], &c = screen[t.corner[2]];
            if (a.z < kNear || b.z < kNear || c.z < kNear) continue;
            const auto fx = [&](float x) { return (x - box.left) * fine; };
            const auto fy = [&](float y) { return (y - box.top) * fine; };
            const float ax = fx(a.x), ay = fy(a.y), bx = fx(b.x), by = fy(b.y), cx = fx(c.x), cy = fy(c.y);
            const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (std::fabs(area) < 1e-4f) continue;
            const int x0 = std::max(0, static_cast<int>(std::ceil(std::min({ ax, bx, cx }) - 0.5f))), x1 = std::min(w - 1, static_cast<int>(std::max({ ax, bx, cx }) - 0.5f));
            const int y0 = std::max(band.top, static_cast<int>(std::ceil(std::min({ ay, by, cy }) - 0.5f))), y1 = std::min(band.bottom - 1, static_cast<int>(std::max({ ay, by, cy }) - 0.5f));
            const float k = 1 / area, za = 1 / a.z, zb = 1 / b.z, zc = 1 / c.z;
            const float *l = light.data(), *g = glint.data();
            const int alpha = static_cast<int>(t.alpha * 255);
            for (int y = y0; y <= y1; ++y) {
                const float py = y + 0.5f;
                float u = ((bx - (x0 + 0.5f)) * (cy - py) - (by - py) * (cx - (x0 + 0.5f))) * k;
                float v = ((cx - (x0 + 0.5f)) * (ay - py) - (cy - py) * (ax - (x0 + 0.5f))) * k;
                const float du = (by - cy) * k, dv = (cy - ay) * k;
                // Straight to where this row enters the triangle, and out of it. A point more on each side: the exact test is below.
                float enter = 0, leave = static_cast<float>(x1 - x0);
                const auto keep = [&](float at, float slope) {
                    if (slope > 0) enter = std::max(enter, -at / slope - 1);
                    else if (slope < 0) leave = std::min(leave, -at / slope + 1);
                    else if (at < 0) leave = -1;
                };
                keep(u, du);
                keep(v, dv);
                keep(1 - u - v, -du - dv);
                if (enter > leave) continue;
                const int first = static_cast<int>(enter), last = static_cast<int>(leave);
                const float u0 = u, v0 = v;
                float* const depths = &depth[static_cast<size_t>(y) * w + x0];
                for (int i = first; i <= last; ++i) {
                    u = u0 + du * i;
                    v = v0 + dv * i;
                    const float s = 1 - u - v;
                    if (u < 0 || v < 0 || s < 0) continue;
                    const float z = u * za + v * zb + s * zc;
                    float& nearest = depths[i];
                    if (z <= nearest) continue;
                    const int x = x0 + i;
                    front[static_cast<size_t>(y) * w + x] = std::max(front[static_cast<size_t>(y) * w + x], z);
                    const float bright = std::max(t.glow, u * l[t.corner[0]] + v * l[t.corner[1]] + s * l[t.corner[2]]);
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
    };
    if (count > 1) std::for_each(std::execution::par, bands, bands + count, fill);
    else fill(bands[0]);

    out.x = box.left;
    out.y = box.top;
    out.panel.width = width * 2;
    out.panel.height = height;
    out.panel.pixels.assign(static_cast<size_t>(width) * 2 * height, 0);
    out.deep = true;
    out.depths.middle = std::max(kNear, dot(view.drone.pos - view.camera.pos, view.camera.fwd));
    out.depths.range = mesh.reach * view.size * 3;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            uint32_t sum[4] = {};
            float closest = 0;
            for (int j = 0; j < fine; ++j) {
                for (int i = 0; i < fine; ++i) {
                    const uint32_t p = color[static_cast<size_t>(y * fine + j) * w + x * fine + i];
                    closest = std::max(closest, front[static_cast<size_t>(y * fine + j) * w + x * fine + i]);
                    for (int c = 0; c < 4; ++c) sum[c] += p >> (c * 8) & 255;
                }
            }
            if (!sum[3]) continue;
            uint32_t pixel = sum[3] / (fine * fine) << 24;
            for (int c = 0; c < 3; ++c) pixel |= std::min(255u, sum[c] * 255 / sum[3]) << (c * 8);
            uint32_t* row = &out.panel.pixels[static_cast<size_t>(y) * width * 2];
            row[x] = pixel;
            row[width + x] = distanceCode(1 / closest, out.depths) << 24;
        }
    }
    return out;
}

Placed drawDroneShadow(const DroneView& view, int screenWidth, int screenHeight) {
    Placed out;
    constexpr float kHighest = 12;
    if (view.ground < 0 || view.ground > kHighest) return out;
    const Lens lens(view.camera, view.fieldOfView, screenWidth, screenHeight);
    const float height = view.ground, reach = meshOf(view.model).reach * view.size * (0.9f + height * 0.06f);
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
    const int width = box.right - box.left;
    out.panel.width = width * 2;
    out.panel.height = box.bottom - box.top;
    out.panel.pixels.assign(static_cast<size_t>(out.panel.width) * out.panel.height, 0);
    // The game's ground isn't quite where it says, and grass is in the shadow too.
    out.deep = true;
    out.depths = { dot(centre - lens.camera.pos, lens.camera.fwd), reach * 2.4f, 0.7f, 0.7f, 4 };
    for (int y = 0; y < out.panel.height; ++y) {
        for (int x = 0; x < width; ++x) { // where does this pixel look at the ground?
            const Vec3 look = lens.camera.fwd + lens.right * ((box.left + x + 0.5f - lens.middleX) / lens.scale)
                - lens.camera.up * ((box.top + y + 0.5f - lens.middleY) / lens.scale);
            if (look.y > -1e-4f) continue;
            const float distance = (centre.y - lens.camera.pos.y) / look.y;
            const Vec3 hit = lens.camera.pos + look * distance - centre;
            const float edge = length(hit) / reach;
            if (edge >= 1) continue;
            const float soft = std::min(1.0f, (1 - edge) / (0.35f + 0.05f * height));
            uint32_t* row = &out.panel.pixels[static_cast<size_t>(y) * out.panel.width];
            row[x] = static_cast<uint32_t>(dark * soft * soft * (3 - 2 * soft)) << 24 | 0x060A10;
            row[width + x] = distanceCode(distance, out.depths) << 24;
        }
    }
    return out;
}
