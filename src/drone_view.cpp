#include "drone_view.h"

#include <algorithm>
#include <execution>
#include <span>
#include <thread>
#include <utility>

#include "drone_model.h"
#include "profile.h"

namespace {
constexpr float kNear = 0.03f;

struct Lens {
    DronePose camera;
    Vec3 right;
    float scale, middleX, middleY;

    Lens(const DroneView& view, int width, int height)
        : camera(view.camera), right(view.camera.right()), scale(height * 0.5f / std::tan(view.fieldOfView * 0.5f)), middleX(width * (0.5f + view.aside)), middleY(height * 0.5f) {}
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

struct Part {
    const Mesh& mesh;
    DronePose pose;
    float size;
};

// Cuts `size` things in as many parts as it is worth, done at the same time: work(first, end)
template<class Work> static void share(int size, bool worth, const Work& work) {
    static const int kThreads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()) / 2, 1, 8);
    if (!worth || kThreads == 1) return work(0, size);
    struct Band { int first, end; } bands[8];
    for (int i = 0; i < kThreads; ++i) bands[i] = { size * i / kThreads, size * (i + 1) / kThreads };
    std::for_each(std::execution::par, bands, bands + kThreads, [&](const Band& band) { work(band.first, band.end); });
}

static Placed drawParts(const DroneView& view, std::span<const Part> parts, int screenWidth, int screenHeight) {
    const Lens lens(view, screenWidth, screenHeight);
    const Vec3 sun = normalize(view.sun);

    // Kept from one picture to the next. By reference: the threads below have to see these ones, not their own.
    static thread_local std::vector<Vec3> t_screen;
    static thread_local std::vector<float> t_light, t_glint, t_depth, t_front;
    static thread_local std::vector<uint32_t> t_color;
    std::vector<Vec3>& screen = t_screen;
    std::vector<float> &light = t_light, &glint = t_glint;
    size_t total = 0;
    for (const Part& part : parts) total += part.mesh.vertices.size();
    screen.resize(total);
    light.resize(total);
    glint.resize(total);
    size_t added = 0;
    for (const Part& part : parts) {
        const Mesh& mesh = part.mesh;
        const Vec3 right = part.pose.right(), up = part.pose.up, back = -part.pose.fwd;
        const int count = static_cast<int>(mesh.vertices.size());
        share(count, count > 3000, [&](int first, int end) { for (int i = first; i < end; ++i) {
            Vec3 p = mesh.vertices[i].pos, n = mesh.vertices[i].normal;
            if (const int prop = mesh.vertices[i].prop; prop >= 0) {
                const Mesh::Prop& around = mesh.props[prop];
                p = around.centre + rotate(p - around.centre, { 0, 1, 0 }, view.turned * around.way + prop);
            }
            p = p * part.size;
            const Vec3 world = part.pose.pos + right * p.x + up * p.y + back * p.z;
            Vec3 normal = right * n.x + up * n.y + back * n.z;
            const Vec3 toEye = normalize(view.camera.pos - world);
            if (mesh.vertices[i].prop >= 0 && dot(normal, toEye) < 0) normal = -normal; // blades are seen from both sides
            screen[added + i] = lens.project(world);
            light[added + i] = view.daylight * (0.5f + 0.24f * normal.y) + view.sunlight * 0.75f * std::max(0.0f, dot(normal, sun));
            const float mirror = std::max(0.0f, dot(normal, normalize(sun + toEye)));
            // To the power of 28 and of 3, without std::pow: there are thousands of these
            const float m4 = mirror * mirror * mirror * mirror, m8 = m4 * m4, side = 1 - std::max(0.0f, dot(normal, toEye));
            glint[added + i] = view.sunlight * m4 * m8 * m8 * m8 + view.rim * view.daylight * side * side * side;
        } });
        added += mesh.vertices.size();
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

    const bool big = static_cast<long long>(w) * h >= 60000;
    share(h, big, [&](int top, int bottom) {
        size_t start = 0;
        for (const Part& part : parts) {
            const Vec3* const corners = &screen[start];
            const float *l = &light[start], *g = &glint[start];
            start += part.mesh.vertices.size();
            for (const Mesh::Triangle& t : part.mesh.triangles) {
                const Vec3 &a = corners[t.corner[0]], &b = corners[t.corner[1]], &c = corners[t.corner[2]];
                if (a.z < kNear || b.z < kNear || c.z < kNear) continue;
                const auto fx = [&](float x) { return (x - box.left) * fine; };
                const auto fy = [&](float y) { return (y - box.top) * fine; };
                const float ax = fx(a.x), ay = fy(a.y), bx = fx(b.x), by = fy(b.y), cx = fx(c.x), cy = fy(c.y);
                const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
                if (std::fabs(area) < 1e-4f) continue;
                const int x0 = std::max(0, static_cast<int>(std::ceil(std::min({ ax, bx, cx }) - 0.5f))), x1 = std::min(w - 1, static_cast<int>(std::max({ ax, bx, cx }) - 0.5f));
                const int y0 = std::max(top, static_cast<int>(std::ceil(std::min({ ay, by, cy }) - 0.5f))), y1 = std::min(bottom - 1, static_cast<int>(std::max({ ay, by, cy }) - 0.5f));
                const float k = 1 / area, za = 1 / a.z, zb = 1 / b.z, zc = 1 / c.z;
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
        }
    });

    out.x = box.left;
    out.y = box.top;
    out.panel.width = width * 2;
    out.panel.height = height;
    out.panel.pixels.assign(static_cast<size_t>(width) * 2 * height, 0);
    out.deep = true;
    float from = 1e9f, to = kNear;
    for (const Vec3& p : screen) {
        from = std::min(from, std::max(kNear, p.z));
        to = std::max(to, p.z);
    }
    out.depths.middle = (from + to) / 2;
    out.depths.range = (to - from) * 1.05f + 0.01f;
    share(height, big, [&](int top, int bottom) { for (int y = top; y < bottom; ++y) {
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
            uint32_t pixel = static_cast<uint32_t>(sum[3] / (fine * fine) * view.shown) << 24;
            for (int c = 0; c < 3; ++c) pixel |= std::min(255u, sum[c] * 255 / sum[3]) << (c * 8);
            uint32_t* row = &out.panel.pixels[static_cast<size_t>(y) * width * 2];
            row[x] = pixel;
            row[width + x] = distanceCode(1 / closest, out.depths) << 24;
        }
    } });
    return out;
}

static const Mesh& shape(const DroneView& view) { return view.mada ? madaMesh() : meshOf(view.model); }

Placed drawDrone(const DroneView& view, int screenWidth, int screenHeight) {
    const Part drone{ shape(view), view.drone, view.size };
    return drawParts(view, { &drone, 1 }, screenWidth, screenHeight);
}

static bool same(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
static bool same(const DronePose& a, const DronePose& b) { return same(a.pos, b.pos) && same(a.fwd, b.fwd) && same(a.up, b.up); }
// Would they look the same? The light changes slowly, and nobody counts the turns of the propellers.
static bool alike(const DroneView& a, const DroneView& b) {
    return a.model == b.model && a.mada == b.mada && same(a.drone, b.drone) && same(a.camera, b.camera) && a.size == b.size && a.fieldOfView == b.fieldOfView && a.aside == b.aside
        && std::fabs(a.shown - b.shown) < 0.02f && std::fabs(a.rim - b.rim) < 0.02f && std::fabs(a.sunlight - b.sunlight) < 0.05f && std::fabs(a.daylight - b.daylight) < 0.05f;
}

void DrawnAhead::start(const DroneView& next, int screenWidth, int screenHeight) {
    std::scoped_lock lock(m_mutex);
    if (m_state == State::Asked || m_state == State::Drawing) return; // late already
    if (!std::exchange(m_running, true)) std::thread(&DrawnAhead::run, this).detach(); // for as long as the game runs
    m_view = next;
    m_width = screenWidth;
    m_height = screenHeight;
    m_state = State::Asked;
    m_changed.notify_all();
}

Placed DrawnAhead::take(const DroneView& view, int screenWidth, int screenHeight) {
    {
        std::unique_lock lock(m_mutex);
        if (m_state != State::Idle && screenWidth == m_width && screenHeight == m_height && alike(view, m_view)) {
            m_changed.wait(lock, [&] { return m_state == State::Done; });
            m_state = State::Idle;
            return std::move(m_drawn);
        }
    }
    TIMED("  drone not ahead");
    return drawDrone(view, screenWidth, screenHeight);
}

void DrawnAhead::run() {
    std::unique_lock lock(m_mutex);
    for (;;) {
        m_changed.wait(lock, [&] { return m_state == State::Asked; });
        m_state = State::Drawing;
        const DroneView view = m_view;
        const int width = m_width, height = m_height;
        lock.unlock();
        Placed drawn;
        {
            TIMED("drone thread");
            drawn = drawDrone(view, width, height);
        }
        lock.lock();
        m_drawn = std::move(drawn);
        m_state = State::Done;
        m_changed.notify_all();
    }
}

Placed drawPilot(const DroneView& view, const PilotView& pilot, int screenWidth, int screenHeight) {
    const Part parts[] = { { gogglesMesh(), pilot.goggles, 1 }, { radioMesh(), pilot.radio, 1 },
        { stickMesh(), stickPose(pilot.radio, true, pilot.sticks), 1 }, { stickMesh(), stickPose(pilot.radio, false, pilot.sticks), 1 } };
    Placed out = drawParts(view, parts, screenWidth, screenHeight);
    out.depths.before = 0.003f; // close to his skin
    out.depths.sharp = 120;
    return out;
}

Placed drawDroneShadow(const DroneView& view, int screenWidth, int screenHeight) {
    Placed out;
    constexpr float kHighest = 12;
    if (view.ground < 0 || view.ground > kHighest || view.under < 0.02f) return out;
    const Lens lens(view, screenWidth, screenHeight);
    const float height = view.ground, reach = shape(view).reach * view.size * (0.9f + height * 0.06f);
    const Vec3 centre = view.drone.pos - Vec3{ 0, height - 0.01f, 0 };
    std::vector<Vec3> rim;
    for (int i = 0; i < 24; ++i) {
        const float a = i * 6.2831853f / 24;
        rim.push_back(lens.project(centre + Vec3{ std::cos(a), 0, std::sin(a) } * reach));
        if (rim.back().z < kNear) return out;
    }
    Bounds box;
    if (!around(rim, screenWidth, screenHeight, box)) return out;
    const float dark = 150 * view.under * view.shown * (0.35f + 0.65f * view.sunlight) * (1 - height / kHighest);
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

Vec3 BeamView::at(float u) const {
    const float v = 1 - u;
    const Vec3 p = from * (v * v * v) + (from + leave) * (3 * v * v * u) + (to + arrive) * (3 * v * u * u) + to * (u * u * u);
    if (sway <= 0) return p;
    const Vec3 along = normalize(to - from), side = normalize(cross(along, std::fabs(along.y) < 0.9f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 })), other = cross(along, side);
    const float big = sway * 4 * u * v;
    return p + side * (big * std::sin(9 * u - 7 * time)) + other * (big * 0.6f * std::cos(7 * u - 5.3f * time));
}

float BeamView::radius(float u) const {
    return (top + (end - top) * u) * (1 - waist * 4 * u * (1 - u));
}

Placed drawBeam(const DroneView& view, const BeamView& beam, int screenWidth, int screenHeight) {
    Placed out;
    if (beam.share <= 0.01f || length(beam.to - beam.from) < 0.1f) return out;
    const Lens lens(view, screenWidth, screenHeight);
    constexpr int kPieces = 26;
    struct Piece {
        Vec3 start, along; // from the camera
        float squared, radius, wider, gone, size; // gone = m along the beam before this piece
    };
    Piece pieces[kPieces];
    Vec3 low{ 1e9f, 1e9f, 1e9f }, high = -low;
    float total = 0;
    // What it covers on the screen. Everything when a part of it is behind the camera.
    std::vector<Vec3> rim;
    bool whole = false, ahead = false;
    Vec3 last = beam.at(0) - lens.camera.pos;
    for (int i = 0; i <= kPieces; ++i) {
        const float u = static_cast<float>(i) / kPieces, r = std::max(0.02f, beam.radius(u));
        const Vec3 at = beam.at(u) - lens.camera.pos;
        const float wide = i == kPieces ? r * (1 + 0.8f * beam.glow) : r;
        for (int corner = 0; corner < 4; ++corner) {
            const Vec3 p = at + lens.right * ((corner & 1 ? 1.05f : -1.05f) * wide) + lens.camera.up * ((corner & 2 ? 1.05f : -1.05f) * wide);
            rim.push_back(lens.project(p + lens.camera.pos));
        }
        const float deep = dot(at, lens.camera.fwd);
        whole = whole || deep < wide + 0.1f; // seen from inside, or nearly
        ahead = ahead || deep > -wide;
        low = { std::min(low.x, at.x - r), std::min(low.y, at.y - r), std::min(low.z, at.z - r) };
        high = { std::max(high.x, at.x + r), std::max(high.y, at.y + r), std::max(high.z, at.z + r) };
        if (i > 0) {
            Piece& piece = pieces[i - 1];
            piece = { last, at - last, 0, std::max(0.02f, beam.radius(u - 1.0f / kPieces)), 0, total, 0 };
            piece.squared = std::max(1e-8f, dot(piece.along, piece.along));
            piece.size = std::sqrt(piece.squared);
            piece.wider = r - piece.radius;
            total += piece.size;
        }
        last = at;
    }
    Bounds box{ 0, 0, screenWidth, screenHeight };
    if (whole ? !ahead : !around(rim, screenWidth, screenHeight, box)) return out;
    const int width = box.right - box.left, height = box.bottom - box.top;
    out.x = box.left;
    out.y = box.top;
    out.panel.width = width * 2;
    out.panel.height = height;
    out.panel.pixels.assign(static_cast<size_t>(width) * 2 * height, 0);
    out.deep = true;
    const Vec3 half = (high - low) * 0.5f;
    out.depths = { std::max(0.0f, dot((low + high) * 0.5f, lens.camera.fwd)), 2.2f * length(half) + 1, 0.15f, 1e9f, 4 };
    const int coarse = width * height > 700000 ? 3 : width * height > 150000 ? 2 : 1; // soft light: nobody sees it
    const Vec3 end = last;
    const float halo = std::max(0.05f, beam.radius(1)) * 1.7f;
    const float rings = std::clamp(1.1f / std::max(0.1f, beam.radius(1)), 0.85f, 2.6f); // per metre: closer to each other when it is thin
    const auto line = [&](int y) {
        uint32_t* row = &out.panel.pixels[static_cast<size_t>(y) * width * 2];
        for (int x = 0; x < width; x += coarse) {
            const Vec3 look = normalize(lens.camera.fwd + lens.right * ((box.left + x + 0.5f * coarse - lens.middleX) / lens.scale)
                - lens.camera.up * ((box.top + y + 0.5f - lens.middleY) / lens.scale));
            // The piece this look goes through the deepest: how far from its middle, for how wide it is there
            float off = 1, gone = 0, distance = 0, wide = 1, slope = 0;
            for (const Piece& piece : pieces) {
                const float d = dot(piece.along, look), e = dot(piece.start, look), f = dot(piece.start, piece.along);
                const float flat = piece.squared - d * d;
                float u = flat > 1e-7f * piece.squared ? std::clamp((d * e - f) / flat, 0.0f, 1.0f) : 0.0f;
                float t = e + d * u;
                if (t < 0.03f) {
                    t = 0.03f;
                    u = std::clamp((d * t - f) / piece.squared, 0.0f, 1.0f);
                }
                const Vec3 gap = piece.start + piece.along * u - look * t;
                const float r = piece.radius + piece.wider * u, o = dot(gap, gap) / (r * r);
                if (o >= off) continue;
                off = o;
                wide = r;
                gone = piece.gone + piece.size * u;
                distance = t;
                slope = d / piece.size;
            }
            float light = 0, white = 0;
            if (off < 1) {
                const float deep = std::sqrt(1 - off), edge = std::sqrt(off);
                // Thicker where it is seen from the side, like a soap bubble
                const float shell = std::min(1.0f, 0.2f / (deep + 0.14f)) * std::min(1.0f, (1 - edge) * 14);
                const float across = std::sqrt(std::max(0.02f, 1 - slope * slope)), shift = std::clamp(slope / across, -2.5f, 2.5f) * wide * deep;
                float ring = 0;
                for (const float side : { -1.0f, 1.0f }) { // the near wall, then the far one
                    const float place = gone + side * shift;
                    float wave = place * rings + beam.way * beam.time * (1.5f + 1.2f * beam.grip);
                    wave -= std::floor(wave);
                    ring += std::exp(-34 * (wave - 0.5f) * (wave - 0.5f)) * (side < 0 ? 1 : 0.55f);
                }
                const float fade = std::min(1.0f, gone / 0.25f + 0.1f) * std::min(1.0f, (total - gone) / 0.5f + 0.35f) * (1 - 0.4f * gone / std::max(total, 6.0f));
                const float soft = std::min(1.0f, (1 - edge) * 9);
                light = (0.02f + 0.02f * deep + 0.8f * shell + 0.6f * ring * soft * (0.25f + 0.75f * shell)) * fade; // what it carries is seen through it
                white = (ring * shell * 0.9f + shell * 0.25f) * fade;
                if (beam.radius(1) > 0.7f) distance = std::max(0.03f, distance - wide * deep / across); // something small is seen in front of the light around it
            }
            if (beam.glow > 0) {
                const float t = dot(end, look);
                if (t > 0) {
                    const Vec3 gap = end - look * t;
                    const float near = dot(gap, gap) / (halo * halo), more = beam.glow * 0.07f * std::max(0.0f, 1 - near) * std::max(0.0f, 1 - near);
                    if (more > 0.004f) {
                        if (light <= 0) distance = std::max(0.03f, t);
                        light += more;
                        white += more * 0.8f;
                    }
                }
            }
            light *= beam.strength;
            if (light <= 0.004f) continue;
            // The game's picture is linear: what is faint has to be much fainter.
            const float alpha = std::min(0.85f, std::pow(light, 1.5f - 0.8f * view.sunlight) * (0.85f + 0.15f * beam.grip)) * beam.share * view.shown, pale = std::min(1.0f, white * 0.75f);
            const auto part = [&](float free, float holding) { const float v = free + (holding - free) * beam.grip; return static_cast<uint32_t>(v + (255 - v) * pale); };
            const uint32_t color = static_cast<uint32_t>(alpha * 255) << 24 | part(beam.tint.x, beam.held.x) << 16 | part(beam.tint.y, beam.held.y) << 8 | part(beam.tint.z, beam.held.z);
            const uint32_t code = distanceCode(distance * dot(look, lens.camera.fwd), out.depths) << 24;
            for (int i = x; i < std::min(width, x + coarse); ++i) row[i] = color, row[width + i] = code;
        }
        for (int i = y + 1; i < std::min(height, y + coarse); ++i) std::copy_n(row, width * 2, &out.panel.pixels[static_cast<size_t>(i) * width * 2]);
    };
    std::vector<int> lines;
    for (int y = 0; y < height; y += coarse) lines.push_back(y);
    std::for_each(std::execution::par, lines.begin(), lines.end(), line);
    return out;
}
