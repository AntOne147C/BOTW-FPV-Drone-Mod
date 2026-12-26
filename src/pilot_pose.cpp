#include "pilot_pose.h"

#include <algorithm>

#include "drone_model.h"

namespace {
Vec3 mix(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
Vec3 without(Vec3 v, Vec3 axis) { return v - axis * dot(v, axis); }

BoneFrame straight(BoneFrame f) {
    f.x = normalize(f.x, { 1, 0, 0 });
    f.y = normalize(without(f.y, f.x), { 0, 1, 0 });
    f.z = cross(f.x, f.y);
    return f;
}
// The shortest turn that brings `from` to `to`
BoneFrame turned(BoneFrame f, Vec3 from, Vec3 to) {
    const Vec3 axis = cross(from, to);
    const float s = length(axis), angle = std::atan2(s, dot(from, to));
    if (s < 1e-5f) return f;
    for (Vec3* v : { &f.x, &f.y, &f.z }) *v = rotate(*v, axis * (1 / s), angle);
    return f;
}
// Two bones of these lengths, from `start` to `end`: where do they bend? `towards` = to which side
Vec3 bend(Vec3 start, Vec3& end, float first, float second, Vec3 towards) {
    Vec3 way = end - start;
    const float wanted = length(way), reach = std::clamp(wanted, std::fabs(first - second) * 1.05f + 1e-4f, (first + second) * 0.995f);
    way = normalize(way);
    end = start + way * reach;
    const float along = (first * first - second * second + reach * reach) / (2 * reach);
    return start + way * along + normalize(without(towards, way)) * std::sqrt(std::max(0.0f, first * first - along * along));
}
}

bool PilotPose::learn(const std::vector<std::string>& names, const std::vector<int>& parents) {
    *this = {};
    const auto find = [&](const std::string& name) {
        const auto it = std::find(names.begin(), names.end(), name);
        return it == names.end() ? -1 : static_cast<int>(it - names.begin());
    };
    m_root = find("Root");
    m_chest = find("Spine_2");
    m_head = find("Head");
    int worst = std::min({ m_root, m_chest, m_head });
    for (int s = 0; s < 2; ++s) {
        Side& side = m_sides[s];
        const std::string end = s ? "_R" : "_L";
        side.shoulder = find("Arm_1" + end);
        side.elbow = find("Arm_2" + end);
        side.wrist = find("Wrist" + end);
        side.wristSkin = find("Wrist_Assist" + end);
        worst = std::min({ worst, side.shoulder, side.elbow, side.wrist, side.wristSkin });
        for (int i = 0; i < 3; ++i) {
            const std::string joint = "_" + std::to_string(i + 1) + end;
            side.thumb[i] = find("Finger_A" + joint);
            worst = std::min(worst, side.thumb[i]);
            for (int f = 0; f < 4; ++f) {
                side.fingers[f][i] = find(std::string("Finger_") + static_cast<char>('B' + f) + joint);
                worst = std::min(worst, side.fingers[f][i]);
            }
        }
    }
    if (worst < 0 || names.size() != parents.size()) return false;
    for (size_t i = 0; i < parents.size(); ++i) if (parents[i] >= static_cast<int>(i)) return false;
    m_parents = parents;
    return true;
}

void PilotPose::place(std::vector<BoneFrame>& bones, int bone, const BoneFrame& where) const {
    const BoneFrame from = bones[bone];
    const auto turn = [&](Vec3 v) { return where.x * dot(v, from.x) + where.y * dot(v, from.y) + where.z * dot(v, from.z); };
    std::vector<bool> moved(bones.size());
    for (size_t i = bone; i < bones.size(); ++i) {
        if (static_cast<int>(i) != bone && (m_parents[i] < bone || !moved[m_parents[i]])) continue;
        moved[i] = true;
        BoneFrame& b = bones[i];
        b = { turn(b.x), turn(b.y), turn(b.z), where.pos + turn(b.pos - from.pos) };
    }
}

DronePose PilotPose::goggles(const std::vector<BoneFrame>& bones) const {
    const BoneFrame& head = bones[m_head]; // x = up, y = ahead, z = to his left
    return { head.pos + head.x * 0.064f + head.y * 0.110f, head.y, head.x };
}

DronePose PilotPose::radio(const std::vector<BoneFrame>& bones) const {
    const BoneFrame &root = bones[m_root], &chest = bones[m_chest]; // of the first one: x = his left, y = up, z = ahead
    DronePose out;
    out.fwd = normalize(root.z * 0.82f + root.y * 0.57f); // its top edge: he sees its front
    out.up = normalize(root.y * 0.82f - root.z * 0.57f);
    out.pos = chest.pos + root.y * 0.02f + root.z * 0.32f;
    return out;
}

void PilotPose::hold(std::vector<BoneFrame>& bones, const Sticks& sticks, float amount) const {
    if (m_parents.empty() || bones.size() != m_parents.size() || amount <= 0) return;
    const std::vector<BoneFrame> before = bones;
    const DronePose set = radio(bones);
    const Vec3 left = -set.right(), top = set.fwd, face = set.up;
    const BoneFrame root = bones[m_root];
    for (int s = 0; s < 2; ++s) {
        const Side& side = m_sides[s];
        const float sign = s ? -1.0f : 1.0f;
        const Vec3 out = left * sign; // away from the middle of the radio
        // The hand: around the grip, fingers under it and thumb above
        const Vec3 fingers = normalize(top * 0.86f - out * 0.38f - face * 0.34f);
        const Vec3 palm = normalize(without(-out * 0.72f + face * 0.7f, fingers));
        Vec3 wrist = set.pos + out * 0.112f - top * 0.082f - face * 0.022f;

        const BoneFrame shoulder = bones[side.shoulder];
        const float upper = length(bones[side.elbow].pos - shoulder.pos), lower = length(bones[side.wrist].pos - bones[side.elbow].pos);
        const Vec3 elbow = bend(shoulder.pos, wrist, upper, lower, root.x * (sign * 0.45f) - root.y - root.z * 0.35f);
        const Vec3 first = normalize(elbow - shoulder.pos), second = normalize(wrist - elbow), hinge = normalize(cross(first, second));
        const auto arm = [&](Vec3 way, Vec3 pos) { return BoneFrame{ way * sign, cross(hinge, way * sign), hinge, pos }; };
        place(bones, side.shoulder, arm(first, shoulder.pos));
        place(bones, side.elbow, arm(second, elbow));
        const BoneFrame hand = { fingers * sign, cross(palm * sign, fingers * sign), palm * sign, wrist };
        place(bones, side.wrist, hand);
        BoneFrame skin = bones[side.wristSkin];
        skin.y = mix(skin.y, normalize(without(hand.y, skin.x)), 0.6f);
        bones[side.wristSkin] = straight(skin);

        for (int f = 0; f < 4; ++f) {
            float angle = 0.35f;
            for (int i = 0; i < 3; ++i) {
                const Vec3 way = fingers * std::cos(angle) + palm * std::sin(angle), inside = palm * std::cos(angle) - fingers * std::sin(angle);
                const int bone = side.fingers[f][i];
                place(bones, bone, { way * sign, inside * sign, cross(way, inside), bones[bone].pos });
                angle += i ? 0.45f : 0.65f + 0.06f * f;
            }
        }
        // The thumb, on its stick
        const Vec3 tip = stickTip(s == 0, sticks);
        Vec3 end = set.pos + set.right() * tip.x + face * (tip.y + 0.004f) - top * tip.z;
        const BoneFrame base = bones[side.thumb[0]], middle = bones[side.thumb[1]], last = bones[side.thumb[2]];
        const Vec3 along = normalize(last.pos - middle.pos);
        const Vec3 knuckle = bend(base.pos, end, length(middle.pos - base.pos), length(last.pos - middle.pos) + 0.024f, face + out * 0.5f);
        place(bones, side.thumb[0], [&] { BoneFrame b = turned(base, normalize(middle.pos - base.pos), normalize(knuckle - base.pos)); return b; }());
        BoneFrame half = bones[side.thumb[1]];
        half = turned(half, normalize(bones[side.thumb[2]].pos - half.pos, along), normalize(end - half.pos));
        place(bones, side.thumb[1], half);
        BoneFrame nail = bones[side.thumb[2]]; // in line with the one before
        nail = turned(nail, nail.x * sign, normalize(end - nail.pos));
        place(bones, side.thumb[2], nail);
    }
    if (amount >= 1) return;
    const float t = amount * amount * (3 - 2 * amount);
    for (size_t i = 0; i < bones.size(); ++i) {
        const BoneFrame &a = before[i], &b = bones[i];
        bones[i] = straight({ mix(a.x, b.x, t), mix(a.y, b.y, t), mix(a.z, b.z, t), mix(a.pos, b.pos, t) });
    }
}
