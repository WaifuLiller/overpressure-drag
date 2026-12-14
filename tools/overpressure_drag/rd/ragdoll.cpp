#include "ragdoll.h"

#include <algorithm>
#include <cmath>

namespace rd {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

// Segment data. Mass % from de Leva 1996 (RESEARCH §4.1; forearm includes the hand, calf the foot; sum = 100).
// COM = fraction of the segment length from its start. Radii are capsule approximations (RESEARCH §7: the de Leva
// radii of gyration are unverified, so inertia comes from the capsule).
struct SegInfo {
    double massPct, comFrac, radius;
    Seg parent;
};
const SegInfo kSeg[kSegCount] = {
    {11.17, 0.50, 0.12, Pelvis},   // Pelvis (lower trunk)
    {16.33, 0.50, 0.11, Pelvis},   // Spine (middle trunk)
    {15.96, 0.50, 0.13, Spine},    // Chest (upper trunk)
    {6.94, 0.45, 0.10, Chest},     // Head
    {2.71, 0.58, 0.05, Chest},     // UpperArmL
    {2.23, 0.55, 0.04, UpperArmL}, // ForearmL (+ hand)
    {2.71, 0.58, 0.05, Chest},     // UpperArmR
    {2.23, 0.55, 0.04, UpperArmR}, // ForearmR (+ hand)
    {14.16, 0.41, 0.075, Pelvis},  // ThighL
    {5.70, 0.55, 0.05, ThighL},    // CalfL (+ foot)
    {14.16, 0.41, 0.075, Pelvis},  // ThighR
    {5.70, 0.55, 0.05, ThighR},    // CalfR (+ foot)
};

// Joint limits (RESEARCH §4.2, CDC passive values plus margin; circular swing cones, see RESEARCH §9.3).
struct JointInfo {
    bool hinge;
    double a, b;          // ball: swing max, twist ±; hinge: min, max (deg)
    double coneForward;   // ball: tilt the cone centre forward (+Z) from the bind direction (deg)
    double flexSign;      // hinge: +1 flexes towards +Z (elbow), -1 towards -Z (knee)
};
const JointInfo kJoint[kSegCount] = {
    {false, 0, 0, 0, 0},     // Pelvis: root, no joint
    {false, 30, 25, 0, 0},   // Spine
    {false, 30, 25, 0, 0},   // Chest
    {false, 50, 60, 0, 0},   // Head
    {false, 100, 75, 0, 0},  // UpperArmL
    {true, -2, 145, 0, 1},   // ForearmL (elbow)
    {false, 100, 75, 0, 0},  // UpperArmR
    {true, -2, 145, 0, 1},   // ForearmR
    {false, 70, 35, 45, 0},  // ThighL (hip: flexion 130 / extension 17 → cone centred 45° forward)
    {true, -2, 140, 0, -1},  // CalfL (knee)
    {false, 70, 35, 45, 0},  // ThighR
    {true, -2, 140, 0, -1},  // CalfR
};

Group GroupOf(Seg s)
{
    switch (s) {
    case Head: return GHead;
    case UpperArmL: case ForearmL: return GArmL;
    case UpperArmR: case ForearmR: return GArmR;
    case ThighL: case CalfL: return GLegL;
    case ThighR: case CalfR: return GLegR;
    default: return GTrunk;
    }
}

// Soft anatomical swing ellipses (DESIGN M3a-B, RESEARCH §4.2): lean from the bind direction, degrees.
// out = +X (character's left) for the left leg and the trunk, -X for the right leg.
struct EllipseInfo {
    bool on;
    double fwd, back, out, in;
};
const EllipseInfo kEllipse[kSegCount] = {
    {false, 0, 0, 0, 0},     // Pelvis
    {true, 25, 13, 13, 13},  // Spine: half the lumbar-thoracic flexion 50 / extension 25 / lateral 25
    {true, 25, 13, 13, 13},  // Chest
    {true, 60, 75, 45, 45},  // Head: cervical flexion 60 / extension 75 / lateral 45
    {false, 0, 0, 0, 0},     // UpperArmL (cone only)
    {false, 0, 0, 0, 0},     // ForearmL
    {false, 0, 0, 0, 0},     // UpperArmR
    {false, 0, 0, 0, 0},     // ForearmR
    {true, 130, 20, 45, 30}, // ThighL: hip flexion 130 (CDC) / extension 17 (+3) / abduction 45 / adduction 30
    {false, 0, 0, 0, 0},     // CalfL
    {true, 130, 20, 45, 30}, // ThighR
    {false, 0, 0, 0, 0},     // CalfR
};

V3 ToV(Vec3 v) { return {v.x, v.y, v.z}; }
V3 Pos(const Mat34& m) { return ToV(m.Translation()); }

Q FromMatrix(V3 c0, V3 c1, V3 c2) // columns of a rotation matrix
{
    double tr = c0.x + c1.y + c2.z;
    Q q;
    if (tr > 0) {
        double s = std::sqrt(tr + 1.0) * 2;
        q = {(c1.z - c2.y) / s, (c2.x - c0.z) / s, (c0.y - c1.x) / s, 0.25 * s};
    } else if (c0.x > c1.y && c0.x > c2.z) {
        double s = std::sqrt(1.0 + c0.x - c1.y - c2.z) * 2;
        q = {0.25 * s, (c1.x + c0.y) / s, (c2.x + c0.z) / s, (c1.z - c2.y) / s};
    } else if (c1.y > c2.z) {
        double s = std::sqrt(1.0 + c1.y - c0.x - c2.z) * 2;
        q = {(c1.x + c0.y) / s, 0.25 * s, (c2.y + c1.z) / s, (c2.x - c0.z) / s};
    } else {
        double s = std::sqrt(1.0 + c2.z - c0.x - c1.y) * 2;
        q = {(c2.x + c0.z) / s, (c2.y + c1.z) / s, 0.25 * s, (c0.y - c1.x) / s};
    }
    return Normalize(q);
}

// Rigid orientation of a bone matrix: Gram-Schmidt on its columns (drops scale; a mirror goes into the offset).
Q RigidQ(const Mat34& m)
{
    V3 x = Norm(ToV(m.Col(0)));
    V3 y = ToV(m.Col(1));
    y = Norm(y - x * Dot(x, y));
    return FromMatrix(x, y, Cross(x, y));
}

Q FromTo(V3 a, V3 b) // shortest rotation taking unit a to unit b
{
    V3 c = Cross(a, b);
    double d = Dot(a, b);
    if (d < -0.999999) {
        V3 axis = std::fabs(a.x) < 0.9 ? Cross(a, {1, 0, 0}) : Cross(a, {0, 1, 0});
        return AxisAngle(axis, 3.14159265358979323846);
    }
    return Normalize({c.x, c.y, c.z, 1 + d});
}

Mat34 ToMat(Q q, V3 x)
{
    V3 c0 = Rotate(q, {1, 0, 0}), c1 = Rotate(q, {0, 1, 0}), c2 = Rotate(q, {0, 0, 1});
    Mat34 m;
    m.SetCol(0, {float(c0.x), float(c0.y), float(c0.z)});
    m.SetCol(1, {float(c1.x), float(c1.y), float(c1.z)});
    m.SetCol(2, {float(c2.x), float(c2.y), float(c2.z)});
    m.SetCol(3, {float(x.x), float(x.y), float(x.z)});
    return m;
}

V3 ClampLen(V3 v, double maxLen)
{
    double l = Len(v);
    return l > maxLen ? v * (maxLen / l) : v;
}

} // namespace

bool Ragdoll::Init(const BoneMap& map, int boneCount, const Mat34* bind, const Mat34* pose0, const Mat34* pose1,
                   double dt1, double floorY, const RagdollParams& params)
{
    active_ = asleep_ = failed_ = false;
    calmTime_ = 0;
    zone_ = Zone::None;
    time_ = 0;
    failReason_ = "";
    failSeg_ = -1;
    failValue_ = 0;
    startedAtRest_ = false;
    spinClamps_ = 0;
    timedOut_ = false;
    frame_ = 0;
    ghost_ = 0;
    droppedPlanes_ = 0;
    planeOverflow_ = 0;
    opposedDrops_ = 0;
    double maxBlend = 0;
    map_ = map;
    boneCount_ = boneCount;
    params_ = params;
    floorY_ = floorY;
    auto valid = [&](int b) { return b >= 0 && b < boneCount; };
    for (int s = 0; s < kSegCount; ++s) {
        if (!valid(map.start[s]) || !valid(map.end[s])) {
            return false;
        }
    }

    Q localQ[kSegCount], bindQ[kSegCount], q1[kSegCount];
    V3 bindDir[kSegCount];
    double len[kSegCount];
    bodies_.assign(kSegCount, Body{});
    for (int s = 0; s < kSegCount; ++s) {
        int a = map.start[s], e = map.end[s];
        V3 dirB = Pos(bind[e]) - Pos(bind[a]);
        if (Len(dirB) < 1e-4) {
            return false;
        }
        bindDir[s] = Norm(dirB);
        Q boneBind = RigidQ(bind[a]);
        localQ[s] = FromTo({0, 1, 0}, InvRotate(boneBind, bindDir[s])); // segment frame: +Y along the segment
        bindQ[s] = boneBind * localQ[s];

        len[s] = Len(Pos(pose1[e]) - Pos(pose1[a]));
        if (len[s] < 1e-3) {
            return false;
        }
        q1[s] = RigidQ(pose1[a]) * localQ[s];
        Q q0 = RigidQ(pose0[a]) * localQ[s];
        double comLen = kSeg[s].comFrac * len[s];
        V3 x1 = Pos(pose1[a]) + Rotate(q1[s], {0, comLen, 0});
        V3 x0 = Pos(pose0[a]) + Rotate(q0, {0, comLen, 0});

        Body& b = bodies_[s];
        double m = params.massKg * kSeg[s].massPct / 100.0, r = kSeg[s].radius, L = len[s];
        b.invMass = 1.0 / m;
        double iPerp = m * (3 * r * r + L * L) / 12.0;
        double iLong = std::max(0.5 * m * r * r, params.minInertiaRatio * iPerp);
        b.invInertia = {1.0 / iPerp, 1.0 / iLong, 1.0 / iPerp};
        b.x = b.xPrev = x1;
        b.q = b.qPrev = q1[s];
        if (dt1 > 0) {
            double sp = Len(x1 - x0) / dt1;
            if (!(sp <= maxBlend)) {
                maxBlend = sp; // NaN propagates, so it also forces the rest-start
            }
            b.v = ClampLen((x1 - x0) * (1.0 / dt1), params.maxLinear);
            Q dq = q1[s] * Conj(q0);
            V3 w = V3{dq.x, dq.y, dq.z} * (2.0 / dt1);
            b.omega = ClampLen(dq.w >= 0 ? w : -w, params.maxAngular);
        }
    }

    blendSpeed_ = maxBlend;
    if (!(maxBlend <= params.maxBlendSpeed)) { // pose discontinuity (replay seek, teleport): no velocity (LOG A1)
        startedAtRest_ = true;
        for (Body& b : bodies_) {
            b.v = {};
            b.omega = {};
        }
    }

    joints_.clear();
    const V3 fwd{0, 0, 1};
    std::copy(bindQ, bindQ + kSegCount, bindQ_);
    clutchArm_ = -1;
    fenceArm_ = -1; // DESIGN M9: a reused Ragdoll or a later SetHit starts without the fence
    chestFwdLocal_ = InvRotate(bindQ[Chest], fwd); // the character's forward in the chest segment frame (DESIGN M4a)
    catch_ = params.catchFall ? 1 : 0;
    reachOk_ = false;
    for (int s = 1; s < kSegCount; ++s) {
        const JointInfo& ji = kJoint[s];
        Seg p = kSeg[s].parent;
        Joint j;
        j.a = p;
        j.b = s;
        V3 anchor = Pos(pose1[map.start[s]]);
        j.ra = InvRotate(bodies_[p].q, anchor - bodies_[p].x);
        j.rb = InvRotate(bodies_[s].q, anchor - bodies_[s].x);
        if (ji.hinge) {
            V3 axis = Norm(Cross(bindDir[p], fwd * ji.flexSign));
            if (Len(axis) < 0.5) {
                return false;
            }
            j.type = Joint::Hinge;
            j.axisA = InvRotate(bindQ[p], axis);
            j.axisB = InvRotate(bindQ[s], axis);
            j.refA = InvRotate(bindQ[p], bindDir[p]); // zero angle = the bind-pose relation (straight limb)
            j.refB = InvRotate(bindQ[s], bindDir[p]);
            j.hingeMin = ji.a * kDeg;
            j.hingeMax = ji.b * kDeg;
        } else {
            V3 centre = bindDir[s];
            if (ji.coneForward != 0) {
                centre = Rotate(AxisAngle(Cross(bindDir[s], fwd), ji.coneForward * kDeg), centre);
            }
            V3 ref = fwd - bindDir[s] * Dot(fwd, bindDir[s]);
            if (Len(ref) < 0.3) {
                ref = V3{1, 0, 0} - bindDir[s] * bindDir[s].x;
            }
            ref = Norm(ref);
            j.axisA = InvRotate(bindQ[p], centre);
            j.axisB = {0, 1, 0};
            j.refA = InvRotate(bindQ[p], ref);
            j.refB = InvRotate(bindQ[s], ref);
            j.swingMax = ji.a * kDeg;
            j.twistMin = -ji.b * kDeg;
            j.twistMax = ji.b * kDeg;
            if (kEllipse[s].on) { // soft anatomical ellipse on top of the cone (DESIGN M3a-B); measured even when off
                const EllipseInfo& e = kEllipse[s];
                V3 c = bindDir[s];
                V3 f = fwd - c * Dot(fwd, c);
                V3 out = V3{s == ThighR ? -1.0 : 1.0, 0, 0};
                out = out - c * Dot(out, c);
                if (Len(f) > 0.3 && Len(out) > 0.3) {
                    j.ellipse = true;
                    j.ellipseAxisA = InvRotate(bindQ[p], c);
                    j.fwdA = InvRotate(bindQ[p], Norm(f));
                    j.outA = InvRotate(bindQ[p], Norm(out));
                    j.fwdMax = e.fwd * kDeg;
                    j.backMax = e.back * kDeg;
                    j.outMax = e.out * kDeg;
                    j.inMax = e.in * kDeg;
                    j.ellipseCompliance = params.softLimitK > 0
                                              ? 1.0 / (params.softLimitK * std::pow(params.massKg / 80.0, 4.0 / 3.0))
                                              : -1; // off: no force
                }
            }
        }
        // DESIGN M8: shoulders (the ball joints without an ellipse); softMargin is set per step. Elbows/knees: their
        // stop contacts are at the straight end (a normal lock), and a flexion zone propped bodies on seats (LOG M8)
        if (!j.ellipse && j.type == Joint::Ball && params.softZoneK > 0) {
            j.softCompliance = 1.0 / (params.softZoneK * std::pow(params.massKg / 80.0, 4.0 / 3.0));
        }
        j.driveTarget = Conj(bodies_[p].q) * bodies_[s].q; // the death pose (DESIGN M3a); off until a tone is set
        j.restTarget = j.driveTarget; // DESIGN M13: restored after a neutral step
        joints_.push_back(j);
    }

    // self-collision pairs (DESIGN M2b): not joint-connected, and apart by > 1 cm in the bind pose
    capsules_.clear();
    selfPairs_.clear();
    for (int s = 0; s < kSegCount; ++s) {
        double comLen = kSeg[s].comFrac * len[s];
        capsules_.push_back({s, {0, -comLen, 0}, {0, len[s] - comLen, 0}, kSeg[s].radius});
    }
    // Self-collision shapes: the forearms extend past the wrist by handFrac × their length, so the hand (which
    // follows the forearm rigidly with no shape) can't pass into the head or trunk (LOG hands). Only self-collision
    // uses them; capsules_ (clutch IK, catch, ragdoll-vs-ragdoll, diagnostics) keep ending at the wrist.
    selfCaps_ = capsules_;
    for (Seg f : {ForearmL, ForearmR}) {
        selfCaps_[f].b.y += params.handFrac * len[f];
    }
    for (int i = 0; i < kSegCount; ++i) {
        for (int k = i + 1; k < kSegCount; ++k) {
            if (kSeg[k].parent == i || kSeg[i].parent == k) {
                continue;
            }
            V3 c1, c2;
            ClosestSegmentPoints(Pos(bind[map.start[i]]), Pos(bind[map.end[i]]), Pos(bind[map.start[k]]),
                                 Pos(bind[map.end[k]]), &c1, &c2);
            if (Len(c2 - c1) > kSeg[i].radius + kSeg[k].radius + 0.01) {
                selfPairs_.push_back({i, k});
            }
        }
    }

    shapes_.clear();
    for (int s = 0; s < kSegCount; ++s) {
        double comLen = kSeg[s].comFrac * len[s], r = kSeg[s].radius;
        // DESIGN M14: no static stick on the head (skull/helmet slides over a desk edge; dynamic friction stays); with it the neck limit pinned it and the
        // torso sliding off tore it free at ~4 m/s. Only 0 kept the neck in its limit (×0.25/×0.5 sweep, LOG M14)
        const double fr = s == Head ? 0.0 : 1.0;
        shapes_.push_back({s, {0, -comLen, 0}, r, fr});
        shapes_.push_back({s, {0, len[s] - comLen, 0}, r, fr});
        for (int bone : map.extraContacts[s]) {
            if (valid(bone)) {
                shapes_.push_back({s, InvRotate(bodies_[s].q, Pos(pose1[bone]) - bodies_[s].x), 0.04, fr});
            }
        }
    }

    driven_.clear();
    auto addDriven = [&](int bone, Seg s) {
        if (valid(bone)) {
            Mat34 body = ToMat(bodies_[s].q, bodies_[s].x);
            driven_.push_back({bone, s, Mul(Inverse(body), pose1[bone])});
        }
    };
    for (int s = 0; s < kSegCount; ++s) {
        addDriven(map.start[s], Seg(s));
    }
    for (const BoneMap::Follower& f : map.followers) {
        addDriven(f.bone, f.seg);
    }

    planes_ = {{{0, 1, 0}, floorY}};
    active_ = true;
    return true;
}

void Ragdoll::CollectPlanes(const World* world, double dt)
{
    if (floorOnly_) { // overpressure_drag: snagged while held, walls off for a moment
        planes_.assign(1, {{0, 1, 0}, floorY_});
        return;
    }
    // Planes act per sphere (DESIGN fix F): a plane acts only on the spheres whose own rays found it. Infinite planes
    // acting on every sphere squeeze a body in a doorway between both faces of a thin wall until it blows up (LOG F).
    // Keep last frame's planes for the spheres in their mask that are still near them (a body resting on a wall).
    std::vector<ContactPlane> kept;
    for (size_t i = 1; i < planes_.size(); ++i) {
        if (planes_[i].dynamic) {
            // a moving object's plane is stale next frame: kept ones pile up into a squeeze (LOG "Moving objects")
            // ponytail: resting physics furniture counts as moving too, so a body leaning on it may need the 8 s freeze;
            // upgrade: dynamic only if the object moved in the last ~0.5 s
            continue;
        }
        uint64_t near = 0;
        for (size_t k = 0; k < shapes_.size() && k < 64; ++k) {
            const ShapePoint& s = shapes_[k];
            V3 c = bodies_[s.body].WorldPoint(s.local);
            if (((planes_[i].shapeMask >> k) & 1) && Dot(planes_[i].n, c) - planes_[i].d < s.radius + params_.contactMargin) {
                near |= uint64_t(1) << k;
            }
        }
        if (near) {
            kept.push_back({planes_[i].n, planes_[i].d, planes_[i].pelvisMask & near, near});
        }
    }
    planes_.assign(1, {{0, 1, 0}, floorY_}); // the floor acts on every sphere
    auto add = [&](const ContactPlane& pl) {
        if (!MergePlane(planes_, pl, 64)) {
            ++planeOverflow_;
        }
    };
    for (const ContactPlane& pl : kept) {
        add(pl);
    }
    if (!world) {
        return;
    }
    auto cast = [&](V3 from, V3 dir, double reach, uint64_t mask, bool fromPelvis = false) -> double { // hit t, or -1
        double t = 0;
        V3 n;
        world->hitDynamic = false;
        if (!world->Raycast(from, dir, reach, &t, &n)) {
            return -1.0;
        }
        const bool dyn = world->hitDynamic;
        // Len >= 0.5 also rejects NaN (bad normals would fill the cap); a ghost's own hits aren't planes (floor only)
        if (Len(n) >= 0.5 && !(mask & ghost_)) {
            n = Norm(n);
            if (Dot(n, dir) > 0) {
                n = -n; // face the side the ray came from
            }
            V3 hit = from + dir * t;
            ContactPlane np{n, Dot(n, hit), fromPelvis ? mask : 0, mask};
            np.dynamic = dyn;
            add(np);
        }
        return t;
    };
    const V3 pelvis = bodies_[Pelvis].x;
    ++frame_;
    // overpressure_drag: while dragged, arms and legs touch the floor only. They are what catch in doorways and corridors, and
    // a hand a little into a wall hardly shows from above. Their rays aren't cast, and no wall plane acts on them.
    uint64_t limbs = 0;
    if (limbsFloorOnly_) {
        for (size_t k = 0; k < shapes_.size() && k < 64; ++k) {
            if (shapes_[k].body >= UpperArmL) limbs |= uint64_t(1) << k;
        }
    }
    for (size_t k = 0; k < shapes_.size(); ++k) {
        const ShapePoint& s = shapes_[k];
        const uint64_t bit = k < 64 ? uint64_t(1) << k : 0; // SolveContacts applies every plane to shapes past 64
        if (bit & limbs) continue;
        const Body& b = bodies_[s.body];
        V3 c = b.WorldPoint(s.local);
        V3 vel = b.v + Cross(b.omega, c - b.x);
        double travel = 2.0 * dt * Len(vel); // k·dt·|v| with k = 2 (paper sec. 3.5)
        double reach = s.radius + params_.contactMargin + travel;
        // 1. pelvis → sphere: geometry between body parts (a limb crossing a wall)
        V3 d = c - pelvis;
        double dist = Len(d);
        // fix F casts more rays per sphere: thin the long and slow ones (cost)
        if (dist > 1e-4 && ((k + frame_) % 2 == 0 || frame_ == 1)) {
            double t = cast(pelvis, d * (1.0 / dist), dist + reach, bit, true);
            bool blocked = t >= 0 && t < dist; // geometry strictly between pelvis and centre (same test as StartBehind)
            if (frame_ == 1 && blocked) {
                ghost_ |= bit; // starts behind geometry (the death clip clipped into it): floor only until it's back
            } else if (!blocked) {
                ghost_ &= ~bit;
            }
        }
        // 2. sphere → where it is going: walls beside a body (LOG 2026-11-25, fix attempt 2)
        double speed = Len(vel);
        if (speed > 0.2) { // a slow sphere keeps the planes it found while near them
            cast(c, vel * (1.0 / speed), reach, bit);
        }
        // 3. the surfaces right around it (DESIGN fix F): down and the four horizontal axes, every 3rd frame (cost)
        // (found planes are kept while near; the velocity ray covers fast motion). The down ray is skipped near floor
        // height, where it would only find the floor (plane 0 acts on every sphere anyway).
        if ((k + frame_) % 3 == 0) {
            if (c.y - floorY_ > reach + 0.05) {
                cast(c, {0, -1, 0}, reach, bit);
            }
            for (V3 axis : {V3{1, 0, 0}, V3{-1, 0, 0}, V3{0, 0, 1}, V3{0, 0, -1}}) {
                cast(c, axis, reach, bit);
            }
        }
    }
    for (size_t i = 1; i < planes_.size(); ++i) {
        planes_[i].shapeMask &= ~(ghost_ | limbs); // ghosts collide with the floor only (LOG F); so do dragged limbs
    }
    // A raised up-facing plane (furniture top) is infinite: it applies only to spheres with that surface straight below
    // them, or a body beside or sliding off a seat lies on air at seat height (LOG E). One down-ray per sphere.
    std::vector<double> below; // surface height straight below each sphere, NaN if none
    for (size_t i = 1; i < planes_.size(); ++i) {
        ContactPlane& pl = planes_[i];
        if (pl.n.y <= 0.7 || (pl.d - pl.n.x * pelvis.x - pl.n.z * pelvis.z) / pl.n.y <= floorY_ + 0.05) {
            continue; // not up-facing, or at floor height (no rays for floor patches)
        }
        if (below.empty()) {
            for (const ShapePoint& s : shapes_) {
                V3 top = bodies_[s.body].WorldPoint(s.local) + V3{0, s.radius, 0};
                double t = 0;
                V3 n;
                bool hit = world->Raycast(top, {0, -1, 0}, top.y - floorY_ + 0.05, &t, &n) && Len(n) >= 0.5 &&
                           std::fabs(n.y) > 0.7 * Len(n);
                below.push_back(hit ? top.y - t : std::nan(""));
            }
        }
        uint64_t mask = 0;
        for (size_t k = 0; k < shapes_.size() && k < 64; ++k) {
            V3 c = bodies_[shapes_[k].body].WorldPoint(shapes_[k].local);
            double y = (pl.d - pl.n.x * c.x - pl.n.z * c.z) / pl.n.y; // plane height at the sphere
            if (y <= floorY_ + 0.05 || std::fabs(below[k] - y) < 0.05) { // not raised, or really under this sphere
                mask |= uint64_t(1) << k;
            }
        }
        pl.shapeMask &= mask;
        if (pl.shapeMask == 0) {
            ++droppedPlanes_;
        }
    }
    // Opposed planes on ONE sphere that leave it no room (both faces of a thin wall a limb went through: the pelvis ray
    // finds one face, the limb's own ray the other) squeeze it every substep (LOG F). Keep the face the pelvis ray found
    // (the limb comes back to the body's side), else the one the centre is more in front of. The floor always stays.
    std::vector<V3> centres;
    std::vector<double> radii;
    for (const ShapePoint& sp : shapes_) {
        centres.push_back(bodies_[sp.body].WorldPoint(sp.local));
        radii.push_back(sp.radius);
    }
    opposedDrops_ += ResolveOpposedPlanes(planes_, centres, radii);
}

bool MergePlane(std::vector<ContactPlane>& planes, const ContactPlane& pl, size_t cap)
{
    for (ContactPlane& o : planes) {
        if (Dot(o.n, pl.n) > 0.99 && std::fabs(o.d - pl.d) < 0.02) {
            o.shapeMask |= pl.shapeMask; // the same surface, found by another sphere
            o.pelvisMask |= pl.pelvisMask;
            o.dynamic = o.dynamic && pl.dynamic; // a static surface found here too keeps it static (kept next frame)
            return true;
        }
    }
    if (planes.size() >= cap) {
        return false;
    }
    planes.push_back(pl);
    return true;
}

int ResolveOpposedPlanes(std::vector<ContactPlane>& planes, const std::vector<V3>& centres, const std::vector<double>& radii)
{
    int drops = 0;
    for (size_t k = 0; k < centres.size() && k < 64; ++k) {
        const uint64_t bit = uint64_t(1) << k;
        const V3 c = centres[k];
        const double r = radii[k];
        std::vector<size_t> act; // this sphere's planes (usually a handful)
        for (size_t i = 0; i < planes.size(); ++i) {
            if (planes[i].shapeMask & bit) act.push_back(i);
        }
        for (size_t ii = 0; ii < act.size(); ++ii) {
            for (size_t jj = ii + 1; jj < act.size(); ++jj) {
                const size_t i = act[ii], j = act[jj];
                ContactPlane& a = planes[i];
                ContactPlane& b = planes[j];
                if (!(a.shapeMask & bit) || !(b.shapeMask & bit) || Dot(a.n, b.n) > -0.9 || -(a.d + b.d) >= 2 * r) {
                    continue;
                }
                bool aP = a.pelvisMask & bit, bP = b.pelvisMask & bit;
                bool dropA = i != 0 && (aP != bP ? bP : Dot(a.n, c) - a.d < Dot(b.n, c) - b.d);
                (dropA ? a : b).shapeMask &= ~bit;
                ++drops;
            }
        }
    }
    return drops;
}

int Ragdoll::StartBehind(const World* world, int* firstSeg) const
{
    int n = 0;
    *firstSeg = -1;
    const V3 p = bodies_[Pelvis].x;
    for (const ShapePoint& s : shapes_) {
        V3 d = bodies_[s.body].WorldPoint(s.local) - p;
        double len = Len(d), t = 0;
        V3 nn;
        if (world && len > 1e-3 && world->Raycast(p, d * (1.0 / len), len, &t, &nn)) {
            ++n;
            if (*firstSeg < 0) *firstSeg = s.body;
        }
    }
    return n;
}

double Ragdoll::ResidualTone(Group g) const
{
    // DESIGN M8 slow fade, only on groups the M3a schedule tones (a shot leg and head shots stay limp)
    const double rEnd = std::max(params_.residualEnd, 1.0); // > 0.8: the fade starts after the M3a schedule
    if (zone_ == Zone::Cns || time_ >= rEnd || ToneAt(zone_, g, 0) <= 0) {
        return 0.0;
    }
    return params_.residualTone * std::min(1.0, (rEnd - time_) / (rEnd - 0.8));
}

double Ragdoll::Tone(Group g) const
{
    double base = ToneAt(zone_, g, time_);
    if (g != GArmL && g != GArmR) {
        return base;
    }
    if (fenceArm_ >= 0) { // DESIGN M9: both arms tense for the hold, then release smoothly over kFenceRelease
        const double x = std::clamp((time_ - fenceHold_) / kFenceRelease, 0.0, 1.0);
        return (1 - x) * (1 - x) * (1 + 2 * x); // smoothstep down: zero slope at both ends (a soft start, review)
    }
    if (clutchArm_ >= 0 && GroupOf(Seg(clutchArm_)) == g) { // DESIGN M4b: from 0.05 s, held to `hold`, 0 over hold..hold+0.5 s
        const double c = params_.clutchTone;
        // held past the M8 residual fade (+1 s), so the hand stays on the wound while the body still moves
        const double hold = params_.residualTone > 0 ? std::max(3.0, std::max(params_.residualEnd, 1.0) + 1.0) : 3.0;
        return time_ < 0.05 ? base : time_ <= hold ? c : std::max(0.0, c * (hold + 0.5 - time_) / 0.5);
    }
    switch (catch_) { // DESIGN M4a arm tone
    case 1: return reachOk_ ? params_.catchTone : base;
    case 2: return time_ - catchT0_ <= 0.15 ? 1.0 : std::max(0.0, 1.0 - (time_ - catchT0_ - 0.15) / 0.35);
    case 3: return std::max(0.0, releaseFrom_ * (1.0 - (time_ - catchT0_) / 0.3));
    case 4: return 0.0;
    default: return base;
    }
}

// CATCHFALL (DESIGN M4a): while falling forward/sideways, both arms reach for the floor ahead of the chest; on hand
// contact they brace, then relax. Ends at trunk contact or 1.2 s.
void Ragdoll::UpdateCatch()
{
    if (catch_ == 0) {
        return;
    }
    auto bottom = [&](Seg s) { // lowest point of a segment's capsule above the floor
        const Capsule& c = capsules_[s];
        const Body& b = bodies_[c.body];
        return std::min(b.WorldPoint(c.a).y, b.WorldPoint(c.b).y) - c.radius - floorY_;
    };
    const double now = time_;
    if (catch_ == 1) {
        double trunk = std::min({bottom(Chest), bottom(Head), bottom(Spine)});
        if (trunk < 0.02 || now > 1.2) {
            releaseFrom_ = params_.catchTone;
            catch_ = reachOk_ ? 3 : 0; // never reached (backward fall): arms stay on the M3a schedule
            catchT0_ = now;
            return;
        }
        double hand = std::min(ArmCatches(UpperArmL) ? bottom(ForearmL) : 1e9, ArmCatches(UpperArmR) ? bottom(ForearmR) : 1e9);
        if (reachOk_ && hand < 0.01) {
            catch_ = 2;
            catchT0_ = now;
            return;
        }
    }
    if ((catch_ == 2 && now - catchT0_ > 0.5) || (catch_ == 3 && now - catchT0_ > 0.3)) {
        catch_ = 4; // done after a reach: arms stay limp (no jump back to a stale reach target)
    }
    if (catch_ != 1) {
        return; // brace/release keep the last reach targets
    }
    const Body& chest = bodies_[Chest];
    if (!reachOk_) { // latch the fall direction once it's clear (a momentary slowdown doesn't cancel the reach)
        V3 fall{chest.v.x, 0, chest.v.z};
        V3 fwd = Rotate(chest.q, chestFwdLocal_);
        fwd.y = 0;
        if (Len(fall) > 0.2 && Len(fwd) > 1e-3 && Dot(Norm(fall), Norm(fwd)) > -0.3) {
            reachOk_ = true;
            fallDir_ = Norm(fall);
        } else {
            return;
        }
    }
    const V3 left = LeftDir();
    for (Seg ua : {UpperArmL, UpperArmR}) {
        if (!ArmCatches(ua)) {
            continue;
        }
        Seg fa = Seg(ua + 1);
        Joint& sh = joints_[ua - 1];
        Joint& el = joints_[fa - 1];
        const Body& U = bodies_[ua];
        // reach 45° forward-down along the fall, spread a little outward (DESIGN M4a)
        V3 d = fallDir_ + V3{0, -1, 0} + left * (ua == UpperArmL ? params_.catchSpread : -params_.catchSpread);
        V3 axis = Rotate(U.q, {0, 1, 0});
        Q want = FromTo(axis, Norm(d)) * U.q;
        sh.driveTarget = Conj(bodies_[sh.a].q) * want;
        el.driveTarget = Conj(U.q) * bodies_[fa].q; // hold the elbow as it is
    }
}

void Ragdoll::SetFence(int extendArm, double hold)
{
    if (!active_ || zone_ != Zone::Cns || (extendArm != UpperArmL && extendArm != UpperArmR) || hold <= 0) {
        return;
    }
    fenceArm_ = extendArm;
    fenceHold_ = hold;
}

V3 Ragdoll::ChestForward() const
{
    const Body& chest = bodies_[Chest];
    V3 up = Rotate(chest.q, {0, 1, 0}), fwd = Rotate(chest.q, chestFwdLocal_);
    fwd = fwd - up * Dot(fwd, up);
    return Len(fwd) > 1e-6 ? Norm(fwd) : fwd;
}

// NEUTRAL (DESIGN M13): relaxed pose targets for shoulders (direction in the chest frame, twist free) and elbows
// (40°). Returns false for joints M13 leaves alone or a degenerate chest frame.
bool Ragdoll::NeutralTarget(Joint& j) const
{
    const Seg s = Seg(j.b);
    const Body& A = bodies_[j.a];
    const Body& B = bodies_[j.b];
    if (s == UpperArmL || s == UpperArmR) {
        const V3 up = Rotate(bodies_[Chest].q, {0, 1, 0});
        const V3 fwd = ChestForward();
        if (Len(fwd) < 0.5) {
            return false;
        }
        const V3 left = Cross(up, fwd);
        const V3 d = Norm(up * -0.7 + fwd * 0.4 + (s == UpperArmL ? left : left * -1.0) * 0.6);
        j.driveTarget = Conj(A.q) * (FromTo(Rotate(B.q, {0, 1, 0}), d) * B.q);
        return true;
    }
    if (s != ForearmL && s != ForearmR) {
        return false; // knees: no measurable bend at a safe K, and they broke leg-hit reactions at K ≥ 3 (LOG M13)
    }
    // rotate B about the world hinge axis by (want − now), in the limits' own signed angle (flexion > 0)
    const double d = 40 * kDeg - HingeAngle(j, A.q, B.q);
    j.driveTarget = Conj(A.q) * (AxisAngle(Rotate(A.q, j.axisA), d) * B.q);
    return true;
}

// FENCE (DESIGN M9, RESEARCH §10): one arm points forward from the chest with the elbow straight, the other hangs bent
// at the elbow (~110°). Targets follow the chest every step, so the pose rides the fall. During the release the arms
// hold whatever pose they are in while the tone fades, so they sink under their own weight (no active push).
void Ragdoll::UpdateFence()
{
    if (fenceArm_ < 0 || time_ > fenceHold_ + kFenceRelease) {
        return;
    }
    const Body& chest = bodies_[Chest];
    const V3 up = Rotate(chest.q, {0, 1, 0});
    const V3 fwd = ChestForward();
    if (Len(fwd) < 0.5) {
        return; // chest edge-on to its forward (rare, momentary): keep the previous step's targets
    }
    const V3 left = Cross(up, fwd); // +X = the character's left (model space: Y up, Z forward)
    for (Seg ua : {UpperArmL, UpperArmR}) {
        const Seg fa = Seg(ua + 1);
        const V3 side = ua == UpperArmL ? left : left * -1.0;
        Joint& sh = joints_[ua - 1];
        Joint& el = joints_[fa - 1];
        const Body& U = bodies_[ua];
        const Body& F = bodies_[fa];
        if (time_ > fenceHold_) { // release: hold the current pose; the fading tone lets gravity lower the arms (kFenceRelease)
            sh.driveTarget = Conj(bodies_[sh.a].q) * U.q;
            el.driveTarget = Conj(U.q) * F.q;
            continue;
        }
        const bool extend = ua == fenceArm_;
        const V3 d = extend ? fwd + up * 0.15 + side * 0.15 : up * -0.7 + fwd * 0.5 + side * 0.3;
        const double flex = extend ? 0.1 : 1.9; // rad
        const Q want = FromTo(Rotate(U.q, {0, 1, 0}), Norm(d)) * U.q;
        sh.driveTarget = Conj(bodies_[sh.a].q) * want;
        const double cur = std::acos(std::clamp(Dot(Rotate(U.q, {0, 1, 0}), Rotate(F.q, {0, 1, 0})), -1.0, 1.0));
        el.driveTarget = AxisAngle(el.axisA, flex - cur) * (Conj(U.q) * F.q);
    }
}

// CLUTCH (DESIGN M4b): analytic 2-bone IK pulls the hand to the wound; the elbow stays on its hinge.
void Ragdoll::UpdateClutch()
{
    if (clutchArm_ < 0) {
        return;
    }
    const Seg ua = Seg(clutchArm_), fa = Seg(clutchArm_ + 1);
    Joint& sh = joints_[ua - 1];
    Joint& el = joints_[fa - 1];
    const Body& U = bodies_[ua];
    const Body& F = bodies_[fa];
    const V3 S = U.WorldPoint(capsules_[ua].a);
    const V3 E = F.WorldPoint(capsules_[fa].a);
    const V3 T = bodies_[woundSeg_].WorldPoint(woundLocal_);
    const double L1 = Len(capsules_[ua].b - capsules_[ua].a), L2 = Len(capsules_[fa].b - capsules_[fa].a);
    V3 st = T - S;
    double d = Len(st);
    if (d < 1e-4) {
        return;
    }
    const V3 t = st * (1.0 / d);
    d = std::clamp(d, std::fabs(L1 - L2) + 1e-3, L1 + L2 - 1e-3);
    // bend plane normal: the current hinge axis, made ⟂ to the shoulder→target line
    V3 n = Rotate(U.q, el.axisA);
    n = n - t * Dot(n, t);
    if (Len(n) < 1e-3) {
        n = Cross(t, E - S);
        if (Len(n) < 1e-3) {
            return;
        }
    }
    n = Norm(n);
    const double flex = 3.14159265358979323846 - std::acos(std::clamp((L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2), -1.0, 1.0));
    const double atShoulder = std::acos(std::clamp((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1.0, 1.0));
    const V3 u = Rotate(AxisAngle(n, -atShoulder), t); // the elbow sits opposite the flexion side
    Q wantU = FromTo(Rotate(U.q, {0, 1, 0}), u) * U.q;
    V3 h = Rotate(wantU, el.axisA); // twist about the upper arm so the hinge axis is n
    h = h - u * Dot(h, u);
    if (Len(h) > 1e-3) { // h ≈ -n: turn about u itself (FromTo's fallback axis would swing the arm off the IK)
        h = Norm(h);
        wantU = (Dot(h, n) < -0.999 ? AxisAngle(u, 3.14159265358979323846) : FromTo(h, n)) * wantU;
    }
    sh.driveTarget = Conj(bodies_[sh.a].q) * wantU;
    const double cur = std::acos(std::clamp(Dot(Rotate(U.q, {0, 1, 0}), Rotate(F.q, {0, 1, 0})), -1.0, 1.0));
    el.driveTarget = AxisAngle(el.axisA, flex - cur) * (Conj(U.q) * F.q);
}

double Ragdoll::ClutchDist() const
{
    if (clutchArm_ < 0) {
        return -1;
    }
    const Seg fa = Seg(clutchArm_ + 1);
    return Len(bodies_[fa].WorldPoint(capsules_[fa].b) - bodies_[woundSeg_].WorldPoint(woundLocal_));
}

Zone PickZone(double u, const ZoneWeights& w, V3 push, V3 left)
{
    double sum = w.cns + w.torso + w.legs;
    if (sum <= 0) {
        return Zone::None;
    }
    u *= sum;
    if (u < w.cns) {
        return Zone::Cns;
    }
    if (u < w.cns + w.torso) {
        return Zone::Torso;
    }
    return Dot(push, left) < 0 ? Zone::LegL : Zone::LegR; // pushed rightward = shot from the left
}

double ToneAt(Zone zone, Group g, double t)
{
    auto ramp = [&](double v0, double t0, double t1) { // v0 until t0, linear to 0 at t1
        return t <= t0 ? v0 : t >= t1 ? 0.0 : v0 * (t1 - t) / (t1 - t0);
    };
    auto fold = [&](Group gg) {
        switch (gg) {
        case GLegL: case GLegR: return ramp(1.0, 0.3, 0.8);
        case GTrunk: case GHead: return ramp(0.5, 0.0, 0.8);
        default: return ramp(0.2, 0.0, 0.8);
        }
    };
    switch (zone) {
    case Zone::Cns: return ramp(1.0, 0.0, 0.03);
    case Zone::Torso: return fold(g);
    case Zone::LegL: return g == GLegL ? 0.0 : fold(g);
    case Zone::LegR: return g == GLegR ? 0.0 : fold(g);
    default: return 0.0;
    }
}

V3 Ragdoll::LeftDir() const
{
    if (!active_) {
        return {1, 0, 0};
    }
    V3 l = bodies_[ThighL].WorldPoint(joints_[ThighL - 1].rb) - bodies_[ThighR].WorldPoint(joints_[ThighR - 1].rb);
    l.y = 0;
    return Len(l) > 1e-6 ? Norm(l) : V3{1, 0, 0};
}

void Ragdoll::SetHit(Zone zone, V3 push, double severity, bool clutch)
{
    if (!active_) {
        return;
    }
    zone_ = zone;
    clutchArm_ = -1;
    for (Seg f : {ForearmL, ForearmR}) { // the hands back (a reused ragdoll or a later SetHit; the clutch shortens one)
        selfCaps_[f].b = capsules_[f].b * (1 + params_.handFrac) - capsules_[f].a * params_.handFrac;
    }
    fenceArm_ = -1; // DESIGN M9: a reused Ragdoll or a later SetHit starts without the fence
    if (clutch && zone != Zone::None && zone != Zone::Cns) { // DESIGN M4b wound point (the game gives no hit position)
        bool leftSide = zone == Zone::LegL || (zone == Zone::Torso && Dot(push, LeftDir()) < 0); // shot from the left
        woundSeg_ = zone == Zone::Torso ? Spine : zone == Zone::LegL ? ThighL : ThighR;
        clutchArm_ = leftSide ? UpperArmL : UpperArmR;
        selfCaps_[clutchArm_ + 1].b = capsules_[clutchArm_ + 1].b; // the clutching hand rests on the wound (LOG hands)
        const Capsule& c = capsules_[woundSeg_];
        V3 fwd = InvRotate(bindQ_[woundSeg_], {0, 0, 1}), left = InvRotate(bindQ_[woundSeg_], {1, 0, 0});
        // torso: mid belly; leg: top of the thigh (mid-thigh is out of reach, 0.70 m vs 0.54, LOG M4b)
        woundLocal_ = (zone == Zone::Torso ? (c.a + c.b) * 0.5 : c.a + (c.b - c.a) * 0.15) + fwd * (c.radius + 0.05);
        if (zone == Zone::Torso) {
            woundLocal_ += left * (leftSide ? 0.08 : -0.08);
        }
    }
    if (zone == Zone::Cns) {
        catch_ = 0; // limp: no protective reaction (DESIGN M4a)
    }
    Seg hit = zone == Zone::Cns ? Head : zone == Zone::Torso ? Chest : zone == Zone::LegL ? ThighL : ThighR;
    if (zone != Zone::None) {
        bodies_[hit].v += push * (params_.hitImpulse * std::clamp(severity, 0.0, 1.0));
    }
}

V3 BlastVelocity(V3 away, double force, bool explosive, double gain)
{
    if (!std::isfinite(force) || !std::isfinite(gain)) {
        return {}; // decoded from the network: no NaN into every body
    }
    // cap after the slider: one ceiling for every setting (the harness blast_* scenarios cover up to 4.5 m/s)
    double v = std::min(std::clamp(force, 0.0, 100.0) * 0.025 * (explosive ? 1.6 : 1.0) * std::max(gain, 0.0), 4.5);
    V3 h{away.x, 0, away.z};
    double len = Len(h);
    V3 dir = len > 1e-3 ? h * (1 / len) : V3{}; // overhead: no horizontal direction, lift only
    return dir * v + V3{0, 0.3 * v, 0};
}

void Ragdoll::AddBlast(V3 v, const double u[4])
{
    if (!active_) {
        return;
    }
    // DESIGN M12: upper body faster, legs lag (feet planted), normalised so the COM velocity stays v (M11 tuning)
    static constexpr double kW[kSegCount] = {1.0, 1.1, 1.2, 1.25, 1.2, 1.25, 1.2, 1.25, 0.7, 0.4, 0.7, 0.4};
    V3 h{v.x, 0, v.z};
    double sp = Len(h);
    bool shaped = sp > 1e-3; // overhead or none: uniform (M11)
    double mw = 0, m = 0;
    for (int s = 0; s < kSegCount; ++s) {
        double ms = bodies_[s].invMass > 0 ? 1 / bodies_[s].invMass : 0;
        mw += ms * kW[s], m += ms;
    }
    double norm = mw > 0 ? m / mw : 1;
    // arms: tip thrown away from the blast; thighs: swing towards it. ~1.5 rad/s per m/s, each limb random 0.6-1.4
    V3 axis = shaped ? Cross(V3{0, -1, 0}, h * (1 / sp)) : V3{};
    const int limb[4] = {UpperArmL, UpperArmR, ThighL, ThighR};
    for (int s = 0; s < kSegCount; ++s) {
        bodies_[s].v += shaped ? v * (kW[s] * norm) : v;
    }
    for (int k = 0; shaped && k < 4; ++k) {
        double r = 0.6 + 0.8 * std::clamp(std::isfinite(u[k]) ? u[k] : 0.5, 0.0, 1.0);
        bodies_[limb[k]].omega += axis * ((k < 2 ? 1.5 : -1.0) * sp * r);
    }
}

bool Ragdoll::CheckBlowUp()
{
    for (int s = 0; s < kSegCount; ++s) {
        const Body& b = bodies_[s];
        double sum = b.x.x + b.x.y + b.x.z + b.q.x + b.q.y + b.q.z + b.q.w + b.v.x + b.v.y + b.v.z + b.omega.x +
                     b.omega.y + b.omega.z;
        double lin = Len(b.v), ang = Len(b.omega), stretch = Len(b.x - bodies_[Pelvis].x);
        const char* why = !std::isfinite(sum)              ? "nan"
                          : lin > params_.blowUpLinear     ? "linear"
                          : ang > params_.blowUpAngular    ? "angular"
                          : stretch > 3.0                  ? "stretch"
                                                           : nullptr;
        if (why) {
            failReason_ = why;
            failSeg_ = s;
            failValue_ = why[0] == 'l' ? lin : why[0] == 'a' ? ang : why[0] == 's' ? stretch : 0;
            return true;
        }
    }
    return false;
}

void Ragdoll::Step(double dt, const World* world, const std::vector<StaticCapsule>* others)
{
    if (!active_ || asleep_ || failed_ || dt <= 0) {
        return;
    }
    dt = std::min(dt, 0.05); // hitches: clamp (DESIGN §2)
    time_ += dt;
    for (Joint& j : joints_) { // DESIGN M13: the neutral target lasts one step; reactions see the death pose
        if (!j.driveDamped) {
            j.driveTarget = j.restTarget;
        }
    }
    UpdateCatch();
    UpdateClutch();
    UpdateFence();
    const double kScale = std::pow(params_.massKg / 80.0, 4.0 / 3.0);
    bool toned = false;
    for (Joint& j : joints_) { // joint above segment j.b takes that segment's group
        const double active = Tone(GroupOf(Seg(j.b)));
        const double tone = DriveTone(GroupOf(Seg(j.b)));
        j.driveStiffness = tone * params_.toneK[GroupOf(Seg(j.b))] * kScale;
        j.driveDamped = true;
        if (tone <= 0 && params_.neutralK > 0 && NeutralTarget(j)) { // DESIGN M13: passive pull, the weakest drive
            j.driveStiffness = params_.neutralK * kScale;
            j.driveDamped = false; // PD damping ∝ √(k·w) froze light limbs (LOG M13)
        }
        // DESIGN M8: the end-range zone acts unless a reaction (catch, clutch, M3a schedule) drives the limb; the
        // residual tone is passive-like and keeps it (review: else the zone was off for ~3 s of every torso death)
        j.softMargin = active > 0 || j.softCompliance < 0 ? 0 : params_.softMarginDeg * kDeg;
        toned = toned || (tone > 0 && (clutchArm_ < 0 || GroupOf(Seg(j.b)) != GroupOf(Seg(clutchArm_)))); // M4b: may sleep holding
    }
    CollectPlanes(world, dt);
    static const std::vector<StaticCapsule> kNone;
    SolverParams sp = params_.solver; // settle ramp (RagdollParams::settleRamp)
    const double rampFrom = std::max(params_.maxSimTime - params_.settleRamp, 0.5 * params_.maxSimTime);
    const double rampLen = params_.maxSimTime - rampFrom;
    if (!toned && params_.settleRamp > 0 && rampLen > 0 && time_ > rampFrom) {
        const double extra = params_.settleDamping * std::min(1.0, (time_ - rampFrom) / rampLen);
        sp.linearDamping += 0.3 * extra; // light: a late fall must not look like slow motion (review)
        sp.angularDamping += extra;
    }
    // self-collision with the hands (selfCaps_); other ragdolls with the wrist-ended capsules_, as they see us
    Grip grip; // overpressure_drag
    if (held_) {
        if (holdFirst_) {
            holdPrev_ = bodies_[Chest].WorldPoint(capsules_[Chest].b);
            holdFirst_ = false;
        }
        grip.body = Chest;
        grip.local = capsules_[Chest].b; // the neck end of the chest
        grip.from = holdPrev_;
        grip.to = holdTarget_;
        grip.compliance = holdCompliance_;
        holdPrev_ = holdTarget_;
    }
    saved_ = bodies_; // overpressure_drag: to undo a blow-up
    StepFrame(bodies_, joints_, shapes_, planes_, sp, dt, selfCaps_, selfPairs_, others ? *others : kNone, &capsules_,
              held_ ? &grip : nullptr);
    for (Body& b : bodies_) { // spin cap instead of failing (DESIGN §7); NaN fails the Len test and stays for the check
        double w = Len(b.omega);
        if (w > params_.maxSpin) {
            b.omega = b.omega * (params_.maxSpin / w);
            ++spinClamps_;
        }
    }
    recoverLoad_ = std::max(0.0, recoverLoad_ - dt);
    if (CheckBlowUp()) {
        // overpressure_drag: go back to the frame before, at rest, without the planes that squeezed it; fail only if it keeps
        // happening (more than ~8 in a burst)
        recoverLoad_ += 1.0;
        if (recoverLoad_ > 8.0 || saved_.size() != bodies_.size()) {
            failed_ = true;
            return;
        }
        bodies_ = saved_;
        for (Body& b : bodies_) {
            b.v = {};
            b.omega = {};
        }
        planes_.resize(1);
        ++recoveries_;
        return;
    }
    if (held_) { // overpressure_drag: never sleeps, times out or reaches the settle ramp while held
        calmTime_ = 0;
        time_ = std::min(time_, 2.0);
        return;
    }
    calmTime_ = !toned && KineticEnergy() / params_.massKg < params_.sleepEnergyPerKg ? calmTime_ + dt : 0;
    if (calmTime_ >= params_.sleepTime || time_ >= params_.maxSimTime) {
        timedOut_ = calmTime_ < params_.sleepTime;
        asleep_ = true;
    }
}

void Ragdoll::Hold(V3 target, double compliance)
{
    if (!held_) {
        holdFirst_ = true;
    }
    held_ = true;
    asleep_ = false;
    timedOut_ = false;
    holdTarget_ = target;
    holdCompliance_ = compliance;
}

void Ragdoll::Release()
{
    held_ = false;
    calmTime_ = 0;
    time_ = std::max(0.0, params_.maxSimTime - 4.0); // ~1 s free, then the settle ramp, asleep by maxSimTime
}

void Ragdoll::BoneWorld(Mat34* out, bool* driven) const
{
    for (int i = 0; i < boneCount_; ++i) {
        driven[i] = false;
    }
    if (!active_) {
        return;
    }
    Mat34 body[kSegCount];
    for (int s = 0; s < kSegCount; ++s) {
        body[s] = ToMat(bodies_[s].q, bodies_[s].x);
    }
    for (const Driven& d : driven_) {
        out[d.bone] = Mul(body[d.seg], d.offset);
        driven[d.bone] = true;
    }
}

double Ragdoll::MaxJointError() const
{
    double e = 0;
    for (const Joint& j : joints_) {
        e = std::max(e, JointError(bodies_, j));
    }
    return e;
}

double Ragdoll::MaxLimitViolation(int* worstJoint) const
{
    double e = 0;
    for (const Joint& j : joints_) {
        double v = LimitViolation(bodies_, j);
        if (v > e) {
            e = v;
            if (worstJoint) {
                *worstJoint = j.b;
            }
        }
    }
    return e;
}

double Ragdoll::MaxSelfPenetration(int* worstPair) const
{
    double e = 0;
    for (size_t i = 0; i < selfPairs_.size(); ++i) {
        double d = CapsulePenetration(bodies_, selfCaps_[selfPairs_[i].i], selfCaps_[selfPairs_[i].j]);
        if (d > e) {
            e = d;
            if (worstPair) {
                *worstPair = int(i);
            }
        }
    }
    return e;
}

int Ragdoll::JointsNearStop(double margin, long long* perSeg) const
{
    int n = 0;
    for (const Joint& j : joints_) {
        bool near = NearStop(bodies_, j, margin) > 0;
        n += near;
        if (perSeg && near) {
            ++perSeg[j.b];
        }
    }
    return n;
}

double Ragdoll::MaxSoftLimitExcess(int* worstSeg) const
{
    double e = 0;
    for (const Joint& j : joints_) {
        double v = SoftLimitExcess(bodies_, j);
        if (v > e) {
            e = v;
            if (worstSeg) {
                *worstSeg = j.b;
            }
        }
    }
    return e;
}

void Ragdoll::AppendWorldCapsules(std::vector<StaticCapsule>& out) const
{
    if (!active_) {
        return;
    }
    for (const Capsule& c : capsules_) {
        const Body& b = bodies_[c.body];
        out.push_back({b.WorldPoint(c.a), b.WorldPoint(c.b), c.radius});
    }
}

double Ragdoll::MaxObstaclePenetration(const std::vector<StaticCapsule>& obs) const
{
    double e = 0;
    for (const Capsule& c : capsules_) {
        const Body& b = bodies_[c.body];
        for (const StaticCapsule& o : obs) {
            V3 c1, c2;
            ClosestSegmentPoints(b.WorldPoint(c.a), b.WorldPoint(c.b), o.a, o.b, &c1, &c2);
            e = std::max(e, c.radius + o.radius - Len(c2 - c1));
        }
    }
    return e;
}

int Ragdoll::CapsulesTouching(const std::vector<StaticCapsule>& obs, double gap) const
{
    int n = 0;
    for (const Capsule& c : capsules_) {
        const Body& b = bodies_[c.body];
        for (const StaticCapsule& o : obs) {
            V3 c1, c2;
            ClosestSegmentPoints(b.WorldPoint(c.a), b.WorldPoint(c.b), o.a, o.b, &c1, &c2);
            if (Len(c2 - c1) - c.radius - o.radius < gap) {
                ++n;
                break;
            }
        }
    }
    return n;
}

double Ragdoll::LowestContactHeight(double floorY) const
{
    double lo = 1e9;
    for (const ShapePoint& s : shapes_) {
        lo = std::min(lo, bodies_[s.body].WorldPoint(s.local).y - s.radius - floorY);
    }
    return lo;
}

} // namespace rd
