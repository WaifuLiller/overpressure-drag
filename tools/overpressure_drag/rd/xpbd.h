// XPBD rigid-body solver (Müller et al. 2020, "Detailed Rigid Body Simulation with Extended Position Based
// Dynamics"; formulas and equation numbers in docs/RESEARCH.md §9). Double precision (paper sec. 5).
// No game headers. Y is up.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

namespace rd {

struct V3 {
    double x = 0, y = 0, z = 0;
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator-(V3 a) { return {-a.x, -a.y, -a.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline V3 operator*(double s, V3 a) { return a * s; }
inline V3& operator+=(V3& a, V3 b) { return a = a + b; }
inline V3& operator-=(V3& a, V3 b) { return a = a - b; }
inline double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(V3 a) { return std::sqrt(Dot(a, a)); }
inline V3 Norm(V3 a)
{
    double l = Len(a);
    return l > 1e-12 ? a * (1.0 / l) : V3{};
}

struct Q {
    double x = 0, y = 0, z = 0, w = 1;
};
inline Q operator*(Q a, Q b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline Q Conj(Q a) { return {-a.x, -a.y, -a.z, a.w}; }
inline Q Normalize(Q a)
{
    double l = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
    return l > 1e-12 ? Q{a.x / l, a.y / l, a.z / l, a.w / l} : Q{};
}
inline V3 Rotate(Q q, V3 v)
{
    V3 u{q.x, q.y, q.z};
    V3 t = 2.0 * Cross(u, v);
    return v + q.w * t + Cross(u, t);
}
inline V3 InvRotate(Q q, V3 v) { return Rotate(Conj(q), v); }
inline Q AxisAngle(V3 axis, double angle)
{
    V3 a = Norm(axis) * std::sin(angle * 0.5);
    return {a.x, a.y, a.z, std::cos(angle * 0.5)};
}
// q += ½ [v, 0] q (the first-order update used throughout the paper), then normalize
inline Q AddRotation(Q q, V3 v)
{
    Q d = Q{v.x, v.y, v.z, 0} * q;
    return Normalize({q.x + 0.5 * d.x, q.y + 0.5 * d.y, q.z + 0.5 * d.z, q.w + 0.5 * d.w});
}

struct Body {
    V3 x, v, omega; // COM position, linear and angular velocity (world)
    Q q;            // body frame -> world
    double invMass = 0;
    V3 invInertia;  // diagonal, body frame (0 = static about that axis)
    V3 xPrev;
    Q qPrev;

    V3 InvI(V3 worldVec) const // I⁻¹ applied to a world vector, via the rest frame (sec. 3.3.2)
    {
        V3 l = InvRotate(q, worldVec);
        return Rotate(q, {l.x * invInertia.x, l.y * invInertia.y, l.z * invInertia.z});
    }
    V3 I(V3 worldVec) const
    {
        V3 l = InvRotate(q, worldVec);
        auto inv = [](double s) { return s > 0 ? 1.0 / s : 0.0; };
        return Rotate(q, {l.x * inv(invInertia.x), l.y * inv(invInertia.y), l.z * inv(invInertia.z)});
    }
    V3 WorldPoint(V3 local) const { return x + Rotate(q, local); }
};

// Generalized inverse mass for a correction along unit n at world offset r from the COM (eq. 2-3).
inline double GenInvMass(const Body& b, V3 r, V3 n)
{
    V3 rn = Cross(r, n);
    return b.invMass + Dot(rn, b.InvI(rn));
}

// Positional correction: move point (a + ra) towards (b + rb) along `corr` (= target - current for body a).
// Tutorial sign convention (RESEARCH §9.2 caveat): reduces the error. b may be null (static world).
// alpha: compliance (m/N); h: substep. Returns the applied impulse magnitude λ (>= 0 shrinks the error).
double ApplyPositional(Body* a, V3 ra, Body* b, V3 rb, V3 corr, double alpha, double h);

// Angular correction: rotate a by rotation vector `corr` (and b by -corr), weighted (eq. 11-16).
double ApplyAngular(Body* a, Body* b, V3 corr, double alpha, double h);

// Algorithm 3: limit the angle between n1 and n2 about axis n to [lo, hi]; corrects body a/b.
// allowance: violation left in place (SS eq. 10 analogue: overlap present at the substep start goes gradually, LOG A2a)
void LimitAngle(Body* a, Body* b, V3 n, V3 n1, V3 n2, double lo, double hi, double alpha, double h, double allowance = 0);

struct Joint {
    enum Type { Ball, Hinge } type = Ball;
    int a = -1, b = -1;   // parent, child (indices into the body array)
    V3 ra, rb;            // anchor in each body frame
    V3 axisA, axisB;      // ball: cone axis (parent frame) / child segment axis; hinge: hinge axis in each frame
    V3 refA, refB;        // ball: twist reference ⟂ axis; hinge: zero-angle direction ⟂ axis in each frame
    double swingMax = 0;  // ball (rad)
    double twistMin = 0, twistMax = 0; // ball (rad)
    double hingeMin = 0, hingeMax = 0; // hinge (rad)
    double limitCompliance = 0;
    // ball: SOFT elliptical swing limit on top of the hard cone (DESIGN M3a-B). The child axis is pulled back when it
    // leans from ellipseAxisA by more than fwdMax/backMax towards ±fwdA or outMax/inMax towards ±outA (parent frame,
    // ⟂ ellipseAxisA), on an ellipse between; compliance ellipseCompliance (0 = rigid).
    bool ellipse = false;
    V3 ellipseAxisA, fwdA, outA;
    double ellipseCompliance = 0; // < 0: off (geometry kept for measuring)
    // DESIGN M8: ball joints: soft end-range zone softMargin (rad) inside the hard swing/twist stops, compliance
    // softCompliance (< 0 = off). A piecewise-linear stand-in for the exponential passive moment (RESEARCH §10).
    double softMargin = 0, softCompliance = -1;
    double fwdMax = 0, backMax = 0, outMax = 0, inMax = 0; // rad
    // drive (DESIGN M3a): pull the relative rotation conj(qa)·qb towards driveTarget with stiffness driveStiffness
    // (N·m/rad, compliance = 1/k); 0 = off
    Q driveTarget;
    Q restTarget;         // the owner's default drive target (ragdoll: the death pose, DESIGN M13)
    double driveStiffness = 0;
    bool driveDamped = true; // PD damping with the drive (DESIGN M3a); false for the weak M13 neutral spring
};

struct ContactPlane {   // static half-space: Dot(n, p) >= d is outside
    V3 n;
    double d = 0;
    uint64_t pelvisMask = 0; // spheres whose pelvis→sphere ray found it (collision only, DESIGN fix F)
    uint64_t shapeMask = ~uint64_t(0); // bit i: applies to shapes[i] (raised furniture tops: only spheres above them, LOG E)
    bool dynamic = false; // from a moving physics object: found again each frame, never kept (LOG "Moving objects")
};

struct ShapePoint {     // capsule end sphere on a body, for contacts
    int body = -1;
    V3 local;           // sphere centre, body frame
    double radius = 0;
    double friction = 1; // scale on the static friction (0 = no static stick, dynamic friction still applies: the head, DESIGN M14)
};

struct SolverParams {
    // Fixed substep length, so stability does not depend on frame rate (LOG: reviewer fix 1). 1/(60·32) s = the
    // 32-per-frame-at-60-fps tuning from the harness sweep (worst limit 1.4°, ~0.08 ms/ragdoll/frame at 60 fps).
    double substepDt = 1.0 / (60 * 32);
    int maxSubsteps = 96; // bounds cost: 50 ms clamp / substepDt
    V3 gravity{0, -9.81, 0};
    double staticFriction = 0.8, dynamicFriction = 0.6;
    double linearDamping = 0.1, angularDamping = 0.5;     // body velocity damping, 1/s
    double jointAngularDamping = 4.0;                      // eq. 32 relative-ω damping, 1/s
    double driveDampingRatio = 1.0;                        // ζ of the joint drives (PD), DESIGN M3a
    double maxLimitCorrectionSpeed = 60; // rad/s: a limit violation present at a substep start shrinks at most this fast
                                         // (SS eq. 10 analogue; sweep LOG A2a: 60 is the lowest passing all runs; 0 = off)
    double maxDepenetrationSpeed = 1.0; // m/s: overlap already present is resolved at most this fast (SS eq. 10)
    bool gyroscopic = true;             // ω × (Iω) in the integration (Alg. 2)
};

// Self-collision (DESIGN M2b): one capsule per body, segment a-b in the body frame.
struct Capsule {
    int body = -1;
    V3 a, b;
    double radius = 0;
};
struct StaticCapsule { // another ragdoll's capsule, world space, fixed for this frame (DESIGN M2c)
    V3 a, b;
    double radius = 0;
};
struct CapsulePair {
    int i, j; // indices into the capsule list
};
// Closest points between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9).
void ClosestSegmentPoints(V3 p1, V3 q1, V3 p2, V3 q2, V3* c1, V3* c2);
double CapsulePenetration(const std::vector<Body>& bodies, const Capsule& A, const Capsule& B); // > 0 = overlap (m)

// One frame: Algorithm 2 with Gauss-Seidel position solve (joints, then contacts) and the sec. 3.6 velocity pass.
// planes are static for the frame (collected once per frame, sec. 3.5).
// overpressure_drag: a hand holding one point of a body (local, body frame) and moving it from `from` to `to` over the frame
// (linear per substep), with compliance (m/N; 0 = rigid).
struct Grip {
    int body = -1;
    V3 local, from, to;
    double compliance = 0;
};
void StepFrame(std::vector<Body>& bodies, const std::vector<Joint>& joints, const std::vector<ShapePoint>& shapes,
               const std::vector<ContactPlane>& planes, const SolverParams& p, double dt,
               const std::vector<Capsule>& capsules = {}, const std::vector<CapsulePair>& selfPairs = {},
               const std::vector<StaticCapsule>& obstacles = {},
               const std::vector<Capsule>* obstacleCapsules = nullptr, // vs obstacles (default: capsules)
               const Grip* grip = nullptr);                             // overpressure_drag

// Diagnostics
double HingeAngle(const Joint& j, Q qa, Q qb); // rad, the angle the hinge limits use (flexion > 0)
double SoftLimitExcess(const std::vector<Body>& bodies, const Joint& j); // rad past the ellipse or the M8 zone (0 = inside/none)
double NearStop(const std::vector<Body>& bodies, const Joint& j, double margin); // rad into the band `margin` inside the hard stops
double JointError(const std::vector<Body>& bodies, const Joint& j); // anchor separation (m)
double KineticEnergy(const std::vector<Body>& bodies);
double LimitViolation(const std::vector<Body>& bodies, const Joint& j); // rad beyond the joint's limits (0 = inside)

} // namespace rd
