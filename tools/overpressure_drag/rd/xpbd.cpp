#include "xpbd.h"

#include <algorithm>

namespace rd {

namespace {
constexpr double kPi = 3.14159265358979323846;
double SignedAngle(V3 n, V3 n1, V3 n2) // Algorithm 3's angle of n2 relative to n1 about n
{
    double phi = std::asin(std::clamp(Dot(Cross(n1, n2), n), -1.0, 1.0));
    if (Dot(n1, n2) < 0) {
        phi = kPi - phi;
    }
    return phi > kPi ? phi - 2 * kPi : phi < -kPi ? phi + 2 * kPi : phi;
}
double Outside(double v, double lo, double hi) { return v < lo ? lo - v : v > hi ? v - hi : 0; }
}

double ApplyPositional(Body* a, V3 ra, Body* b, V3 rb, V3 corr, double alpha, double h)
{
    double c = Len(corr);
    if (c < 1e-12) {
        return 0;
    }
    V3 n = corr * (1.0 / c);
    double w = (a ? GenInvMass(*a, ra, n) : 0) + (b ? GenInvMass(*b, rb, n) : 0);
    double denom = w + alpha / (h * h);
    if (denom <= 0) {
        return 0;
    }
    double lambda = c / denom; // eq. 4 with λ = 0 at the start (one iteration per substep)
    V3 p = n * lambda;
    if (a) {
        a->x += p * a->invMass;                        // eq. 6
        a->q = AddRotation(a->q, a->InvI(Cross(ra, p))); // eq. 8
    }
    if (b) {
        b->x -= p * b->invMass;                          // eq. 7
        b->q = AddRotation(b->q, -b->InvI(Cross(rb, p))); // eq. 9
    }
    return lambda;
}

double ApplyAngular(Body* a, Body* b, V3 corr, double alpha, double h)
{
    double theta = Len(corr);
    if (theta < 1e-12) {
        return 0;
    }
    V3 n = corr * (1.0 / theta);
    double w = (a ? Dot(n, a->InvI(n)) : 0) + (b ? Dot(n, b->InvI(n)) : 0); // eq. 11-12
    double denom = w + alpha / (h * h);
    if (denom <= 0) {
        return 0;
    }
    double lambda = theta / denom; // eq. 13
    V3 p = n * lambda;
    if (a) {
        a->q = AddRotation(a->q, a->InvI(p)); // eq. 15
    }
    if (b) {
        b->q = AddRotation(b->q, -b->InvI(p)); // eq. 16
    }
    return lambda;
}

void LimitAngle(Body* a, Body* b, V3 n, V3 n1, V3 n2, double lo, double hi, double alpha, double h, double allowance)
{
    // Algorithm 3
    double phi = std::asin(std::clamp(Dot(Cross(n1, n2), n), -1.0, 1.0));
    if (Dot(n1, n2) < 0) {
        phi = kPi - phi;
    }
    if (phi > kPi) {
        phi -= 2 * kPi;
    }
    if (phi < -kPi) {
        phi += 2 * kPi;
    }
    if (phi >= lo - allowance && phi <= hi + allowance) {
        return;
    }
    double target = std::clamp(phi, lo - allowance, hi + allowance);
    V3 n1r = Rotate(AxisAngle(n, target), n1);
    // rotating a by n1r×n2 moves n1r towards n2; b gets the opposite (RESEARCH §9.2 sign caveat; unit-tested)
    ApplyAngular(a, b, Cross(n1r, n2), alpha, h);
}

namespace {

// Elliptical swing (DESIGN M3a-B): lean θ of a2 from a1, and the largest allowed θ in that lean direction
double EllipseLimit(const Joint& j, Q qa, V3 a1, V3 a2, double* theta)
{
    *theta = std::acos(std::clamp(Dot(a1, a2), -1.0, 1.0));
    V3 t = a2 - a1 * Dot(a1, a2);
    if (Len(t) < 1e-9) {
        return *theta; // no lean direction: inside (θ ≈ 0) or exactly opposite (left alone)
    }
    t = Norm(t);
    double f = *theta * Dot(t, Rotate(qa, j.fwdA)), l = *theta * Dot(t, Rotate(qa, j.outA));
    double fm = f >= 0 ? j.fwdMax : j.backMax, lm = l >= 0 ? j.outMax : j.inMax;
    double e = (fm > 0 ? f * f / (fm * fm) : (f != 0 ? 1e9 : 0)) + (lm > 0 ? l * l / (lm * lm) : (l != 0 ? 1e9 : 0));
    return e > 1 ? *theta / std::sqrt(e) : *theta;
}

// Limit violations of joint j for body orientations qa, qb (rad; 0 = inside)
struct Viol {
    double hinge = 0, swing = 0, twist = 0;
};
Viol Violations(const Joint& j, Q qa, Q qb)
{
    Viol v;
    V3 a1 = Rotate(qa, j.axisA), a2 = Rotate(qb, j.axisB);
    if (j.type == Joint::Hinge) {
        v.hinge = Outside(SignedAngle(a1, Rotate(qa, j.refA), Rotate(qb, j.refB)), j.hingeMin, j.hingeMax);
        return v;
    }
    v.swing = Outside(std::acos(std::clamp(Dot(a1, a2), -1.0, 1.0)), 0, j.swingMax);
    V3 n = a1 + a2;
    if (Len(n) > 1e-9) {
        n = Norm(n);
        V3 b1 = Rotate(qa, j.refA), b2 = Rotate(qb, j.refB);
        V3 n1 = Norm(b1 - n * Dot(n, b1)), n2 = Norm(b2 - n * Dot(n, b2));
        if (Len(n1) > 0.5 && Len(n2) > 0.5) {
            v.twist = Outside(SignedAngle(n, n1, n2), j.twistMin, j.twistMax);
        }
    }
    return v;
}

// The joint with every hard stop moved `margin` inwards (DESIGN M8 soft zone)
Joint Shrunk(const Joint& j, double margin)
{
    Joint s = j;
    s.hingeMax -= margin; // flexion end only (metric): a straight elbow or knee is a normal lock
    s.swingMax = std::max(s.swingMax - margin, 0.0);
    s.twistMin += margin;
    s.twistMax -= margin;
    return s;
}

double MaxViol(const Joint& j, Q qa, Q qb)
{
    Viol v = Violations(j, qa, qb);
    return std::max({v.hinge, v.swing, v.twist});
}

void SolveJoint(std::vector<Body>& bodies, const Joint& j, double h, double maxLimitSpeed)
{
    const bool soft = j.softMargin > 0 && j.softCompliance >= 0; // DESIGN M8: soft zone before each hard stop
    const Joint sj = soft ? Shrunk(j, j.softMargin) : j;
    Body* A = &bodies[j.a];
    Body* B = &bodies[j.b];
    // SS eq. 10 for limits (LOG A2a): a violation present at the substep start shrinks at most maxLimitSpeed·h
    Viol allow;
    if (maxLimitSpeed > 0) {
        Viol v0 = Violations(j, A->qPrev, B->qPrev);
        double d = maxLimitSpeed * h;
        allow = {std::max(v0.hinge - d, 0.0), std::max(v0.swing - d, 0.0), std::max(v0.twist - d, 0.0)};
    }
    if (j.driveStiffness > 0) { // before the limits, so the limits win (DESIGN M3a)
        Q dq = (A->q * j.driveTarget) * Conj(B->q); // B's world rotation to its target
        V3 v{dq.x, dq.y, dq.z};
        V3 rot = (dq.w >= 0 ? v : -v) * 2.0;
        ApplyAngular(A, B, -rot, 1.0 / j.driveStiffness, h); // b rotates by +rot, a by the reaction
    }
    if (j.type == Joint::Hinge) {
        V3 a1 = Rotate(A->q, j.axisA), a2 = Rotate(B->q, j.axisB);
        ApplyAngular(A, B, Cross(a1, a2), 0, h); // align hinge axes (eq. 20)
        a1 = Rotate(A->q, j.axisA);
        LimitAngle(A, B, a1, Rotate(A->q, j.refA), Rotate(B->q, j.refB), j.hingeMin, j.hingeMax, j.limitCompliance, h, allow.hinge);
    } else {
        V3 a1 = Rotate(A->q, j.axisA), a2 = Rotate(B->q, j.axisB);
        V3 swingN = Cross(a1, a2);
        if (j.ellipse && j.ellipseCompliance >= 0) { // soft anatomical ellipse first, so the hard cone has the last word (DESIGN M3a-B)
            V3 e1 = Rotate(A->q, j.ellipseAxisA);
            V3 en = Cross(e1, a2);
            if (Len(en) > 1e-9) {
                double th, lim = EllipseLimit(j, A->q, e1, a2, &th);
                if (th > lim) {
                    LimitAngle(A, B, Norm(en), e1, a2, 0, lim, j.ellipseCompliance, h);
                }
            }
            a1 = Rotate(A->q, j.axisA); // the soft correction rotated both bodies
            a2 = Rotate(B->q, j.axisB);
            swingN = Cross(a1, a2);
        }
        if (Len(swingN) > 1e-9) { // aligned: no swing correction needed (RESEARCH §9.7)
            if (soft) {
                LimitAngle(A, B, Norm(swingN), a1, a2, 0, sj.swingMax, j.softCompliance, h);
                a1 = Rotate(A->q, j.axisA);
                a2 = Rotate(B->q, j.axisB);
                swingN = Cross(a1, a2);
            }
            if (Len(swingN) > 1e-9) {
                LimitAngle(A, B, Norm(swingN), a1, a2, 0, j.swingMax, j.limitCompliance, h, allow.swing);
            }
        }
        for (int pass = soft ? 0 : 1; pass < 2; ++pass) { // eq. 22-24; pass 0 = the soft twist zone
            a1 = Rotate(A->q, j.axisA);
            a2 = Rotate(B->q, j.axisB);
            V3 n = a1 + a2;
            if (Len(n) > 1e-9) {
                n = Norm(n);
                V3 b1 = Rotate(A->q, j.refA), b2 = Rotate(B->q, j.refB);
                V3 n1 = Norm(b1 - n * Dot(n, b1)), n2 = Norm(b2 - n * Dot(n, b2));
                if (Len(n1) > 0.5 && Len(n2) > 0.5) {
                    if (pass == 0) {
                        LimitAngle(A, B, n, n1, n2, sj.twistMin, sj.twistMax, j.softCompliance, h);
                    } else {
                        LimitAngle(A, B, n, n1, n2, j.twistMin, j.twistMax, j.limitCompliance, h, allow.twist);
                    }
                }
            }
        }
    }
    // attachment last, hard (eq. 25, d_max = 0)
    V3 pa = A->WorldPoint(j.ra), pb = B->WorldPoint(j.rb);
    ApplyPositional(A, pa - A->x, B, pb - B->x, pb - pa, 0, h);
}

struct Contact {
    int body;
    V3 localPoint; // contact point, body frame
    V3 n;
    double lambdaN;
};

void SolveContacts(std::vector<Body>& bodies, const std::vector<ShapePoint>& shapes,
                   const std::vector<ContactPlane>& planes, const SolverParams& p, double h,
                   std::vector<Contact>& out)
{
    for (size_t si = 0; si < shapes.size(); ++si) {
        const ShapePoint& s = shapes[si];
        Body& b = bodies[s.body];
        for (const ContactPlane& pl : planes) {
            if (si < 64 && !((pl.shapeMask >> si) & 1)) {
                continue;
            }
            V3 c = b.WorldPoint(s.local);
            double depth = s.radius - (Dot(pl.n, c) - pl.d);
            if (depth <= 0) {
                continue;
            }
            // SS eq. 10: overlap present at the substep start is removed at most maxDepenetrationSpeed·h per substep,
            // so a deep initial overlap can't turn into a launch velocity (LOG 2026-11-25)
            V3 cPrev = b.xPrev + Rotate(b.qPrev, s.local);
            double depth0 = s.radius - (Dot(pl.n, cPrev) - pl.d);
            double allowance = std::max(depth0 - p.maxDepenetrationSpeed * h, 0.0);
            depth -= allowance;
            if (depth <= 0) {
                continue;
            }
            V3 lp = s.local + InvRotate(b.q, pl.n * -s.radius);
            V3 r = Rotate(b.q, lp);
            double lambdaN = ApplyPositional(&b, r, nullptr, {}, pl.n * depth, 0, h); // normal (sec. 3.5)
            // static friction (eq. 27-28)
            V3 now = b.WorldPoint(lp);
            V3 before = b.xPrev + Rotate(b.qPrev, lp);
            V3 dp = now - before;
            V3 dpt = dp - pl.n * Dot(dp, pl.n);
            double lt = Len(dpt);
            if (lt > 1e-12) {
                V3 rr = Rotate(b.q, lp);
                double w = GenInvMass(b, rr, dpt * (1.0 / lt));
                if (w > 0 && lt / w < p.staticFriction * s.friction * lambdaN) {
                    ApplyPositional(&b, rr, nullptr, {}, -dpt, 0, h);
                }
            }
            out.push_back({s.body, lp, pl.n, lambdaN});
        }
    }
}

// Self-collision (DESIGN M2b): capsule vs capsule within one ragdoll, normal only (no friction in v1)
void SolveSelf(std::vector<Body>& bodies, const std::vector<Capsule>& caps, const std::vector<CapsulePair>& pairs,
               const SolverParams& p, double h)
{
    for (const CapsulePair& pr : pairs) {
        const Capsule& A = caps[pr.i];
        const Capsule& B = caps[pr.j];
        Body& ba = bodies[A.body];
        Body& bb = bodies[B.body];
        const V3 a0 = ba.WorldPoint(A.a), a1 = ba.WorldPoint(A.b), b0 = bb.WorldPoint(B.a), b1 = bb.WorldPoint(B.b);
        // bounding spheres first (exact: apart → the capsules can't touch), as in SolveObstacles (performance)
        double reach = (Len(a1 - a0) + Len(b1 - b0)) * 0.5 + A.radius + B.radius;
        V3 dm = (b0 + b1 - a0 - a1) * 0.5;
        if (Dot(dm, dm) > reach * reach) {
            continue;
        }
        V3 c1, c2;
        ClosestSegmentPoints(a0, a1, b0, b1, &c1, &c2);
        V3 d = c2 - c1;
        double dist = Len(d), depth = A.radius + B.radius - dist;
        if (depth <= 0 || dist < 1e-6) {
            continue; // axes crossing exactly: no normal; the next substep has one
        }
        // SS eq. 10, as for the plane contacts: overlap present at the substep start goes at most maxDepenetrationSpeed·h
        V3 p1, p2;
        ClosestSegmentPoints(ba.xPrev + Rotate(ba.qPrev, A.a), ba.xPrev + Rotate(ba.qPrev, A.b),
                             bb.xPrev + Rotate(bb.qPrev, B.a), bb.xPrev + Rotate(bb.qPrev, B.b), &p1, &p2);
        double depth0 = A.radius + B.radius - Len(p2 - p1);
        depth -= std::max(depth0 - p.maxDepenetrationSpeed * h, 0.0);
        if (depth <= 0) {
            continue;
        }
        V3 n = d * (1.0 / dist); // A → B
        V3 pa = c1 + n * A.radius, pb = c2 - n * B.radius;
        ApplyPositional(&ba, pa - ba.x, &bb, pb - bb.x, n * -depth, 0, h); // A moves along -n, B along +n
    }
}

// Ragdoll vs ragdoll (DESIGN M2c): our capsules against static obstacle capsules, normal only
void SolveObstacles(std::vector<Body>& bodies, const std::vector<Capsule>& caps, const std::vector<StaticCapsule>& obs,
                    const SolverParams& p, double h)
{
    for (const Capsule& c : caps) {
        Body& b = bodies[c.body];
        const V3 wa = b.WorldPoint(c.a), wb = b.WorldPoint(c.b);
        const V3 mid = (wa + wb) * 0.5;
        const double reach = Len(wb - wa) * 0.5 + c.radius;
        for (const StaticCapsule& o : obs) {
            // bounding spheres first: most pairs are far apart (DESIGN M2c cost)
            double oReach = Len(o.b - o.a) * 0.5 + o.radius + reach;
            V3 dm = (o.a + o.b) * 0.5 - mid;
            if (Dot(dm, dm) > oReach * oReach) {
                continue;
            }
            V3 c1, c2;
            ClosestSegmentPoints(wa, wb, o.a, o.b, &c1, &c2);
            V3 d = c2 - c1;
            double dist = Len(d), depth = c.radius + o.radius - dist;
            if (depth <= 0 || dist < 1e-6) {
                continue;
            }
            V3 p1, p2; // SS eq. 10: overlap present at the substep start goes at most maxDepenetrationSpeed·h
            ClosestSegmentPoints(b.xPrev + Rotate(b.qPrev, c.a), b.xPrev + Rotate(b.qPrev, c.b), o.a, o.b, &p1, &p2);
            depth -= std::max(c.radius + o.radius - Len(p2 - p1) - p.maxDepenetrationSpeed * h, 0.0);
            if (depth <= 0) {
                continue;
            }
            V3 n = d * (1.0 / dist); // ours → obstacle
            ApplyPositional(&b, c1 + n * c.radius - b.x, nullptr, {}, n * -depth, 0, h);
        }
    }
}

void ApplyVelocityImpulse(Body& b, V3 r, V3 dv)
{
    double m = Len(dv);
    if (m < 1e-12) {
        return;
    }
    double w = GenInvMass(b, r, dv * (1.0 / m));
    if (w <= 0) {
        return;
    }
    V3 p = dv * (1.0 / w); // eq. 33 with a static second body
    b.v += p * b.invMass;
    b.omega += b.InvI(Cross(r, p));
}

} // namespace

double HingeAngle(const Joint& j, Q qa, Q qb)
{
    return SignedAngle(Rotate(qa, j.axisA), Rotate(qa, j.refA), Rotate(qb, j.refB));
}

void StepFrame(std::vector<Body>& bodies, const std::vector<Joint>& joints, const std::vector<ShapePoint>& shapes,
               const std::vector<ContactPlane>& planes, const SolverParams& p, double dt,
               const std::vector<Capsule>& capsules, const std::vector<CapsulePair>& selfPairs,
               const std::vector<StaticCapsule>& obstacles, const std::vector<Capsule>* obstacleCapsules, const Grip* grip)
{
    if (dt <= 0 || p.substepDt <= 0 || p.maxSubsteps <= 0) {
        return;
    }
    const int n = std::clamp((int)std::ceil(dt / p.substepDt - 1e-9), 1, p.maxSubsteps);
    const double h = dt / n;
    std::vector<Contact> contacts;
    for (int step = 0; step < n; ++step) {
        for (Body& b : bodies) { // Algorithm 2, integration
            b.xPrev = b.x;
            b.qPrev = b.q;
            if (b.invMass <= 0) {
                continue;
            }
            b.v += p.gravity * h;
            b.x += b.v * h;
            if (p.gyroscopic) {
                b.omega += b.InvI(-Cross(b.omega, b.I(b.omega))) * h; // ω × (Iω)
            }
            b.q = AddRotation(b.q, b.omega * h);
        }
        for (const Joint& j : joints) {
            SolveJoint(bodies, j, h, p.maxLimitCorrectionSpeed);
        }
        if (grip && grip->body >= 0 && grip->body < (int)bodies.size()) { // overpressure_drag: the dragger's hand
            Body& gb = bodies[grip->body];
            const V3 target = grip->from + (grip->to - grip->from) * (double(step + 1) / n);
            const V3 r = Rotate(gb.q, grip->local);
            ApplyPositional(&gb, r, nullptr, {}, target - (gb.x + r), grip->compliance, h);
        }
        contacts.clear();
        SolveSelf(bodies, capsules, selfPairs, p, h); // before the planes: the floor has the last word (LOG M2b)
        SolveObstacles(bodies, obstacleCapsules ? *obstacleCapsules : capsules, obstacles, p, h);
        SolveContacts(bodies, shapes, planes, p, h, contacts);
        for (Body& b : bodies) { // velocity update
            if (b.invMass <= 0) {
                continue;
            }
            b.v = (b.x - b.xPrev) * (1.0 / h);
            Q dq = b.q * Conj(b.qPrev);
            V3 w = V3{dq.x, dq.y, dq.z} * (2.0 / h);
            b.omega = dq.w >= 0 ? w : -w;
        }
        // velocity pass (sec. 3.6): contacts, then joint damping, then body damping
        for (const Contact& c : contacts) {
            Body& b = bodies[c.body];
            V3 r = Rotate(b.q, c.localPoint);
            V3 vrel = b.v + Cross(b.omega, r);
            double vn = Dot(c.n, vrel);
            V3 vt = vrel - c.n * vn;
            double vtl = Len(vt);
            V3 dv{};
            if (vtl > 1e-12) { // dynamic friction (eq. 30)
                double fn = c.lambdaN / (h * h);
                dv = vt * (-std::min(h * p.dynamicFriction * fn, vtl) / vtl);
            }
            dv += c.n * -vn; // restitution with e = 0 (eq. 34): a corpse doesn't bounce
            ApplyVelocityImpulse(b, r, dv);
        }
        double kj = std::min(p.jointAngularDamping * h, 1.0);
        for (const Joint& j : joints) { // eq. 32
            Body& A = bodies[j.a];
            Body& B = bodies[j.b];
            double k = kj;
            double ks = j.driveDamped ? j.driveStiffness : 0; // DESIGN M13: the neutral spring has no PD damping
            if (j.ellipse && j.ellipseCompliance > 0 && SoftLimitExcess(bodies, j) > 0) {
                ks += 1.0 / j.ellipseCompliance; // the soft limit is a spring too: damp it while it acts (LOG M3a-B)
            } else if (j.softMargin > 0 && j.softCompliance > 0 && SoftLimitExcess(bodies, j) > 0) {
                ks += 1.0 / j.softCompliance; // DESIGN M8 zone, same reason
            }
            if (ks > 0) { // PD drive damping: 2ζ·ω_n with ω_n = √(k·w) (LOG M3a)
                V3 rel = B.omega - A.omega;
                double lr = Len(rel);
                if (lr > 1e-12) {
                    V3 nr = rel * (1.0 / lr);
                    double wr = Dot(nr, A.InvI(nr)) + Dot(nr, B.InvI(nr));
                    k = std::min(k + 2 * p.driveDampingRatio * std::sqrt(ks * wr) * h, 1.0);
                }
            }
            V3 dw = (B.omega - A.omega) * k;
            double m = Len(dw);
            if (m < 1e-12) {
                continue;
            }
            V3 n = dw * (1.0 / m);
            double w = Dot(n, A.InvI(n)) + Dot(n, B.InvI(n));
            if (w <= 0) {
                continue;
            }
            V3 imp = dw * (1.0 / w);
            A.omega += A.InvI(imp);
            B.omega -= B.InvI(imp);
        }
        double kl = 1.0 - std::min(p.linearDamping * h, 1.0), ka = 1.0 - std::min(p.angularDamping * h, 1.0);
        for (Body& b : bodies) {
            b.v = b.v * kl;
            b.omega = b.omega * ka;
        }
    }
}

void ClosestSegmentPoints(V3 p1, V3 q1, V3 p2, V3 q2, V3* c1, V3* c2)
{
    V3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    double a = Dot(d1, d1), e = Dot(d2, d2), f = Dot(d2, r);
    double s = 0, t = 0;
    if (a <= 1e-12 && e <= 1e-12) {
        // both points
    } else if (a <= 1e-12) {
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        double c = Dot(d1, r);
        if (e <= 1e-12) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            double b = Dot(d1, d2), denom = a * e - b * b;
            s = denom > 1e-12 ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0) {
                t = 0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1) {
                t = 1;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    *c1 = p1 + d1 * s;
    *c2 = p2 + d2 * t;
}

double CapsulePenetration(const std::vector<Body>& bodies, const Capsule& A, const Capsule& B)
{
    const Body& ba = bodies[A.body];
    const Body& bb = bodies[B.body];
    V3 c1, c2;
    ClosestSegmentPoints(ba.WorldPoint(A.a), ba.WorldPoint(A.b), bb.WorldPoint(B.a), bb.WorldPoint(B.b), &c1, &c2);
    return A.radius + B.radius - Len(c2 - c1);
}

double JointError(const std::vector<Body>& bodies, const Joint& j)
{
    return Len(bodies[j.a].WorldPoint(j.ra) - bodies[j.b].WorldPoint(j.rb));
}

double NearStop(const std::vector<Body>& bodies, const Joint& j, double margin)
{
    return MaxViol(Shrunk(j, margin), bodies[j.a].q, bodies[j.b].q);
}

double SoftLimitExcess(const std::vector<Body>& bodies, const Joint& j)
{
    if (!j.ellipse) {
        return j.softMargin > 0 && j.softCompliance >= 0 ? NearStop(bodies, j, j.softMargin) : 0;
    }
    const Body& A = bodies[j.a];
    double th, lim = EllipseLimit(j, A.q, Rotate(A.q, j.ellipseAxisA), Rotate(bodies[j.b].q, j.axisB), &th);
    return std::max(th - lim, 0.0);
}

double LimitViolation(const std::vector<Body>& bodies, const Joint& j)
{
    const Body& A = bodies[j.a];
    const Body& B = bodies[j.b];
    V3 a1 = Rotate(A.q, j.axisA), a2 = Rotate(B.q, j.axisB);
    if (j.type == Joint::Hinge) {
        double align = std::acos(std::clamp(Dot(a1, a2), -1.0, 1.0));
        double angle = SignedAngle(a1, Rotate(A.q, j.refA), Rotate(B.q, j.refB));
        return std::max(align, Outside(angle, j.hingeMin, j.hingeMax));
    }
    double swing = std::acos(std::clamp(Dot(a1, a2), -1.0, 1.0));
    double worst = Outside(swing, 0, j.swingMax);
    V3 n = a1 + a2;
    if (Len(n) > 1e-9) {
        n = Norm(n);
        V3 b1 = Rotate(A.q, j.refA), b2 = Rotate(B.q, j.refB);
        V3 n1 = Norm(b1 - n * Dot(n, b1)), n2 = Norm(b2 - n * Dot(n, b2));
        if (Len(n1) > 0.5 && Len(n2) > 0.5) {
            worst = std::max(worst, Outside(SignedAngle(n, n1, n2), j.twistMin, j.twistMax));
        }
    }
    return worst;
}

double KineticEnergy(const std::vector<Body>& bodies)
{
    double e = 0;
    for (const Body& b : bodies) {
        if (b.invMass <= 0) {
            continue;
        }
        e += 0.5 * Dot(b.v, b.v) / b.invMass + 0.5 * Dot(b.omega, b.I(b.omega));
    }
    return e;
}

} // namespace rd
