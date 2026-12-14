// Humanoid passive ragdoll on top of the XPBD solver (DESIGN §3, M2). No game headers or bone names: the adapter
// fills BoneMap with skeleton indices. Pose matrices are bone world matrices (they may carry a uniform scale).
// Model/bind space convention: +X = character's left, +Y = up, +Z = forward (FINDINGS §4, §8).
#pragma once
#include <algorithm>
#include <vector>

#include "rdmath.h"
#include "xpbd.h"

namespace rd {

enum Seg { Pelvis, Spine, Chest, Head, UpperArmL, ForearmL, UpperArmR, ForearmR, ThighL, CalfL, ThighR, CalfR, kSegCount };

struct BoneMap {
    int start[kSegCount]; // bone each body drives (segment start, joint with its parent)
    int end[kSegCount];   // bone at the far end (position only)
    struct Follower {
        int bone;
        Seg seg;
    };
    std::vector<Follower> followers; // bones that follow a body rigidly: root, neck, clavicles, hands, feet
    std::vector<int> extraContacts[kSegCount]; // extra contact spheres at these bones (e.g. toes)
};

// Death reactions (DESIGN §4, M3a)
enum class Zone { None, Cns, Torso, LegL, LegR };
enum Group { GHead, GTrunk, GArmL, GArmR, GLegL, GLegR, kGroupCount };
struct ZoneWeights {
    double cns = 0.20, torso = 0.55, legs = 0.25; // user decision 2026-11-26
};
// u in [0,1): one uniform random number. push: unit horizontal shooter → target. left: the body's left (LeftDir()).
// A leg hit takes the leg on the shooter's side.
Zone PickZone(double u, const ZoneWeights& w, V3 push, V3 left);
// DESIGN M11 blast: the added whole-body velocity (m/s) for an explosive death. away: body origin - blast origin
// (any length; only its horizontal part is used, overhead = lift only). force: Damage.force (0..100, the game's
// F/max(1,d²)). explosive: DAMAGE_EXPLOSIVE (inner band of rockets/vests/charges). gain: the menu slider (0 = none).
V3 BlastVelocity(V3 away, double force, bool explosive, double gain);
// Tone of a group t seconds after the ragdoll started, for a death zone (DESIGN M3a schedules). 0 = passive.
double ToneAt(Zone zone, Group g, double t);

struct RagdollParams {
    double massKg = 80;
    SolverParams solver;
    double maxLinear = 50, maxAngular = 30;   // blend-in velocity clamp (DESIGN §3)
    double maxBlendSpeed = 10;                // m/s: faster = pose discontinuity (replay seek), start at rest (LOG A1)
    bool catchFall = true;   // DESIGN M4a
    double catchTone = 0.5, catchSpread = 0.5; // sweep LOG M4a // reach arm tone; sideways spread of the reach direction
    double clutchTone = 0.35; // DESIGN M4b: arm tone while a hand holds the wound (sweep, LOG M4b)
    // DESIGN M8: residual muscle tone on every group after the M3a schedule, fading linearly to 0 from 0.8 s to
    // residualEnd (not on head shots: Cns stays limp). 0 = off
    double residualTone = 0.05, residualEnd = 3.0; // user 2026-11-28; residualEnd is used as >= 1 s
    // the forearm capsule extends past the wrist by this fraction of the forearm length: the hand's self-collision
    // (palm centre ≈ 0.09 m on a 0.26 m forearm; scales with the body; LOG hands). 0 = off
    double handFrac = 0.30; // 0.35 settled a face-up fence run at 6.1 s (> 6 s limit), LOG hands
    double softMarginDeg = 10; // DESIGN M8: soft zone inside the shoulders' hard swing/twist stops (LOG M8 sweep)
    double softZoneK = 50;     // DESIGN M8: its stiffness, N·m/rad at 80 kg (scaled like softLimitK); 0 = off
    double neutralK = 3; // DESIGN M13: N·m/rad at 80 kg, passive pull of the arms towards a relaxed pose; 0 = off (LOG sweep)
    double softLimitK = 200; // N·m/rad at 80 kg (scaled (m/80)^(4/3)) of the soft anatomical ellipse; 0 = off (DESIGN M3a-B)
    double maxSpin = 60; // rad/s: |ω| clamp per body per frame instead of failing (user decision, DESIGN §7)
    double blowUpLinear = 50, blowUpAngular = 100; // explosion detection (DESIGN §7; 30 rad/s flagged real head whips)
    double sleepEnergyPerKg = 0.003;          // J/kg
    double hitImpulse = 1.0;                  // m/s Δv on the hit body at severity 1 (DESIGN M3a; harness sweep, LOG)
    // drive stiffness at tone 1 (N·m/rad) per group, for an 80 kg body; scaled by (mass/80)^(4/3)
    double toneK[kGroupCount] = {300, 2000, 300, 300, 3000, 3000};
    // Settle ramp (LOG 2026-11-28, mitigation): a passive body still moving in the last settleRamp s before maxSimTime
    // gets extra body damping rising to settleDamping (1/s), so it slows to sleep instead of freezing mid-motion.
    // Never starts before maxSimTime / 2. 0 = off
    double settleRamp = 3.0, settleDamping = 10.0;
    double maxSimTime = 8.0;   // s: a ragdoll still moving then freezes in place (never thrashes forever, LOG F)
    double sleepTime = 0.5;                   // s below the threshold before sleeping
    double contactMargin = 0.10;              // m of ray overshoot when collecting planes
    double minInertiaRatio = 0.3;             // long-axis inertia >= this · cross-axis (thin capsules roll and spin, LOG)
};

// Fix F helpers (exposed for tests). MergePlane: OR the masks into an identical plane, else append unless at cap
// (false = dropped). ResolveOpposedPlanes: per sphere k (bit k), of two opposed planes leaving it no room, drop the one
// its pelvis ray didn't find, else the one its centre is less in front of; plane 0 (floor) is never dropped.
bool MergePlane(std::vector<ContactPlane>& planes, const ContactPlane& pl, size_t cap);
int ResolveOpposedPlanes(std::vector<ContactPlane>& planes, const std::vector<V3>& centres, const std::vector<double>& radii);

// Raycast against static geometry. Returns false for no hit.
struct World {
    virtual ~World() = default;
    virtual bool Raycast(V3 from, V3 unitDir, double maxDist, double* hitDist, V3* hitNormal) const = 0;
    mutable bool hitDynamic = false; // set by Raycast: the last hit is a moving physics object (LOG "Moving objects")
};

class Ragdoll {
  public:
    // bindModel: bind-pose bone matrices (joint frames). pose0/pose1: bone world matrices one frame apart (dt1 s),
    // the sim starts at pose1 with the velocity between them. floorY: static floor plane height.
    // Returns false (and stays inactive) if a needed bone is missing or the geometry is degenerate.
    bool Init(const BoneMap& map, int boneCount, const Mat34* bindModel, const Mat34* pose0, const Mat34* pose1,
              double dt1, double floorY, const RagdollParams& params);

    // others: capsules of other ragdolls nearby, static for this frame (DESIGN M2c)
    void Step(double dt, const World* world, const std::vector<StaticCapsule>* others = nullptr); // no-op asleep/failed
    void AppendWorldCapsules(std::vector<StaticCapsule>& out) const; // this ragdoll's capsules now, for the others
    double MaxObstaclePenetration(const std::vector<StaticCapsule>& obs) const; // m (diagnostic)
    int CapsulesTouching(const std::vector<StaticCapsule>& obs, double gap) const; // own capsules within gap of one
    // Death reaction (M3a): call once right after Init. push = unit horizontal shooter → target, severity 0..1.
    // clutch: one hand goes to the wound (DESIGN M4b; torso/leg zones only, the caller rolls the chance)
    void SetHit(Zone zone, V3 push, double severity, bool clutch = false);
    // DESIGN M11/M12 blast: COM velocity v, shaped (legs lag, upper body ahead) plus arm/thigh spin; u: 4 uniforms in
    // [0,1) for the per-limb spin (arms L/R, thighs L/R). Call right after Init/SetHit
    void AddBlast(V3 v, const double u[4]);
    int ClutchArm() const { return clutchArm_; } // UpperArmL/R, or -1 for no clutch
    // DESIGN M9 head-shot tensing ("fencing response"): on a Cns death, arm extendArm (UpperArmL/R) extends forward and
    // the other flexes, at tone 1 for hold s, then the arm tone goes to 0 over kFenceRelease. Call after SetHit; ignored
    // unless the zone is Cns.
    void SetFence(int extendArm, double hold);
    // s: arm tone 1 → 0 after the hold, smoothstep (flat start and end), holding the arms where they are so gravity lowers them.
    // 0.3 s dropped a raised arm hard enough to roll a face-up body; steering the arms down threw them (25-57 rad/s)
    // and pushed face-down bodies up 0.2 m (user 2026-11-28: "throw their arms down", "a pushup", LOG M9)
    static constexpr double kFenceRelease = 2.0;
    int FenceArm() const { return fenceArm_; }
    V3 ChestForward() const; // the character's forward from the chest segment (world, ⟂ the spine)
    double ClutchDist() const;                    // m from the hand to the wound target (-1 without a clutch)
    V3 LeftDir() const; // the body's left, horizontal unit (from the hip joints)
    double Tone(Group g) const; // M3a schedule, with CATCHFALL overriding the arms (DESIGN M4a)
    double ResidualTone(Group g) const; // DESIGN M8 slow fade (0 on head shots and groups the schedule leaves limp)
    double DriveTone(Group g) const { return std::max(Tone(g), ResidualTone(g)); } // what the drives use
    bool Reached() const { return reachOk_; }  // the arms reached in this fall
    Zone HitZone() const { return zone_; }

    // World matrices of every bone this ragdoll drives; driven[i] says which. Arrays sized boneCount.
    void BoneWorld(Mat34* outWorld, bool* driven) const;

    bool Active() const { return active_; }
    bool Asleep() const { return asleep_; }
    bool TimedOut() const { return timedOut_; } // asleep by maxSimTime, not by calm (LOG F)
    bool Calm() const { return calmTime_ > 0; } // below the sleep energy threshold this frame
    void Freeze() { asleep_ = true; }           // stop simulating, keep the current pose (the active cap)
    bool Running() const { return active_ && !asleep_ && !failed_; } // simulating now: counts against the cap
    bool Failed() const { return failed_; } // blow-up or NaN: the adapter drops back to animation
    // Which blow-up check tripped ("nan", "linear", "angular", "stretch"), on which segment, with what value
    const char* FailReason(int* seg, double* value) const { *seg = failSeg_; *value = failValue_; return failReason_; }
    bool StartedAtRest() const { return startedAtRest_; } // blend-in velocity dropped as a discontinuity
    double BlendSpeed() const { return blendSpeed_; } // max |x1-x0|/dt1 over the bodies at Init (m/s)
    int SpinClamps() const { return spinClamps_; }    // bodies clamped by maxSpin so far
    // spheres with geometry between the pelvis and their centre: a limb that starts inside or through a wall (LOG F)
    int StartBehind(const World* world, int* firstSeg) const;
    uint64_t Ghosts() const { return ghost_; } // spheres still ghosted (started behind geometry, LOG F)
    int OpposedDrops() const { return opposedDrops_; } // sphere-frames with an infeasible opposed plane dropped (LOG F)
    int PlaneOverflow() const { return planeOverflow_; } // planes dropped at the 64 cap (DESIGN fix F)
    int DroppedPlanes() const { return droppedPlanes_; } // plane-frames of raised up-facing planes under no sphere (LOG E)
    double KineticEnergy() const { return rd::KineticEnergy(bodies_); }
    double MaxJointError() const;
    double MaxLimitViolation(int* worstJoint = nullptr) const; // rad; worstJoint = child segment of the worst joint
    double LowestContactHeight(double floorY) const; // lowest sphere bottom minus floorY (negative = penetrating)
    double MaxSelfPenetration(int* worstPair = nullptr) const; // m over the enabled self-collision pairs
    // joints within margin (rad) of a hard stop (DESIGN M8 metric); perSeg[child segment] += 1 for each
    int JointsNearStop(double margin, long long* perSeg = nullptr) const;
    double MaxSoftLimitExcess(int* worstSeg = nullptr) const;  // rad past the anatomical ellipse (hips, spine, neck)
    const std::vector<Capsule>& Capsules() const { return capsules_; }
    const std::vector<CapsulePair>& SelfPairs() const { return selfPairs_; }
    const std::vector<Body>& Bodies() const { return bodies_; }
    const std::vector<Joint>& Joints() const { return joints_; }
    const std::vector<ContactPlane>& Planes() const { return planes_; }
    const std::vector<ShapePoint>& Shapes() const { return shapes_; }

    // overpressure_drag: a hand on the top of the chest (the vest's drag handle) pulling it to `target` (world). While held the
    // body never sleeps or times out. Release lets it settle and sleep within a few seconds (it may be held again).
    void Hold(V3 target, double compliance);
    void Release();
    bool Held() const { return held_; }
    V3 PelvisPos() const { return bodies_.empty() ? V3{} : bodies_[Seg::Pelvis].x; }
    V3 HoldPoint() const { return bodies_.empty() ? V3{} : bodies_[Seg::Chest].WorldPoint(capsules_[Seg::Chest].b); }

    // overpressure_drag 0.29.0 (replays): a segment's pose (centre of mass, rotation), to record it, and set back from a
    // recording without any physics (BoneWorld and HoldPoint then give that pose's bones)
    void GetSegPose(int s, V3* x, Q* q) const { *x = bodies_[s].x; *q = bodies_[s].q; }
    void SetSegPose(int s, V3 x, Q q) { Body& b = bodies_[s]; b.x = b.xPrev = x; b.q = b.qPrev = q; b.v = b.omega = V3{}; }

    void SetFloorOnly(bool on) { floorOnly_ = on; } // contacts with the floor only (unsnag)
    void SetLimbsFloorOnly(bool on) { limbsFloorOnly_ = on; } // arms and legs: the floor only (overpressure_drag, while dragged)
    int Recoveries() const { return recoveries_; }  // blow-ups undone so far

  private:
    bool floorOnly_ = false;
    bool limbsFloorOnly_ = false;
    std::vector<Body> saved_;
    double recoverLoad_ = 0;
    int recoveries_ = 0;
    bool held_ = false, holdFirst_ = true;
    V3 holdPrev_, holdTarget_;
    double holdCompliance_ = 0;
    void CollectPlanes(const World* world, double dt);
    bool CheckBlowUp();

    struct Driven {
        int bone;
        Seg seg;
        Mat34 offset; // inverse(body rigid) · bone world, at init (keeps the bone's scale)
    };
    BoneMap map_;
    int boneCount_ = 0;
    RagdollParams params_;
    double floorY_ = 0;
    std::vector<Body> bodies_;
    std::vector<Joint> joints_;
    std::vector<ShapePoint> shapes_;
    std::vector<Capsule> capsules_;      // one per segment, index = Seg
    std::vector<Capsule> selfCaps_;      // capsules_ with the hands added to the forearms: self-collision only (LOG hands)
    std::vector<CapsulePair> selfPairs_; // enabled self-collision pairs (DESIGN M2b)
    std::vector<ContactPlane> planes_;
    std::vector<Driven> driven_;
    bool active_ = false, asleep_ = false, failed_ = false;
    double calmTime_ = 0;
    Zone zone_ = Zone::None;
    const char* failReason_ = "";
    int failSeg_ = -1;
    double failValue_ = 0;
    bool startedAtRest_ = false;
    double blendSpeed_ = 0;
    int spinClamps_ = 0;
    bool timedOut_ = false;
    int droppedPlanes_ = 0;
    int planeOverflow_ = 0;
    int opposedDrops_ = 0;
    uint64_t ghost_ = 0; // spheres that started behind geometry: floor-only until their pelvis ray is clear (LOG F)
    unsigned frame_ = 0; // CollectPlanes calls (side-ray rotation, DESIGN fix F)
    double time_ = 0; // s since Init
    // CATCHFALL (DESIGN M4a)
    void UpdateCatch();
    int catch_ = 0;
    bool reachOk_ = false;  // falling forward/sideways this frame
    double catchT0_ = 0, releaseFrom_ = 0;
    V3 chestFwdLocal_;
    V3 fallDir_; // latched horizontal fall direction once reaching
    // FENCE (DESIGN M9)
    void UpdateFence();
    bool NeutralTarget(Joint& j) const; // DESIGN M13
    int fenceArm_ = -1;
    double fenceHold_ = 0;
    // CLUTCH (DESIGN M4b)
    void UpdateClutch();
    bool ArmCatches(Seg upperArm) const { return upperArm != clutchArm_; }
    int clutchArm_ = -1;
    Seg woundSeg_ = Pelvis;
    V3 woundLocal_;          // hand target in the wound segment's frame (0.05 m off its surface)
    Q bindQ_[kSegCount];     // segment frames in the bind pose (for the body's forward/left in each segment)
};

// Active cap (DESIGN §5, M5): to free a slot, the oldest running ragdoll that is calm or has run >= minAge, so a
// body is never frozen mid-fall. start[i]: when rags[i] started, in the same unit as now and minAge (the DLL passes
// ms, so integer times compare exactly). Returns its index, or -1 (the new death keeps its canned clip).
inline int PickFreeze(const Ragdoll* const* rags, const double* start, int n, double now, double minAge)
{
    int pick = -1;
    for (int i = 0; i < n; ++i) {
        if (rags[i]->Running() && (rags[i]->Calm() || now - start[i] >= minAge) && (pick < 0 || start[i] < start[pick])) {
            pick = i;
        }
    }
    return pick;
}

} // namespace rd
