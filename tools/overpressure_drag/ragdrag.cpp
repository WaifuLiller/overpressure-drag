// Ragdoll for dragged bodies. The game access follows Euphoria Ragdolls' adapter (plugin/Plugin.cpp, MIT, see
// rd/LICENSE; its docs/FINDINGS.md §4 for where bones are overridden):
// - Human_Client::Update pre: this frame's game dt (ms, 0 while paused).
// - KHM::CAnimationManager::UpdateTransforms(-1) post, for the anim manager of a body we hold: step the physics, move
//   the client entity to the pelvis, then write matGlobal = inverse(entity) · ragdoll bone, the skin matrices and the
//   attachments (the weapon). Runs before UpdateRenderData in Entity_Client::Update, so what is drawn is ours.
// Euphoria skips incapacitated humans (health -10000), so the two never drive the same body.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "../shared/opfx_log.h"   /* LOGV: the detailed log */

#include <cmath>
#include <cstring>
#include <algorithm>
#include <vector>

#include "ragdrag.h"
#include "drag_hand.h" // 0.20: the dragger's left hand, posed in the same post-hook
#include "rd/ragdoll.h"
#include "rd/skeleton.h"
#include "../shared/opfx_fovlock.h" // ray tests under the shared line-of-sight lock
#include "../shared/opfx_phys.h" // 0.16.0: the shared physics world (door boxes in, limb capsules out)

using rd::Mat34;
using rd::Vec3;

namespace {

const DK2ML_API* api;
RagPlaceFn g_place, g_settled;

constexpr float kEase = 0.6f;       // s: from where the chest top is at the grab to the hold point
constexpr float kSnagDist = 0.30f;  // m: the chest top this far from the hand ...
constexpr float kSnagTime = 0.35f;  // s: ... for this long is a snag
constexpr float kUnsnagTime = 0.6f; // s: walls off for this long
constexpr float kIncap = -10000.0f;
// the hand's compliance (m/N) from the firmness setting: 1 → 2e-4 (loose), 5 → 2e-5, 10 → 0 (rigid)
double Compliance(float firm)
{
    if (firm >= 9.99f) return 0;
    return 2e-4 * std::pow(0.1, (firm - 1) / 4.0);
}

// offsets (GetFieldOffset), resolved in rag_init
int32_t o_health, o_origin, o_left, o_up, o_fwd, o_scale, o_animMgr, o_colIndex, o_template;
int32_t o_numNodes, o_nodes, o_attach, o_invBind, o_skin, o_nLocal, o_nGlobal, o_nName, o_nParent, o_ssStr;
int32_t o_lnElements, o_lnSize, o_lnList, o_gcCollision;
int32_t o_rpOrigin, o_rpDir, o_rpDist, o_rpFlags, o_rpIgnore, o_rpFilter, o_rrDist, o_rrNormal;
uint32_t nodeSize, rpSize, rrSize;
uint32_t colMask;
void** g_pGameClient;
const uint8_t* dummyRoot;
const void* const* humanTemplateType;
uint8_t* clientList;
using RaycastFn = bool (*)(const void* cw, const void* params, void* result);
RaycastFn raycastClosestHit;
void* fnUpdateTransforms;
void* fnHumanUpdate;

template <class T> T& F(const void* base, int32_t off) { return *reinterpret_cast<T*>(const_cast<char*>(static_cast<const char*>(base)) + off); }
Vec3 V(const void* e, int32_t off) { return F<Vec3>(e, off); }

int g_dtMs = 0;

char* NodeAt(void* sk, int i) { return static_cast<char*>(sk) + o_nodes + i * int(nodeSize); }
const char* NodeName(const char* node) { return node + o_nName + o_ssStr; }
Mat34& NGlobal(char* node) { return F<Mat34>(node, o_nGlobal); }
Mat34& NLocal(char* node) { return F<Mat34>(node, o_nLocal); }

Mat34 EntityTr(const void* h) { return rd::EntityMatrix(V(h, o_left), V(h, o_up), V(h, o_fwd), F<float>(h, o_scale), V(h, o_origin)); }

int FindNode(void* sk, const char* name)
{
    int n = F<int32_t>(sk, o_numNodes);
    for (int i = 0; i < n; ++i) {
        if (std::strncmp(NodeName(NodeAt(sk, i)), name, 47) == 0) return i;
    }
    return -1;
}

bool ParentIndices(void* sk, int n, int* parent)
{
    const char* base = NodeAt(sk, 0);
    for (int i = 0; i < n; ++i) {
        const char* p = static_cast<const char*>(F<void*>(NodeAt(sk, i), o_nParent));
        if (p == reinterpret_cast<const char*>(dummyRoot)) { parent[i] = rd::kRootParent; continue; }
        ptrdiff_t d = p - base;
        if (!p || d < 0 || d % nodeSize != 0 || d / nodeSize >= n) return false;
        parent[i] = int(d / nodeSize);
    }
    return rd::ValidateParents(parent, n);
}

// Biped bone names (Euphoria FINDINGS §4, §11)
const char* const kSeg[rd::kSegCount][2] = {
    {"Bip001 Pelvis", "Bip001 Spine"},         {"Bip001 Spine", "Bip001 Spine1"},
    {"Bip001 Spine1", "Bip001 Neck"},          {"Bip001 Head", "Bip001 HeadNub"},
    {"Bip001 L UpperArm", "Bip001 L Forearm"}, {"Bip001 L Forearm", "Bip001 L Hand"},
    {"Bip001 R UpperArm", "Bip001 R Forearm"}, {"Bip001 R Forearm", "Bip001 R Hand"},
    {"Bip001 L Thigh", "Bip001 L Calf"},       {"Bip001 L Calf", "Bip001 L Foot"},
    {"Bip001 R Thigh", "Bip001 R Calf"},       {"Bip001 R Calf", "Bip001 R Foot"},
};

bool BuildMap(void* sk, rd::BoneMap* map, const char** missing)
{
    for (int s = 0; s < rd::kSegCount; ++s) {
        map->start[s] = FindNode(sk, kSeg[s][0]);
        map->end[s] = FindNode(sk, kSeg[s][1]);
        if (map->start[s] < 0 || map->end[s] < 0) { *missing = map->start[s] < 0 ? kSeg[s][0] : kSeg[s][1]; return false; }
    }
    const struct { const char* bone; rd::Seg seg; } followers[] = {
        {"Bip001", rd::Pelvis}, {"Bip001 Neck", rd::Chest}, {"Bip001 L Clavicle", rd::Chest}, {"Bip001 R Clavicle", rd::Chest},
        {"Bip001 L Hand", rd::ForearmL}, {"Bip001 R Hand", rd::ForearmR}, {"Bip001 L Foot", rd::CalfL}, {"Bip001 R Foot", rd::CalfR}};
    map->followers.clear();
    for (const auto& f : followers) {
        int b = FindNode(sk, f.bone);
        if (b >= 0) map->followers.push_back({b, f.seg});
    }
    for (auto& e : map->extraContacts) e.clear();
    int toeL = FindNode(sk, "Bip001 L Toe0"), toeR = FindNode(sk, "Bip001 R Toe0");
    if (toeL >= 0) map->extraContacts[rd::CalfL].push_back(toeL);
    if (toeR >= 0) map->extraContacts[rd::CalfR].push_back(toeR);
    return true;
}

// Ray filter: skip humans (the dragger, other operators: moving capsules would wedge limbs), block solid and
// movement-blocking shapes. Same test as Euphoria's RayFilter.
int RayFilter(const void* entity, unsigned shapeFlags, void*)
{
    const uint8_t* tmpl = entity && o_template >= 0 ? F<const uint8_t*>(entity, o_template) : nullptr;
    if (tmpl && humanTemplateType) {
        using GetTypeFn = const void* (*)(const void*);
        GetTypeFn getType = (*reinterpret_cast<GetTypeFn const* const*>(tmpl))[0];
        if (getType(tmpl) == *humanTemplateType) return 0;
    }
    return (shapeFlags & colMask) ? 2 : 0;
}

struct GameWorld : rd::World {
    const void* self = nullptr;
    bool Raycast(rd::V3 from, rd::V3 dir, double maxDist, double* t, rd::V3* n) const override
    {
        void* gc = *g_pGameClient;
        const void* cw = gc ? F<const void*>(gc, o_gcCollision) : nullptr;
        if (!cw) return false;
        alignas(16) static uint8_t params[512], result[512];
        std::memset(params, 0, rpSize);
        std::memset(result, 0, rrSize);
        F<Vec3>(params, o_rpOrigin) = {float(from.x), float(from.y), float(from.z)};
        F<Vec3>(params, o_rpDir) = {float(dir.x), float(dir.y), float(dir.z)};
        F<float>(params, o_rpDist) = float(maxDist);
        F<uint32_t>(params, o_rpFlags) = colMask;
        F<uint32_t>(params, o_rpIgnore) = self ? F<uint32_t>(self, o_colIndex) : 0xffffffffu;
        if (o_rpFilter >= 0) F<void*>(params, o_rpFilter) = reinterpret_cast<void*>(&RayFilter);
        hitDynamic = false;
        if (!raycastClosestHit(cw, params, result)) return false;
        Vec3 nn = F<Vec3>(result, o_rrNormal);
        *t = F<float>(result, o_rrDist);
        *n = {nn.x, nn.y, nn.z};
        return true;
    }
};

constexpr int kMaxNodes = 256;

struct Body {
    void* human = nullptr;  // Human_Client
    void* am = nullptr;     // its CAnimationManager (= skeleton)
    int n = 0;
    int parent[kMaxNodes];
    rd::BoneMap map;
    rd::Ragdoll rag;
    bool held = false;
    float draggerX = 0, draggerZ = 0, heldFor = 0;
    float anchorX = 0, anchorZ = 0; bool hasAnchor = false; // where the hand goes: on the dragger's path (0.11.1)
    rd::V3 holdStart;
    double floorY = 0;
    float face[2] = {0, 1};
    float snagFor = 0, unsnagFor = 0;
    int unsnags = 0, recoveriesLogged = 0;
    bool settled = true; // released and reported at rest (true until first released)
    bool stepped = false; // the game's own animation update stepped it since the last rag_frame
    float placedAt[2] = {1e9f, 1e9f}; // 0.25.0 (code check 10): where its entity was last placed (asleep and still: not again)
    bool failLogged = false;
    std::vector<rd::StaticCapsule> pubPrev; double pubT = 0; // 0.16.0: its limbs last published (their velocity)
    // 0.24.6 probe: bodies jump a little as the ragdoll takes over: every bone's world position, frame to frame, for the
    // first frames (from the animated pose it started from)
    int probeFrames = -1; Vec3 probeW[kMaxNodes]; Vec3 probeOrg;
    // 0.24.7: the drawn pose eases from the animated pose it started from into the ragdoll's over kBlendIn (the probes
    // showed heads, hands and feet snapping 0.2 m in the first two frames: the solver forcing joints the downed pose had
    // bent past their limits back at once). The physics runs from the first frame; only what is drawn eases in.
    Mat34 startW[kMaxNodes]; float age = 0; bool blending = false;
    // Drag 0.29.0: a replay's body, shown in the poses the mission recorded (rag_play): no physics, nothing reported
    bool play = false;
};
constexpr float kBlendIn = 0.3f;
struct Q4 { float x, y, z, w; };
static float Det3(const Mat34& m) { return rd::Dot(rd::Cross(m.Col(0), m.Col(1)), m.Col(2)); }
static Q4 MatQ(const Mat34& m, float* scale)
{
    Vec3 c0 = m.Col(0), c1 = m.Col(1), c2 = m.Col(2);
    float s0 = rd::Length(c0), s1 = rd::Length(c1), s2 = rd::Length(c2);
    *scale = (s0 + s1 + s2) / 3.0f;
    float r00 = c0.x / s0, r10 = c0.y / s0, r20 = c0.z / s0, r01 = c1.x / s1, r11 = c1.y / s1, r21 = c1.z / s1, r02 = c2.x / s2, r12 = c2.y / s2, r22 = c2.z / s2;
    float tr = r00 + r11 + r22; Q4 q;
    if (tr > 0) { float k = std::sqrt(tr + 1.0f) * 2; q.w = 0.25f * k; q.x = (r21 - r12) / k; q.y = (r02 - r20) / k; q.z = (r10 - r01) / k; }
    else if (r00 > r11 && r00 > r22) { float k = std::sqrt(1.0f + r00 - r11 - r22) * 2; q.w = (r21 - r12) / k; q.x = 0.25f * k; q.y = (r01 + r10) / k; q.z = (r02 + r20) / k; }
    else if (r11 > r22) { float k = std::sqrt(1.0f + r11 - r00 - r22) * 2; q.w = (r02 - r20) / k; q.x = (r01 + r10) / k; q.y = 0.25f * k; q.z = (r12 + r21) / k; }
    else { float k = std::sqrt(1.0f + r22 - r00 - r11) * 2; q.w = (r10 - r01) / k; q.x = (r02 + r20) / k; q.y = (r12 + r21) / k; q.z = 0.25f * k; }
    return q;
}
static Mat34 QMat(Q4 q, float sc, Vec3 t)
{
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z, xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z, wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat34 m;
    m.m[0][0] = (1 - 2 * (yy + zz)) * sc; m.m[0][1] = 2 * (xy - wz) * sc; m.m[0][2] = 2 * (xz + wy) * sc; m.m[0][3] = t.x;
    m.m[1][0] = 2 * (xy + wz) * sc; m.m[1][1] = (1 - 2 * (xx + zz)) * sc; m.m[1][2] = 2 * (yz - wx) * sc; m.m[1][3] = t.y;
    m.m[2][0] = 2 * (xz - wy) * sc; m.m[2][1] = 2 * (yz + wx) * sc; m.m[2][2] = (1 - 2 * (xx + yy)) * sc; m.m[2][3] = t.z;
    return m;
}
// a to b by w: rotation (shortest way, normalised), scale and position. A mirrored or degenerate bone isn't blended.
static Mat34 BlendM(const Mat34& a, const Mat34& b, float w)
{
    if (Det3(a) <= 1e-6f || Det3(b) <= 1e-6f) return b;
    float sa, sb; Q4 qa = MatQ(a, &sa), qb = MatQ(b, &sb);
    if (qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w < 0) { qb.x = -qb.x; qb.y = -qb.y; qb.z = -qb.z; qb.w = -qb.w; }
    Q4 q = { qa.x + (qb.x - qa.x) * w, qa.y + (qb.y - qa.y) * w, qa.z + (qb.z - qa.z) * w, qa.w + (qb.w - qa.w) * w };
    float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w); if (l < 1e-6f) return b;
    q.x /= l; q.y /= l; q.z /= l; q.w /= l;
    Vec3 ta = a.Translation(), tb = b.Translation();
    return QMat(q, sa + (sb - sa) * w, ta + (tb - ta) * w);
}
static int g_probeBodies;
static void ProbeLog(Body* b, const char* when)
{
    Mat34 tr = EntityTr(b->human);
    int worst = -1, lowest = -1; float worstD = 0, sum = 0, lowY = 1e9f;
    for (int i = 0; i < b->n; ++i) {
        Vec3 w = rd::TransformPoint(tr, NGlobal(NodeAt(b->am, i)).Translation());
        float dx = w.x - b->probeW[i].x, dy = w.y - b->probeW[i].y, dz = w.z - b->probeW[i].z, d = std::sqrt(dx * dx + dy * dy + dz * dz);
        sum += d; if (d > worstD) { worstD = d; worst = i; }
        if (w.y < lowY) { lowY = w.y; lowest = i; }
        b->probeW[i] = w;
    }
    Vec3 o = V(b->human, o_origin);
    float ox = o.x - b->probeOrg.x, oy = o.y - b->probeOrg.y, oz = o.z - b->probeOrg.z;
    LOGV("ragdoll probe %s: bones moved up to %.3f m (%s), %.3f on average; the entity moved %.3f m (%.3f up); lowest bone %s %.3f m above the floor",
         when, worstD, worst >= 0 ? NodeName(NodeAt(b->am, worst)) : "-", b->n ? sum / b->n : 0.0f,
         std::sqrt(ox * ox + oy * oy + oz * oz), oy, lowest >= 0 ? NodeName(NodeAt(b->am, lowest)) : "-", lowY - float(b->floorY));
    b->probeOrg = o;
}
std::vector<Body*> g_bodies; // up to kMaxBodies, for the mission
constexpr size_t kMaxBodies = 16;

bool InList(const void* h)
{
    uint8_t* n = *reinterpret_cast<uint8_t**>(clientList + 8);
    for (int guard = 0; n && n != clientList && guard < 4096; ++guard) {
        if (*reinterpret_cast<void**>(n + 24) == h) return true;
        n = *reinterpret_cast<uint8_t**>(n + 8);
    }
    return false;
}

Body* Find(const void* h)
{
    for (Body* b : g_bodies) if (b->human == h) return b;
    return nullptr;
}

void Drop(Body* b, const char* why)
{
    LOGV("ragdoll drop (%s)", why);
    for (size_t i = 0; i < g_bodies.size(); ++i) {
        if (g_bodies[i] == b) { g_bodies.erase(g_bodies.begin() + i); break; }
    }
    delete b;
}

void WriteGlobals(void* sk, int n, const Mat34* global)
{
    for (int i = 0; i < n; ++i) NGlobal(NodeAt(sk, i)) = global[i];
    const Mat34* invBind = reinterpret_cast<const Mat34*>(static_cast<char*>(sk) + o_invBind);
    Mat34* skin = reinterpret_cast<Mat34*>(static_cast<char*>(sk) + o_skin);
    rd::SkinMatrices(global, invBind, n, skin);
    char* list = static_cast<char*>(sk) + o_attach;
    char* att = static_cast<char*>(F<void*>(list, o_lnList));
    int count = F<int32_t>(list, o_lnElements);
    if (!att || count < 0 || count > F<int32_t>(list, o_lnSize)) return;
    const char* base = NodeAt(sk, 0);
    const ptrdiff_t stride = nodeSize;
    for (int a = 0; a < count; ++a) {
        char* node = att + a * stride;
        const char* p = static_cast<const char*>(F<void*>(node, o_nParent));
        ptrdiff_t d = p - base, e = p - att;
        if (p && ((d >= 0 && d % stride == 0 && d / stride < n) || (e >= 0 && e % stride == 0 && e / stride < count) ||
                  p == reinterpret_cast<const char*>(dummyRoot))) {
            NGlobal(node) = rd::Mul(NGlobal(const_cast<char*>(p)), NLocal(node));
        }
    }
}

void WritePose(Body& b, void* sk)
{
    static Mat34 world[kMaxNodes], local[kMaxNodes], global[kMaxNodes];
    static bool driven[kMaxNodes];
    bool ok = false;
    Mat34 trInv = rd::Inverse(EntityTr(b.human), &ok);
    if (!ok) return;
    b.rag.BoneWorld(world, driven);
    if (b.blending) {   // 0.24.7: eased in from the animated pose
        float w = b.age >= kBlendIn ? 1.0f : b.age / kBlendIn; w = w * w * (3 - 2 * w);
        if (w >= 1.0f) b.blending = false;
        else for (int i = 0; i < b.n; ++i) if (driven[i]) world[i] = BlendM(b.startW[i], world[i], w);
    }
    for (int i = 0; i < b.n; ++i) {
        char* node = NodeAt(sk, i);
        local[i] = NLocal(node);
        global[i] = driven[i] ? rd::Mul(trInv, world[i]) : NGlobal(node);
    }
    const Mat34 root = NGlobal(const_cast<char*>(reinterpret_cast<const char*>(dummyRoot)));
    rd::RecomputeGlobals(b.parent, b.n, local, driven, root, global);
    WriteGlobals(sk, b.n, global);
}

// 0.16.0: doors as obstacles. overpressure_doors shares every thrown door and every door loose on its hinges as a box (the
// shared physics world); rd has capsules only, so each door near the body becomes a grid of thin capsules in the plane
// of its slab (as thick as the door): lines along its width every 0.2 m up its height, and lines up its height every
// 0.25 m across its width. A door moved since the last frame pushes the body out softly (the solver's depenetration
// limit); a loose door pushed by the body swings away (overpressure_doors reads our limbs back). Off while the body is unsnagging.
std::vector<rd::StaticCapsule> g_obs;
OpfxPhysBox g_boxes[OPFX_PHYS_MAXBOX];
void DoorObstacles(Body* b, std::vector<rd::StaticCapsule>& out)
{
    out.clear();
    if (!g_rag.doors || b->unsnagFor > 0) return;
    int n = opfx_phys_get_boxes(g_boxes, OPFX_PHYS_MAXBOX, 0.5);
    if (n <= 0) return;
    rd::V3 pel = b->rag.PelvisPos();
    for (int i = 0; i < n; ++i) {
        const OpfxPhysBox& x = g_boxes[i];
        rd::V3 c{x.c[0], x.c[1], x.c[2]};
        double he[3] = {x.he[0], x.he[1], x.he[2]};
        if (rd::Len(c - pel) > std::sqrt(he[0] * he[0] + he[1] * he[1] + he[2] * he[2]) + 1.5) continue; // too far to touch
        rd::V3 A[3];
        for (int k = 0; k < 3; ++k) A[k] = {x.ax[k][0], x.ax[k][1], x.ax[k][2]};
        int k = he[0] <= he[1] && he[0] <= he[2] ? 0 : he[1] <= he[2] ? 1 : 2; // through its face
        // the long side in the slab (the door's height when it stands) and the short one (its width)
        int u = (k + 1) % 3, w = (k + 2) % 3;
        if (he[u] < he[w]) std::swap(u, w);
        double r = std::max(he[k], 0.025);
        int nu = std::max(2, int(std::ceil(2 * he[u] / 0.2)) + 1), nw = std::max(2, int(std::ceil(2 * he[w] / 0.25)) + 1);
        for (int t = 0; t < nu; ++t) { // across the width, stacked up the height
            rd::V3 o = c + A[u] * (-he[u] + 2 * he[u] * t / (nu - 1));
            out.push_back({o - A[w] * he[w], o + A[w] * he[w], r});
        }
        for (int t = 0; t < nw; ++t) { // up the height, side by side across the width
            rd::V3 o = c + A[w] * (-he[w] + 2 * he[w] * t / (nw - 1));
            out.push_back({o - A[u] * he[u], o + A[u] * he[u], r});
        }
    }
}

int HumanUpdatePre(DK2ML_Regs* r, void*)
{
    g_dtMs = int(int32_t(r->rdx));
    return DK2ML_CALL_ORIGINAL;
}
int UpdateTransformsPre(DK2ML_Regs* r, void*)
{
    r->scratch[0] = r->rcx;
    r->scratch[1] = r->rdx;
    return DK2ML_CALL_ORIGINAL;
}
// One step of a body: physics, the client entity to the pelvis, the bones. False: it was dropped.
bool StepBody(Body* b, void* am);
void UpdateTransformsPost(DK2ML_Regs* r, void*)
{
    if (int(int32_t(r->scratch[1])) != -1) return; // hot path
    void* am = reinterpret_cast<void*>(r->scratch[0]);
    hand_post(am); // 0.20: a dragger's skeleton (a body is never a dragger)
    if (g_bodies.empty()) return;
    Body* b = nullptr;
    for (Body* x : g_bodies) if (x->am == am) { b = x; break; }
    if (!b) return;
    if (StepBody(b, am)) b->stepped = true;
}
bool StepBody(Body* b, void* am)
{
    if (!InList(b->human) || F<void*>(b->human, o_animMgr) != am) { Drop(b, "gone"); return false; }
    if (F<float>(b->human, o_health) != kIncap) { Drop(b, "no longer incapacitated"); return false; } // Euphoria takes a real death
    if (F<int32_t>(am, o_numNodes) != b->n) { Drop(b, "skeleton changed"); return false; }
    if (b->play) { // Drag 0.29.0: a replay: the pose rag_play set, the entity at its pelvis (as below), the bones
        rd::V3 p = b->rag.PelvisPos(), h = b->rag.HoldPoint();
        double fx = h.x - p.x, fz = h.z - p.z, fl = std::sqrt(fx * fx + fz * fz);
        if (fl > 0.05) { b->face[0] = float(fx / fl); b->face[1] = float(fz / fl); }
        float fwd[3] = {b->face[0], 0, b->face[1]};
        if (std::fabs(float(p.x) - b->placedAt[0]) >= 0.005f || std::fabs(float(p.z) - b->placedAt[1]) >= 0.005f) {
            g_place(b->human, float(p.x), float(p.z), fwd); b->placedAt[0] = float(p.x); b->placedAt[1] = float(p.z);
        }
        WritePose(*b, am);
        return true;
    }
    const double dt = g_dtMs / 1000.0;
    if (b->held && dt > 0) {
        // the hand: kReach in front of the dragger towards the body, kHoldH above the floor, eased in from the grab
        rd::V3 hp = b->rag.HoldPoint();
        double dx = hp.x - b->draggerX, dz = hp.z - b->draggerZ, dl = std::sqrt(dx * dx + dz * dz);
        if (dl < 1e-3) { dx = b->face[0]; dz = b->face[1]; dl = 1; }
        rd::V3 want{b->draggerX + dx / dl * g_rag.holdReach, b->floorY + g_rag.holdHeight, b->draggerZ + dz / dl * g_rag.holdReach};
        // Pulled straight at the dragger, a body round a corner is pulled into the wall and pinned there. The hand goes
        // to the point holdReach back along the path the dragger walked instead: the body follows round the corner.
        if (g_rag.followPath && b->hasAnchor) want = {b->anchorX, b->floorY + g_rag.holdHeight, b->anchorZ};
        b->heldFor += float(dt);
        double e = b->heldFor >= kEase ? 1.0 : b->heldFor / kEase;
        e = e * e * (3 - 2 * e);
        rd::V3 target = b->holdStart + (want - b->holdStart) * e;
        b->rag.Hold(target, Compliance(g_rag.firmness));
        // snagged: the chest top stays well short of the hand. Walls off for a moment so it slips past the corner.
        b->snagFor = rd::Len(hp - target) > kSnagDist && b->heldFor > kEase ? b->snagFor + float(dt) : 0;
        if (g_rag.unsnag && b->snagFor > kSnagTime && b->unsnagFor <= 0) {
            b->unsnagFor = kUnsnagTime;
            b->snagFor = 0;
            if (++b->unsnags <= 20) LOGV("ragdoll snagged (%.2f m short): walls off for %.1f s", rd::Len(hp - target), kUnsnagTime);
        }
    }
    if (dt > 0) {
        b->unsnagFor = b->unsnagFor > 0 ? b->unsnagFor - float(dt) : 0;
        b->rag.SetFloorOnly(b->unsnagFor > 0);
        b->rag.SetLimbsFloorOnly(b->held && g_rag.limbsThroughWalls); // limbs catch in tight spots: only while dragged
        GameWorld world;
        world.self = b->human;
        DoorObstacles(b, g_obs);
        b->rag.Step(dt, &world, g_obs.empty() ? nullptr : &g_obs);
        if (b->rag.Recoveries() > b->recoveriesLogged) {
            b->recoveriesLogged = b->rag.Recoveries();
            if (b->recoveriesLogged <= 20) {
                int seg; double v;
                const char* why = b->rag.FailReason(&seg, &v);
                LOGV("ragdoll blow-up undone #%d (%s seg %d value %.1f, held %d)", b->recoveriesLogged, why, seg, v, int(b->held));
            }
        }
        if (b->rag.Failed()) {
            int seg; double v;
            const char* why = b->rag.FailReason(&seg, &v);
            api->Log("ragdoll failed (%s seg %d value %.1f)", why, seg, v);
            Drop(b, "failed");
            return false;
        }
    }
    if (dt > 0) b->age += float(dt);   // 0.24.7: the blend-in's clock
    // the client entity sits at the pelvis, facing from the pelvis to the chest top (head end)
    rd::V3 p = b->rag.PelvisPos(), h = b->rag.HoldPoint();
    double fx = h.x - p.x, fz = h.z - p.z, fl = std::sqrt(fx * fx + fz * fz);
    if (fl > 0.05) { b->face[0] = float(fx / fl); b->face[1] = float(fz / fl); }
    float fwd[3] = {b->face[0], 0, b->face[1]};
    // 0.25.0 (code check 10): a body at rest that hasn't moved isn't placed again (each placement waits on the shared lock)
    const bool still = !b->held && b->settled && b->rag.Asleep() && std::fabs(float(p.x) - b->placedAt[0]) < 0.01f && std::fabs(float(p.z) - b->placedAt[1]) < 0.01f;
    if (!still) { g_place(b->human, float(p.x), float(p.z), fwd); b->placedAt[0] = float(p.x); b->placedAt[1] = float(p.z); }
    if (!b->held && !b->settled && b->rag.Asleep()) {
        b->settled = true;
        g_settled(b->human, float(p.x), float(p.z), fwd);
    }
    WritePose(*b, am);
    if (b->probeFrames >= 0 && b->probeFrames < 8) { char w[24]; snprintf(w, sizeof w, "frame %d", b->probeFrames + 1); ProbeLog(b, w); b->probeFrames++; }
    return true;
}

// 0.16.0: every ragdoll's limbs into the shared physics world (for overpressure_doors and overpressure_brass), each with its velocity
// since the last frame. Bodies at rest stay in it (still in the way); none when the setting is off.
void PublishLimbs()
{
    static std::vector<OpfxPhysCap> out;
    static std::vector<rd::StaticCapsule> now;
    out.clear();
    const double t = opfx_phys_now();
    if (g_rag.doors) {
        for (Body* b : g_bodies) {
            now.clear();
            b->rag.AppendWorldCapsules(now);
            const double dt = t - b->pubT;
            const bool vel = b->pubPrev.size() == now.size() && dt > 1e-3 && dt < 0.2;
            for (size_t i = 0; i < now.size() && out.size() < OPFX_PHYS_MAXCAP; ++i) {
                const rd::StaticCapsule& c = now[i];
                OpfxPhysCap p{};
                p.a[0] = float(c.a.x); p.a[1] = float(c.a.y); p.a[2] = float(c.a.z);
                p.b[0] = float(c.b.x); p.b[1] = float(c.b.y); p.b[2] = float(c.b.z);
                p.r = float(c.radius);
                if (vel) {
                    rd::V3 v = ((c.a + c.b) - (b->pubPrev[i].a + b->pubPrev[i].b)) * (0.5 / dt);
                    p.v[0] = float(v.x); p.v[1] = float(v.y); p.v[2] = float(v.z);
                }
                p.body = uint32_t(reinterpret_cast<uintptr_t>(b->human) >> 4);
                out.push_back(p);
            }
            b->pubPrev = now; b->pubT = t;
        }
    }
    opfx_phys_put_caps(out.data(), int(out.size()));
}

} // namespace

// A human hidden in the fog of war isn't animated, so KHM::CAnimationManager::UpdateTransforms (where a ragdoll is
// stepped) doesn't run for it: the body stood still while hidden and snapped to the hand when it showed again. Any body
// the game didn't step since the last call is stepped here, with the game's own frame time (0 while paused).
void rag_frame()
{
    for (size_t i = 0; i < g_bodies.size();) {
        Body* b = g_bodies[i];
        bool keep = true;
        if (!b->stepped) {
            void* am = InList(b->human) ? F<void*>(b->human, o_animMgr) : nullptr;
            keep = am == b->am ? StepBody(b, am) : (Drop(b, "gone"), false);
        }
        if (keep) { b->stepped = false; ++i; }
    }
    PublishLimbs();
}

RagSettings g_rag;

bool rag_init(const DK2ML_API* a, RagPlaceFn place, RagPlaceFn settled)
{
    api = a;
    g_place = place;
    g_settled = settled;
    auto fo = [](const char* t, const char* f) { return api->GetFieldOffset(t, f); };
    o_health = fo("Entity_Common", "m_health"); o_origin = fo("Entity_Common", "m_origin");
    o_left = fo("Entity_Common", "m_left"); o_up = fo("Entity_Common", "m_up"); o_fwd = fo("Entity_Common", "m_forward");
    o_scale = fo("Entity_Common", "m_scale"); o_colIndex = fo("Entity_Common", "m_collisionEntityIndex");
    o_template = fo("Entity_Common", "m_pTemplate"); o_animMgr = fo("Entity_Client", "m_pAnimManager");
    o_numNodes = fo("KHM::sSkeleton", "numNodes"); o_nodes = fo("KHM::sSkeleton", "nodes");
    o_attach = fo("KHM::sSkeleton", "lAttachments"); o_invBind = fo("KHM::sSkeleton", "matInitialGlobalInv");
    o_skin = fo("KHM::sSkeleton", "nodeMatrices");
    o_nLocal = fo("KHM::sSkeletonNode", "matLocal"); o_nGlobal = fo("KHM::sSkeletonNode", "matGlobal");
    o_nName = fo("KHM::sSkeletonNode", "sNodeName"); o_nParent = fo("KHM::sSkeletonNode", "pParent");
    o_ssStr = fo("StaticString<48>", "m_szString");
    o_lnElements = fo("List<KHM::sSkeletonNode>", "m_elements"); o_lnSize = fo("List<KHM::sSkeletonNode>", "m_size");
    o_lnList = fo("List<KHM::sSkeletonNode>", "m_list");
    o_gcCollision = fo("GameCommon", "m_pCollisionWorld");
    o_rpOrigin = fo("CollisionWorld::sRaycastParams", "origin"); o_rpDir = fo("CollisionWorld::sRaycastParams", "unitDir");
    o_rpDist = fo("CollisionWorld::sRaycastParams", "distance"); o_rpFlags = fo("CollisionWorld::sRaycastParams", "flags");
    o_rpIgnore = fo("CollisionWorld::sRaycastParams", "ignoreEntity");
    o_rpFilter = fo("CollisionWorld::sRaycastParams", "pFilterCallback");
    o_rrDist = fo("CollisionWorld::sRaycastResult", "distance"); o_rrNormal = fo("CollisionWorld::sRaycastResult", "normal");
    nodeSize = api->GetTypeSize("KHM::sSkeletonNode");
    rpSize = api->GetTypeSize("CollisionWorld::sRaycastParams"); rrSize = api->GetTypeSize("CollisionWorld::sRaycastResult");
    int64_t solid = 0, block = 0;
    bool enums = api->GetEnumValue("eCollisionFlags", "COL_SOLID", &solid) == DK2ML_OK &&
                 api->GetEnumValue("eCollisionFlags", "COL_MOVEMENT_BLOCK", &block) == DK2ML_OK;
    colMask = uint32_t(solid | block);
    g_pGameClient = static_cast<void**>(api->ResolveSymbol("g_pGameClient"));
    dummyRoot = static_cast<const uint8_t*>(api->ResolveSymbol("KHM::sSkeletonNode::dummyRoot"));
    humanTemplateType = static_cast<const void* const*>(api->ResolveSymbol("Human_Template::Type"));
    clientList = static_cast<uint8_t*>(api->ResolveSymbol("Human_Client::typeList"));
    raycastClosestHit = reinterpret_cast<RaycastFn>(api->ResolveSymbol("CollisionWorld::RaycastClosestHit"));
    /* 2026-12-08: every ray under the shared line-of-sight lock (see opfx_fovlock.h and overpressure_brass) */
    static RaycastFn s_raw; s_raw = raycastClosestHit;
    if (raycastClosestHit) raycastClosestHit = [](const void* cw, const void* p, void* r) { opfx_fov_acquire(); bool ok = s_raw(cw, p, r); opfx_fov_release(); return ok; };
    fnUpdateTransforms = api->ResolveSymbol("KHM::CAnimationManager::UpdateTransforms");
    fnHumanUpdate = api->ResolveSymbol("Human_Client::Update");
    const int32_t need[] = {o_health, o_origin, o_left, o_up, o_fwd, o_scale, o_colIndex, o_animMgr, o_numNodes, o_nodes,
                            o_attach, o_invBind, o_skin, o_nLocal, o_nGlobal, o_nName, o_nParent, o_ssStr, o_lnElements,
                            o_lnSize, o_lnList, o_gcCollision, o_rpOrigin, o_rpDir, o_rpDist, o_rpFlags, o_rpIgnore,
                            o_rrDist, o_rrNormal};
    int missing = -1;
    for (int i = 0; i < int(sizeof(need) / sizeof(need[0])); ++i) if (need[i] < 0) { missing = i; break; }
    if (missing >= 0 || !enums || !nodeSize || !rpSize || rpSize > 512 || !rrSize || rrSize > 512 || !g_pGameClient || !dummyRoot ||
        !clientList || !raycastClosestHit || !fnUpdateTransforms || !fnHumanUpdate || sizeof(Mat34) != api->GetTypeSize("Matrix3x4")) {
        api->Log("ragdoll drag off: missing field #%d, enums %d, sizes %u %u %u, symbols %p %p %p %p %p %p", missing, enums,
                 nodeSize, rpSize, rrSize, (void*)g_pGameClient, (void*)dummyRoot, (void*)clientList, (void*)raycastClosestHit,
                 fnUpdateTransforms, fnHumanUpdate);
        return false;
    }
    if (o_template < 0 || !humanTemplateType || o_rpFilter < 0) api->Log("ragdoll rays: no human filter (a name is missing)");
    if (api->CreateSafeHook(fnHumanUpdate, HumanUpdatePre, nullptr, nullptr) != DK2ML_OK || api->EnableHook(fnHumanUpdate) != DK2ML_OK ||
        api->CreateSafeHook(fnUpdateTransforms, UpdateTransformsPre, UpdateTransformsPost, nullptr) != DK2ML_OK ||
        api->EnableHook(fnUpdateTransforms) != DK2ML_OK) {
        api->Log("ragdoll drag off: hooks failed");
        return false;
    }
    g_bodies.reserve(kMaxBodies);
    return true;
}

// a ragdoll for this client human, started from its pose as drawn (in the list, not held); null: none
static Body* MakeBody(void* h)
{
    if (g_bodies.size() >= kMaxBodies)   // full: the oldest body lying at rest gives up its ragdoll (it goes back to the game's pose)
        for (Body* x : g_bodies) if (!x->held && x->settled) { Drop(x, "oldest body at rest, making room"); break; }
    if (g_bodies.size() >= kMaxBodies) { LOGV("ragdoll: %zu bodies already, using the plain drag", g_bodies.size()); return nullptr; }   // 0.25.0 (code check 11): Medical retries each tick
    void* am = F<void*>(h, o_animMgr);
    int n = am ? F<int32_t>(am, o_numNodes) : 0;
    if (n < 1 || n > kMaxNodes) { LOGV("ragdoll: no skeleton (%d nodes)", n); return nullptr; }
    Body* b = new Body;
    b->human = h; b->am = am; b->n = n;
    const char* missing = "";
    if (!ParentIndices(am, n, b->parent) || !BuildMap(am, &b->map, &missing)) {
        LOGV("ragdoll: skeleton not usable (missing %s)", missing);
        delete b;
        return nullptr;
    }
    static Mat34 bind[kMaxNodes], pose[kMaxNodes];
    const Mat34* invBind = reinterpret_cast<const Mat34*>(static_cast<char*>(am) + o_invBind);
    Mat34 tr = EntityTr(h);
    for (int i = 0; i < n; ++i) {
        bind[i] = rd::Inverse(invBind[i]);
        pose[i] = rd::Mul(tr, NGlobal(NodeAt(am, i)));
    }
    b->floorY = V(h, o_origin).y;
    rd::RagdollParams params;
    params.massKg *= std::pow(double(F<float>(h, o_scale)), 3.0);
    params.catchFall = false;
    if (!b->rag.Init(b->map, n, bind, pose, pose, 1.0 / 60, b->floorY, params)) {
        LOGV("ragdoll: Init rejected the skeleton");
        delete b;
        return nullptr;
    }
    for (int i = 0; i < n; ++i) b->startW[i] = pose[i];   // 0.24.7: what the blend-in starts from
    b->age = 0; b->blending = true;
    Vec3 f = V(h, o_fwd);
    b->face[0] = f.x; b->face[1] = f.z;
    g_bodies.push_back(b);
    return b;
}

bool rag_grab(void* h)
{
    if (Body* b = Find(h)) {
        if (b->play) return false; // Drag 0.29.0: a replay's body is the recording's
        b->held = true; b->heldFor = 0; b->holdStart = b->rag.HoldPoint();
        LOGV("ragdoll held again");
        return true;
    }
    Body* b = MakeBody(h);
    if (!b) return false;
    const int n = b->n;
    void* am = b->am;
    const Mat34 tr = EntityTr(h);
    b->held = true; b->heldFor = 0; b->holdStart = b->rag.HoldPoint();
    rd::V3 p = b->rag.PelvisPos();
    LOGV("ragdoll start: %d bones, pelvis %.2f m above the floor, chest top %.2f m", n, p.y - b->floorY, b->holdStart.y - b->floorY);
    if (OPFX_PROBE_LOGS && g_probeBodies < 8) {   // 0.24.6 probe (a tuning probe: off)
        g_probeBodies++; b->probeFrames = 0; b->probeOrg = V(h, o_origin);
        int lowest = -1; float lowY = 1e9f;
        for (int i = 0; i < n; ++i) { b->probeW[i] = rd::TransformPoint(tr, NGlobal(NodeAt(am, i)).Translation()); if (b->probeW[i].y < lowY) { lowY = b->probeW[i].y; lowest = i; } }
        LOGV("ragdoll probe start: entity at %.2f %.2f %.2f; the animated pose's lowest bone %s %.3f m above the floor (the floor is the entity's height)",
             b->probeOrg.x, b->probeOrg.y, b->probeOrg.z, lowest >= 0 ? NodeName(NodeAt(am, lowest)) : "-", lowY - float(b->floorY));
    }
    return true;
}

void rag_hold(void* h, float x, float z, const float* anchor)
{
    if (Body* b = Find(h)) {
        b->draggerX = x; b->draggerZ = z;
        b->hasAnchor = anchor != nullptr;
        if (anchor) { b->anchorX = anchor[0]; b->anchorZ = anchor[1]; }
    }
}

void rag_release(void* h)
{
    if (Body* b = Find(h)) { b->held = false; b->settled = false; b->unsnagFor = 0; b->rag.Release(); }
}

bool rag_pelvis(void* h, float* xz)
{
    Body* b = Find(h);
    if (!b) return false;
    rd::V3 p = b->rag.PelvisPos();
    xz[0] = float(p.x); xz[1] = float(p.z);
    return true;
}

bool rag_torso(void* h, float* xz)
{
    if (rag_pelvis(h, xz)) return true;
    // 0.13.1: any body, from its skeleton as drawn (Euphoria Ragdolls moves dead bodies by their bones and leaves the
    // entity where the person fell, so pools grew beside the body): halfway from the pelvis to the middle of the spine
    void* am = h ? F<void*>(h, o_animMgr) : nullptr;
    if (!am || o_nodes < 0 || o_nGlobal < 0) return false;
    int n = F<int32_t>(am, o_numNodes); if (n < 1 || n > 512) return false;
    int a = FindNode(am, "Bip001 Pelvis"), c = FindNode(am, "Bip001 Spine1");
    if (a < 0) return false;
    Mat34 e = EntityTr(h);
    Vec3 p = rd::TransformPoint(e, NGlobal(NodeAt(am, a)).Translation());
    if (c >= 0) { Vec3 q = rd::TransformPoint(e, NGlobal(NodeAt(am, c)).Translation()); p = (p + q) * 0.5f; }
    if (!(p.x == p.x) || !(p.z == p.z)) return false;
    xz[0] = p.x; xz[1] = p.z;
    return true;
}

void rag_reset()
{
    for (Body* b : g_bodies) delete b;
    g_bodies.clear();
}

// 0.15.0: where the dragger's hand holds the body (world x, y, z): the ragdoll's hold point (top of the chest), else
// (the plain drag, or a body not ours) the neck as drawn: the collar
bool rag_grip(void* h, float* xyz)
{
    if (Body* b = Find(h)) { rd::V3 p = b->rag.HoldPoint(); xyz[0] = float(p.x); xyz[1] = float(p.y); xyz[2] = float(p.z); return true; }
    void* am = h ? F<void*>(h, o_animMgr) : nullptr;
    if (!am || o_nodes < 0 || o_nGlobal < 0) return false;
    int n = F<int32_t>(am, o_numNodes); if (n < 1 || n > 512) return false;
    int k = FindNode(am, "Bip001 Neck"); if (k < 0) return false;
    Vec3 p = rd::TransformPoint(EntityTr(h), NGlobal(NodeAt(am, k)).Translation());
    xyz[0] = float(p.x); xyz[1] = float(p.y); xyz[2] = float(p.z);
    return true;
}

// ---- Drag 0.29.0: replays ----
int rag_bodies(void** humans, int max)
{
    int k = 0;
    for (Body* b : g_bodies) if (!b->play && k < max) humans[k++] = b->human;
    return k;
}

bool rag_pose(void* h, float* seg, bool* asleep)
{
    Body* b = Find(h);
    if (!b || b->play || !b->rag.Active()) return false;
    for (int s = 0; s < rd::kSegCount; ++s) {
        rd::V3 x; rd::Q q; b->rag.GetSegPose(s, &x, &q);
        float* o = seg + 7 * s;
        o[0] = float(x.x); o[1] = float(x.y); o[2] = float(x.z);
        o[3] = float(q.x); o[4] = float(q.y); o[5] = float(q.z); o[6] = float(q.w);
    }
    if (asleep) *asleep = !b->held && b->rag.Asleep();
    return true;
}

bool rag_play(void* h, const float* seg, float age)
{
    Body* b = Find(h);
    if (b && !b->play) return false; // a live ragdoll (not in a replay): leave it
    if (!b) {
        if (!InList(h) || F<float>(h, o_health) != kIncap) return false;
        b = MakeBody(h);
        if (!b) return false;
        b->play = true; b->settled = true; b->held = false;
        LOGV("replay: a recorded body's ragdoll pose shown (%d bones)", b->n);
    }
    for (int s = 0; s < rd::kSegCount; ++s) {
        const float* o = seg + 7 * s;
        b->rag.SetSegPose(s, rd::V3{o[0], o[1], o[2]}, rd::Q{o[3], o[4], o[5], o[6]});
    }
    // the blend from the game's pose, as at a grab, only when the replay is at the ragdoll's start (not skipped into)
    b->age = age;
    b->blending = age < kBlendIn;
    return true;
}

void rag_unplay(void* h)
{
    Body* b = Find(h);
    if (b && b->play) Drop(b, "replay: the game's own pose again");
}
