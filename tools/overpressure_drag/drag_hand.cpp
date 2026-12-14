/* OVERPRESSURE Drag 0.20: the dragger's left hand on the body they drag. Moved here from OVERPRESSURE Doors (its arm
 * posing, 0.1.43-0.1.95) on 2026-12-09: each feature lives in the mod it belongs to. The solver is Doors' own, kept as it
 * was (a two-bone arm solve searched over elbow swivel and finger direction, the wrist roll spread over the twist bones,
 * fingers opened towards the rest pose, the skins and attachments rewritten), with only the drag grip left in it.
 * The skeleton layout (bone names, where bones can be overridden before drawing) follows Euphoria Ragdolls' findings.
 * hand_frame (each frame): who is dragging and where their hand holds the body (rag_grip). hand_post (from ragdrag's
 * KHM::CAnimationManager::UpdateTransforms post): the arm posed after the game's own IK, before the renderer reads it. */
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../dk2ml_sdk/dk2ml.h"
#include "../shared/opfx_log.h"   /* LOGV: the detailed log */
#include "drag_hand.h"

namespace {
const DK2ML_API* api;
template <class T> T& F(void* base, int32_t off) { return *(T*)((unsigned char*)base + off); }
int32_t o_id = -1, o_origin = -1, o_left = -1, o_up = -1, o_fwd = -1, o_scale = -1, o_health = -1;
struct V3 { float x, y, z; };
V3 v3(float x, float y, float z) { V3 r = { x, y, z }; return r; }
V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
float len(V3 a) { return sqrtf(dot(a, a)); }
V3 norm(V3 a, V3 fb) { float l = len(a); return l > 1e-6f ? a * (1.0f / l) : fb; }
double now_s(void) { static LARGE_INTEGER f; LARGE_INTEGER c; if (!f.QuadPart) QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c); return (double)c.QuadPart / (double)f.QuadPart; }
float wrap_pi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }
unsigned char* find_by_id(unsigned char* list, uint32_t id)
{
    if (!list) return NULL;
    unsigned char* n = *(unsigned char**)(list + 8);
    for (int guard = 0; n && n != list && guard < 8192; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (e && *(uint32_t*)(e + o_id) == id) return e;
    }
    return NULL;
}
struct M34 { float m[3][4]; };
V3 m_pos(const M34& a) { return v3(a.m[0][3], a.m[1][3], a.m[2][3]); }
V3 m_xf(const M34& a, V3 p) { return v3(a.m[0][0] * p.x + a.m[0][1] * p.y + a.m[0][2] * p.z + a.m[0][3], a.m[1][0] * p.x + a.m[1][1] * p.y + a.m[1][2] * p.z + a.m[1][3], a.m[2][0] * p.x + a.m[2][1] * p.y + a.m[2][2] * p.z + a.m[2][3]); }
V3 m_xv(const M34& a, V3 p) { return v3(a.m[0][0] * p.x + a.m[0][1] * p.y + a.m[0][2] * p.z, a.m[1][0] * p.x + a.m[1][1] * p.y + a.m[1][2] * p.z, a.m[2][0] * p.x + a.m[2][1] * p.y + a.m[2][2] * p.z); }
M34 m_mul(const M34& a, const M34& b)
{
    M34 o;
    for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) {
        float v = 0; for (int k = 0; k < 3; k++) v += a.m[r][k] * b.m[k][c];
        o.m[r][c] = v + (c == 3 ? a.m[r][3] : 0.0f);
    }
    return o;
}
bool m_inv(const M34& a, M34* o)
{
    const float(*m)[4] = a.m;
    float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1], c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2], c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if (fabsf(det) < 1e-12f) return false;
    float iv = 1.0f / det;
    o->m[0][0] = c00 * iv; o->m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * iv; o->m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * iv;
    o->m[1][0] = c01 * iv; o->m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * iv; o->m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * iv;
    o->m[2][0] = c02 * iv; o->m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * iv; o->m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * iv;
    for (int r = 0; r < 3; r++) o->m[r][3] = -(o->m[r][0] * m[0][3] + o->m[r][1] * m[1][3] + o->m[r][2] * m[2][3]);
    return true;
}
/* the rotation (as an M34 with no translation) turning a onto b, by `frac` of the way */
M34 m_rot_to(V3 a, V3 b, float frac, V3 axis180 = V3{0, 0, 0})
{
    M34 o = { { { 1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 } } };
    float la = len(a), lb = len(b); if (la < 1e-6f || lb < 1e-6f) return o;
    a = a * (1.0f / la); b = b * (1.0f / lb);
    V3 ax = cross(a, b); float s = len(ax), c = dot(a, b);
    if (s < 1e-4f) {   /* parallel: nothing; opposite: half a turn about axis180, if one is given */
        if (c > 0 || len(axis180) < 1e-6f) return o;
        ax = norm(axis180, v3(0, 1, 0)); s = 0; c = -1;
    } else ax = ax * (1.0f / s);
    float ang = atan2f(s, c) * frac, cs = cosf(ang), sn = sinf(ang), t = 1 - cs;
    float x = ax.x, y = ax.y, z = ax.z;
    o.m[0][0] = t * x * x + cs;     o.m[0][1] = t * x * y - sn * z; o.m[0][2] = t * x * z + sn * y;
    o.m[1][0] = t * x * y + sn * z; o.m[1][1] = t * y * y + cs;     o.m[1][2] = t * y * z - sn * x;
    o.m[2][0] = t * x * z - sn * y; o.m[2][1] = t * y * z + sn * x; o.m[2][2] = t * z * z + cs;
    return o;
}
/* rot applied to bone matrix g's axes, its origin moved to p */
M34 m_turn(const M34& rot, const M34& g, V3 p) { M34 o = m_mul(rot, g); o.m[0][3] = p.x; o.m[1][3] = p.y; o.m[2][3] = p.z; return o; }
M34 m_rot_axis(V3 ax, float ang)
{
    M34 o; ax = norm(ax, v3(0, 1, 0)); float cs = cosf(ang), sn = sinf(ang), t = 1 - cs, x = ax.x, y = ax.y, z = ax.z;
    o.m[0][0] = t * x * x + cs;     o.m[0][1] = t * x * y - sn * z; o.m[0][2] = t * x * z + sn * y; o.m[0][3] = 0;
    o.m[1][0] = t * x * y + sn * z; o.m[1][1] = t * y * y + cs;     o.m[1][2] = t * y * z - sn * x; o.m[1][3] = 0;
    o.m[2][0] = t * x * z - sn * y; o.m[2][1] = t * y * z + sn * x; o.m[2][2] = t * z * z + cs;     o.m[2][3] = 0;
    return o;
}

int32_t o_animMgr = -1, o_numNodes = -1, o_nodes = -1, o_attach = -1, o_invBind = -1, o_skin = -1, o_nLocal = -1, o_nGlobal = -1;
int32_t o_nName = -1, o_nParent = -1, o_ssStr = -1, o_lnElements = -1, o_lnSize = -1, o_lnList = -1;
uint32_t g_nodeSize; static const unsigned char* g_dummyRoot; static unsigned char* g_humansC;
char* node_at(void* sk, int i) { return (char*)sk + o_nodes + i * (int)g_nodeSize; }
M34& n_global(char* n) { return *(M34*)(n + o_nGlobal); }
M34& n_local(char* n) { return *(M34*)(n + o_nLocal); }
int node_find(void* sk, const char* name)
{
    int n = F<int32_t>(sk, o_numNodes);
    for (int i = 0; i < n; i++) if (strncmp(node_at(sk, i) + o_nName + o_ssStr, name, 47) == 0) return i;
    return -1;
}
#define ARM_NODES 128
struct Arm {
    uint32_t id, door; double last, t0; float w, maxW, dist; bool on; int frames, rej;   /* 0.1.20: frames solved, frames refused (out of reach), for the log */
    void* am; int n, up, fo, ha; int par[ARM_NODES]; int kids[8], nk;   /* the skeleton, worked out once per anim manager */
    void* h;   /* the client human, this frame */
    void* hAm;   /* 0.25.0 (code check 4): their anim manager, taken in the frame: the skeleton hook matches by this alone */
    /* 0.1.21: the hand at rest (its bind pose): finger direction and palm normal in the hand's own frame, and every
     * finger bone's rest transform relative to its parent (an open, flat hand) */
    V3 fL, nL; M34 bindLoc[ARM_NODES];
    /* 0.1.38: mode 0 = a loose door, 1 = the shoulder of the operator in front (mate), whose skeleton is mateAm */
    int mode; uint32_t mate; void* mateAm; int mateN, mUp, mUpR, mNeck, mSide; V3 grip;   /* 0.1.43: mode 2 = the body being dragged (mate), held at grip (from overpressure_drag) */   /* 0.1.39: mSide 0 = their left shoulder, 1 = right */
    bool fing[ARM_NODES]; int tw[4], ntw; float twF[4], twist; int pick; V3 lastE; bool hasLast; V3 Cs, nWs; bool hasC; float okS; int bad; V3 aF0, fF0, nF0; float phiS; bool hasPhi;   /* 0.1.29 bad: frames with no natural pose; 0.1.28: smoothed spot, face and in-reach fade */   /* lastE: 0.1.26, last frame's elbow direction */   /* pick: 0.1.23, last frame's pose choice */   /* 0.1.22: finger bones (flattened); forearm twist bones and how far down the forearm each sits */
};
void m_orth(M34* a, const M34& ref)
{
    V3 c0 = v3(a->m[0][0], a->m[1][0], a->m[2][0]), c1 = v3(a->m[0][1], a->m[1][1], a->m[2][1]);
    V3 r2 = v3(ref.m[0][2], ref.m[1][2], ref.m[2][2]);
    float s = (len(v3(ref.m[0][0], ref.m[1][0], ref.m[2][0])) + len(v3(ref.m[0][1], ref.m[1][1], ref.m[2][1])) + len(r2)) / 3.0f;
    c0 = norm(c0, v3(1, 0, 0)); c1 = norm(c1 - c0 * dot(c1, c0), v3(0, 1, 0));
    V3 c2 = cross(c0, c1); if (dot(c2, r2) < 0) c2 = c2 * -1.0f;
    V3 c[3] = { c0 * s, c1 * s, c2 * s };
    for (int j = 0; j < 3; j++) { a->m[0][j] = c[j].x; a->m[1][j] = c[j].y; a->m[2][j] = c[j].z; }
}
Arm g_arm[8]; static int g_armLogs; static int32_t o_adsC = -1, o_firedC = -1; static float g_armDt;
bool under(const Arm* a, int i, int top);
bool arm_bones(Arm* a, void* am)
{
    a->am = am; a->n = F<int32_t>(am, o_numNodes); a->nk = 0;
    if (a->n <= 0 || a->n > ARM_NODES) return false;
    a->up = node_find(am, "Bip001 L UpperArm"); a->fo = node_find(am, "Bip001 L Forearm"); a->ha = node_find(am, "Bip001 L Hand");
    if (a->up < 0 || a->fo < 0 || a->ha < 0) return false;
    const char* base = node_at(am, 0);
    for (int i = 0; i < a->n; i++) {
        const char* p = *(const char**)(node_at(am, i) + o_nParent);
        ptrdiff_t d = p - base;
        if (p == (const char*)g_dummyRoot || !p) a->par[i] = -1;
        else if (d >= 0 && d % g_nodeSize == 0 && d / g_nodeSize < a->n) a->par[i] = (int)(d / g_nodeSize);
        else return false;
        if (a->par[i] == a->ha && a->nk < 8) a->kids[a->nk++] = i;
    }
    /* the rest pose: bind global = inverse(matInitialGlobalInv) */
    const M34* inv = (const M34*)((char*)am + o_invBind);
    M34 Bh; if (!m_inv(inv[a->ha], &Bh)) return false;
    V3 fsum = v3(0, 0, 0), idx = v3(0, 0, 0), pky = v3(0, 0, 0); int nf = 0, iIdx = 99, iPky = -1;
    char names[200] = ""; size_t nl = 0;
    for (int k = 0; k < a->nk; k++) {
        const char* nm = node_at(am, a->kids[k]) + o_nName + o_ssStr;
        nl += (size_t)_snprintf_s(names + nl, sizeof names - nl, _TRUNCATE, "%s%s", k ? ", " : "", nm);
        M34 Bk; if (!m_inv(inv[a->kids[k]], &Bk)) continue;
        const char* f = strstr(nm, "Finger"); int num = f ? f[6] - '0' : -1;
        if (num < 1) continue;   /* the thumb points its own way; shield, Prop_L: attachment points, not fingers */
        fsum = fsum + m_pos(Bk); nf++;
        if (num >= 1 && num < iIdx) { iIdx = num; idx = m_pos(Bk); }
        if (num > iPky) { iPky = num; pky = m_pos(Bk); }
    }
    if (!nf) return false;
    V3 fb = fsum * (1.0f / nf) - m_pos(Bh);
    /* left hand: palm normal = fingers x (pinky -> index); with no named fingers, a T-pose palm (down) */
    V3 nb = iPky > iIdx ? norm(cross(fb, idx - pky), v3(0, -1, 0)) : v3(0, -1, 0);
    a->fL = norm(m_xv(inv[a->ha], fb), v3(1, 0, 0)); a->nL = norm(m_xv(inv[a->ha], nb), v3(0, -1, 0));
    M34 Bf; if (!m_inv(inv[a->fo], &Bf)) return false;
    /* 0.1.30: at rest, in the forearm's own frame: its axis (to the wrist), the fingers and the palm */
    a->aF0 = norm(m_xv(inv[a->fo], m_pos(Bh) - m_pos(Bf)), v3(1, 0, 0)); a->fF0 = norm(m_xv(inv[a->fo], fb), a->aF0); a->nF0 = norm(m_xv(inv[a->fo], nb), v3(0, 1, 0));
    float foreLen = len(m_pos(Bh) - m_pos(Bf)); if (foreLen < 1e-4f) foreLen = 1;
    char arm[300] = ""; size_t al = 0; a->ntw = 0;
    for (int i = 0; i < a->n; i++) {
        a->bindLoc[i] = n_local(node_at(am, i)); a->fing[i] = false;
        const char* nm = node_at(am, i) + o_nName + o_ssStr;
        if (i != a->up && under(a, i, a->up) && !under(a, i, a->ha))
            al += (size_t)_snprintf_s(arm + al, sizeof arm - al, _TRUNCATE, "%s%s", al ? ", " : "", nm);
        /* 0.1.22: forearm twist bones turn part of the wrist's roll, by how far down the forearm they sit */
        if (i != a->fo && under(a, i, a->fo) && !under(a, i, a->ha) && strstr(nm, "Twist") && a->ntw < 4) {
            M34 Bt; float f = m_inv(inv[i], &Bt) ? len(m_pos(Bt) - m_pos(Bf)) / foreLen : 0.5f;
            a->tw[a->ntw] = i; a->twF[a->ntw++] = f < 0.25f ? 0.25f : f > 0.9f ? 0.9f : f;
        }
        if (i == a->ha || !under(a, i, a->ha) || a->par[i] < 0 || !strstr(nm, "Finger")) continue;
        a->fing[i] = true;   /* fingers only: not the shield or prop attachment points */
        M34 Bi; if (m_inv(inv[i], &Bi)) a->bindLoc[i] = m_mul(inv[a->par[i]], Bi);
    }
    if (OPFX_PROBE_LOGS && g_armLogs++ < 3) LOGV("hand push: %d bones, left arm %d %d %d, hand children %s; arm bones %s; %d twist bones; at rest fingers (%.2f %.2f %.2f) palm (%.2f %.2f %.2f)",
                                  a->n, a->up, a->fo, a->ha, names, arm, a->ntw, norm(fb, v3(0, 0, 0)).x, norm(fb, v3(0, 0, 0)).y, norm(fb, v3(0, 0, 0)).z, nb.x, nb.y, nb.z);
    return true;
}
bool under(const Arm* a, int i, int top) { for (int g = 0; i >= 0 && g < ARM_NODES; g++, i = a->par[i]) if (i == top) return true; return false; }
/* 0.1.48: after bones moved (done[i]), the skeleton's attachment points that hang off them follow, and so do attachments
 * that hang off those (the weapon's sight and suppressor hang off the weapon's own attachment point: 0.1.47's low ready
 * left them floating where the gun had been). Parents come first in the list; a few passes in case they don't. */
void attach_refresh(void* am, int n, const bool* done)
{
    char* list = (char*)am + o_attach; char* att = *(char**)(list + o_lnList); int cnt = F<int32_t>(list, o_lnElements);
    if (!att || cnt <= 0 || cnt > F<int32_t>(list, o_lnSize) || cnt > 256) return;
    static bool moved[256]; memset(moved, 0, (size_t)cnt);
    const char* base = node_at(am, 0);
    for (int pass = 0; pass < 4; pass++) {
        bool any = false;
        for (int k = 0; k < cnt; k++) {
            if (moved[k]) continue;
            char* nd = att + k * (int)g_nodeSize; const char* p = *(const char**)(nd + o_nParent);
            if (!p) continue;
            ptrdiff_t dd = p - base, de = p - att;
            bool go = (dd >= 0 && dd % g_nodeSize == 0 && dd / g_nodeSize < n && done[dd / g_nodeSize]) ||
                      (de >= 0 && de % g_nodeSize == 0 && de / g_nodeSize < cnt && moved[de / g_nodeSize]);
            if (go) { n_global(nd) = m_mul(n_global((char*)p), n_local(nd)); moved[k] = true; any = true; }
        }
        if (!any) break;
    }
}
void arm_solve(Arm* a, void* am)
{
    if (a->am != am && !arm_bones(a, am)) { a->on = false; return; }
    if (F<int32_t>(am, o_numNodes) != a->n) { a->am = NULL; return; }
    void* h = a->h;
    if (!h) return;
    /* the body's frame (model space -> world) */
    float sc = F<float>(h, o_scale);
    V3 L = F<V3>(h, o_left), U = F<V3>(h, o_up), Fw = F<V3>(h, o_fwd), O = F<V3>(h, o_origin);
    M34 E = { { { L.x * sc, U.x * sc, Fw.x * sc, O.x }, { L.y * sc, U.y * sc, Fw.y * sc, O.y }, { L.z * sc, U.z * sc, Fw.z * sc, O.z } } }, Ei;
    if (!m_inv(E, &Ei)) return;
    M34 gU = n_global(node_at(am, a->up)), gF = n_global(node_at(am, a->fo)), gH = n_global(node_at(am, a->ha));
    V3 S = m_pos(gU), El = m_pos(gF), W = m_pos(gH);
    V3 Sw = m_xf(E, S);
    V3 fl = norm(v3(Fw.x, 0, Fw.z), v3(0, 0, 1)), ll = norm(v3(L.x, 0, L.z), v3(1, 0, 0));
    bool held = a->okS > 0.5f;
    V3 C, nW, inw = v3(0, 0, 0); float ok;
    {   /* the drag grip (moved from OVERPRESSURE Doors 0.1.43-0.1.95) */
        /* 0.1.43: the body being dragged, held where overpressure_drag holds it (the ragdoll's chest top, or the collar): the palm
         * on top, facing down and away; fingers away from the dragger. A grip a little past the arm's reach is reached
         * for along the line to it (the arm straight), further than that (or behind, or off to the right) not at all */
        C = a->grip;
        float reach = (len(El - S) + len(W - El)) * sc, dC = len(C - Sw);
        V3 toC = C - Sw; toC.y = 0;
        ok = dot(toC, fl) > (held ? -0.15f : -0.05f) && dot(toC, ll) > (held ? -0.62f : -0.55f) && dC < reach * (held ? 1.45f : 1.35f) && dC > 0.15f ? 1.0f : 0.0f;
        a->dist = dC / (reach > 1e-3f ? reach : 1.0f);
        if (dC > reach * 0.97f && dC > 1e-3f) C = Sw + (C - Sw) * (reach * 0.97f / dC);
        V3 back = Sw - C; back.y = 0; back = norm(back, fl * -1.0f);
        nW = norm(v3(0, 1, 0) + back * 0.6f, v3(0, 1, 0));
        inw = ll * -1.0f;
    }
    if (ok == 0) a->rej++;
    /* the spot and the face direction smoothed (~0.1 s): a switch between the reach line and the nearest point, or the
     * door moving under the hand, slides instead of jumping */
    if (!a->hasC) { a->Cs = C; a->nWs = nW; a->hasC = true; }
    else { float k = g_armDt > 0 ? fminf(1.0f, g_armDt / 0.1f) : 0.0f; a->Cs = a->Cs + (C - a->Cs) * k; a->nWs = norm(a->nWs + (nW - a->nWs) * k, nW); }
    C = a->Cs; nW = a->nWs;
    if (a->w <= 0.001f) return;
    float wb = 1.0f;   /* 0.1.29: the search judges each pose fully reached; the chosen one is then built at the blend */
    /* 0.1.26: the arm's shape. With the hand fixed on the door the elbow can still sit anywhere on a circle about the
     * shoulder-hand line (the arm's swivel), and the fingers can point several ways on the door. Each combination
     * (24 swivels x 5 finger directions) is scored:
     *  - the roll the wrist must make about the forearm (this skeleton has no forearm twist bones: a big roll wrings the
     *    skin, 0.1.22-0.1.23) and how far the wrist bends back;
     *  - impossible elbows ruled out: inside the chest (less than 6 cm left of the shoulder, 0.1.23-0.1.24), above the
     *    shoulder or far behind it (the "chicken wing" of 0.1.25, which forced it out to the left);
     *  - a preference for a natural elbow (down, a little out and back) and for last frame's elbow, so it doesn't jump.
     * The elbow bends on its own hinge, the arm swings at the shoulder, then turns about the shoulder-hand line by the
     * swivel (0.1.24's hinge elbow). The swivel is eased in with the blend, from the animation's elbow. */
    V3 along = fl - nW * dot(fl, nW); along = norm(along, v3(0, 1, 0));
    V3 upF = v3(0, 1, 0) - nW * nW.y; upF = norm(upF, v3(0, 1, 0));
    V3 fdirs[5] = { norm(upF * 0.75f + along * 0.65f, upF), upF, along, norm(along - upF * 0.35f, along), norm(upF - along * 0.5f, upF) };
    if (a->mode >= 1) {   /* 0.1.43: a dragged body too. 0.1.38: over the shoulder: forward and a little in to the neck first, then forward, in, out */
        V3 fa = norm(fl - nW * dot(fl, nW), fl), in = inw - nW * dot(inw, nW); in = norm(in - fa * dot(in, fa), ll * -1.0f);
        fdirs[0] = norm(fa + in * 0.4f, fa); fdirs[1] = fa; fdirs[2] = norm(fa + in, fa); fdirs[3] = norm(fa - in * 0.3f, fa); fdirs[4] = in;
    }
    const V3 prefE = norm(v3(0, -1, 0) + ll * 0.35f - fl * 0.1f, v3(0, -1, 0));
    float la = len(El - S), lb = len(W - El);
    if (la < 1e-4f || lb < 1e-4f) return;
    const V3 ua = El - S, fa = W - El;
    struct Cand { M34 nU, nF, nH, nHb; V3 E2, Tr; float tw, bend, fold, rollB; V3 eW; };
    auto build = [&](int k, float phi, Cand* c) -> bool {
        V3 fdirW = fdirs[k];
        V3 Tw = C + nW * 0.025f - fdirW * 0.085f;   /* the palm's middle on the door: the wrist a palm back, just off the face */
        V3 T = m_xf(Ei, Tw);
        T = W + (T - W) * wb;   /* blended: from where the animation has the hand */
        V3 st = T - S; float d = len(st); if (d < 1e-4f) return false;
        V3 u = st * (1.0f / d);
        float dmax = (la + lb) * 0.999f, dmin = fabsf(la - lb) * 1.001f + 1e-4f;
        d = d > dmax ? dmax : d < dmin ? dmin : d;
        /* the elbow on its hinge, to the distance wanted */
        V3 hinge = cross(ua, fa); if (len(hinge) < 1e-6f * la * lb) hinge = cross(ua, m_xv(Ei, v3(0, -1, 0))); hinge = norm(hinge, v3(1, 0, 0));
        float cosNow = dot(ua, fa) / (la * lb); cosNow = cosNow > 1 ? 1 : cosNow < -1 ? -1 : cosNow;
        float cosWant = (d * d - la * la - lb * lb) / (2 * la * lb); cosWant = cosWant > 1 ? 1 : cosWant < -1 ? -1 : cosWant;
        M34 Rf = m_rot_axis(hinge, acosf(cosWant) - acosf(cosNow));
        V3 W1 = El + m_xv(Rf, fa);
        /* the arm swung at the shoulder onto the target, then turned about that line by the swivel */
        M34 Rs = m_mul(m_rot_axis(u, phi), m_rot_to(W1 - S, u, 1.0f));
        M34 RsRf = m_mul(Rs, Rf);
        c->E2 = S + m_xv(Rs, ua);
        c->Tr = S + m_xv(Rs, W1 - S);
        c->nU = m_turn(Rs, gU, S); c->nF = m_turn(RsRf, gF, c->E2); c->nH = c->nHb = m_turn(RsRf, gH, c->Tr);
        /* the hand flat on the door: its rest-pose fingers turned to fdir, then rolled about them so the palm faces it */
        V3 fw = norm(m_xv(Ei, fdirW), v3(0, 1, 0)), pw = m_xv(Ei, nW * -1.0f); pw = norm(pw - fw * dot(pw, fw), v3(0, 0, 1));
        V3 fc = norm(m_xv(c->nH, a->fL), fw), nc = m_xv(c->nH, a->nL);
        M34 Ra = m_rot_to(fc, fw, wb);
        V3 f1 = norm(m_xv(Ra, fc), fw), n1 = m_xv(Ra, nc);
        V3 n1p = n1 - f1 * dot(n1, f1), pwp = pw - f1 * dot(pw, f1);
        M34 Rb = m_rot_to(n1p, pwp, wb, f1);
        c->nH = m_turn(m_mul(Rb, Ra), c->nH, c->Tr);
        /* the roll about the forearm that asks for, and the wrist's bend off the forearm's line */
        V3 ax = norm(c->Tr - c->E2, v3(1, 0, 0));
        V3 v0 = m_xv(c->nHb, a->nL), v1 = m_xv(c->nH, a->nL); v0 = v0 - ax * dot(v0, ax); v1 = v1 - ax * dot(v1, ax);
        c->tw = (len(v0) > 1e-5f && len(v1) > 1e-5f) ? atan2f(dot(cross(v0, v1), ax), dot(v0, v1)) : 0.0f;
        {   /* 0.1.30: the wrist against its rest pose, in the forearm's own frame: the bend and twist the skin really sees */
            M34 iF; if (!m_inv(c->nF, &iF)) return false;
            V3 fC = norm(m_xv(iF, m_xv(c->nH, a->fL)), a->fF0), nC = m_xv(iF, m_xv(c->nH, a->nL));
            c->bend = acosf(fmaxf(-1.0f, fminf(1.0f, dot(fC, a->fF0))));
            V3 r0 = a->nF0 - a->aF0 * dot(a->nF0, a->aF0), r1 = nC - a->aF0 * dot(nC, a->aF0);
            c->rollB = len(r0) > 1e-5f && len(r1) > 1e-5f ? atan2f(dot(cross(r0, r1), a->aF0), dot(r0, r1)) : 0.0f;
        }
        c->eW = m_xv(E, c->E2 - S);   /* the elbow from the shoulder, in the world */
        /* 0.1.27: which way the arm folds: the forearm must fold to the front of the upper arm (forward, or up when the arm
         * is raised: the front of the body projected across the upper arm), never backwards (0.1.26 let the swivel roll the
         * upper arm past what a shoulder allows: the elbow looked broken backwards). 1 = straight to the front */
        {
            V3 uW = norm(c->eW, v3(0, -1, 0)), fW = m_xv(E, c->Tr - c->E2);
            V3 fd = fW - uW * dot(fW, uW), ant = fl + v3(0, 0.5f, 0); ant = ant - uW * dot(ant, uW);
            c->fold = len(fd) > 1e-3f && len(ant) > 1e-3f ? dot(norm(fd, ant), norm(ant, fd)) : 1.0f;
        }
        return true;
    };
    /* the game's own rifle grip, measured the same way: what the skin already shows without looking wrong. The bend limit
     * is 70 degrees, or the grip's own bend plus 30 if that is more (15 more once the hand is on). 0.1.34: the search obeys
     * it too (0.1.33 traded a little bend for less roll, landed at 75-83 and was turned down) */
    float gRoll = 0, gBend = 0; M34 iG;
    if (m_inv(gF, &iG)) {
        V3 fC = norm(m_xv(iG, m_xv(gH, a->fL)), a->fF0), nC = m_xv(iG, m_xv(gH, a->nL));
        gBend = acosf(fmaxf(-1.0f, fminf(1.0f, dot(fC, a->fF0))));
        V3 r0 = a->nF0 - a->aF0 * dot(a->nF0, a->aF0), r1 = nC - a->aF0 * dot(nC, a->aF0);
        gRoll = len(r0) > 1e-5f && len(r1) > 1e-5f ? atan2f(dot(cross(r0, r1), a->aF0), dot(r0, r1)) : 0.0f;
    }
    const float bendLim = fmaxf(78.0f, gBend * 57.2958f + 30.0f) + (held ? 15.0f : 0.0f) + (a->mode == 2 ? 12.0f : 0.0f), bendLimR = bendLim / 57.2958f;
    Cand best = {}; float bestCost = 1e9f; int bestK = -1; float bestPhi = 0; float bestViol = 0; int nAllowed = 0;
    Cand aBest = {}; float aCost = 1e9f; int aK = -1; float aPhi = 0;   /* 0.1.35: the best of the allowed poses */
    for (int k = 0; k < 5; k++) {
        for (int s = 0; s < 24; s++) {
            float phi = (s - 12) * 0.26179939f;   /* -180 .. +165 degrees, 15 apart */
            Cand c; if (!build(k, phi, &c)) return;
            float side = dot(c.eW, ll), up = c.eW.y, fwd = dot(c.eW, fl);
            /* outside the allowed space (in metres; the fold as a tenth of a metre per unit below 0.15) */
            /* outside the allowed space (in metres; the fold as a tenth of a metre per unit below 0). 0.1.30: looser (a real arm) */
            float viol = fmaxf(0.0f, (a->mode == 2 ? -0.12f : 0.03f) - side) + fmaxf(0.0f, up - (a->mode ? 0.12f : 0.05f)) + fmaxf(0.0f, (a->mode == 2 ? -0.30f : -0.22f) - fwd) + 0.1f * fmaxf(0.0f, (a->mode == 2 ? 0.22f : 0.35f) - c.fold)   /* 0.1.31: fold at least 0.35 (twisted pushes folded 0.10-0.26, good ones ~0.8) */
                       + 0.1f * fmaxf(0.0f, c.bend - bendLimR);   /* 0.1.34: the wrist's bend limit, a rule like the others */
            V3 eDir = norm(c.eW, prefE);
            float cost = fabsf(c.rollB) + 0.35f * c.bend + 2.0f * fmaxf(0.0f, c.bend - 1.5f) + 0.6f * (1 - dot(eDir, prefE)) + 0.4f * (1 - c.fold) + 100.0f * viol + (k ? 0.08f : 0.0f)
                       + (a->hasLast ? 0.8f * (1 - dot(eDir, a->lastE)) : 0.0f) - (a->hasLast && k == a->pick ? 0.5f : 0.0f);   /* 0.1.35: keep the finger direction unless clearly better */
            if (viol <= 0) nAllowed++;
            if (cost < bestCost) { bestCost = cost; best = c; bestK = k; bestPhi = phi; bestViol = viol; }
            if (viol <= 0 && cost < aCost) { aCost = cost; aBest = c; aK = k; aPhi = phi; }
        }
    }
    if (bestK < 0) return;
    /* 0.1.35: the rules are hard: if any pose keeps them, the choice is among those only (0.1.34 let a pose a hair over a
     * line win on cost, then turned it down: the hand came and went) */
    if (aK >= 0) { best = aBest; bestK = aK; bestPhi = aPhi; bestViol = 0; }
    /* 0.1.29: the hand only when a natural pose exists. Some spots (a door right beside them, parallel to their walk)
     * have none: the palm can't be put flat on it from the rifle grip without more wrist roll or bend than an arm has,
     * and 0.1.26-0.1.28 drew the least bad one, twisted. Then the hand fades back to the gun (0.2 s) and the body pushes
     * the door, as before. Looser limits once the hand is on, so it doesn't flicker at the edge. */
    /* 0.1.30: judged against the rest pose (the real twist and bend the skin sees); 0.1.29 judged the change from the
     * rifle grip, which is itself a bent wrist, and turned down every push */
    float rollD = fabsf(best.rollB) * 57.2958f, bendD = best.bend * 57.2958f;
    /* 0.1.31: limits from the logs. Pushes that looked right (0.1.27) needed 117-135 degrees of roll from rest with
     * 20-30 of bend and folded ~0.8; the twisted ones folded 0.10-0.26 with a big bend. So: roll up to 150, bend up to
     * 70 (or the grip's own plus 30), and the fold rule above */
    /* 0.1.33: no roll limit (a palm flat on a door at their left needs close to a half turn from rest; 150 cut the hand off
     * at 151-174 again and again). The search still takes the least roll; the bend and fold rules keep out the twisted ones */
    float rollLim = 999.0f;
    bool good = bestViol <= 0 && rollD < rollLim + (held ? 15.0f : 0.0f) && bendD < bendLim;
    if (a->mode == 2) good = true;   /* 0.1.45: a drag keeps its hand on the body (the least strained pose when none is fully natural): 0.1.43-0.1.44 dropped it for a few frames at a time, on and off */
    if (!good && ok > 0) a->bad++;
    if (a->mode == 2 && (ok == 0 || !good)) {   /* 0.1.44: where the grip was when the hand stayed off, once a second */
        static double lastT; static int logs; double tn = now_s();
        if (OPFX_PROBE_LOGS && tn - lastT > 1.0 && logs < 40) { lastT = tn; logs++; V3 dg = a->grip - Sw; float rch = (la + lb) * sc;
            LOGV("drag grip off (%s): grip %.2f m left, %.2f up, %.2f forward of the shoulder, %.0f%% of the arm; best pose bend %.0f, fold %.2f, elbow %.2f forward", ok == 0 ? "out of reach or behind" : "no natural pose", dot(dg, ll), dg.y, dot(dg, fl), len(dg) / (rch > 1e-3f ? rch : 1.0f) * 100, best.bend * 57.2958f, best.fold, dot(best.eW, fl)); }
    }
    float okAll = ok > 0 && good ? 1.0f : 0.0f;
    { float st = g_armDt > 0 ? g_armDt / 0.2f : 0.0f; a->okS = okAll > a->okS ? fminf(okAll, a->okS + st) : fmaxf(okAll, a->okS - st); }
    {   /* for checking: the first full frames of each push, and poses turned down */
        static int logs;
        if (OPFX_PROBE_LOGS && ((good && a->frames < 2 && a->w > 0.95f) || (!good && ok > 0 && a->bad <= 3)) && logs++ < 40) {   /* tuning probe: off */
            V3 e = best.eW;
            LOGV("%s pose%s: fingers #%d, swivel %.0f degrees, elbow %.2f m left, %.2f m up, %.2f m forward of the shoulder, folds %.2f to the front%s; wrist roll %.0f, bend %.0f degrees (the rifle grip: roll %.0f, bend %.0f); %d of 120 poses allowed",
                     a->mode == 2 ? "drag grip" : a->mode ? "shoulder" : "hand push", good ? "" : " TURNED DOWN", bestK, bestPhi * 57.2958f, dot(e, ll), e.y, dot(e, fl), best.fold, bestViol > 0 ? " (no allowed elbow)" : "", best.rollB * 57.2958f, best.bend * 57.2958f, gRoll * 57.2958f, gBend * 57.2958f, nAllowed);
        }
    }
    float w = a->w * a->okS; if (w <= 0.001f) return;
    a->lastE = norm(best.eW, prefE); a->hasLast = true;
    /* built at the blend: the hand eased from the gun, the swivel from the animation's elbow (0) */
    wb = w;
    /* 0.1.35: the swivel moves to the chosen one at up to 5 rad/s: a change of choice no longer pops the arm */
    if (!a->hasPhi) { a->phiS = bestPhi; a->hasPhi = true; }
    else { float dphi = wrap_pi(bestPhi - a->phiS), mx = 5.0f * (g_armDt > 0 ? g_armDt : 0.016f); a->phiS = wrap_pi(a->phiS + (dphi > mx ? mx : dphi < -mx ? -mx : dphi)); }
    if (!build(bestK, a->phiS * w, &best)) return;
    a->pick = bestK;
    M34 nU = best.nU, nF = best.nF, nH = best.nH, nHb = best.nHb; V3 E2 = best.E2, Tr = best.Tr;
    /* write: the three bones, then everything under the upper arm from its local transform, then skins and attachments */
    static M34 g[ARM_NODES]; static bool done[ARM_NODES];
    for (int i = 0; i < a->n; i++) { g[i] = n_global(node_at(am, i)); done[i] = false; }
    g[a->up] = nU; g[a->fo] = nF; g[a->ha] = nH; done[a->up] = done[a->fo] = done[a->ha] = true;
    for (int pass = 0; pass < 8; pass++) {
        bool more = false;
        for (int i = 0; i < a->n; i++) {
            if (done[i] || !under(a, i, a->up)) continue;
            int p = a->par[i];
            if (p >= 0 && !done[p]) { more = true; continue; }
            M34 lo = n_local(node_at(am, i));
            if (a->fing[i]) {   /* 0.1.21: fingers open from the grip towards the rest pose (flat) */
                const M34& b = a->bindLoc[i]; M34 ref = lo; float k = w * 0.75f;
                for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) lo.m[r][c] += (b.m[r][c] - lo.m[r][c]) * k;
                m_orth(&lo, ref);
            }
            g[i] = m_mul(g[p], lo); done[i] = true;
        }
        if (!more) break;
    }
    /* 0.1.22: the wrist roll the hand was given (about the forearm) is shared out along the forearm twist bones, so the
     * skin turns with the forearm instead of wringing at the wrist. No twist bones: the forearm itself takes half. */
    {
        V3 ax = norm(Tr - E2, v3(1, 0, 0));
        V3 v0 = m_xv(nHb, a->nL), v1 = m_xv(nH, a->nL); v0 = v0 - ax * dot(v0, ax); v1 = v1 - ax * dot(v1, ax);
        float tw = (len(v0) > 1e-5f && len(v1) > 1e-5f) ? atan2f(dot(cross(v0, v1), ax), dot(v0, v1)) : 0.0f;
        if (a->ntw) for (int k = 0; k < a->ntw; k++) { int i = a->tw[k]; g[i] = m_turn(m_rot_axis(ax, tw * a->twF[k]), g[i], m_pos(g[i])); }
        else g[a->fo] = m_turn(m_rot_axis(ax, tw * 0.5f), g[a->fo], E2);   /* 0.1.26: half (the pose search keeps the roll small) */
        a->twist = tw;
    }
    const M34* inv = (const M34*)((char*)am + o_invBind); M34* skin = (M34*)((char*)am + o_skin);
    for (int i = 0; i < a->n; i++) {
        if (!done[i]) continue;
        n_global(node_at(am, i)) = g[i];
        skin[i] = m_mul(g[i], inv[i]);
    }
    attach_refresh(am, a->n, done);   /* 0.1.48: attachments on attachments too (the gun's sight and suppressor) */
    a->frames++; if (w > a->maxW) a->maxW = w; if (!a->mode) a->dist = len(C - Sw) / (la * sc + lb * sc);
}

bool g_ok;
}   // namespace

bool hand_init(const DK2ML_API* a)
{
    api = a;
    o_id = api->GetFieldOffset("Entity_Common", "m_id"); o_origin = api->GetFieldOffset("Entity_Common", "m_origin");
    o_left = api->GetFieldOffset("Entity_Common", "m_left"); o_up = api->GetFieldOffset("Entity_Common", "m_up");
    o_fwd = api->GetFieldOffset("Entity_Common", "m_forward"); o_scale = api->GetFieldOffset("Entity_Common", "m_scale");
    o_health = api->GetFieldOffset("Entity_Common", "m_health");
    o_animMgr = api->GetFieldOffset("Entity_Client", "m_pAnimManager");
    o_numNodes = api->GetFieldOffset("KHM::sSkeleton", "numNodes"); o_nodes = api->GetFieldOffset("KHM::sSkeleton", "nodes");
    o_attach = api->GetFieldOffset("KHM::sSkeleton", "lAttachments"); o_invBind = api->GetFieldOffset("KHM::sSkeleton", "matInitialGlobalInv");
    o_skin = api->GetFieldOffset("KHM::sSkeleton", "nodeMatrices");
    o_nLocal = api->GetFieldOffset("KHM::sSkeletonNode", "matLocal"); o_nGlobal = api->GetFieldOffset("KHM::sSkeletonNode", "matGlobal");
    o_nName = api->GetFieldOffset("KHM::sSkeletonNode", "sNodeName"); o_nParent = api->GetFieldOffset("KHM::sSkeletonNode", "pParent");
    o_ssStr = api->GetFieldOffset("StaticString<48>", "m_szString");
    o_lnElements = api->GetFieldOffset("List<KHM::sSkeletonNode>", "m_elements"); o_lnSize = api->GetFieldOffset("List<KHM::sSkeletonNode>", "m_size");
    o_lnList = api->GetFieldOffset("List<KHM::sSkeletonNode>", "m_list");
    g_nodeSize = api->GetTypeSize("KHM::sSkeletonNode");
    g_dummyRoot = (const unsigned char*)api->ResolveSymbol("KHM::sSkeletonNode::dummyRoot");
    g_humansC = (unsigned char*)api->ResolveSymbol("Human_Client::typeList");
    const int32_t need[] = { o_id, o_origin, o_left, o_up, o_fwd, o_scale, o_health, o_animMgr, o_numNodes, o_nodes, o_attach, o_invBind, o_skin,
                             o_nLocal, o_nGlobal, o_nName, o_nParent, o_ssStr, o_lnElements, o_lnSize, o_lnList };
    for (int32_t v : need) if (v < 0) { api->Log("hand on the body: off (a skeleton field not found)"); return false; }
    uint32_t m34 = api->GetTypeSize("Matrix3x4");
    if (!g_nodeSize || !g_humansC || (m34 && m34 != sizeof(M34))) { api->Log("hand on the body: off (node size %u, Matrix3x4 %u)", g_nodeSize, m34); return false; }
    g_ok = true;
    api->Log("hand on the body: on (the dragger's left hand holds the body)");
    return true;
}

/* each frame: draggers get their hand on the body (eased in over 0.15 s), and let go (0.35 s) when the drag ends */
void hand_frame(float dt, HandGripFn grip)
{
    if (!g_ok || !grip) return;
    double t = now_s(); g_armDt = dt;
    unsigned char* n = *(unsigned char**)(g_humansC + 8);
    for (int guard = 0; n && n != g_humansC && guard < 4096; guard++) {
        unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!h || F<float>(h, o_health) <= 0) continue;
        uint32_t id = F<uint32_t>(h, o_id), body = 0; float p[3];
        if (!grip(id, p, &body)) continue;
        Arm* a = NULL; for (auto& y : g_arm) if (y.on && y.id == id) { a = &y; break; }
        if (!a) for (auto& y : g_arm) if (!y.on) { memset(&y, 0, sizeof y); y.on = true; y.id = id; y.t0 = t; a = &y; break; }
        if (!a) continue;
        if (a->mode != 2) { static int logs; if (logs++ < 10) LOGV("hand on the body: %u takes hold of %u", id, body); }
        a->mode = 2; a->mate = body; a->grip = v3(p[0], p[1], p[2]); a->last = t;
    }
    for (auto& a : g_arm) {
        if (!a.on) continue;
        a.h = find_by_id(g_humansC, a.id); a.hAm = a.h ? F<void*>(a.h, o_animMgr) : NULL;
        bool want = t - a.last < 0.05;
        float rate = dt > 0 ? dt / (want ? 0.15f : 0.35f) : 0;
        a.w = want ? (a.w + rate > 1 ? 1 : a.w + rate) : (a.w - rate < 0 ? 0 : a.w - rate);
        if (!a.h || F<float>(a.h, o_health) <= 0 || (!want && a.w <= 0)) {
            a.on = false;
            static int logs; if (logs++ < 20) LOGV("hand on the body: %u lets go of %u after %.2f s (%d frames drawn, %d out of reach)", a.id, a.mate, t - a.t0, a.frames, a.rej);
        }
    }
}

void hand_reset(void) { for (auto& a : g_arm) { a.on = false; a.h = a.hAm = NULL; } }
bool hand_holding(uint32_t id) { for (auto& a : g_arm) if (a.on && a.id == id && a.w > 0) return true; return false; }

/* after the game posed a skeleton (UpdateTransforms(-1)): a dragger's left arm onto the body. The game's IK targets are
 * put back as the game made them (the next frame's UpdateIK reads them: moved, they'd pull the hand). */
void hand_post(void* am)
{
    if (!g_ok) return;
    Arm* a = NULL; for (auto& y : g_arm) if (y.on && y.w > 0 && y.hAm && y.hAm == am) { a = &y; break; }
    if (!a) return;
    /* 0.25.0 (code check 4): the human kept from the frame may be gone since (a restart mid-drag): still in the list? */
    { bool in = false; unsigned char* n = *(unsigned char**)(g_humansC + 8);
      for (int g = 0; n && n != g_humansC && g < 8192 && !in; g++) { if (*(void**)(n + 24) == a->h) in = true; n = *(unsigned char**)(n + 8); }
      if (!in || F<void*>(a->h, o_animMgr) != am) { a->on = false; a->h = a->hAm = NULL; return; } }
    static char* ikNd[8]; static M34 ikG[8]; int nIk = 0;
    {
        char* list = (char*)am + o_attach; char* att = *(char**)(list + o_lnList); int cnt = F<int32_t>(list, o_lnElements);
        if (att && cnt > 0 && cnt <= F<int32_t>(list, o_lnSize) && cnt <= 256)
            for (int k = 0; k < cnt && nIk < 8; k++) { char* nd = att + k * (int)g_nodeSize; const char* nm = nd + o_nName + o_ssStr; if (nm[0] == 'I' && nm[1] == 'K') { ikNd[nIk] = nd; ikG[nIk++] = n_global(nd); } }
    }
    arm_solve(a, am);
    for (int k = 0; k < nIk; k++) n_global(ikNd[k]) = ikG[k];
}
