/*
 * OVERPRESSURE Drag: drag incapacitated operators.
 *
 * A lethal hit on an operator can leave them incapacitated instead of dead in every mode, not only the campaign (units.xml
 * incapacitationChance; Human_Server::TakeDamage rolls it and sets the health to exactly -10000, then the human "dies"
 * and the client plays incapacitated_fall / incapacitated_idle). Nothing in the game can move them after that.
 *
 * The ring menu's Drag (a waypoint by a downed operator) grabs them when the dragger gets there; Drop (while dragging)
 * lets go on reaching that spot. While dragging, the body follows the dragger's own path GAP metres behind (so it comes
 * round corners and through doorways the way the dragger went, not through walls), turned to face along the pull, and
 * the dragger moves DRAG_SLOW percent slower and looks back at the body. Letting go also happens if the dragger goes
 * down, or when the mission (re)starts. (The early F3 / F4 test keys are compiled out: OPFX_DEBUG_KEYS.)
 * Euphoria Ragdolls skips incapacitated humans (health -10000), so the body is the game's own animated pose and moves
 * with the entity.
 *
 * How it moves the body: Entity_Common::SetForward + SetTransform(origin, quat) on both the server and the client
 * human (single player has both), and the client's interpolation ends (m_sourceOrigin / m_targetOrigin) set to the
 * same spot so it doesn't slide back.
 * Ragdoll drag (0.6): with ragdrag.cpp working, the grabbed body becomes a physics ragdoll (rd/, from Euphoria
 * Ragdolls, MIT) held by the top of the chest just in front of the dragger; its legs trail on the floor and catch on
 * things. On letting go it settles and stays where it lies. The plain drag above is the fallback.
 * Replays (0.29.0): the bodies Drag moves are recorded with the mission and shown again in its replay (see "drags in
 * replays" below).
 * Build: tools/overpressure_drag/build.ps1 (needs the Windows SDK). Installed in the Overpressure_Drag mod, and built
 * into OVERPRESSURE AIO.
 */
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <wchar.h>
#include "../dk2ml_sdk/dk2ml.h"
#include "../shared/opfx_log.h"   /* LOGV: the detailed log */
#include "../shared/opfx_claim.h"
#include "ragdrag.h"
#include "drag_hand.h"   /* 0.20: the dragger's left hand on the body (moved from OVERPRESSURE Doors) */

static float sqrt_nr(float x) { return x > 0 ? sqrtf(x) : 0; }

DK2ML_PLUGIN_MANIFEST(DK2ML_API_VERSION, "OVERPRESSURE Drag", "0.29.7", "Liller", "", 115);   /* last: the game version it was made for (0.12.5: was misused as a build number) */

#ifndef OPFX_DEBUG_KEYS
#define OPFX_DEBUG_KEYS 0
#endif
static const DK2ML_API* api; static const DK2ML_API* g_realApi;   /* api: a copy of g_realApi (0.18, see hook_enable) */
static bool g_noEuphoria;   /* 0.18: Euphoria Ragdolls not loaded: Drag stays off */
/* 0.12.2: the game's own clock (GameCommon::m_gameTime of the client, ms): it stands still while the game is paused.
 * The rescue and drag-order timers ran on the wall clock, so planning in pause used them up. No game yet: the wall clock. */
static unsigned long game_ms(void)
{
    static void** client; static int32_t off = -1; static bool tried;
    if (!tried) { tried = true; client = (void**)api->ResolveSymbol("g_pGameClient"); off = api->GetFieldOffset("GameCommon", "m_gameTime"); }
    if (client && *client && off >= 0) return (unsigned long)*(const int32_t*)((const unsigned char*)*client + off);
    return GetTickCount();
}

/* settings: the Modloader screen (main menu) and <config dir>\settings.ini; see settings_* below */
static int g_keyDrag = 0x72;        /* F3 */
static int g_keyFlip = 0x73;        /* F4 while dragging (plain drag): turn the body round */
static bool g_noFog = false;        /* debug: no fog of war (OVERPRESSURE Devtools' F5 panel) */
static float g_grabRange = 1.6f;    /* metres from the dragger to the body */
static int g_dragSlow = 50;         /* percent off the dragger's move speed */
static bool g_useRagdoll = true;    /* the ragdoll drag (else the plain drag) */
static bool g_lookAtBody = true;    /* the dragger looks back at the body */
static bool g_incapEverywhere = true; /* incapacitation outside the campaign */
static bool g_crouchDrag = true;    /* the dragger crouches (the game's crouch: crouched walk, backwards when facing the body) */
static bool g_pistolDrag = true;    /* the dragger switches to their sidearm, and stops looking at the body to fight */
#define KEY_DRAG    g_keyDrag
#define KEY_FLIP    g_keyFlip
#define GRAB_RANGE  g_grabRange
#define DRAG_SLOW   g_dragSlow
#define GAP         0.95f     /* how far behind the dragger the body trails, along the dragger's path */
#define INCAP_HP    -10000.0f /* the health the game gives an incapacitated operator */
static float g_faceSign = 1.0f;   /* +1: the body's forward points at the dragger, -1: away */

typedef void (*SetForwardFn)(void* self, const float* fwd);
static SetForwardFn g_setForward;
typedef void (*QuatToM3Fn)(const float* quat, float* m3);
typedef void (*SetTransformRawFn)(void* self, const float* origin, const float* m3, float scale);
typedef void (*EntityFn)(void* self);
typedef void (*EntityIntFn)(void* self, int arg);
static QuatToM3Fn g_quatToM3; static SetTransformRawFn g_setTransformRaw;
/* The game runs FieldOfView_Server::Update (line-of-sight raycasts) on its own thread, started at the end of each server
 * update and not waited for until the next one, so it reads the physics scene while the rest of the frame runs. A
 * physics shape moved in that time (UpdateCollisionEntityTransform) can corrupt the scene query tree under it: a crash
 * in PhysX's IncrementalAABBPrunerCore::updateMapping on the FOV thread. Every shape move here takes this lock, which
 * the FOV thread holds while it works. */
#include "../shared/opfx_fovlock.h"   /* one lock for every OVERPRESSURE plugin: see there */
#include "../shared/opfx_colxform.h"  /* 0.29.1: UpdateCollisionEntityTransform, which game version 115 no longer has */
static volatile LONG g_fovIn;   /* 0.24.8: the line-of-sight thread is inside FieldOfView_Server::Update */
static int fov_lock_pre(DK2ML_Regs* r, void* u) { (void)r; (void)u; opfx_fov_acquire(); InterlockedExchange(&g_fovIn, 1); return DK2ML_CALL_ORIGINAL; }
static void fov_lock_post(DK2ML_Regs* r, void* u) { (void)r; (void)u; InterlockedExchange(&g_fovIn, 0); opfx_fov_release(); }
static void upd_col_xform(void* e) { opfx_fov_acquire(); opfx_col_xform(e); opfx_fov_release(); }
static void fov_lock_hook(const DK2ML_API* a)
{
    void* fu = a->ResolveSymbol("FieldOfView_Server::Update");
    if (!fu || a->CreateSafeHook(fu, fov_lock_pre, fov_lock_post, NULL) != DK2ML_OK || a->EnableHook(fu) != DK2ML_OK)
        a->Log("WARNING: FieldOfView_Server::Update not hooked: moving shapes may race the game's line-of-sight thread");
}
static EntityIntFn g_updFOV, g_updPath; static int g_fovRemove = -1; static int32_t o_scale = -1;
/* take back what 0.4-0.8's SetTransform registered for a body: a fog-of-war blocker and a pathfinding obstacle */
/* Common_Frame runs the server's update with g_pGameCommon set to the server, then the client's with it set to the
 * client, and our frame tick runs in the client's. Server-side calls made from there (AI::sGoto::StopMoving, which sends
 * the waypoints event; crouch and equip commands; a server copy's transform, pathfinding and fog data) went through
 * the client: their network commands went out on the client's stream, where the server read the waypoints event's
 * number (4) as CCMD_CONNECT and froze the mission (0.11.1). Each such call now runs with g_pGameCommon on the server. */
static void** g_commonPtr; static void** g_serverPtr; static void** g_clientPtr;   /* g_pGameClient (0.25.0: the watchdog) */
/* 0.24.8: the crash of 2026-12-09 22:09 (PhysX IncrementalAABBTree::updateFast on the line-of-sight thread, inside its
 * scene-query flush). GameServer::Update waits for that thread, runs the server's frame, then starts it again; it runs
 * all through the client's frame, where the game itself only changes the client's physics. Our frame ticks change the
 * server's from there: a kill or a knock-down (TakeDamage -> Die: shapes taken out of the scene queries), a crouch,
 * an AI stop that deletes waypoints, fog and path data. A call that can change the server holds the shared lock for
 * its length now (it waits for the thread's Update to end; the server's frame itself never waits on it, so no
 * deadlock); a read-only one (OnServer(false): sight tests, which lock their own rays) doesn't. */
struct OnServer {
    void* save; bool lk;
    explicit OnServer(bool write = true) : save(g_commonPtr ? *g_commonPtr : NULL), lk(write)
    { if (lk) opfx_fov_acquire(); if (g_commonPtr && g_serverPtr && *g_serverPtr) *g_commonPtr = *g_serverPtr; }
    ~OnServer() { if (g_commonPtr) *g_commonPtr = save; if (lk) opfx_fov_release(); }
};
/* 0.24.8: the guard, and the probe. The game's own server collision changes that aren't inlined (an entity's collision
 * made or destroyed, a shape added, its transform, its collision data and flags) take the lock too when they act on
 * the server and this thread doesn't hold it already: in the server's frame it costs nothing (the thread is waiting),
 * anywhere else it waits for the thread. One that had to wait is logged with where it was called from: something
 * this doesn't cover yet. SetEntityFlags, inlined in Die and others, can't be hooked: those come through OnServer. */
/* 0.29.1: game version 115 makes an entity's collision inside UpdateCollisionData, moves it inside SetTransform and changes
 * its flags inside SetCollisionFlags (CreateEntity, UpdateCollisionEntityTransform and UpdateFlags are gone) */
enum { CG_DESTROY, CG_ADDSHAPE, CG_XFORM, CG_COLDATA, CG_FLAGS, CG_N };
static const char* const c_cgName[CG_N] = { "CollisionWorld::DestroyEntity", "CollisionWorld::AddEntityShape",
    "?SetTransform@Entity_Common@@QEAAXAEBVVector3@@AEBVMatrix3@@M@Z", "Entity_Common::UpdateCollisionData", "Entity_Common::SetCollisionFlags" };
static int32_t o_cgCol = -1; static const DK2ML_API* g_cgApi;
static bool cg_server(int k, const DK2ML_Regs* r)
{
    if (!g_serverPtr || !*g_serverPtr) return false;
    if (k <= CG_ADDSHAPE) return o_cgCol >= 0 && (void*)r->rcx == *(void**)((unsigned char*)*g_serverPtr + o_cgCol);
    return g_commonPtr && *g_commonPtr == *g_serverPtr;
}
static int cg_pre(DK2ML_Regs* r, void* u)
{
    int k = (int)(intptr_t)u; r->scratch[0] = 0;
    if (opfx_fov_lock()->owner == GetCurrentThreadId() || !cg_server(k, r)) return DK2ML_CALL_ORIGINAL;
    bool busy = g_fovIn != 0;
    LARGE_INTEGER t0, t1, f; if (busy) QueryPerformanceCounter(&t0);
    opfx_fov_acquire(); r->scratch[0] = 1;
    if (busy) {
        static volatile LONG logs;
        if (InterlockedIncrement(&logs) <= 40 && g_cgApi) {
            QueryPerformanceCounter(&t1); QueryPerformanceFrequency(&f);
            uintptr_t ra = r->stack ? (uintptr_t)r->stack[0] : 0; HMODULE m = NULL; char path[MAX_PATH] = "?"; const char* base = path;
            if (ra && GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)ra, &m) && m &&
                GetModuleFileNameA(m, path, MAX_PATH)) { const char* s = strrchr(path, '\\'); if (s) base = s + 1; }
            g_cgApi->Log("line-of-sight guard: %s on the server's physics while the line-of-sight thread worked, called from %s+0x%llX: held back %.2f ms",
                         c_cgName[k], base, (unsigned long long)(m ? ra - (uintptr_t)m : ra), (double)(t1.QuadPart - t0.QuadPart) * 1000.0 / (double)f.QuadPart);
        }
    }
    return DK2ML_CALL_ORIGINAL;
}
static void cg_post(DK2ML_Regs* r, void* u) { (void)u; if (r->scratch[0]) opfx_fov_release(); }
static void cg_hook(const DK2ML_API* a)
{
    g_cgApi = a; o_cgCol = a->GetFieldOffset("GameCommon", "m_pCollisionWorld");
    int ok = 0;
    for (int k = 0; k < CG_N; k++) {
        void* f = a->ResolveSymbol(c_cgName[k]);
        if (f && a->CreateSafeHook(f, cg_pre, cg_post, (void*)(intptr_t)k) == DK2ML_OK && a->EnableHook(f) == DK2ML_OK) ok++;
        else a->Log("line-of-sight guard: %s not hooked", c_cgName[k]);
    }
    LOGV("line-of-sight guard: %d of %d server collision changes wait for the line-of-sight thread (collision world at %d)", ok, CG_N, o_cgCol);
}
static void unblock(unsigned char* e)
{
    if (!e) return;
    if (g_updFOV && g_fovRemove >= 0) g_updFOV(e, g_fovRemove);
    if (g_updPath) g_updPath(e, 0);   /* 0 = remove (SetTransform's first call), 1 = add */
}
static unsigned char *g_serverList, *g_clientList; static void** g_selected;
static int32_t o_hiddenFow = -1;   /* Entity_Client::m_bHiddenInFOW */
static int32_t o_deathRot = -1, o_srcRot = -1, o_dstRot = -1, o_fwdLag = -1, o_look = -1, o_aim = -1, o_head = -1;
static int32_t o_fwd = -1;   /* 0.25.0: Entity_Common::m_forward */
/* 0.29.1: the two virtual slots Drag calls through, each used only if Human_Server's table holds the function it was read
 * as there (was: only on game version 114, 0.25.0 code check 9), so a game update that moves neither costs nothing */
static bool g_eyeSlot, g_typeSlot;
static void slots_check(const DK2ML_API* a)
{
    void** vt = (void**)a->ResolveSymbol("??_7Human_Server@@6B@"); if (!vt) return;
    void* ey = a->ResolveSymbol("?GetEyeParams@Human_Server@@UEBAXAEAVVector3@@0AEAUsFOV_Template@@@Z"), * ty = a->ResolveSymbol("?GetType@Human_Server@@UEBAPEBVEntityType@@XZ");
    g_eyeSlot = ey && vt[0x88 / 8] == ey; g_typeSlot = ty && vt[1] == ty;
}
static void menu_reset(void);   /* 0.25.0: below, with the menu */
static int32_t o_id = -1, o_health = -1, o_origin = -1, o_quat = -1, o_name = -1, o_type = -1, o_moveMod = -1, o_srcOrigin = -1, o_dstOrigin = -1;

/* the entity in a type list (LinkedList: next at 8, owner at 24) with this id */
static unsigned char* find_by_id(unsigned char* list, uint32_t id)
{
    if (!list) return NULL;
    unsigned char* n = *(unsigned char**)(list + 8);
    for (int guard = 0; n && n != list && guard < 4096; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (e && *(uint32_t*)(e + o_id) == id) return e;
    }
    return NULL;
}
static const char* name_of(const unsigned char* e)
{
    const char* s = *(const char* const*)(e + o_name); if (!s) s = "?";
    if (o_type < 0 || o_id < 0 || *(const int*)(e + o_type) == 0) return s;
    static char buf[8][64]; static int k; char* b = buf[k++ & 7];   /* 0.24.4: enemies share names ("Rabble"): their id too */
    snprintf(b, 64, "%s #%u", s, *(const uint32_t*)(e + o_id)); return b;
}
static float* org(unsigned char* e) { return (float*)(e + o_origin); }

/* the drag: who, whom, the dragger's path since the grab (newest last), and the speed modifier we put on */
#define TRAIL 512
/* Several drags at once (0.11): slots 0, 4 and 5 are the player's (F3, the ring menu), 1-3 enemies hauling their wounded away.
 * The drag code works on *g_cur (D); the per-frame ticks walk every slot, everything else uses slot 0. */
struct Drag {
    bool on; uint32_t dragger, body; float trail[TRAIL][2]; int n; int modBase, modSet; float face[2]; int frames; float at[2];
    bool moved; float look[2]; bool hasLook; bool rag; bool wasCrouched; int prevSlot; int ticks;
    struct { bool on; uint32_t body; float last[2]; } tr;   /* the blood trail */
};
#define NDRAG 6
#define NRESC 4   /* slots 1..NRESC-1 are the enemies'; 0 and NRESC.. the player's (0.12.2: three operators can drag at once) */
static Drag g_drags[NDRAG]; static Drag* g_cur = g_drags;
#define D (*g_cur)
#define T (g_cur->tr)
static Drag* drag_of_dragger(uint32_t id) { for (auto& d : g_drags) if (d.on && d.dragger == id) return &d; return NULL; }
static Drag* drag_of_body(uint32_t id) { for (auto& d : g_drags) if (d.on && d.body == id) return &d; return NULL; }
static bool g_ragOn;
/* bodies that have been dragged this mission: the game would replay their fall animation whenever their state changes */
static uint32_t dragged[256]; static int nDragged;
static bool rp_track_body(uint32_t id);   /* 0.29.0: a body the replay plays a drag of */
static bool replaying(void);
static bool was_dragged(uint32_t id) { for (int i = 0; i < nDragged; i++) if (dragged[i] == id) return true; return replaying() && rp_track_body(id); }

/* --- the dragger's stance and weapon, through the game's own commands ---
 * Human_Server::CmdQueueCrouch(bool) queues HUMAN_CMD_CROUCH / STANDUP (ProcessCmdCrouchToggle plays crouchDownTimeMsec,
 * then sets MOVEFLAG_CROUCHED in m_moveFlags); it drops a repeat of the last queued one, so asking again is safe. The
 * game then picks crouched walks, backwards ones (*_crouch_walk_b) when moving away from where the human looks.
 * A weapon switch is CreateQueueCommand(HUMAN_CMD_EQUIP_ITEM, ProcessCmdItemEquip) with the inventory slot at +0x58
 * (as AI::Human_ReadyFirearm does: slot 1 = PRIMARY_WEAPON, 5 = SECONDARY_WEAPON). */
typedef void (*CrouchFn)(void* self, bool crouch);
typedef unsigned char* (*QueueCmdFn)(void* self, int cmd, void* fn, void* fn2);
static CrouchFn g_cmdCrouch; static QueueCmdFn g_queueCmd; static void* g_procEquip;
static int g_cmdEquip = -1, g_slotSecondary = 5, g_badguy = 1; static uint32_t g_crouchFlag = 0x20;
static int32_t o_moveFlags = -1, o_inv = -1, o_equipped = -1, o_inView = -1, o_surr = -1, o_arrest = -1;
static void* inv_slot(unsigned char* s, int i) { return *(void**)(s + o_inv + 8 * i); }
static int equipped_slot(unsigned char* s)
{
    if (o_inv < 0 || o_equipped < 0) return -1;
    void* eq = *(void**)(s + o_equipped);
    if (eq) for (int i = 0; i < 27; i++) if (inv_slot(s, i) == eq) return i;
    return -1;
}
static void queue_equip(unsigned char* s, int slot)
{
    if (!g_queueCmd || !g_procEquip || g_cmdEquip < 0 || slot < 0 || !inv_slot(s, slot)) return;
    unsigned char* c = g_queueCmd(s, g_cmdEquip, g_procEquip, NULL);
    if (c) *(int*)(c + 0x58) = slot;
}
/* 0.29.2: someone downed in the middle of an order (a grenade throw, a door, a charge) got up stuck. Such an order holds
 * them still (MOVEFLAG_STAND) and their view (the two LOCK flags), and a command queued behind it lets go again; but
 * Human_Server::Die empties the queue and leaves the flags, and the item in hand stays where it was in its use, so a
 * revived operator first finished the throw and then never moved. Called as they come back: the flags go as
 * ProcessCmdMovementToggle and ProcessCmdViewToggle clear them, the use is called off (nothing is spent: a grenade is
 * only counted as it leaves the hand) and a weapon is drawn again. */
static uint32_t g_mfStand, g_mfView, g_mfAim; static int32_t o_lookOwner = -1, o_eqState = -1, o_eqNext = -1, o_eqTimer = -1, o_eqDur = -1;
static int g_eqReady = -1, g_slotPrimary = -1;
/* 0.29.3 (a player: someone revived got up with no weapon in hand): an order that takes the weapon away (a grenade, a
 * charge) gives it back with a command queued behind it, which Die empties too. Downed with the grenade just thrown, or
 * out but not thrown yet, the item in hand is at rest and nothing above saw it. An operator with anything but a weapon in
 * hand draws one now; with nothing in hand too, unless they held nothing by choice as they went down (no order going:
 * a weapon kept holstered). */
static int32_t o_cmdHead = -1, o_cmdTail = -1;
static uint32_t g_unarmed[32]; static int nUnarmed;
static void unarmed_note(unsigned char* h)   /* each hit on someone standing, before it lands */
{
    if (o_equipped < 0 || o_cmdHead < 0 || o_cmdTail < 0) return;
    uint32_t id = *(uint32_t*)(h + o_id); int at = -1; for (int i = 0; i < nUnarmed; i++) if (g_unarmed[i] == id) at = i;
    bool choice = !*(void**)(h + o_equipped) && *(int32_t*)(h + o_cmdHead) == *(int32_t*)(h + o_cmdTail);
    if (choice && at < 0 && nUnarmed < 32) g_unarmed[nUnarmed++] = id;
    else if (!choice && at >= 0) g_unarmed[at] = g_unarmed[--nUnarmed];
}
static bool unarmed_by_choice(uint32_t id) { if (o_cmdHead < 0 || o_cmdTail < 0) return true; for (int i = 0; i < nUnarmed; i++) if (g_unarmed[i] == id) return true; return false; }
/* 0.29.4: the same with what only a queued command ends. A stun or a fire is over once ProcessCmdStatusEffects sets its
 * time back to -1 (the game tests for -1, not the clock), so someone downed while stunned or burning got up stunned or
 * burning for good. An operator an order had kneeling (a reload, a launcher, a drag) stayed crouched; they get up standing. */
static int32_t o_stunned = -1, o_burning = -1;
/* 0.29.7: no movement order outlives a fall: an operator's server copy is emptied of them as they go down and again as they
 * get up, and the client's copy is too (client_orders_clear). Human_Server::Die empties the route, but tells the client
 * only if there was one: with the route already walked the client kept its points, the first order after a revive was
 * sent as an addition to them, and the server filled in the ones it didn't have with zeros (the middle of the map). */
typedef void (*HumanFn)(void* h);
static HumanFn g_delActWPs, g_sendWPs;
static int32_t o_sRoute = -1, o_sBranch = -1, o_sBranchIdx = -1, o_wPts = -1, o_wPar = -1, o_wIdx = -1, o_wWait = -1, o_wLoop = -1;
static void waypoints_empty(unsigned char* w)   /* List<T>: capacity, data at +8, count at +16 */
{
    *(int32_t*)(w + o_wPts + 16) = 0; *(int32_t*)(w + o_wPar + 16) = 0;
    *(int32_t*)(w + o_wIdx) = 0; *(int32_t*)(w + o_wWait) = 0; *(bool*)(w + o_wLoop) = false;
}
static void server_orders_clear(unsigned char* h)
{
    if (!g_sendWPs || o_type < 0 || *(int*)(h + o_type) != 0) return;   /* operators: an enemy's route is the AI's */
    OnServer sv;
    int pts = *(int32_t*)(h + o_sRoute + o_wPts + 16);
    g_delActWPs(h);
    waypoints_empty(h + o_sRoute); waypoints_empty(h + o_sBranch); *(int32_t*)(h + o_sBranchIdx) = -1;   /* -1: no branch, as the game makes them */
    g_sendWPs(h);   /* always */
    LOGV("orders: %s's cleared (%d route points)", name_of(h), pts);
}
static void revive_unlock(unsigned char* h)
{
    server_orders_clear(h);
    if (o_moveFlags < 0 || !g_mfStand) return;
    uint32_t* mf = (uint32_t*)(h + o_moveFlags), was = *mf;
    *mf &= ~(g_mfStand | g_mfAim);
    if (o_lookOwner >= 0 && *(uint32_t*)(h + o_lookOwner) == 0) *mf &= ~g_mfView;   /* someone else's hold on the view stays, as in the game */
    if (o_stunned >= 0) *(int32_t*)(h + o_stunned) = -1;
    if (o_burning >= 0) *(int32_t*)(h + o_burning) = -1;
    unsigned char* it = o_equipped >= 0 ? *(unsigned char**)(h + o_equipped) : NULL; int st = -1;
    bool op = o_type >= 0 && *(int*)(h + o_type) == 0, draw = false; int slot = equipped_slot(h);
    if (op) *mf &= ~g_crouchFlag;   /* not the others: someone who surrendered kneels */
    if (it && g_eqReady >= 0 && o_eqState >= 0 && o_eqNext >= 0 && o_eqTimer >= 0 && o_eqDur >= 0) {
        st = *(int*)(it + o_eqState);
        if (st != g_eqReady) { *(int*)(it + o_eqState) = *(int*)(it + o_eqNext) = g_eqReady; *(int*)(it + o_eqTimer) = *(int*)(it + o_eqDur) = 0; }
        draw = op || (was & g_mfStand) || st != g_eqReady;
    }
    else if (!it) draw = op && !unarmed_by_choice(*(uint32_t*)(h + o_id));
    draw = draw && o_inv >= 0 && g_slotPrimary >= 0 && slot != g_slotPrimary && slot != g_slotSecondary;
    if (draw) { OnServer sv; queue_equip(h, inv_slot(h, g_slotPrimary) ? g_slotPrimary : g_slotSecondary); }
    LOGV("revive: %s free to move (move flags 0x%X -> 0x%X, item in hand: slot %d, was in state %d%s)", name_of(h), was, *mf, slot, st, draw ? "; draws a weapon" : "");
}
static bool is_crouched(unsigned char* s) { return o_moveFlags >= 0 && (*(uint32_t*)(s + o_moveFlags) & g_crouchFlag) != 0; }
/* on the grab: crouch, sidearm out (remembering what to give back) */
static void dragger_ready(unsigned char* s)
{
    OnServer sv;
    D.wasCrouched = is_crouched(s); D.prevSlot = -1; D.ticks = 0;
    if (g_crouchDrag && g_cmdCrouch && o_moveFlags >= 0 && !D.wasCrouched) g_cmdCrouch(s, true);
    if (g_pistolDrag && o_inv >= 0 && inv_slot(s, g_slotSecondary)) {
        int cur = equipped_slot(s);
        if (cur != g_slotSecondary) { D.prevSlot = cur; queue_equip(s, g_slotSecondary); }
    }
}
/* on letting go: stand back up (unless crouched before) and take the old weapon back */
static void dragger_done(unsigned char* s)
{
    OnServer sv;
    if (!s || *(float*)(s + o_health) <= 0) return;
    if (g_crouchDrag && g_cmdCrouch && o_moveFlags >= 0 && !D.wasCrouched) g_cmdCrouch(s, false);
    if (D.prevSlot >= 0) queue_equip(s, D.prevSlot);
    D.prevSlot = -1;
}
/* a living, free enemy among those the human sees (m_entitiesInView: List<uint32> = capacity, ids at +8, count at +16) */
static bool enemy_in_view(unsigned char* h)
{
    if (o_inView < 0 || o_type < 0) return false;
    int foe = *(int*)(h + o_type) == 0 ? g_badguy : 0;   /* operators look for bad guys, bad guys for operators */
    struct Lk { Lk() { opfx_fov_acquire(); } ~Lk() { opfx_fov_release(); } } lk;   /* 0.25.0 (code check 7): FieldOfView_Server fills it */
    int n = *(int*)(h + o_inView + 16); const uint32_t* ids = *(const uint32_t* const*)(h + o_inView + 8);
    if (!ids || n <= 0 || n > 1024) return false;
    for (int i = 0; i < n; i++) {
        unsigned char* e = find_by_id(g_serverList, ids[i]);
        if (!e || *(int*)(e + o_type) != foe || *(float*)(e + o_health) <= 0) continue;
        if ((o_surr >= 0 && *(bool*)(e + o_surr)) || (o_arrest >= 0 && *(bool*)(e + o_arrest))) continue;
        return true;
    }
    return false;
}

static void trail_push(float x, float z)
{
    if (D.n == TRAIL) { memcpy(D.trail[0], D.trail[TRAIL / 2], sizeof(D.trail[0]) * (TRAIL / 2)); D.n = TRAIL / 2; }
    D.trail[D.n][0] = x; D.trail[D.n][1] = z; D.n++;
}
/* the point dist metres back along the trail from its newest end; false if the trail is shorter than that */
static bool trail_at(float dist, float* out)
{
    float need = dist;
    for (int i = D.n - 1; i > 0; i--) {
        float dx = D.trail[i - 1][0] - D.trail[i][0], dz = D.trail[i - 1][1] - D.trail[i][1], l = sqrt_nr(dx * dx + dz * dz);
        if (l >= need) { float f = need / l; out[0] = D.trail[i][0] + dx * f; out[1] = D.trail[i][1] + dz * f; return true; }
        need -= l;
    }
    return false;
}
static bool trail_back(float* out) { return trail_at(GAP, out); }

static void place(unsigned char* e, float x, float z, const float* fwd, bool client);
static void release(const char* why)
{
    if (!D.on) return;
    unsigned char* s = find_by_id(g_serverList, D.dragger);
    if (s && o_moveMod >= 0 && *(int*)(s + o_moveMod) == D.modSet) *(int*)(s + o_moveMod) = D.modBase;
    dragger_done(s);
    unsigned char* b = find_by_id(g_serverList, D.body);
    /* a ragdoll moves its server copy once it has come to rest (rag_settled): moving it now, mid-fall, upset it */
    if (D.rag) { unsigned char* c = find_by_id(g_clientList, D.body); if (c) rag_release(c); D.rag = false; }
    else if (b && D.moved) { float fwd[3] = { D.face[0], 0.0f, D.face[1] }; place(b, D.at[0], D.at[1], fwd, false); }
    LOGV("let go (%s)", why);
    D.on = false;
}

/* The game's yaw convention (from the log: forward (1, 0, 0) has quat (0, 0.70, 0, 0.72)): forward = (sin a, 0, cos a),
 * quat = (0, sin a/2, 0, cos a/2). Built without trig from the facing's own x and z. */
static void yaw_quat(float fx, float fz, float* q)
{
    float c = sqrt_nr((1.0f + fz) * 0.5f), s = sqrt_nr((1.0f - fz) * 0.5f); if (fx < 0) s = -s;
    q[0] = 0; q[1] = s; q[2] = 0; q[3] = c;
}
/* place one human (server or client) at x, z (its own height kept), facing fwd (flat, unit length) */
static void place(unsigned char* e, float x, float z, const float* fwd, bool client)
{
    float o[3] = { x, org(e)[1], z }, q[4]; yaw_quat(fwd[0], fwd[2], q);
    /* Not Entity_Common::SetTransform: besides the transform it re-registers the entity with the pathfinder and the
     * fog of war (UpdatePathfindingData, then a virtual UpdateFOVData), which the game never does for humans: the body
     * became a wall for sight. SetTransformRaw (origin, axes, quat, AABB) + the physics shape only. */
    float m3[16]; g_quatToM3(q, m3);
    if (!client) {
        OnServer sv;
        g_setTransformRaw(e, o, m3, *(float*)(e + o_scale));
        upd_col_xform(e);
        return;
    }
    g_setTransformRaw(e, o, m3, *(float*)(e + o_scale));
    upd_col_xform(e);
    /* the client draws from its own interpolation, which would turn the body straight back: set both of its ends */
    if (o_srcOrigin >= 0 && o_dstOrigin >= 0) { memcpy(e + o_srcOrigin, o, 12); memcpy(e + o_dstOrigin, o, 12); }
    if (o_srcRot >= 0 && o_dstRot >= 0) { memcpy(e + o_srcRot, q, 16); memcpy(e + o_dstRot, q, 16); }
    /* a dead or downed human's Human_Client::Update sets its rotation from m_targetDeathOrientation every frame */
    if (o_deathRot >= 0) memcpy(e + o_deathRot, q, 16);
    if (o_fwdLag >= 0) for (int i = 0; i < 3; i++) memcpy(e + o_fwdLag + 12 * i, fwd, 12);   /* previous, current, next */
}

static void grab(unsigned char* s, unsigned char* best);
static bool is_player_slot(const Drag* d) { int i = (int)(d - g_drags); return i == 0 || i >= NRESC; }
/* the drag slot for an operator: the one they are dragging in, else a free player slot, else none */
static Drag* player_slot(uint32_t dragger)
{
    if (Drag* g = drag_of_dragger(dragger)) return g;
    for (auto& d : g_drags) if (!d.on && is_player_slot(&d)) return &d;
    return NULL;
}
static void try_grab(void)
{
    unsigned char* sel = g_selected ? (unsigned char*)*g_selected : NULL;
    if (!sel) { LOGV("F3: no operator selected"); return; }
    uint32_t id = *(uint32_t*)(sel + o_id);
    if (Drag* g = drag_of_dragger(id)) { g_cur = g; release("F3"); g_cur = g_drags; return; }
    unsigned char* s = find_by_id(g_serverList, id);
    if (!s || *(float*)(s + o_health) <= 0) return;
    unsigned char* best = NULL; float bestD = GRAB_RANGE * GRAB_RANGE;
    unsigned char* n = *(unsigned char**)(g_serverList + 8);
    for (int guard = 0; n && n != g_serverList && guard < 4096; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!e || e == s || *(float*)(e + o_health) != INCAP_HP) continue;
        if (o_type >= 0 && *(int*)(e + o_type) != 0) continue;   /* operators only (eHumanType 0) */
        if (drag_of_body(*(uint32_t*)(e + o_id))) continue;      /* someone already has them */
        /* 0.12.2: where the body is drawn, as the ring menu measures (a released ragdoll's server copy only follows once
         * it is at rest: F3 found nobody in range of a body the operator stood over) */
        unsigned char* ec = find_by_id(g_clientList, *(uint32_t*)(e + o_id)); const float* p = org(ec ? ec : e);
        float dx = p[0] - org(s)[0], dz = p[2] - org(s)[2], d2 = dx * dx + dz * dz;
        if (d2 < bestD) { bestD = d2; best = e; }
    }
    if (!best) { LOGV("F3: no incapacitated operator within %.1f m of %s", GRAB_RANGE, name_of(s)); return; }
    Drag* slot = player_slot(id);
    if (!slot) { api->Log("F3: three operators are already dragging"); return; }
    g_cur = slot; grab(s, best); g_cur = g_drags;
}

/* s (server dragger) takes hold of best (server body) */
static void grab(unsigned char* s, unsigned char* best)
{
    uint32_t id = *(uint32_t*)(s + o_id);
    float bdx = org(best)[0] - org(s)[0], bdz = org(best)[2] - org(s)[2], bestD = bdx * bdx + bdz * bdz;
    if (D.on) release("grabbing another");
    { OnServer sv; unblock(best); }
    unblock(find_by_id(g_clientList, *(uint32_t*)(best + o_id)));
    D.on = true; D.dragger = id; D.body = *(uint32_t*)(best + o_id); D.n = 0;
    trail_push(org(best)[0], org(best)[2]); trail_push(org(s)[0], org(s)[2]);
    D.modBase = o_moveMod >= 0 ? *(int*)(s + o_moveMod) : 0; D.modSet = D.modBase - DRAG_SLOW;
    if (o_moveMod >= 0) *(int*)(s + o_moveMod) = D.modSet;
    D.face[0] = ((const float*)(best + o_fwd))[0]; D.face[1] = ((const float*)(best + o_fwd))[2]; D.frames = 0; D.moved = false; D.hasLook = false;
    if (!was_dragged(D.body) && nDragged < 256) dragged[nDragged++] = D.body;
    dragger_ready(s);
    unsigned char* bc = find_by_id(g_clientList, D.body);
    D.rag = g_ragOn && g_useRagdoll && bc && rag_grab(bc);
    const float* fq = (const float*)(best + o_quat); const float* ff = (const float*)(best + o_fwd);
    LOGV("%s grabs %s (%.1f m away; body forward %.2f %.2f %.2f, quat %.2f %.2f %.2f %.2f)", name_of(s), name_of(best),
             sqrt_nr(bestD), ff[0], ff[1], ff[2], fq[0], fq[1], fq[2], fq[3]);
}

static void drag_tick(void)
{
    if (!D.on) return;
    unsigned char* s = find_by_id(g_serverList, D.dragger), * b = find_by_id(g_serverList, D.body);
    if (!s || !b) { release("gone"); return; }
    if (*(float*)(s + o_health) <= 0) { release("dragger down"); return; }
    if (*(float*)(b + o_health) != INCAP_HP) { release("body no longer incapacitated"); return; }
    /* keep the slowdown on top of whatever the game sets (sprinting changes the same number) */
    if (o_moveMod >= 0) { int cur = *(int*)(s + o_moveMod); if (cur != D.modSet) { D.modBase = cur; D.modSet = cur - DRAG_SLOW; *(int*)(s + o_moveMod) = D.modSet; } }
    /* stay crouched: a crouch waypoint or order may have stood them up */
    if (g_crouchDrag && g_cmdCrouch && ++D.ticks % 30 == 0 && !is_crouched(s)) { OnServer sv; g_cmdCrouch(s, true); }
    /* follow the dragger as drawn (the client's smoothed position), not the server's, which moves in ticks. But a
     * dragger hidden in the fog of war gets no updates: its client copy stands still while the server's walks on, so
     * the body stopped and then jumped when the dragger came back into view (0.11.1). Hidden, the server's it is. */
    unsigned char* sc = find_by_id(g_clientList, D.dragger), * c = find_by_id(g_clientList, D.body);
    if (sc && o_hiddenFow >= 0 && *(bool*)(sc + o_hiddenFow)) sc = NULL;
    float sx = sc ? org(sc)[0] : org(s)[0], sz = sc ? org(sc)[2] : org(s)[2];
    if (++D.frames == 90 && c) {   /* check our facing sticks: the game may set it back each tick */
        const float* fs = (const float*)(b + o_fwd); const float* fc = (const float*)(c + o_fwd);
        LOGV("facing check: set (%.2f %.2f), server (%.2f %.2f), client (%.2f %.2f)", D.face[0], D.face[1], fs[0], fs[2], fc[0], fc[2]);
    }
    /* the body moves along the dragger's trail once that is GAP long */
    float lx = D.trail[D.n - 1][0] - sx, lz = D.trail[D.n - 1][1] - sz;
    if (lx * lx + lz * lz >= 0.01f * 0.01f) {
        trail_push(sx, sz);
        float t[2]; if (trail_back(t)) { D.at[0] = t[0]; D.at[1] = t[1]; D.moved = true; }
    }
    if (D.rag && c) {   /* the ragdoll follows the hand on its own: only tell it where the dragger is */
        /* the hand on the dragger's path, holdReach behind them (else straight at them, as before) */
        float anchor[2]; bool onPath = trail_at(g_rag.holdReach, anchor);
        rag_hold(c, sx, sz, onPath ? anchor : NULL);
        float p[2];
        if (rag_pelvis(c, p)) {
            const float* cf = (const float*)(c + o_fwd);
            D.at[0] = p[0]; D.at[1] = p[1]; D.moved = true; D.face[0] = cf[0]; D.face[1] = cf[2];
            float fx = p[0] - sx, fz = p[1] - sz, fl = sqrt_nr(fx * fx + fz * fz);
            if (fl > 0.05f) { D.look[0] = fx / fl; D.look[1] = fz / fl; D.hasLook = true; }
            return;
        }
        D.rag = false;   /* the ragdoll was dropped (failed): carry on with the plain drag from here */
        D.n = 0; trail_push(org(c)[0], org(c)[2]); trail_push(sx, sz);
    }
    float bx = D.moved ? D.at[0] : org(b)[0], bz = D.moved ? D.at[1] : org(b)[2];
    /* the body's head end stays turned to the dragger (to where the dragger is now, not along the path) */
    float fx = sx - bx, fz = sz - bz, fl = sqrt_nr(fx * fx + fz * fz);
    if (fl > 0.05f) {
        float ax = D.face[0] * 0.8f + g_faceSign * fx / fl * 0.2f, az = D.face[1] * 0.8f + g_faceSign * fz / fl * 0.2f, al = sqrt_nr(ax * ax + az * az);
        if (al > 1e-3f) { D.face[0] = ax / al; D.face[1] = az / al; }
        D.look[0] = -fx / fl; D.look[1] = -fz / fl; D.hasLook = true;
    }
    float fwd[3] = { D.face[0], 0.0f, D.face[1] };
    /* only the drawn (client) copy moves during the drag: moving the server copy sends a state update, and each one
     * restarts the client's incapacitated_fall. The server copy gets the final spot on letting go. */
    if (c) place(c, bx, bz, fwd, true);
    if (!D.moved) { D.at[0] = bx; D.at[1] = bz; D.moved = true; }
}

/* The dragger looks at the body. Human_Server::UpdateAimLookDirections(dt) turns the look, aim and head
 * DirectionInterpolators (previous 0, current 12, next 24) towards their "next", then sets the entity's forward to the
 * look. Whatever set "next" this tick (movement, orders) is overridden just before that, for the dragger only. */
static void on_frame(const DK2ML_Event* e, void* u);
/* 0.16.3: if dk2ml's frame event stops coming (seen in some sessions after the main menu), drags ordered from the menu
 * never started (pending_tick is per frame). The server updates every human each tick regardless: from here, at most
 * once per tick of the wall clock, once the event has been missing for a quarter of a second. */
static unsigned long g_frameEvTick, g_frameFallTick;
static void pending_tick(void); static void rescue_tick(void);
/* 0.25.0 (code check 5): a replay plays the mission's recorded snapshots (GameClient::Net_ProcessSnapshot checks
 * IsReplay); nothing of Drag's is simulated while one plays */
static bool replaying(void) { return api && api->structSize > offsetof(DK2ML_API, IsReplaying) && api->IsReplaying && api->IsReplaying(); }
static void frame_watchdog(void)
{
    unsigned long now = GetTickCount();
    if (!g_frameEvTick || now - g_frameEvTick < 250 || now == g_frameFallTick) return;
    g_frameFallTick = now;
    static int logs; if (logs++ < 3) api->Log("dk2ml's frame event hasn't come for %lu ms: running the menu orders from the server update", now - g_frameEvTick);
    /* 0.25.0 (code check 1): not the whole frame step. Inside the server's update g_pGameCommon is the server, and the
     * client-side placement (drag_tick, rag_frame, the hand) would have moved client entities through the server's
     * collision world. Only the orders and rescues run, with g_pGameCommon put back to the client for them (they take
     * the server themselves where they need it); nothing is drawn without a frame anyway. */
    if (replaying()) return;
    void* save = g_commonPtr ? *g_commonPtr : NULL;
    if (g_commonPtr && g_clientPtr && *g_clientPtr) *g_commonPtr = *g_clientPtr;
    pending_tick();
    rescue_tick();
    if (g_commonPtr) *g_commonPtr = save;
}
static int look_pre(DK2ML_Regs* r, void* u)
{
    frame_watchdog();
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx;
    Drag* g = h ? drag_of_dragger(*(uint32_t*)(h + o_id)) : NULL;
    if (!g_lookAtBody || !g || !g->hasLook) return DK2ML_CALL_ORIGINAL;
    if (g_pistolDrag && enemy_in_view(h)) return DK2ML_CALL_ORIGINAL;   /* an enemy in sight: the game aims and shoots */
    float d[3] = { g->look[0], 0.0f, g->look[1] };
    if (o_look >= 0) memcpy(h + o_look + 24, d, 12);
    if (o_aim >= 0) memcpy(h + o_aim + 24, d, 12);
    if (o_head >= 0) memcpy(h + o_head + 24, d, 12);
    return DK2ML_CALL_ORIGINAL;
}

/* 0.29.1: UpdateAimLookDirections is part of Human_Server::Update since game version 115; the call right before it there is
 * UpdateOrientationOnWaypoints(this), so this runs as that ends: the same moment */
static int orient_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; return DK2ML_CALL_ORIGINAL; }
static void orient_post(DK2ML_Regs* r, void* u) { DK2ML_Regs q = *r; q.rcx = r->scratch[0]; look_pre(&q, u); }

/* Human_Client::GetAnimsFromState(this, const sHumanState&, sBodyAnims& out) picks a body's animations when its state
 * changes; for health -10000 it writes "incapacitated_fall" into out (name at +0 and at +0x44, start times at +0x40 and
 * +0x84). It is picked again whenever the state comes over afresh: after a drag, and (0.11.1) each time a downed enemy
 * comes back out of the fog of war, so the fall played again from standing. A body gets its fall once; every later
 * pick is incapacitated_idle, until a revive (take_damage_post) or a new map clears it. */
static uint32_t g_fell[256]; static int nFell;
static bool has_fallen(uint32_t id) { for (int i = 0; i < nFell; i++) if (g_fell[i] == id) return true; return false; }
static void forget_fall(uint32_t id) { for (int i = 0; i < nFell; i++) if (g_fell[i] == id) { g_fell[i] = g_fell[--nFell]; return; } }
static int anims_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; r->scratch[1] = r->r8; return DK2ML_CALL_ORIGINAL; }
static int32_t o_baPrimDur = -1, o_baSec = -1, o_baSecDur = -1;
static void anims_post(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->scratch[0]; char* out = (char*)r->scratch[1];
    if (!h || !out) return;
    static const char fall[] = "incapacitated_fall", idle[] = "incapacitated_idle";
    for (int i = 0; fall[i]; i++) if (out[i] != fall[i]) return;
    uint32_t id = *(uint32_t*)(h + o_id);
    if (!was_dragged(id) && !has_fallen(id)) { if (nFell < 256) g_fell[nFell++] = id; return; }   /* the first fall plays */
    if (o_baSec < 0) return;
    memcpy(out, idle, sizeof idle); memcpy(out + o_baSec, idle, sizeof idle);   /* 0.25.0 (code check 9): sBodyAnims from the PDB */
    *(int*)(out + o_baPrimDur) = 0; *(int*)(out + o_baSecDur) = 0;
}

/* Incapacitation outside the campaign. Human_Server::TakeDamage rolls it (units.xml incapacitationChance /
 * incapacitationChanceCrit per class, doubled by the SurvivalRate doctrine) only when GameServer::m_isCampaignMap is
 * set, and nothing else in the game reads that flag. So it is switched on for the length of each TakeDamage call and
 * put back after (a depth count covers nested calls). */
static int32_t o_campaign = -1; static int tdDepth; static bool tdSaved;
static unsigned char* g_tdHuman; static float g_tdHealth;   /* the human Human_Server::TakeDamage is on, and its health before */
/* Reviving: Human_Server::TakeDamage, for a body at exactly -10000, sets the health to minus the damage when the damage
 * type is 1 or 2 (the medbag's damage="-999" damageType="1" gives 999 health). Logged for downed bodies. */
static void sync_body(uint32_t id);
static int take_damage_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx; const unsigned char* dmg = (const unsigned char*)r->rdx;
    if (tdDepth == 0) { g_tdHuman = h; g_tdHealth = h && o_health >= 0 ? *(float*)(h + o_health) : 0; }
    r->scratch[0] = (h && o_health >= 0 && *(float*)(h + o_health) == INCAP_HP) ? (uint64_t)h : 0;
    r->scratch[1] = h && o_health >= 0 && !r->scratch[0] ? (uint64_t)h : 0;
    if (h && o_health >= 0 && *(float*)(h + o_health) > 0) unarmed_note(h);   /* 0.29.3 */
    /* 0.22.1: a revive (negative damage of type 1 or 2: the medbag, OVERPRESSURE Medical waking someone) of a body that
     * was dragged: its server copy first goes where it is drawn. During a drag only the drawn ragdoll moves, so the one
     * woken mid-drag stood up back where the drag began. */
    if (r->scratch[0] && dmg && *(const float*)dmg < 0) { int t = *(const int*)(dmg + 4); if (t == 1 || t == 2) sync_body(*(uint32_t*)(h + o_id)); }
    if (r->scratch[0] && dmg && *(const float*)dmg > 0) LOGV("downed %s takes damage %.0f (type %d)", name_of(h), *(const float*)dmg, *(const int*)(dmg + 4));
    unsigned char* gs = g_serverPtr ? (unsigned char*)*g_serverPtr : NULL;
    if (gs && o_campaign >= 0) { if (tdDepth++ == 0) tdSaved = *(bool*)(gs + o_campaign); *(bool*)(gs + o_campaign) = g_incapEverywhere ? true : tdSaved; }
    return DK2ML_CALL_ORIGINAL;
}
static void take_damage_post(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->scratch[0];
    if (h) {
        float hp = *(float*)(h + o_health);
        if (hp > 0) {   /* revived: a later fall plays again, and any drag or menu order on them ends */
            uint32_t id = *(uint32_t*)(h + o_id);
            for (int i = 0; i < nDragged; i++) if (dragged[i] == id) { dragged[i] = dragged[--nDragged]; break; }
            forget_fall(id);
            revive_unlock(h);
            LOGV("%s revived (health %.0f)", name_of(h), hp);
        }
        else if (hp != INCAP_HP) LOGV("%s died (health %.0f)", name_of(h), hp);
    }
    else if (r->scratch[1] && *(float*)((unsigned char*)r->scratch[1] + o_health) == INCAP_HP) server_orders_clear((unsigned char*)r->scratch[1]);   /* 0.29.7: just went down */
    unsigned char* gs = g_serverPtr ? (unsigned char*)*g_serverPtr : NULL;
    if (gs && o_campaign >= 0 && tdDepth > 0 && --tdDepth == 0) *(bool*)(gs + o_campaign) = tdSaved;
}

/* A grenade (the medbag too) finds what it hits by a physics overlap around where it lands (GameCommon::
 * SphereVSWorldWithLOS on the server's collision world), so it sees each body's SERVER copy. During a drag only the
 * drawn copy moves, and a released ragdoll's server copy waits until it is at rest: a medbag thrown at the body as drawn
 * missed it. Just before any projectile goes off, every dragged body's server copy is put where it is drawn. */
static void sync_body(uint32_t id)
{
    unsigned char* b = find_by_id(g_serverList, id), * c = find_by_id(g_clientList, id);
    if (!b || !c || *(float*)(b + o_health) != INCAP_HP) return;
    float x = org(c)[0], z = org(c)[2], dx = x - org(b)[0], dz = z - org(b)[2];
    if (dx * dx + dz * dz < 0.05f * 0.05f) return;
    const float* cf = (const float*)(c + o_fwd);
    float l = sqrt_nr(cf[0] * cf[0] + cf[2] * cf[2]), fwd[3] = { 0.0f, 0.0f, 1.0f };
    if (l > 1e-3f) { fwd[0] = cf[0] / l; fwd[2] = cf[2] / l; }
    place(b, x, z, fwd, false);
    LOGV("detonation: %s's server copy moved %.2f m to where it is drawn", name_of(b), sqrt_nr(dx * dx + dz * dz));
}
/* Downed bodies don't stop thrown things. Ballistics::FilterOutProjectileCollisions (grenades), its _Preview twin (the
 * throw arc) and FilterOutBallisticCollisions (launched rounds) let a projectile through its own team, but any other
 * human blocks it whatever their health, so a downed enemy lying on the floor caught grenades like a standing one.
 * Each filter gets (Entity_Common*, flags, user data); a human at 0 health or below (downed: -10000) is skipped. */
static bool g_bodiesPassable = true;
typedef const void* (*TypeOfFn)(const void*);
static const void* const* g_humanTypePtr; static int64_t g_filtSkip = -1;
static int proj_filter_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    const unsigned char* e = (const unsigned char*)r->rcx;
    if (!g_bodiesPassable || !e || g_filtSkip < 0) return DK2ML_CALL_ORIGINAL;
    const void* const* vt = *(const void* const* const*)e;
    if (!vt || ((TypeOfFn)vt[1])(e) != *g_humanTypePtr) return DK2ML_CALL_ORIGINAL;
    if (*(const float*)(e + o_health) > 0.0f) return DK2ML_CALL_ORIGINAL;
    r->rax = (uint64_t)g_filtSkip;
    return DK2ML_SKIP_ORIGINAL;
}
static void proj_filter_init()
{
    g_humanTypePtr = (const void* const*)api->ResolveSymbol("?Type@Human_Template@@2PEBVEntityType@@EB");
    if (api->GetEnumValue("eColFilterResponse", "COL_FILTER_SKIP", &g_filtSkip) != DK2ML_OK) g_filtSkip = -1;
    static const char* const names[] = {
        "?FilterOutProjectileCollisions@Ballistics@@YA?AW4eColFilterResponse@@PEBVEntity_Common@@IPEAX@Z",
        "?FilterOutBallisticCollisions@Ballistics@@YA?AW4eColFilterResponse@@PEBVEntity_Common@@IPEAX@Z",
        "Ballistics::FilterOutProjectileCollisions_Preview" };
    int n = 0;
    if (g_typeSlot && g_humanTypePtr && g_filtSkip >= 0 && o_health >= 0)   /* 0.25.0 (code check 9): a virtual slot (vt[1]) */
        for (int i = 0; i < 3; i++) { void* f = api->ResolveSymbol(names[i]);
            if (f && api->CreateSafeHook(f, proj_filter_pre, NULL, NULL) == DK2ML_OK && api->EnableHook(f) == DK2ML_OK) n++; }
    api->Log("downed bodies let grenades through: %d of 3 projectile filters hooked (skip = %lld)", n, (long long)g_filtSkip);
}

/* No gun back in a downed hand. Human_Client::Die drops the held weapon (the server spawns it as a pickup) and empties
 * the client's inventory, but the server's state still has it equipped. A downed body coming back into view gets that
 * state again (Human_Client::OnNewStateReceived), which puts the item back in the slot and calls PutEquipmentInHand: a
 * new gun model attached to a skeleton that isn't being animated yet, so it showed at the map's origin for a moment.
 * For a human at 0 health or below the call is skipped and the slot left as Die leaves it; a revived one (health back
 * above 0) gets its gun from the next state as usual.
 * 0.23.1: a revive puts the gun back while the client copy still has the downed health (the server's is already above
 * 0): skipped, the slot emptied, and the revived operator stood empty-handed until they moved. The server copy decides.
 * 0.29.3: there is no server copy for a co-op client or in a replay, where that still happened. The state being read has
 * the new health (sHumanState::health): it decides while one is read (state_pre, state_post), the server copy otherwise. */
static const unsigned char* g_newState; static void* g_newStateOf; static int32_t o_hsHealth = -1;
static void state_post(DK2ML_Regs* r, void* u) { (void)r; (void)u; g_newStateOf = NULL; g_newState = NULL; }
static int32_t o_cInv = -1, o_cEquipped = -1, o_cEquippedSlot = -1, o_eqItem = -1; static uint32_t sz_eq;
/* 0.29.5: Human_Client::Die takes the weapon's scope and ammo (the two slots after it) off the client's copy along with the
 * weapon, and a shield; the revived one's states bring back only what is in hand. So a scope was gone after a revive, and
 * with Blue Vector's HK416 the whole rifle: the weapon there is an empty cube, the rifle's model belongs to the scope.
 * What an operator had is kept as they go down, and as the first state with health comes in they are dressed again the way
 * the game does it at the start (Human_Client::SetInventory, which also rebuilds the sockets the parts hang on); the state
 * being read then puts the weapon in their hand. Quantities stay as they were, used up items stay gone. */
#define SLOTS 27
struct Kit { uint32_t id; void* item[SLOTS]; int32_t qty[SLOTS]; bool shown[SLOTS]; };
static Kit g_kit[32]; static int nKit;
typedef void (*SetInvFn)(void* human, void* const* items); typedef void (*PutBackFn)(void* human, int slot);
static SetInvFn g_setInv; static PutBackFn g_putBack; static int32_t o_eqQty = -1, o_eqNumRo = -1, o_tmpl = -1, o_tType = -1, o_hsSlot = -1;
static unsigned char* kit_slot(unsigned char* h, int i) { return h + o_cInv + i * sz_eq; }
/* 0.29.7: the client's copy of the orders (see server_orders_clear): the route and its branch, the corners each was drawn
 * with, and a route being drawn */
static int32_t o_cPath = -1, o_cBranch = -1, o_cEdit = -1, o_cEditIdx = -1, o_pCorners = -1, o_pDirty = -1;
static void client_orders_clear(unsigned char* h)
{
    if (o_cPath < 0) return;
    int pts = *(int32_t*)(h + o_cPath + o_wPts + 16), co = *(int32_t*)(h + o_cPath + o_pCorners + 16);
    for (int i = 0; i < 2; i++) {
        unsigned char* p = h + (i ? o_cBranch : o_cPath);
        waypoints_empty(p); *(int32_t*)(p + o_pCorners + 16) = 0;
        memset(p + o_pDirty, 0, 8);   /* drawn anew from the first point, as the game's own event does */
    }
    *(int32_t*)(h + o_cEdit) = 0; memset(h + o_cEditIdx, 0, 8);
    if (pts || co) LOGV("orders: %s's drawn route cleared (%d points, %d corners)", name_of(h), pts, co);
}
static int client_die_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx, * t0 = h ? *(unsigned char**)(h + o_tmpl) : NULL;
    if (!t0 || *(int*)(t0 + o_tType) != 0) return DK2ML_CALL_ORIGINAL;   /* operators; the client's copy has its type in the template only */
    client_orders_clear(h);
    uint32_t id = *(uint32_t*)(h + o_id); Kit* k = NULL;
    for (int i = 0; i < nKit; i++) if (g_kit[i].id == id) k = &g_kit[i];
    if (!k) { if (nKit >= 32) return DK2ML_CALL_ORIGINAL; k = &g_kit[nKit++]; memset(k, 0, sizeof *k); k->id = id; }
    for (int i = 0; i < SLOTS; i++) {   /* a slot already emptied by an earlier fall keeps what was there */
        unsigned char* e = kit_slot(h, i); void* t = *(void**)(e + o_eqItem); if (!t) continue;
        k->item[i] = t; k->qty[i] = *(int32_t*)(e + o_eqQty); k->shown[i] = *(int32_t*)(e + o_eqNumRo) > 0;
    }
    return DK2ML_CALL_ORIGINAL;
}
static void dress_again(unsigned char* h)
{
    uint32_t id = *(uint32_t*)(h + o_id);
    for (int n = 0; n < nKit; n++) if (g_kit[n].id == id) {
        Kit k = g_kit[n]; g_kit[n] = g_kit[--nKit];
        int held = *(const int32_t*)(g_newState + o_hsSlot);   /* comes back by itself */
        int lost = 0; for (int i = 1; i < SLOTS; i++) if (i != held && k.shown[i] && *(int32_t*)(kit_slot(h, i) + o_eqNumRo) == 0) lost++;
        if (!lost) return;
        g_setInv(h, k.item);
        for (int i = 1; i < SLOTS; i++) if (k.item[i]) {
            *(int32_t*)(kit_slot(h, i) + o_eqQty) = k.qty[i];
            if (!k.shown[i] && k.qty[i] <= 0) g_putBack(h, i);   /* takes the model of a used up item off */
        }
        LOGV("revive: %s dressed again (%d items' models were gone)", name_of(h), lost);
        return;
    }
}
static int state_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx; g_newStateOf = h; g_newState = (const unsigned char*)r->rdx;
    if (h && g_newState && *(const float*)(h + o_health) <= 0.0f && *(const int32_t*)(g_newState + o_hsHealth) > 0) {
        unsigned char* t = o_tmpl >= 0 ? *(unsigned char**)(h + o_tmpl) : NULL;
        if (t && o_tType >= 0 && *(int*)(t + o_tType) == 0) client_orders_clear(h);
        if (nKit && g_setInv) dress_again(h);
    }
    return DK2ML_CALL_ORIGINAL;
}
static void kit_init(void)   /* after in_hand_init: needs its state hook */
{
    o_tmpl = api->GetFieldOffset("Entity_Common", "m_pTemplate"); o_tType = api->GetFieldOffset("Human_Template", "type"); o_hsSlot = api->GetFieldOffset("sHumanState", "equippedItemSlot");
    if (o_cInv < 0 || o_eqItem < 0 || !sz_eq || o_tmpl < 0 || o_tType < 0 || o_id < 0 || o_hsSlot < 0 || o_hsHealth < 0) { api->Log("a scope stays off after a revive (Human_Client's inventory not found)"); return; }
    o_eqQty = api->GetFieldOffset("Equipment_Client", "quantity"); o_eqNumRo = api->GetFieldOffset("Equipment_Client", "numRenderObjects");
    void* die = api->ResolveSymbol("?Die@Human_Client@@AEAAXXZ");
    void* si = api->ResolveSymbol("?SetInventory@Human_Client@@AEAAXQEAPEBVEquipment_Template@@@Z");
    void* pb = api->ResolveSymbol("?PutEquipmentBack@Human_Client@@AEAAXW4eType@Inventory@@@Z");
    if (o_eqQty >= 0 && o_eqNumRo >= 0 && die && si && pb && api->GetTypeSize("Inventory_Server") == SLOTS * 8 &&
        api->CreateSafeHook(die, client_die_pre, NULL, NULL) == DK2ML_OK && api->EnableHook(die) == DK2ML_OK) { g_putBack = (PutBackFn)pb; g_setInv = (SetInvFn)si; LOGV("revive: scopes come back too (template %d type %d, inventory %d x %u, quantity %d, models %d, state slot %d)", o_tmpl, o_tType, o_cInv, sz_eq, o_eqQty, o_eqNumRo, o_hsSlot); }
    else api->Log("a scope stays off after a revive (Human_Client's Die, SetInventory or PutEquipmentBack not found)");
}
static int in_hand_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx; int slot = (int)r->rdx;
    if (!h || *(const float*)(h + o_health) > 0.0f) return DK2ML_CALL_ORIGINAL;
    if (g_newState && g_newStateOf == h) { if (*(const int32_t*)(g_newState + o_hsHealth) > 0) return DK2ML_CALL_ORIGINAL; }
    else if (unsigned char* s = find_by_id(g_serverList, *(uint32_t*)(h + o_id))) if (*(const float*)(s + o_health) > 0.0f) return DK2ML_CALL_ORIGINAL;
    if (slot >= 0 && slot < 27) *(void**)(h + o_cInv + slot * sz_eq + o_eqItem) = NULL;
    *(void**)(h + o_cEquipped) = NULL; *(int*)(h + o_cEquippedSlot) = 0;
    static int logs; if (logs < 6) { logs++; LOGV("downed %s: gun not put back in hand (slot %d)", name_of(h), slot); }   /* 0.25.0 (code check 11) */
    return DK2ML_SKIP_ORIGINAL;
}
static void in_hand_init()
{
    o_cInv = api->GetFieldOffset("Human_Client", "m_inventory"); o_cEquipped = api->GetFieldOffset("Human_Client", "m_pEquippedItem");
    o_cEquippedSlot = api->GetFieldOffset("Human_Client", "m_equippedInventorySlot");
    o_eqItem = api->GetFieldOffset("Equipment_Client", "pItem"); sz_eq = api->GetTypeSize("Equipment_Client");
    void* f = api->ResolveSymbol("?PutEquipmentInHand@Human_Client@@AEAAXW4eType@Inventory@@@Z");
    bool ok = f && o_cInv >= 0 && o_cEquipped >= 0 && o_cEquippedSlot >= 0 && o_eqItem >= 0 && sz_eq && o_health >= 0 &&
              api->CreateSafeHook(f, in_hand_pre, NULL, NULL) == DK2ML_OK && api->EnableHook(f) == DK2ML_OK;
    /* 0.29.3 */
    o_hsHealth = api->GetFieldOffset("sHumanState", "health"); void* ns = api->ResolveSymbol("Human_Client::OnNewStateReceived");
    if (ok && (o_hsHealth < 0 || !ns || api->CreateSafeHook(ns, state_pre, state_post, NULL) != DK2ML_OK || api->EnableHook(ns) != DK2ML_OK))
        api->Log("Human_Client::OnNewStateReceived not hooked: someone revived may stand empty-handed until they move (co-op clients, replays)");
    api->Log(ok ? "downed bodies: no gun put back in hand" : "downed bodies: PutEquipmentInHand not hooked (a gun may flash at the map origin)");
}
/* 0.29.6: a revived operator's first order began where their old route had ended, and they walked to the middle of the map.
 * A client's Path keeps the route twice: its points, and the corners it was drawn with (m_coarseWaypoints), which drawing
 * goes on from. Human_Server::Die empties the route and the waypoints event empties the client's points, but the corners
 * stay: the next route is drawn on from them, and the server, told only of its later points, has zeros for the first
 * ones. Human_Client::StartPathEdit starts afresh from the operator when there are no corners; a route without points
 * can't have any. (Clears after anything else that empties a route, too.) */
static int32_t o_pathPts = -1, o_pathCorners = -1;
static int path_edit_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx; if (!h || *(int32_t*)(h + o_pathPts) != 0 || *(int32_t*)(h + o_pathCorners) <= 0) return DK2ML_CALL_ORIGINAL;
    LOGV("route: %s's old route (%d corners, no points) dropped before a new one", name_of(h), *(int32_t*)(h + o_pathCorners));
    *(int32_t*)(h + o_pathCorners) = 0;
    return DK2ML_CALL_ORIGINAL;
}
static void path_init(void)
{
    int32_t pa = api->GetFieldOffset("Human_Client", "m_path"), wp = api->GetFieldOffset("Path", "m_waypoints"), vp = api->GetFieldOffset("Waypoints", "m_vPoints"),
            co = api->GetFieldOffset("Path", "m_coarseWaypoints");
    void* f = api->ResolveSymbol("Human_Client::StartPathEdit");
    if (pa >= 0 && wp >= 0 && vp >= 0 && co >= 0) { o_pathPts = pa + wp + vp + 16; o_pathCorners = pa + co + 16; }   /* List<T>: capacity, data at +8, count at +16 */
    if (o_pathPts < 0 || !f || api->CreateSafeHook(f, path_edit_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(f) != DK2ML_OK)
        api->Log("someone revived may walk off on their first order (Human_Client::StartPathEdit or its route not found)");
    /* 0.29.7 */
    o_wPts = vp; o_wPar = api->GetFieldOffset("Waypoints", "m_vParams"); o_wIdx = api->GetFieldOffset("Waypoints", "m_iCurrentIndex");
    o_wWait = api->GetFieldOffset("Waypoints", "m_waitTime"); o_wLoop = api->GetFieldOffset("Waypoints", "m_bLoopable");
    bool w = o_wPts >= 0 && o_wPar >= 0 && o_wIdx >= 0 && o_wWait >= 0 && o_wLoop >= 0;
    o_sRoute = api->GetFieldOffset("Human_Server", "m_waypoints"); o_sBranch = api->GetFieldOffset("Human_Server", "m_waypointsBranch");
    g_delActWPs = (HumanFn)api->ResolveSymbol("Human_Server::DeleteActionWaypoints"); HumanFn send = (HumanFn)api->ResolveSymbol("Human_Server::Net_SendSetWaypointsEvent");
    o_sBranchIdx = api->GetFieldOffset("Human_Server", "m_waypointsBranchStartIndex");
    if (w && o_sRoute >= 0 && o_sBranch >= 0 && o_sBranchIdx >= 0 && g_delActWPs) g_sendWPs = send;
    o_cBranch = api->GetFieldOffset("Human_Client", "m_pathBranch"); o_cEdit = api->GetFieldOffset("Human_Client", "m_pathEditMode");
    o_cEditIdx = api->GetFieldOffset("Human_Client", "m_pathEditBranchIndices"); o_pDirty = api->GetFieldOffset("Path", "m_renderObjectDirtyIndex"); o_pCorners = co;
    if (w && wp == 0 && pa >= 0 && co >= 0 && o_cBranch >= 0 && o_cEdit >= 0 && o_cEditIdx >= 0 && o_pDirty >= 0) o_cPath = pa;
    if (!g_sendWPs || o_cPath < 0) api->Log("someone downed may keep movement orders (server %d, client %d)", g_sendWPs != NULL, o_cPath >= 0);
    else LOGV("orders: cleared on a fall and a revive (server %d %d, client %d %d)", o_sRoute, o_sBranch, o_cPath, o_cBranch);
}
static int detonate_pre(DK2ML_Regs* r, void* u)
{
    (void)r; (void)u;
    for (int i = 0; i < nDragged; i++) sync_body(dragged[i]);
    return DK2ML_CALL_ORIGINAL;
}

/* --- blood trail: stamps for the lighting mod (volsmoke 0.25.1+, interface "liller.overpressure.drag.trail" v2), which paints
 * them onto the floor. Each stamp is 8 floats: x, z, radius, strength, drag direction x, z, kind (0 = smear along the
 * direction, 1 = pool/drip with none), 0. A soaked patch where the body lay when grabbed, then a body-wide smear every
 * few centimetres it moves, and now and then a drip beside it. The streaks themselves are drawn by the shader. */
static bool g_bloodTrail = true;
#define TQ 1024
static float g_tq[TQ][8]; static int g_tqHead, g_tqTail;
static uint32_t g_rng = 0x9E3779B9u;
static float frand(void) { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) * (1.0f / 16777216.0f); }
/* where blood has been laid (smears and pools, not footprints): what boots get wet in */
#define WET 4096
static float g_wet[WET][3]; static int g_wetN, g_wetHead;
/* a stamp for the lighting mod, without marking it as a wet spot (overpressure_drag's own record, used when the mod has no blood lookup) */
static void tq_push(float x, float z, float r, float a, float dx, float dz, int kind, float extra)
{
    int next = (g_tqHead + 1) % TQ; if (next == g_tqTail) return;   /* full: nobody is reading */
    float* s = g_tq[g_tqHead];
    s[0] = x; s[1] = z; s[2] = r; s[3] = a; s[4] = dx; s[5] = dz; s[6] = (float)kind; s[7] = extra; g_tqHead = next;
}
static void trail_stamp(float x, float z, float r, float a, float dx, float dz, int kind, float extra = 0)
{
    if (kind != 2) { g_wet[g_wetHead][0] = x; g_wet[g_wetHead][1] = z; g_wet[g_wetHead][2] = r; g_wetHead = (g_wetHead + 1) % WET; if (g_wetN < WET) g_wetN++; }
    tq_push(x, z, r, a, dx, dz, kind, extra);
}
static int trail_take(float* out, int max)
{
    int n = 0;
    while (n < max && g_tqTail != g_tqHead) { memcpy(out + n * 8, g_tq[g_tqTail], 32); g_tqTail = (g_tqTail + 1) % TQ; n++; }
    return n;
}
struct OpfxDragTrail { uint32_t structSize; int (*Take)(float* stamps8, int max); };
static const OpfxDragTrail g_trailIface = { sizeof(OpfxDragTrail), trail_take };
struct OpfxBlood { uint32_t structSize; float (*At)(float x, float z); bool (*Drawing)(void); };   /* Drawing: Core 0.74+ */
static const OpfxBlood* blood_iface(void);
/* 0.19: the trail is Drag's own when OVERPRESSURE Blood isn't drawing (0.19.1, see trail_tick): the game's directional blood marks as floor decals (the mod's
 * entities/overpressure_drag.xml, "OPFX Drag Smear 1-4": names without "blood", so Core doesn't turn them into spatter),
 * one every SMEAR_STEP of drag, turned along it, spawned the way the game spawns an effect's leftover entities
 * (GameServer::AddDelayedEntitySpawn, made on the server's next tick). The grab's soaked patch and its drips are
 * still pools for Core with OVERPRESSURE Blood. */
#define SMEAR_STEP 0.32f
#define SMEAR_MAX 600   /* a mission's worth; the oldest stay, new ones stop */
typedef void (*DelaySpawnFn)(void* server, const void* rec);
static DelaySpawnFn g_delaySpawn; static int32_t o_dsName = -1, o_dsOrigin = -1, o_dsRot = -1, o_dsScale = -1; static int sz_ds; static int g_smears;
static void smear_init(void)
{
    g_delaySpawn = (DelaySpawnFn)api->ResolveSymbol("GameServer::AddDelayedEntitySpawn"); sz_ds = (int)api->GetTypeSize("sDelayedEntitySpawn");
    o_dsName = api->GetFieldOffset("sDelayedEntitySpawn", "name"); o_dsOrigin = api->GetFieldOffset("sDelayedEntitySpawn", "origin");
    o_dsRot = api->GetFieldOffset("sDelayedEntitySpawn", "rot"); o_dsScale = api->GetFieldOffset("sDelayedEntitySpawn", "scale");
    int32_t nh = api->GetFieldOffset("sDelayedEntitySpawn", "nameHash");   /* 0.25.0 (code check 9): name[64] before it */
    if (o_dsName < 0 || o_dsOrigin < 0 || o_dsRot < 0 || o_dsScale < 0 || sz_ds <= 0 || sz_ds > 512 || nh - o_dsName < 64) g_delaySpawn = NULL;
    LOGV("blood trail: %s", g_delaySpawn ? "floor decals" : "off (GameServer::AddDelayedEntitySpawn or its record not found)");
}
static void smear_spawn(float x, float y, float z, float ux, float uz)
{
    if (!g_delaySpawn || !g_serverPtr || !*g_serverPtr || g_smears >= SMEAR_MAX) return;
    unsigned char rec[512]; memset(rec, 0, sizeof rec);
    snprintf((char*)rec + o_dsName, 64, "OPFX Drag Smear %d", 1 + (int)(frand() * 3.999f));
    float* o = (float*)(rec + o_dsOrigin); o[0] = x; o[1] = y; o[2] = z;
    float* m = (float*)(rec + o_dsRot);   /* rows: across, up, along the drag */
    m[0] = uz; m[1] = 0; m[2] = -ux; m[3] = 0; m[4] = 1; m[5] = 0; m[6] = ux; m[7] = 0; m[8] = uz;
    *(float*)(rec + o_dsScale) = 0.55f + 0.25f * frand();
    g_delaySpawn(*g_serverPtr, rec); g_smears++;
}
static void wet_mark(float x, float z, float r) { g_wet[g_wetHead][0] = x; g_wet[g_wetHead][1] = z; g_wet[g_wetHead][2] = r; g_wetHead = (g_wetHead + 1) % WET; if (g_wetN < WET) g_wetN++; }
static float g_smearAcc;
static void trail_tick(void)
{
    if (!g_bloodTrail || !D.on) { T.on = false; return; }
    unsigned char* b = find_by_id(g_serverList, D.body); if (!b) return;
    unsigned char* c = find_by_id(g_clientList, D.body);
    float p[2] = { D.moved ? D.at[0] : org(c ? c : b)[0], D.moved ? D.at[1] : org(c ? c : b)[2] };
    if (!T.on || T.body != D.body) {   /* the soaked patch under the body at the grab */
        T.on = true; T.body = D.body; T.last[0] = p[0]; T.last[1] = p[1]; g_smearAcc = SMEAR_STEP;
        trail_stamp(p[0], p[1], 0.30f, 0.55f, 0, 0, 1);
        for (int i = 0; i < 5; i++) trail_stamp(p[0] + (frand() - 0.5f) * 0.5f, p[1] + (frand() - 0.5f) * 0.5f, 0.06f + 0.1f * frand(), 0.5f, 0, 0, 1);
        return;
    }
    float dx = p[0] - T.last[0], dz = p[1] - T.last[1], d = sqrt_nr(dx * dx + dz * dz);
    if (d < 0.03f) return;
    if (d > 2.0f) { T.last[0] = p[0]; T.last[1] = p[1]; return; }   /* a jump (unsnag, reload): no streak across it */
    float ux = dx / d, uz = dz / d, sx = -uz, sz = ux, y = org(c ? c : b)[1];
    /* 0.19.1: with OVERPRESSURE Blood on (Core 0.74+ says so), Core draws the trail with the rest of its blood, as before;
     * the game's decals are for everyone else (one or the other: both showed at once) */
    const OpfxBlood* bi = blood_iface(); bool core_blood = bi && bi->structSize >= sizeof(OpfxBlood) && bi->Drawing && bi->Drawing();
    int steps = (int)(d / 0.03f);
    for (int i = 1; i <= steps; i++) {
        float f = (float)i / steps, x = T.last[0] + dx * f, z = T.last[1] + dz * f, w = (frand() - 0.5f) * 0.06f;
        wet_mark(x + sx * w, z + sz * w, 0.19f + 0.05f * frand());   /* boots get wet in it (footprints) */
        if (core_blood) trail_stamp(x + sx * w, z + sz * w, 0.19f + 0.05f * frand(), 0.10f + 0.08f * frand(), ux, uz, 0);   /* Core draws it */
        else { g_smearAcc += d / steps; if (g_smearAcc >= SMEAR_STEP) { g_smearAcc = 0; smear_spawn(x + sx * w, y, z + sz * w, ux, uz); } }
        if (frand() < 0.07f) {   /* a drip beside the smear */
            float o = (frand() - 0.5f) * 0.6f;
            trail_stamp(x + sx * o, z + sz * o, 0.025f + 0.035f * frand(), 0.6f, 0, 0, 1);
        }
    }
    T.last[0] = p[0]; T.last[1] = p[1];
}

/* 0.21: blood pools and bloody footprints are OVERPRESSURE Blood's now (the engine, volsmoke 0.79, 2026-12-09): they
 * went missing with Drag off (no Euphoria Ragdolls). Drag keeps its trail. */
/* 0.14: the fresh blood the lighting mod has on the floor (volsmoke 0.34+, "liller.overpressure.blood" v1: At(x, z) = 0..1,
 * pools in full, smears by half, nothing once dried): all of it wets boots, not only what this plugin laid */
static const OpfxBlood* blood_iface(void)
{
    static const OpfxBlood* d; static unsigned long tried;
    if (!d && GetTickCount() - tried > 2000) {
        tried = GetTickCount();
        d = (const OpfxBlood*)api->GetInterface("liller.overpressure.blood", 1, NULL);
        if (d && (d->structSize < offsetof(OpfxBlood, Drawing) || !d->At)) d = NULL;
    }
    return d;
}
static void pending_tick(void); static void rescue_tick(void); static void rescue_reset(void);
static bool was, wasFlip;
/* Debug: no fog of war. The game's developer switch GameRenderer::ToggleFOW flips one unnamed byte that the renderer
 * (fog textures, vision cones), Entity_Server::IsHiddenInFog and the server's snapshots all read: with it set, the
 * whole map is drawn and nobody is hidden. Its address is read from the toggle's first instruction
 * (movzx eax, byte ptr [rip+disp32]); the toggle itself is called so the game also clears its fog buffer. */
typedef void (*ToggleFowFn)(void* renderer);
static ToggleFowFn g_toggleFow; static unsigned char* g_fowFlag; static void** g_rendererPtr;
static void fog_tick(void)
{
    if (!g_toggleFow || !g_fowFlag || !g_rendererPtr || !*g_rendererPtr) return;
    /* 0.25.0 (code check 8): only when the debug box itself changes (every frame, it undid anyone else's fog switch) */
    static bool applied = false;
    if (g_noFog == applied) return;
    applied = g_noFog;
    if ((*g_fowFlag != 0) != g_noFog) { g_toggleFow(*g_rendererPtr); LOGV("debug: fog of war %s", *g_fowFlag ? "off" : "on"); }
}
static void fog_init(void)
{
    unsigned char* f = (unsigned char*)api->ResolveSymbol("GameRenderer::ToggleFOW");
    g_rendererPtr = (void**)api->ResolveSymbol("g_pRenderer");
    if (f && f[4] == 0x0F && f[5] == 0xB6 && f[6] == 0x05) {
        g_fowFlag = f + 11 + *(int32_t*)(f + 7);
        g_toggleFow = (ToggleFowFn)f;
    }
    if (!g_toggleFow || !g_rendererPtr) api->Log("debug fog switch off (toggle %p, renderer %p)", (void*)f, (void*)g_rendererPtr);
}
/* 0.14.3: the fog switch (fog_tick applies it; 0.17.2: the F2 key is gone). 0.17.1: it and Incapacitate are a debug page
 * (tools/shared/opfx_debug.h) that OVERPRESSURE Devtools draws in its F5 panel. */
/* 0.15.1: Incapacitate: the selected operator goes down, as from a hit the game rolled incapacitation for. Done the
 * game's way: health exactly -10000 (INCAP_HP), then Entity_Server::TakeDamage with a harmless hit, which runs the
 * death for anyone under 1 health (Human_Server::Die: at -10000 that is the incapacitated fall) and tells the clients.
 * It only marks a request: on_frame carries it out on the game's thread. */
static bool fog_available(void) { return g_toggleFow && g_fowFlag && g_rendererPtr; }
static volatile LONG g_incapReq;
static void incap_request(void) { InterlockedExchange(&g_incapReq, 1); }
static void incap_tick(void)
{
    if (!InterlockedExchange(&g_incapReq, 0)) return;
    typedef void (*EntDamageFn)(void* self, void* dmg);
    static EntDamageFn fn; static uint32_t dsz; static int32_t oFrom = -1, oHit = -1; static bool tried;
    if (!tried) {
        tried = true;
        fn = (EntDamageFn)api->ResolveSymbol("Entity_Server::TakeDamage"); dsz = api->GetTypeSize("Entity_Common::Damage");
        oFrom = api->GetFieldOffset("Entity_Common::Damage", "fromPos"); oHit = api->GetFieldOffset("Entity_Common::Damage", "hitPos");
    }
    if (!fn || !dsz || dsz > 512) { api->Log("incapacitate: Entity_Server::TakeDamage or its Damage not found"); return; }
    unsigned char* sel = g_selected ? (unsigned char*)*g_selected : NULL;
    if (!sel) { LOGV("incapacitate: no operator selected"); return; }
    unsigned char* s = find_by_id(g_serverList, *(uint32_t*)(sel + o_id));
    if (!s || *(float*)(s + o_health) <= 0) { api->Log("incapacitate: %s is already down", s ? name_of(s) : "the selected operator"); return; }
    alignas(16) unsigned char dmg[512]; memset(dmg, 0, sizeof dmg);   /* damage 0, a bullet, no weapon or owner, no force */
    const float* p = org(s);
    if (oFrom >= 0) memcpy(dmg + oFrom, p, 12);
    if (oHit >= 0) memcpy(dmg + oHit, p, 12);
    *(float*)(s + o_health) = INCAP_HP;
    { OnServer sv; fn(s, dmg); }
    LOGV("incapacitate: %s is down (debug)", name_of(s));
}
#include "../shared/opfx_debug.h"
static int dbg_noFogSwitch(double*, int) { return fog_available() ? -1 : 0; }
static const OpfxDbgItem g_debugItems[] = {
    OPFX_I_WARN("Debug", "GameRenderer::ToggleFOW not found: no fog switch", dbg_noFogSwitch),
    OPFX_I_CHECK("Debug", "fog of war off (whole map and everyone shown)", &g_noFog, 0),
    OPFX_I_BUTTON("Debug", "incapacitate the selected operator", incap_request),
    OPFX_I_NOTE("Debug", "They go down as if hit, alive, to be dragged or revived."),
};
static const OpfxDebugPage g_debugPage = { sizeof(OpfxDebugPage), "OVERPRESSURE Drag", (int)(sizeof g_debugItems / sizeof g_debugItems[0]), g_debugItems };
/* 0.15.0: who is dragging and where their hand holds the body ("liller.overpressure.drag.grip" v1; 0.20: drag_hand.cpp puts the hand there, and OVERPRESSURE Doors uses it to leave draggers' arms alone). Was: for overpressure_doors to put the
 * dragger's left hand there. Grip(dragger): false if they drag nobody; else the world point and the body's id. */
struct OpfxDragGrip { uint32_t structSize; bool (*Grip)(uint32_t dragger, float* xyz, uint32_t* body); };
static bool grip_of(uint32_t dragger, float* xyz, uint32_t* body)
{
    Drag* d = drag_of_dragger(dragger); if (!d || !g_clientList) return false;
    unsigned char* c = find_by_id(g_clientList, d->body); if (!c) return false;
    if (!rag_grip(c, xyz)) return false;
    if (body) *body = d->body;
    return true;
}
static const OpfxDragGrip g_gripIface = { sizeof(OpfxDragGrip), grip_of };
/* 0.23: "liller.overpressure.drag.ragdoll" v1, for OVERPRESSURE Medical: Collapse(id) lets a downed body go limp, the
 * ragdoll falling from wherever it stands or lies (the drag's own ragdoll, grabbed and let go at once), as the dead
 * fall. Someone unconscious falls that way; someone downed but awake keeps the game's incapacitated pose. The ragdoll
 * ends by itself when the body is revived (ragdrag: "no longer incapacitated"). False: no ragdoll (the plain drag, the
 * client hasn't got the downed state yet, or no skeleton): try again later or leave the pose. */
struct OpfxDragRagdoll { uint32_t structSize; bool (*Collapse)(uint32_t id); };
static bool collapse_body(uint32_t id)
{
    if (g_noEuphoria || !g_ragOn || !g_useRagdoll) return false;
    if (replaying()) return true;   /* 0.29.0: a replay shows the mission's own collapse (rp_play_tick) */
    unsigned char* c = find_by_id(g_clientList, id);
    if (!c || *(float*)(c + o_health) != INCAP_HP) return false;
    if (drag_of_body(id)) return true;   /* being dragged: already a ragdoll */
    if (!rag_grab(c)) return false;
    rag_release(c);
    LOGV("%s collapses (ragdoll, for Medical)", name_of(c));
    return true;
}
static const OpfxDragRagdoll g_ragIface = { sizeof(OpfxDragRagdoll), collapse_body };
/* ---------------- 0.29.0: drags in replays (2026-12-14) ----------------
 * A player: "Drag does not work in replay". A replay plays the mission's recorded snapshots and the server never runs.
 * During a drag only the body's CLIENT copy moves (the server's gets the final spot on letting go, a ragdoll's once it
 * is at rest) and the ragdoll is our own client physics, so the snapshots have none of it: in a replay the body lay
 * where it fell and then jumped to where it was left. The dragger's walk, crouch, sidearm and look are the server's and
 * are in the snapshots.
 * So during a mission every body Drag moves is recorded against the game clock (GameCommon::m_gameTime, which a replay
 * runs on too), up to 15 times a second while it moves: a ragdoll's 12 segment poses, or a plain drag's spot and
 * facing, and who is holding it. It is kept in the mission's replay file (dk2ml's replay data, key
 * "liller.overpressure.drag"). While a replay plays, each recorded body is shown in its recorded pose for that moment
 * (no physics: skipping back and forth shows the same), and the dragger's left hand goes on it as in the mission.
 * Before a body's first moment, and after a plain drag let go, the body is the game's. Old replays have no such data:
 * nothing changes for them. */
#pragma pack(push, 1)
struct RpKey { int32_t t; uint32_t body, dragger; uint8_t flags, pad[3]; float x, y, z, fx, fz; int16_t seg[RAG_SEGS][7]; };
#pragma pack(pop)
static_assert(sizeof(RpKey) == 204, "RpKey");
enum { RPK_RAG = 1, RPK_END = 2, RPK_PRE = 4 };   /* seg holds a ragdoll pose / the game's own from here / where it lay before (game's own) */
#define RP_MAX 5000   /* 5000 x 204 bytes: just under dk2ml's 1 MB a key; about 5.5 minutes of bodies moving */
#define RP_STEP 66    /* ms between a moving body's poses */
static RpKey g_rpRec[RP_MAX]; static int g_nRpRec; static bool g_rpFull;   /* this mission's */
static RpKey g_rpPlay[RP_MAX]; static int g_rpRun[RP_MAX]; static int g_nRpPlay;   /* the replay's, by body then time; g_rpRun: where each key's ragdoll began */
struct RpRecBody { uint32_t id, dragger; int32_t lastT; bool asleep, ended; RpKey last; };
static RpRecBody g_rpBodies[64]; static int g_nRpBodies; static int32_t g_rpClock = -1;
struct RpTrack { uint32_t id; int first, end; bool playing, rag, failed; uint32_t dragger; };
static RpTrack g_rpTracks[64]; static int g_nRpTracks; static int g_rpLogs;
static bool client_ms(int32_t* t)
{
    static int32_t off = -2; if (off == -2) off = api->GetFieldOffset("GameCommon", "m_gameTime");
    if (!g_clientPtr || !*g_clientPtr || off < 0) return false;
    *t = *(const int32_t*)((const unsigned char*)*g_clientPtr + off); return true;
}
static int16_t q16(float v, float scale) { float s = v * scale; if (s > 32767.0f) s = 32767.0f; if (s < -32767.0f) s = -32767.0f; return (int16_t)lrintf(s); }
/* positions in millimetres from the pelvis (whose own is x y z), rotations x 32767 */
static void rp_pack(RpKey& k, const float* seg)
{
    k.x = seg[0]; k.y = seg[1]; k.z = seg[2];
    for (int s = 0; s < RAG_SEGS; s++) {
        const float* o = seg + 7 * s;
        for (int j = 0; j < 3; j++) k.seg[s][j] = q16(o[j] - seg[j], 1000.0f);
        for (int j = 0; j < 4; j++) k.seg[s][3 + j] = q16(o[3 + j], 32767.0f);
    }
}
static void rp_unpack(const RpKey& k, float* seg)
{
    const float pel[3] = { k.x, k.y, k.z };
    for (int s = 0; s < RAG_SEGS; s++) {
        float* o = seg + 7 * s;
        for (int j = 0; j < 3; j++) o[j] = pel[j] + k.seg[s][j] / 1000.0f;
        float q[4], l = 0; for (int j = 0; j < 4; j++) { q[j] = k.seg[s][3 + j] / 32767.0f; l += q[j] * q[j]; }
        l = l > 1e-8f ? 1.0f / sqrtf(l) : 0.0f; if (!l) { q[3] = 1; l = 1; }
        for (int j = 0; j < 4; j++) o[3 + j] = q[j] * l;
    }
}
static void rp_add(const RpKey& k)
{
    if (g_nRpRec >= RP_MAX) {
        if (!g_rpFull) { g_rpFull = true; api->Log("replay: this mission's drags fill Drag's share of the replay (%d poses): later ones won't show in its replay", RP_MAX); }
        return;
    }
    g_rpRec[g_nRpRec++] = k;
}
static void rp_rec_clear(void) { g_nRpRec = 0; g_nRpBodies = 0; g_rpFull = false; g_rpClock = -1; }
/* each frame of a mission (not a replay): a pose for every body Drag moves */
static void rp_rec_tick(void)
{
    int32_t t; if (!client_ms(&t)) return;
    if (g_rpClock >= 0 && t + 1000 < g_rpClock) rp_rec_clear();   /* the clock went back: a new mission or a restart */
    g_rpClock = t;
    uint32_t seen[64]; int nSeen = 0;
    /* the bodies: every live ragdoll (dragged, let go and settling, collapsed for Medical) and every plain drag */
    struct Cand { unsigned char* c; uint32_t id; bool rag; const Drag* d; } cand[64]; int nc = 0;
    if (g_ragOn) { void* hs[32]; int n = rag_bodies(hs, 32);
        for (int i = 0; i < n && nc < 64; i++) { unsigned char* c = (unsigned char*)hs[i]; uint32_t id = *(uint32_t*)(c + o_id); cand[nc++] = { c, id, true, drag_of_body(id) }; } }
    for (auto& d : g_drags) if (d.on && !d.rag && nc < 64) {
        bool dup = false; for (int i = 0; i < nc; i++) if (cand[i].id == d.body) dup = true;
        unsigned char* c = dup ? NULL : find_by_id(g_clientList, d.body); if (c) cand[nc++] = { c, d.body, false, &d }; }
    for (int i = 0; i < nc; i++) {
        const Cand& k = cand[i]; uint32_t dragger = k.d ? k.d->dragger : 0;
        RpKey key = {}; key.t = t; key.body = k.id; key.dragger = dragger;
        bool asleep = false;
        if (k.rag) {
            float seg[7 * RAG_SEGS]; if (!rag_pose(k.c, seg, &asleep)) continue;
            rp_pack(key, seg); key.flags = RPK_RAG;
            const float* f = (const float*)(k.c + o_fwd); key.fx = f[0]; key.fz = f[2];
        } else {
            key.x = k.d->moved ? k.d->at[0] : org(k.c)[0]; key.y = org(k.c)[1]; key.z = k.d->moved ? k.d->at[1] : org(k.c)[2];
            key.fx = k.d->face[0]; key.fz = k.d->face[1];
        }
        if (nSeen < 64) seen[nSeen++] = k.id;
        RpRecBody* rb = NULL; for (int j = 0; j < g_nRpBodies; j++) if (g_rpBodies[j].id == k.id) { rb = &g_rpBodies[j]; break; }
        if (!rb) {
            if (g_nRpBodies >= 64) continue;
            rb = &g_rpBodies[g_nRpBodies++]; memset(rb, 0, sizeof *rb); rb->id = k.id; rb->ended = true;
            /* where it lay before Drag touched it: its server copy, which stays there until the drag ends */
            unsigned char* b = find_by_id(g_serverList, k.id); const unsigned char* w = b ? b : k.c;
            RpKey pre = {}; pre.t = t; pre.body = k.id; pre.flags = RPK_PRE;
            pre.x = org((unsigned char*)w)[0]; pre.y = org((unsigned char*)w)[1]; pre.z = org((unsigned char*)w)[2];
            const float* f = (const float*)(w + o_fwd); pre.fx = f[0]; pre.fz = f[2];
            rp_add(pre);
        }
        bool change = rb->ended || dragger != rb->dragger || ((rb->last.flags & RPK_RAG) != 0) != k.rag;
        if (!change && asleep && rb->asleep) continue;                                   /* at rest: its last pose holds */
        if (!change && !(asleep && !rb->asleep) && t - rb->lastT < RP_STEP) continue;    /* (falling asleep: its final pose) */
        rp_add(key);
        rb->lastT = t; rb->dragger = dragger; rb->asleep = asleep; rb->ended = false; rb->last = key;
    }
    /* a body no longer moved by Drag (a plain drag let go, a ragdoll dropped): the game's own from here */
    for (int j = 0; j < g_nRpBodies; j++) {
        RpRecBody& rb = g_rpBodies[j]; if (rb.ended) continue;
        bool in = false; for (int i = 0; i < nSeen; i++) if (seen[i] == rb.id) in = true;
        if (in) continue;
        RpKey e = rb.last; e.t = t; e.flags = RPK_END; e.dragger = 0;
        rp_add(e); rb.ended = true; rb.dragger = 0;
    }
}
static void rp_save(DK2ML_ReplayWriter* out, void* u)
{
    (void)u;
    if (!g_nRpRec) return;
    uint32_t hdr[3] = { 1u /* version */, (uint32_t)g_nRpRec, (uint32_t)sizeof(RpKey) };
    api->ReplayWrite(out, hdr, sizeof hdr);
    api->ReplayWrite(out, g_rpRec, sizeof(RpKey) * (size_t)g_nRpRec);
    LOGV("replay: %d pose(s) of %d dragged bod%s kept in the replay file", g_nRpRec, g_nRpBodies, g_nRpBodies == 1 ? "y" : "ies");
    rp_rec_clear();   /* kept: the next mission starts afresh */
}
static void rp_load(const void* data, size_t size, void* u)
{
    (void)u;
    for (int i = 0; i < g_nRpTracks; i++) g_rpTracks[i].playing = false;   /* a replay's bodies are made again (rp_play_tick drops stale ones) */
    g_nRpPlay = 0; g_nRpTracks = 0; g_rpLogs = 0;
    const unsigned char* p = (const unsigned char*)data;
    if (!p || size < 12) return;
    uint32_t hdr[3]; memcpy(hdr, p, 12);
    if (hdr[0] != 1 || hdr[2] != sizeof(RpKey) || hdr[1] > RP_MAX || 12 + (size_t)hdr[1] * sizeof(RpKey) > size) {
        api->Log("replay: Drag's data not read (version %u, %u poses of %u bytes, %zu bytes)", hdr[0], hdr[1], hdr[2], size); return;
    }
    /* by body (up to 64), each body's poses in the time order they were recorded in */
    auto key_at = [&](uint32_t i, RpKey* k) { memcpy(k, p + 12 + (size_t)i * sizeof(RpKey), sizeof *k);
        return isfinite(k->x) && isfinite(k->y) && isfinite(k->z) && isfinite(k->fx) && isfinite(k->fz) && k->body != 0; };
    uint32_t ids[64]; int nIds = 0; RpKey k;
    for (uint32_t i = 0; i < hdr[1]; i++) {
        if (!key_at(i, &k)) continue;
        bool known = false; for (int j = 0; j < nIds; j++) if (ids[j] == k.body) known = true;
        if (!known && nIds < 64) ids[nIds++] = k.body;
    }
    int n = 0;
    for (int b = 0; b < nIds; b++) {
        int first = n; int32_t lastT = INT32_MIN;
        for (uint32_t i = 0; i < hdr[1]; i++)
            if (key_at(i, &k) && k.body == ids[b] && k.t >= lastT) { lastT = k.t; g_rpRun[n] = (k.flags & RPK_RAG) && n > first && (g_rpPlay[n - 1].flags & RPK_RAG) ? g_rpRun[n - 1] : n; g_rpPlay[n++] = k; }
        if (n > first) { RpTrack& tr = g_rpTracks[g_nRpTracks++]; memset(&tr, 0, sizeof tr); tr.id = ids[b]; tr.first = first; tr.end = n; }
    }
    g_nRpPlay = n;   /* g_rpRun: a ragdoll runs from its first RAG pose until an END or PRE */
    LOGV("replay: %d pose(s) of %d dragged bod%s to play back", n, g_nRpTracks, g_nRpTracks == 1 ? "y" : "ies");
}
/* the replay is past the moment Drag first moved this body (its fall played already: from here its state is picked
 * afresh without the fall, as in the mission) */
static bool rp_track_body(uint32_t id)
{
    int32_t t; if (!client_ms(&t)) return false;
    for (int i = 0; i < g_nRpTracks; i++) if (g_rpTracks[i].id == id) return g_rpPlay[g_rpTracks[i].first].t <= t;
    return false;
}
static void rp_stop(RpTrack& tr, unsigned char* c, const RpKey* pre)
{
    if (c) rag_unplay(c);   /* also a replay's body left from before a restart or a skip */
    if (!tr.playing) return;
    if (c && pre) { float fwd[3] = { pre->fx, 0.0f, pre->fz }; place(c, pre->x, pre->z, fwd, true); }   /* skipped back to before the drag */
    tr.playing = tr.rag = false; tr.dragger = 0;
}
/* each frame of a replay: every recorded body in its pose for the replay's moment */
static void rp_play_tick(void)
{
    int32_t t; if (!g_nRpTracks || !client_ms(&t)) return;
    for (int i = 0; i < g_nRpTracks; i++) {
        RpTrack& tr = g_rpTracks[i];
        unsigned char* c = find_by_id(g_clientList, tr.id);
        if (!c) { tr.playing = tr.rag = false; tr.dragger = 0; continue; }   /* not made yet, or gone (its ragdoll goes with it) */
        int a = -1; { int lo = tr.first, hi = tr.end; while (lo < hi) { int m = (lo + hi) / 2; if (g_rpPlay[m].t <= t) lo = m + 1; else hi = m; } a = lo - 1; }
        const RpKey* pre = (g_rpPlay[tr.first].flags & RPK_PRE) ? &g_rpPlay[tr.first] : NULL;
        if (a < tr.first) { rp_stop(tr, c, pre); continue; }   /* before it was ever moved */
        const RpKey& A = g_rpPlay[a];
        if (A.flags & (RPK_END | RPK_PRE)) { rp_stop(tr, c, (A.flags & RPK_PRE) ? &A : NULL); continue; }
        if (*(float*)(c + o_health) != INCAP_HP) { rp_stop(tr, c, NULL); continue; }   /* revived (or dead) by then */
        /* between two poses close in time: in between; a longer gap was a body at rest (its last pose held) */
        const RpKey* B = a + 1 < tr.end ? &g_rpPlay[a + 1] : NULL;
        float f = 0;
        if (B && !(B->flags & (RPK_END | RPK_PRE)) && (B->flags & RPK_RAG) == (A.flags & RPK_RAG) && B->t - A.t <= 3 * RP_STEP && B->t > A.t) f = (float)(t - A.t) / (float)(B->t - A.t);
        if (f > 1) f = 1;
        bool shown = false;
        if ((A.flags & RPK_RAG) && g_ragOn && !tr.failed) {
            float sa[7 * RAG_SEGS], sb[7 * RAG_SEGS]; rp_unpack(A, sa);
            if (f > 0) {
                rp_unpack(*B, sb);
                for (int s = 0; s < RAG_SEGS; s++) {
                    float* o = sa + 7 * s; const float* q = sb + 7 * s;
                    for (int j = 0; j < 3; j++) o[j] += (q[j] - o[j]) * f;
                    float d = o[3] * q[3] + o[4] * q[4] + o[5] * q[5] + o[6] * q[6], sg = d < 0 ? -1.0f : 1.0f, l = 0;
                    for (int j = 3; j < 7; j++) { o[j] += (q[j] * sg - o[j]) * f; l += o[j] * o[j]; }
                    l = l > 1e-8f ? 1.0f / sqrtf(l) : 1.0f; for (int j = 3; j < 7; j++) o[j] *= l;
                }
            }
            float age = (float)(t - g_rpPlay[g_rpRun[a]].t) / 1000.0f;
            if (rag_play(c, sa, age)) { shown = true; tr.rag = true; }
            else if (!tr.failed) { tr.failed = true; LOGV("replay: %s's ragdoll pose can't be shown: its spot only", name_of(c)); }
        }
        if (!shown) {   /* a plain drag (or no ragdoll here): the body's spot and facing */
            if (tr.rag) { rag_unplay(c); tr.rag = false; }
            float x = A.x, z = A.z, fx = A.fx, fz = A.fz;
            if (f > 0) { x += (B->x - x) * f; z += (B->z - z) * f; fx += (B->fx - fx) * f; fz += (B->fz - fz) * f; }
            float l = sqrt_nr(fx * fx + fz * fz); if (l < 1e-3f) { fx = 0; fz = 1; l = 1; }
            float fwd[3] = { fx / l, 0.0f, fz / l };
            place(c, x, z, fwd, true);
        }
        if (!tr.playing && g_rpLogs < 8) { g_rpLogs++; LOGV("replay: %s's drag played back from %d ms", name_of(c), (int)A.t); }
        tr.playing = true; tr.dragger = A.dragger;
    }
}
/* a replay's dragger: their hand on the body they held at this moment */
static bool rp_grip(uint32_t dragger, float* xyz, uint32_t* body)
{
    for (int i = 0; i < g_nRpTracks; i++) {
        const RpTrack& tr = g_rpTracks[i]; if (!tr.playing || tr.dragger != dragger) continue;
        unsigned char* c = find_by_id(g_clientList, tr.id); if (!c || !rag_grip(c, xyz)) return false;
        if (body) *body = tr.id;
        return true;
    }
    return false;
}
static void on_frame(const DK2ML_Event* e, void* u)
{
    (void)u; if (g_noEuphoria) return;
    if (e) g_frameEvTick = GetTickCount();
    float dt; {
        static LARGE_INTEGER f, last; LARGE_INTEGER c; if (!f.QuadPart) QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c);
        dt = last.QuadPart ? (float)(c.QuadPart - last.QuadPart) / (float)f.QuadPart : 0.0f; last = c; if (dt > 0.1f) dt = 0.1f;
    }
    /* 0.25.0 (code check 5): nothing of Drag's is simulated while a replay plays. 0.29.0: the mission's recorded drags are
     * shown instead, the draggers' hands on them */
    if (replaying()) { rp_play_tick(); hand_frame(dt, rp_grip); if (g_ragOn) rag_frame(); return; }
    hand_frame(dt, grip_of);   /* 0.20: the dragger's left hand on the body */
    if (api->IsGameFocused()) {
#if OPFX_DEBUG_KEYS   /* 0.12.4: the F3 / F4 keys too (early test controls); the ring menu's Drag and Drop are the way in */
        bool down = (GetAsyncKeyState(KEY_DRAG) & 0x8000) != 0; if (down && !was) try_grab(); was = down;
        bool f = (GetAsyncKeyState(KEY_FLIP) & 0x8000) != 0;
        bool anyDrag = false; for (auto& d : g_drags) if (d.on && is_player_slot(&d)) anyDrag = true;
        if (f && !wasFlip && anyDrag) {
            g_faceSign = -g_faceSign;
            for (auto& d : g_drags) if (d.on && is_player_slot(&d)) { d.face[0] = -d.face[0]; d.face[1] = -d.face[1]; }
            LOGV("F4: body forward now points %s the dragger", g_faceSign > 0 ? "at" : "away from");
        }
        wasFlip = f;
#endif
    }
    else was = wasFlip = false;
    fog_tick();
    incap_tick();   /* 0.15.1 */
    pending_tick();
    rescue_tick();
    for (auto& d : g_drags) { g_cur = &d; trail_tick(); drag_tick(); }
    if (g_ragOn) rag_frame();
    g_cur = g_drags;
    rp_rec_tick();   /* 0.29.0: for the replay */
}
/* drags and drops ordered from the ring menu: one of each per operator (0.12.2: there was one in all, and a second
 * operator's order silently replaced the first) */
struct DragOrder { bool on; uint32_t dragger, body; unsigned long t0; }; static DragOrder g_P[4];
struct DropOrder { bool on; uint32_t dragger; float x, z; }; static DropOrder g_Q[4];
static DragOrder* order_of(uint32_t d, bool add)
{
    for (auto& p : g_P) if (p.on && p.dragger == d) return &p;
    if (add) for (auto& p : g_P) if (!p.on) { p.on = true; p.dragger = d; p.body = 0; return &p; }
    return NULL;
}
static DropOrder* drop_of(uint32_t d, bool add)
{
    for (auto& q : g_Q) if (q.on && q.dragger == d) return &q;
    if (add) for (auto& q : g_Q) if (!q.on) { q.on = true; q.dragger = d; return &q; }
    return NULL;
}
static void on_map(const DK2ML_Event* e, void* u) { (void)e; (void)u; if (g_noEuphoria) return; g_smears = 0; memset(g_drags, 0, sizeof g_drags); g_cur = g_drags; rescue_reset(); memset(g_P, 0, sizeof g_P); memset(g_Q, 0, sizeof g_Q); nDragged = 0; nUnarmed = 0; nKit = 0; nFell = 0; rag_reset(); g_wetN = g_wetHead = 0;
    hand_reset(); menu_reset();
    for (int i = 0; i < g_nRpTracks; i++) { g_rpTracks[i].playing = g_rpTracks[i].rag = g_rpTracks[i].failed = false; g_rpTracks[i].dragger = 0; } }   /* 0.29.0: rag_reset took the replay's bodies */   /* 0.25.0 (code check 3, 4) */
static void place_client(void* e, float x, float z, const float* fwd) { place((unsigned char*)e, x, z, fwd, true); }

/* --- "Drag" in the waypoint ring menu ---
 * GameGUI::OpenWaypointMenu fills an options array through one builder per target kind (OpenWaypointMenu_Door, _Human,
 * _Window, _Player, _Interactible: each gets the template button, the ActionWP_Client and pointers to the array and its
 * count) and then lays the options out on the ring. After a builder ran, if a downed operator lies near the waypoint
 * and its owner is a living operator, one more option is made with the game's own maker (the unnamed function at
 * 0x1400FB020: clone the template, set the textures and tooltip from an sActionWPDef, and give its click action the
 * def's action type). Picking an option (a click: GameGUI::WaypointMenu_OnEvent; or right-drag and release:
 * GameInput::Captured_RClickDrag) ends in ActionWP_Client::OnChangeAction(wp, action, inventory, target). Ours is
 * ACTION_FOLLOW with no item on the menu's own waypoint while the menu holds our button: that call is skipped and the
 * owner grabs the body as soon as they come within grab range of it (on their way along the path). Only valid values
 * ever reach the game (0.7's made-up item id crashed the path renderer). */
static bool g_menuOn = true;
struct ActionWPDef { int32_t action; char equipment[52]; uint32_t pathTex, potentialTex, normalTex, disabledTex, emptyTex; char ttip[64], ttipEmpty[64], ttipDisabled[64]; };
static_assert(sizeof(ActionWPDef) == 268, "sActionWPDef");
static ActionWPDef g_dragDef;
typedef void* (*MakeOptionFn)(void* tmpl, const ActionWPDef* def, int state, const void* equip);
typedef void* (*GetOwnerFn)(void* wp);
static MakeOptionFn g_makeOption; static GetOwnerFn g_getOwner; static void* g_texMan;
static void** g_potential; static int32_t o_wpAction = -1, o_actItem = -1, o_actTarget = -1;   /* ActionWP_Client::s_potential, m_action; sActionWP's */
/* our option was picked: the original call is skipped, except for a waypoint still being placed (see below) */
static int our_option(DK2ML_Regs* r)
{
    if (g_potential && *g_potential == (void*)r->rcx && o_wpAction >= 0) {
        unsigned char* wp = (unsigned char*)r->rcx;
        r->rdx = (uint64_t)(uint32_t)*(int32_t*)(wp + o_wpAction);
        r->r8 = (uint64_t)(uint32_t)*(int32_t*)(wp + o_wpAction + o_actItem);   /* inventoryItem (0.25.0: from the PDB) */
        r->r9 = (uint64_t)*(uint32_t*)(wp + o_wpAction + o_actTarget);         /* targetId */
        return DK2ML_CALL_ORIGINAL;
    }
    return DK2ML_SKIP_ORIGINAL;
}static uint32_t g_menuDragger, g_menuBody; static void* g_menuWP; static bool g_menuHasDrag;
/* while dragging, the dragger's menus get "Drop" (ACTION_STOP_FOLLOW, no item) instead: let go on reaching that spot */
static ActionWPDef g_dropDef; static bool g_menuHasDrop;

static wchar_t g_modDir[520];   /* 0.17: the OVERPRESSURE Drag mod's folder (with its trailing backslash), "" in mods_native */
static bool menu_textures(void)
{
    if (g_dragDef.normalTex) return true;
    typedef uint32_t (*LoadTexFn)(void* self, const char* name, bool srgb);
    LoadTexFn load = (LoadTexFn)api->ResolveSymbol("?Load@TextureManagerImpl@@UEAAIPEBD_N@Z");   /* 0.29.1: by name (was slot 3) */
    if (!load) return false;
    const char* w = "data/textures/gui_ingame/waypoints/";
    char p[128];
    /* 0.16.2: Drag has an icon of its own (made for us by a community member, tools/overpressure_drag/icons). 0.17: it's in
     * the mod's own folder (textures/gui_ingame/waypoints), which the game reads as data/...; an older copy in the game's
     * data folder still counts. Neither: the game's hostage follow icon, as before. */
    bool own = GetFileAttributesA("data/textures/gui_ingame/waypoints/overpressure_drag_normal.tga") != INVALID_FILE_ATTRIBUTES;
    if (!own && g_modDir[0]) {
        wchar_t f[600]; swprintf_s(f, L"%lstextures\\gui_ingame\\waypoints\\overpressure_drag_normal.tga", g_modDir);
        own = GetFileAttributesW(f) != INVALID_FILE_ATTRIBUTES;
    }
    sprintf_s(p, own ? "%soverpressure_drag_normal.tga" : "%shostage_follow_normal.dds", w); g_dragDef.normalTex = load(g_texMan, p, true);
    sprintf_s(p, own ? "%soverpressure_drag_disabled.tga" : "%shostage_follow_disabled.dds", w); g_dragDef.disabledTex = g_dragDef.emptyTex = load(g_texMan, p, true);
    g_dragDef.pathTex = g_dragDef.potentialTex = g_dragDef.normalTex;
    sprintf_s(p, "%shostage_hold_normal.dds", w); g_dropDef.normalTex = load(g_texMan, p, true);
    sprintf_s(p, "%shostage_hold_disabled.dds", w); g_dropDef.disabledTex = g_dropDef.emptyTex = load(g_texMan, p, true);
    g_dropDef.pathTex = g_dropDef.potentialTex = g_dropDef.normalTex;
    LOGV("menu: textures drag %u %u (%s icon), drop %u %u", g_dragDef.normalTex, g_dragDef.disabledTex, own ? "our own" : "the hostage", g_dropDef.normalTex, g_dropDef.disabledTex);
    return g_dragDef.normalTex && g_dropDef.normalTex;
}

/* 0.25.0 (code check 3, 16): a new menu clears what the last one left (GameGUI::OpenWaypointMenu runs one builder; a
 * menu from a builder we don't add to, such as OpenWaypointMenu_AICommands, then has no Drag or Drop in it). The
 * 0.24.10-11 move of the option under the portrait (switched off in 0.24.12) is gone. */
static bool g_menuBuilt;   /* a builder we hook ran for the menu being opened */
static void menu_reset(void) { g_menuHasDrag = g_menuHasDrop = g_menuBuilt = false; g_menuWP = NULL; }
static int open_menu_pre(DK2ML_Regs* r, void* u) { (void)r; (void)u; menu_reset(); return DK2ML_CALL_ORIGINAL; }
static void menu_add(void* tmpl, unsigned char* wp, void** opts, int* num)
{
    if (!g_menuOn || !g_makeOption || !g_getOwner || !tmpl || !wp || !opts || !num || *num < 0 || *num >= 12) return;
    unsigned char* oc = (unsigned char*)g_getOwner(wp);
    if (!oc) return;
    unsigned char* os = find_by_id(g_serverList, *(uint32_t*)(oc + o_id));
    if (!os || *(float*)(os + o_health) <= 0 || (o_type >= 0 && *(int*)(os + o_type) != 0)) return;
    if (Drag* dg = drag_of_dragger(*(uint32_t*)(os + o_id))) {   /* dragging: Drop, wherever the menu is */
        if (!menu_textures()) return;
        void* item = g_makeOption(tmpl, &g_dropDef, 0, NULL);
        if (!item) return;
        opts[(*num)++] = item;
        g_menuDragger = dg->dragger; g_menuWP = wp; g_menuHasDrop = true;
        return;
    }
    /* the downed operator nearest the waypoint, within 1.5 m */
    unsigned char* best = NULL; float bestD = 1.5f * 1.5f;
    unsigned char* n = *(unsigned char**)(g_serverList + 8);
    for (int guard = 0; n && n != g_serverList && guard < 4096; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!e || e == os || *(float*)(e + o_health) != INCAP_HP || (o_type >= 0 && *(int*)(e + o_type) != 0)) continue;
        if (drag_of_body(*(uint32_t*)(e + o_id))) continue;
        unsigned char* ec = find_by_id(g_clientList, *(uint32_t*)(e + o_id));
        const float* p = org(ec ? ec : e);   /* where it is drawn (a ragdoll's pelvis) */
        float dx = p[0] - org(wp)[0], dz = p[2] - org(wp)[2], d2 = dx * dx + dz * dz;
        if (d2 < bestD) { bestD = d2; best = e; }
    }
    if (!best || !menu_textures()) return;
    void* item = g_makeOption(tmpl, &g_dragDef, 0, NULL);
    if (!item) return;
    opts[(*num)++] = item;
    g_menuDragger = *(uint32_t*)(os + o_id); g_menuBody = *(uint32_t*)(best + o_id); g_menuWP = wp; g_menuHasDrag = true;
}
/* builders: user = (index of the pOptions argument << 4) | index of numOptions */
static void* arg_n(DK2ML_Regs* r, int i) { return (void*)(i == 0 ? r->rcx : i == 1 ? r->rdx : i == 2 ? r->r8 : i == 3 ? r->r9 : r->stack[i + 1]); }
static int builder_pre(DK2ML_Regs* r, void* u)
{
    int code = (int)(intptr_t)u;
    g_menuHasDrag = g_menuHasDrop = false;   /* a new menu */
    r->scratch[0] = r->rdx; r->scratch[1] = r->r8;
    r->scratch[2] = (uint64_t)arg_n(r, code >> 4); r->scratch[3] = (uint64_t)arg_n(r, code & 15);
    return DK2ML_CALL_ORIGINAL;
}
/* 0.29.1: game version 115 has the window's and the interactible's builders only inside OpenWaypointMenu. After any builder,
 * on an operator's menu, it calls FillUtilityOptions(waypoint, target, int, bool, template, options[1], &num[1]): its inner
 * ring's options and their count are the first of two in the same arrays (options[2][16], num[2]), so one ahead of those */
static int utility_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    if (g_menuBuilt || !r->stack) return DK2ML_CALL_ORIGINAL;
    void** opts1 = (void**)r->stack[6]; int* num1 = (int*)r->stack[7];
    if (opts1 && num1) menu_add((void*)r->stack[5], (unsigned char*)r->rcx, opts1 - 16, num1 - 1);
    return DK2ML_CALL_ORIGINAL;
}
static void builder_post(DK2ML_Regs* r, void* u)
{
    (void)u; g_menuBuilt = true;
    menu_add((void*)r->scratch[0], (unsigned char*)r->scratch[1], (void**)r->scratch[2], (int*)r->scratch[3]);
}
/* ActionWP_Client::OnChangeAction(wp, action, inventory, target) */
static int change_action_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    /* 0.25.0 (code check 3): Drag and Drop were ACTION_FOLLOW and ACTION_STOP_FOLLOW with no item, which is also the game's
     * own "Follow me" and "Stop following" on a hostage's menu: picking those ordered a drag. Both are now
     * ACTION_AI_STOP_FOLLOW, which none of the menus we add to offers (only OpenWaypointMenu_AICommands does, and the
     * flags are cleared as every menu opens); never both in one menu. The item (r8) isn't looked at. */
    if (g_menuHasDrop && (void*)r->rcx == g_menuWP) {
        DropOrder* q = drop_of(g_menuDragger, false);
        if ((int32_t)r->rdx != g_dropDef.action) {   /* another option: keep dragging */
            if (q) { q->on = false; LOGV("menu: drop order replaced"); }
            return DK2ML_CALL_ORIGINAL;
        }
        if (!q && (q = drop_of(g_menuDragger, true))) {
            q->x = org((unsigned char*)g_menuWP)[0]; q->z = org((unsigned char*)g_menuWP)[2];
            LOGV("menu: drop ordered at %.2f %.2f", q->x, q->z);
        }
        return our_option(r);
    }
    if (!g_menuHasDrag || (void*)r->rcx != g_menuWP) return DK2ML_CALL_ORIGINAL;
    DragOrder* po = order_of(g_menuDragger, false);
    if ((int32_t)r->rdx != g_dragDef.action) {   /* another option of that menu: no drag */
        if (po && po->body == g_menuBody) { po->on = false; LOGV("menu: drag order replaced"); }
        return DK2ML_CALL_ORIGINAL;
    }
    if (!(po && po->body == g_menuBody)) {
        if (!po) po = order_of(g_menuDragger, true);
        if (po) {
            po->body = g_menuBody; po->t0 = game_ms();
            unsigned char* s = find_by_id(g_serverList, po->dragger), * b = find_by_id(g_serverList, po->body);
            LOGV("menu: %s will drag %s on reaching them", s ? name_of(s) : "?", b ? name_of(b) : "?");
        }
    }
    /* 0.11.1: a waypoint still being placed (ActionWP_Client::s_potential, a right-drag to a new spot) is only made
     * real by RequestActionWaypointCreation, which the menu calls right after this and which sends the waypoint as
     * this call left it. Skipping this call sent a half-set waypoint (the game logged "event 34 for unknown entity")
     * and the server read the rest of that message wrong: it took it for a new player connecting and reconnected the
     * game every 2 s, which froze the mission. Such a waypoint keeps its own action instead (an unchanged call,
     * through the game's own code), so it is created as a plain waypoint and the grab still happens on arrival. */
    return our_option(r);

}
static void pending_tick(void)
{
    for (auto& q : g_Q) {   /* a drop: on reaching the spot (at once if it is where the dragger stands) */
        if (!q.on) continue;
        unsigned char* sc = find_by_id(g_clientList, q.dragger); Drag* g = drag_of_dragger(q.dragger);
        if (!g || !sc) { q.on = false; continue; }
        float dx = org(sc)[0] - q.x, dz = org(sc)[2] - q.z;
        if (dx * dx + dz * dz <= 0.8f * 0.8f) { q.on = false; g_cur = g; release("menu drop"); g_cur = g_drags; }
    }
    for (auto& p : g_P) {
        if (!p.on) continue;
        unsigned char* s = find_by_id(g_serverList, p.dragger), * b = find_by_id(g_serverList, p.body);
        if (!s || !b || *(float*)(s + o_health) <= 0 || *(float*)(b + o_health) != INCAP_HP || game_ms() - p.t0 > 180000) {
            p.on = false; LOGV("menu drag cancelled"); continue;
        }
        Drag* g = drag_of_dragger(p.dragger);
        if (g && g->body == p.body) { p.on = false; continue; }
        if (drag_of_body(p.body)) continue;   /* someone else has them for now */
        unsigned char* bc = find_by_id(g_clientList, p.body);
        const float* bp = org(bc ? bc : b);
        float dx = bp[0] - org(s)[0], dz = bp[2] - org(s)[2];
        if (dx * dx + dz * dz > GRAB_RANGE * GRAB_RANGE) continue;
        p.on = false;
        Drag* slot = player_slot(p.dragger);
        if (!slot) { api->Log("menu drag cancelled: three operators are already dragging"); continue; }
        g_cur = slot; grab(s, b); g_cur = g_drags;
    }
}
static void menu_init(void)
{
    g_getOwner = (GetOwnerFn)api->ResolveSymbol("ActionWP_Client::GetOwner");
    /* 0.25.0 (code check 9): the option maker is CreateWaypointUIButton, by its PDB name (it was "0x870 before
     * OpenWaypointMenu_Door" and a common prologue); called with our own arguments and its texture loader is a virtual
     * slot, so only when its first 64 bytes are those read */
    {
        unsigned char* mk = (unsigned char*)api->ResolveSymbol("CreateWaypointUIButton");
        uint32_t hsh = 0x811C9DC5u; if (mk) for (int i = 0; i < 64; i++) { hsh ^= mk[i]; hsh *= 0x01000193u; }
        /* 0.28.2 (a player's log: "the game's option maker isn't the one it was made for" on the same 1.14 build): another
         * mod had hooked it (QOL Tweaks' wheel events, likely), so its first bytes were a jump into that mod. A hook only
         * replaces the entry: the body past the 21-byte prologue is checked instead, and the maker called as the game
         * calls it (through that mod's hook) */
        uint32_t tail = 0x811C9DC5u; if (mk) for (int i = 21; i < 64; i++) { tail ^= mk[i]; tail *= 0x01000193u; }
        bool hooked = mk && (mk[0] == 0xE9 || mk[0] == 0xE8 || (mk[0] == 0xFF && mk[1] == 0x25) || ((mk[0] == 0x48 || mk[0] == 0x49) && (mk[1] == 0xB8 || mk[1] == 0xBB)));
        /* 0.29.1: read again on game version 115 (the same arguments and option record; only its registers differ) */
        if (mk && hsh == 0x756012CBu) g_makeOption = (MakeOptionFn)mk;
        else if (mk && hooked && tail == 0x1E096415u) {
            g_makeOption = (MakeOptionFn)mk;
            api->Log("menu: the game's option maker is hooked by another mod (it starts %02X %02X); the rest of it is the one Drag was made for: Drag option on", mk[0], mk[1]);
        }
        else api->Log("menu: no Drag option: the game's option maker isn't the one it was made for (game %u, found %p, body %08X, past the entry %08X, starts %02X %02X)",
                      api->GetGameVersion(), (void*)mk, hsh, tail, mk ? mk[0] : 0, mk ? mk[1] : 0);
    }
    void* tm = api->ResolveSymbol("textureManager");
    void* ev = api->ResolveSymbol("ActionWP_Client::OnChangeAction");
    void* om = api->ResolveSymbol("GameGUI::OpenWaypointMenu");
    o_actItem = api->GetFieldOffset("sActionWP", "inventoryItem"); o_actTarget = api->GetFieldOffset("sActionWP", "targetId");
    int64_t follow = 0, stop = 0;
    if (!g_getOwner || !g_makeOption || !tm || !ev || !om || o_actItem < 0 || o_actTarget < 0 || api->GetEnumValue("eActionType", "ACTION_AI_STOP_FOLLOW", &follow) != DK2ML_OK
        || api->CreateSafeHook(om, open_menu_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(om) != DK2ML_OK) {
        api->Log("menu: Drag option off (owner %p maker %p textures %p event %p menu %p, action fields %d %d)", (void*)g_getOwner, (void*)g_makeOption, tm, ev, om, o_actItem, o_actTarget);
        g_makeOption = NULL; return;
    }
    stop = follow;   /* Drag and Drop: the same action, never in one menu */
    g_texMan = tm;   /* the textures load on the first menu: the renderer doesn't exist yet during init */
    g_potential = (void**)api->ResolveSymbol("ActionWP_Client::s_potential"); o_wpAction = api->GetFieldOffset("ActionWP_Client", "m_action");
    if (!g_potential || o_wpAction < 0) { LOGV("menu: Drag option off (waypoint being placed: %p, m_action %d)", (void*)g_potential, o_wpAction); g_makeOption = NULL; return; }
    g_dragDef.action = (int32_t)follow;
    strcpy_s(g_dragDef.ttip, "Drag: grab this downed operator on reaching them");
    strcpy_s(g_dragDef.ttipEmpty, g_dragDef.ttip); strcpy_s(g_dragDef.ttipDisabled, g_dragDef.ttip);
    g_dropDef.action = (int32_t)stop;
    strcpy_s(g_dropDef.ttip, "Drop: let go of the body here");
    strcpy_s(g_dropDef.ttipEmpty, g_dropDef.ttip); strcpy_s(g_dropDef.ttipDisabled, g_dropDef.ttip);
    struct { const char* name; int code; } builders[] = {
        {"OpenWaypointMenu_Door", (5 << 4) | 6}, {"OpenWaypointMenu_Human", (4 << 4) | 5}, {"OpenWaypointMenu_Player", (3 << 4) | 4}};
    int hooked = 0;
    void* fu = api->ResolveSymbol("FillUtilityOptions");
    /* its arguments were read on game version 115: only there */
    if (api->GetGameVersion() != 115 || !fu || api->CreateSafeHook(fu, utility_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(fu) != DK2ML_OK)
        api->Log("menu: no Drag option at windows and things to pick up (FillUtilityOptions %p)", fu);
    for (auto& b : builders) {
        void* f = api->ResolveSymbol(b.name);
        if (f && api->CreateSafeHook(f, builder_pre, builder_post, (void*)(intptr_t)b.code) == DK2ML_OK && api->EnableHook(f) == DK2ML_OK) hooked++;
        else api->Log("menu: %s not hooked", b.name);
    }
    if (api->CreateSafeHook(ev, change_action_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(ev) != DK2ML_OK) { api->Log("menu: event not hooked"); g_makeOption = NULL; return; }
    LOGV("menu: Drag option on (%d builders, action %d)", hooked, (int)follow);
}
/* --- the mission freeze (0.11.1) ---
 * GameServer::Net_OnClientCommand(client, cmd, time, stream) handles each command the game client sends. CCMD_CONNECT
 * sets the client's stage (sClient +4: 1 connecting, 2 connected, 3-4 map loading, 5 in the mission) back to 2, and the
 * server sends no mission updates until the map is loaded again, which never happens: the clock stops for good and
 * nothing moves. A real connect (start, Restart) comes on a fresh connection, at stage 1. Twice a CONNECT came in the
 * middle of a mission (a garbled name each time, nothing to do with the player) and froze it. One that comes while the
 * client is past stage 1 is dropped, and logged. */
static int g_ccmdConnect = 4;
static int client_cmd_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    const unsigned char* cl = (const unsigned char*)r->rdx;
    if ((int)r->r8 != g_ccmdConnect || !cl) return DK2ML_CALL_ORIGINAL;
    int stage = *(const int*)(cl + 4);
    if (stage <= 1) return DK2ML_CALL_ORIGINAL;
    /* the name it carries, as bytes (the stream: buffer at +0, read position in bytes at +12) */
    const unsigned char* bp = (const unsigned char*)r->stack[5];
    char hex[3 * 16 + 1] = ""; int nh = 0;
    if (bp) {
        const unsigned char* buf = *(const unsigned char* const*)bp; int pos = *(const int*)(bp + 12), size = *(const int*)(bp + 8);
        for (int i = 0; buf && i < 16 && pos + i < size && pos + i >= 0; i++) nh += sprintf_s(hex + nh, sizeof hex - nh, "%02X ", buf[pos + i]);
    }
    api->Log("dropped a CONNECT from the game client in the middle of a mission (stage %d, time %u, name bytes %s): it would have frozen the game",
             stage, (unsigned)r->r9, nh ? hex : "-");
    return DK2ML_SKIP_ORIGINAL;
}
/* --- enemies: downed, and hauled away by their own (0.11) ---
 * The game only rolls incapacitation for operators (Human_Server::TakeDamage skips it unless m_humanType is
 * HUMAN_GOODGUY). For a bad guy the same is done one step later: Human_Server::TakeDamage ends by calling
 * Entity_Server::TakeDamage (which runs the death); if that bad guy has just gone from alive to <= 0 health, our roll
 * (enemyDownChance) sets -10000 first, exactly as the game does for an operator, so they go down instead of dying.
 * Then, if no operator is in their sight, the nearest free bad guy within 15 m may come for them: its BrainNPC::Think is
 * skipped while it does (we drive its own AI::sGoto m_movement: SetDestination, UpdatePathOrStatus), it walks to the
 * body, grabs it with the drag code above (drag slots 1-3) and hauls it back to where it started from. Seeing an
 * operator, getting hurt, or 40 s ends it: it lets go and its brain takes over again. */
static bool g_enemyDown = true; static int g_enemyDownChance = 35; static bool g_enemyRescue = true;
static bool g_downOK, g_rescueOK;   /* their hooks are in */
static int32_t o_fog = -1, o_eyes = -1;   /* Entity_Server::m_fogVisibility, m_bEyesOnMe */
typedef void (*GotoSetFn)(void* go, uint64_t dest2, bool run, bool force);
typedef void (*GotoFn)(void* go);
typedef void (*GotoStopFn)(void* go, int status);
static GotoSetFn g_gotoSet; static GotoFn g_gotoUpdate; static GotoStopFn g_gotoStop;
static int32_t o_brain = -1; static int g_brainNPC = 1;
#define BRAIN_TYPE 16       /* AI::Brain::m_eBrainType */
#define BRAIN_OWNER 8       /* AI::Brain::m_pOwner */
#define BRAIN_MOVEMENT 120  /* AI::BrainNPC::m_movement (AI::sGoto, 80 bytes) */
static struct Rescue { bool on; int phase; uint32_t rescuer, body; float home[2]; unsigned long t0, tSet, tCheck; bool treatOnly; unsigned long tBusy;
                       float prev[2]; int legK, towardN; unsigned long blockUntil[16]; bool knelt; float start[2]; } g_resc[NDRAG];   /* 0.24.5: the haul's own check */
/* phase 0 going to the body, 1 hauling it, 2 (0.24.3) treating it where it lies (treatOnly: it was safe already),
 * 3 (0.27.0) reviving it, without OVERPRESSURE Medical, 4 (0.28.0) walking back to where the rescuer set off from */
/* 0.27.0 (the user: "simple revive, but make enemies have 10hp after revive"): without OVERPRESSURE Medical a rescue
 * ended with the body safe and still down for good. Now the rescuer kneels by it for REVIVE_MS and gets it up with
 * REVIVE_HP health, as the medbag does it: the game's own Human_Server::TakeDamage with negative grenade-type damage,
 * which sets a body at exactly -10000 to minus the damage. An operator seeing the rescuer or coming near the body ends
 * it, as for the rest of a rescue. With Medical, Medical treats them instead (phase 2). */
#define REVIVE_MS 8000
#define REVIVE_HP 10.0f
typedef void (*TakeDamageFn)(void* h, void* dmg);
static TakeDamageFn g_takeDmg; static int32_t o_dDamage = -1, o_dType = -1, o_dIgnoreArmor = -1, o_dHitPos = -1;
static bool revive_ok(void) { return g_takeDmg && o_dDamage >= 0 && o_dType >= 0; }
static bool revive_body(unsigned char* b)
{
    alignas(16) unsigned char d[256]; memset(d, 0, sizeof d);
    *(float*)(d + o_dDamage) = -REVIVE_HP; *(int32_t*)(d + o_dType) = 1;   /* grenade: the medbag's type */
    if (o_dIgnoreArmor >= 0) *(bool*)(d + o_dIgnoreArmor) = true;
    if (o_dHitPos >= 0) { float* hp = (float*)(d + o_dHitPos); const float* o = org(b); hp[0] = o[0]; hp[1] = o[1] + 1.0f; hp[2] = o[2]; }
    { OnServer sv; g_takeDmg(b, d); }
    return *(float*)(b + o_health) > 0;
}
static struct Stroll { bool on; uint32_t id; float to[2]; unsigned long t0, tSet; } g_stroll[16];
/* each downed bad guy: when it went down, when a rescue may next be tried, how many were tried (0.11.1: was once) */
struct Watch { uint32_t id; unsigned long downAt, nextTry; int tries; bool told, safe; int misses; bool toldCovered; };   /* misses (0.25.0): scans nobody could go */   /* safe (0.24.0): brought back */
static Watch g_watch[128]; static int nWatch; static unsigned long g_rescueScan;
#define RESCUE_DELAY_MS  4000   /* nobody goes in the first seconds after a downing: the fight is still on */
#define RESCUE_RETRY_MS  2000   /* a body that couldn't be fetched is looked at again this often */
#define RESCUE_AFTER_MS  5000   /* and this long after a rescue was given up */
#define RESCUE_TRIES     3
#define RESCUE_COVER_M   6.0f   /* an operator this close to the body: nobody goes */
static Watch* watch_of(uint32_t id, bool add)
{
    for (int i = 0; i < nWatch; i++) if (g_watch[i].id == id) return &g_watch[i];
    if (add && nWatch >= 128)   /* 0.12.2: full: forget those no longer down */
        for (int i = 0; i < nWatch; ) { unsigned char* e = find_by_id(g_serverList, g_watch[i].id);
            if (!e || *(float*)(e + o_health) != INCAP_HP) g_watch[i] = g_watch[--nWatch]; else i++; }
    if (!add || nWatch >= 128) return NULL;
    unsigned long now = game_ms();
    g_watch[nWatch] = { id, now, now + RESCUE_DELAY_MS, 0, false, false, 0, false };
    return &g_watch[nWatch++];
}
static int nHidden;   /* the downed enemies kept in the fog, below */
static void rescue_reset(void) { memset(g_resc, 0, sizeof g_resc); memset(g_stroll, 0, sizeof g_stroll); nWatch = 0; opfx_fov_acquire(); nHidden = 0; opfx_fov_release(); }   /* 0.25.0 (code check 2): fov_post shares it */

static unsigned char* npc_brain(unsigned char* h)
{
    if (o_brain < 0) return NULL;
    unsigned char* b = *(unsigned char**)(h + o_brain);
    return b && *(int*)(b + BRAIN_TYPE) == g_brainNPC ? b : NULL;
}
static bool is_free_badguy(unsigned char* e)
{
    return e && o_type >= 0 && *(int*)(e + o_type) == g_badguy && *(float*)(e + o_health) > 0 &&
           !(o_surr >= 0 && *(bool*)(e + o_surr)) && !(o_arrest >= 0 && *(bool*)(e + o_arrest));
}
static Rescue* rescue_of(uint32_t rescuer) { for (auto& r : g_resc) if (r.on && r.rescuer == rescuer) return &r; return NULL; }
static void goto_point(unsigned char* h, float x, float z)
{
    unsigned char* b = npc_brain(h); if (!b || !g_gotoSet) return;
    float v[2] = { x, z }; uint64_t packed; memcpy(&packed, v, 8);
    OnServer sv;
    g_gotoSet(b + BRAIN_MOVEMENT, packed, false, false);
}
static void rescue_end(int slot, const char* why)
{
    Rescue& r = g_resc[slot];
    if (!r.on) return;
    if (g_drags[slot].on) { g_cur = &g_drags[slot]; release(why); g_cur = g_drags; }
    unsigned char* h = find_by_id(g_serverList, r.rescuer), * b = h ? npc_brain(h) : NULL;
    if (b && g_gotoStop) { OnServer sv; g_gotoStop(b + BRAIN_MOVEMENT, 0); }
    if (r.knelt && h && g_cmdCrouch && is_crouched(h)) g_cmdCrouch(h, false);   /* 0.27.0: up from kneeling by the body */
    r.knelt = false;
    LOGV("rescue %d over (%s)", slot, why);
    if (Watch* w = watch_of(r.body, false)) { w->nextTry = game_ms() + RESCUE_AFTER_MS; if (!strcmp(why, "safe")) w->safe = true; }
    r.on = false;
}
/* 0.24.0: "liller.overpressure.drag.rescue" v1, for OVERPRESSURE Medical's enemy aid (a downed bad guy is hauled to
 * safety before anyone treats them). State(id): 0 nothing, 1 a downed bad guy a rescue may still come for, 2 a body
 * being fetched or dragged (by anyone), 3 someone fetching or dragging a body. */
struct OpfxDragRescue { uint32_t structSize; int (*State)(uint32_t id); };
static int rescue_state(uint32_t id)
{
    if (drag_of_dragger(id)) return 3;
    if (Rescue* q = rescue_of(id)) return q->phase == 2 ? 0 : 3;   /* 0.24.3: one treating where the body lies is free to */
    if (drag_of_body(id)) return 2;
    for (auto& r : g_resc) if (r.on && r.body == id && r.phase != 2 && r.phase != 4) return 2;
    if (!g_enemyRescue || !g_rescueOK || !g_serverList || o_type < 0) return 0;
    unsigned char* e = find_by_id(g_serverList, id);
    if (!e || *(int*)(e + o_type) != g_badguy || *(float*)(e + o_health) != INCAP_HP) return 0;
    Watch* w = watch_of(id, false);
    return !w || (!w->safe && w->tries < RESCUE_TRIES) ? 1 : 0;
}
static const OpfxDragRescue g_rescueIface = { sizeof(OpfxDragRescue), rescue_state };
/* 0.28.0 (the user: "We should make AI who have been revived walk 3-5 meters in a random direction"): a revived bad
 * guy doesn't stand up and stay on the spot: their brain is ours for a moment and they walk 3 to 5 m one way, picked at
 * random among those with no wall that close (the wall test; with none, any way). There, after 10 s, or as soon as they
 * see an operator or one sees them, the game's AI has them back. */
static Stroll* stroll_of(uint32_t id) { for (auto& q : g_stroll) if (q.on && q.id == id) return &q; return NULL; }
/* BrainNPC::Think: a rescuer's brain is ours for now; only its movement goes on */
static int think_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* br = (unsigned char*)r->rcx; if (!br) return DK2ML_CALL_ORIGINAL;
    unsigned char* h = *(unsigned char**)(br + BRAIN_OWNER);
    if (!h || (!rescue_of(*(uint32_t*)(h + o_id)) && !stroll_of(*(uint32_t*)(h + o_id)))) return DK2ML_CALL_ORIGINAL;
    if (g_gotoUpdate) g_gotoUpdate(br + BRAIN_MOVEMENT);
    return DK2ML_SKIP_ORIGINAL;
}
/* Entity_Server::TakeDamage, called by Human_Server::TakeDamage after the health is set and before the death runs */
static int entity_damage_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->rcx; r->scratch[0] = 0;   /* 0.12.2: the post reads it on every path */
    if (!g_enemyDown || !g_downOK || !h || h != g_tdHuman || g_tdHealth <= 0 || o_type < 0 || *(int*)(h + o_type) != g_badguy) return DK2ML_CALL_ORIGINAL;
    float hp = *(float*)(h + o_health);
    if (hp > 0 || hp == INCAP_HP) return DK2ML_CALL_ORIGINAL;
    if ((int)(frand() * 100.0f) >= g_enemyDownChance) return DK2ML_CALL_ORIGINAL;
    *(float*)(h + o_health) = INCAP_HP;
    LOGV("%s is down, not dead", name_of(h));
    r->scratch[0] = (uint64_t)h;
    r->scratch[1] = (o_fog >= 0) ? (uint64_t)(uint32_t)*(int*)(h + o_fog) : 0;
    return DK2ML_CALL_ORIGINAL;
}
/* Fog of war (0.11.1). Human_Server::Die sets m_fogVisibility to FOG_FULL, so every dead body stays on screen
   wherever it is. A downed enemy is not dead: after the death runs, its old fog setting goes back, and each
   FieldOfView_Server::Update sets m_bEyesOnMe only while an operator could see it. */
/* 0.24.9: the crashes of 2026-12-09 22:09, 22:15 and 22:21 (each a rocket into downed men; PhysX's scene-query tree on
 * the line-of-sight thread, always in body_seen's raycast). GameCommon::HasLineOfSight takes its collision world from
 * g_pGameCommon, which the main thread turns between the server and the client every frame. Run from fov_post on the
 * line-of-sight thread, it raycast whichever was set: in the client's frame, the client's scene, while the game
 * changed it freely (a blast: entities made, deaths). The test now runs on the main thread in the server's frame
 * (GameServer::UpdateGame, after it: the server's world, the line-of-sight thread waiting), once a server update, and
 * fov_post only sets what it found. */
struct Hidden { uint32_t id; int fog; bool seen; };
static Hidden g_hidden[64];
static int g_fogFull = 5;
typedef void (*GetFovFn)(void* ent, float* pos, float* dir, float* params);
typedef bool (*LosFn)(const float* eyePos, const float* eyeDir, float fovDeg, void* target, uint32_t blockFlags, bool precise);
static LosFn g_los;
static void entity_damage_post(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* h = (unsigned char*)r->scratch[0];
    if (!h || o_fog < 0 || o_eyes < 0) return;
    if (*(float*)(h + o_health) != INCAP_HP) return;   /* something else killed it on the way */
    int was = (int)(uint32_t)r->scratch[1];
    if (was == g_fogFull) return;                        /* already shown for good (a VIP, say) */
    *(int*)(h + o_fog) = was;
    uint32_t id = *(uint32_t*)(h + o_id);
    opfx_fov_acquire();   /* 0.24.9: fov_post walks the list on the line-of-sight thread */
    bool had = false;
    for (int i = 0; i < nHidden; i++) if (g_hidden[i].id == id) { g_hidden[i].fog = was; had = true; break; }
    if (!had && nHidden < 64) { g_hidden[nHidden].id = id; g_hidden[nHidden].fog = was; g_hidden[nHidden].seen = false; nHidden++; }
    opfx_fov_release();
}
static uint32_t vision_flag(void)   /* COL_VISION_BLOCK from the PDB (8 in this build) */
{
    static uint32_t v; if (!v) { int64_t e = 0; v = api->GetEnumValue("eCollisionFlags", "COL_VISION_BLOCK", &e) == DK2ML_OK && e ? (uint32_t)e : 8u; }
    return v;
}
/* could a standing operator see this body now? the same test Door_Server::Open makes */
static bool operator_sees(unsigned char* body)
{
    const float* bp = org(body);
    unsigned char* n = *(unsigned char**)(g_serverList + 8);
    for (int guard = 0; n && n != g_serverList && guard < 4096; guard++) {
        unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!h || h == body || *(int*)(h + o_type) != 0 || *(float*)(h + o_health) <= 0) continue;
        float pos[3], dir[3], prm[3] = { 90.0f, 1e10f, 0.65f };   /* fov degrees, range, all-round radius */
        GetFovFn fov = (GetFovFn)(*(void***)h)[0x88 / 8];
        fov(h, pos, dir, prm);
        float dx = bp[0] - pos[0], dz = bp[2] - pos[2], d2 = dx * dx + dz * dz;
        if (d2 > prm[1] * prm[1]) continue;
        if (g_los(pos, dir, d2 <= prm[2] * prm[2] ? 360.0f : prm[0], body, vision_flag(), true)) return true;
    }
    return false;
}
/* A dragged body's server copy stays where it was grabbed (only the drawn copy moves), so the test ran at the grab spot
 * and the body showed in the fog wherever it was dragged (0.11.1). For the test the server copy's origin and world
 * bounds are moved to where the body is drawn, and put back straight after: nothing else sees the change. */
static int32_t o_minWorld = -1, o_maxWorld = -1;
static bool body_seen(unsigned char* e)
{
    unsigned char* c = find_by_id(g_clientList, *(uint32_t*)(e + o_id));
    float dx = c ? org(c)[0] - org(e)[0] : 0, dz = c ? org(c)[2] - org(e)[2] : 0;
    if (dx * dx + dz * dz < 0.05f * 0.05f || o_minWorld < 0 || o_maxWorld < 0) return operator_sees(e);
    float* o = (float*)(e + o_origin), * mn = (float*)(e + o_minWorld), * mx = (float*)(e + o_maxWorld);
    opfx_fov_acquire();   /* 0.25.0 (code check 6): the line-of-sight thread mustn't see the body at the test spot */
    o[0] += dx; o[2] += dz; mn[0] += dx; mn[2] += dz; mx[0] += dx; mx[2] += dz;
    bool seen = operator_sees(e);
    o[0] -= dx; o[2] -= dz; mn[0] -= dx; mn[2] -= dz; mx[0] -= dx; mx[2] -= dz;
    opfx_fov_release();
    return seen;
}
/* 0.24.9: the sight test for the hidden bodies, on the main thread at the end of the server's update */
static void hidden_sight(void)
{
    if (!nHidden || o_eyes < 0 || !g_los) return;
    OnServer sv(false);   /* it is the server already here; to be sure */
    opfx_fov_acquire();   /* the list; the line-of-sight thread is waiting, so it's free */
    for (int i = 0; i < nHidden; i++) {
        unsigned char* e = find_by_id(g_serverList, g_hidden[i].id);
        if (!e || *(float*)(e + o_health) != INCAP_HP) continue;
        bool now = body_seen(e);
        if (now != g_hidden[i].seen) { static int logs; if (logs++ < 40) LOGV("fog: downed %s is %s (sight test on the server's update)", name_of(e), now ? "seen" : "out of sight"); }
        g_hidden[i].seen = now;
    }
    opfx_fov_release();
}
/* 0.29.1: GameServer::UpdateGame is part of GameServer::Update since game version 115; the last thing it did there is
 * EvaluateWinLoseConditions (called nowhere else), so this runs as that starts: every entity has been updated, and the
 * line-of-sight thread still waits */
static int hidden_sight_pre(DK2ML_Regs* r, void* u) { (void)r; (void)u; hidden_sight(); return DK2ML_CALL_ORIGINAL; }
static void fov_post(DK2ML_Regs* r, void* u)
{
    (void)r; (void)u;
    /* the list is shared with the main thread; no raycasts here any more (0.24.9) */
    opfx_fov_acquire();
    for (int i = 0; i < nHidden; ) {
        unsigned char* e = find_by_id(g_serverList, g_hidden[i].id);
        float hp = e ? *(float*)(e + o_health) : 0;
        if (!e || hp != INCAP_HP) {   /* gone, killed off (shown like any body) or revived (back to normal) */
            if (e && hp <= 0) *(int*)(e + o_fog) = g_fogFull;
            if (nHidden > 0) g_hidden[i] = g_hidden[--nHidden];
            continue;
        }
        if (*(int*)(e + o_fog) == g_fogFull) *(int*)(e + o_fog) = g_hidden[i].fog;
        *(bool*)(e + o_eyes) = g_hidden[i].seen;   /* 0.24.9: found on the main thread */
        i++;
    }
    opfx_fov_release();
}
/* Safety (0.11.1): rescuers ran straight into the operators' guns. A body an operator can see, or one with an operator
 * close by, is covered: nobody goes for it. A rescuer an operator can see is spotted: not picked, and a rescue under
 * way ends (the game's AI takes them back, and fights). The tests are the fog's (operator_sees), run on the server. */
static bool covered(unsigned char* body, const char** why = NULL, float* nearOut = NULL)
{
    if (!g_los) return false;
    OnServer sv(false);
    if (body_seen(body)) { if (why) *why = "an operator can see them"; return true; }
    unsigned char* c = find_by_id(g_clientList, *(uint32_t*)(body + o_id));
    const float* bp = org(c ? c : body);
    unsigned char* n = *(unsigned char**)(g_serverList + 8);
    for (int guard = 0; n && n != g_serverList && guard < 4096; guard++) {
        unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!h || *(int*)(h + o_type) != 0 || *(float*)(h + o_health) <= 0) continue;
        float dx = org(h)[0] - bp[0], dz = org(h)[2] - bp[2];
        if (dx * dx + dz * dz < RESCUE_COVER_M * RESCUE_COVER_M) { if (why) *why = "an operator is close by"; if (nearOut) *nearOut = sqrt_nr(dx * dx + dz * dz); return true; }
    }
    return false;
}
static bool spotted(unsigned char* h) { if (!g_los) return false; OnServer sv(false); return operator_sees(h); }
/* 0.24.1: where a rescuer hauls a body: never toward the operators. Tried: the rescuer's own starting point, and spots
 * round the body (12 ways, at 4, 7 and 10 m, kept 0.6 m short of a wall: a solid raycast, CollisionWorld::
 * RaycastClosestHit, as OVERPRESSURE Doors does). Out: one not at least 0.5 m further from every operator than the
 * body is now, or the way of the nearest operator. Of the rest, one where no operator could see the body (body_seen's
 * test, the body's server copy moved there for it) wins, then the one furthest from the operators; the starting point
 * gets 3 m extra (it came from there: it can be walked to). None left: 6 m straight away from the nearest operator. */
/* 0.24.3: OVERPRESSURE Medical's "liller.overpressure.medical.aid" v1 (optional). With it, a downed bad guy already
 * safe (no operator could see them, none within RESCUE_SAFE_M) isn't hauled: the rescuer goes to them and stays (its
 * brain still ours) while Medical has them treating, up to 90 s; 3 s without a treatment ends it. Without Medical a
 * haul is the only help there is, so it's hauled as before. */
#define RESCUE_SAFE_M 12.0f
struct OpfxMedicalAid { uint32_t structSize; bool (*Busy)(uint32_t id); };
static const OpfxMedicalAid* medical_aid(void)
{
    static const OpfxMedicalAid* m; static bool looked;
    if (!looked) { looked = true; m = (const OpfxMedicalAid*)api->GetInterface("liller.overpressure.medical.aid", 1, NULL);
        api->Log("rescue: %s", m ? "a downed bad guy already safe is treated where they lie (OVERPRESSURE Medical)" : "every rescue hauls (no OVERPRESSURE Medical)"); }
    return m && m->structSize >= sizeof(OpfxMedicalAid) && m->Busy ? m : NULL;
}
typedef bool (*RaycastFn)(const void* world, const void* params, void* result);
static RaycastFn g_raycast;
static int32_t o_gcCol = -1, o_rpOrigin = -1, o_rpDir = -1, o_rpDist = -1, o_rpFlags = -1, o_rpIgnore = -1, o_rrDist = -1, o_rrOverlap = -1;
static uint32_t sz_rp, sz_rr, g_solid;
static void haul_init(void)
{
    o_gcCol = api->GetFieldOffset("GameCommon", "m_pCollisionWorld");
    o_rpOrigin = api->GetFieldOffset("CollisionWorld::sRaycastParams", "origin"); o_rpDir = api->GetFieldOffset("CollisionWorld::sRaycastParams", "unitDir");
    o_rpDist = api->GetFieldOffset("CollisionWorld::sRaycastParams", "distance"); o_rpFlags = api->GetFieldOffset("CollisionWorld::sRaycastParams", "flags");
    o_rpIgnore = api->GetFieldOffset("CollisionWorld::sRaycastParams", "ignoreEntity");
    o_rrDist = api->GetFieldOffset("CollisionWorld::sRaycastResult", "distance"); o_rrOverlap = api->GetFieldOffset("CollisionWorld::sRaycastResult", "hadInitialOverlap");
    sz_rp = api->GetTypeSize("CollisionWorld::sRaycastParams"); sz_rr = api->GetTypeSize("CollisionWorld::sRaycastResult");
    int64_t solid = 0; if (api->GetEnumValue("eCollisionFlags", "COL_SOLID", &solid) == DK2ML_OK && solid) g_solid = (uint32_t)solid;
    g_raycast = (RaycastFn)api->ResolveSymbol("?RaycastClosestHit@CollisionWorld@@QEBA_NAEBUsRaycastParams@1@AEAUsRaycastResult@1@@Z");
    bool ok = g_raycast && g_solid && o_gcCol >= 0 && o_rpOrigin >= 0 && o_rpDir >= 0 && o_rpDist >= 0 && o_rpFlags >= 0 && o_rpIgnore >= 0 && o_rrDist >= 0 &&
              sz_rp && sz_rp <= 256 && sz_rr && sz_rr <= 256;
    if (!ok) { g_raycast = NULL; api->Log("rescue: no wall test (%p %u %d %u %u): haul spots aren't kept off walls", (void*)g_raycast, g_solid, o_gcCol, sz_rp, sz_rr); }
}
/* how far a level line from (x, y, z) goes before a wall, up to maxd */
static float wall_free(float x, float y, float z, float dx, float dz, float maxd)
{
    if (!g_raycast || !g_serverPtr || !*g_serverPtr) return maxd;
    const void* w = *(void**)((unsigned char*)*g_serverPtr + o_gcCol); if (!w) return maxd;
    alignas(16) unsigned char prm[256], res[256];
    memset(prm, 0, sz_rp); memset(res, 0, sz_rr);
    float* o = (float*)(prm + o_rpOrigin); o[0] = x; o[1] = y; o[2] = z;
    float* d = (float*)(prm + o_rpDir); d[0] = dx; d[1] = 0; d[2] = dz;
    *(float*)(prm + o_rpDist) = maxd; *(uint32_t*)(prm + o_rpFlags) = g_solid; *(uint32_t*)(prm + o_rpIgnore) = 0;
    opfx_fov_acquire(); bool hit = g_raycast(w, prm, res); opfx_fov_release();
    if (!hit || (o_rrOverlap >= 0 && *(bool*)(res + o_rrOverlap))) return maxd;
    float t = *(float*)(res + o_rrDist);
    return t >= 0 && t < maxd ? t : maxd;
}
/* could an operator see this body if it lay at (x, z)? */
static bool seen_at(unsigned char* e, float x, float z)
{
    if (!g_los || o_minWorld < 0 || o_maxWorld < 0) return false;
    float dx = x - org(e)[0], dz = z - org(e)[2];
    float* o = (float*)(e + o_origin), * mn = (float*)(e + o_minWorld), * mx = (float*)(e + o_maxWorld);
    opfx_fov_acquire();   /* 0.25.0 (code check 6) */
    o[0] += dx; o[2] += dz; mn[0] += dx; mn[2] += dz; mx[0] += dx; mx[2] += dz;
    bool seen = operator_sees(e);
    o[0] -= dx; o[2] -= dz; mn[0] -= dx; mn[2] -= dz; mx[0] -= dx; mx[2] -= dz;
    opfx_fov_release();
    return seen;
}
static int ops_at(float (*ops)[2], int maxN)
{
    int n = 0;
    unsigned char* k = *(unsigned char**)(g_serverList + 8);
    for (int g = 0; k && k != g_serverList && g < 4096 && n < maxN; g++) {
        unsigned char* q = *(unsigned char**)(k + 24); k = *(unsigned char**)(k + 8);
        if (!q || *(int*)(q + o_type) != 0 || *(float*)(q + o_health) <= 0) continue;
        ops[n][0] = org(q)[0]; ops[n][1] = org(q)[2]; n++;
    }
    return n;
}
static float op_near(float (*ops)[2], int n, float x, float z, int* which)
{
    float best = 1e9f; int bi = -1;
    for (int i = 0; i < n; i++) { float dx = ops[i][0] - x, dz = ops[i][1] - z, d = dx * dx + dz * dz; if (d < best) { best = d; bi = i; } }
    if (which) *which = bi;
    return sqrt_nr(best);
}
/* (cx, cz): where the haul starts from (the body, or the rescuer carrying it); home: the rescuer's starting point in,
 * the spot out. y: the floor's height there. */
static void pick_home(unsigned char* e, float cx, float y, float cz, float home[2], const char* when)
{
    float ops[32][2]; int n = ops_at(ops, 32);
    if (!n) return;   /* no operator left: where they came from */
    OnServer sv(false);
    int ni; float d0 = op_near(ops, n, cx, cz, &ni);
    float ax = cx - ops[ni][0], az = cz - ops[ni][1], al = sqrt_nr(ax * ax + az * az);
    if (al > 0.01f) { ax /= al; az /= al; } else { ax = 1; az = 0; }
    float best = -1e9f, bx = 0, bz = 0; bool found = false, bestHidden = false; int tried = 0, out = 0;
    auto consider = [&](float x, float z, float bonus) {
        tried++;
        float dm = op_near(ops, n, x, z, NULL);
        float vx = x - cx, vz = z - cz, vl = sqrt_nr(vx * vx + vz * vz);
        if (dm < d0 + 0.5f || (vl > 0.5f && (vx * ax + vz * az) / vl < -0.2f)) { out++; return; }   /* nearer an operator, or their way */
        bool hidden = !seen_at(e, x, z);
        float sc = dm + bonus + (hidden ? 50.0f : 0.0f);
        if (sc > best) { best = sc; bx = x; bz = z; found = true; bestHidden = hidden; }
    };
    consider(home[0], home[1], 3.0f);
    for (int k = 0; k < 12; k++) {
        float a = k * 6.2831853f / 12.0f, dx = cosf(a), dz = sinf(a);
        float free = wall_free(cx, y + 0.5f, cz, dx, dz, 10.6f) - 0.6f;
        static const float c_reach[3] = { 4.0f, 7.0f, 10.0f };
        for (float d : c_reach) {
            float dd = d < free ? d : free;
            if (dd < 2.5f) break;
            consider(cx + dx * dd, cz + dz * dd, 0.0f);
            if (dd < d) break;   /* a wall: no further that way */
        }
    }
    if (!found) {
        float free = wall_free(cx, y + 0.5f, cz, ax, az, 6.6f) - 0.6f; if (free < 1.5f) free = 1.5f;
        bx = cx + ax * free; bz = cz + az * free;
    }
    LOGV("rescue haul (%s): to %.1f, %.1f, %.1f m from the nearest operator (was %.1f), %s (%d spots, %d toward the operators)", when, bx, bz,
         op_near(ops, n, bx, bz, NULL), d0, !found ? "straight away from them" : bestHidden ? "out of their sight" : "in their sight", tried, out);
    home[0] = bx; home[1] = bz;
}
/* 0.24.2: the haul is steered in short straight legs (0.24.1 gave the game's pathfinding the far spot, and its route
 * could run past the operators: one was dragged into their sight). Each second: 16 ways from the rescuer, up to 3 m,
 * kept 0.6 m short of a wall (so the straight line is open and the path is that line). Out: any leg that ends nearer
 * ANY operator than the rescuer is now (by 0.2 m a metre of leg: never toward one, whether the enemy knows they're
 * there or not). Of the rest: further from the operators, nearer the spot (pick_home's), and the body out of their
 * sight there. None: the haul stops where it is. */
static bool haul_leg(unsigned char* h, unsigned char* body, const float goal[2], float out[2], float* dOut, const unsigned long* blockUntil, unsigned long tNow, int* kOut)
{
    float ops[32][2]; int n = ops_at(ops, 32);
    float hx = org(h)[0], hy = org(h)[1], hz = org(h)[2];
    if (!n) { out[0] = goal[0]; out[1] = goal[1]; *dOut = 1e9f; return true; }
    OnServer sv(false);
    float now[32]; for (int j = 0; j < n; j++) { float dx = ops[j][0] - hx, dz = ops[j][1] - hz; now[j] = sqrt_nr(dx * dx + dz * dz); }
    float best = -1e9f; bool found = false;
    for (int k = 0; k < 16; k++) {
        if (blockUntil && (long)(blockUntil[k] - tNow) > 0) continue;   /* 0.24.5: that way led toward an operator */
        float a = k * 6.2831853f / 16.0f, dx = cosf(a), dz = sinf(a);
        float L = wall_free(hx, hy + 0.5f, hz, dx, dz, 3.6f) - 0.6f; if (L > 3.0f) L = 3.0f;
        if (L < 1.2f) continue;
        float ex = hx + dx * L, ez = hz + dz * L;
        bool toward = false; float dmin = 1e9f;
        for (int j = 0; j < n; j++) {
            float ox = ops[j][0] - ex, oz = ops[j][1] - ez, d = sqrt_nr(ox * ox + oz * oz);
            if (d < now[j] + 0.2f * L) { toward = true; break; }
            if (d < dmin) dmin = d;
        }
        if (toward) continue;
        float gx = goal[0] - ex, gz = goal[1] - ez;
        float sc = dmin - 0.5f * sqrt_nr(gx * gx + gz * gz) + (seen_at(body, ex, ez) ? 0.0f : 4.0f);
        if (sc > best) { best = sc; out[0] = ex; out[1] = ez; *dOut = dmin; found = true; if (kOut) *kOut = k; }
    }
    return found;
}
static void revive_start(int s, unsigned char* h, unsigned char* b, unsigned long now)
{
    Rescue& r = g_resc[s];
    if (g_drags[s].on) { g_cur = &g_drags[s]; release("safe: reviving them here"); g_cur = g_drags; }
    unsigned char* br = npc_brain(h); if (br && g_gotoStop) { OnServer sv; g_gotoStop(br + BRAIN_MOVEMENT, 0); }
    r.knelt = g_cmdCrouch && !is_crouched(h); if (r.knelt) g_cmdCrouch(h, true);
    r.phase = 3; r.t0 = now;
    if (Watch* w = watch_of(r.body, false)) w->safe = true;
    LOGV("%s has %s safe: reviving them (%d s)", name_of(h), name_of(b), REVIVE_MS / 1000);
}
/* 0.28.0 (the user: "We should make them return to original positions after they have dragged or revived"): a rescue
 * done (revived, hauled safe, or Medical done treating) no longer leaves the rescuer standing by the body. They walk
 * back to where they set off from, still ours: an operator seen, or one seeing them, gives them back to the game's AI
 * (the checks at the top of rescue_tick), as does getting there or 30 s on the way. */
static void rescue_return(int s, unsigned char* h, const char* why)
{
    Rescue& r = g_resc[s];
    if (g_drags[s].on) { g_cur = &g_drags[s]; release(why); g_cur = g_drags; }
    if (r.knelt && g_cmdCrouch && is_crouched(h)) g_cmdCrouch(h, false);
    r.knelt = false;
    if (Watch* w = watch_of(r.body, false)) w->safe = true;
    r.phase = 4; r.t0 = game_ms(); r.tSet = 0;
    float dx = r.start[0] - org(h)[0], dz = r.start[1] - org(h)[2];
    LOGV("rescue %d: %s (%s); %s walks back %.1f m to where they set off from", s, why, name_of(find_by_id(g_serverList, r.body)), name_of(h), sqrt_nr(dx * dx + dz * dz));
}
static void stroll_end(Stroll& q, const char* why)
{
    unsigned char* h = find_by_id(g_serverList, q.id), * br = h ? npc_brain(h) : NULL;
    if (br && g_gotoStop) { OnServer sv; g_gotoStop(br + BRAIN_MOVEMENT, 0); }
    LOGV("%s: the walk off is over (%s)", h ? name_of(h) : "?", why);
    q.on = false;
}
static void stroll_start(unsigned char* b)
{
    Stroll* q = NULL; for (auto& x : g_stroll) if (!x.on) { q = &x; break; }
    if (!q || !npc_brain(b)) return;
    const float* o = org(b); float best[2] = { o[0], o[2] }; bool found = false;
    for (int i = 0; i < 12 && !found; i++) {
        float a = frand() * 6.2831853f, d = 3.0f + 2.0f * frand(), dx = cosf(a), dz = sinf(a);
        float free = wall_free(o[0], o[1] + 1.0f, o[2], dx, dz, d + 0.5f);
        if (free >= d + 0.5f || i == 11) { float k = free >= d + 0.5f ? d : fmaxf(0.0f, free - 0.5f); best[0] = o[0] + dx * k; best[1] = o[2] + dz * k; found = true; }
    }
    *q = { true, *(uint32_t*)(b + o_id), { best[0], best[1] }, game_ms(), 0 };
    float dx = best[0] - o[0], dz = best[1] - o[2];
    LOGV("%s is back up: walks %.1f m off to %.1f, %.1f", name_of(b), sqrt_nr(dx * dx + dz * dz), best[0], best[1]);
}
static void stroll_tick(void)
{
    unsigned long now = game_ms();
    for (auto& q : g_stroll) {
        if (!q.on) continue;
        unsigned char* h = find_by_id(g_serverList, q.id);
        if (!h || *(float*)(h + o_health) <= 0 || !npc_brain(h)) { stroll_end(q, "down again or gone"); continue; }
        if (enemy_in_view(h)) { stroll_end(q, "sees an operator"); continue; }
        if (now - q.tSet >= 1000 && q.tSet && spotted(h)) { stroll_end(q, "spotted by an operator"); continue; }
        float dx = q.to[0] - org(h)[0], dz = q.to[1] - org(h)[2];
        if (dx * dx + dz * dz <= 0.6f * 0.6f) { stroll_end(q, "there"); continue; }
        if (now - q.t0 > 10000) { stroll_end(q, "10 s"); continue; }
        if (now - q.tSet >= 1000) { goto_point(h, q.to[0], q.to[1]); q.tSet = now; }
    }
}
static void rescue_tick(void)
{
    if (!g_serverList) return;
    stroll_tick();
    for (int s = 1; s < NRESC; s++) {   /* the rescues under way */
        Rescue& r = g_resc[s];
        if (!r.on) continue;
        unsigned char* h = find_by_id(g_serverList, r.rescuer), * b = find_by_id(g_serverList, r.body);
        if (!is_free_badguy(h) || !npc_brain(h)) { rescue_end(s, "rescuer gone"); continue; }
        if (r.phase != 4 && (!b || *(float*)(b + o_health) != INCAP_HP)) { rescue_end(s, "body gone"); continue; }
        if (enemy_in_view(h)) { rescue_end(s, "rescuer sees an operator"); continue; }
        unsigned long now = game_ms();
        if (now - r.tCheck >= 250) {   /* line-of-sight tests: a few times a second is enough */
            r.tCheck = now;
            if (spotted(h)) { rescue_end(s, "rescuer spotted by an operator"); continue; }
            if ((r.phase == 0 || r.phase == 3) && covered(b)) { rescue_end(s, "the body is covered by an operator"); continue; }
        }
        if (r.phase == 4) {   /* 0.28.0: back to where they set off from */
            float dx = r.start[0] - org(h)[0], dz = r.start[1] - org(h)[2];
            if (dx * dx + dz * dz <= 0.8f * 0.8f) { rescue_end(s, "back where they set off from"); continue; }
            if (now - r.t0 > 30000) { rescue_end(s, "didn't get back in 30 s"); continue; }
            if (now - r.tSet > 1000) { goto_point(h, r.start[0], r.start[1]); r.tSet = now; }
            continue;
        }
        if (r.phase == 0) {
            unsigned char* bc = find_by_id(g_clientList, r.body);
            const float* bp = org(bc ? bc : b);
            float dx = bp[0] - org(h)[0], dz = bp[2] - org(h)[2];
            if (dx * dx + dz * dz <= GRAB_RANGE * GRAB_RANGE && r.treatOnly && !medical_aid()) { revive_start(s, h, b, now); continue; }   /* 0.27.1 */
            if (dx * dx + dz * dz <= GRAB_RANGE * GRAB_RANGE && r.treatOnly) {   /* 0.24.3: safe already: treat them here */
                unsigned char* br = npc_brain(h); if (br && g_gotoStop) { OnServer sv; g_gotoStop(br + BRAIN_MOVEMENT, 0); }
                r.phase = 2; r.t0 = r.tBusy = now;
                if (Watch* w = watch_of(r.body, false)) w->safe = true;
                LOGV("%s is at %s: treating them where they lie", name_of(h), name_of(b));
            }
            else if (dx * dx + dz * dz <= GRAB_RANGE * GRAB_RANGE) {
                g_cur = &g_drags[s]; grab(h, b); g_cur = g_drags;
                r.prev[0] = org(h)[0]; r.prev[1] = org(h)[2]; r.legK = -1; r.towardN = 0; memset(r.blockUntil, 0, sizeof r.blockUntil);
                r.phase = 1; r.t0 = now; r.tSet = 0;
                LOGV("%s drags %s back", name_of(h), name_of(b));
            }
            else if (now - r.t0 > 30000) { rescue_end(s, "never got there"); continue; }
            else if (now - r.tSet > 1000) { goto_point(h, bp[0], bp[2]); r.tSet = now; }
        }
        else if (r.phase == 3) {   /* 0.27.0: kneeling by the body, then it gets up */
            unsigned char* bc = find_by_id(g_clientList, r.body);
            const float* bp = org(bc ? bc : b);
            float dx = bp[0] - org(h)[0], dz = bp[2] - org(h)[2];
            if (dx * dx + dz * dz > (GRAB_RANGE + 1.0f) * (GRAB_RANGE + 1.0f)) { rescue_end(s, "left the body"); continue; }
            if (now - r.t0 < REVIVE_MS) continue;
            revive_body(b);   /* take_damage_post logs it ("revived"), the rescue_return line says who */
            if (*(float*)(b + o_health) > 0) { rescue_return(s, h, "revived"); stroll_start(b); } else rescue_end(s, "the revive didn't take");
            continue;
        }
        else if (r.phase == 2) {   /* 0.24.3: by the body while Medical has them treating */
            const OpfxMedicalAid* ma = medical_aid();
            if (ma && ma->Busy(r.rescuer)) r.tBusy = now;
            if (now - r.tBusy > 3000) { rescue_return(s, h, "done treating"); continue; }
            if (now - r.t0 > 90000) { rescue_return(s, h, "took too long treating"); continue; }
        }
        else {
            if (!g_drags[s].on) { rescue_end(s, "let go"); continue; }
            float dx = r.home[0] - org(h)[0], dz = r.home[1] - org(h)[2];
            if (dx * dx + dz * dz <= 1.0f) { if (!medical_aid() && revive_ok()) { revive_start(s, h, b, now); continue; } rescue_return(s, h, "safe"); continue; }
            if (now - r.t0 > 40000) { rescue_end(s, "took too long"); continue; }
            if (now - r.tSet > 1000) {   /* 0.24.2: a short straight leg at a time, never toward an operator */
                r.tSet = now;
                {   /* 0.24.4: safe now (none within RESCUE_SAFE_M, the body out of their sight): stop here. With Medical they
                     * treat them where they are (as one already safe); without, the rescue is over */
                    float ops[32][2]; int no = ops_at(ops, 32);
                    float dn = no ? op_near(ops, no, org(h)[0], org(h)[2], NULL) : 1e9f;
                    bool seen = false; if (dn >= RESCUE_SAFE_M && g_los) { OnServer sv(false); seen = body_seen(b); }
                    if (dn >= RESCUE_SAFE_M && !seen) {
                        if (!medical_aid()) { if (revive_ok()) { revive_start(s, h, b, now); continue; } rescue_return(s, h, "safe"); continue; }
                        g_cur = &g_drags[s]; release("safe: treating them here"); g_cur = g_drags;
                        unsigned char* br = npc_brain(h); if (br && g_gotoStop) { OnServer sv; g_gotoStop(br + BRAIN_MOVEMENT, 0); }
                        r.phase = 2; r.t0 = r.tBusy = now;
                        if (Watch* w = watch_of(r.body, false)) w->safe = true;
                        LOGV("%s has %s safe (%.1f m from the nearest operator, out of their sight): treating them there", name_of(h), name_of(b), dn);
                        continue;
                    }
                }
                {   /* 0.24.5: the legs are straight and open, but the game's pathfinder can still go round something the wall test
                     * misses (in a test every leg pointed south and the rescuer walked west). So what they actually did is checked:
                     * nearer any operator than a second ago (by 0.15 m, from their own step, not the operator's): that way is out
                     * for 5 s; the third time, they let go */
                    float ops[32][2]; int no = ops_at(ops, 32); int worst = -1; float gain = 0;
                    for (int j = 0; j < no; j++) {
                        float ax = ops[j][0] - r.prev[0], az = ops[j][1] - r.prev[1], bx = ops[j][0] - org(h)[0], bz = ops[j][1] - org(h)[2];
                        float g = sqrt_nr(ax * ax + az * az) - sqrt_nr(bx * bx + bz * bz);
                        if (g > gain) { gain = g; worst = j; }
                    }
                    if (gain > 0.15f) {
                        r.towardN++;
                        if (r.legK >= 0) r.blockUntil[r.legK] = now + 5000;
                        LOGV("rescue %d: %s went %.2f m toward an operator (at %.1f, %.1f) on leg way %d: that way is out for 5 s (%d of 3)", s, name_of(h), gain,
                             ops[worst][0], ops[worst][1], r.legK, r.towardN);
                        if (r.towardN >= 3) { rescue_end(s, "the way out kept leading toward the operators"); continue; }
                    }
                    r.prev[0] = org(h)[0]; r.prev[1] = org(h)[2];
                }
                float leg[2], dmin = 0;
                if (!haul_leg(h, b, r.home, leg, &dmin, r.blockUntil, now, &r.legK)) { rescue_end(s, "every way left is toward the operators"); continue; }
                static int legLogs; if (legLogs++ < 40)
                    LOGV("rescue %d: leg from %.1f, %.1f to %.1f, %.1f (%.1f m from the nearest operator there; the spot %.1f m on)", s, org(h)[0], org(h)[2],
                         leg[0], leg[1], dmin, sqrt_nr((r.home[0] - leg[0]) * (r.home[0] - leg[0]) + (r.home[1] - leg[1]) * (r.home[1] - leg[1])));
                goto_point(h, leg[0], leg[1]);
            }
        }
    }
    if (!g_enemyRescue || !g_rescueOK || game_ms() - g_rescueScan < 500) return;
    g_rescueScan = game_ms();
    int slot = 0;
    for (int s = 1; s < NRESC && !slot; s++) if (!g_resc[s].on && !g_drags[s].on) slot = s;
    if (!slot) return;
    /* a downed bad guy whose turn it is and who isn't covered, and the nearest free bad guy within 15 m who sees no
     * operator and whom no operator sees */
    unsigned long now = game_ms(); int scanned = 0;
    unsigned char* n = *(unsigned char**)(g_serverList + 8);
    for (int guard = 0; n && n != g_serverList && guard < 4096; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!e || o_type < 0 || *(int*)(e + o_type) != g_badguy || *(float*)(e + o_health) != INCAP_HP) continue;
        uint32_t bid = *(uint32_t*)(e + o_id);
        if (drag_of_body(bid)) continue;
        bool busy = false; for (auto& q : g_resc) if (q.on && q.body == bid) busy = true;
        if (busy) continue;
        Watch* w = watch_of(bid, true);
        if (!w || w->tries >= RESCUE_TRIES || (long)(now - w->nextTry) < 0) continue;
        if (scanned++) break;   /* 0.25.0 (code check 12): one body's sight tests a scan */
        unsigned long backoff = RESCUE_RETRY_MS * (unsigned long)(1 + (w->misses < 15 ? w->misses : 15));   /* 2 s, then up to 32 s */
        const char* why = ""; float nearM = 0;
        if (covered(e, &why, &nearM)) {   /* 0.26.1: said once per body (a test showed no rescue and no line why) */
            if (!w->toldCovered) { w->toldCovered = true;
                if (nearM > 0) LOGV("%s is down: nobody comes while %s (%.1f m; rescues need none within %.0f m and none seeing them)", name_of(e), why, nearM, RESCUE_COVER_M);
                else LOGV("%s is down: nobody comes while %s", name_of(e), why); }
            w->nextTry = now + backoff; w->misses++; continue;
        }
        unsigned char* best = NULL; float bestD = 15.0f * 15.0f;
        unsigned char* m = *(unsigned char**)(g_serverList + 8);
        for (int g2 = 0; m && m != g_serverList && g2 < 4096; g2++) {
            unsigned char* h = *(unsigned char**)(m + 24); m = *(unsigned char**)(m + 8);
            if (!is_free_badguy(h) || !npc_brain(h) || rescue_of(*(uint32_t*)(h + o_id)) || drag_of_dragger(*(uint32_t*)(h + o_id))) continue;
            if (enemy_in_view(h)) continue;
            float dx = org(h)[0] - org(e)[0], dz = org(h)[2] - org(e)[2], d2 = dx * dx + dz * dz;
            if (d2 < bestD && !spotted(h)) { bestD = d2; best = h; }
        }
        if (!best) {
            w->nextTry = now + backoff; w->misses++;
            if (!w->told) { w->told = true; LOGV("%s is down: nobody can safely come for them yet", name_of(e)); }
            continue;
        }
        w->tries++;
        Rescue& r = g_resc[slot];
        r.on = true; r.phase = 0; r.rescuer = *(uint32_t*)(best + o_id); r.body = bid;
        r.start[0] = r.home[0] = org(best)[0]; r.start[1] = r.home[1] = org(best)[2]; r.knelt = false; r.t0 = game_ms(); r.tSet = 0; r.tCheck = 0;
        r.treatOnly = false;
        {   /* 0.24.3: already safe (no operator sees them: covered() said so above; none within RESCUE_SAFE_M): no haul */
            float ops[32][2]; int no = ops_at(ops, 32);
            float dn = no ? op_near(ops, no, org(e)[0], org(e)[2], NULL) : 1e9f;
            /* 0.27.1 (the user: "Enemies are stalling when going to drag"): without Medical a body already safe was grabbed,
             * found safe a frame later and dropped, three tries over: the rescuer walked up, flicked it and stood. Now,
             * as with Medical, no haul: the rescuer goes to it and revives it where it lies. */
            if ((medical_aid() || revive_ok()) && dn >= RESCUE_SAFE_M) { r.treatOnly = true; LOGV("%s is safe where they lie (%.1f m from the nearest operator, out of their sight): no haul", name_of(e), dn); }
        }
        if (!r.treatOnly) pick_home(e, org(e)[0], org(e)[1], org(e)[2], r.home, "start");   /* 0.24.1: never toward the operators */
        LOGV("%s comes for %s (%.1f m, try %d)", name_of(best), name_of(e), sqrt_nr(bestD), w->tries);
        return;
    }
}

/* a released ragdoll is at rest: its server copy goes to the same spot (grab range, the game's idea of where it is) */
static void rag_settled(void* c, float x, float z, const float* fwd)
{
    unsigned char* b = find_by_id(g_serverList, *(uint32_t*)((unsigned char*)c + o_id));
    if (b) { place(b, x, z, fwd, false); LOGV("ragdoll at rest: server copy moved to %.2f %.2f", x, z); }
}

/* 0.26.1 (the user: "With OVERPRESSURE: Medical installed, we should disable this basic medpack, since we have a special
 * medpack for that mod"): ObjectLibrary::GetEquipmentBindings(name) gives the units and classes an item is bound to;
 * with none, nobody can take it. With OVERPRESSURE Medical loaded (its "liller.overpressure.medical.aid" interface is
 * up), the OVERPRESSURE Medkit gets none: it's out of every loadout. A no is asked again a second later (Medical may
 * publish after the first look); a yes is kept, as ticking a mod needs a restart. */
static bool medical_loaded(void)
{
    static bool yes; static DWORD lastNo;
    if (yes) return true;
    DWORD now = GetTickCount(); if (lastNo && now - lastNo < 1000) return false;
    yes = api->GetInterface("liller.overpressure.medical.aid", 1, NULL) != NULL; lastNo = yes ? 0 : (now ? now : 1);
    if (yes) api->Log("OVERPRESSURE Medical is loaded: the OVERPRESSURE Medkit is left out of the loadouts (Medical has its own)");
    return yes;
}
static int bindings_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rdx; return DK2ML_CALL_ORIGINAL; }
static void bindings_post(DK2ML_Regs* r, void* u)
{
    (void)u; const char* const* name = (const char* const*)r->scratch[0];
    if (!name || !*name || strcmp(*name, "OVERPRESSURE Medkit") != 0 || !medical_loaded()) return;
    r->rax = 0;
}

/* --- settings: Modloader screen (main menu) + settings.ini in the plugin's config dir --- */
static wchar_t g_ini[512];
struct Setting { const wchar_t* key; DK2ML_OptionType type; void* v; const char* label; const char* tip; float lo, hi; const char* fmt; float def; };
/* 0.19: gameplay choices only. Bug fixes and tuning (the ragdoll itself, hold height and reach, grip, unsnagging,
 * following the path, limbs through walls, doors, grab range, the ring menu entry, the dragger facing the body,
 * grenades passing downed bodies) are always as their defaults were, and no longer read from settings.ini. */
static Setting g_settings[] = {
#if OPFX_DEBUG_KEYS   /* 0.12.4: F3 (grab) and F4 (turn the body) are off: dragging is by the ring menu */
    {L"dragKey", DK2ML_OPTION_KEY, &g_keyDrag, "Grab / let go key", "With an operator selected: grab the nearest incapacitated operator, or let go", 0, 0, NULL, 0x72},
#endif
    {L"dragSlow", DK2ML_OPTION_INT, &g_dragSlow, "Dragger slowdown", "How much slower the dragger moves", 0, 90, "%d%%", 50},
    {L"bloodTrail", DK2ML_OPTION_BOOL, &g_bloodTrail, "Blood trail", "The dragged body leaves a smear of blood along the floor", 0, 0, NULL, 1},
    {L"crouchDrag", DK2ML_OPTION_BOOL, &g_crouchDrag, "Crouch while dragging", "The dragger crouches and backs away from the body (the game's crouched walk)", 0, 0, NULL, 1},
    {L"pistolDrag", DK2ML_OPTION_BOOL, &g_pistolDrag, "Sidearm while dragging", "The dragger draws their sidearm and turns to shoot enemies they see", 0, 0, NULL, 1},
    {L"incapEverywhere", DK2ML_OPTION_BOOL, &g_incapEverywhere, "Incapacitation in every mode", "Operators can be downed instead of killed outside the campaign (the game's own chance)", 0, 0, NULL, 1},
    {L"enemyDown", DK2ML_OPTION_BOOL, &g_enemyDown, "Enemies can be downed", "A lethal hit can leave a bad guy downed instead of dead", 0, 0, NULL, 1},
    {L"enemyDownChance", DK2ML_OPTION_INT, &g_enemyDownChance, "Enemy downed chance", "How often a lethal hit downs a bad guy instead of killing them", 0, 100, "%d%%", 35},
    {L"enemyRescue", DK2ML_OPTION_BOOL, &g_enemyRescue, "Enemies drag their wounded", "A nearby bad guy who sees no operator comes and drags a downed one away, then gets them back up with 10 health (OVERPRESSURE Medical treats them instead when ticked)", 0, 0, NULL, 1},
#if OPFX_DEBUG_KEYS
    {L"flipKey", DK2ML_OPTION_KEY, &g_keyFlip, "Turn body key (plain drag)", "Turns a plainly dragged body round", 0, 0, NULL, 0x73},
#endif
#if OPFX_DEBUG_KEYS   /* 0.12.3: the fog-of-war test switch is off (and no longer read from settings.ini) */
    {L"debugNoFog", DK2ML_OPTION_BOOL, &g_noFog, "Debug: no fog of war", "Shows the whole map and everyone on it, to watch what the enemies do (the game's own developer switch)", 0, 0, NULL, 0},
#endif
};
static float setting_get(const Setting& s)
{
    switch (s.type) { case DK2ML_OPTION_BOOL: return *(bool*)s.v ? 1.f : 0.f; case DK2ML_OPTION_FLOAT: return *(float*)s.v; default: return (float)*(int*)s.v; }
}
static void setting_set(const Setting& s, float v)
{
    if (s.type == DK2ML_OPTION_FLOAT || s.type == DK2ML_OPTION_INT) v = v < s.lo ? s.lo : v > s.hi ? s.hi : v;
    switch (s.type) { case DK2ML_OPTION_BOOL: *(bool*)s.v = v != 0; break; case DK2ML_OPTION_FLOAT: *(float*)s.v = v; break; default: *(int*)s.v = (int)v; }
}
static void settings_save(const DK2ML_Option*, void*)
{
    if (!g_ini[0]) return;
    for (const Setting& s : g_settings) {
        wchar_t buf[32];
        if (s.type == DK2ML_OPTION_FLOAT) swprintf(buf, 32, L"%.3f", setting_get(s)); else swprintf(buf, 32, L"%d", (int)setting_get(s));
        WritePrivateProfileStringW(L"settings", s.key, buf, g_ini);
    }
}
static void settings_load(void)
{
    const wchar_t* dir = api->GetConfigDir();
    if (!dir || !dir[0]) return;
    swprintf(g_ini, 512, L"%lssettings.ini", dir);
    for (const Setting& s : g_settings) {
        wchar_t buf[32];
        GetPrivateProfileStringW(L"settings", s.key, L"", buf, 32, g_ini);
        wchar_t* end = NULL; float v = wcstof(buf, &end);
        if (end != buf && isfinite(v)) setting_set(s, v);
    }
}
static void settings_reset(const DK2ML_Option*, void*) { for (const Setting& s : g_settings) setting_set(s, s.def); settings_save(NULL, NULL); }
static void settings_menu(void)
{
    DK2ML_Option h = {}; h.structSize = sizeof h; h.type = DK2ML_OPTION_HEADER; h.label = "OVERPRESSURE Drag";
    api->AddOption(&h);
    for (const Setting& s : g_settings) {
        DK2ML_Option o = {}; o.structSize = sizeof o; o.type = s.type; o.label = s.label; o.tooltip = s.tip; o.value = s.v;
        o.min = s.lo; o.max = s.hi; o.format = s.fmt; o.onChange = settings_save;
        if (api->AddOption(&o) != DK2ML_OK) api->Log("option not added: %s", s.label);
    }
    DK2ML_Option r = {}; r.structSize = sizeof r; r.type = DK2ML_OPTION_BUTTON; r.label = "Reset to defaults";
    r.tooltip = "Sets every setting above back to its default and saves. Reopen this screen to see the new values"; r.onChange = settings_reset;
    api->AddOption(&r);
}

/* 0.18: OVERPRESSURE Drag needs Euphoria Ragdolls (thelonelyboner33's Workshop mod, dk2_euphoria.dll), the user's call
 * (2026-12-09). Every hook Drag switches on goes through hook_enable (the API Drag and ragdrag.cpp use is a copy with
 * EnableHook replaced), so once every plugin has loaded, a game without Euphoria gets all of them switched off again
 * and Drag stays idle: no ring menu entry, no incapacitation, no dragging. Its options still show. */
static DK2ML_API g_apiCopy; static void* g_hooked[64]; static int g_nHooked;
static DK2ML_Status hook_enable(void* target)
{
    DK2ML_Status st = g_realApi->EnableHook(target);
    if (st == DK2ML_OK && g_nHooked < 64) { bool seen = false; for (int i = 0; i < g_nHooked; i++) if (g_hooked[i] == target) seen = true; if (!seen) g_hooked[g_nHooked++] = target; }
    return st;
}
static void on_plugins_loaded(const DK2ML_Event*, void*)
{
    if (GetModuleHandleW(L"dk2_euphoria.dll")) { api->Log("Euphoria Ragdolls is loaded: Drag on"); return; }
    g_noEuphoria = true;
    int off = 0; for (int i = 0; i < g_nHooked; i++) if (api->DisableHook(g_hooked[i]) == DK2ML_OK) off++;
    api->Log("Euphoria Ragdolls isn't loaded (subscribe to it on the Workshop and tick it in the Mods menu): OVERPRESSURE Drag stays off (%d of %d hooks switched off)", off, g_nHooked);
}

DK2ML_EXPORT int DK2ML_PluginInit(const DK2ML_API* a, const DK2ML_PluginInfo* info)
{
    if (!opfx_claim(a, "liller.overpressure.part.drag")) return 0;   /* one copy: this mod or OVERPRESSURE AIO */
    g_realApi = a; g_apiCopy = *a; g_apiCopy.EnableHook = hook_enable;
    api = &g_apiCopy;
    slots_check(api);
    if (!g_eyeSlot) api->Log("a soldier's eyes aren't where Drag knows them in this game build: the downed bodies' fog and rescues are off");
    if (!g_typeSlot) api->Log("an entity's type isn't where Drag knows it in this game build: downed bodies stop grenades");
    o_fwd = api->GetFieldOffset("Entity_Common", "m_forward");   /* 0.25.0: was m_origin + 36 */
    api->Subscribe(DK2ML_EVENT_PLUGINS_LOADED, on_plugins_loaded, NULL);
    if (info && info->modDir) wcsncpy_s(g_modDir, info->modDir, _TRUNCATE);   /* 0.17 */
    settings_load();
    g_serverList = (unsigned char*)api->ResolveSymbol("Human_Server::typeList");
    g_clientList = (unsigned char*)api->ResolveSymbol("Human_Client::typeList");
    g_selected = (void**)api->ResolveSymbol("Human_Client::s_pSelected");
    g_setForward = (SetForwardFn)api->ResolveSymbol("Entity_Common::SetForward");
    g_quatToM3 = (QuatToM3Fn)api->ResolveSymbol("?GetAsMatrix@Quat@@QEBAXAEAVMatrix3@@@Z");
    g_setTransformRaw = (SetTransformRawFn)api->ResolveSymbol("?SetTransformRaw@Entity_Common@@AEAAXAEBVVector3@@AEBVMatrix3@@M@Z");
    if (!opfx_colx_init(api)) api->Log("a dragged body's physics shape can't be moved in this game build: shots and grenades find it where it fell");
    g_updFOV = (EntityIntFn)api->ResolveSymbol("?UpdateFOVData@Entity_Common@@UEAAXW4eFOVUpdate@1@@Z");
    g_updPath = (EntityIntFn)api->ResolveSymbol("?UpdatePathfindingData@Entity_Common@@IEAAXH@Z");
    { int64_t v = -1; if (api->GetEnumValue("Entity_Common::eFOVUpdate", "FOV_REMOVE", &v) == DK2ML_OK) g_fovRemove = (int)v; }
    o_scale = api->GetFieldOffset("Entity_Common", "m_scale");
    if (api->GetTypeSize("Matrix3") > 64) g_quatToM3 = NULL;
    LOGV("transform: raw %p quat %p shapes %d, unblock fov %p (remove = %d) path %p", (void*)g_setTransformRaw, (void*)g_quatToM3,
             (int)s_colx.ok, (void*)g_updFOV, g_fovRemove, (void*)g_updPath);
    o_id = api->GetFieldOffset("Entity_Common", "m_id"); o_health = api->GetFieldOffset("Entity_Common", "m_health");
    o_origin = api->GetFieldOffset("Entity_Common", "m_origin"); o_quat = api->GetFieldOffset("Entity_Common", "m_quatRotation");
    o_name = api->GetFieldOffset("Entity_Common", "m_szName"); o_type = api->GetFieldOffset("Human_Server", "m_humanType");
    o_srcOrigin = api->GetFieldOffset("Entity_Client", "m_sourceOrigin"); o_dstOrigin = api->GetFieldOffset("Entity_Client", "m_targetOrigin");
    o_srcRot = api->GetFieldOffset("Entity_Client", "m_sourceRotation"); o_dstRot = api->GetFieldOffset("Entity_Client", "m_targetRotation");
    o_fwdLag = api->GetFieldOffset("Human_Client", "m_fwdLagged");
    o_hiddenFow = api->GetFieldOffset("Entity_Client", "m_bHiddenInFOW");
    o_deathRot = api->GetFieldOffset("Human_Client", "m_targetDeathOrientation");
    o_look = api->GetFieldOffset("Human_Server", "m_lookDirection"); o_aim = api->GetFieldOffset("Human_Server", "m_aimDirection");
    o_head = api->GetFieldOffset("Human_Server", "m_headDirection");
    LOGV("offsets: rotation %d %d, fwdLagged %d, look %d aim %d head %d", o_srcRot, o_dstRot, o_fwdLag, o_look, o_aim, o_head);
    int32_t mob = api->GetFieldOffset("Human_Server", "m_mobilityModifers"), mm = api->GetFieldOffset("sMobilityModifiers", "moveSpeedModifierPercent");
    o_moveMod = mob >= 0 && mm >= 0 ? mob + mm : -1;
    if (!g_serverList || !g_clientList || !g_selected || !g_quatToM3 || !g_setTransformRaw || o_scale < 0 || o_id < 0 || o_health < 0 || o_origin < 0 || o_fwd < 0 || o_quat < 0 || o_name < 0) {   /* 0.25.0 (code check 15): SetForward, SetTransform unused */
        api->Log("disabled: missing lists %p %p sel %p, functions %p %p, fields %d %d %d %d %d", (void*)g_serverList, (void*)g_clientList,
                 (void*)g_selected, (void*)g_setForward, (void*)g_setTransformRaw, o_id, o_health, o_origin, o_quat, o_name);
        return 1;
    }
    if (o_moveMod < 0) api->Log("move speed modifier not found: draggers keep full speed");
    o_baPrimDur = api->GetFieldOffset("sBodyAnims", "primaryDuration"); o_baSec = api->GetFieldOffset("sBodyAnims", "secondary");
    o_baSecDur = api->GetFieldOffset("sBodyAnims", "secondaryDuration");
    if (o_baPrimDur < 0 || o_baSecDur < 0 || o_baSec < 0 || api->GetTypeSize("sBodyAnims") < 0x88) o_baSec = -1;
    void* ga = api->ResolveSymbol("Human_Client::GetAnimsFromState");
    if (!ga || api->CreateSafeHook(ga, anims_pre, anims_post, NULL) != DK2ML_OK || api->EnableHook(ga) != DK2ML_OK)
        api->Log("GetAnimsFromState not hooked: dragged bodies may replay their fall");
    void* uo = api->ResolveSymbol("?UpdateOrientationOnWaypoints@Human_Server@@AEAAXXZ");
    if (!uo || api->CreateSafeHook(uo, orient_pre, orient_post, NULL) != DK2ML_OK || api->EnableHook(uo) != DK2ML_OK)
        api->Log("the aim update not hooked: draggers won't look at the body");
    {   /* the dragger's stance and weapon (dragger_ready / dragger_done) */
        int64_t v;
        g_cmdCrouch = (CrouchFn)api->ResolveSymbol("Human_Server::CmdQueueCrouch");
        g_queueCmd = (QueueCmdFn)api->ResolveSymbol("Human_Server::CreateQueueCommand");
        g_procEquip = api->ResolveSymbol("Human_Server::ProcessCmdItemEquip");
        if (api->GetEnumValue("eHumanCommand", "HUMAN_CMD_EQUIP_ITEM", &v) == DK2ML_OK) g_cmdEquip = (int)v;
        if (api->GetEnumValue("Inventory::eType", "SECONDARY_WEAPON", &v) == DK2ML_OK) g_slotSecondary = (int)v;
        if (api->GetEnumValue("Human_Server::eMoveFlags", "MOVEFLAG_CROUCHED", &v) == DK2ML_OK) g_crouchFlag = (uint32_t)v;
        if (api->GetEnumValue("eHumanType", "HUMAN_BADGUY", &v) == DK2ML_OK) g_badguy = (int)v;
        o_moveFlags = api->GetFieldOffset("Human_Server", "m_moveFlags");
        o_inv = api->GetFieldOffset("Human_Server", "m_inventory");
        int32_t ie = api->GetFieldOffset("Inventory_Server", "m_equipment");
        o_inv = o_inv >= 0 && ie >= 0 ? o_inv + ie : -1;
        o_equipped = api->GetFieldOffset("Human_Server", "m_pEquippedItem");
        {   /* revive_unlock */
            int64_t a, b, c;
            if (api->GetEnumValue("Human_Server::eMoveFlags", "MOVEFLAG_STAND", &a) == DK2ML_OK && api->GetEnumValue("Human_Server::eMoveFlags", "MOVEFLAG_LOCK_VIEW_DIR", &b) == DK2ML_OK &&
                api->GetEnumValue("Human_Server::eMoveFlags", "MOVEFLAG_LOCK_AIM_DIR", &c) == DK2ML_OK) { g_mfStand = (uint32_t)a; g_mfView = (uint32_t)b; g_mfAim = (uint32_t)c; }
            if (api->GetEnumValue("eEquipmentState", "EQUIPMENT_STATE_EQUIPPED", &v) == DK2ML_OK) g_eqReady = (int)v;
            if (api->GetEnumValue("Inventory::eType", "PRIMARY_WEAPON", &v) == DK2ML_OK) g_slotPrimary = (int)v;
            o_lookOwner = api->GetFieldOffset("Human_Server", "m_lookLockOwner");
            o_stunned = api->GetFieldOffset("Human_Server", "m_stunnedUntil"); o_burning = api->GetFieldOffset("Human_Server", "m_burningUntil");   /* 0.29.4 */
            if (o_stunned < 0 || o_burning < 0) api->Log("someone downed while stunned or burning may stay so after a revive (fields not found)");
            int32_t q = api->GetFieldOffset("Human_Server", "m_commandsQueue"), qh = api->GetFieldOffset("StaticQueue<Human_Server::sCommand,32>", "head"),
                    qt = api->GetFieldOffset("StaticQueue<Human_Server::sCommand,32>", "tail");   /* 0.29.3 */
            if (q >= 0 && qh >= 0 && qt >= 0) { o_cmdHead = q + qh; o_cmdTail = q + qt; }
            o_eqState = api->GetFieldOffset("Equipment", "m_state"); o_eqNext = api->GetFieldOffset("Equipment", "m_stateNext");
            o_eqTimer = api->GetFieldOffset("Equipment", "m_stateTimer"); o_eqDur = api->GetFieldOffset("Equipment", "m_stateDuration");
            if (o_moveFlags < 0 || !g_mfStand) api->Log("someone downed in the middle of an order may be stuck after a revive (move flags not found)");
            LOGV("revive: flags 0x%X 0x%X 0x%X, view owner %d, item state %d %d %d %d (ready %d), primary %d", g_mfStand, g_mfView, g_mfAim, o_lookOwner, o_eqState, o_eqNext, o_eqTimer, o_eqDur, g_eqReady, g_slotPrimary);
        }
        o_inView = api->GetFieldOffset("Human_Server", "m_entitiesInView");
        o_surr = api->GetFieldOffset("Human_Server", "m_isSurrendered"); o_arrest = api->GetFieldOffset("Human_Server", "m_isArrested");
        LOGV("dragger: crouch %p (flag 0x%X, moveFlags %d), equip %p/%p cmd %d slot %d (inventory %d, equipped %d), in view %d, badguy %d",
                 (void*)g_cmdCrouch, g_crouchFlag, o_moveFlags, (void*)g_queueCmd, g_procEquip, g_cmdEquip, g_slotSecondary, o_inv, o_equipped, o_inView, g_badguy);
    }
    g_serverPtr = (void**)api->ResolveSymbol("g_pGameServer"); g_commonPtr = (void**)api->ResolveSymbol("g_pGameCommon");
    g_clientPtr = (void**)api->ResolveSymbol("g_pGameClient");
    if (!g_commonPtr) api->Log("g_pGameCommon not found: server calls from the frame tick go through the client"); o_campaign = api->GetFieldOffset("GameServer", "m_isCampaignMap");
    void* td = api->ResolveSymbol("Human_Server::TakeDamage");
    if (!g_serverPtr || o_campaign < 0 || !td || api->CreateSafeHook(td, take_damage_pre, take_damage_post, NULL) != DK2ML_OK || api->EnableHook(td) != DK2ML_OK)
        api->Log("incapacitation stays campaign only (TakeDamage or m_isCampaignMap not found)");
    else api->Log("incapacitation on in every mode (the game's own roll, units.xml chances)");
    {   /* enemies downed and rescued (0.11) */
        int64_t v;
        void* ed = api->ResolveSymbol("Entity_Server::TakeDamage");
        o_minWorld = api->GetFieldOffset("Entity_Common", "m_minWorld"); o_maxWorld = api->GetFieldOffset("Entity_Common", "m_maxWorld");
        o_fog = api->GetFieldOffset("Entity_Server", "m_fogVisibility"); o_eyes = api->GetFieldOffset("Entity_Server", "m_bEyesOnMe");
        if (api->GetEnumValue("eFogOfWarVisibility", "FOG_FULL", &v) == DK2ML_OK) g_fogFull = (int)v;
        g_los = (LosFn)api->ResolveSymbol("GameCommon::HasLineOfSight");
        haul_init();   /* 0.24.1 */
        /* 2026-12-08: under the shared line-of-sight lock wherever it is called from (its raycasts) */
        static LosFn s_losRaw; s_losRaw = g_los;
        if (g_los) g_los = [](const float* e, const float* d, float f, void* t, uint32_t b, bool p) { opfx_fov_acquire(); bool ok = s_losRaw(e, d, f, t, b, p); opfx_fov_release(); return ok; };
        fov_lock_hook(api);   /* first: its pre runs before, and its post after, fov_post below (whose line-of-sight tests it covers too) */
        cg_hook(api);   /* 0.24.8 */
        void* fu = api->ResolveSymbol("FieldOfView_Server::Update");
        bool fogOK = g_eyeSlot && o_fog >= 0 && o_eyes >= 0 && g_los && fu && api->CreateSafeHook(fu, NULL, fov_post, NULL) == DK2ML_OK && api->EnableHook(fu) == DK2ML_OK;   /* 0.25.0: the sight test reads a virtual slot (GetFov, 0x88) */
        if (!fogOK) { api->Log("downed enemies show through the fog (fog %d eyes %d los %p update %p)", o_fog, o_eyes, (void*)g_los, fu); o_fog = -1; }
        else api->Log("downed enemies stay hidden in the fog (FOG_FULL = %d)", g_fogFull);
        if (o_fog >= 0) {   /* 0.24.9: the sight test, in the server's update */
            void* ew = api->ResolveSymbol("?EvaluateWinLoseConditions@GameServer@@AEAAXXZ");
            if (!ew || api->CreateSafeHook(ew, hidden_sight_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(ew) != DK2ML_OK)
                api->Log("downed enemies stay hidden even when seen (the end of the server's update not hooked: %p)", ew);
        }
        if (!ed || api->CreateSafeHook(ed, entity_damage_pre, entity_damage_post, NULL) != DK2ML_OK || api->EnableHook(ed) != DK2ML_OK) api->Log("Entity_Server::TakeDamage not hooked: enemies always die");
        else g_downOK = true;
        g_gotoSet = (GotoSetFn)api->ResolveSymbol("AI::sGoto::SetDestination");
        g_gotoUpdate = (GotoFn)api->ResolveSymbol("AI::sGoto::UpdatePathOrStatus");
        g_gotoStop = (GotoStopFn)api->ResolveSymbol("AI::sGoto::StopMoving");
        o_brain = api->GetFieldOffset("Human_Server", "m_pBrain");
        if (api->GetEnumValue("AI::eBrainType", "EBrain_NPC", &v) == DK2ML_OK) g_brainNPC = (int)v;
        int32_t mv = api->GetFieldOffset("AI::BrainNPC", "m_movement"), ow = api->GetFieldOffset("AI::Brain", "m_pOwner"), bt = api->GetFieldOffset("AI::Brain", "m_eBrainType");
        void* th = api->ResolveSymbol("AI::BrainNPC::Think");
        bool layout = (mv < 0 || mv == BRAIN_MOVEMENT) && (ow < 0 || ow == BRAIN_OWNER) && (bt < 0 || bt == BRAIN_TYPE);
        if (!g_eyeSlot || !g_gotoSet || !g_gotoUpdate || !g_gotoStop || o_brain < 0 || !th || !layout ||   /* 0.25.0: covered / spotted read GetFov's slot */
            api->CreateSafeHook(th, think_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(th) != DK2ML_OK) {
            api->Log("enemy rescue off (goto %p %p %p, brain %d, think %p, layout %d %d %d)", (void*)g_gotoSet, (void*)g_gotoUpdate, (void*)g_gotoStop, o_brain, th, mv, ow, bt);
        }
        else { g_rescueOK = true; api->Log("enemies: downing %s, rescue on (NPC brain type %d)", g_downOK ? "on" : "off", g_brainNPC); }
        g_takeDmg = (TakeDamageFn)api->ResolveSymbol("Human_Server::TakeDamage");   /* 0.27.0: the revive */
        o_dDamage = api->GetFieldOffset("Entity_Common::Damage", "damage"); o_dType = api->GetFieldOffset("Entity_Common::Damage", "type");
        o_dIgnoreArmor = api->GetFieldOffset("Entity_Common::Damage", "ignoreArmor"); o_dHitPos = api->GetFieldOffset("Entity_Common::Damage", "hitPos");
        api->Log(revive_ok() ? "enemies: a rescuer revives the body once it's safe (health %.0f; OVERPRESSURE Medical treats them instead when loaded)"
                             : "enemies: no revive (TakeDamage or the damage fields not found)", REVIVE_HP);
    }
    {   /* the mission freeze guard */
        int64_t v;
        if (api->GetEnumValue("eClientCommand", "CCMD_CONNECT", &v) == DK2ML_OK) g_ccmdConnect = (int)v;
        void* oc = api->ResolveSymbol("GameServer::Net_OnClientCommand");
        if (!oc || api->CreateSafeHook(oc, client_cmd_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(oc) != DK2ML_OK) api->Log("freeze guard off (Net_OnClientCommand not hooked)");
        else api->Log("freeze guard on (CCMD_CONNECT = %d)", g_ccmdConnect);
    }    void* det = api->ResolveSymbol("Projectile_Server::Detonate");
    if (!det || api->CreateSafeHook(det, detonate_pre, NULL, NULL) != DK2ML_OK || api->EnableHook(det) != DK2ML_OK)
        api->Log("Detonate not hooked: a medbag must land where a dragged body was grabbed");
    {   /* 0.26.1: the medkit out of the loadouts with OVERPRESSURE Medical */
        void* gb = api->ResolveSymbol("ObjectLibrary::GetEquipmentBindings");
        if (!gb || api->CreateSafeHook(gb, bindings_pre, bindings_post, NULL) != DK2ML_OK || api->EnableHook(gb) != DK2ML_OK)
            api->Log("GetEquipmentBindings not hooked: the OVERPRESSURE Medkit stays in the loadouts with OVERPRESSURE Medical too");
    }
    fog_init();
    smear_init();
    proj_filter_init();
    in_hand_init(); kit_init(); path_init();
    api->Subscribe(DK2ML_EVENT_FRAME, on_frame, NULL);
    api->Subscribe(DK2ML_EVENT_MAP_LOADED, on_map, NULL);
    if (api->PublishInterface("liller.overpressure.drag.trail", 2, &g_trailIface) != DK2ML_OK) api->Log("blood trail: interface not published");
    if (api->PublishInterface(OPFX_DEBUG_DRAG, 1, &g_debugPage) != DK2ML_OK) api->Log("debug switches: interface not published");
    if (api->PublishInterface("liller.overpressure.drag.grip", 1, &g_gripIface) != DK2ML_OK) api->Log("drag grip: interface not published");
    if (api->PublishInterface("liller.overpressure.drag.ragdoll", 1, &g_ragIface) != DK2ML_OK) api->Log("drag ragdoll: interface not published");
    if (api->PublishInterface("liller.overpressure.drag.rescue", 1, &g_rescueIface) != DK2ML_OK) api->Log("drag rescue: interface not published");
    g_ragOn = rag_init(api, place_client, rag_settled);
    hand_init(api);   /* 0.20 */
    /* 0.29.0: drags in replays */
    if (api->structSize > offsetof(DK2ML_API, AddReplayData) && api->AddReplayData && g_clientPtr && api->GetFieldOffset("GameCommon", "m_gameTime") >= 0) {
        DK2ML_ReplayData rd = {}; rd.structSize = sizeof rd; rd.key = "liller.overpressure.drag"; rd.save = rp_save; rd.load = rp_load;
        if (api->AddReplayData(&rd) != DK2ML_OK) api->Log("replays: drags not kept (replay data refused)");
    } else api->Log("replays: drags not kept (no replay data in this loader, or no game clock)");
    menu_init();
    settings_menu();
    api->Log("ragdoll drag %s", g_ragOn ? "on" : "off (plain drag)");
    api->Log("ready: the ring menu's Drag and Drop move incapacitated operators (grab range %.1f m)", GRAB_RANGE);   /* 0.25.0 (code check 14) */
    return 0;
}
