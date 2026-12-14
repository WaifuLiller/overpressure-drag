// Ragdoll for dragged bodies (overpressure_drag): the physics in rd/ (from Euphoria Ragdolls, MIT, see rd/LICENSE) driven by a
// hand on the chest. Client side only: it writes the bone matrices of the bodies it holds and moves their client entity
// to the pelvis so selection, range checks and fog follow the body.
#pragma once
#include "../dk2ml_sdk/dk2ml.h"

// place one client human at x, z facing fwd (flat, unit); provided by overpressure_drag.cpp
typedef void (*RagPlaceFn)(void* clientHuman, float x, float z, const float* fwd);

// Tuning, owned by overpressure_drag.cpp (menu + settings.ini); read every frame.
struct RagSettings {
    float holdHeight = 0.55f;  // m: the hand above the floor
    float holdReach = 0.55f;   // m: the hand in front of the dragger
    float firmness = 5.0f;     // 1 (loose) .. 10 (rigid): the hand's grip
    bool unsnag = true;        // a body caught on a wall drops its wall contacts for a moment
    bool followPath = true;    // the hand follows the dragger's path (round corners), not a straight line to them
    bool limbsThroughWalls = true; // while held, arms and legs touch the floor only (they catch in tight spots)
    bool doors = true;         // 0.16.0: doors (overpressure_doors, through the shared physics world) are obstacles; the limbs are shared
};
extern RagSettings g_rag;

// settled: a released body came to rest at x, z (pelvis) facing fwd: the server copy can be moved there now
bool rag_init(const DK2ML_API* api, RagPlaceFn place, RagPlaceFn settled); // false: off, the plain drag is used
// Start (or take up again) the ragdoll of this incapacitated client human and hold it. False: no ragdoll.
bool rag_grab(void* clientHuman);
// Each frame while held: where the dragger is (world x, z), so the hand stays just in front of them, and the point
// holdReach back along the dragger's path (x, z), or null: the hand goes there (round corners).
void rag_hold(void* clientHuman, float draggerX, float draggerZ, const float* anchor);
void rag_release(void* clientHuman);           // let go: it settles and stays where it lies
bool rag_pelvis(void* clientHuman, float* xz); // where the body is (false: not a ragdoll)
bool rag_torso(void* clientHuman, float* xz);  // where the body's middle is as drawn (any ragdoll, ours or Euphoria's)
bool rag_grip(void* clientHuman, float* xyz);  // 0.15.0: where the hand holds it, world x y z (ragdoll hold point, else the neck)
void rag_reset(void);                          // mission (re)start
void rag_frame(void);                          // each frame: steps the bodies the game didn't animate (hidden in the fog)
// Drag 0.29.0 (replays). The 12 segments' poses as 7 floats each: centre of mass x y z, rotation x y z w (world).
#define RAG_SEGS 12
int rag_bodies(void** humans, int max);          // the client humans with a (live) ragdoll now
bool rag_pose(void* clientHuman, float* seg84, bool* asleep); // its pose now; asleep: let go and at rest. False: none
// A replay: show this incapacitated client human in a recorded pose (its replay ragdoll made on first use, no physics);
// age: s since that ragdoll started in the mission (the blend from the game's pose). False: can't (or a live ragdoll).
bool rag_play(void* clientHuman, const float* seg84, float age);
void rag_unplay(void* clientHuman);             // a replay's body goes back to the game's own pose
