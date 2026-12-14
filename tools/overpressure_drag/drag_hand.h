// OVERPRESSURE Drag 0.20: the dragger's left hand on the body they drag (drag_hand.cpp; moved from OVERPRESSURE Doors)
#pragma once
#include <stdint.h>
struct DK2ML_API;
typedef bool (*HandGripFn)(uint32_t dragger, float* xyz, uint32_t* body);   // false: they drag nobody
bool hand_init(const DK2ML_API* api);       // false: off
void hand_frame(float dt, HandGripFn grip); // each frame, game thread
void hand_post(void* animManager);          // after KHM::CAnimationManager::UpdateTransforms(-1)
bool hand_holding(uint32_t id);             // their hand is on a body now
void hand_reset(void);                      // 0.25.0: a mission starts: nobody's arm is posed
