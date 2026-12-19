#pragma once

#include "PhysicsState.h"

class CKIpionManager;
struct CKSnapshotSection;

// Call once after the application has constructed its initial physical world.
// The section remains valid until that world is destroyed. Rebuild the same
// initial world and bind a fresh section before loading a checkpoint.
extern "C" PHYSICS_RT_STATE_API int PHYSICS_RT_CALL PhysicsRT_BeginSnapshot(
    void *manager, CKSnapshotSection *section);

void AdvancePhysicsTimeline(CKIpionManager *manager);
void EndPhysicsTimeline(CKIpionManager *manager);
