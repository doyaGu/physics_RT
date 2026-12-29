#define PHYSICS_RT_STATE_BUILD
#include "PhysicsSnapshot.h"
#include "CKIpionManager.h"
#include "CKRuntimeSnapshot.h"
#include "PhysicsStateClock.h"
#include "ivp_core.hxx"
#include "ivp_environment.hxx"
#include <cmath>
#include <cstring>

// IVP's solver contains intrusive links, contact caches and scheduled events.
// Rebuild these by driving only the solver from a deterministic scene baseline.
// CK scripts, manager callbacks and the contact output queue are never stepped.
constexpr int MaxPhysicsSteps = 36000;
constexpr int MaxVelocityChanges = 131072;

struct PhysicsStep {
    float smoothed, delta, factor;
    int seed, check;
    CKDWORD result;
    int changes;
    float gravity[3];
};

struct PhysicsVelocityChange {
    int body;
    float speed[3], rotation[3];
};

struct PhysicsSnapshotDigest {
    CKDWORD value = 1;
    template<class T> void Add(T v) {
        value = CKComputeDataCRC(reinterpret_cast<const char *>(&v), sizeof(v), value);
    }
    void Quaternion(const IVP_U_Quat &q) {
        Add(q.x); Add(q.y); Add(q.z); Add(q.w);
    }
};

struct PhysicsSnapshotArchive {
    XArray<CKBYTE> *out;
    const CKBYTE *input;
    int remaining;
    bool valid = true;

    template<class T> T Transfer(T value) {
        if (!valid || remaining < int(sizeof(T))) {
            valid = false;
            return T();
        }
        if (out) {
            int start = out->Size();
            out->Expand(sizeof(T));
            memcpy(out->Begin() + start, &value, sizeof(T));
        } else {
            memcpy(&value, input, sizeof(T));
            input += sizeof(T);
        }
        remaining -= sizeof(T);
        return value;
    }
};

struct PhysicsTimeline {
    XArray<PhysicsStep> steps;
    XArray<PhysicsVelocityChange> changes;
    XArray<CK_ID> bodies;
    CKDWORD baseline = 0;
    bool valid = true;

    PhysicsObject *Body(CKIpionManager *manager, int index) const {
        PhysicsObjectTable::Iterator it = manager->m_PhysicsObjects.Find(bodies[index]);
        return it == manager->m_PhysicsObjects.End() ? nullptr : &*it;
    }

    bool Stable(CKIpionManager *manager) const {
        if (!valid || manager->m_ResetRequested || manager->m_CallbackProcessingDepth ||
            manager->m_PreSimulateCallbacks->m_HasCallbacks || manager->m_PostSimulateCallbacks->m_HasCallbacks ||
            bodies.Size() != manager->GetPhysicsObjectCount()) return false;
        for (int i = 0; i < bodies.Size(); ++i) {
            PhysicsObject *body = Body(manager, i);
            if (!body || !body->m_RealObject) return false;
        }
        return true;
    }

    CKDWORD Fingerprint(CKIpionManager *manager) const {
        PhysicsSnapshotDigest digest;
        digest.Add(manager->GetSimulationTime().get_time());
        digest.Add(manager->GetSimulationTimeStep());
        digest.Add(IVP_Environment_External_Clock::Read(manager->GetEnvironment()));
        const IVP_U_Point *gravity = manager->GetEnvironment()->get_gravity();
        for (int j = 0; j < 3; ++j) digest.Add(gravity->k[j]);
        for (int i = 0; i < bodies.Size(); ++i) {
            PhysicsObject *body = Body(manager, i);
            IVP_Core *core = body->m_RealObject->get_core();
            digest.Add(core->get_mass());
            digest.Add(core->upper_limit_radius);
            digest.Add(int(core->movement_state));
            digest.Add(int(core->controllers_of_core.len()));
            digest.Add(body->m_FrictionCount);
            digest.Add(body->m_FrictionTime.get_time());
            digest.Quaternion(core->q_world_f_core_last_psi);
            digest.Quaternion(core->q_world_f_core_next_psi);
            for (int j = 0; j < 3; ++j) {
                digest.Add(core->pos_world_f_core_last_psi.k[j]);
                digest.Add(core->delta_world_f_core_psis.k[j]);
                digest.Add(core->speed.k[j]);
                digest.Add(core->rot_speed.k[j]);
                digest.Add(core->speed_change.k[j]);
                digest.Add(core->rot_speed_change.k[j]);
            }
        }
        return digest.value;
    }

    bool Contacts(CKIpionManager *manager, PhysicsSnapshotArchive &ar, bool apply) {
        PhysicsContactManager *contacts = manager->m_ContactManager;
        if (apply) while (contacts->GetRecordCount()) contacts->RemoveRecord(contacts->GetRecordCount()-1);
        for (int i = 0; i < bodies.Size(); ++i) {
            PhysicsContactData *contact = Body(manager, i)->m_ContactData;
            int groups = contact ? contact->m_GroupOutputCount : -1;
            if (ar.Transfer(groups) != groups) return false;
            if (!contact) continue;
            if (!contact->GetBehavior()) return false;
            float start = ar.Transfer(contact->m_TimeDelayStart);
            float end = ar.Transfer(contact->m_TimeDelayEnd);
            if (!std::isfinite(start) || !std::isfinite(end)) return false;
            if (apply) {
                contact->m_TimeDelayStart = start;
                contact->m_TimeDelayEnd = end;
            }
            for (int j = 0; j < groups; ++j) {
                PhysicsContactData::GroupOutput &output = contact->m_GroupOutputs[j];
                int active = ar.Transfer(int(output.active));
                int number = ar.Transfer(output.number);
                if (!ar.valid || number < 0) return false;
                if (apply) {
                    output.active = active;
                    output.number = number;
                }
            }
        }
        int count = ar.Transfer(contacts->GetRecordCount());
        if (count < 0 || count > MaxVelocityChanges) return false;
        for (int i = 0; i < count; ++i) {
            PhysicsContactRecord *record = ar.out ? contacts->GetRecord(i) : nullptr;
            int body = -1;
            if (record) {
                CK3dEntity *owner = static_cast<CK3dEntity *>(record->m_PhysicsObject->m_RealObject->client_data);
                if (owner) body = bodies.GetPosition(owner->GetID());
            }
            body = ar.Transfer(body);
            int group = ar.Transfer(record ? record->m_Index : 0);
            double time = ar.Transfer(record ? double(record->m_Time.get_time()) : 0.);
            if (!ar.valid || body < 0 || body >= bodies.Size() || !std::isfinite(time)) return false;
            PhysicsObject *po = Body(manager, body);
            if (!po->m_ContactData || group < 0 || group >= po->m_ContactData->m_GroupOutputCount) return false;
            if (apply) contacts->AddRecord(po, group, IVP_Time(time));
        }
        return ar.valid;
    }

    bool Transfer(CKIpionManager *manager, PhysicsSnapshotArchive &ar, bool apply) {
        if (!Stable(manager) || (!ar.out && steps.Size())) return false;
        if (ar.Transfer(baseline) != baseline || ar.Transfer(bodies.Size()) != bodies.Size()) return false;
        int length = ar.Transfer(steps.Size());
        if (!ar.valid || length < 0 || length > MaxPhysicsSteps) return false;
        CKDWORD expected = length && ar.out ? steps[length-1].result : baseline;
        if (Fingerprint(manager) != expected) return false;
        int cursor = 0;
        for (int i = 0; i < length; ++i) {
            PhysicsStep step = ar.Transfer(ar.out ? steps[i] : PhysicsStep{});
            if (!ar.valid || !(step.delta >= 0 && step.delta <= 1) || !std::isfinite(step.smoothed) ||
                !std::isfinite(step.factor) || step.changes < 0 || step.changes > bodies.Size() ||
                step.changes > MaxVelocityChanges - cursor) return false;
            for (int k = 0; k < 3; ++k)
                if (!std::isfinite(step.gravity[k])) return false;
            for (int j = 0; j < step.changes; ++j, ++cursor) {
                PhysicsVelocityChange change = ar.Transfer(ar.out ? changes[cursor] : PhysicsVelocityChange{});
                if (!ar.valid || change.body < 0 || change.body >= bodies.Size()) return false;
                for (int k = 0; k < 3; ++k)
                    if (!std::isfinite(change.speed[k]) || !std::isfinite(change.rotation[k])) return false;
                if (apply) {
                    IVP_Core *core = Body(manager, change.body)->m_RealObject->get_core();
                    core->speed_change.set(change.speed[0], change.speed[1], change.speed[2]);
                    core->rot_speed_change.set(change.rotation[0], change.rotation[1], change.rotation[2]);
                    changes.PushBack(change);
                }
            }
            if (apply) {
                if (IVP_Environment_External_Clock::Read(manager->GetEnvironment()) != step.check) return false;
                manager->GetEnvironment()->set_movement_check_seed(step.seed);
                VxVector gravity;
                manager->GetGravity(gravity);
                if (gravity.x != step.gravity[0] || gravity.y != step.gravity[1] || gravity.z != step.gravity[2])
                    manager->SetGravity(VxVector(step.gravity[0], step.gravity[1], step.gravity[2]));
                manager->GetEnvironment()->simulate_dtime(step.delta);
                if (!Stable(manager) || Fingerprint(manager) != step.result) return false;
                steps.PushBack(step);
            }
        }
        int nextSeed = ar.Transfer(manager->GetEnvironment()->get_movement_check_seed());
        float smoothed = ar.Transfer(manager->m_DeltaTime);
        float delta = ar.Transfer(manager->m_PhysicsDeltaTime);
        float factor = ar.Transfer(manager->m_PhysicsTimeFactor);
        if (!std::isfinite(smoothed) || !std::isfinite(delta) || !std::isfinite(factor)) return false;
        if (!Contacts(manager, ar, apply)) return false;
        if (apply) {
            manager->GetEnvironment()->set_movement_check_seed(nextSeed);
            manager->m_DeltaTime = smoothed;
            manager->m_PhysicsDeltaTime = delta;
            manager->m_PhysicsTimeFactor = factor;
            for (int i = 0; i < bodies.Size(); ++i)
                CKIpionManager::UpdateObjectWorldMatrix(Body(manager, i)->m_RealObject);
        }
        return ar.valid && (ar.out || !ar.remaining);
    }
};

void AdvancePhysicsTimeline(CKIpionManager *manager) {
    PhysicsTimeline &timeline = *manager->m_Timeline;
    IVP_Environment *environment = manager->GetEnvironment();
    timeline.valid = timeline.Stable(manager) && timeline.steps.Size() < MaxPhysicsSteps;
    VxVector gravity;
    manager->GetGravity(gravity);
    PhysicsStep step = {manager->m_DeltaTime, manager->m_PhysicsDeltaTime, manager->m_PhysicsTimeFactor,
                 environment->get_movement_check_seed(), IVP_Environment_External_Clock::Read(environment), 0, 0,
                 {gravity.x, gravity.y, gravity.z}};
    for (int i = 0; timeline.valid && i < timeline.bodies.Size(); ++i) {
        IVP_Core *core = timeline.Body(manager, i)->m_RealObject->get_core();
        PhysicsVelocityChange change = {};
        change.body = i;
        bool changed = false;
        for (int k = 0; k < 3; ++k) {
            change.speed[k] = core->speed_change.k[k];
            change.rotation[k] = core->rot_speed_change.k[k];
            if (change.speed[k] || change.rotation[k]) changed = true;
        }
        if (changed) {
            if (timeline.changes.Size() >= MaxVelocityChanges) {
                timeline.valid = false;
                break;
            }
            timeline.changes.PushBack(change);
            ++step.changes;
        }
    }
    environment->simulate_dtime(step.delta);
    if (timeline.Stable(manager)) {
        step.result = timeline.Fingerprint(manager);
        timeline.steps.PushBack(step);
    } else timeline.valid = false;
}

void EndPhysicsTimeline(CKIpionManager *manager) {
    delete manager->m_Timeline;
    manager->m_Timeline = nullptr;
}

static bool CapturePhysics(void *state, XArray<CKBYTE> &data) {
    CKIpionManager *manager = static_cast<CKIpionManager *>(state);
    PhysicsSnapshotArchive ar{&data, nullptr, 8 * 1024 * 1024};
    return manager->m_Timeline && manager->m_Timeline->Transfer(manager, ar, false);
}

static bool ReadPhysics(void *state, const CKBYTE *bytes, int size, bool apply) {
    CKIpionManager *manager = static_cast<CKIpionManager *>(state);
    PhysicsSnapshotArchive ar{nullptr, bytes, size};
    return manager->m_Timeline && manager->m_Timeline->Transfer(manager, ar, apply);
}

static bool ValidatePhysics(void *state, const CKBYTE *bytes, int size) {
    return ReadPhysics(state, bytes, size, false);
}

static bool RestorePhysics(void *state, const CKBYTE *bytes, int size) {
    return ReadPhysics(state, bytes, size, true);
}

static bool OwnsPhysicsHandle(void *, CKParameter *parameter) {
    CKBehavior *owner = CKBehavior::Cast(parameter->GetOwner());
    if (!owner || !CKIpionManager::IsPhysicsHandleBehavior(owner->GetPrototypeGuid())) return false;
    for (int i = 0; i < owner->GetLocalParameterCount(); ++i)
        if (owner->GetLocalParameter(i) == parameter)
            return parameter->GetName() && !strcmp(parameter->GetName(), "IVP_Handle");
    return false;
}

extern "C" PHYSICS_RT_STATE_API int PHYSICS_RT_CALL PhysicsRT_BeginSnapshot(
        void *opaque, CKSnapshotSection *section) {
    CKIpionManager *manager = static_cast<CKIpionManager *>(opaque);
    if (!manager || !section || !manager->GetEnvironment() || manager->m_Timeline) return 0;
    PhysicsTimeline *timeline = new PhysicsTimeline;
    PhysicsObjectTable &table = manager->m_PhysicsObjects;
    for (PhysicsObjectTable::Iterator it = table.Begin(); it != table.End(); ++it)
        timeline->bodies.PushBack(it.GetKey());
    if (!timeline->Stable(manager)) {
        delete timeline;
        return 0;
    }
    timeline->baseline = timeline->Fingerprint(manager);
    manager->m_Timeline = timeline;
    *section = {TT_PHYSICS_MANAGER_GUID, 2, manager, CapturePhysics,
                ValidatePhysics, RestorePhysics, OwnsPhysicsHandle};
    return 1;
}
