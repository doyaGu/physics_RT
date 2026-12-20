#define PHYSICS_RT_STATE_BUILD
#include "PhysicsSnapshot.h"
#include "CKIpionManager.h"
#include "CKRuntimeSnapshot.h"
#include "PhysicsStateClock.h"
#include "ivp_core.hxx"
#include "ivp_environment.hxx"
#include <cmath>
#include <cstring>

extern int ivp_srand_read();

namespace {
// IVP's solver contains intrusive links, contact caches and scheduled events.
// Rebuild these by driving only the solver from a deterministic scene baseline.
// CK scripts, manager callbacks and the contact output queue are never stepped.
constexpr int MaxSteps = 36000;
constexpr int MaxChanges = 131072;

struct Step {
    float smoothed, delta, factor;
    int seed, check;
    CKDWORD result;
    int changes;
    float gravity[3];
};

struct Change {
    int body;
    float speed[3], rotation[3];
};

struct Digest {
    CKDWORD value = 1;
    template<class T> void Add(T v) {
        value = CKComputeDataCRC(reinterpret_cast<const char *>(&v), sizeof(v), value);
    }
    void Quaternion(const IVP_U_Quat &q) {
        Add(q.x); Add(q.y); Add(q.z); Add(q.w);
    }
};

struct Archive {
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

struct SeedScope {
    int previous = ivp_srand_read();
    explicit SeedScope(int seed) { ivp_srand(seed); }
    ~SeedScope() { ivp_srand(previous); }
};
}

struct PhysicsTimeline {
    XArray<Step> steps;
    XArray<Change> changes;
    XArray<CK_ID> bodies;
    CKDWORD baseline = 0;
    int seed = 1;
    bool valid = true;

    PhysicsObject *Body(CKIpionManager *manager, int index) const {
        auto it = manager->m_PhysicsObjects.Find(bodies[index]);
        return it == manager->m_PhysicsObjects.End() ? nullptr : &*it;
    }

    bool Stable(CKIpionManager *manager) const {
        if (!valid || manager->m_ResetRequested || manager->m_CallbackProcessingDepth ||
            manager->m_PreSimulateCallbacks->m_HasCallbacks || manager->m_PostSimulateCallbacks->m_HasCallbacks ||
            bodies.Size() != manager->GetPhysicsObjectCount()) return false;
        for (int i = 0; i < bodies.Size(); ++i) {
            auto *body = Body(manager, i);
            if (!body || !body->m_RealObject) return false;
        }
        return true;
    }

    CKDWORD Fingerprint(CKIpionManager *manager) const {
        Digest digest;
        digest.Add(manager->GetSimulationTime().get_time());
        digest.Add(manager->GetSimulationTimeStep());
        digest.Add(IVP_Environment_External_Clock::Read(manager->GetEnvironment()));
        const auto *gravity = manager->GetEnvironment()->get_gravity();
        for (int j = 0; j < 3; ++j) digest.Add(gravity->k[j]);
        for (int i = 0; i < bodies.Size(); ++i) {
            auto *body = Body(manager, i);
            auto *core = body->m_RealObject->get_core();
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

    bool Contacts(CKIpionManager *manager, Archive &ar, bool apply) {
        auto *contacts = manager->m_ContactManager;
        if (apply) while (contacts->GetRecordCount()) contacts->RemoveRecord(contacts->GetRecordCount()-1);
        for (int i = 0; i < bodies.Size(); ++i) {
            auto *contact = Body(manager, i)->m_ContactData;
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
                auto &output = contact->m_GroupOutputs[j];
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
        if (count < 0 || count > MaxChanges) return false;
        for (int i = 0; i < count; ++i) {
            auto *record = ar.out ? contacts->GetRecord(i) : nullptr;
            int body = -1;
            if (record) {
                auto *owner = static_cast<CK3dEntity *>(record->m_PhysicsObject->m_RealObject->client_data);
                if (owner) body = bodies.GetPosition(owner->GetID());
            }
            body = ar.Transfer(body);
            int group = ar.Transfer(record ? record->m_Index : 0);
            double time = ar.Transfer(record ? double(record->m_Time.get_time()) : 0.);
            if (!ar.valid || body < 0 || body >= bodies.Size() || !std::isfinite(time)) return false;
            auto *po = Body(manager, body);
            if (!po->m_ContactData || group < 0 || group >= po->m_ContactData->m_GroupOutputCount) return false;
            if (apply) contacts->AddRecord(po, group, IVP_Time(time));
        }
        return ar.valid;
    }

    bool Transfer(CKIpionManager *manager, Archive &ar, bool apply) {
        if (!Stable(manager) || (!ar.out && steps.Size())) return false;
        if (ar.Transfer(baseline) != baseline || ar.Transfer(bodies.Size()) != bodies.Size()) return false;
        int length = ar.Transfer(steps.Size());
        if (!ar.valid || length < 0 || length > MaxSteps) return false;
        CKDWORD expected = length && ar.out ? steps[length-1].result : baseline;
        if (Fingerprint(manager) != expected) return false;
        int cursor = 0;
        for (int i = 0; i < length; ++i) {
            Step step = ar.Transfer(ar.out ? steps[i] : Step{});
            if (!ar.valid || !(step.delta >= 0 && step.delta <= 1) || !std::isfinite(step.smoothed) ||
                !std::isfinite(step.factor) || step.changes < 0 || step.changes > bodies.Size() ||
                step.changes > MaxChanges - cursor) return false;
            for (float component : step.gravity)
                if (!std::isfinite(component)) return false;
            for (int j = 0; j < step.changes; ++j, ++cursor) {
                Change change = ar.Transfer(ar.out ? changes[cursor] : Change{});
                if (!ar.valid || change.body < 0 || change.body >= bodies.Size()) return false;
                for (int k = 0; k < 3; ++k)
                    if (!std::isfinite(change.speed[k]) || !std::isfinite(change.rotation[k])) return false;
                if (apply) {
                    auto *core = Body(manager, change.body)->m_RealObject->get_core();
                    core->speed_change.set(change.speed[0], change.speed[1], change.speed[2]);
                    core->rot_speed_change.set(change.rotation[0], change.rotation[1], change.rotation[2]);
                    changes.PushBack(change);
                }
            }
            if (apply) {
                if (IVP_Environment_External_Clock::Read(manager->GetEnvironment()) != step.check) return false;
                SeedScope local(step.seed);
                VxVector gravity;
                manager->GetGravity(gravity);
                if (gravity.x != step.gravity[0] || gravity.y != step.gravity[1] || gravity.z != step.gravity[2])
                    manager->SetGravity(VxVector(step.gravity[0], step.gravity[1], step.gravity[2]));
                manager->GetEnvironment()->simulate_dtime(step.delta);
                if (!Stable(manager) || Fingerprint(manager) != step.result) return false;
                steps.PushBack(step);
            }
        }
        int nextSeed = ar.Transfer(seed);
        float smoothed = ar.Transfer(manager->m_DeltaTime);
        float delta = ar.Transfer(manager->m_PhysicsDeltaTime);
        float factor = ar.Transfer(manager->m_PhysicsTimeFactor);
        if (!std::isfinite(smoothed) || !std::isfinite(delta) || !std::isfinite(factor)) return false;
        if (!Contacts(manager, ar, apply)) return false;
        if (apply) {
            seed = nextSeed;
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
    auto &timeline = *manager->m_Timeline;
    SeedScope local(timeline.seed);
    timeline.valid = timeline.Stable(manager) && timeline.steps.Size() < MaxSteps;
    VxVector gravity;
    manager->GetGravity(gravity);
    Step step = {manager->m_DeltaTime, manager->m_PhysicsDeltaTime, manager->m_PhysicsTimeFactor,
                 timeline.seed, IVP_Environment_External_Clock::Read(manager->GetEnvironment()), 0, 0,
                 {gravity.x, gravity.y, gravity.z}};
    for (int i = 0; timeline.valid && i < timeline.bodies.Size(); ++i) {
        auto *core = timeline.Body(manager, i)->m_RealObject->get_core();
        Change change = {};
        change.body = i;
        bool changed = false;
        for (int k = 0; k < 3; ++k) {
            change.speed[k] = core->speed_change.k[k];
            change.rotation[k] = core->rot_speed_change.k[k];
            if (change.speed[k] || change.rotation[k]) changed = true;
        }
        if (changed) {
            if (timeline.changes.Size() >= MaxChanges) {
                timeline.valid = false;
                break;
            }
            timeline.changes.PushBack(change);
            ++step.changes;
        }
    }
    manager->GetEnvironment()->simulate_dtime(step.delta);
    timeline.seed = ivp_srand_read();
    if (timeline.Stable(manager)) {
        step.result = timeline.Fingerprint(manager);
        timeline.steps.PushBack(step);
    } else timeline.valid = false;
}

void EndPhysicsTimeline(CKIpionManager *manager) {
    delete manager->m_Timeline;
    manager->m_Timeline = nullptr;
}

namespace {
bool Capture(void *state, XArray<CKBYTE> &data) {
    auto *manager = static_cast<CKIpionManager *>(state);
    Archive ar{&data, nullptr, 8 * 1024 * 1024};
    return manager->m_Timeline && manager->m_Timeline->Transfer(manager, ar, false);
}

bool Read(void *state, const CKBYTE *bytes, int size, bool apply) {
    auto *manager = static_cast<CKIpionManager *>(state);
    Archive ar{nullptr, bytes, size};
    return manager->m_Timeline && manager->m_Timeline->Transfer(manager, ar, apply);
}

bool OwnsHandle(void *, CKParameter *parameter) {
    CKBehavior *owner = CKBehavior::Cast(parameter->GetOwner());
    if (!owner || !CKIpionManager::IsPhysicsHandleBehavior(owner->GetPrototypeGuid())) return false;
    for (int i = 0; i < owner->GetLocalParameterCount(); ++i)
        if (owner->GetLocalParameter(i) == parameter)
            return parameter->GetName() && !strcmp(parameter->GetName(), "IVP_Handle");
    return false;
}
}

extern "C" PHYSICS_RT_STATE_API int PHYSICS_RT_CALL PhysicsRT_BeginSnapshot(
        void *opaque, CKSnapshotSection *section) {
    auto *manager = static_cast<CKIpionManager *>(opaque);
    if (!manager || !section || !manager->GetEnvironment() || manager->m_Timeline) return 0;
    auto *timeline = new PhysicsTimeline;
    auto &table = manager->m_PhysicsObjects;
    for (auto it = table.Begin(); it != table.End(); ++it) timeline->bodies.PushBack(it.GetKey());
    if (!timeline->Stable(manager)) {
        delete timeline;
        return 0;
    }
    timeline->baseline = timeline->Fingerprint(manager);
    timeline->seed = ivp_srand_read();
    manager->m_Timeline = timeline;
    *section = {TT_PHYSICS_MANAGER_GUID, 2, manager, Capture,
        [](void *s, const CKBYTE *b, int n) { return Read(s, b, n, false); },
        [](void *s, const CKBYTE *b, int n) { return Read(s, b, n, true); }, OwnsHandle};
    return 1;
}
