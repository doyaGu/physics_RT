#include "PhysicsState.h"
#include "PhysicsStateClock.h"
#include "CKIpionManager.h"

#include "ivp_core.hxx"
#include "ivp_environment.hxx"
#include "ivp_time.hxx"

extern int ivp_srand_read();

void IVP_Environment_External_Clock::Reset(IVP_Environment *environment)
{
    environment->get_time_manager()->base_time = IVP_Time(0.0);
    environment->current_time = IVP_Time(0.0);
    environment->time_of_last_psi = IVP_Time(0.0);
    environment->time_of_next_psi = IVP_Time(1.0 / 66.0);
}

short IVP_Environment_External_Clock::Read(IVP_Environment *environment)
{
    return environment->next_movement_check;
}
void IVP_Environment_External_Clock::Write(IVP_Environment *environment, short value)
{
    environment->next_movement_check = value;
}

static void __cdecl ResetTime(void *opaque, float delta_ms)
{
    CKIpionManager *manager = static_cast<CKIpionManager *>(opaque);
    IVP_Environment_External_Clock::Reset(manager->GetEnvironment());
    // Reset the smoothed delta directly; its setter also derives another field.
    manager->m_DeltaTime = delta_ms;
}

static void __cdecl ReadBaseline(void *opaque, float *factor, short *movement_check, int *seed)
{
    CKIpionManager *manager = static_cast<CKIpionManager *>(opaque);
    *factor = manager->m_PhysicsTimeFactor;
    *movement_check = IVP_Environment_External_Clock::Read(manager->GetEnvironment());
    *seed = ivp_srand_read();
}

static void __cdecl RestoreBaseline(void *opaque, float factor, short movement_check, int seed)
{
    CKIpionManager *manager = static_cast<CKIpionManager *>(opaque);
    manager->m_PhysicsTimeFactor = factor;
    IVP_Environment_External_Clock::Write(manager->GetEnvironment(), movement_check);
    ivp_srand(seed);
}

static void __cdecl SetTimeFactor(void *opaque, float factor)
{
    static_cast<CKIpionManager *>(opaque)->m_PhysicsTimeFactor = factor;
}

static int __cdecl ReadVelocity(void *opaque, void *entity, float *linear, float *angular)
{
    PhysicsObject *object =
        static_cast<CKIpionManager *>(opaque)->GetPhysicsObject(static_cast<CK3dEntity *>(entity), FALSE);
    if (!object || !object->GetObject())
        return 0;

    VxVector velocity, rotation;
    object->GetVelocity(linear ? &velocity : NULL, angular ? &rotation : NULL);
    if (linear)
    {
        linear[0] = velocity.x;
        linear[1] = velocity.y;
        linear[2] = velocity.z;
    }
    if (angular)
    {
        angular[0] = rotation.x;
        angular[1] = rotation.y;
        angular[2] = rotation.z;
    }
    return 1;
}

static int __cdecl IsSleeping(void *opaque, void *entity)
{
    PhysicsObject *object =
        static_cast<CKIpionManager *>(opaque)->GetPhysicsObject(static_cast<CK3dEntity *>(entity), FALSE);
    return object && object->GetObject() && object->GetObject()->get_core()->movement_state >= IVP_MT_CALM;
}

extern "C" __declspec(dllexport) const PhysicsRTStateApi *__cdecl PhysicsRT_GetStateApi(unsigned int version)
{
    static const PhysicsRTStateApi api = {sizeof(PhysicsRTStateApi),
                                          1,
                                          ResetTime,
                                          ReadBaseline,
                                          RestoreBaseline,
                                          SetTimeFactor,
                                          ReadVelocity,
                                          IsSleeping,
                                          ivp_srand,
                                          ivp_srand_read,
                                          ivp_rand};
    return version == api.version ? &api : NULL;
}
