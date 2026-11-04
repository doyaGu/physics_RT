#ifndef PHYSICS_RT_PHYSICSSTATE_H
#define PHYSICS_RT_PHYSICSSTATE_H

// Versioned physics state access. Manager and entity pointers are opaque handles.
struct PhysicsRTStateApi
{
    unsigned int size;
    unsigned int version;
    void (__cdecl *reset_time)(void *manager, float delta_ms);
    void (__cdecl *read_baseline)(void *manager, float *factor, short *movement_check, int *seed);
    void (__cdecl *restore_baseline)(void *manager, float factor, short movement_check, int seed);
    void (__cdecl *set_time_factor)(void *manager, float factor);
    int (__cdecl *read_velocity)(void *manager, void *entity, float *linear, float *angular);
    int (__cdecl *is_sleeping)(void *manager, void *entity);
    void (__cdecl *set_seed)(int seed);
    int (__cdecl *read_seed)();
    float (__cdecl *random)();
};

typedef const PhysicsRTStateApi *(__cdecl *PhysicsRTGetStateApi)(unsigned int version);

#endif // PHYSICS_RT_PHYSICSSTATE_H
