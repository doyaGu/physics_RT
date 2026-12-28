#ifndef PHYSICS_RT_HULLPROVIDER_H
#define PHYSICS_RT_HULLPROVIDER_H

#include <vector>

class IVP_Compact_Surface;

// Optional backing store for named mesh surfaces. The manager supplies an
// opaque geometry key. Use exact key equality within one compatible build,
// platform and floating-point configuration. Do not retain the arguments.
class PhysicsHullProvider
{
public:
    virtual ~PhysicsHullProvider() = default;

    // Return NULL on a miss. On a hit, transfer a fresh, trusted IVP surface
    // to the manager. It must be safe to release with ivp_free_aligned.
    virtual IVP_Compact_Surface *Load(const std::vector<unsigned char> &key) = 0;

    // The surface remains owned by the manager.
    virtual void Save(const std::vector<unsigned char> &key, const IVP_Compact_Surface *surface) = 0;
};

#endif
