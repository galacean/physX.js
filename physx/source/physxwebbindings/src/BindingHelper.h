
#pragma once

#include <cmath>
#include <cstdint>

#include "PxPhysicsAPI.h"

inline void setUUID(physx::PxShape& shape, uint32_t uuid) {
    auto data = shape.getSimulationFilterData();
    data.word1 = uuid;
    shape.setSimulationFilterData(data);
}

inline uint32_t getUUID(const physx::PxShape* shape) {
    return shape ? shape->getSimulationFilterData().word1 : 0u;
}

// Match the Engine's quaternion normalization before narrowing the pose to float.
template <bool IdentityFallback = false>
inline physx::PxQuat webRotation(double x, double y, double z, double w) {
    const double length = std::sqrt(x*x + y*y + z*z + w*w);
    if (length > 1e-6) {
        const double inverse = 1.0 / length;
        return physx::PxQuat(x * inverse, y * inverse, z * inverse, w * inverse);
    }
    return IdentityFallback ? physx::PxQuat(physx::PxIdentity) : physx::PxQuat(x, y, z, w);
}
