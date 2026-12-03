
#pragma once

#include <cmath>
#include <cstdint>
#include <emscripten.h>
#include <emscripten/bind.h>

#include "../BindingHelper.h"
#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

inline bool sanitizeNonNegativeMaxF32(PxReal &value) {
    if (std::isnan(value)) {
        return false;
    }
    if (value < 0.0f) {
        value = 0.0f;
    } else if (value > PX_MAX_F32) {
        value = PX_MAX_F32;
    }
    return true;
}

EMSCRIPTEN_BINDINGS(physx_joint) {
    /* PhysXJoint ✅ */
    class_<PxJoint>("PxJoint")
            .function("setActors", &PxJoint::setActors, allow_raw_pointers())
            .function("setLocalPose",
                      optional_override([](PxJoint &joint, PxU32 actorIndex, const PxVec3 &position, const PxQuat &rotation) {
                          if (!position.isFinite() || !rotation.isSane()) {
                              return;
                          }
                          joint.setLocalPose(PxJointActorIndex::Enum(actorIndex), PxTransform(position, rotation));
                      }))  // ✅
            .function("setBreakForce", optional_override([](PxJoint &joint, PxReal force, PxReal torque) {
                          if (!sanitizeNonNegativeMaxF32(force) || !sanitizeNonNegativeMaxF32(torque)) {
                              return;
                          }
                          joint.setBreakForce(force, torque);
                      }))  // ✅
            .function("setBreakEventId", optional_override([](PxJoint &joint, PxU32 id) {
                          joint.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(id));
                      }))
            .function("isBroken", optional_override([](const PxJoint &joint) {
                          return joint.getConstraintFlags().isSet(PxConstraintFlag::eBROKEN);
                      }))
            .function("setInvMassScale0", optional_override([](PxJoint &joint, PxReal invMassScale) {
                          if (PxIsFinite(invMassScale) && invMassScale >= 0.0f) {
                              joint.setInvMassScale0(invMassScale);
                          }
                      }))  // ✅
            .function("setInvInertiaScale0", optional_override([](PxJoint &joint, PxReal invInertiaScale) {
                          if (PxIsFinite(invInertiaScale) && invInertiaScale >= 0.0f) {
                              joint.setInvInertiaScale0(invInertiaScale);
                          }
                      }))  // ✅
            .function("setInvMassScale1", optional_override([](PxJoint &joint, PxReal invMassScale) {
                          if (PxIsFinite(invMassScale) && invMassScale >= 0.0f) {
                              joint.setInvMassScale1(invMassScale);
                          }
                      }))  // ✅
            .function("setInvInertiaScale1", optional_override([](PxJoint &joint, PxReal invInertiaScale) {
                          if (PxIsFinite(invInertiaScale) && invInertiaScale >= 0.0f) {
                              joint.setInvInertiaScale1(invInertiaScale);
                          }
                      }))  // ✅
            .function("release", &PxJoint::release); // ✅
    /* PhysXFixedJoint ✅ */
    class_<PxFixedJoint, base<PxJoint>>("PxFixedJoint");
            // .function("setProjectionLinearTolerance", &PxFixedJoint::setProjectionLinearTolerance)     // ✅
            // .function("setProjectionAngularTolerance", &PxFixedJoint::setProjectionAngularTolerance);  // ✅
    /* PhysXHingeJoint ✅ */
    class_<PxRevoluteJoint, base<PxJoint>>("PxRevoluteJoint")
            .function("getAngle", &PxRevoluteJoint::getAngle)        // ✅
            .function("getVelocity", &PxRevoluteJoint::getVelocity)  // ✅
            .function("setHardLimit", optional_override([](PxRevoluteJoint &joint, PxReal lowerLimit, PxReal upperLimit,
                                                           PxReal contactDist, PxReal restitution) {
                          PxJointAngularLimitPair limit(lowerLimit, upperLimit, contactDist);
                          limit.restitution = restitution;
                          if (limit.isValid() && limit.lower > -PxTwoPi && limit.upper < PxTwoPi) {
                              joint.setLimit(limit);
                          }
                      }))  // ✅
            .function("setSoftLimit", optional_override([](PxRevoluteJoint &joint, PxReal lowerLimit, PxReal upperLimit,
                                                           PxReal stiffness, PxReal damping) {
                          const PxJointAngularLimitPair limit(lowerLimit, upperLimit, PxSpring(stiffness, damping));
                          if (limit.isValid() && limit.lower > -PxTwoPi && limit.upper < PxTwoPi) {
                              joint.setLimit(limit);
                          }
                      }))  // ✅
            .function("setDriveVelocity",
                      optional_override([](PxRevoluteJoint &joint, PxReal velocity, bool autowake) {
                          if (PxIsFinite(velocity)) {
                              joint.setDriveVelocity(velocity, autowake);
                          }
                      }))  // ✅
            .function("setDriveForceLimit", optional_override([](PxRevoluteJoint &joint, PxReal forceLimit) {
                          if (sanitizeNonNegativeMaxF32(forceLimit)) {
                              joint.setDriveForceLimit(forceLimit);
                          }
                      }))  // ✅
            .function("setDriveGearRatio", optional_override([](PxRevoluteJoint &joint, PxReal gearRatio) {
                          if (PxIsFinite(gearRatio) && gearRatio > 0.0f) {
                              joint.setDriveGearRatio(gearRatio);
                          }
                      }))  // ✅
            .function("setRevoluteJointFlag", optional_override([](PxRevoluteJoint &joint, int flag, bool value) {
                          joint.setRevoluteJointFlag(PxRevoluteJointFlag::Enum(flag), value);
                      }));  // ✅
            // .function("setProjectionLinearTolerance", &PxRevoluteJoint::setProjectionLinearTolerance)     // ✅
            // .function("setProjectionAngularTolerance", &PxRevoluteJoint::setProjectionAngularTolerance);  // ✅
    /* PhysXSpringJoint ✅ */
    class_<PxDistanceJoint, base<PxJoint>>("PxDistanceJoint")
            .function("setMinDistance", optional_override([](PxDistanceJoint &joint, PxReal distance) {
                          if (PxIsFinite(distance)) {
                              joint.setMinDistance(distance);
                          }
                      }))  // ✅
            .function("setMaxDistance", optional_override([](PxDistanceJoint &joint, PxReal distance) {
                          if (PxIsFinite(distance)) {
                              joint.setMaxDistance(distance);
                          }
                      }))  // ✅
            .function("setTolerance", optional_override([](PxDistanceJoint &joint, PxReal tolerance) {
                          if (PxIsFinite(tolerance)) {
                              joint.setTolerance(tolerance);
                          }
                      }))  // ✅
            .function("setStiffness", optional_override([](PxDistanceJoint &joint, PxReal stiffness) {
                          if (PxIsFinite(stiffness)) {
                              joint.setStiffness(stiffness);
                          }
                      }))  // ✅
            .function("setDamping", optional_override([](PxDistanceJoint &joint, PxReal damping) {
                          if (PxIsFinite(damping)) {
                              joint.setDamping(damping);
                          }
                      }))  // ✅
            .function("setDistanceJointFlag", optional_override([](PxDistanceJoint &joint, int flag, bool value) {
                          joint.setDistanceJointFlag(PxDistanceJointFlag::Enum(flag), value);
                      }));  // ✅
    /* PhysXTranslationalJoint ✅ */
    // class_<PxPrismaticJoint, base<PxJoint>>("PxPrismaticJoint")
    //         .function("setHardLimit", optional_override([](PxPrismaticJoint &joint, PxTolerancesScale &scale,
    //                                                        PxReal lowerLimit, PxReal upperLimit, PxReal contactDist) {
    //                       joint.setLimit(PxJointLinearLimitPair(scale, lowerLimit, upperLimit, contactDist));
    //                   }))  // ✅
    //         .function("setSoftLimit", optional_override([](PxPrismaticJoint &joint, PxReal lowerLimit,
    //                                                        PxReal upperLimit, PxReal stiffness, PxReal damping) {
    //                       joint.setLimit(PxJointLinearLimitPair(lowerLimit, upperLimit, PxSpring(stiffness, damping)));
    //                   }));  // ✅
            // .function("setPrismaticJointFlag", optional_override([](PxPrismaticJoint &joint, PxReal flag, bool value) {
            //               joint.setPrismaticJointFlag(PxPrismaticJointFlag::Enum(flag), value);
            //           }))                                                                                  // ✅
            // .function("setProjectionLinearTolerance", &PxPrismaticJoint::setProjectionLinearTolerance)     // ✅
            // .function("setProjectionAngularTolerance", &PxPrismaticJoint::setProjectionAngularTolerance);  // ✅

}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxJoint>(PxJoint *) { /* do nothing */
}
}  // namespace internal
}  // namespace emscripten
