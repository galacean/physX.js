
#pragma once

#include <cstdint>
#include <emscripten.h>
#include <emscripten/bind.h>

#include "../BindingHelper.h"
#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

static PxReal hingeVelocity(const PxRevoluteJoint &joint) {
    PxRigidActor *actor0, *actor1;
    joint.getActors(actor0, actor1);
    const auto *body0 = actor0 ? actor0->is<PxRigidBody>() : nullptr;
    const auto *body1 = actor1 ? actor1->is<PxRigidBody>() : nullptr;
    const PxVec3 angular0 = body0 ? body0->getAngularVelocity() : PxVec3(PxZero);
    const PxVec3 angular1 = body1 ? body1->getAngularVelocity() : PxVec3(PxZero);
    const PxQuat rotation0 = actor0 ? actor0->getGlobalPose().q : PxQuat(PxIdentity);
    const PxVec3 axis = (rotation0 * joint.getLocalPose(PxJointActorIndex::eACTOR0).q).getBasisVector0();
    const PxReal velocity = (angular1 - angular0).dot(axis);
    return velocity == 0.0f ? 0.0f : velocity;
}

EMSCRIPTEN_BINDINGS(physx_joint) {
    /* PhysXJoint ✅ */
    class_<PxJoint>("PxJoint")
            .function("setLocalPose",
                      optional_override([](PxJoint &joint, PxU32 actorIndex, const PxVec3 &position, const PxQuat &rotation) {
                          if (!position.isFinite() || !rotation.isSane()) {
                              return;
                          }
                          joint.setLocalPose(PxJointActorIndex::Enum(actorIndex), PxTransform(position, rotation));
                      }))  // ✅
            .function("setBreakForce", &PxJoint::setBreakForce)
            .function("setBreakEventId", optional_override([](PxJoint &joint, PxU32 id) {
                          joint.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(id));
                      }))
            .function("isBroken", optional_override([](const PxJoint &joint) {
                          return joint.getConstraintFlags().isSet(PxConstraintFlag::eBROKEN);
                      }))
            .function("setInvMassScale0", &PxJoint::setInvMassScale0)
            .function("setInvInertiaScale0", &PxJoint::setInvInertiaScale0)
            .function("setInvMassScale1", &PxJoint::setInvMassScale1)
            .function("setInvInertiaScale1", &PxJoint::setInvInertiaScale1)
            .function("release", &PxJoint::release); // ✅
    /* PhysXFixedJoint ✅ */
    class_<PxFixedJoint, base<PxJoint>>("PxFixedJoint");
            // .function("setProjectionLinearTolerance", &PxFixedJoint::setProjectionLinearTolerance)     // ✅
            // .function("setProjectionAngularTolerance", &PxFixedJoint::setProjectionAngularTolerance);  // ✅
    /* PhysXHingeJoint ✅ */
    class_<PxRevoluteJoint, base<PxJoint>>("PxRevoluteJoint")
            .function("getAngle", &PxRevoluteJoint::getAngle)        // ✅
            .function("getVelocity", &hingeVelocity)  // ✅
            .function("setHardLimit", optional_override([](PxRevoluteJoint &joint, PxReal lowerLimit, PxReal upperLimit,
                                                           PxReal contactDist) {
                          PxJointAngularLimitPair limit(lowerLimit, upperLimit, contactDist);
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
            .function("setDriveVelocity", &PxRevoluteJoint::setDriveVelocity)
            .function("setDriveForceLimit", &PxRevoluteJoint::setDriveForceLimit)
            .function("setDriveGearRatio", &PxRevoluteJoint::setDriveGearRatio)
            .function("setRevoluteJointFlag", optional_override([](PxRevoluteJoint &joint, int flag, bool value) {
                          joint.setRevoluteJointFlag(PxRevoluteJointFlag::Enum(flag), value);
                      }));  // ✅
            // .function("setProjectionLinearTolerance", &PxRevoluteJoint::setProjectionLinearTolerance)     // ✅
            // .function("setProjectionAngularTolerance", &PxRevoluteJoint::setProjectionAngularTolerance);  // ✅
    /* PhysXSpringJoint ✅ */
    class_<PxDistanceJoint, base<PxJoint>>("PxDistanceJoint")
            .function("setMinDistance", &PxDistanceJoint::setMinDistance)
            .function("setMaxDistance", &PxDistanceJoint::setMaxDistance)
            .function("setTolerance", &PxDistanceJoint::setTolerance)
            .function("setStiffness", &PxDistanceJoint::setStiffness)
            .function("setDamping", &PxDistanceJoint::setDamping)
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
