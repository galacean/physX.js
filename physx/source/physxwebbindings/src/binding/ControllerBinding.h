
#pragma once

#include <cmath>
#include <emscripten.h>
#include <emscripten/bind.h>

#include "../BindingHelper.h"
#include "../SimulationFilterShader.h"
#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

inline PxShape *getControllerShape(const PxController &ctrl) {
    PxRigidDynamic *actor = ctrl.getActor();
    PxShape *shape = nullptr;
    if (actor) {
        actor->getShapes(&shape, 1);
    }
    return shape;
}

inline bool isSolidControllerShape(const PxShape *shape) {
    return shape && (shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE);
}

struct ControllerLayerFilter : PxQueryFilterCallback, PxControllerFilterCallback {
    const PxScene &scene;
    const PxFilterData controllerData;

    ControllerLayerFilter(const PxScene &owner, PxFilterData data) : scene(owner), controllerData(data) {}

    PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *shape,
                                   const PxRigidActor *, PxHitFlags &) override {
        return accepts(shape) ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &) override {
        return PxQueryHitType::eNONE;
    }

    bool filter(const PxController &, const PxController &target) override {
        return accepts(getControllerShape(target));
    }

private:
    bool accepts(const PxShape *shape) const {
        return isSolidControllerShape(shape) &&
               physx::shouldCollide(scene, controllerData, shape->getSimulationFilterData());
    }
};

inline PxU32 moveController(PxController &controller, const PxVec3 &disp, PxF32 minDist, PxF32 elapsedTime) {
    if (!disp.isFinite() || !PxIsFinite(minDist) || minDist < 0.0f ||
        !PxIsFinite(elapsedTime) || elapsedTime < 0.0f) return 0;

    const PxShape *shape = getControllerShape(controller);
    ControllerLayerFilter filter(*controller.getScene(), shape ? shape->getSimulationFilterData() : PxFilterData());
    return controller.move(disp, minDist, elapsedTime, PxControllerFilters(nullptr, &filter, &filter));
}

class ControllerPlatformBehavior final : public PxControllerBehaviorCallback {
public:
    PxControllerBehaviorFlags getBehaviorFlags(const PxShape &, const PxActor &) override {
        return PxControllerBehaviorFlag::eCCT_CAN_RIDE_ON_OBJECT;
    }

    PxControllerBehaviorFlags getBehaviorFlags(const PxController &) override {
        return {};
    }

    PxControllerBehaviorFlags getBehaviorFlags(const PxObstacle &) override {
        return PxControllerBehaviorFlag::eCCT_CAN_RIDE_ON_OBJECT;
    }
};

EMSCRIPTEN_BINDINGS(physx_controller) {

    enum_<PxCapsuleClimbingMode::Enum>("PxCapsuleClimbingMode")
            .value("eCONSTRAINED", PxCapsuleClimbingMode::eCONSTRAINED);

    class_<PxControllerManager>("PxControllerManager")
            // .function("purgeControllers", &PxControllerManager::purgeControllers)                              // ✅
            .function("createController", optional_override([](PxControllerManager &manager, PxControllerDesc &desc) {
                          static ControllerPlatformBehavior platformBehavior;
                          desc.behaviorCallback = &platformBehavior;
                          return manager.createController(desc);
                      }), allow_raw_pointers())  // ✅
            .function("release", &PxControllerManager::release);  // ✅
            // .function("setTessellation", &PxControllerManager::setTessellation)                                // ✅
    /** PhysXCharacterControllerDesc ✅ */
    class_<PxControllerDesc>("PxControllerDesc")
            // .function("isValid", &PxControllerDesc::isValid)
            // .function("getType", &PxControllerDesc::getType)                          // ✅
            .property("position", &PxControllerDesc::position)                        // ✅
            .property("upDirection", &PxControllerDesc::upDirection)                  // ✅
            .property("slopeLimit", &PxControllerDesc::slopeLimit)                    // ✅
            .property("contactOffset", &PxControllerDesc::contactOffset)              // ✅
            .property("stepOffset", &PxControllerDesc::stepOffset)                    // ✅
            .function("setNonWalkableMode", optional_override([](PxControllerDesc &desc, int mode) {
                          desc.nonWalkableMode = PxControllerNonWalkableMode::Enum(mode);
                      }))  // ✅
            .function("setMaterial", optional_override([](PxControllerDesc &desc, PxMaterial *material) {
                          desc.material = material;
                      }),
                      allow_raw_pointers());
    /** PhysXCapsuleCharacterControllerDesc ✅ */
    class_<PxCapsuleControllerDesc, base<PxControllerDesc>>("PxCapsuleControllerDesc")
            .constructor<>()
            // .function("isValid", &PxCapsuleControllerDesc::isValid)
            // .function("setToDefault", &PxCapsuleControllerDesc::setToDefault)   // ✅
            .property("radius", &PxCapsuleControllerDesc::radius)               // ✅
            .property("height", &PxCapsuleControllerDesc::height)               // ✅
            .property("climbingMode", &PxCapsuleControllerDesc::climbingMode);  // ✅

    /** PhysXCharacterController ✅ */
    class_<PxController>("PxController")
            .function("release", &PxController::release)
            // .function("isSetControllerCollisionFlag",
            //           optional_override([](PxController &controller, PxControllerCollisionFlags &flags, int flag) {
            //               return flags.isSet(PxControllerCollisionFlag::Enum(flag));
            //           }))  // ✅
            .function("move", optional_override([](PxController &controller, PxReal x, PxReal y, PxReal z,
                                                   PxReal minDist, PxReal elapsedTime) {
                          static double result[4];
                          result[0] = moveController(controller, PxVec3(x, y, z), minDist, elapsedTime);
                          const PxExtendedVec3 &position = controller.getPosition();
                          result[1] = position.x;
                          result[2] = position.y;
                          result[3] = position.z;
                          return reinterpret_cast<uintptr_t>(result);
                      }))
            .function("setPosition", optional_override([](PxController &controller, const PxExtendedVec3 &pos) {
                          if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z)) {
                              return false;
                          }
                          return controller.setPosition(pos);
                      }))                                         // ✅
            .function("getPosition", &PxController::getPosition)  // ✅
            .function("setStepOffset", optional_override([](PxController &controller, PxF32 offset) {
                          if (PxIsFinite(offset) && offset >= 0.0f) {
                              controller.setStepOffset(offset);
                          }
                      }))  // ✅
            .function("setNonWalkableMode", optional_override([](PxController &controller, int mode) {
                          return controller.setNonWalkableMode(PxControllerNonWalkableMode::Enum(mode));
                      }))  // ✅
            .function("setContactOffset", optional_override([](PxController &controller, PxF32 offset) {
                          if (PxIsFinite(offset) && offset > 0.0f) {
                              controller.setContactOffset(offset);
                          }
                      }))  // ✅
            .function("setMaterial", optional_override([](PxController &ctrl, PxMaterial &material) {
                          if (PxShape *shape = getControllerShape(ctrl)) {
                              PxMaterial *materialPtr = &material;
                              shape->setMaterials(&materialPtr, 1);
                          }
                      }))
            .function("setUpDirection", optional_override([](PxController &controller, const PxVec3 &up) {
                          if (up.isFinite() && up.magnitudeSquared() > 0.0f) {
                              controller.setUpDirection(up.getNormalized());
                          }
                      }))  // ✅
            .function("setSlopeLimit", optional_override([](PxController &controller, PxF32 slopeLimit) {
                          if (PxIsFinite(slopeLimit) && slopeLimit >= 0.0f) {
                              controller.setSlopeLimit(slopeLimit);
                          }
                      }))  // ✅
            // .function("invalidateCache", &PxController::invalidateCache)    // ✅
            /** PxCapsuleController ✅ */
            .function("setRadius", optional_override([](PxController &ctrl, PxF32 radius) {
                          if (PxIsFinite(radius) && radius > 0.0f) {
                              static_cast<PxCapsuleController *>(&ctrl)->setRadius(radius);
                          }
                      }))  // ✅
            .function("setHeight", optional_override([](PxController &ctrl, PxF32 height) {
                          if (PxIsFinite(height) && height > 0.0f) {
                              static_cast<PxCapsuleController *>(&ctrl)->setHeight(height);
                          }
                      }))  // ✅
            .function("setUUID", optional_override([](PxController &ctrl, uint32_t uuid) {
                          if (PxShape *shape = getControllerShape(ctrl)) {
                              setUUID(*shape, uuid);
                          }
                      }))  // ✅
            .function("getActor", &PxController::getActor, allow_raw_pointers());  // ✅
}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxController>(PxController *) { /* do nothing */
}

template <>
void raw_destructor<PxCapsuleController>(PxCapsuleController *) { /* do nothing */
}

template <>
void raw_destructor<PxControllerDesc>(PxControllerDesc *) { /* do nothing */
}

template <>
void raw_destructor<PxControllerManager>(PxControllerManager *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
