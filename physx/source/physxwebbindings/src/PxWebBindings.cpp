
#include <emscripten.h>
#include <emscripten/bind.h>
#include <memory>

#include "BindingHelper.h"
#include "binding/ActorBinding.h"
#include "binding/ControllerBinding.h"
#include "binding/CookingBinding.h"
#include "binding/JointBinding.h"
#include "binding/MathBinding.h"
#include "binding/PVDBinding.h"
#include "binding/SceneBinding.h"
#include "binding/ShapeBinding.h"
#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

template <auto Create>
static auto createJoint(PxPhysics &physics, PxRigidActor *actor0, const PxVec3 &position0, const PxQuat &rotation0,
                        PxRigidActor *actor1, const PxVec3 &position1, const PxQuat &rotation1)
    -> decltype(Create(physics, actor0, PxTransform(position0, rotation0), actor1, PxTransform(position1, rotation1))) {
    if (!areValidJointActors(actor0, actor1) || !position0.isFinite() || !rotation0.isSane() ||
        !position1.isFinite() || !rotation1.isSane()) {
        return nullptr;
    }
    return Create(physics, actor0, PxTransform(position0, rotation0), actor1, PxTransform(position1, rotation1));
}

static PxPhysics *createPhysics(PxU32 version, PxFoundation &foundation, const PxTolerancesScale &scale,
                                bool trackAllocations, PxPvd *pvd) {
    PxPhysics *physics = PxCreateBasePhysics(version, foundation, scale, trackAllocations, pvd);
    if (physics && physics->getNbScenes() == 0) PxRegisterHeightFields(*physics);
    return physics;
}

class PhysicsRuntime {
public:
    static PhysicsRuntime *create() {
        auto runtime = std::make_unique<PhysicsRuntime>();
        runtime->foundation = PxCreateFoundation(PX_PHYSICS_VERSION, runtime->allocator, runtime->errors);
        if (!runtime->foundation) return nullptr;

        const PxTolerancesScale scale;
        runtime->physics = createPhysics(PX_PHYSICS_VERSION, *runtime->foundation, scale, false, nullptr);
        if (!runtime->physics) return nullptr;
        PxInitExtensions(*runtime->physics, nullptr);

        PxCookingParams params(scale);
        params.meshPreprocessParams = PxMeshPreprocessingFlag::eWELD_VERTICES;
        params.meshWeldTolerance = 0.001f;
#ifdef __wasm_simd128__
        params.midphaseDesc.setToDefault(PxMeshMidPhase::eBVH34);
#endif
        runtime->cooking = PxCreateCooking(PX_PHYSICS_VERSION, *runtime->foundation, params);
        if (!runtime->cooking) return nullptr;
        return runtime.release();
    }

    ~PhysicsRuntime() {
        if (cooking) cooking->release();
        if (physics) {
            PxCloseExtensions();
            physics->release();
        }
        if (foundation) foundation->release();
    }

    PxPhysics *getPhysics() const { return physics; }
    PxCooking *getCooking() const { return cooking; }

private:
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation *foundation = nullptr;
    PxPhysics *physics = nullptr;
    PxCooking *cooking = nullptr;
};

//----------------------------------------------------------------------------------------------------------------------
EMSCRIPTEN_BINDINGS(physx) {
    constant("PX_PHYSICS_VERSION", PX_PHYSICS_VERSION);

    class_<PxPvd>("PxPvd")
#if PX_SUPPORT_PVD
            .function("connect", &PxPvd::connect)
#endif
            ;

    // Global functions
    // These are generally system/scene level initialization
    function("PxCreateFoundation", &PxCreateFoundation, allow_raw_pointers());
    function("PxInitExtensions", &PxInitExtensions, allow_raw_pointers());
    function("PxCloseExtensions", &PxCloseExtensions, allow_raw_pointers());
    function("PxCreatePhysics", &createPhysics, allow_raw_pointers());

    function("createPhysicsRuntime", &PhysicsRuntime::create, return_value_policy::take_ownership());
    class_<PhysicsRuntime>("PhysicsRuntime")
            .function("getPhysics", &PhysicsRuntime::getPhysics, return_value_policy::reference())
            .function("getCooking", &PhysicsRuntime::getCooking, return_value_policy::reference());

    class_<PxAllocatorCallback>("PxAllocatorCallback");
    class_<PxDefaultAllocator, base<PxAllocatorCallback>>("PxDefaultAllocator").constructor<>();
    class_<PxTolerancesScale>("PxTolerancesScale")
            .constructor<>()
            .property("speed", &PxTolerancesScale::speed)
            .property("length", &PxTolerancesScale::length);

    class_<PxFoundation>("PxFoundation").function("release", &PxFoundation::release);

    /** PhysXPhysics ✅ */
    class_<PxPhysics>("PxPhysics")
            .function("release", &PxPhysics::release)
            .function("getTolerancesScale", &PxPhysics::getTolerancesScale)
            .function("createScene", optional_override([](PxPhysics &physics, const PxSceneDesc &desc) {
                          return createSceneWithOwnedDispatcher(physics, desc);
                      }), allow_raw_pointers())
            .function("createShape",
                      select_overload<PxShape *(const PxGeometry &, const PxMaterial &, bool, PxShapeFlags)>(
                              &PxPhysics::createShape),
                      allow_raw_pointers())
            .function("createExclusiveShape", optional_override([](PxPhysics &physics, const PxGeometry &geometry,
                                                                  const PxMaterial &material) {
                return physics.createShape(geometry, material, true,
                                           PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eSCENE_QUERY_SHAPE);
            }), allow_raw_pointers())
            .function("createMaterial", &PxPhysics::createMaterial, allow_raw_pointers())
            .function("createRigidDynamic", optional_override([](PxPhysics &physics, PxReal x, PxReal y, PxReal z,
                      double qx, double qy, double qz, double qw) {
                          const PxQuat rotation = webRotation<true>(qx, qy, qz, qw);
                          return physics.createRigidDynamic(PxTransform(PxVec3(x, y, z), rotation));
                      }), allow_raw_pointers())
            .function("createRigidStatic", optional_override([](PxPhysics &physics, PxReal x, PxReal y, PxReal z,
                      double qx, double qy, double qz, double qw) {
                          const PxQuat rotation = webRotation<true>(qx, qy, qz, qw);
                          return physics.createRigidStatic(PxTransform(PxVec3(x, y, z), rotation));
                      }), allow_raw_pointers())
            .function("createFixedJoint", &createJoint<PxFixedJointCreate>, allow_raw_pointers())
            .function("createRevoluteJoint", &createJoint<PxRevoluteJointCreate>, allow_raw_pointers())
            .function("createDistanceJoint", &createJoint<PxDistanceJointCreate>, allow_raw_pointers())
            .function("createD6Joint", &createJoint<PxD6JointCreate>, allow_raw_pointers());

    class_<PxErrorCallback>("PxErrorCallback");
    class_<PxDefaultErrorCallback, base<PxErrorCallback>>("PxDefaultErrorCallback").constructor<>();

    class_<PxBVHStructure>("PxBVHStructure");
}

namespace emscripten {
namespace internal {
// Physx uses private destructors all over the place for its own reference counting
// embind doesn't deal with this well, so we have to override the destructors to keep them private
// in the bindings
// See: https://github.com/emscripten-core/emscripten/issues/5587
template <>
void raw_destructor<PxFoundation>(PxFoundation *) { /* do nothing */
}

template <>
void raw_destructor<PxBVHStructure>(PxBVHStructure *) { /* do nothing */
}

template <>
void raw_destructor<PxPvd>(PxPvd *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
