#include <emscripten.h>
#include <cfloat>
#include <memory>
#include <vector>
#include "PsInlineArray.h"
#include "BindingHelper.h"
#include "SimulationFilterShader.h"
using namespace physx;
#include "binding/QueryBinding.h"
#include "binding/SceneBinding.h"
#include "binding/ActorBinding.h"
#include "binding/ControllerBinding.h"
#include "binding/CookingBinding.h"
#include "binding/JointBinding.h"
#include "binding/ShapeBinding.h"
#include "binding/PVDBinding.h"

class PhysicsRuntime {
public:
    static std::unique_ptr<PhysicsRuntime> create() {
        auto runtime = std::make_unique<PhysicsRuntime>();
        runtime->foundation = PxCreateFoundation(PX_PHYSICS_VERSION, runtime->allocator, runtime->errors);
        if (!runtime->foundation) return nullptr;

        const PxTolerancesScale scale;
        PxPvd *debugger = nullptr;
#if PX_SUPPORT_PVD
        if (hasTransport()) {
            debugger = runtime->pvd = PxCreatePvd(*runtime->foundation);
            if (debugger) debugger->connect(runtime->transport, PxPvdInstrumentationFlag::eALL);
        }
#endif
        runtime->physics = PxCreateBasePhysics(PX_PHYSICS_VERSION, *runtime->foundation, scale, false, debugger);
        if (!runtime->physics) return nullptr;
        PxInitExtensions(*runtime->physics, debugger);

        PxCookingParams params(scale);
        params.meshPreprocessParams = PxMeshPreprocessingFlag::eWELD_VERTICES;
        params.meshWeldTolerance = 0.001f;
#ifdef __wasm_simd128__
        params.midphaseDesc.setToDefault(PxMeshMidPhase::eBVH34);
#endif
        runtime->cooking = PxCreateCooking(PX_PHYSICS_VERSION, *runtime->foundation, params);
        if (!runtime->cooking) return nullptr;
        return runtime;
    }

    ~PhysicsRuntime() {
        if (cooking) cooking->release();
        if (physics) {
            PxCloseExtensions();
            releasePhysics(*physics);
        }
#if PX_SUPPORT_PVD
        if (pvd) pvd->release();
#endif
        if (foundation) foundation->release();
    }

    PxCooking *getCooking() const { return cooking; }

private:
#if PX_SUPPORT_PVD
    JsPvdTransport transport;
    PxPvd *pvd = nullptr;
#endif
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation *foundation = nullptr;
    PxPhysics *physics = nullptr;
    PxCooking *cooking = nullptr;
};

static std::unique_ptr<PhysicsRuntime> runtime;
using PxBool32 = uint32_t;
template <class T> using Nullable = T *;

// Keep the C ABI and its type generator in sync through the GalaceanApi namespace.
// Bump the init symbol and result together for incompatible signatures or buffer layouts.
namespace GalaceanApi {
extern "C" {
EMSCRIPTEN_KEEPALIVE uint32_t pxInitV1() {
    if (runtime) return 0;
    runtime = PhysicsRuntime::create();
    return runtime ? 0x50580001u : 0;
}
EMSCRIPTEN_KEEPALIVE void pxDestroy() { runtime.reset(); }
EMSCRIPTEN_KEEPALIVE Nullable<GalaceanScene> pxSceneCreate() {
    auto s = std::make_unique<GalaceanScene>(PxGetPhysics());
    return s->scene ? s.release() : nullptr;
}
EMSCRIPTEN_KEEPALIVE void pxSceneDestroy(GalaceanScene *s) { delete s; }
EMSCRIPTEN_KEEPALIVE void pxSceneGc(GalaceanScene *s) {
    s->poses.releaseMemory();
    s->queries.releaseMemory();
    s->events.releaseMemory();
}
EMSCRIPTEN_KEEPALIVE void pxSceneSetBody(GalaceanScene *s, PxU32 index, Nullable<PxRigidDynamic> actor) {
    s->poses.setActor(index, actor);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneReadBodies(GalaceanScene *s, PxU32 first) { return s->poses.read(first); }
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneStep(GalaceanScene *s, float dt) { return s->events.step(*s->scene, dt); }
EMSCRIPTEN_KEEPALIVE void pxSceneSetGravity(GalaceanScene *s, float x, float y, float z) {
    s->scene->setGravity(PxVec3(x, y, z));
}
EMSCRIPTEN_KEEPALIVE void pxSceneAddActor(GalaceanScene *s, PxRigidActor *actor) { s->scene->addActor(*actor); }
EMSCRIPTEN_KEEPALIVE void pxSceneRemoveActor(GalaceanScene *s, PxRigidActor *actor) { s->scene->removeActor(*actor); }
EMSCRIPTEN_KEEPALIVE void pxSceneSetContactEventEnabled(GalaceanScene *s, PxBool32 enabled) {
    PxSetSceneContactEventsEnabled(*s->scene, enabled);
}
EMSCRIPTEN_KEEPALIVE PxBool32 pxSceneGetGroupCollisionFlag(GalaceanScene *s, PxU32 a, PxU32 b) {
    return getGroupCollisionFlag(*s->scene, a, b);
}
EMSCRIPTEN_KEEPALIVE void pxSceneSetGroupCollisionFlag(GalaceanScene *s, PxU32 a, PxU32 b, PxBool32 enable) {
    setGroupCollisionFlag(*s->scene, a, b, enable);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneGetActorShapeIDs(GalaceanScene *s, PxRigidActor *actor) {
    return s->queries.actorShapeIDs(*actor);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneRaycast(GalaceanScene *s, PxReal ox, PxReal oy, PxReal oz, PxReal dx, PxReal dy,
                                              PxReal dz, PxReal distance, PxU32 mask, PxBool32 all) {
    return s->queries.raycast(ox, oy, oz, dx, dy, dz, distance, mask, all);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneBoxCast(GalaceanScene *s, PxReal x, PxReal y, PxReal z, double qx, double qy,
                                              double qz, double qw, PxReal hx, PxReal hy, PxReal hz, PxReal dx,
                                              PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
    return s->queries.boxCast(x, y, z, qx, qy, qz, qw, hx, hy, hz, dx, dy, dz, distance, mask);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneSphereCast(GalaceanScene *s, PxReal x, PxReal y, PxReal z, PxReal radius,
                                                 PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
    return s->queries.sphereCast(x, y, z, radius, dx, dy, dz, distance, mask);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneCapsuleCast(GalaceanScene *s, PxReal x, PxReal y, PxReal z, double qx, double qy,
                                                  double qz, double qw, PxReal radius, PxReal halfHeight, PxReal dx,
                                                  PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
    return s->queries.capsuleCast(x, y, z, qx, qy, qz, qw, radius, halfHeight, dx, dy, dz, distance, mask);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneOverlapBox(GalaceanScene *s, PxReal x, PxReal y, PxReal z, double qx, double qy,
                                                 double qz, double qw, PxReal hx, PxReal hy, PxReal hz, PxU32 mask) {
    return s->queries.overlapBox(x, y, z, qx, qy, qz, qw, hx, hy, hz, mask);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneOverlapSphere(GalaceanScene *s, PxReal x, PxReal y, PxReal z, PxReal radius,
                                                    PxU32 mask) {
    return s->queries.overlapSphere(x, y, z, radius, mask);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxSceneOverlapCapsule(GalaceanScene *s, PxReal x, PxReal y, PxReal z, double qx,
                                                     double qy, double qz, double qw, PxReal radius, PxReal halfHeight,
                                                     PxU32 mask) {
    return s->queries.overlapCapsule(x, y, z, qx, qy, qz, qw, radius, halfHeight, mask);
}
EMSCRIPTEN_KEEPALIVE PxRigidDynamic *pxCreateDynamic(float x, float y, float z, double qx, double qy, double qz,
                                                     double qw) {
    return PxGetPhysics().createRigidDynamic(PxTransform(PxVec3(x, y, z), webRotation<true>(qx, qy, qz, qw)));
}
EMSCRIPTEN_KEEPALIVE PxRigidStatic *pxCreateStatic(float x, float y, float z, double qx, double qy, double qz,
                                                   double qw) {
    return PxGetPhysics().createRigidStatic(PxTransform(PxVec3(x, y, z), webRotation<true>(qx, qy, qz, qw)));
}
EMSCRIPTEN_KEEPALIVE void pxActorSetWorldPose(PxRigidActor *a, float x, float y, float z, double qx, double qy,
                                              double qz, double qw) {
    PxRigidActor &actor = *a;
    const PxQuat rotation = webRotation<true>(qx, qy, qz, qw);
    const PxTransform pose(PxVec3(x, y, z), rotation);
    if (!pose.isSane()) return;
    actor.setGlobalPose(pose, true);
    PxTransform target;
    PxRigidDynamic *body = actor.is<PxRigidDynamic>();
    if (body && (body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) && body->getKinematicTarget(target)) {
        body->setKinematicTarget(pose);
    }
}
EMSCRIPTEN_KEEPALIVE void pxActorAttach(PxRigidActor *a, PxShape *shape) { a->attachShape(*shape); }
EMSCRIPTEN_KEEPALIVE void pxActorDetach(PxRigidActor *a, PxShape *shape) { a->detachShape(*shape); }
EMSCRIPTEN_KEEPALIVE void pxActorRelease(PxRigidActor *a) { a->release(); }
EMSCRIPTEN_KEEPALIVE uintptr_t pxBodyGetWorldPose(PxRigidDynamic *b) {
    static float result[7];
    auto t = b->getGlobalPose();
    result[0] = t.p.x;
    result[1] = t.p.y;
    result[2] = t.p.z;
    result[3] = t.q.x;
    result[4] = t.q.y;
    result[5] = t.q.z;
    result[6] = t.q.w;
    return reinterpret_cast<uintptr_t>(result);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxBodyGetLinearVelocity(PxRigidDynamic *b) {
    static PxVec3 result;
    result = b->getLinearVelocity();
    return reinterpret_cast<uintptr_t>(&result);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxBodyGetAngularVelocity(PxRigidDynamic *b) {
    static PxVec3 result;
    result = b->getAngularVelocity();
    return reinterpret_cast<uintptr_t>(&result);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxBodyGetCenterOfMass(PxRigidDynamic *b) {
    static PxVec3 result;
    result = b->getCMassLocalPose().p;
    return reinterpret_cast<uintptr_t>(&result);
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxBodyGetInertiaTensor(PxRigidDynamic *b) {
    static PxVec3 result;
    result = b->getMassSpaceInertiaTensor();
    return reinterpret_cast<uintptr_t>(&result);
}
EMSCRIPTEN_KEEPALIVE void pxBodySetLinearVelocity(PxRigidDynamic *b, float x, float y, float z) {
    b->setLinearVelocity(PxVec3(x, y, z));
}
EMSCRIPTEN_KEEPALIVE void pxBodySetAngularVelocity(PxRigidDynamic *b, float x, float y, float z) {
    b->setAngularVelocity(PxVec3(x, y, z));
}
EMSCRIPTEN_KEEPALIVE void pxBodyAddForce(PxRigidDynamic *b, float x, float y, float z) { b->addForce(PxVec3(x, y, z)); }
EMSCRIPTEN_KEEPALIVE void pxBodyAddTorque(PxRigidDynamic *b, float x, float y, float z) {
    b->addTorque(PxVec3(x, y, z));
}
EMSCRIPTEN_KEEPALIVE void pxBodyAddForceAtPosition(PxRigidDynamic *b, float x, float y, float z, float px, float py,
                                                   float pz) {
    PxRigidBodyExt::addForceAtPos(*b, PxVec3(x, y, z), PxVec3(px, py, pz));
}
EMSCRIPTEN_KEEPALIVE void pxBodySetLinearDamping(PxRigidDynamic *b, float value) { b->setLinearDamping(value); }
EMSCRIPTEN_KEEPALIVE void pxBodySetAngularDamping(PxRigidDynamic *b, float value) { b->setAngularDamping(value); }
EMSCRIPTEN_KEEPALIVE void pxBodySetMaxAngularVelocity(PxRigidDynamic *b, float value) {
    b->setMaxAngularVelocity(value);
}
EMSCRIPTEN_KEEPALIVE void pxBodySetMaxDepenetrationVelocity(PxRigidDynamic *b, float value) {
    b->setMaxDepenetrationVelocity(value);
}
EMSCRIPTEN_KEEPALIVE void pxBodySetSleepThreshold(PxRigidDynamic *b, float value) { b->setSleepThreshold(value); }
EMSCRIPTEN_KEEPALIVE void pxBodySetConstraints(PxRigidDynamic *b, PxU32 flags) {
    b->setRigidDynamicLockFlags(PxRigidDynamicLockFlags(flags));
}
EMSCRIPTEN_KEEPALIVE void pxBodySetSolverIterations(PxRigidDynamic *b, PxU32 count) {
    b->setSolverIterationCounts(count, 1);
}
EMSCRIPTEN_KEEPALIVE void pxBodySetUseGravity(PxRigidDynamic *b, PxBool32 enabled) {
    b->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, !enabled);
}
EMSCRIPTEN_KEEPALIVE void pxBodySetMotionState(PxRigidDynamic *b, PxBool32 kinematic, PxBool32 ccd) {
    using F = PxRigidBodyFlag;
    b->setRigidBodyFlag(kinematic ? F::eENABLE_CCD : F::eENABLE_SPECULATIVE_CCD, false);
    b->setRigidBodyFlag(F::eKINEMATIC, kinematic);
    b->setRigidBodyFlag(F::eUSE_KINEMATIC_TARGET_FOR_SCENE_QUERIES, kinematic);
    b->setRigidBodyFlag(kinematic ? F::eENABLE_SPECULATIVE_CCD : F::eENABLE_CCD, ccd);
}
EMSCRIPTEN_KEEPALIVE void pxBodyMove(PxRigidDynamic *b, PxBool32 position, float x, float y, float z, PxBool32 rotation,
                                     double qx, double qy, double qz, double qw) {
    PxTransform t;
    if (!b->getKinematicTarget(t)) t = b->getGlobalPose();
    if (position) t.p = PxVec3(x, y, z);
    if (rotation) t.q = webRotation(qx, qy, qz, qw);
    if (t.isSane()) b->setKinematicTarget(t);
}
EMSCRIPTEN_KEEPALIVE void pxBodySleep(PxRigidDynamic *b) { b->putToSleep(); }
EMSCRIPTEN_KEEPALIVE void pxBodyWakeUp(PxRigidDynamic *b) { b->wakeUp(); }
EMSCRIPTEN_KEEPALIVE PxBool32 pxBodyIsSleeping(PxRigidDynamic *b) { return b->isSleeping(); }
EMSCRIPTEN_KEEPALIVE void pxBodySetMass(PxRigidDynamic *b, PxBool32 compute, PxBool32 hasMass, double mass,
                                        PxBool32 center, float x, float y, float z, PxBool32 inertia, float ix,
                                        float iy, float iz) {
    if (compute) {
        const double target = mass == 0 ? 1 : mass;
        const float unit = setDensity(*b, !center, !inertia);
        if (!unit) {
            if (!PxRigidBodyExt::setMassAndUpdateInertia(*b, float(target), nullptr, false) || mass == 0)
                b->setMass(mass);
        } else {
            if (unit != mass) b->setMass(mass);
            if (!inertia && unit != target) {
                auto d = b->getMassSpaceInertiaTensor();
                double k = target / unit;
                b->setMassSpaceInertiaTensor(PxVec3(d.x * k, d.y * k, d.z * k));
            }
        }
        // PhysX stores inverse moments. Check the round trip before applying any explicit axis locks.
        if (!inertia && !isUsableInertia(b->getMassSpaceInertiaTensor())) {
            inertia = 1;
            ix = iy = iz = 1;
        }
    } else if (hasMass)
        b->setMass(mass);
    if (center || inertia) {
        auto frame = b->getCMassLocalPose();
        if (center) frame.p = PxVec3(x, y, z);
        if (inertia) {
            b->setMassSpaceInertiaTensor(PxVec3(ix, iy, iz));
            frame.q = PxQuat(PxIdentity);
        }
        b->setCMassLocalPose(frame);
    }
}
EMSCRIPTEN_KEEPALIVE Nullable<PxMaterial> pxCreateMaterial(float sf, float df, float bounce, PxU32 frictionMode,
                                                           PxU32 bounceMode) {
    auto *m = PxGetPhysics().createMaterial(sf, df, bounce);
    if (!m) return nullptr;
    m->setFrictionCombineMode(PxCombineMode::Enum(frictionMode));
    m->setRestitutionCombineMode(PxCombineMode::Enum(bounceMode));
    return m;
}
EMSCRIPTEN_KEEPALIVE void pxMaterialSetRestitution(PxMaterial *m, float value) { m->setRestitution(value); }
EMSCRIPTEN_KEEPALIVE void pxMaterialSetDynamicFriction(PxMaterial *m, float value) { m->setDynamicFriction(value); }
EMSCRIPTEN_KEEPALIVE void pxMaterialSetStaticFriction(PxMaterial *m, float value) { m->setStaticFriction(value); }
EMSCRIPTEN_KEEPALIVE void pxMaterialSetFrictionCombineMode(PxMaterial *m, PxU32 value) {
    m->setFrictionCombineMode(PxCombineMode::Enum(value));
}
EMSCRIPTEN_KEEPALIVE void pxMaterialSetRestitutionCombineMode(PxMaterial *m, PxU32 value) {
    m->setRestitutionCombineMode(PxCombineMode::Enum(value));
}
EMSCRIPTEN_KEEPALIVE void pxMaterialRelease(PxMaterial *m) { m->release(); }
EMSCRIPTEN_KEEPALIVE PxShape *pxCreateBox(PxU32 id, PxMaterial *m, float x, float y, float z) {
    return makeShape(PxBoxGeometry(x, y, z), m, id);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetBox(PxShape *s, float x, float y, float z) {
    s->setGeometry(PxBoxGeometry(x, y, z));
}
EMSCRIPTEN_KEEPALIVE PxShape *pxCreateSphere(PxU32 id, PxMaterial *m, float r) {
    return makeShape(PxSphereGeometry(r), m, id);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetSphere(PxShape *s, float r) { s->setGeometry(PxSphereGeometry(r)); }
EMSCRIPTEN_KEEPALIVE PxShape *pxCreatePlane(PxU32 id, PxMaterial *m) { return makeShape(PxPlaneGeometry(), m, id); }
EMSCRIPTEN_KEEPALIVE PxShape *pxCreateCapsule(PxU32 id, PxMaterial *m, float r, float h) {
    return makeShape(PxCapsuleGeometry(r, h), m, id);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetCapsule(PxShape *s, float r, float h) { s->setGeometry(PxCapsuleGeometry(r, h)); }
EMSCRIPTEN_KEEPALIVE PxShape *pxCreateConvexMesh(PxU32 id, PxMaterial *m, PxConvexMesh *mesh, float x, float y,
                                                 float z) {
    return makeShape(PxConvexMeshGeometry(mesh, PxMeshScale(PxVec3(x, y, z)), PxConvexMeshGeometryFlag::eTIGHT_BOUNDS),
                     m, id);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetConvexMesh(PxShape *s, PxConvexMesh *mesh, float x, float y, float z) {
    s->setGeometry(PxConvexMeshGeometry(mesh, PxMeshScale(PxVec3(x, y, z)), PxConvexMeshGeometryFlag::eTIGHT_BOUNDS));
}
EMSCRIPTEN_KEEPALIVE PxShape *pxCreateTriangleMesh(PxU32 id, PxMaterial *m, PxTriangleMesh *mesh, float x, float y,
                                                   float z) {
    return makeShape(PxTriangleMeshGeometry(mesh, PxMeshScale(PxVec3(x, y, z))), m, id);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetTriangleMesh(PxShape *s, PxTriangleMesh *mesh, float x, float y, float z) {
    s->setGeometry(PxTriangleMeshGeometry(mesh, PxMeshScale(PxVec3(x, y, z))));
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetLocalPose(PxShape *s, float x, float y, float z, double qx, double qy, double qz,
                                              double qw) {
    PxTransform t(PxVec3(x, y, z), shapeRotation(s->getGeometryType(), qx, qy, qz, qw));
    if (t.isSane()) s->setLocalPose(t);
}
EMSCRIPTEN_KEEPALIVE void pxShapeSetContactOffset(PxShape *s, float v) { s->setContactOffset(v); }
EMSCRIPTEN_KEEPALIVE void pxShapeSetMaterial(PxShape *s, PxMaterial *m) { s->setMaterials(&m, 1); }
EMSCRIPTEN_KEEPALIVE void pxShapeSetLayer(PxShape *s, PxU32 layer) { setShapeGroup(*s, layer); }
EMSCRIPTEN_KEEPALIVE void pxShapeSetTrigger(PxShape *s, PxBool32 value) {
    PxShape &shape = *s;
    const PxShapeFlags previous = shape.getFlags();
    PxShapeFlags flags = previous & ~(PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eTRIGGER_SHAPE);
    flags |= value ? PxShapeFlag::eTRIGGER_SHAPE : PxShapeFlag::eSIMULATION_SHAPE;
    if (flags != previous) {
        shape.setFlags(flags);
        physx::invalidateShapeSweepCache(shape);
    }
}
EMSCRIPTEN_KEEPALIVE uintptr_t pxShapePointDistance(PxShape *s, float x, float y, float z) {
    return shapePointDistance(*s, x, y, z);
}
EMSCRIPTEN_KEEPALIVE void pxShapeRelease(PxShape *s) { s->release(); }
EMSCRIPTEN_KEEPALIVE Nullable<PxConvexMesh> pxCookConvex(uintptr_t vertices, PxU32 count) {
    return createConvexMeshFromBuffer(vertices, count, *runtime->getCooking(), PxGetPhysics());
}
EMSCRIPTEN_KEEPALIVE Nullable<PxTriangleMesh> pxCookTriangle(uintptr_t vertices, PxU32 count, uintptr_t indices,
                                                             PxU32 n, PxBool32 shortIndices, PxU32 flags) {
    auto &cooking = *runtime->getCooking();
    auto params = cooking.getParams();
    params.meshPreprocessParams = PxMeshPreprocessingFlags(flags);
    cooking.setParams(params);
    return createTriMesh(vertices, count, indices, n, shortIndices, cooking, PxGetPhysics());
}
EMSCRIPTEN_KEEPALIVE void pxMeshRelease(PxBase *mesh) { mesh->release(); }
EMSCRIPTEN_KEEPALIVE Nullable<PxCapsuleController>
pxCreateController(GalaceanScene *s, PxU32 id, PxMaterial *m, float r, float h, double x, double y, double z, float ux,
                   float uy, float uz, float offset, float step, float slope, PxU32 mode, PxU32 layer) {
    if (!s->controllers) s->controllers = PxCreateControllerManager(*s->scene);
    if (!s->controllers) return nullptr;
    static ControllerPlatformBehavior behavior;
    PxCapsuleControllerDesc desc;
    desc.behaviorCallback = &behavior;
    desc.radius = r;
    desc.height = h;
    desc.climbingMode = PxCapsuleClimbingMode::eCONSTRAINED;
    desc.position = PxExtendedVec3(x, y, z);
    desc.upDirection = PxVec3(ux, uy, uz);
    desc.material = m;
    desc.contactOffset = offset;
    desc.stepOffset = step;
    desc.slopeLimit = slope;
    desc.nonWalkableMode = PxControllerNonWalkableMode::Enum(mode);
    auto *c = static_cast<PxCapsuleController *>(s->controllers->createController(desc));
    if (c) {
        setUUID(*getControllerShape(*c), id);
        auto *a = c->getActor();
        a->setRigidBodyFlag(PxRigidBodyFlag::eUSE_KINEMATIC_TARGET_FOR_SCENE_QUERIES, true);
        if (layer) setGroup(*a, layer);
    }
    return c;
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetCapsule(PxCapsuleController *c, float r, float h, float step) {
    if (c->getRadius() != r) c->setRadius(r);
    if (c->getHeight() != h) c->setHeight(h);
    if (PxIsFinite(step)) c->setStepOffset(step);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetMaterial(PxCapsuleController *c, PxMaterial *m) {
    getControllerShape(*c)->setMaterials(&m, 1);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetLayer(PxCapsuleController *c, PxU32 layer) { setGroup(*c->getActor(), layer); }
EMSCRIPTEN_KEEPALIVE uintptr_t pxControllerMove(PxCapsuleController *c, float x, float y, float z, float minDist,
                                                float elapsed) {
    static double result[4];
    result[0] = moveController(*c, PxVec3(x, y, z), minDist, elapsed);
    auto &p = c->getPosition();
    result[1] = p.x;
    result[2] = p.y;
    result[3] = p.z;
    return reinterpret_cast<uintptr_t>(result);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetPosition(PxCapsuleController *c, double x, double y, double z) {
    if (!c->setPosition(PxExtendedVec3(x, y, z))) return;
    // Teleports must not impart a kinematic velocity on the next step.
    auto *a = c->getActor();
    PxTransform target;
    if (a->getKinematicTarget(target)) a->setGlobalPose(target);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetUpDirection(PxCapsuleController *c, float x, float y, float z) {
    c->setUpDirection(PxVec3(x, y, z));
    auto &p = c->getPosition();
    pxControllerSetPosition(c, p.x, p.y, p.z);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetNonWalkableMode(PxCapsuleController *c, PxU32 mode) {
    c->setNonWalkableMode(PxControllerNonWalkableMode::Enum(mode));
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetContactOffset(PxCapsuleController *c, float value) {
    c->setContactOffset(value);
}
EMSCRIPTEN_KEEPALIVE void pxControllerSetSlopeLimit(PxCapsuleController *c, float value) { c->setSlopeLimit(value); }
EMSCRIPTEN_KEEPALIVE void pxControllerRelease(PxCapsuleController *c) { c->release(); }
EMSCRIPTEN_KEEPALIVE PxFixedJoint *pxCreateFixedJoint(PxRigidActor *a, Nullable<PxRigidActor> b) {
    auto *joint = PxFixedJointCreate(PxGetPhysics(), a, PxTransform(PxIdentity), b, PxTransform(PxIdentity));
    return joint;
}
EMSCRIPTEN_KEEPALIVE PxDistanceJoint *pxCreateDistanceJoint(PxRigidActor *a, Nullable<PxRigidActor> b) {
    auto *joint = PxDistanceJointCreate(PxGetPhysics(), a, PxTransform(PxIdentity), b, PxTransform(PxIdentity));
    joint->setDistanceJointFlags(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED |
                                 PxDistanceJointFlag::eMIN_DISTANCE_ENABLED | PxDistanceJointFlag::eSPRING_ENABLED);
    return joint;
}
EMSCRIPTEN_KEEPALIVE PxRevoluteJoint *pxCreateRevoluteJoint(PxRigidActor *a, Nullable<PxRigidActor> b) {
    auto *joint = PxRevoluteJointCreate(PxGetPhysics(), a, PxTransform(PxIdentity), b, PxTransform(PxIdentity));
    if (joint) joint->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
    return joint;
}
EMSCRIPTEN_KEEPALIVE void pxJointSetLocalPose(PxJoint *j, PxU32 index, float x, float y, float z, float qx, float qy,
                                              float qz, float qw) {
    PxVec3 p(x, y, z);
    PxQuat r(qx, qy, qz, qw);
    if (p.isFinite() && r.isSane()) j->setLocalPose(PxJointActorIndex::Enum(index), PxTransform(p, r));
}
EMSCRIPTEN_KEEPALIVE void pxJointSetScale0(PxJoint *j, float k) {
    j->setInvMassScale0(k);
    j->setInvInertiaScale0(k);
}
EMSCRIPTEN_KEEPALIVE void pxJointSetScale1(PxJoint *j, float k) {
    j->setInvMassScale1(k);
    j->setInvInertiaScale1(k);
}
EMSCRIPTEN_KEEPALIVE void pxJointSetBreakForce(PxJoint *j, float force, float torque) {
    j->setBreakForce(force, torque);
}
EMSCRIPTEN_KEEPALIVE void pxJointRelease(PxJoint *j) { j->release(); }
EMSCRIPTEN_KEEPALIVE void pxSpringSetMinDistance(PxDistanceJoint *j, float v) { j->setMinDistance(v); }
EMSCRIPTEN_KEEPALIVE void pxSpringSetMaxDistance(PxDistanceJoint *j, float v) { j->setMaxDistance(v); }
EMSCRIPTEN_KEEPALIVE void pxSpringSetTolerance(PxDistanceJoint *j, float v) { j->setTolerance(v); }
EMSCRIPTEN_KEEPALIVE void pxSpringSetStiffness(PxDistanceJoint *j, float v) { j->setStiffness(v); }
EMSCRIPTEN_KEEPALIVE void pxSpringSetDamping(PxDistanceJoint *j, float v) { j->setDamping(v); }
EMSCRIPTEN_KEEPALIVE float pxHingeGetAngle(PxRevoluteJoint *j) { return j->getAngle(); }
EMSCRIPTEN_KEEPALIVE float pxHingeGetVelocity(PxRevoluteJoint *j) { return hingeVelocity(*j); }
EMSCRIPTEN_KEEPALIVE void pxHingeSetHardLimit(PxRevoluteJoint *j, float lower, float upper, float contact) {
    PxJointAngularLimitPair limit(lower, upper, contact);
    if (limit.isValid() && limit.lower > -PxTwoPi && limit.upper < PxTwoPi) j->setLimit(limit);
}
EMSCRIPTEN_KEEPALIVE void pxHingeSetSoftLimit(PxRevoluteJoint *j, float lower, float upper, float stiffness,
                                              float damping) {
    PxJointAngularLimitPair limit(lower, upper, PxSpring(stiffness, damping));
    if (limit.isValid() && limit.lower > -PxTwoPi && limit.upper < PxTwoPi) j->setLimit(limit);
}
EMSCRIPTEN_KEEPALIVE void pxHingeSetDriveVelocity(PxRevoluteJoint *j, float v) { j->setDriveVelocity(v, false); }
EMSCRIPTEN_KEEPALIVE void pxHingeSetDriveForceLimit(PxRevoluteJoint *j, float v) { j->setDriveForceLimit(v); }
EMSCRIPTEN_KEEPALIVE void pxHingeSetDriveGearRatio(PxRevoluteJoint *j, float v) { j->setDriveGearRatio(v); }
EMSCRIPTEN_KEEPALIVE void pxHingeSetFlag(PxRevoluteJoint *j, PxU32 flag, PxBool32 enabled) {
    j->setRevoluteJointFlag(PxRevoluteJointFlag::Enum(flag), enabled);
}
}
} // namespace GalaceanApi
