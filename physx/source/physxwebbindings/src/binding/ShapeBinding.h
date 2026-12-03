
#pragma once

#include <emscripten.h>
#include <emscripten/bind.h>

#include "../BindingHelper.h"
#include "../SimulationFilterShader.h"
#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

static PxTransform shapeWorldPose(const PxShape &shape) {
    const PxRigidActor *actor = shape.getActor();
    const PxTransform local = shape.getLocalPose();
    if (!actor) return local;
    const auto *body = actor->is<PxRigidDynamic>();
    PxTransform target;
    if (body && (body->getRigidBodyFlags() & PxRigidBodyFlag::eUSE_KINEMATIC_TARGET_FOR_SCENE_QUERIES) &&
        body->getKinematicTarget(target)) {
        return target * local;
    }
    return actor->getGlobalPose() * local;
}

static uintptr_t shapePointDistance(const PxShape &shape, PxReal x, PxReal y, PxReal z) {
    const PxVec3 point(x, y, z);
    const PxGeometryHolder geometry = shape.getGeometry();
    const PxTransform pose = shapeWorldPose(shape);
    if (!point.isFinite() || !pose.isSane() || !PxGeometryQuery::isValid(geometry.any())) return 0;

    PxVec3 closest(PxZero);
    const PxReal distance = PxGeometryQuery::pointDistance(point, geometry.any(), pose, &closest);
    if (!(distance >= 0.0f)) return 0;

    static float result[4];
    result[0] = closest.x;
    result[1] = closest.y;
    result[2] = closest.z;
    result[3] = distance;
    return reinterpret_cast<uintptr_t>(result);
}

EMSCRIPTEN_BINDINGS(physx_shape) {
    // enum_<PxCombineMode::Enum>("PxCombineMode")
    //         .value("eAVERAGE", PxCombineMode::Enum::eAVERAGE)
    //         .value("eMIN", PxCombineMode::Enum::eMIN)
    //         .value("eMAX", PxCombineMode::Enum::eMAX)
    //         .value("eMULTIPLY", PxCombineMode::Enum::eMULTIPLY);
    class_<PxMaterial>("PxMaterial") // ✅
            .function("release", &PxMaterial::release) // ✅
            .function("setDynamicFriction", &PxMaterial::setDynamicFriction) // ✅
            .function("setStaticFriction", &PxMaterial::setStaticFriction) // ✅
            .function("setRestitution", &PxMaterial::setRestitution) // ✅
            .function("setFrictionCombineMode", optional_override([](PxMaterial &material, int mode) {
                          return material.setFrictionCombineMode(PxCombineMode::Enum(mode));
                      })) // ✅
            .function("setRestitutionCombineMode", optional_override([](PxMaterial &material, int mode) {
                          return material.setRestitutionCombineMode(PxCombineMode::Enum(mode));
                      })); // ✅

    class_<PxShape>("PxShape") // ✅
            .function("release", &PxShape::release) // ✅
            .function("pointDistance", &shapePointDistance)
            .function("setContactOffset", &PxShape::setContactOffset)
            .function("setIsTrigger", optional_override([](PxShape &shape, bool value) {
                          const PxShapeFlags previous = shape.getFlags();
                          PxShapeFlags flags = previous & ~(PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eTRIGGER_SHAPE);
                          flags |= value ? PxShapeFlag::eTRIGGER_SHAPE : PxShapeFlag::eSIMULATION_SHAPE;
                          if (flags != previous) {
                              shape.setFlags(flags);
                              physx::invalidateShapeSweepCache(shape);
                          }
                      }))
            .function("setLocalPose", optional_override([](PxShape &shape, PxReal x, PxReal y, PxReal z,
                      double qx, double qy, double qz, double qw) {
                          const PxTransform pose(PxVec3(x, y, z), webRotation(qx, qy, qz, qw));
                          if (pose.isSane()) shape.setLocalPose(pose);
                      }))
            .function("setGeometry", &PxShape::setGeometry) // ✅
            // .function("getBoxGeometry", &PxShape::getBoxGeometry, allow_raw_pointers())
            // .function("getSphereGeometry", &PxShape::getSphereGeometry, allow_raw_pointers())
            // .function("getPlaneGeometry", &PxShape::getPlaneGeometry, allow_raw_pointers())
            // .function("getCapsuleGeometry", &PxShape::getCapsuleGeometry, allow_raw_pointers())
            .function("setGroup", &physx::setShapeGroup)
            .function("setMaterial", optional_override([](PxShape &shape, PxMaterial &material) {
                          PxMaterial *materialPtr = &material;
                          return shape.setMaterials(&materialPtr, 1);
                      }), allow_raw_pointers()) // ✅
            // .function("setMaterials", optional_override([](PxShape &shape, val materials) {
            //               int length = materials["length"].as<int>();
            //               std::vector<PxMaterial*> materialsVector;
            //               for(int i = 0; i < length; i++) {
            //                 PxMaterial* ptr = reinterpret_cast<PxMaterial*>((materials[i]["$$"]["ptr"]).as<int>());
            //                 materialsVector.push_back(ptr);
            //               }
            //               return shape.setMaterials(materialsVector.data(), materialsVector.size());
            //           }))
            .function("setUUID", optional_override([](PxShape &shape, uint32_t uuid) {
                          setUUID(shape, uuid);
                      }));

    /** PhysXColliderShape ✅ */
    class_<PxGeometry>("PxGeometry");
    /** PhysXBoxColliderShape ✅ */
    class_<PxBoxGeometry, base<PxGeometry>>("PxBoxGeometry")
            .constructor<>()
            .constructor<float, float, float>()
            // .function("isValid", &PxBoxGeometry::isValid)
            .property("halfExtents", &PxBoxGeometry::halfExtents);  // ✅
    /** PhysXSphereColliderShape ✅ */
    class_<PxSphereGeometry, base<PxGeometry>>("PxSphereGeometry")
            .constructor<>()
            .constructor<float>()
            .property("radius", &PxSphereGeometry::radius);  // ✅
            // .function("isValid", &PxSphereGeometry::isValid);
    /** PhysXCapsuleColliderShape ✅ */
    class_<PxCapsuleGeometry, base<PxGeometry>>("PxCapsuleGeometry")
            .constructor<float, float>()
            .property("radius", &PxCapsuleGeometry::radius)          // ✅
            .property("halfHeight", &PxCapsuleGeometry::halfHeight);  // ✅
            // .function("isValid", &PxCapsuleGeometry::isValid);
    /** PhysXCapsuleColliderShape ✅ */
    class_<PxPlaneGeometry, base<PxGeometry>>("PxPlaneGeometry").constructor<>();
}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxMaterial>(PxMaterial *) { /* do nothing */
}
template <>
void raw_destructor<PxShape>(PxShape *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
