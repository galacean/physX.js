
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

static void setShapeFlags(PxShape &shape, PxShapeFlags previous, PxShapeFlags flags) {
    shape.setFlags(flags);
    const PxShapeFlags changed = previous ^ shape.getFlags();
    if (changed & (PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eTRIGGER_SHAPE)) {
        physx::invalidateShapeSweepCache(shape);
    }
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
            .function("getWorldBounds", optional_override([](const PxShape &shape, const val &min, const val &max) {
                          const PxBounds3 bounds = PxGeometryQuery::getWorldBounds(shape.getGeometry().any(), shapeWorldPose(shape), 1.0f);
                          min.call<void>("set", bounds.minimum.x, bounds.minimum.y, bounds.minimum.z);
                          max.call<void>("set", bounds.maximum.x, bounds.maximum.y, bounds.maximum.z);
                      }))
            .function("computePenetration", optional_override([](const PxShape &shape, const PxShape &other, const val &out) {
                          const PxGeometryHolder first = shape.getGeometry();
                          const PxGeometryHolder second = other.getGeometry();
                          PxVec3 direction;
                          PxReal depth;
                          if ((!isVolumeGeometry(first.getType()) && !isVolumeGeometry(second.getType())) ||
                              !PxGeometryQuery::computePenetration(direction, depth, first.any(), shapeWorldPose(shape),
                                                                    second.any(), shapeWorldPose(other)) ||
                              depth <= 0.0f) {
                              return 0.0f;
                          }
                          out.call<void>("set", direction.x, direction.y, direction.z);
                          return depth;
                      }))
            .function("setContactOffsets", optional_override([](PxShape &shape, PxReal contactOffset, PxReal restOffset) {
                          if (!PxIsFinite(contactOffset) || !PxIsFinite(restOffset) || contactOffset <= 0.0f ||
                              restOffset >= contactOffset) {
                              return false;
                          }
                          const PxReal oldContactOffset = shape.getContactOffset();
                          // Each setter checks the other offset, including while updating the pair.
                          if (restOffset >= oldContactOffset) {
                              shape.setContactOffset(contactOffset);
                              shape.setRestOffset(restOffset);
                          } else {
                              if (restOffset != shape.getRestOffset()) shape.setRestOffset(restOffset);
                              if (contactOffset != oldContactOffset) shape.setContactOffset(contactOffset);
                          }
                          return true;
                      }))
            // .function("getFlags", &PxShape::getFlags) 
            // .function("setFlag", &PxShape::setFlag)
            .function("setFlags", optional_override([](PxShape &shape, PxShapeFlags flags) {
                          setShapeFlags(shape, shape.getFlags(), flags);
                      })) // ✅
            .function("setIsTrigger", optional_override([](PxShape &shape, bool value) {
                          const PxShapeFlags previous = shape.getFlags();
                          PxShapeFlags flags = previous & ~(PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eTRIGGER_SHAPE);
                          flags |= value ? PxShapeFlag::eTRIGGER_SHAPE : PxShapeFlag::eSIMULATION_SHAPE;
                          setShapeFlags(shape, previous, flags);
                      }))
            .function("setContactEventsEnabled", &setShapeContactEventsEnabled)
            .function("setContactModificationEnabled", &setShapeContactModificationEnabled)
            .function("setSceneQueryEnabled", optional_override([](PxShape &shape, bool enabled) {
                          setSceneQueryEnabled(shape, enabled);
                      }))
            .function("isSceneQueryEnabled", optional_override([](const PxShape &shape) {
                          return isSceneQueryEnabled(shape);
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
            .function("setGroup", optional_override([](PxShape &shape, double group) {
                          PxU32 parsedGroup = 0;
                          return tryParseCollisionGroup(group, parsedGroup) && physx::setShapeGroup(shape, parsedGroup);
                      })) // ✅
            .function("setLayerOverrides", &physx::setShapeLayerOverrides)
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
                      })) // ✅
            .function("getUUID", optional_override([](PxShape &shape) {
                          return getUUID(&shape);
                      }));// ✅

    class_<PxShapeFlags>("PxShapeFlags").constructor<int>();  // ✅
    // .function("isSet", &PxShapeFlags::isSet);
    // enum_<PxShapeFlag::Enum>("PxShapeFlag")
    //         .value("eSIMULATION_SHAPE", PxShapeFlag::Enum::eSIMULATION_SHAPE)
    //         .value("eSCENE_QUERY_SHAPE", PxShapeFlag::Enum::eSCENE_QUERY_SHAPE)
    //         .value("eTRIGGER_SHAPE", PxShapeFlag::Enum::eTRIGGER_SHAPE)
    //         .value("eVISUALIZATION", PxShapeFlag::Enum::eVISUALIZATION);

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
