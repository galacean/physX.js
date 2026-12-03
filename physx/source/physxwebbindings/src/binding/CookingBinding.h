
#pragma once

#include <emscripten.h>
#include <emscripten/bind.h>

#include "PxPhysicsAPI.h"

using namespace physx;
using namespace emscripten;

PxConvexMesh *createConvexMeshFromBuffer(int vertices, PxU32 vertCount, PxCooking &cooking, PxPhysics &physics) {
    if (!vertices || vertCount < 4) {
        return nullptr;
    }

    PxConvexMeshDesc convexDesc;
    convexDesc.points.count = vertCount;
    convexDesc.points.stride = sizeof(PxVec3);
    convexDesc.points.data = (PxVec3 *)vertices;
    convexDesc.flags = PxConvexFlag::eCOMPUTE_CONVEX;

    return cooking.createConvexMesh(convexDesc, physics.getPhysicsInsertionCallback());
}

PxTriangleMesh *createTriMesh(int vertices,
                              PxU32 vertCount,
                              int indices,
                              PxU32 triangleCount,
                              bool isU16,
                              PxCooking &cooking,
                              PxPhysics &physics) {
    if (!vertices || vertCount < 3 || !indices || triangleCount == 0) {
        return nullptr;
    }

    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = vertCount;
    meshDesc.points.stride = sizeof(PxVec3);
    meshDesc.points.data = (PxVec3 *)vertices;

    meshDesc.triangles.count = triangleCount;
    if (isU16) {
        meshDesc.triangles.stride = 3 * sizeof(PxU16);
        meshDesc.triangles.data = (PxU16 *)indices;
        meshDesc.flags = PxMeshFlag::e16_BIT_INDICES;
    } else {
        meshDesc.triangles.stride = 3 * sizeof(PxU32);
        meshDesc.triangles.data = (PxU32 *)indices;
    }

    return cooking.createTriangleMesh(meshDesc, physics.getPhysicsInsertionCallback());
}

// Helper function to create TriangleMeshGeometry with scale
PxTriangleMeshGeometry *createTriMeshGeometry(PxTriangleMesh *mesh,
                                               float scaleX, float scaleY, float scaleZ,
                                               int flags) {
    if (!mesh) {
        return nullptr;
    }
    PxMeshScale scale(PxVec3(scaleX, scaleY, scaleZ), PxQuat(PxIdentity));
    return new PxTriangleMeshGeometry(mesh, scale, PxMeshGeometryFlags(flags));
}

// Helper function to create ConvexMeshGeometry with scale
PxConvexMeshGeometry *createConvexMeshGeometry(PxConvexMesh *mesh,
                                                float scaleX, float scaleY, float scaleZ,
                                                int flags) {
    if (!mesh) {
        return nullptr;
    }
    PxMeshScale scale(PxVec3(scaleX, scaleY, scaleZ), PxQuat(PxIdentity));
    return new PxConvexMeshGeometry(mesh, scale, PxConvexMeshGeometryFlags(flags));
}

EMSCRIPTEN_BINDINGS(physx_cooking) {
#if PX_SUPPORT_PVD
    function("PxCreateCooking", &PxCreateCooking, allow_raw_pointers());
    class_<PxCookingParams>("PxCookingParams").constructor<PxTolerancesScale>();
#endif
    function("createTriMeshGeometry", &createTriMeshGeometry, allow_raw_pointers());
    function("createConvexMeshGeometry", &createConvexMeshGeometry, allow_raw_pointers());
    class_<PxTriangleMesh>("PxTriangleMesh")
            .function("release", &PxTriangleMesh::release);
    class_<PxTriangleMeshGeometry, base<PxGeometry>>("PxTriangleMeshGeometry");

    class_<PxConvexMesh>("PxConvexMesh")
            .function("release", &PxConvexMesh::release);
    class_<PxConvexMeshGeometry, base<PxGeometry>>("PxConvexMeshGeometry");
    enum_<PxConvexMeshGeometryFlag::Enum>("PxConvexMeshGeometryFlag")
            .value("eTIGHT_BOUNDS", PxConvexMeshGeometryFlag::Enum::eTIGHT_BOUNDS);

    class_<PxCooking>("PxCooking")
#if PX_SUPPORT_PVD
            .function("release", &PxCooking::release)
#endif
            .function("setMeshPreprocessFlags", optional_override([](PxCooking &cooking, PxU32 flags) {
                PxCookingParams params = cooking.getParams();
                params.meshPreprocessParams = PxMeshPreprocessingFlags(flags);
                cooking.setParams(params);
            }))
            .function("createConvexMesh",
                      optional_override([](PxCooking &cooking, int vertices, PxU32 vertCount, PxPhysics &physics) {
                          return createConvexMeshFromBuffer(vertices, vertCount, cooking, physics);
                      }),
                      allow_raw_pointers())
            .function("createTriMesh",
                      optional_override([](PxCooking &cooking, int vertices, PxU32 vertCount, int indices,
                                           PxU32 triangleCount, bool isU16, PxPhysics &physics) {
                          return createTriMesh(vertices, vertCount, indices, triangleCount, isU16, cooking, physics);
                      }),
                      allow_raw_pointers());
}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxCooking>(PxCooking *) { /* do nothing */
}

template <>
void raw_destructor<PxConvexMesh>(PxConvexMesh *) { /* do nothing */
}

template <>
void raw_destructor<PxTriangleMesh>(PxTriangleMesh *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
