#pragma once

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

PxTriangleMesh *createTriMesh(int vertices, PxU32 vertCount, int indices, PxU32 triangleCount, bool isU16,
                              PxCooking &cooking, PxPhysics &physics) {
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
