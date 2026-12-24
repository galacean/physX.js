#pragma once

static bool isUsableMassProperty(PxReal value) { return value >= FLT_MIN && PxIsFinite(value); }

static bool isUsableInertia(const PxVec3 &tensor) {
    return isUsableMassProperty(tensor.x) && isUsableMassProperty(tensor.y) && isUsableMassProperty(tensor.z);
}

static PxReal setDensity(PxRigidBody &body, bool automaticCenterOfMass, bool automaticInertiaTensor) {

    // Uniform density scales mass and moments without changing the centroid or principal axes.
    physx::shdfnd::InlineArray<PxShape *, 16> shapes;
    shapes.resize(body.getNbShapes());
    PxU32 shapeCount = 0;
    const PxU32 count = body.getShapes(shapes.begin(), shapes.size());
    for (PxU32 i = 0; i < count; ++i) {
        PxShape *shape = shapes[i];
        if (!(shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE)) continue;
        const auto type = shape->getGeometryType();
        if (type != PxGeometryType::eBOX && type != PxGeometryType::eSPHERE && type != PxGeometryType::eCAPSULE &&
            type != PxGeometryType::eCONVEXMESH)
            return 0.0f;
        shapes[shapeCount++] = shape;
    }
    const PxMassProperties properties = PxRigidBodyExt::computeMassPropertiesFromShapes(shapes.begin(), shapeCount);
    const PxReal mass = properties.mass;
    if (!isUsableMassProperty(mass)) return 0.0f;

    PxTransform pose;
    PxVec3 tensor;
    if (automaticCenterOfMass || automaticInertiaTensor) {
        const PxVec3 center = properties.centerOfMass;
        if (!center.isFinite()) return 0.0f;
        pose = body.getCMassLocalPose();
        if (automaticCenterOfMass) pose.p = center;
        if (automaticInertiaTensor) {
            const PxMat33 &inertia = properties.inertiaTensor;
            if (!inertia.column0.isFinite() || !inertia.column1.isFinite() || !inertia.column2.isFinite()) return 0.0f;
            tensor = PxDiagonalize(inertia, pose.q);
            if (!isUsableInertia(tensor)) return 0.0f;
        }
        if (!pose.isSane()) return 0.0f;
    }

    body.setMass(mass);
    if (automaticInertiaTensor) body.setMassSpaceInertiaTensor(tensor);
    if (automaticCenterOfMass || automaticInertiaTensor) body.setCMassLocalPose(pose);
    return mass;
}
