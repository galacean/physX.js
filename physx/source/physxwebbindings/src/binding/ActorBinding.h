#pragma once

static bool isUsableMassProperty(PxReal value) { return value >= FLT_MIN && PxIsFinite(value); }

static bool isUsableInertia(const PxVec3 &tensor) {
    return isUsableMassProperty(tensor.x) && isUsableMassProperty(tensor.y) && isUsableMassProperty(tensor.z);
}

static void computeMassFrame(const PxRigidBody &body, double mass, bool manualCenter, PxTransform &frame,
                             PxVec3 *outInertia) {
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
            return;
        shapes[shapeCount++] = shape;
    }
    if (!shapeCount) return;

    const PxMassProperties properties = PxRigidBodyExt::computeMassPropertiesFromShapes(shapes.begin(), shapeCount);
    if (!isUsableMassProperty(properties.mass) || !properties.centerOfMass.isFinite()) return;
    if (!manualCenter) frame.p = properties.centerOfMass;
    if (!outInertia) return;

    // Moving the center can change the principal axes, so shift the full tensor before diagonalizing it.
    PxMat33 inertia = properties.inertiaTensor;
    if (manualCenter)
        inertia = PxMassProperties::translateInertia(inertia, properties.mass, frame.p - properties.centerOfMass);
    if (!inertia.column0.isFinite() || !inertia.column1.isFinite() || !inertia.column2.isFinite()) return;

    PxQuat axes;
    const PxVec3 moments = PxDiagonalize(inertia, axes);
    // Tiny shapes can have subnormal moments at unit density. Validate only after scaling to the requested mass.
    const double scale = (mass == 0 ? 1 : mass) / properties.mass;
    const PxVec3 scaled(moments.x * scale, moments.y * scale, moments.z * scale);
    if (!isUsableInertia(scaled) || !axes.isSane()) return;

    *outInertia = scaled;
    frame.q = axes;
}
