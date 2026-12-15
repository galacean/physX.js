#pragma once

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

static PxQuat shapeRotation(PxGeometryType::Enum type, double x, double y, double z, double w) {
    if (type != PxGeometryType::ePLANE && type != PxGeometryType::eCAPSULE) return webRotation(x, y, z, w);
    // Engine capsules and planes use +Y, PhysX uses +X. Compose before narrowing.
    constexpr double s = 0.7071067811865475244;
    return webRotation(x * s + y * s, y * s - x * s, z * s + w * s, w * s - z * s);
}
static PxShape *makeShape(const PxGeometry &geometry, PxMaterial *material, PxU32 id) {
    auto *shape = PxGetPhysics().createShape(geometry, *material, true,
                                             PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eSCENE_QUERY_SHAPE);
    setUUID(*shape, id);
    auto type = geometry.getType();
    if (type == PxGeometryType::ePLANE || type == PxGeometryType::eCAPSULE)
        shape->setLocalPose(PxTransform(shapeRotation(type, 0, 0, 0, 1)));
    return shape;
}
