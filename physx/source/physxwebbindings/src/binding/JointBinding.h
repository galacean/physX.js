#pragma once

static PxReal hingeVelocity(const PxRevoluteJoint &joint) {
    PxRigidActor *actor0, *actor1;
    joint.getActors(actor0, actor1);
    const auto *body0 = actor0 ? actor0->is<PxRigidBody>() : nullptr;
    const auto *body1 = actor1 ? actor1->is<PxRigidBody>() : nullptr;
    const PxVec3 angular0 = body0 ? body0->getAngularVelocity() : PxVec3(PxZero);
    const PxVec3 angular1 = body1 ? body1->getAngularVelocity() : PxVec3(PxZero);
    const PxQuat rotation0 = actor0 ? actor0->getGlobalPose().q : PxQuat(PxIdentity);
    const PxVec3 axis = (rotation0 * joint.getLocalPose(PxJointActorIndex::eACTOR0).q).getBasisVector0();
    const PxReal velocity = (angular1 - angular0).dot(axis);
    return velocity == 0.0f ? 0.0f : velocity;
}
