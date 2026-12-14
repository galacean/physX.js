#pragma once

inline PxShape *getControllerShape(const PxController &ctrl) {
    PxRigidDynamic *actor = ctrl.getActor();
    PxShape *shape = nullptr;
    if (actor) {
        actor->getShapes(&shape, 1);
    }
    return shape;
}

inline bool isSolidControllerShape(const PxShape *shape) {
    return shape && (shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE);
}

struct ControllerLayerFilter : PxQueryFilterCallback, PxControllerFilterCallback {
    const PxScene &scene;
    const PxFilterData controllerData;

    ControllerLayerFilter(const PxScene &owner, PxFilterData data) : scene(owner), controllerData(data) {}

    PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *shape, const PxRigidActor *,
                                   PxHitFlags &) override {
        return accepts(shape) ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &) override { return PxQueryHitType::eNONE; }

    bool filter(const PxController &, const PxController &target) override {
        return accepts(getControllerShape(target));
    }

private:
    bool accepts(const PxShape *shape) const {
        return isSolidControllerShape(shape) &&
               physx::shouldCollide(scene, controllerData, shape->getSimulationFilterData());
    }
};

inline PxU32 moveController(PxController &controller, const PxVec3 &disp, PxF32 minDist, PxF32 elapsedTime) {
    if (!disp.isFinite() || !PxIsFinite(minDist) || minDist < 0.0f || !PxIsFinite(elapsedTime) || elapsedTime < 0.0f)
        return 0;

    const PxShape *shape = getControllerShape(controller);
    ControllerLayerFilter filter(*controller.getScene(), shape ? shape->getSimulationFilterData() : PxFilterData());
    return controller.move(disp, minDist, elapsedTime, PxControllerFilters(nullptr, &filter, &filter));
}

class ControllerPlatformBehavior final : public PxControllerBehaviorCallback {
public:
    PxControllerBehaviorFlags getBehaviorFlags(const PxShape &, const PxActor &) override {
        return PxControllerBehaviorFlag::eCCT_CAN_RIDE_ON_OBJECT;
    }

    PxControllerBehaviorFlags getBehaviorFlags(const PxController &) override { return {}; }

    PxControllerBehaviorFlags getBehaviorFlags(const PxObstacle &) override {
        return PxControllerBehaviorFlag::eCCT_CAN_RIDE_ON_OBJECT;
    }
};
