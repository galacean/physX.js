#pragma once

class PxSceneEvents final : public PxSimulationEventCallback {
public:
    uintptr_t step(PxScene &scene, PxReal elapsedTime) {
        events.clear();
        contacts.clear();
        if (PxIsFinite(elapsedTime) && elapsedTime > 0.0f) {
            scene.simulate(elapsedTime, nullptr, nullptr, 0, true);
            scene.fetchResults(true);
        }
        if (events.empty()) return 0;
        header[0] = reinterpret_cast<uintptr_t>(events.data()) / sizeof(PxU32);
        header[1] = static_cast<PxU32>(events.size());
        header[2] = reinterpret_cast<uintptr_t>(contacts.data()) / sizeof(float);
        return reinterpret_cast<uintptr_t>(header);
    }

    void releaseMemory() {
        std::vector<PxU32>().swap(events);
        std::vector<float>().swap(contacts);
        std::vector<PxContactPairPoint>().swap(contactPoints);
    }

    void onConstraintBreak(PxConstraintInfo *constraints, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            const PxConstraintInfo &info = constraints[i];
            if (info.type != PxConstraintExtIDs::eJOINT) continue;
            const auto *joint = static_cast<const PxJoint *>(info.externalReference);
            record(JointBreak, reinterpret_cast<uintptr_t>(joint->userData), 0);
        }
    }

    void onWake(PxActor **, PxU32) override {}
    void onSleep(PxActor **, PxU32) override {}

    void onContact(const PxContactPairHeader &header, const PxContactPair *pairs, PxU32 nbPairs) override {
        if (header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_0) ||
            header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_1)) {
            return;
        }

        for (PxU32 i = 0; i < nbPairs; ++i) {
            const PxContactPair &pair = pairs[i];
            if (pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_0) ||
                pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_1) || !pair.shapes[0] || !pair.shapes[1]) {
                continue;
            }

            const PxU32 offset = static_cast<PxU32>(contacts.size());
            PxU32 count = 0;
            if (pair.contactCount) {
                contactPoints.resize(pair.contactCount);
                count = pair.extractContacts(contactPoints.data(), pair.contactCount);
                for (PxU32 j = 0; j < count; ++j) {
                    const PxContactPairPoint &point = contactPoints[j];
                    contacts.insert(contacts.end(), {point.position.x, point.position.y, point.position.z,
                                                     point.normal.x, point.normal.y, point.normal.z, point.impulse.x,
                                                     point.impulse.y, point.impulse.z, point.separation});
                }
            }

            const PxU32 first = getUUID(pair.shapes[0]);
            const PxU32 second = getUUID(pair.shapes[1]);
            const bool found = pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_FOUND);
            const bool persists = pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_PERSISTS);
            const bool lost = pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_LOST);
            const bool retouch = !found && !persists && !lost && pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_CCD);
            if (found || retouch) record(ContactBegin, first, second, count, offset);
            if (persists) record(ContactPersist, first, second, count, offset);
            if (lost) record(ContactEnd, first, second, count, offset);
        }
    }

    void onTrigger(PxTriggerPair *pairs, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            const PxTriggerPair &pair = pairs[i];
            if (pair.flags.isSet(PxTriggerPairFlag::eREMOVED_SHAPE_OTHER) ||
                pair.flags.isSet(PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER) || !pair.triggerShape || !pair.otherShape) {
                continue;
            }

            if (pair.status & PxPairFlag::eNOTIFY_TOUCH_FOUND) {
                record(TriggerBegin, getUUID(pair.triggerShape), getUUID(pair.otherShape));
            } else if (pair.status & PxPairFlag::eNOTIFY_TOUCH_LOST) {
                record(TriggerEnd, getUUID(pair.triggerShape), getUUID(pair.otherShape));
            }
        }
    }

    void onAdvance(const PxRigidBody *const *, const PxTransform *, const PxU32) override {}

private:
    // Keep the event tags in sync with SceneEventType in PhysXPhysicsScene.
    enum Kind : PxU32 { ContactBegin, ContactPersist, ContactEnd, TriggerBegin, TriggerEnd, JointBreak };

    void record(Kind kind, PxU32 first, PxU32 second, PxU32 count = 0, PxU32 offset = 0) {
        events.insert(events.end(), {kind, first, second, count, offset});
    }

    PxU32 header[3];
    std::vector<PxU32> events;
    std::vector<float> contacts;
    std::vector<PxContactPairPoint> contactPoints;
};

class SceneBodyPoses {
public:
    void setActor(PxU32 index, PxRigidDynamic *actor) {
        if (!actor) {
            actors.pop_back();
        } else if (index == actors.size()) {
            actors.push_back(actor);
        } else {
            actors[index] = actor;
        }
    }

    void releaseMemory() {
        std::vector<float>().swap(poses);
        actors.shrink_to_fit();
    }

    uintptr_t read(PxU32 first) {
        constexpr PxU32 stride = 8;
        poses.resize(actors.size() * stride);
        for (size_t i = first; i < actors.size(); ++i) {
            const PxRigidDynamic &actor = *actors[i];
            const PxTransform pose = actor.getGlobalPose();
            float *out = poses.data() + i * stride;
            out[0] = pose.p.x;
            out[1] = pose.p.y;
            out[2] = pose.p.z;
            out[3] = pose.q.x;
            out[4] = pose.q.y;
            out[5] = pose.q.z;
            out[6] = pose.q.w;
            out[7] = actor.isSleeping() ? 1.0f : 0.0f;
        }
        // JavaScript reads the current HEAPF32 rather than allocating a view per step.
        return reinterpret_cast<uintptr_t>(poses.data());
    }

private:
    std::vector<PxRigidDynamic *> actors;
    std::vector<float> poses;
};

struct GalaceanScene {
    PxSceneEvents events;
    PxScene *scene;
    PxSceneQueries queries;
    SceneBodyPoses poses;
    PxControllerManager *controllers = nullptr;

    explicit GalaceanScene(PxPhysics &physics) : scene(create(physics)), queries(scene) {}
    GalaceanScene(const GalaceanScene &) = delete;
    GalaceanScene &operator=(const GalaceanScene &) = delete;
    ~GalaceanScene() {
        if (controllers) controllers->release();
        if (scene) {
            auto *dispatcher = static_cast<PxDefaultCpuDispatcher *>(scene->getCpuDispatcher());
            scene->release();
            dispatcher->release();
        }
    }

private:
    PxScene *create(PxPhysics &physics) {
        PxSceneDesc desc(physics.getTolerancesScale());
        desc.gravity = PxVec3(0, -9.81f, 0);
        desc.filterShader = simulationFilterShader;
        desc.simulationEventCallback = &events;
        desc.flags |= PxSceneFlag::eENABLE_CCD;
        desc.userData = this;
        auto *dispatcher = PxDefaultCpuDispatcherCreate(0);
        if (!dispatcher) return nullptr;
        desc.cpuDispatcher = dispatcher;
        auto *result = desc.isValid() ? physics.createScene(desc) : nullptr;
        if (!result) dispatcher->release();
        return result;
    }
};

inline void releasePhysics(PxPhysics &physics) {
    PxScene *scene;
    while (physics.getScenes(&scene, 1))
        delete static_cast<GalaceanScene *>(scene->userData);
    physics.release();
}
