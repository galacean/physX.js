
#pragma once

#include <emscripten.h>
#include <emscripten/bind.h>
#include <vector>

#include "../BindingHelper.h"
#include "../SimulationFilterShader.h"
#include "PxPhysicsAPI.h"
#include "QueryBinding.h"

using namespace physx;
using namespace emscripten;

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
            if (info.type == PxConstraintExtIDs::eJOINT) {
                const auto *joint = static_cast<const PxJoint *>(info.externalReference);
                const auto id = static_cast<PxU32>(reinterpret_cast<uintptr_t>(joint->userData));
                if (id) record(JointBreak, id);
            }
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
                    contacts.insert(contacts.end(), {
                        point.position.x, point.position.y, point.position.z,
                        point.normal.x, point.normal.y, point.normal.z,
                        point.impulse.x, point.impulse.y, point.impulse.z, point.separation
                    });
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
    enum Kind : PxU32 {
        ContactBegin, ContactPersist, ContactEnd, TriggerBegin, TriggerEnd, JointBreak = 7
    };

    void record(Kind kind, PxU32 first, PxU32 second = 0, PxU32 count = 0, PxU32 offset = 0) {
        events.insert(events.end(), {kind, first, second, count, offset});
    }

    PxU32 header[3];
    std::vector<PxU32> events;
    std::vector<float> contacts;
    std::vector<PxContactPairPoint> contactPoints;
};

inline void releaseScene(PxScene &scene) {
    auto *dispatcher = static_cast<PxDefaultCpuDispatcher *>(scene.getCpuDispatcher());
    scene.release();
    dispatcher->release();
}

inline void releasePhysics(PxPhysics &physics) {
    PxScene *scene;
    while (physics.getScenes(&scene, 1)) releaseScene(*scene);
    physics.release();
}

inline PxScene *createScene(PxPhysics &physics, const PxSceneDesc &desc) {
    PxSceneDesc settings = desc;
    auto *dispatcher = PxDefaultCpuDispatcherCreate(0);
    if (!dispatcher) return nullptr;
    settings.cpuDispatcher = dispatcher;
    PxScene *scene = settings.isValid() ? physics.createScene(settings) : nullptr;
    if (!scene) dispatcher->release();
    return scene;
}

PxSceneDesc *getDefaultSceneDesc(const PxTolerancesScale &scale, PxSceneEvents *events) {
    auto *sceneDesc = new PxSceneDesc(scale);
    sceneDesc->gravity = PxVec3(0.0f, -9.81f, 0.0f);
    sceneDesc->filterShader = physx::simulationFilterShader;
    sceneDesc->simulationEventCallback = events;
    sceneDesc->flags |= PxSceneFlag::eENABLE_CCD;
    return sceneDesc;
}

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

EMSCRIPTEN_BINDINGS(physx_scene) {
    class_<SceneBodyPoses>("SceneBodyPoses")
            .constructor<>()
            .function("setActor", &SceneBodyPoses::setActor, allow_raw_pointers())
            .function("read", &SceneBodyPoses::read);

    function("getDefaultSceneDesc", &getDefaultSceneDesc, allow_raw_pointers()); // ✅
    // function("PxDefaultSimulationFilterShader", &PxDefaultSimulationFilterShader, allow_raw_pointers());

    function("setGroup", &physx::setGroup, allow_raw_pointers());

    class_<PxSceneEvents>("PxSceneEvents")
            .constructor<>()
            .function("step", &PxSceneEvents::step)
            .function("releaseMemory", &PxSceneEvents::releaseMemory);

    class_<PxSceneDesc>("PxSceneDesc")
#if PX_SUPPORT_PVD
            .constructor<PxTolerancesScale>()
#endif
            .property("gravity", &PxSceneDesc::gravity)
            .function("setKinematicPairs", optional_override([](PxSceneDesc &desc, bool kineKine, bool staticKine) {
                          desc.kineKineFilteringMode = kineKine ? PxPairFilteringMode::eKEEP : PxPairFilteringMode::eDEFAULT;
                          desc.staticKineFilteringMode = staticKine ? PxPairFilteringMode::eKEEP : PxPairFilteringMode::eDEFAULT;
                      }));

    // class_<PxSceneFlags>("PxSceneFlags");
    // enum_<PxSceneFlag::Enum>("PxSceneFlag")
    //         .value("eENABLE_ACTIVE_ACTORS ", PxSceneFlag::Enum::eENABLE_ACTIVE_ACTORS)
    //         .value("eENABLE_CCD", PxSceneFlag::Enum::eENABLE_CCD)
    //         .value("eDISABLE_CCD_RESWEEP", PxSceneFlag::Enum::eDISABLE_CCD_RESWEEP)
    //         .value("eADAPTIVE_FORCE", PxSceneFlag::Enum::eADAPTIVE_FORCE)
    //         .value("eENABLE_PCM", PxSceneFlag::Enum::eENABLE_PCM)
    //         .value("eDISABLE_CONTACT_REPORT_BUFFER_RESIZE", PxSceneFlag::Enum::eDISABLE_CONTACT_REPORT_BUFFER_RESIZE)
    //         .value("eDISABLE_CONTACT_CACHE", PxSceneFlag::Enum::eDISABLE_CONTACT_CACHE)
    //         .value("eREQUIRE_RW_LOCK", PxSceneFlag::Enum::eREQUIRE_RW_LOCK)
    //         .value("eENABLE_STABILIZATION", PxSceneFlag::Enum::eENABLE_STABILIZATION)
    //         .value("eENABLE_AVERAGE_POINT", PxSceneFlag::Enum::eENABLE_AVERAGE_POINT)
    //         .value("eEXCLUDE_KINEMATICS_FROM_ACTIVE_ACTORS", PxSceneFlag::Enum::eEXCLUDE_KINEMATICS_FROM_ACTIVE_ACTORS)
    //         .value("eENABLE_ENHANCED_DETERMINISM", PxSceneFlag::Enum::eENABLE_ENHANCED_DETERMINISM)
    //         .value("eENABLE_FRICTION_EVERY_ITERATION", PxSceneFlag::Enum::eENABLE_FRICTION_EVERY_ITERATION);

    /** PhysXPhysicsManager ✅ */
    class_<PxScene>("PxScene")
            .function("setContactEventEnabled", &PxSetSceneContactEventsEnabled)
            .function("getGroupCollisionFlag", &physx::getGroupCollisionFlag)
            .function("setGroupCollisionFlag", &physx::setGroupCollisionFlag)
            .function("setGravity", &PxScene::setGravity)  // ✅
            // .function("getGravity", &PxScene::getGravity)
            .function("addActor", &PxScene::addActor, allow_raw_pointers())        // ✅
            .function("removeActor", &PxScene::removeActor, allow_raw_pointers())  // ✅
            // .function("getScenePvdClient", &PxScene::getScenePvdClient, allow_raw_pointers())
            // .function("getActors", &PxScene::getActors, allow_raw_pointers())
            // .function("setVisualizationCullingBox", &PxScene::setVisualizationCullingBox)
            // .function("collide",
            //           optional_override([](PxScene &scene, PxReal elapsedTime) { scene.collide(elapsedTime); }))
            // .function("fetchCollision", &PxScene::fetchCollision)
            // .function("advance", optional_override([](PxScene &scene) { scene.advance(); }))
#if PX_SUPPORT_PVD
            .function("fetchResults", optional_override([](PxScene &scene, bool block) {
                          // fetchResults uses an out pointer
                          // which embind can't represent
                          // so let's override.
                          bool fetched = scene.fetchResults(block);
                          return fetched;
                      }))  // ✅
            .function("simulate", optional_override([](PxScene &scene, PxReal elapsedTime, bool controlSimulation) {
                          if (PxIsFinite(elapsedTime) && elapsedTime > 0.0f) {
                              scene.simulate(elapsedTime, nullptr, nullptr, 0, controlSimulation);
                          }
                      }))  // ✅
#endif
            .function("createControllerManager",
                      optional_override([](PxScene &scene) { return PxCreateControllerManager(scene); }),
                      allow_raw_pointers())  // ✅
            .function("release", &releaseScene); // ✅
    class_<PxSceneQueries>("PxSceneQueries")
            .constructor(optional_override([](PxScene *scene) { return new PxSceneQueries(scene); }), allow_raw_pointers())
            .function("raycast", &PxSceneQueries::raycast)
            .function("raycastAll", &PxSceneQueries::raycastAll)
            .function("boxCast", &PxSceneQueries::boxCast)
            .function("sphereCast", &PxSceneQueries::sphereCast)
            .function("capsuleCast", &PxSceneQueries::capsuleCast)
            .function("overlapBox", &PxSceneQueries::overlapBox)
            .function("overlapSphere", &PxSceneQueries::overlapSphere)
            .function("overlapCapsule", &PxSceneQueries::overlapCapsule);
}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxScene>(PxScene *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
