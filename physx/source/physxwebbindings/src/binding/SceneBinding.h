
#pragma once

#include <emscripten.h>
#include <emscripten/bind.h>
#include <cstddef>
#include <vector>

#include "../BindingHelper.h"
#include "../SimulationFilterShader.h"
#include "ContactModificationBinding.h"
#include "PxPhysicsAPI.h"
#include "QueryBinding.h"

using namespace physx;
using namespace emscripten;

inline bool setDebugVisualization(PxScene &scene, double flags, PxReal scale) {
    using Parameter = PxVisualizationParameter;
    constexpr Parameter::Enum categories[] = {
        Parameter::eCOLLISION_SHAPES, Parameter::eCOLLISION_AABBS, Parameter::eCONTACT_POINT,
        Parameter::eCONTACT_NORMAL, Parameter::eJOINT_LOCAL_FRAMES, Parameter::eJOINT_LIMITS
    };
    constexpr PxU32 count = sizeof(categories) / sizeof(categories[0]);
    PxU32 mask;
    if (!tryParseIntRange(flags, 0, (1u << count) - 1, mask) || !PxIsFinite(scale) ||
        scale < 0.0f || !PxIsSceneSimulationIdle(scene)) {
        return false;
    }
    for (PxU32 i = 0; i < count; ++i) {
        scene.setVisualizationParameter(categories[i], (mask & (1u << i)) ? 1.0f : 0.0f);
    }
    return scene.setVisualizationParameter(Parameter::eSCALE, mask ? scale : 0.0f);
}

inline val getDebugLines(PxScene &scene) {
    // Each endpoint is stored as three Float32 coordinates followed by an ARGB word.
    static_assert(sizeof(PxDebugLine) == 32 && offsetof(PxDebugLine, color0) == 12 &&
                  offsetof(PxDebugLine, pos1) == 16 && offsetof(PxDebugLine, color1) == 28);
    if (!PxIsSceneSimulationIdle(scene)) return val::null();
    const auto &buffer = scene.getRenderBuffer();
    const size_t bytes = buffer.getNbLines() * sizeof(PxDebugLine);
    if (!bytes) return val::null();
    return val(typed_memory_view(bytes, reinterpret_cast<const PxU8 *>(buffer.getLines())));
}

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

    void onWake(PxActor **actors, PxU32 count) override {
        recordBodyEvents(actors, count, BodyWake);
    }

    void onSleep(PxActor **actors, PxU32 count) override {
        recordBodyEvents(actors, count, BodySleep);
    }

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
        ContactBegin, ContactPersist, ContactEnd, TriggerBegin, TriggerEnd, BodySleep, BodyWake, JointBreak
    };

    void record(Kind kind, PxU32 first, PxU32 second = 0, PxU32 count = 0, PxU32 offset = 0) {
        events.insert(events.end(), {kind, first, second, count, offset});
    }

    void recordBodyEvents(PxActor **actors, PxU32 count, Kind kind) {
        for (PxU32 i = 0; i < count; ++i) {
            const auto id = static_cast<PxU32>(reinterpret_cast<uintptr_t>(actors[i]->userData));
            if (id) record(kind, id);
        }
    }

    PxU32 header[3];
    std::vector<PxU32> events;
    std::vector<float> contacts;
    std::vector<PxContactPairPoint> contactPoints;
};

inline void releaseDefaultCpuDispatcher(PxCpuDispatcher *dispatcher) {
    static_cast<PxDefaultCpuDispatcher *>(dispatcher)->release();
}

inline PxScene *createSceneWithOwnedDispatcher(PxPhysics &physics, const PxSceneDesc &desc) {
    const PxTolerancesScale &physicsScale = physics.getTolerancesScale();
    const PxTolerancesScale &descScale = desc.getTolerancesScale();
    if (!desc.filterShader || descScale.length != physicsScale.length || descScale.speed != physicsScale.speed) {
        return nullptr;
    }

    PxSceneDesc descCopy = desc;
    PxDefaultCpuDispatcher *ownedDispatcher = nullptr;
    if (!descCopy.cpuDispatcher) {
        const PxU32 numThreads = static_cast<PxU32>(reinterpret_cast<uintptr_t>(descCopy.userData));
        descCopy.userData = nullptr;
        ownedDispatcher = PxDefaultCpuDispatcherCreate(numThreads);
        descCopy.cpuDispatcher = ownedDispatcher;
    }

    PxScene *scene = descCopy.isValid() ? physics.createScene(descCopy) : nullptr;
    if (!scene) {
        if (ownedDispatcher) {
            ownedDispatcher->release();
        }
        return nullptr;
    }
    if (ownedDispatcher) {
        PxSetSceneOwnedCpuDispatcher(*scene, ownedDispatcher, &releaseDefaultCpuDispatcher);
    }
    return scene;
}

PxSceneDesc *getDefaultSceneDesc(PxTolerancesScale &scale, int numThreads, PxSceneEvents *events) {
    auto *sceneDesc = new PxSceneDesc(scale);
    sceneDesc->gravity = PxVec3(0.0f, -9.81f, 0.0f);
    // Defer dispatcher allocation to createSceneWithOwnedDispatcher so each scene owns its own dispatcher even when
    // a single PxSceneDesc is reused across multiple createScene calls or discarded unused.
    sceneDesc->cpuDispatcher = nullptr;
    sceneDesc->userData = reinterpret_cast<void *>(static_cast<uintptr_t>(numThreads > 0 ? numThreads : 0));
    sceneDesc->filterShader = physx::simulationFilterShader;
    sceneDesc->simulationEventCallback = events;
    sceneDesc->flags |= PxSceneFlag::eENABLE_CCD;
    return sceneDesc;
}

inline bool getGroupCollisionFlagBinding(const PxScene &scene, double group1, double group2) {
    PxU32 g1 = 0;
    PxU32 g2 = 0;
    if (!tryParseCollisionGroup(group1, g1) || !tryParseCollisionGroup(group2, g2)) {
        return false;
    }
    return physx::getGroupCollisionFlag(scene, g1, g2);
}

inline void setGroupCollisionFlagBinding(PxScene &scene, double group1, double group2, bool enable) {
    PxU32 g1 = 0;
    PxU32 g2 = 0;
    if (tryParseCollisionGroup(group1, g1) && tryParseCollisionGroup(group2, g2)) {
        physx::setGroupCollisionFlag(scene, g1, g2, enable);
    }
}

inline PxU16 getGroupBinding(const PxActor *actor) {
    return actor ? physx::getGroup(*actor) : 0;
}

inline void setGroupBinding(PxActor *actor, double collisionGroup) {
    PxU32 group = 0;
    if (!actor || !tryParseCollisionGroup(collisionGroup, group)) {
        return;
    }
    physx::setGroup(*actor, group);
}

// Slots follow the Engine's parent-first Rigidbody writeback order.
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

    function("getGroup", &getGroupBinding, allow_raw_pointers());
    function("setGroup", &setGroupBinding, allow_raw_pointers());

    class_<PxSceneEvents>("PxSceneEvents")
            .constructor<>()
            .function("step", &PxSceneEvents::step)
            .function("releaseMemory", &PxSceneEvents::releaseMemory);

    class_<PxContactModificationCallback>("PxContactModificationCallback")
            .constructor<val>()
            .property("pairCount", &PxContactModificationCallback::getPairCount)
            .property("isCCD", &PxContactModificationCallback::isCCD)
            .function("getColliderId", &PxContactModificationCallback::getColliderId)
            .function("getContactCount", &PxContactModificationCallback::getContactCount)
            .function("getPoint", &PxContactModificationCallback::getPoint)
            .function("getNormal", &PxContactModificationCallback::getNormal)
            .function("setPoint", &PxContactModificationCallback::setPoint)
            .function("setNormal", &PxContactModificationCallback::setNormal)
            .function("ignoreContact", &PxContactModificationCallback::ignoreContact)
            .function("setMaxImpulse", &PxContactModificationCallback::setMaxImpulse)
            .function("setRestitution", &PxContactModificationCallback::setRestitution)
            .function("getSeparation", &PxContactModificationCallback::getSeparation)
            .function("setSeparation", &PxContactModificationCallback::setSeparation)
            .function("setTargetVelocity", &PxContactModificationCallback::setTargetVelocity)
            .function("setStaticFriction", optional_override([](const PxContactModificationCallback &batch,
                        double pair, double contact, PxReal value) {
                          batch.setFriction(pair, contact, value, &PxContactSet::setStaticFriction);
                      }))
            .function("setDynamicFriction", optional_override([](const PxContactModificationCallback &batch,
                        double pair, double contact, PxReal value) {
                          batch.setFriction(pair, contact, value, &PxContactSet::setDynamicFriction);
                      }))
            .function("setInverseMassScale", &PxContactModificationCallback::setInverseMassScale)
            .function("setInverseInertiaScale", &PxContactModificationCallback::setInverseInertiaScale);

    class_<PxSceneDesc>("PxSceneDesc")
            .constructor<PxTolerancesScale>()
            .property("gravity", &PxSceneDesc::gravity)
            .property("bounceThresholdVelocity", &PxSceneDesc::bounceThresholdVelocity)
            .function("setSolverType", optional_override([](PxSceneDesc &desc, bool useTgs) {
                          desc.solverType = useTgs ? PxSolverType::eTGS : PxSolverType::ePGS;
                      }))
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
            .function("setContactModificationCallback", &PxContactModificationCallback::setSceneCallback,
                      allow_raw_pointers())
            .function("setDebugVisualization", &setDebugVisualization)
            .function("getDebugLines", &getDebugLines)
            .function("shiftOrigin", optional_override([](PxScene &scene, const PxVec3 &offset) {
                          if (!offset.isFinite() || !PxIsSceneSimulationIdle(scene)) return false;
                          scene.shiftOrigin(offset);
                          return true;
                      }))
            .function("getGroupCollisionFlag", &getGroupCollisionFlagBinding)
            .function("setGroupCollisionFlag", &setGroupCollisionFlagBinding)
            .function("setPairIgnored", &physx::setPairIgnored)
            .function("removeIgnoredPairs", &physx::removeIgnoredPairs)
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
            .function("createControllerManager",
                      optional_override([](PxScene &scene) { return PxCreateControllerManager(scene); }),
                      allow_raw_pointers())  // ✅
            .function("release", &PxScene::release); // ✅
    class_<PxSceneQueries>("PxSceneQueries")
            .constructor(optional_override([](PxScene *scene) { return new PxSceneQueries(scene); }), allow_raw_pointers())
            .function("raycast", &PxSceneQueries::raycast)
            .function("raycastAll", &PxSceneQueries::raycastAll)
            .function("boxCast", &PxSceneQueries::boxCast)
            .function("sphereCast", &PxSceneQueries::sphereCast)
            .function("capsuleCast", &PxSceneQueries::capsuleCast)
            .function("overlapBox", &PxSceneQueries::overlapBox)
            .function("overlapSphere", &PxSceneQueries::overlapSphere)
            .function("overlapCapsule", &PxSceneQueries::overlapCapsule)
            .function("raycastWithFilter", &PxSceneQueries::raycastWithFilter)
            .function("raycastAllWithFilter", &PxSceneQueries::raycastAllWithFilter)
            .function("sweep", &PxSceneQueries::sweep)
            .function("overlap", &PxSceneQueries::overlap)
            .function("checkOverlap", &PxSceneQueries::checkOverlap);
}

namespace emscripten {
namespace internal {
template <>
void raw_destructor<PxScene>(PxScene *) { /* do nothing */
}

}  // namespace internal
}  // namespace emscripten
