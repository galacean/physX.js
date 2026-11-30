#pragma once

#include "../BindingHelper.h"
#include "PxPhysicsAPI.h"
#include <emscripten/bind.h>
#include <algorithm>
#include <array>
#include <vector>

using namespace physx;
using namespace emscripten;

struct SceneQueryFilter : PxQueryFilterCallback {
    PxU32 layerMask;
    PxQueryHitType::Enum hitType;

    const std::vector<PxU32> *excluded;
    bool includeTriggers;

    SceneQueryFilter(PxU32 mask, bool single, const std::vector<PxU32> *excludedIds = nullptr, bool triggers = true)
        : layerMask(mask), hitType(single ? PxQueryHitType::eBLOCK : PxQueryHitType::eTOUCH),
          excluded(excludedIds), includeTriggers(triggers) {}

    PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *shape,
                                   const PxRigidActor *, PxHitFlags &) override {
        if (!isSceneQueryEnabled(*shape) || (!includeTriggers && (shape->getFlags() & PxShapeFlag::eTRIGGER_SHAPE))) {
            return PxQueryHitType::eNONE;
        }
        const PxFilterData data = shape->getSimulationFilterData();
        const PxU32 group = data.word0;
        return group < 32 && (layerMask & (1u << group)) &&
               (!excluded || std::find(excluded->begin(), excluded->end(), data.word1) == excluded->end())
            ? hitType : PxQueryHitType::eNONE;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &hit) override {
        return static_cast<const PxLocationHit &>(hit).distance > 0 ? hitType : PxQueryHitType::eNONE;
    }
};

static double getTriangleIndex(const PxQueryHit &hit) {
    if (hit.faceIndex == 0xffffffffu) return -1;
    switch (hit.shape->getGeometryType()) {
        case PxGeometryType::eTRIANGLEMESH: {
            PxTriangleMeshGeometry geometry;
            hit.shape->getTriangleMeshGeometry(geometry);
            const auto *remap = geometry.triangleMesh->getTrianglesRemap();
            return remap ? remap[hit.faceIndex] : hit.faceIndex;
        }
        case PxGeometryType::eHEIGHTFIELD:
            return hit.faceIndex;
        default:
            return -1;
    }
}

// Double precision preserves every 32-bit shape ID alongside the hit values
struct SceneQueryHit {
    double shapeID, distance, x, y, z, nx, ny, nz, triangleIndex;

    template <typename Hit>
    explicit SceneQueryHit(const Hit &hit)
        : shapeID(getUUID(hit.shape)), distance(hit.distance),
          x(hit.position.x), y(hit.position.y), z(hit.position.z),
          nx(hit.normal.x), ny(hit.normal.y), nz(hit.normal.z),
          triangleIndex(getTriangleIndex(hit)) {}
};
static_assert(sizeof(SceneQueryHit) == 9 * sizeof(double), "Scene query hit layout must be packed");

template <typename Hit>
struct CastCollector : PxHitCallback<Hit> {
    std::vector<SceneQueryHit> &hits;

    CastCollector(Hit *touches, PxU32 capacity, std::vector<SceneQueryHit> &results)
        : PxHitCallback<Hit>(touches, capacity), hits(results) {}

    PxAgain processTouches(const Hit *buffer, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            hits.emplace_back(buffer[i]);
        }
        return true;
    }
};

struct OverlapCollector : PxOverlapCallback {
    std::vector<PxU32> &shapeIDs;

    OverlapCollector(PxOverlapHit *touches, PxU32 capacity, std::vector<PxU32> &results)
        : PxOverlapCallback(touches, capacity), shapeIDs(results) {}

    PxAgain processTouches(const PxOverlapHit *buffer, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            shapeIDs.push_back(getUUID(buffer[i].shape));
        }
        return true;
    }
};

class PxSceneQueries {
    static constexpr PxU32 kTouchCount = 256;
    PxScene *_scene;
    std::array<PxRaycastHit, kTouchCount> _raycastTouches;
    std::vector<PxSweepHit> _sweepTouches;
    std::array<PxOverlapHit, kTouchCount> _overlapTouches;
    std::vector<SceneQueryHit> _hits;
    std::vector<PxU32> _shapeIDs;
    std::vector<PxU32> _excluded;
    std::array<PxU32, 2> _result;

    SceneQueryFilter makeFilter(PxU32 mask, bool single, bool includeTriggers, const val &excluded) {
        _excluded.clear();
        if (!excluded.isUndefined() && !excluded.isNull()) {
            const auto count = excluded["length"].as<unsigned>();
            for (unsigned i = 0; i < count; ++i) {
                _excluded.push_back(excluded[i].as<PxU32>());
            }
        }
        return SceneQueryFilter(mask, single, &_excluded, includeTriggers);
    }

    template <typename T>
    uintptr_t publish(const T *values, PxU32 length) {
        if (!length) return 0;
        // The returned address points to two Uint32 lanes: element offset and length.
        _result = {static_cast<PxU32>(reinterpret_cast<uintptr_t>(values) / sizeof(T)), length};
        return reinterpret_cast<uintptr_t>(_result.data());
    }

    uintptr_t hitRange() {
        // Cast records are ID, distance, position.xyz, normal.xyz and triangle index.
        return publish(reinterpret_cast<const double *>(_hits.data()), static_cast<PxU32>(_hits.size() * 9));
    }

    static PxHitFlags castHitFlags(bool hitBackfaces) {
        PxHitFlags flags = PxHitFlag::eDEFAULT;
        if (hitBackfaces) flags |= PxHitFlag::eMESH_BOTH_SIDES;
        return flags;
    }

    static PxQueryFilterData castFilterData() {
        return PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC |
                                 PxQueryFlag::ePREFILTER | PxQueryFlag::ePOSTFILTER);
    }

    uintptr_t castRay(const PxVec3 &origin, const PxVec3 &direction, PxReal distance,
                      SceneQueryFilter filter, bool hitBackfaces = false) {
        _hits.clear();
        if (_scene && distance > 0 && PxIsFinite(distance) && origin.isFinite() && direction.isFinite() &&
            direction.magnitudeSquared() > 0) {
            const PxVec3 normalized = direction.getNormalized();
            const PxHitFlags flags = castHitFlags(hitBackfaces);
            const PxQueryFilterData data = castFilterData();
            if (filter.hitType == PxQueryHitType::eTOUCH) {
                CastCollector<PxRaycastHit> result(_raycastTouches.data(), kTouchCount, _hits);
                _scene->raycast(origin, normalized, distance, result, flags, data, &filter);
            } else {
                PxRaycastBuffer result;
                _scene->raycast(origin, normalized, distance, result, flags, data, &filter);
                if (result.hasBlock) _hits.emplace_back(result.block);
            }
        }
        return hitRange();
    }

    uintptr_t castShape(const PxGeometry &geometry, const PxTransform &pose, const PxVec3 &direction,
                        PxReal distance, SceneQueryFilter filter, bool hitBackfaces = false) {
        _hits.clear();
        if (_scene && distance > 0 && PxIsFinite(distance) && pose.isSane() && direction.isFinite() &&
            direction.magnitudeSquared() > 0 && PxGeometryQuery::isValid(geometry)) {
            const PxVec3 normalized = direction.getNormalized();
            const PxHitFlags flags = castHitFlags(hitBackfaces);
            const PxQueryFilterData data = castFilterData();
            if (filter.hitType == PxQueryHitType::eTOUCH) {
                _sweepTouches.resize(kTouchCount);
                CastCollector<PxSweepHit> result(_sweepTouches.data(), kTouchCount, _hits);
                _scene->sweep(geometry, pose, normalized, distance, result, flags, data, &filter);
            } else {
                PxSweepBuffer result;
                _scene->sweep(geometry, pose, normalized, distance, result, flags, data, &filter);
                if (result.hasBlock) _hits.emplace_back(result.block);
            }
        }
        return hitRange();
    }

    bool queryOverlap(const PxGeometry &geometry, const PxTransform &pose, SceneQueryFilter &filter,
                      PxOverlapCallback &result, PxQueryFlags flags = {}) {
        if (!_scene || !pose.isSane() || !PxGeometryQuery::isValid(geometry)) return false;
        const PxQueryFilterData data(flags | PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);
        return _scene->overlap(geometry, pose, result, data, &filter);
    }

    uintptr_t collectOverlaps(const PxGeometry &geometry, const PxTransform &pose, SceneQueryFilter filter) {
        _shapeIDs.clear();
        OverlapCollector result(_overlapTouches.data(), kTouchCount, _shapeIDs);
        queryOverlap(geometry, pose, filter, result);
        return publish(_shapeIDs.data(), static_cast<PxU32>(_shapeIDs.size()));
    }

    static PxQuat capsuleRotation(double x, double y, double z, double w) {
        // PhysX capsules extend along +X. Engine capsules extend along +Y.
        constexpr PxReal halfSqrt2 = 0.7071067811865475244f;
        return webRotation(x, y, z, w) * PxQuat(0, 0, halfSqrt2, halfSqrt2);
    }

public:
    explicit PxSceneQueries(PxScene *scene) : _scene(scene) {}

    uintptr_t raycast(PxReal ox, PxReal oy, PxReal oz, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castRay(PxVec3(ox, oy, oz), PxVec3(dx, dy, dz), distance, {mask, true});
    }

    uintptr_t raycastAll(PxReal ox, PxReal oy, PxReal oz, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castRay(PxVec3(ox, oy, oz), PxVec3(dx, dy, dz), distance, {mask, false});
    }

    uintptr_t boxCast(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw,
                      PxReal hx, PxReal hy, PxReal hz, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castShape(PxBoxGeometry(hx, hy, hz), PxTransform(PxVec3(x, y, z), webRotation(qx, qy, qz, qw)),
                         PxVec3(dx, dy, dz), distance, {mask, true});
    }

    uintptr_t sphereCast(PxReal x, PxReal y, PxReal z, PxReal radius,
                         PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castShape(PxSphereGeometry(radius), PxTransform(PxVec3(x, y, z)), PxVec3(dx, dy, dz),
                         distance, {mask, true});
    }

    uintptr_t capsuleCast(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw,
                          PxReal radius, PxReal halfHeight, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castShape(PxCapsuleGeometry(radius, halfHeight), PxTransform(PxVec3(x, y, z), capsuleRotation(qx, qy, qz, qw)),
                         PxVec3(dx, dy, dz), distance, {mask, true});
    }

    uintptr_t overlapBox(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw,
                         PxReal hx, PxReal hy, PxReal hz, PxU32 mask) {
        return collectOverlaps(PxBoxGeometry(hx, hy, hz),
                               PxTransform(PxVec3(x, y, z), webRotation(qx, qy, qz, qw)), {mask, false});
    }

    uintptr_t overlapSphere(PxReal x, PxReal y, PxReal z, PxReal radius, PxU32 mask) {
        return collectOverlaps(PxSphereGeometry(radius), PxTransform(PxVec3(x, y, z)), {mask, false});
    }

    uintptr_t overlapCapsule(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw,
                             PxReal radius, PxReal halfHeight, PxU32 mask) {
        return collectOverlaps(PxCapsuleGeometry(radius, halfHeight),
                               PxTransform(PxVec3(x, y, z), capsuleRotation(qx, qy, qz, qw)), {mask, false});
    }

    uintptr_t raycastWithFilter(const PxVec3 &origin, const PxVec3 &direction, PxReal distance,
                                PxU32 layerMask, bool includeTriggers, const val &excluded, bool hitBackfaces) {
        return castRay(origin, direction, distance, makeFilter(layerMask, true, includeTriggers, excluded), hitBackfaces);
    }

    uintptr_t raycastAllWithFilter(const PxVec3 &origin, const PxVec3 &direction, PxReal distance,
                                   PxU32 layerMask, bool includeTriggers, const val &excluded, bool hitBackfaces) {
        return castRay(origin, direction, distance, makeFilter(layerMask, false, includeTriggers, excluded), hitBackfaces);
    }

    uintptr_t sweep(const PxGeometry &geometry, const PxTransform &pose, const PxVec3 &direction, PxReal distance,
                    PxU32 layerMask, bool includeTriggers, const val &excluded, bool hitBackfaces, bool all) {
        return castShape(geometry, pose, direction, distance, makeFilter(layerMask, !all, includeTriggers, excluded),
                         hitBackfaces);
    }

    uintptr_t overlap(const PxGeometry &geometry, const PxTransform &pose, PxU32 layerMask, bool includeTriggers,
                      const val &excluded) {
        return collectOverlaps(geometry, pose, makeFilter(layerMask, false, includeTriggers, excluded));
    }

    bool checkOverlap(const PxGeometry &geometry, const PxTransform &pose, PxU32 layerMask, bool includeTriggers,
                      const val &excluded) {
        PxOverlapBuffer result;
        auto filter = makeFilter(layerMask, false, includeTriggers, excluded);
        return queryOverlap(geometry, pose, filter, result, PxQueryFlag::eANY_HIT);
    }
};
