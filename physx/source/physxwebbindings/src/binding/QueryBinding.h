#pragma once

#include "../BindingHelper.h"
#include "PxPhysicsAPI.h"

#include <array>
#include <vector>

using namespace physx;

struct SceneQueryFilter : PxQueryFilterCallback {
    PxU32 layerMask;
    PxQueryHitType::Enum hitType;

    SceneQueryFilter(PxU32 mask, bool single)
        : layerMask(mask), hitType(single ? PxQueryHitType::eBLOCK : PxQueryHitType::eTOUCH) {}

    PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *shape, const PxRigidActor *,
                                   PxHitFlags &) override {
        const PxU32 group = shape->getSimulationFilterData().word0;
        return group < 32 && (layerMask & (1u << group)) ? hitType : PxQueryHitType::eNONE;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &hit) override {
        return static_cast<const PxLocationHit &>(hit).distance > 0 ? hitType : PxQueryHitType::eNONE;
    }
};

// Double precision preserves every 32-bit shape ID alongside the hit values
struct SceneQueryHit {
    double shapeID, distance, x, y, z, nx, ny, nz;

    template <typename Hit>
    explicit SceneQueryHit(const Hit &hit)
        : shapeID(getUUID(hit.shape)), distance(hit.distance), x(hit.position.x), y(hit.position.y), z(hit.position.z),
          nx(hit.normal.x), ny(hit.normal.y), nz(hit.normal.z) {}
};
static_assert(sizeof(SceneQueryHit) == 8 * sizeof(double), "Scene query hit layout must be packed");

template <typename Hit> struct CastCollector : PxHitCallback<Hit> {
    std::vector<SceneQueryHit> &hits;

    CastCollector(Hit *touches, PxU32 capacity, std::vector<SceneQueryHit> &results)
        : PxHitCallback<Hit>(touches, capacity), hits(results) {}

    PxAgain processTouches(const Hit *buffer, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            if (buffer[i].distance > 0) hits.emplace_back(buffer[i]);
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
    PxScene *_scene;
    // Queries are synchronous. Only the temporary touch buffers are shared across scenes.
    inline static std::array<PxRaycastHit, 32> _raycastTouches;
    inline static std::array<PxOverlapHit, 64> _overlapTouches;
    std::vector<SceneQueryHit> _hits;
    std::vector<PxU32> _shapeIDs;
    std::array<PxU32, 2> _result;

    template <typename T> uintptr_t publish(const T *values, PxU32 length) {
        if (!length) return 0;
        // The returned address points to two Uint32 lanes: element offset and length.
        _result = {static_cast<PxU32>(reinterpret_cast<uintptr_t>(values) / sizeof(T)), length};
        return reinterpret_cast<uintptr_t>(_result.data());
    }

    uintptr_t hitRange() {
        // Cast records are ID, distance, position.xyz, and normal.xyz.
        return publish(reinterpret_cast<const double *>(_hits.data()), static_cast<PxU32>(_hits.size() * 8));
    }

    static PxQueryFilterData castFilterData() {
        return PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER |
                                 PxQueryFlag::ePOSTFILTER);
    }

    uintptr_t castRay(const PxVec3 &origin, const PxVec3 &direction, PxReal distance, SceneQueryFilter filter) {
        if (distance > 3.4e38f) distance = 3.4e38f;
        _hits.clear();
        if (_scene && distance > 0 && PxIsFinite(distance) && origin.isFinite() && direction.isFinite() &&
            direction.magnitudeSquared() > 0) {
            const PxVec3 normalized = direction.getNormalized();
            PxQueryFilterData data = castFilterData();
            if (filter.hitType == PxQueryHitType::eTOUCH) {
                // Avoid a nested blocking query on overflow. NO_BLOCK overrides post-filter rejection,
                // so the collector rejects zero-distance hits instead.
                data.flags.clear(PxQueryFlag::ePOSTFILTER);
                data.flags |= PxQueryFlag::eNO_BLOCK;
                CastCollector<PxRaycastHit> result(_raycastTouches.data(), _raycastTouches.size(), _hits);
                _scene->raycast(origin, normalized, distance, result, PxHitFlag::eDEFAULT, data, &filter);
            } else {
                PxRaycastBuffer result;
                _scene->raycast(origin, normalized, distance, result, PxHitFlag::eDEFAULT, data, &filter);
                if (result.hasBlock) _hits.emplace_back(result.block);
            }
        }
        return hitRange();
    }

    uintptr_t castShape(const PxGeometry &geometry, const PxTransform &pose, const PxVec3 &direction, PxReal distance,
                        SceneQueryFilter filter) {
        if (distance > 3.4e38f) distance = 3.4e38f;
        _hits.clear();
        if (_scene && distance > 0 && PxIsFinite(distance) && pose.isSane() && direction.isFinite() &&
            direction.magnitudeSquared() > 0 && PxGeometryQuery::isValid(geometry)) {
            const PxVec3 normalized = direction.getNormalized();
            const PxQueryFilterData data = castFilterData();
            PxSweepBuffer result;
            _scene->sweep(geometry, pose, normalized, distance, result, PxHitFlag::eDEFAULT, data, &filter);
            if (result.hasBlock) _hits.emplace_back(result.block);
        }
        return hitRange();
    }

    uintptr_t collectOverlaps(const PxGeometry &geometry, const PxTransform &pose, SceneQueryFilter filter) {
        if (!_scene || !pose.isSane() || !PxGeometryQuery::isValid(geometry)) return 0;
        _shapeIDs.clear();
        OverlapCollector result(_overlapTouches.data(), _overlapTouches.size(), _shapeIDs);
        const PxQueryFilterData data(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER);
        _scene->overlap(geometry, pose, result, data, &filter);
        return publish(_shapeIDs.data(), static_cast<PxU32>(_shapeIDs.size()));
    }

    static PxQuat capsuleRotation(double x, double y, double z, double w) {
        // PhysX capsules extend along +X. Engine capsules extend along +Y.
        constexpr PxReal halfSqrt2 = 0.7071067811865475244f;
        return webRotation(x, y, z, w) * PxQuat(0, 0, halfSqrt2, halfSqrt2);
    }

public:
    explicit PxSceneQueries(PxScene *scene) : _scene(scene) {}

    void releaseMemory() {
        std::vector<SceneQueryHit>().swap(_hits);
        std::vector<PxU32>().swap(_shapeIDs);
    }

    uintptr_t actorShapeIDs(const PxRigidActor &actor) {
        const PxU32 count = actor.getNbShapes();
        _shapeIDs.clear();
        _shapeIDs.reserve(count);
        PxShape *shapes[16];
        for (PxU32 i = 0; i < count; i += 16) {
            const PxU32 n = actor.getShapes(shapes, 16, i);
            for (PxU32 j = 0; j < n; ++j) _shapeIDs.push_back(getUUID(shapes[j]));
        }
        return publish(_shapeIDs.data(), static_cast<PxU32>(_shapeIDs.size()));
    }

    uintptr_t raycast(PxReal ox, PxReal oy, PxReal oz, PxReal dx, PxReal dy, PxReal dz, PxReal distance,
                      PxU32 mask, bool all) {
        return castRay(PxVec3(ox, oy, oz), PxVec3(dx, dy, dz), distance, {mask, !all});
    }

    uintptr_t boxCast(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw, PxReal hx, PxReal hy,
                      PxReal hz, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castShape(PxBoxGeometry(hx, hy, hz), PxTransform(PxVec3(x, y, z), webRotation(qx, qy, qz, qw)),
                         PxVec3(dx, dy, dz), distance, {mask, true});
    }

    uintptr_t sphereCast(PxReal x, PxReal y, PxReal z, PxReal radius, PxReal dx, PxReal dy, PxReal dz, PxReal distance,
                         PxU32 mask) {
        return castShape(PxSphereGeometry(radius), PxTransform(PxVec3(x, y, z)), PxVec3(dx, dy, dz), distance,
                         {mask, true});
    }

    uintptr_t capsuleCast(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw, PxReal radius,
                          PxReal halfHeight, PxReal dx, PxReal dy, PxReal dz, PxReal distance, PxU32 mask) {
        return castShape(PxCapsuleGeometry(radius, halfHeight),
                         PxTransform(PxVec3(x, y, z), capsuleRotation(qx, qy, qz, qw)), PxVec3(dx, dy, dz), distance,
                         {mask, true});
    }

    uintptr_t overlapBox(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw, PxReal hx, PxReal hy,
                         PxReal hz, PxU32 mask) {
        return collectOverlaps(PxBoxGeometry(hx, hy, hz), PxTransform(PxVec3(x, y, z), webRotation(qx, qy, qz, qw)),
                               {mask, false});
    }

    uintptr_t overlapSphere(PxReal x, PxReal y, PxReal z, PxReal radius, PxU32 mask) {
        return collectOverlaps(PxSphereGeometry(radius), PxTransform(PxVec3(x, y, z)), {mask, false});
    }

    uintptr_t overlapCapsule(PxReal x, PxReal y, PxReal z, double qx, double qy, double qz, double qw, PxReal radius,
                             PxReal halfHeight, PxU32 mask) {
        return collectOverlaps(PxCapsuleGeometry(radius, halfHeight),
                               PxTransform(PxVec3(x, y, z), capsuleRotation(qx, qy, qz, qw)), {mask, false});
    }
};
