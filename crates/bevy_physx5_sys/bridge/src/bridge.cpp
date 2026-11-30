// bevy_physx5 bridge implementation. See bpx_bridge.h for the contract.
//
// SPDX-License-Identifier: MIT OR Apache-2.0

#include "bpx_bridge.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <new>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "PxPhysicsAPI.h"
#include "vehicle/PxVehicleAPI.h"
#include "extensions/PxRemeshingExt.h"
#include "extensions/PxTetMakerExt.h"

#if PX_SUPPORT_OMNI_PVD
#include "omni_pvd.h"
#endif

#if PX_SUPPORT_GPU_PHYSX
#include <filesystem>
#include <string>

#include "direct_gpu.h"
#include "extensions/PxCudaHelpersExt.h"
#include "extensions/PxDeformableSurfaceExt.h"
#include "PxParticleBuffer.h"
#include "PxPBDMaterial.h"
#include "PxPBDParticleSystem.h"
#include "PxDeformableVolume.h"
#include "PxDeformableVolumeMaterial.h"
#include "extensions/PxDeformableVolumeExt.h"
#include "extensions/PxTetrahedronMeshExt.h"
#endif

using namespace physx;

static_assert(sizeof(void*) == 8, "bevy_physx5 supports 64-bit targets only");
static_assert(sizeof(BpxVec3) == sizeof(PxVec3), "BpxVec3 layout");
static_assert(sizeof(BpxQuat) == sizeof(PxQuat), "BpxQuat layout");
static_assert(sizeof(BpxDebugLine) == sizeof(PxDebugLine) && offsetof(BpxDebugLine, end) == offsetof(PxDebugLine, pos1),
              "BpxDebugLine layout");

namespace {

// ---------------------------------------------------------------------------
// Conversions and validation
// ---------------------------------------------------------------------------

PxVec3 toPx(const BpxVec3& v) { return PxVec3(v.x, v.y, v.z); }
BpxVec3 fromPx(const PxVec3& v) { return BpxVec3{v.x, v.y, v.z}; }

PxTransform toPx(const BpxTransform& t) {
    return PxTransform(toPx(t.translation), PxQuat(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w));
}

BpxTransform fromPx(const PxTransform& t) {
    return BpxTransform{BpxQuat{t.q.x, t.q.y, t.q.z, t.q.w}, fromPx(t.p)};
}

bool isFinite(float v) { return std::isfinite(v); }
bool isFinite(const BpxVec3& v) { return isFinite(v.x) && isFinite(v.y) && isFinite(v.z); }
bool isPositive(float v) { return isFinite(v) && v > 0.0f; }

void copyTruncated(char* dst, size_t capacity, const char* src) {
    if (capacity == 0) return;
    if (src == nullptr) src = "";
    size_t len = std::strlen(src);
    if (len >= capacity) len = capacity - 1;
    std::memcpy(dst, src, len);
    dst[len] = '\0';
}

// ---------------------------------------------------------------------------
// Error queue: PhysX may report from any thread, Rust drains it later.
// ---------------------------------------------------------------------------

class ErrorQueue final : public PxErrorCallback {
public:
    static constexpr size_t kCapacity = 256;

    void reportError(PxErrorCode::Enum code, const char* message, const char* file, int line) override {
        std::lock_guard<std::mutex> lock(mMutex);
        if (mReports.size() >= kCapacity) {
            mReports.pop_front();
            ++mDropped;
        }
        BpxErrorReport report;
        report.code = static_cast<uint32_t>(code);
        report.line = line < 0 ? 0u : static_cast<uint32_t>(line);
        report.dropped_before = mDropped;
        mDropped = 0;
        copyTruncated(report.message, sizeof(report.message), message);
        copyTruncated(report.file, sizeof(report.file), file);
        mReports.push_back(report);
    }

    bool pop(BpxErrorReport* out) {
        std::lock_guard<std::mutex> lock(mMutex);
        if (mReports.empty()) return false;
        *out = mReports.front();
        mReports.pop_front();
        return true;
    }

private:
    std::mutex mMutex;
    std::deque<BpxErrorReport> mReports;
    uint32_t mDropped = 0;
};

// ---------------------------------------------------------------------------
// Simulation events: called inside fetchResults() on the stepping thread, buffered
// for Rust to drain after the step.
// ---------------------------------------------------------------------------

uint64_t userData(const void* p) { return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p)); }

// Replaced between simulations and read by PhysX workers during simulation.
class PairRules final : public PxContactModifyCallback,
                        public PxCCDContactModifyCallback {
    struct Rule {
        BpxColliderRule contact;
        std::vector<uint64_t> exclusions;
    };
    std::unordered_map<uint64_t, Rule> rules;
    std::unordered_map<uint32_t, BpxShapeIdentity> identities;

    const Rule* lookup(const PxShape* shape) const {
        if (shape == nullptr) return nullptr;
        const auto it = rules.find(userData(shape->userData));
        return it == rules.end() ? nullptr : &it->second;
    }

    bool excludes(uint32_t source, uint32_t target) const {
        const auto from = identities.find(source);
        const auto to = identities.find(target);
        if (from == identities.end() || to == identities.end()) return false;
        const auto rule = rules.find(from->second.collider);
        if (rule == rules.end()) return false;
        const auto& excluded = rule->second.exclusions;
        return std::binary_search(excluded.begin(), excluded.end(), to->second.collider) ||
               std::binary_search(excluded.begin(), excluded.end(), to->second.body);
    }

    static bool allowsContact(const BpxColliderRule* rule, const PxContactModifyPair& pair,
                              PxU32 point, PxU32 owner, bool swept) {
        if (rule == nullptr || !(rule->flags & BPX_CONTACT_RULE_ONE_WAY)) return true;
        const PxVec3 normal = toPx(rule->normal);
        // Swept normals have the opposite sign from the discrete contact normals.
        const PxVec3 outward = pair.contacts.getNormal(point) * ((owner == 0) != swept ? -1.0f : 1.0f);
        // In a sweep the reported pose can already be past the impact surface.
        return outward.dot(normal) >= rule->min_alignment &&
               (swept || (pair.transform[1 - owner].p - pair.transform[owner].p).dot(normal) >= 0.0f);
    }

    static void modify(PxContactModifyPair& pair, const BpxColliderRule* first,
                       const BpxColliderRule* second, bool swept) {
        // Average each property symmetrically if both sides override it.
        const uint32_t both = first && second ? first->flags & second->flags : 0;
        const uint32_t firstFlags = first ? first->flags : 0;
        const uint32_t flags = firstFlags | (second ? second->flags : 0);
        const auto value = [&](uint32_t flag, float BpxColliderRule::*field) {
            if (both & flag) return 0.5f * (first->*field) + 0.5f * (second->*field);
            return ((firstFlags & flag) ? first : second)->*field;
        };
        for (PxU32 i = 0; i < pair.contacts.size(); ++i) {
            if (!allowsContact(first, pair, i, 0, swept) || !allowsContact(second, pair, i, 1, swept)) {
                pair.contacts.ignore(i);
                continue;
            }
            if (flags & BPX_CONTACT_RULE_FRICTION) {
                pair.contacts.setStaticFriction(i, value(BPX_CONTACT_RULE_FRICTION, &BpxColliderRule::static_friction));
                pair.contacts.setDynamicFriction(i, value(BPX_CONTACT_RULE_FRICTION, &BpxColliderRule::dynamic_friction));
            }
            if (flags & BPX_CONTACT_RULE_RESTITUTION) {
                pair.contacts.setRestitution(i, value(BPX_CONTACT_RULE_RESTITUTION, &BpxColliderRule::restitution));
            }
        }
    }

    void modifyPairs(PxContactModifyPair* pairs, PxU32 count, bool swept) const {
        for (PxU32 i = 0; i < count; ++i) {
            PxContactModifyPair& pair = pairs[i];
            const Rule* first = lookup(pair.shape[0]);
            const Rule* second = lookup(pair.shape[1]);
            modify(pair, first ? &first->contact : nullptr, second ? &second->contact : nullptr, swept);
        }
    }

public:
    BpxStatus replace(const BpxColliderRule* entries, uint32_t count,
                      const uint64_t* exclusions, uint32_t exclusionCount,
                      const BpxShapeIdentity* shapes, uint32_t shapeCount) {
        if ((count && !entries) || (exclusionCount && !exclusions) || (shapeCount && !shapes)) {
            return BPX_ERR_INVALID_ARGUMENT;
        }
        decltype(rules) replacement;
        replacement.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            const BpxColliderRule& entry = entries[i];
            constexpr uint32_t knownFlags = BPX_CONTACT_RULE_FRICTION | BPX_CONTACT_RULE_RESTITUTION |
                                            BPX_CONTACT_RULE_ONE_WAY;
            if (entry.exclusion_start > exclusionCount ||
                entry.exclusion_count > exclusionCount - entry.exclusion_start ||
                (entry.flags & ~knownFlags)) return BPX_ERR_INVALID_ARGUMENT;
            if ((entry.flags & BPX_CONTACT_RULE_FRICTION) &&
                !(isFinite(entry.static_friction) && entry.static_friction >= 0 &&
                  isFinite(entry.dynamic_friction) && entry.dynamic_friction >= 0)) return BPX_ERR_INVALID_ARGUMENT;
            if ((entry.flags & BPX_CONTACT_RULE_RESTITUTION) &&
                !(entry.restitution >= 0 && entry.restitution <= 1)) return BPX_ERR_INVALID_ARGUMENT;
            if ((entry.flags & BPX_CONTACT_RULE_ONE_WAY) &&
                !(isFinite(entry.normal) && toPx(entry.normal).isNormalized() &&
                  entry.min_alignment >= 0 && entry.min_alignment <= 1)) return BPX_ERR_INVALID_ARGUMENT;
            Rule rule{entry, {}};
            if (entry.exclusion_count != 0) {
                const auto* start = exclusions + entry.exclusion_start;
                rule.exclusions.assign(start, start + entry.exclusion_count);
                std::sort(rule.exclusions.begin(), rule.exclusions.end());
            }
            if (!replacement.emplace(entry.collider, std::move(rule)).second) return BPX_ERR_INVALID_ARGUMENT;
        }
        decltype(identities) newIdentities;
        newIdentities.reserve(shapeCount);
        for (uint32_t i = 0; i < shapeCount; ++i) {
            const auto& shape = shapes[i];
            if (shape.filter_id == 0 || !newIdentities.emplace(shape.filter_id, shape).second) {
                return BPX_ERR_INVALID_ARGUMENT;
            }
        }
        rules.swap(replacement);
        identities.swap(newIdentities);
        return BPX_OK;
    }

    bool suppresses(const PxFilterData& a, const PxFilterData& b) const {
        return ((a.word2 & BPX_FILTER_EXCLUSIONS) && excludes(a.word3, b.word3)) ||
               ((b.word2 & BPX_FILTER_EXCLUSIONS) && excludes(b.word3, a.word3));
    }
    void onContactModify(PxContactModifyPair* const pairs, PxU32 count) override { modifyPairs(pairs, count, false); }
    void onCCDContactModify(PxContactModifyPair* const pairs, PxU32 count) override { modifyPairs(pairs, count, true); }
};

class SimulationEvents final : public PxSimulationEventCallback {
public:
    std::vector<BpxSleepEvent> sleep;
    std::vector<BpxContactEvent> contacts;
    std::vector<BpxContactPoint> points;
    std::vector<BpxTriggerEvent> triggers;
    std::vector<uint64_t> jointBreaks;

    // Shapes released since the last step, with their user data and their actor's.
    // PhysX reports lost touches of removed shapes with dangling pointers, so they are
    // resolved here instead. The first entry for an address wins: a later shape at the
    // same address was created after the step and cannot have touched anything.
    std::unordered_map<const PxShape*, std::pair<uint64_t, uint64_t>> removed;

    void clear() {
        sleep.clear();
        contacts.clear();
        points.clear();
        triggers.clear();
        jointBreaks.clear();
    }

    void recordRemoved(const PxShape* shape, const PxRigidActor& actor) {
        removed.emplace(shape, std::make_pair(userData(shape->userData), userData(actor.userData)));
    }

    void onSleep(PxActor** actors, PxU32 count) override { record(actors, count, 1); }
    void onWake(PxActor** actors, PxU32 count) override { record(actors, count, 0); }
    void onConstraintBreak(PxConstraintInfo* constraints, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            const PxConstraintInfo& info = constraints[i];
            if (info.type == PxConstraintExtIDs::eJOINT && info.externalReference != nullptr) {
                const auto* joint = static_cast<const PxJoint*>(info.externalReference);
                jointBreaks.push_back(userData(joint->userData));
            }
        }
    }
    void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}

    void onContact(const PxContactPairHeader&, const PxContactPair* pairs, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            const PxContactPair& pair = pairs[i];
            BpxContactEvent event{};
            resolve(pair.shapes[0], pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_0), event.collider0,
                    event.body0);
            resolve(pair.shapes[1], pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_1), event.collider1,
                    event.body1);
            if (pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_FOUND)) event.events |= BPX_CONTACT_STARTED;
            if (pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_PERSISTS)) event.events |= BPX_CONTACT_PERSISTED;
            if (pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_LOST)) event.events |= BPX_CONTACT_ENDED;
            if (event.events == 0) continue;

            event.point_start = static_cast<uint32_t>(points.size());
            if (pair.contactCount > 0 && pair.contactPoints != nullptr) {
                extracted.resize(pair.contactCount);
                const PxU32 n = pair.extractContacts(extracted.data(), pair.contactCount);
                for (PxU32 k = 0; k < n; ++k) {
                    const PxContactPairPoint& p = extracted[k];
                    points.push_back(BpxContactPoint{BpxVec3{p.position.x, p.position.y, p.position.z}, p.separation,
                                                     BpxVec3{p.normal.x, p.normal.y, p.normal.z}, p.impulse.dot(p.normal)});
                }
            }
            event.point_count = static_cast<uint32_t>(points.size()) - event.point_start;
            contacts.push_back(event);
        }
    }

    void onTrigger(PxTriggerPair* pairs, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) {
            const PxTriggerPair& pair = pairs[i];
            BpxTriggerEvent event{};
            resolve(pair.triggerShape, pair.flags.isSet(PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER), event.trigger,
                    event.trigger_body);
            resolve(pair.otherShape, pair.flags.isSet(PxTriggerPairFlag::eREMOVED_SHAPE_OTHER), event.other,
                    event.other_body);
            if (pair.status == PxPairFlag::eNOTIFY_TOUCH_FOUND) {
                event.entered = 1;
            } else if (pair.status != PxPairFlag::eNOTIFY_TOUCH_LOST) {
                continue;
            }
            triggers.push_back(event);
        }
    }

private:
    std::vector<PxContactPairPoint> extracted;

    void resolve(const PxShape* shape, bool wasRemoved, uint64_t& collider, uint64_t& body) const {
        if (wasRemoved) {
            const auto found = removed.find(shape);
            if (found != removed.end()) {
                collider = found->second.first;
                body = found->second.second;
            }
            return;
        }
        collider = userData(shape->userData);
        body = userData(shape->getActor()->userData);
    }

    void record(PxActor** actors, PxU32 count, uint32_t asleep) {
        for (PxU32 i = 0; i < count; ++i) {
            sleep.push_back(
                BpxSleepEvent{static_cast<uint64_t>(reinterpret_cast<uintptr_t>(actors[i]->userData)), asleep});
        }
    }
};

// Rigid bodies that respond to contacts.
bool isDynamic(PxFilterObjectAttributes attributes) {
    return PxGetFilterObjectType(attributes) == PxFilterObjectType::eRIGID_DYNAMIC &&
           !PxFilterObjectIsKinematic(attributes);
}

// Cloth, soft bodies and particles: they have no entity in their user data, so they
// collide but never report sensor or contact events.
bool isDeformable(PxFilterObjectAttributes attributes) {
    switch (PxGetFilterObjectType(attributes)) {
        case PxFilterObjectType::eDEFORMABLE_SURFACE:
        case PxFilterObjectType::eDEFORMABLE_VOLUME:
        case PxFilterObjectType::ePARTICLESYSTEM: return true;
        default: return false;
    }
}

bool layersInteract(const PxFilterData& a, const PxFilterData& b) {
    return (a.word0 & b.word1) != 0 && (b.word0 & a.word1) != 0;
}

// Filter data (BpxFilter): word0 memberships, word1 filters, word2 BPX_FILTER_* flags.
// Pairs are suppressed rather than killed, so that changed filter data can enable them
// again. Swept CCD is permitted everywhere; it only runs for bodies that enable it.
PxFilterFlags filterShader(PxFilterObjectAttributes attributes0, PxFilterData data0,
                           PxFilterObjectAttributes attributes1, PxFilterData data1, PxPairFlags& pairFlags,
                           const void* data, PxU32 dataSize) {
    if (!layersInteract(data0, data1)) return PxFilterFlag::eSUPPRESS;
    const PxU32 flags = data0.word2 | data1.word2;
    if ((flags & BPX_FILTER_EXCLUSIONS) && dataSize == sizeof(const PairRules*)) {
        const PairRules* rules;
        std::memcpy(&rules, data, sizeof(rules));
        if (rules->suppresses(data0, data1)) return PxFilterFlag::eSUPPRESS;
    }

    const bool trigger0 = PxFilterObjectIsTrigger(attributes0);
    const bool trigger1 = PxFilterObjectIsTrigger(attributes1);
    const bool deformable = isDeformable(attributes0) || isDeformable(attributes1);
    if (trigger0 && trigger1) return PxFilterFlag::eSUPPRESS;
    if (trigger0 || trigger1) {
        if (deformable) return PxFilterFlag::eSUPPRESS;
        pairFlags = PxPairFlag::eTRIGGER_DEFAULT;
        return PxFilterFlag::eDEFAULT;
    }
    if (deformable) {
        pairFlags = PxPairFlag::eCONTACT_DEFAULT;
        return PxFilterFlag::eDEFAULT;
    }

    if (isDynamic(attributes0) || isDynamic(attributes1)) {
        pairFlags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eDETECT_CCD_CONTACT;
        if (flags & BPX_FILTER_MODIFY_CONTACTS) pairFlags |= PxPairFlag::eMODIFY_CONTACTS;
    } else if (flags & (BPX_FILTER_EVENTS | BPX_FILTER_CONTACT_POINTS)) {
        // Kinematic and static bodies never respond, but may report touching.
        pairFlags = PxPairFlag::eDETECT_DISCRETE_CONTACT;
    } else {
        return PxFilterFlag::eSUPPRESS;
    }
    if (flags & BPX_FILTER_EVENTS) pairFlags |= PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_LOST;
    if (flags & BPX_FILTER_CONTACT_POINTS) {
        pairFlags |= PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS |
                     PxPairFlag::eNOTIFY_TOUCH_LOST | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    }
    return PxFilterFlag::eDEFAULT;
}

// Process-wide state. PhysX permits one foundation per process.
std::mutex gPhysicsMutex;
// Live mimic joints; PxPhysics cannot enumerate articulations to count them.
std::atomic<uint32_t> gMimicJoints{0};
// Live cloths and cloth pins, which PxPhysics does not count.
std::atomic<uint32_t> gCloths{0};
std::atomic<uint32_t> gClothPins{0};
// Live particle systems, which PxPhysics does not count.
std::atomic<uint32_t> gParticleSystems{0};
// Live soft bodies and their pins.
std::atomic<uint32_t> gSoftBodies{0};
std::atomic<uint32_t> gSoftBodyPins{0};
BpxPhysics* gPhysics = nullptr;
char gControllerProxy;

}  // namespace

// ---------------------------------------------------------------------------
// Opaque object definitions
// ---------------------------------------------------------------------------

struct BpxPhysics {
    PxDefaultAllocator allocator;
    ErrorQueue errors;
    PxFoundation* foundation = nullptr;
    PxPhysics* physics = nullptr;
    PxTolerancesScale scale;
    uint32_t refcount = 0;
    // Unit cylinder and cone hulls for controller companions, cooked on first use.
    std::mutex companionMutex;
    PxConvexMesh* companionMeshes[2] = {nullptr, nullptr};
#if PX_SUPPORT_OMNI_PVD
    PxOmniPvd* omniPvd = nullptr;
    bpx::OmniPvdFile capture{errors};

    void releaseOmniPvd() {
        if (omniPvd) omniPvd->release();
        capture.closeStream();
    }

    BpxStatus startCapture(const void* path) {
        if (!omniPvd) return BPX_ERR_CREATION_FAILED;
        OmniPvdWriter* writer = omniPvd->getWriter();
        if (!writer) return BPX_ERR_CREATION_FAILED;
        if (!capture.create(path)) return BPX_ERR_OMNI_PVD_IO;
        writer->setWriteStream(capture);
        if (omniPvd->startSampling() && capture.flush()) return BPX_OK;
        if (omniPvd->isSampling()) omniPvd->stopSampling();
        capture.closeStream();
        return capture.healthy() ? BPX_ERR_CREATION_FAILED : BPX_ERR_OMNI_PVD_IO;
    }
#endif

    // The caller has released any needed extensions and no scene remains.
    ~BpxPhysics() {
        for (PxConvexMesh* mesh : companionMeshes) {
            if (mesh) mesh->release();
        }
        if (physics) physics->release();
#if PX_SUPPORT_OMNI_PVD
        releaseOmniPvd();
#endif
        if (foundation) foundation->release();
    }
};

struct BpxScene {
    BpxPhysics* owner = nullptr;
    PxScene* scene = nullptr;
    PxDefaultCpuDispatcher* dispatcher = nullptr;
    PxControllerManager* controllers = nullptr;
    bool controllerFiltersChanged = false;
#if PX_SUPPORT_GPU_PHYSX
    PxCudaContextManager* cuda = nullptr;
    bpx::DirectGpu* directGpu = nullptr;
#endif
    void* scratch = nullptr;
    uint32_t scratchSize = 0;
    SimulationEvents events;
    PairRules pairRules;
};

namespace {
// PhysX controllers ignore convex-core geometry, so each cylinder or cone scene-query
// shape gets a companion: a query-only convex hull on the same actor. Companions are
// marked in word 3 of their query filter data, which no user query sets, so only
// controller queries (bpx_controller_move) find them. A companion's user data points
// to its primary shape.
constexpr PxU32 COMPANION_QUERY_BIT = 1u << 31;
constexpr PxU32 COMPANION_SIDES = 32;

bool isCompanion(const PxShape& shape) { return (shape.getQueryFilterData().word3 & COMPANION_QUERY_BIT) != 0; }

// The shape that a hit on `shape` stands for.
const PxShape& primaryShape(const PxShape& shape) {
    return isCompanion(shape) ? *static_cast<const PxShape*>(shape.userData) : shape;
}

PxShape* findCompanion(const PxRigidActor& actor, const PxShape& primary) {
    if (primary.getGeometry().getType() != PxGeometryType::eCONVEXCORE) return nullptr;
    PxShape* shapes[16];
    const PxU32 total = actor.getNbShapes();
    for (PxU32 start = 0; start < total; start += 16) {
        const PxU32 n = actor.getShapes(shapes, 16, start);
        for (PxU32 i = 0; i < n; ++i) {
            if (isCompanion(*shapes[i]) && shapes[i]->userData == &primary) return shapes[i];
        }
    }
    return nullptr;
}

// A unit cylinder or cone (height and radius 1) along X, centered like PxConvexCore.
PxConvexMesh* companionMesh(BpxPhysics& physics, bool cone) {
    std::lock_guard<std::mutex> lock(physics.companionMutex);
    PxConvexMesh*& mesh = physics.companionMeshes[cone ? 1 : 0];
    if (mesh != nullptr) return mesh;
    std::vector<PxVec3> points;
    for (PxU32 i = 0; i < COMPANION_SIDES; ++i) {
        const PxReal angle = PxTwoPi * static_cast<PxReal>(i) / static_cast<PxReal>(COMPANION_SIDES);
        points.push_back(PxVec3(-0.5f, PxCos(angle), PxSin(angle)));
        if (!cone) points.push_back(PxVec3(0.5f, PxCos(angle), PxSin(angle)));
    }
    if (cone) points.push_back(PxVec3(0.5f, 0.0f, 0.0f));
    PxConvexMeshDesc desc;
    desc.points.count = static_cast<PxU32>(points.size());
    desc.points.stride = sizeof(PxVec3);
    desc.points.data = points.data();
    desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;
    mesh = PxCreateConvexMesh(PxCookingParams(physics.scale), desc, physics.physics->getPhysicsInsertionCallback());
    return mesh;
}

// Adds the companion `primary` needs, if any; false if it cannot be created.
bool attachCompanion(PxRigidActor& actor, PxShape& primary, const BpxGeometry& g, const PxMaterial& material) {
    if (g.kind != BPX_GEOMETRY_CYLINDER && g.kind != BPX_GEOMETRY_CONE) return true;
    // Controllers skip triggers and shapes outside scene queries.
    const PxShapeFlags flags = primary.getFlags();
    if (!flags.isSet(PxShapeFlag::eSCENE_QUERY_SHAPE) || flags.isSet(PxShapeFlag::eTRIGGER_SHAPE)) return true;
    // Shapes exist only while the process-wide physics does.
    PxConvexMesh* mesh = gPhysics != nullptr ? companionMesh(*gPhysics, g.kind == BPX_GEOMETRY_CONE) : nullptr;
    if (mesh == nullptr) return false;
    const PxConvexMeshGeometry geometry(mesh, PxMeshScale(PxVec3(g.params[1], g.params[0], g.params[0])));
    PxShape* companion =
        PxRigidActorExt::createExclusiveShape(actor, geometry, material, PxShapeFlag::eSCENE_QUERY_SHAPE);
    if (companion == nullptr) return false;
    companion->setLocalPose(primary.getLocalPose());
    companion->userData = &primary;
    // Controllers filter layers by simulation filter data.
    companion->setSimulationFilterData(primary.getSimulationFilterData());
    companion->setQueryFilterData(PxFilterData(0, 0, 0, COMPANION_QUERY_BIT));
    return true;
}

bool hasTriangles(const PxShape& shape) {
    const PxGeometryType::Enum type = shape.getGeometry().getType();
    return type == PxGeometryType::eTRIANGLEMESH || type == PxGeometryType::eHEIGHTFIELD;
}

// The material index of internal triangle `face` of a triangle mesh or height field
// shape; 0 for a mesh without material indices.
uint32_t faceMaterial(const PxShape& shape, PxU32 face) {
    const PxGeometry& geometry = shape.getGeometry();
    PxMaterialTableIndex index = 0;
    if (geometry.getType() == PxGeometryType::eTRIANGLEMESH) {
        const PxTriangleMesh* mesh = static_cast<const PxTriangleMeshGeometry&>(geometry).triangleMesh;
        if (face < mesh->getNbTriangles()) index = mesh->getTriangleMaterialIndex(face);
    } else if (geometry.getType() == PxGeometryType::eHEIGHTFIELD) {
        index = static_cast<const PxHeightFieldGeometry&>(geometry).heightField->getTriangleMaterialIndex(face);
    }
    return index == 0xffff ? 0 : index;
}

// Cooking reorders mesh triangles; maps a triangle index of `shape` back to the
// order given to cooking.
uint32_t originalFace(const PxShape& shape, PxU32 face) {
    const PxGeometry& geometry = shape.getGeometry();
    if (geometry.getType() != PxGeometryType::eTRIANGLEMESH) return face;
    const PxTriangleMesh* mesh = static_cast<const PxTriangleMeshGeometry&>(geometry).triangleMesh;
    const PxU32* remap = mesh->getTrianglesRemap();
    return remap != nullptr && face < mesh->getNbTriangles() ? remap[face] : face;
}
}  // namespace

extern "C" BpxStatus bpx_scene_set_pair_rules(BpxScene* scene, const BpxColliderRule* rules,
                                             uint32_t rule_count, const uint64_t* exclusions,
                                             uint32_t exclusion_count, const BpxShapeIdentity* identities,
                                             uint32_t identity_count) {
    if (scene == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    return scene->pairRules.replace(rules, rule_count, exclusions, exclusion_count, identities, identity_count);
}

// BpxActor, BpxShape and BpxMaterial are never defined: they are the PhysX objects
// themselves, reinterpreted at the boundary.
namespace {
PxRigidActor* px(BpxActor* a) { return reinterpret_cast<PxRigidActor*>(a); }
const PxRigidActor* px(const BpxActor* a) { return reinterpret_cast<const PxRigidActor*>(a); }
PxMaterial* px(BpxMaterial* m) { return reinterpret_cast<PxMaterial*>(m); }
const PxMaterial* px(const BpxMaterial* m) { return reinterpret_cast<const PxMaterial*>(m); }
PxShape* px(BpxShape* s) { return reinterpret_cast<PxShape*>(s); }
PxFilterData toFilterData(const BpxFilter& f, uint32_t id) { return PxFilterData(f.memberships, f.filters, f.flags, id); }

bool isValid(const BpxTransform& t) { return toPx(t).isSane(); }

BpxScene* actorScene(const PxRigidActor& actor) {
    if (const PxScene* scene = actor.getScene()) return static_cast<BpxScene*>(scene->userData);
    return nullptr;
}

bool usesDirectGpu(const PxRigidActor& actor) { return bpx_scene_uses_direct_gpu(actorScene(actor)); }

#if PX_SUPPORT_GPU_PHYSX
bpx::DirectGpu* initializedDirectGpu(const PxRigidActor& actor) {
    const BpxScene* scene = actorScene(actor);
    if (scene != nullptr && scene->directGpu != nullptr && scene->directGpu->hasStepped()) return scene->directGpu;
    return nullptr;
}
#endif

bool combineMode(uint32_t value, PxCombineMode::Enum* out) {
    switch (value) {
        case BPX_COMBINE_AVERAGE: *out = PxCombineMode::eAVERAGE; return true;
        case BPX_COMBINE_MIN: *out = PxCombineMode::eMIN; return true;
        case BPX_COMBINE_MULTIPLY: *out = PxCombineMode::eMULTIPLY; return true;
        case BPX_COMBINE_MAX: *out = PxCombineMode::eMAX; return true;
        default: return false;
    }
}
}  // namespace

// ---------------------------------------------------------------------------
// Versions
// ---------------------------------------------------------------------------

extern "C" uint32_t bpx_bridge_abi_version(void) { return BPX_BRIDGE_ABI_VERSION; }

extern "C" uint32_t bpx_physx_version(void) { return PX_PHYSICS_VERSION; }

// ---------------------------------------------------------------------------
// Physics
// ---------------------------------------------------------------------------

namespace {
BpxStatus acquirePhysics(const BpxPhysicsDesc* desc, const void* capturePath,
                         BpxPhysics** out_physics, BpxStatus* captureStatus) {
    if (desc == nullptr || out_physics == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (!isPositive(desc->length_scale) || !isPositive(desc->speed_scale)) return BPX_ERR_INVALID_ARGUMENT;

    std::lock_guard<std::mutex> lock(gPhysicsMutex);

    if (gPhysics != nullptr) {
        if (gPhysics->scale.length != desc->length_scale || gPhysics->scale.speed != desc->speed_scale) {
            return BPX_ERR_INCOMPATIBLE;
        }
        ++gPhysics->refcount;
        *out_physics = gPhysics;
        if (captureStatus) *captureStatus = BPX_ERR_OMNI_PVD_BUSY;
        return BPX_OK;
    }

    BpxPhysics* state = new (std::nothrow) BpxPhysics();
    if (state == nullptr) return BPX_ERR_CREATION_FAILED;

    state->scale.length = desc->length_scale;
    state->scale.speed = desc->speed_scale;

    state->foundation = PxCreateFoundation(PX_PHYSICS_VERSION, state->allocator, state->errors);
    if (state->foundation == nullptr) {
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }

#if PX_SUPPORT_OMNI_PVD
    if (capturePath) state->omniPvd = PxCreateOmniPvd(*state->foundation);
    state->physics = PxCreatePhysics(PX_PHYSICS_VERSION, *state->foundation, state->scale,
                                     false, nullptr, state->omniPvd);
#else
    (void)capturePath;
    state->physics = PxCreatePhysics(PX_PHYSICS_VERSION, *state->foundation, state->scale);
#endif
    if (state->physics == nullptr) {
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }

    if (!PxInitExtensions(*state->physics, nullptr)) {
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }
    if (!PxInitVehicleExtension(*state->foundation)) {
        PxCloseExtensions();
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }

    if (captureStatus) {
#if PX_SUPPORT_OMNI_PVD
        *captureStatus = state->startCapture(capturePath);
#else
        *captureStatus = BPX_ERR_OMNI_PVD_UNAVAILABLE;
#endif
    }
    state->refcount = 1;
    gPhysics = state;
    *out_physics = state;
    return BPX_OK;
}
}  // namespace

extern "C" BpxStatus bpx_physics_acquire(const BpxPhysicsDesc* desc, BpxPhysics** out_physics) {
    return acquirePhysics(desc, nullptr, out_physics, nullptr);
}

extern "C" BpxStatus bpx_physics_acquire_with_omni_pvd(const BpxPhysicsDesc* desc, const void* capture_path,
                                                      BpxPhysics** out_physics, BpxStatus* out_capture_status) {
    if (!capture_path || !out_capture_status) return BPX_ERR_INVALID_ARGUMENT;
    return acquirePhysics(desc, capture_path, out_physics, out_capture_status);
}

extern "C" bool bpx_physics_omni_pvd_active(const BpxPhysics* physics) {
#if PX_SUPPORT_OMNI_PVD
    return physics && physics->omniPvd && physics->capture.healthy() && physics->omniPvd->isSampling();
#else
    (void)physics;
    return false;
#endif
}

extern "C" void bpx_physics_release(BpxPhysics* physics) {
    if (physics == nullptr) return;

    std::lock_guard<std::mutex> lock(gPhysicsMutex);
    if (physics != gPhysics || physics->refcount == 0) return;

    if (--physics->refcount > 0) return;

    PxCloseVehicleExtension();
    PxCloseExtensions();
    gPhysics = nullptr;
    delete physics;
}

extern "C" void bpx_physics_object_counts(const BpxPhysics* physics, BpxObjectCounts* out_counts) {
    if (out_counts == nullptr) return;
    *out_counts = BpxObjectCounts{};
    if (physics == nullptr || physics->physics == nullptr) return;

    const PxPhysics& p = *physics->physics;
    out_counts->scenes = p.getNbScenes();
    out_counts->shapes = p.getNbShapes();
    out_counts->materials = p.getNbMaterials();
    PxU32 companions = 0;
    for (const PxConvexMesh* mesh : physics->companionMeshes) companions += mesh != nullptr ? 1 : 0;
    out_counts->convex_meshes = p.getNbConvexMeshes() - companions;
    out_counts->triangle_meshes = p.getNbTriangleMeshes();
    out_counts->height_fields = p.getNbHeightFields();
    out_counts->constraints = p.getNbConstraints();
    out_counts->articulations = p.getNbArticulations();
    out_counts->mimic_joints = gMimicJoints.load(std::memory_order_relaxed);
    out_counts->aggregates = p.getNbAggregates();
    out_counts->cloths = gCloths.load(std::memory_order_relaxed);
    out_counts->cloth_pins = gClothPins.load(std::memory_order_relaxed);
    out_counts->cloth_materials = p.getNbDeformableSurfaceMaterials();
    out_counts->particle_systems = gParticleSystems.load(std::memory_order_relaxed);
    out_counts->particle_materials = p.getNbPBDMaterials();
    out_counts->soft_bodies = gSoftBodies.load(std::memory_order_relaxed);
    out_counts->soft_body_pins = gSoftBodyPins.load(std::memory_order_relaxed);
    out_counts->soft_body_materials = p.getNbDeformableVolumeMaterials();
}

extern "C" bool bpx_physics_pop_error(BpxPhysics* physics, BpxErrorReport* out_report) {
    if (physics == nullptr || out_report == nullptr) return false;
    return physics->errors.pop(out_report);
}

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------

extern "C" BpxStatus bpx_material_create(BpxPhysics* physics, const BpxMaterialDesc* desc,
                                         BpxMaterial** out_material) {
    if (physics == nullptr || desc == nullptr || out_material == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (!isFinite(desc->static_friction) || desc->static_friction < 0.0f || !isFinite(desc->dynamic_friction) ||
        desc->dynamic_friction < 0.0f || !isFinite(desc->restitution) || desc->restitution < 0.0f ||
        desc->restitution > 1.0f) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxCombineMode::Enum frictionCombine, restitutionCombine;
    if (!combineMode(desc->friction_combine, &frictionCombine) ||
        !combineMode(desc->restitution_combine, &restitutionCombine)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }

    PxMaterial* material =
        physics->physics->createMaterial(desc->static_friction, desc->dynamic_friction, desc->restitution);
    if (material == nullptr) return BPX_ERR_CREATION_FAILED;
    material->setFrictionCombineMode(frictionCombine);
    material->setRestitutionCombineMode(restitutionCombine);

    *out_material = reinterpret_cast<BpxMaterial*>(material);
    return BPX_OK;
}

extern "C" void bpx_material_release(BpxMaterial* material) {
    if (material != nullptr) px(material)->release();
}

// ---------------------------------------------------------------------------
// Scenes
// ---------------------------------------------------------------------------

#if PX_SUPPORT_GPU_PHYSX
namespace {
class GpuModule final : public PxGpuLoadHook {
public:
    GpuModule() {
        const char* path = std::getenv("PHYSX5_GPU_LIBRARY");
        if (path != nullptr && *path != '\0') {
            name = path;
        } else {
            std::error_code error;
            if (std::filesystem::is_regular_file(std::filesystem::u8path(BPX_GPU_MODULE), error)) {
                name = BPX_GPU_MODULE;
            } else {
#if PX_WINDOWS_FAMILY
                name = "PhysXGpu_64.dll";
#else
                name = "libPhysXGpu_64.so";
#endif
            }
        }
#if PX_WINDOWS_FAMILY
        // The SDK passes this to LoadLibraryA, which expects Windows separators.
        std::replace(name.begin(), name.end(), '/', '\\');
#endif
    }

    const char* getPhysXGpuDllName() const override { return name.c_str(); }

private:
    std::string name;
};

void tryGpuScene(BpxScene& state, PxSceneDesc desc, bool direct) {
    // The SDK's GPU loader writes process-wide function pointers.
    static std::mutex loader_mutex;
    std::lock_guard<std::mutex> lock(loader_mutex);
    static const GpuModule module;
    PxSetPhysXGpuLoadHook(&module);

    state.cuda = PxCreateCudaContextManager(*state.owner->foundation, PxCudaContextManagerDesc());
    if (state.cuda == nullptr) return;
    if (state.cuda->contextIsValid()) {
        desc.cudaContextManager = state.cuda;
        desc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
        if (direct) {
            desc.flags |= PxSceneFlag::eENABLE_DIRECT_GPU_API | PxSceneFlag::eDISABLE_SLEEPING;
            desc.flags.clear(PxSceneFlag::eENABLE_CCD);
            desc.flags.clear(PxSceneFlag::eENABLE_ACTIVE_ACTORS);
        }
        desc.broadPhaseType = PxBroadPhaseType::eGPU;
        if (desc.isValid()) {
            state.scene = state.owner->physics->createScene(desc);
            if (bpx_scene_uses_gpu(&state)) {
                if (!direct) return;
                if (state.scene->getFlags().isSet(PxSceneFlag::eENABLE_DIRECT_GPU_API)) {
                    state.directGpu = new (std::nothrow) bpx::DirectGpu(*state.cuda);
                    if (state.directGpu != nullptr) return;
                }
            }
            if (state.scene != nullptr) {
                state.scene->release();
                state.scene = nullptr;
            }
        }
    }
    state.cuda->release();
    state.cuda = nullptr;
}
}  // namespace
#endif

extern "C" BpxStatus bpx_scene_create(BpxPhysics* physics, const BpxSceneDesc* desc, BpxScene** out_scene) {
    if (physics == nullptr || desc == nullptr || out_scene == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (!isFinite(desc->gravity) || desc->gpu_mode > BPX_GPU_REQUIRED) return BPX_ERR_INVALID_ARGUMENT;

    PxSceneDesc sceneDesc(physics->physics->getTolerancesScale());
    sceneDesc.gravity = toPx(desc->gravity);
    sceneDesc.filterShader = filterShader;
    // Let the filter shader decide about kinematic pairs, so that sensors and event
    // reporting work for kinematic and static bodies.
    sceneDesc.kineKineFilteringMode = PxPairFilteringMode::eKEEP;
    sceneDesc.staticKineFilteringMode = PxPairFilteringMode::eKEEP;
    sceneDesc.flags |= PxSceneFlag::eENABLE_ACTIVE_ACTORS | PxSceneFlag::eENABLE_CCD;
    if (desc->flags & BPX_SCENE_FLAG_ENHANCED_DETERMINISM) sceneDesc.flags |= PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
    if (desc->flags & BPX_SCENE_FLAG_DISABLE_PCM) sceneDesc.flags &= ~PxSceneFlags(PxSceneFlag::eENABLE_PCM);
    if (isFinite(desc->bounce_threshold_velocity) && desc->bounce_threshold_velocity > 0.0f) {
        sceneDesc.bounceThresholdVelocity = desc->bounce_threshold_velocity;
    }

    switch (desc->solver) {
        case BPX_SOLVER_PGS: sceneDesc.solverType = PxSolverType::ePGS; break;
        case BPX_SOLVER_TGS: sceneDesc.solverType = PxSolverType::eTGS; break;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }

    switch (desc->broad_phase) {
        case BPX_BROAD_PHASE_PABP: sceneDesc.broadPhaseType = PxBroadPhaseType::ePABP; break;
        case BPX_BROAD_PHASE_ABP: sceneDesc.broadPhaseType = PxBroadPhaseType::eABP; break;
        case BPX_BROAD_PHASE_SAP: sceneDesc.broadPhaseType = PxBroadPhaseType::eSAP; break;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }

    BpxScene* state = new (std::nothrow) BpxScene();
    if (state == nullptr) return BPX_ERR_CREATION_FAILED;
    state->owner = physics;

    state->dispatcher = PxDefaultCpuDispatcherCreate(desc->worker_threads);
    if (state->dispatcher == nullptr) {
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }
    sceneDesc.cpuDispatcher = state->dispatcher;
    sceneDesc.simulationEventCallback = &state->events;
    // PhysX copies the constant block. The pointed-to rules live as long as the scene.
    const PairRules* pairRules = &state->pairRules;
    sceneDesc.filterShaderData = &pairRules;
    sceneDesc.filterShaderDataSize = sizeof(pairRules);
    sceneDesc.contactModifyCallback = &state->pairRules;
    sceneDesc.ccdContactModifyCallback = &state->pairRules;

    if (!sceneDesc.isValid()) {
        state->dispatcher->release();
        delete state;
        return BPX_ERR_INVALID_ARGUMENT;
    }

    // PhysX documents enhanced determinism for CPU simulation only.
#if PX_SUPPORT_GPU_PHYSX
    if (desc->gpu_mode != BPX_GPU_OFF && !(desc->flags & BPX_SCENE_FLAG_ENHANCED_DETERMINISM)) {
        tryGpuScene(*state, sceneDesc, (desc->flags & BPX_SCENE_FLAG_DIRECT_GPU) != 0);
    }
#endif
    if (state->scene == nullptr && desc->gpu_mode == BPX_GPU_REQUIRED) {
        bpx_scene_release(state);
        return BPX_ERR_GPU_UNAVAILABLE;
    }
    if (state->scene == nullptr) state->scene = physics->physics->createScene(sceneDesc);
    if (state->scene != nullptr) state->scene->userData = state;
    if (state->scene == nullptr) {
        state->dispatcher->release();
        delete state;
        return BPX_ERR_CREATION_FAILED;
    }

    if (desc->scratch_blocks > 0) {
        // PhysX requires 16-byte alignment and a multiple of 16 KiB.
        const size_t size = static_cast<size_t>(desc->scratch_blocks) * 16u * 1024u;
        state->scratch = physics->allocator.allocate(size, "bevy_physx5 scratch", __FILE__, __LINE__);
        if (state->scratch != nullptr) state->scratchSize = static_cast<uint32_t>(size);
    }

    *out_scene = state;
    return BPX_OK;
}

extern "C" bool bpx_scene_uses_gpu(const BpxScene* scene) {
    return scene != nullptr && scene->scene != nullptr &&
           scene->scene->getFlags().isSet(PxSceneFlag::eENABLE_GPU_DYNAMICS) &&
           scene->scene->getBroadPhaseType() == PxBroadPhaseType::eGPU;
}

extern "C" bool bpx_scene_uses_direct_gpu(const BpxScene* scene) {
#if PX_SUPPORT_GPU_PHYSX
    return scene != nullptr && scene->directGpu != nullptr;
#else
    (void)scene;
    return false;
#endif
}

namespace {
void deleteControllerData(PxController& controller);
}  // namespace

extern "C" void bpx_scene_release(BpxScene* scene) {
    if (scene == nullptr) return;
    if (scene->controllers != nullptr) {
        // The manager releases the remaining controllers but not their data.
        for (PxU32 i = 0; i < scene->controllers->getNbControllers(); ++i) {
            deleteControllerData(*scene->controllers->getController(i));
        }
        // The manager adjusts the foundation's reference count, which PhysX does not
        // synchronize; gPhysicsMutex serializes every change of it.
        std::lock_guard<std::mutex> lock(gPhysicsMutex);
        scene->controllers->release();
    }
    // The dispatcher must outlive the scene.
    if (scene->scene != nullptr) scene->scene->release();
    if (scene->dispatcher != nullptr) scene->dispatcher->release();
#if PX_SUPPORT_GPU_PHYSX
    delete scene->directGpu;
    if (scene->cuda != nullptr) scene->cuda->release();
#endif
    if (scene->scratch != nullptr) scene->owner->allocator.deallocate(scene->scratch);
    delete scene;
}

extern "C" BpxStatus bpx_scene_step(BpxScene* scene, float dt) {
    if (scene == nullptr || !isPositive(dt)) return BPX_ERR_INVALID_ARGUMENT;

#if PX_SUPPORT_GPU_PHYSX
    if (scene->directGpu != nullptr) {
        scene->directGpu->beginStep();
        if (!scene->directGpu->apply(*scene->scene)) return BPX_ERR_GPU_TRANSFER;
    }
#endif
    scene->events.clear();
    if (!scene->scene->simulate(dt, nullptr, scene->scratch, scene->scratchSize)) return BPX_ERR_SIMULATION;

    PxU32 errorState = 0;
    const bool fetched = scene->scene->fetchResults(true, &errorState);
    // Lost touches of removed shapes were reported during fetchResults.
    scene->events.removed.clear();
    // Build the query structures now, so that queries until the next step only read
    // and may run concurrently.
    scene->scene->flushQueryUpdates();
#if PX_SUPPORT_OMNI_PVD
    if (bpx_physics_omni_pvd_active(scene->owner)) {
        PxOmniPvd::ScopedExclusiveWriter lock(scene->owner->omniPvd);
        scene->owner->capture.flush();
    }
#endif
    if (!fetched || errorState != 0) return BPX_ERR_SIMULATION;
#if PX_SUPPORT_GPU_PHYSX
    if (scene->directGpu != nullptr) scene->directGpu->finishStep();
#endif
    return BPX_OK;
}

extern "C" uint32_t bpx_scene_rigid_actor_count(const BpxScene* scene) {
    if (scene == nullptr) return 0;
    const PxU32 proxies = scene->controllers != nullptr ? scene->controllers->getNbControllers() : 0;
    return scene->scene->getNbActors(PxActorTypeFlag::eRIGID_STATIC | PxActorTypeFlag::eRIGID_DYNAMIC) - proxies;
}

extern "C" void bpx_scene_set_gravity(BpxScene* scene, BpxVec3 gravity) {
    if (scene == nullptr || !isFinite(gravity)) return;
    scene->scene->setGravity(toPx(gravity));
}

extern "C" BpxVec3 bpx_scene_get_gravity(const BpxScene* scene) {
    if (scene == nullptr) return BpxVec3{0.0f, 0.0f, 0.0f};
    return fromPx(scene->scene->getGravity());
}

namespace {
PxController& px(BpxController* controller) { return *reinterpret_cast<PxController*>(controller); }
const PxController& px(const BpxController* controller) {
    return *reinterpret_cast<const PxController*>(controller);
}

PxShape& controllerShape(const PxController& controller) {
    PxShape* shape = nullptr;
    controller.getActor()->getShapes(&shape, 1);
    // PhysX gives each controller exactly one proxy shape.
    return *shape;
}

class ControllerFilter final : public PxQueryFilterCallback, public PxControllerFilterCallback {
public:
    explicit ControllerFilter(PxFilterData layers) : layers(layers) {}

    PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape, const PxRigidActor*,
                                  PxHitFlags&) override {
        // Controllers ignore convex cores; their companions stand in for them.
        if (shape->getGeometry().getType() == PxGeometryType::eCONVEXCORE) return PxQueryHitType::eNONE;
        return layersInteract(layers, shape->getSimulationFilterData())
            ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit&, const PxShape*,
                                   const PxRigidActor*) override {
        return PxQueryHitType::eBLOCK;
    }

    bool filter(const PxController&, const PxController& other) override {
        return layersInteract(layers, controllerShape(other).getSimulationFilterData());
    }

private:
    PxFilterData layers;
};

// Per-controller state, in PxController::userData.
struct ControllerData {
    uint64_t userData = 0;
    std::vector<BpxControllerHit> hits;
    // What each hit touched (a primary shape or a controller), to report each once.
    std::vector<const void*> touched;

    void record(const void* target, const BpxControllerHit& hit) {
        if (std::find(touched.begin(), touched.end(), target) != touched.end()) return;
        touched.push_back(target);
        hits.push_back(hit);
    }
};

ControllerData& controllerData(const PxController& controller) {
    return *static_cast<ControllerData*>(controller.getUserData());
}

BpxControllerHit controllerHit(const PxControllerHit& hit) {
    BpxControllerHit out{};
    out.point = BpxVec3{static_cast<float>(hit.worldPos.x), static_cast<float>(hit.worldPos.y),
                        static_cast<float>(hit.worldPos.z)};
    out.normal = fromPx(hit.worldNormal);
    out.direction = fromPx(hit.dir);
    out.face_index = BPX_NO_FACE;
    return out;
}

// Runs inside PxController::move on the calling thread; only buffers hits.
class ControllerHitReport final : public PxUserControllerHitReport {
public:
    void onShapeHit(const PxControllerShapeHit& hit) override {
        const PxShape& shape = primaryShape(*hit.shape);
        BpxControllerHit out = controllerHit(hit);
        out.collider = userData(shape.userData);
        out.body = userData(hit.actor->userData);
        if (hasTriangles(shape)) out.face_index = originalFace(shape, hit.triangleIndex);
        controllerData(*hit.controller).record(&shape, out);
    }

    void onControllerHit(const PxControllersHit& hit) override {
        BpxControllerHit out = controllerHit(hit);
        out.collider = out.body = controllerData(*hit.other).userData;
        out.flags = BPX_CONTROLLER_HIT_CONTROLLER;
        controllerData(*hit.controller).record(hit.other, out);
    }

    void onObstacleHit(const PxControllerObstacleHit&) override {}
};

ControllerHitReport gControllerHitReport;

void deleteControllerData(PxController& controller) {
    delete static_cast<ControllerData*>(controller.getUserData());
    controller.setUserData(nullptr);
}

void describeController(const BpxControllerDesc& desc, PxMaterial& material, PxControllerDesc& out) {
    out.position = PxExtendedVec3(desc.center.x, desc.center.y, desc.center.z);
    out.upDirection = toPx(desc.up);
    out.stepOffset = desc.step_offset;
    out.contactOffset = desc.contact_offset;
    out.slopeLimit = desc.slope_cosine;
    out.material = &material;
    out.reportCallback = &gControllerHitReport;
}
} // namespace

extern "C" BpxStatus bpx_controller_create(BpxScene* scene, const BpxControllerDesc* desc, BpxController** out) {
    if (scene == nullptr || desc == nullptr || out == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (bpx_scene_uses_direct_gpu(scene)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    const float* size = desc->size;
    float height = 0.0f;
    switch (desc->shape) {
        case BPX_CONTROLLER_CAPSULE:
            if (!isPositive(size[0]) || !isPositive(size[1])) return BPX_ERR_INVALID_ARGUMENT;
            height = size[0] * 2.0f + size[1];
            break;
        case BPX_CONTROLLER_BOX:
            if (!isPositive(size[0]) || !isPositive(size[1]) || !isPositive(size[2])) return BPX_ERR_INVALID_ARGUMENT;
            height = size[1] * 2.0f;
            break;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }
    if (!isFinite(desc->center) || !isFinite(desc->up) || PxAbs(toPx(desc->up).magnitude() - 1.0f) > 1e-3f ||
        !isPositive(desc->contact_offset) || !isFinite(desc->step_offset) || desc->step_offset < 0.0f ||
        !isFinite(desc->slope_cosine) || desc->slope_cosine < 0.0f || desc->slope_cosine > 1.0f ||
        !isFinite(height) || desc->step_offset > height) return BPX_ERR_INVALID_ARGUMENT;

    if (scene->controllers == nullptr) {
        // See bpx_scene_release.
        std::lock_guard<std::mutex> lock(gPhysicsMutex);
        scene->controllers = PxCreateControllerManager(*scene->scene);
        if (scene->controllers == nullptr) return BPX_ERR_CREATION_FAILED;
    }
    PxMaterial* material = scene->owner->physics->createMaterial(0.0f, 0.0f, 0.0f);
    if (material == nullptr) return BPX_ERR_CREATION_FAILED;
    PxController* controller = nullptr;
    if (desc->shape == BPX_CONTROLLER_CAPSULE) {
        PxCapsuleControllerDesc native;
        describeController(*desc, *material, native);
        native.radius = size[0];
        native.height = size[1];
        native.climbingMode = PxCapsuleClimbingMode::eCONSTRAINED;
        controller = scene->controllers->createController(native);
    } else {
        PxBoxControllerDesc native;
        describeController(*desc, *material, native);
        native.halfSideExtent = size[0];
        native.halfHeight = size[1];
        native.halfForwardExtent = size[2];
        controller = scene->controllers->createController(native);
    }
    material->release();
    if (controller == nullptr) return BPX_ERR_CREATION_FAILED;

    ControllerData* data = new (std::nothrow) ControllerData();
    if (data == nullptr) {
        controller->release();
        return BPX_ERR_CREATION_FAILED;
    }
    data->userData = desc->user_data;
    controller->setUserData(data);
    PxShape& shape = controllerShape(*controller);
    shape.setFlag(PxShapeFlag::eSCENE_QUERY_SHAPE, false);
    shape.setFlag(PxShapeFlag::eSIMULATION_SHAPE, false);
    controller->getActor()->userData = &gControllerProxy;
    *out = reinterpret_cast<BpxController*>(controller);
    bpx_controller_set_layers(*out, desc->memberships, desc->filters);
    return BPX_OK;
}

extern "C" void bpx_controller_release(BpxController* controller) {
    if (controller == nullptr) return;
    deleteControllerData(px(controller));
    px(controller).release();
}

extern "C" void bpx_controller_set_layers(BpxController* controller, uint32_t memberships, uint32_t filters) {
    if (controller == nullptr) return;
    controllerShape(px(controller)).setSimulationFilterData(PxFilterData(memberships, filters, 0, 0));
    px(controller).invalidateCache();
}

extern "C" BpxStatus bpx_controller_set_center(BpxController* controller, BpxVec3 center) {
    if (controller == nullptr || !isFinite(center)) return BPX_ERR_INVALID_ARGUMENT;
    if (!px(controller).setPosition(PxExtendedVec3(center.x, center.y, center.z))) return BPX_ERR_INVALID_ARGUMENT;
    px(controller).invalidateCache();
    return BPX_OK;
}

extern "C" BpxStatus bpx_controller_move(BpxController* controller, BpxVec3 displacement, float min_distance,
                                           float dt, BpxControllerMove* out) {
    if (controller == nullptr || out == nullptr || !isFinite(displacement) || !isPositive(dt) ||
        !isFinite(min_distance) || min_distance < 0.0f) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxController& native = px(controller);
    BpxScene* scene = actorScene(*native.getActor());
    if (scene->controllerFiltersChanged) {
        // PhysX can reuse static geometry across moves even when its layers changed.
        PxControllerManager& manager = *scene->controllers;
        for (PxU32 i = 0; i < manager.getNbControllers(); ++i) manager.getController(i)->invalidateCache();
        scene->controllerFiltersChanged = false;
    }
    ControllerData& data = controllerData(native);
    data.hits.clear();
    data.touched.clear();
    ControllerFilter filter(controllerShape(native).getSimulationFilterData());
    // Matches every shape with a membership, and companions (see COMPANION_QUERY_BIT).
    const PxFilterData query(UINT32_MAX, 0, 0, COMPANION_QUERY_BIT);
    const PxControllerFilters filters(&query, &filter, &filter);
    const PxControllerCollisionFlags hits = native.move(toPx(displacement), min_distance, dt, filters);
    const PxExtendedVec3& center = native.getPosition();
    out->center = BpxVec3{static_cast<float>(center.x), static_cast<float>(center.y), static_cast<float>(center.z)};
    out->collisions = (hits.isSet(PxControllerCollisionFlag::eCOLLISION_SIDES) ? BPX_CONTROLLER_HIT_SIDE : 0u) |
                      (hits.isSet(PxControllerCollisionFlag::eCOLLISION_UP) ? BPX_CONTROLLER_HIT_ABOVE : 0u) |
                      (hits.isSet(PxControllerCollisionFlag::eCOLLISION_DOWN) ? BPX_CONTROLLER_HIT_BELOW : 0u);
    out->hit_count = static_cast<uint32_t>(data.hits.size());

    out->ground = BPX_NO_GROUND;
    if (hits.isSet(PxControllerCollisionFlag::eCOLLISION_DOWN)) {
        PxControllerState state;
        native.getState(state);
        const PxVec3 up = native.getUpDirection();
        float best = -PX_MAX_F32;
        for (uint32_t i = 0; i < data.hits.size(); ++i) {
            const BpxControllerHit& hit = data.hits[i];
            const bool controllerHit = (hit.flags & BPX_CONTROLLER_HIT_CONTROLLER) != 0;
            if (state.standOnAnotherCCT) {
                // The state does not say which controller; take the most upright one.
                const float alignment = toPx(hit.normal).dot(up);
                if (controllerHit && alignment > best) {
                    best = alignment;
                    out->ground = i;
                }
            } else if (!controllerHit && state.touchedShape != nullptr &&
                       data.touched[i] == &primaryShape(*state.touchedShape)) {
                out->ground = i;
                break;
            }
        }
    }
    return BPX_OK;
}

extern "C" uint32_t bpx_controller_hits(const BpxController* controller, BpxControllerHit* out, uint32_t capacity) {
    if (controller == nullptr) return 0;
    const std::vector<BpxControllerHit>& hits = controllerData(px(controller)).hits;
    if (out != nullptr) std::copy_n(hits.begin(), std::min<size_t>(capacity, hits.size()), out);
    return static_cast<uint32_t>(hits.size());
}

extern "C" uint32_t bpx_scene_active_actors(BpxScene* scene, BpxActiveActor* out, uint32_t capacity) {
    if (scene == nullptr || bpx_scene_uses_direct_gpu(scene)) return 0;

    PxU32 count = 0;
    PxActor** actors = scene->scene->getActiveActors(count);
    if (out == nullptr && scene->controllers == nullptr) return count;

    PxU32 total = 0;
    for (PxU32 i = 0; i < count; ++i) {
        // Active actors are always rigid bodies or articulation links (both PxRigidActor).
        const PxRigidActor* actor = static_cast<const PxRigidActor*>(actors[i]);
        if (actor->userData == &gControllerProxy) continue;
        const PxU32 index = total++;
        if (out == nullptr || index >= capacity) {
            if (scene->controllers == nullptr) return count;
            continue;
        }
        out[index].user_data = userData(actor->userData);
        out[index].pose = fromPx(actor->getGlobalPose());
        const PxRigidBody* body = actor->is<PxRigidBody>();
        out[index].linear_velocity = fromPx(body != nullptr ? body->getLinearVelocity() : PxVec3(PxZero));
        out[index].angular_velocity = fromPx(body != nullptr ? body->getAngularVelocity() : PxVec3(PxZero));
    }
    return total;
}

extern "C" BpxStatus bpx_scene_read_direct_gpu(BpxScene* scene, BpxActiveActor* out, uint32_t capacity,
                                               uint32_t* out_count) {
    if (scene == nullptr || out_count == nullptr) return BPX_ERR_INVALID_ARGUMENT;
#if PX_SUPPORT_GPU_PHYSX
    if (scene->directGpu != nullptr) {
        const PxU32 count = scene->directGpu->canRead()
            ? scene->scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC)
            : 0;
        if (count != 0 && out != nullptr && capacity >= count && !scene->directGpu->read(*scene->scene, out, count)) {
            return BPX_ERR_GPU_TRANSFER;
        }
        *out_count = count;
        return BPX_OK;
    }
#else
    (void)out;
    (void)capacity;
#endif
    return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
}

extern "C" BpxStatus bpx_scene_set_debug_visualization(BpxScene* scene, float scale, uint32_t flags) {
    if (scene == nullptr || !isFinite(scale) || scale < 0.0f || (flags & ~0xFFu) != 0) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (scale > 0.0f && bpx_scene_uses_direct_gpu(scene)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    struct Mapping {
        uint32_t flag;
        PxVisualizationParameter::Enum parameter;
    };
    static const Mapping mappings[] = {
        {BPX_DEBUG_COLLISION_SHAPES, PxVisualizationParameter::eCOLLISION_SHAPES},
        {BPX_DEBUG_COLLISION_AABBS, PxVisualizationParameter::eCOLLISION_AABBS},
        {BPX_DEBUG_ACTOR_AXES, PxVisualizationParameter::eACTOR_AXES},
        {BPX_DEBUG_MASS_AXES, PxVisualizationParameter::eBODY_MASS_AXES},
        {BPX_DEBUG_LINEAR_VELOCITY, PxVisualizationParameter::eBODY_LIN_VELOCITY},
        {BPX_DEBUG_ANGULAR_VELOCITY, PxVisualizationParameter::eBODY_ANG_VELOCITY},
        {BPX_DEBUG_CONTACT_POINTS, PxVisualizationParameter::eCONTACT_POINT},
        {BPX_DEBUG_CONTACT_NORMALS, PxVisualizationParameter::eCONTACT_NORMAL},
    };
    PxScene* px = scene->scene;
    px->setVisualizationParameter(PxVisualizationParameter::eSCALE, scale);
    for (const Mapping& m : mappings) {
        px->setVisualizationParameter(m.parameter, (flags & m.flag) != 0 ? 1.0f : 0.0f);
    }
    return BPX_OK;
}

extern "C" uint32_t bpx_scene_debug_lines(BpxScene* scene, BpxDebugLine* out, uint32_t capacity) {
    if (scene == nullptr) return 0;
    const PxRenderBuffer& buffer = scene->scene->getRenderBuffer();
    const PxU32 lines = buffer.getNbLines();
    const PxU32 triangles = buffer.getNbTriangles();
    const uint32_t count = lines + 3 * triangles;
    if (out == nullptr || capacity < count) return count;

    if (lines > 0) std::memcpy(out, buffer.getLines(), sizeof(BpxDebugLine) * lines);
    const PxDebugTriangle* t = buffer.getTriangles();
    BpxDebugLine* edge = out + lines;
    const auto line = [](const PxVec3& a, PxU32 ca, const PxVec3& b, PxU32 cb) {
        return BpxDebugLine{BpxVec3{a.x, a.y, a.z}, ca, BpxVec3{b.x, b.y, b.z}, cb};
    };
    for (PxU32 i = 0; i < triangles; ++i, ++t) {
        *edge++ = line(t->pos0, t->color0, t->pos1, t->color1);
        *edge++ = line(t->pos1, t->color1, t->pos2, t->color2);
        *edge++ = line(t->pos2, t->color2, t->pos0, t->color0);
    }
    return count;
}

namespace {
template <typename T>
uint32_t copyEvents(const std::vector<T>& events, T* out, uint32_t capacity) {
    const uint32_t count = static_cast<uint32_t>(events.size());
    if (out != nullptr) {
        const uint32_t n = count < capacity ? count : capacity;
        if (n > 0) std::memcpy(out, events.data(), sizeof(T) * n);
    }
    return count;
}

// Records the shapes of `actor` before they are released, for event reporting.
void recordRemovedShapes(const PxRigidActor& actor) {
    const PxScene* pxScene = actor.getScene();
    if (pxScene == nullptr || pxScene->userData == nullptr) return;
    SimulationEvents& events = static_cast<BpxScene*>(pxScene->userData)->events;
    PxShape* shapes[16];
    const PxU32 total = actor.getNbShapes();
    for (PxU32 start = 0; start < total; start += 16) {
        const PxU32 n = actor.getShapes(shapes, 16, start);
        for (PxU32 i = 0; i < n; ++i) events.recordRemoved(shapes[i], actor);
    }
}
}  // namespace

extern "C" uint32_t bpx_scene_sleep_events(BpxScene* scene, BpxSleepEvent* out, uint32_t capacity) {
    return scene == nullptr ? 0 : copyEvents(scene->events.sleep, out, capacity);
}

extern "C" uint32_t bpx_scene_contact_events(BpxScene* scene, BpxContactEvent* out, uint32_t capacity) {
    return scene == nullptr || bpx_scene_uses_direct_gpu(scene) ? 0 : copyEvents(scene->events.contacts, out, capacity);
}

extern "C" uint32_t bpx_scene_contact_points(BpxScene* scene, BpxContactPoint* out, uint32_t capacity) {
    return scene == nullptr || bpx_scene_uses_direct_gpu(scene) ? 0 : copyEvents(scene->events.points, out, capacity);
}

extern "C" uint32_t bpx_scene_trigger_events(BpxScene* scene, BpxTriggerEvent* out, uint32_t capacity) {
    return scene == nullptr || bpx_scene_uses_direct_gpu(scene) ? 0 : copyEvents(scene->events.triggers, out, capacity);
}

extern "C" uint32_t bpx_scene_joint_breaks(BpxScene* scene, uint64_t* out, uint32_t capacity) {
    return scene == nullptr ? 0 : copyEvents(scene->events.jointBreaks, out, capacity);
}

// ---------------------------------------------------------------------------
// Actors and shapes
// ---------------------------------------------------------------------------

extern "C" BpxStatus bpx_actor_create(BpxScene* scene, const BpxActorDesc* desc, BpxActor** out_actor) {
    if (scene == nullptr || desc == nullptr || out_actor == nullptr) return BPX_ERR_INVALID_ARGUMENT;

    if (!isValid(desc->pose) || (desc->body_type == BPX_BODY_DYNAMIC &&
        (!isFinite(desc->linear_velocity) || !isFinite(desc->angular_velocity)))) return BPX_ERR_INVALID_ARGUMENT;
    const PxTransform pose = toPx(desc->pose);

    PxPhysics& physics = *scene->owner->physics;
    PxRigidActor* actor = nullptr;

    switch (desc->body_type) {
        case BPX_BODY_STATIC: actor = physics.createRigidStatic(pose); break;
        case BPX_BODY_DYNAMIC:
        case BPX_BODY_KINEMATIC: {
            PxRigidDynamic* body = physics.createRigidDynamic(pose);
            if (body == nullptr) break;
            // PhysX defaults to an angular damping of 0.05; the bridge starts undamped,
            // so velocities mean exactly what they say.
            body->setAngularDamping(0.0f);
            body->setActorFlag(PxActorFlag::eSEND_SLEEP_NOTIFIES, true);
            if (desc->body_type == BPX_BODY_KINEMATIC) {
                body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
            } else {
                const PxVec3 linear = toPx(desc->linear_velocity);
                const PxVec3 angular = toPx(desc->angular_velocity);
                if (!linear.isZero()) body->setLinearVelocity(linear, false);
                if (!angular.isZero()) body->setAngularVelocity(angular, false);
            }
            actor = body;
            break;
        }
        default: return BPX_ERR_INVALID_ARGUMENT;
    }
    if (actor == nullptr) return BPX_ERR_CREATION_FAILED;

    actor->userData = reinterpret_cast<void*>(static_cast<uintptr_t>(desc->user_data));

    if (!scene->scene->addActor(*actor)) {
        actor->release();
        return BPX_ERR_CREATION_FAILED;
    }
#if PX_SUPPORT_GPU_PHYSX
    if (scene->directGpu != nullptr) {
        if (auto* dynamic = actor->is<PxRigidDynamic>()) scene->directGpu->add(*dynamic);
    }
#endif

    *out_actor = reinterpret_cast<BpxActor*>(actor);
    return BPX_OK;
}

extern "C" void bpx_actor_release(BpxActor* actor) {
    if (actor == nullptr) return;
#if PX_SUPPORT_GPU_PHYSX
    if (auto* body = px(actor)->is<PxRigidDynamic>()) {
        if (auto* direct = initializedDirectGpu(*body)) direct->discard(*body);
    }
#endif
    recordRemovedShapes(*px(actor));
    px(actor)->release();
}

extern "C" BpxTransform bpx_actor_get_pose(const BpxActor* actor) {
    if (actor == nullptr) return fromPx(PxTransform(PxIdentity));
    return fromPx(px(actor)->getGlobalPose());
}

extern "C" uint64_t bpx_actor_get_user_data(const BpxActor* actor) {
    if (actor == nullptr) return 0;
    return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(px(actor)->userData));
}

namespace {
PxRigidBody* asBody(BpxActor* actor) {
    return actor == nullptr ? nullptr : px(actor)->is<PxRigidBody>();
}
const PxRigidBody* asBody(const BpxActor* actor) {
    return actor == nullptr ? nullptr : px(actor)->is<PxRigidBody>();
}
}  // namespace

namespace {
PxRigidDynamic* asDynamic(BpxActor* actor) {
    return actor == nullptr ? nullptr : px(actor)->is<PxRigidDynamic>();
}
bool isKinematic(const PxRigidBody& body) {
    return body.getRigidBodyFlags().isSet(PxRigidBodyFlag::eKINEMATIC);
}

void wakeJointActor(PxRigidActor* actor) {
    PxRigidDynamic* body = actor != nullptr ? actor->is<PxRigidDynamic>() : nullptr;
    if (body != nullptr && body->getScene() != nullptr && !isKinematic(*body)) {
        body->wakeUp();
    }
}

// PhysX filters a contact pair when it starts to overlap and does not refilter it
// when a joint that disables the pair's collision is added or released. Refilters
// the pairs of the joint's dynamic actor, so that touching bodies follow the change.
// Refiltering recreates all of that actor's pairs, so it is skipped unless the two
// actors' bounds, inflated past their contact offsets, overlap.
void refilterJointPair(PxRigidActor* a, PxRigidActor* b) {
    if (a == nullptr || b == nullptr || a->getScene() == nullptr || b->getScene() == nullptr ||
        !a->getWorldBounds(1.1f).intersects(b->getWorldBounds(1.1f))) {
        return;
    }
    for (PxRigidActor* actor : {a, b}) {
        if (actor != nullptr && actor->is<PxRigidBody>() && actor->getScene() != nullptr) {
            actor->getScene()->resetFiltering(*actor);
            return;
        }
    }
}

void wakeConstrainedActors(const PxRigidActor& actor) {
    PxConstraint* constraints[16];
    const PxU32 total = actor.getNbConstraints();
    for (PxU32 start = 0; start < total; start += 16) {
        const PxU32 n = actor.getConstraints(constraints, 16, start);
        for (PxU32 i = 0; i < n; ++i) {
            const PxConstraint& constraint = *constraints[i];
            if (constraint.getFlags().isSet(PxConstraintFlag::eBROKEN)) continue;
            PxRigidActor* a = nullptr;
            PxRigidActor* b = nullptr;
            constraint.getActors(a, b);
            wakeJointActor(a == &actor ? b : a);
        }
    }
}

// Geometry PhysX can compute mass for and simulate on dynamic bodies: everything but
// planes, height fields and triangle meshes without a signed distance field.
bool hasVolume(const PxGeometry& geometry) {
    switch (geometry.getType()) {
        case PxGeometryType::ePLANE:
        case PxGeometryType::eHEIGHTFIELD: return false;
        case PxGeometryType::eTRIANGLEMESH:
            return static_cast<const PxTriangleMeshGeometry&>(geometry).triangleMesh->getSDF() != nullptr;
        default: return true;
    }
}
}  // namespace

extern "C" BpxStatus bpx_actor_set_global_pose(BpxActor* actor, BpxTransform pose, bool wake) {
    if (actor == nullptr || !isValid(pose)) return BPX_ERR_INVALID_ARGUMENT;
    if (auto* link = px(actor)->is<PxArticulationLink>()) {
        if (link->getInboundJoint() != nullptr || link->getScene() == nullptr) return BPX_ERR_INVALID_ARGUMENT;
        PxArticulationReducedCoordinate& articulation = link->getArticulation();
        articulation.setRootGlobalPose(toPx(pose), wake);
        articulation.updateKinematic(PxArticulationKinematicFlag::ePOSITION);
        return BPX_OK;
    }
    const PxRigidBody* body = asBody(actor);
    if (body != nullptr && isKinematic(*body)) return BPX_ERR_INVALID_ARGUMENT;
#if PX_SUPPORT_GPU_PHYSX
    if (auto* dynamic = asDynamic(actor)) {
        if (auto* direct = initializedDirectGpu(*dynamic)) {
            const PxTransform target = toPx(pose).getNormalized();
            if (direct->isNew(*dynamic)) {
                const PxTransform initial = dynamic->getGlobalPose();
                return initial.p == target.p && PxAbs(initial.q.dot(target.q)) > 1.0f - 1e-6f
                    ? BPX_OK : BPX_ERR_DIRECT_GPU_UNSUPPORTED;
            }
            direct->setPose(*dynamic, target);
            return BPX_OK;
        }
    }
#endif
    px(actor)->setGlobalPose(toPx(pose), wake);
    // PhysX ignores `wake` on a static actor. Its joint must still respond to the
    // new pose when the other endpoint is asleep.
    if (wake && body == nullptr) wakeConstrainedActors(*px(actor));
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_set_kinematic_target(BpxActor* actor, BpxTransform pose) {
    PxRigidDynamic* body = asDynamic(actor);
    if (body == nullptr || !isKinematic(*body) || !isValid(pose)) return BPX_ERR_INVALID_ARGUMENT;
    body->setKinematicTarget(toPx(pose));
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_set_body_type(BpxActor* actor, uint32_t body_type) {
    PxRigidDynamic* body = asDynamic(actor);
    if (body == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (usesDirectGpu(*body)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    switch (body_type) {
        case BPX_BODY_DYNAMIC:
            if (isKinematic(*body)) {
                PxShape* shapes[16];
                for (PxU32 start = 0; start < body->getNbShapes(); start += 16) {
                    const PxU32 n = body->getShapes(shapes, 16, start);
                    for (PxU32 i = 0; i < n; ++i) {
                        if (!hasVolume(shapes[i]->getGeometry())) return BPX_ERR_INVALID_ARGUMENT;
                    }
                }
                body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, false);
                body->wakeUp();
            }
            return BPX_OK;
        case BPX_BODY_KINEMATIC:
            if (!isKinematic(*body)) {
                // PhysX rejects kinematic bodies with swept CCD.
                body->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, false);
                body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
            }
            return BPX_OK;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }
}

extern "C" BpxStatus bpx_actor_set_velocities(BpxActor* actor, BpxVec3 linear, BpxVec3 angular, bool wake) {
    PxRigidDynamic* body = asDynamic(actor);
    if (body == nullptr || isKinematic(*body) || !isFinite(linear) || !isFinite(angular)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
#if PX_SUPPORT_GPU_PHYSX
    if (auto* direct = initializedDirectGpu(*body)) {
        if (direct->isNew(*body)) {
            return body->getLinearVelocity() == toPx(linear) && body->getAngularVelocity() == toPx(angular)
                ? BPX_OK : BPX_ERR_DIRECT_GPU_UNSUPPORTED;
        }
        direct->setVelocities(*body, toPx(linear), toPx(angular));
        return BPX_OK;
    }
#endif
    body->setLinearVelocity(toPx(linear), wake);
    body->setAngularVelocity(toPx(angular), wake);
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_get_velocities(const BpxActor* actor, BpxVec3* out_linear, BpxVec3* out_angular) {
    const PxRigidBody* body = asBody(actor);
    if (body == nullptr || out_linear == nullptr || out_angular == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (usesDirectGpu(*body)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    *out_linear = fromPx(body->getLinearVelocity());
    *out_angular = fromPx(body->getAngularVelocity());
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_update_mass(BpxActor* actor, const BpxShape* const* shapes, const float* densities,
                                           uint32_t count, const BpxMassOverride* mass_override) {
    PxRigidBody* body = asBody(actor);
    if (body == nullptr || (count > 0 && (shapes == nullptr || densities == nullptr))) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (!isPositive(densities[i])) return BPX_ERR_INVALID_ARGUMENT;
    }
    if (mass_override != nullptr) {
        const BpxMassOverride& o = *mass_override;
        if ((o.flags & BPX_MASS_OVERRIDE_MASS) && !isPositive(o.mass)) return BPX_ERR_INVALID_ARGUMENT;
        if ((o.flags & BPX_MASS_OVERRIDE_CENTER) && !isFinite(o.center)) return BPX_ERR_INVALID_ARGUMENT;
        if ((o.flags & BPX_MASS_OVERRIDE_INERTIA) &&
            !(isPositive(o.inertia.x) && isPositive(o.inertia.y) && isPositive(o.inertia.z))) {
            return BPX_ERR_INVALID_ARGUMENT;
        }
    }

    // PhysX wants one density per simulation shape, in getShapes() order.
    const PxU32 total = body->getNbShapes();
    PxShape* stackShapes[32];
    PxReal stackDensities[32];
    PxShape** all = stackShapes;
    PxReal* ordered = stackDensities;
    if (total > 32) {
        all = static_cast<PxShape**>(std::malloc(sizeof(PxShape*) * total));
        ordered = static_cast<PxReal*>(std::malloc(sizeof(PxReal) * total));
        if (all == nullptr || ordered == nullptr) {
            std::free(all);
            std::free(ordered);
            return BPX_ERR_CREATION_FAILED;
        }
    }
    body->getShapes(all, total);

    PxU32 simulated = 0;
    bool volumeless = false;
    for (PxU32 i = 0; i < total; ++i) {
        if (!all[i]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE)) continue;
        volumeless |= !hasVolume(all[i]->getGeometry());
        PxReal density = 1.0f;
        for (uint32_t j = 0; j < count; ++j) {
            if (reinterpret_cast<const PxShape*>(shapes[j]) == all[i]) {
                density = densities[j];
                break;
            }
        }
        ordered[simulated++] = density;
    }

    bool ok = true;
    // PhysX cannot compute mass from triangle meshes or height fields, which only
    // kinematic bodies have; their mass does not affect the simulation.
    if (simulated == 0 || volumeless) {
        body->setMass(1.0f);
        body->setMassSpaceInertiaTensor(PxVec3(1.0f));
        body->setCMassLocalPose(PxTransform(PxIdentity));
    } else {
        ok = PxRigidBodyExt::updateMassAndInertia(*body, ordered, simulated);
    }

    if (all != stackShapes) {
        std::free(all);
        std::free(ordered);
    }
    if (!ok) return BPX_ERR_INVALID_ARGUMENT;

    if (mass_override != nullptr) {
        const BpxMassOverride& o = *mass_override;
        if (o.flags & BPX_MASS_OVERRIDE_MASS) {
            const PxReal computed = body->getMass();
            body->setMassSpaceInertiaTensor(body->getMassSpaceInertiaTensor() * (o.mass / computed));
            body->setMass(o.mass);
        }
        if (o.flags & BPX_MASS_OVERRIDE_CENTER) {
            PxTransform frame = body->getCMassLocalPose();
            frame.p = toPx(o.center);
            body->setCMassLocalPose(frame);
        }
        if (o.flags & BPX_MASS_OVERRIDE_INERTIA) {
            PxTransform frame = body->getCMassLocalPose();
            frame.q = PxQuat(PxIdentity);
            body->setCMassLocalPose(frame);
            body->setMassSpaceInertiaTensor(toPx(o.inertia));
        }
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_get_mass(const BpxActor* actor, float* out_mass) {
    const PxRigidBody* body = asBody(actor);
    if (body == nullptr || out_mass == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    *out_mass = body->getMass();
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_get_mass_properties(const BpxActor* actor, BpxMassProperties* out_properties) {
    const PxRigidBody* body = asBody(actor);
    if (body == nullptr || out_properties == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    out_properties->mass = body->getMass();
    out_properties->center_frame = fromPx(body->getCMassLocalPose());
    out_properties->inertia = fromPx(body->getMassSpaceInertiaTensor());
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_set_properties(BpxActor* actor, const BpxBodyProperties* properties) {
    PxRigidBody* body = asBody(actor);
    if (body == nullptr || properties == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    auto* rigid = body->is<PxRigidDynamic>();
    const BpxBodyProperties& p = *properties;
    const auto nonNegative = [](float v) { return isFinite(v) && v >= 0.0f; };
    const auto velocityLimit = [&](float v) { return nonNegative(v) && v <= 1e16f; };
    if (!nonNegative(p.linear_damping) || !nonNegative(p.angular_damping) ||
        !velocityLimit(p.max_linear_velocity) || !velocityLimit(p.max_angular_velocity) ||
        (rigid != nullptr && (!nonNegative(p.sleep_threshold) || (p.lock_flags & ~0x3Fu) != 0 ||
                              p.position_iterations < 1 || p.position_iterations > 255 ||
                              p.velocity_iterations > 255 || !isPositive(p.max_depenetration_velocity) ||
                              !(p.max_contact_impulse >= 0.0f)))) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const bool ccd = (p.flags & BPX_BODY_FLAG_CCD) != 0;
    const bool unsupportedCcd = ccd && usesDirectGpu(*body);

    body->setLinearDamping(p.linear_damping);
    body->setAngularDamping(p.angular_damping);
    body->setMaxLinearVelocity(p.max_linear_velocity);
    body->setMaxAngularVelocity(p.max_angular_velocity);
    if (rigid != nullptr) {
        rigid->setSleepThreshold(p.sleep_threshold);
        rigid->setRigidDynamicLockFlags(PxRigidDynamicLockFlags(static_cast<PxU8>(p.lock_flags)));
        rigid->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, (p.flags & BPX_BODY_FLAG_DISABLE_GRAVITY) != 0);
        rigid->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, ccd && !unsupportedCcd && !isKinematic(*rigid));
        rigid->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, (p.flags & BPX_BODY_FLAG_SPECULATIVE_CCD) != 0);
        rigid->setSolverIterationCounts(p.position_iterations, p.velocity_iterations);
        rigid->setMaxDepenetrationVelocity(p.max_depenetration_velocity);
        rigid->setMaxContactImpulse(p.max_contact_impulse);
    }
    return unsupportedCcd ? BPX_ERR_DIRECT_GPU_UNSUPPORTED : BPX_OK;
}

namespace {
/* Validates a force on `actor` and returns its body and PhysX mode. */
BpxStatus forceTarget(BpxActor* actor, uint32_t mode, PxRigidBody*& body, PxForceMode::Enum& pxMode) {
    body = asBody(actor);
    if (body == nullptr || isKinematic(*body)) return BPX_ERR_INVALID_ARGUMENT;
    if (usesDirectGpu(*body)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    if (body->is<PxArticulationLink>() &&
        (body->getScene() == nullptr || (mode != BPX_FORCE_MODE_FORCE && mode != BPX_FORCE_MODE_ACCELERATION))) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    switch (mode) {
        case BPX_FORCE_MODE_FORCE: pxMode = PxForceMode::eFORCE; break;
        case BPX_FORCE_MODE_IMPULSE: pxMode = PxForceMode::eIMPULSE; break;
        case BPX_FORCE_MODE_VELOCITY_CHANGE: pxMode = PxForceMode::eVELOCITY_CHANGE; break;
        case BPX_FORCE_MODE_ACCELERATION: pxMode = PxForceMode::eACCELERATION; break;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }
    return BPX_OK;
}
}  // namespace

extern "C" BpxStatus bpx_actor_add_force(BpxActor* actor, BpxVec3 force, BpxVec3 torque, uint32_t mode, bool wake) {
    if (!isFinite(force) || !isFinite(torque)) return BPX_ERR_INVALID_ARGUMENT;
    PxRigidBody* body = nullptr;
    PxForceMode::Enum pxMode = PxForceMode::eFORCE;
    if (const BpxStatus status = forceTarget(actor, mode, body, pxMode); status != BPX_OK) return status;
    body->addForce(toPx(force), pxMode, wake);
    body->addTorque(toPx(torque), pxMode, wake);
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_add_force_at_point(BpxActor* actor, BpxVec3 force, BpxVec3 point, uint32_t mode,
                                                  bool wake) {
    if (!isFinite(force) || !isFinite(point)) return BPX_ERR_INVALID_ARGUMENT;
    PxRigidBody* body = nullptr;
    PxForceMode::Enum pxMode = PxForceMode::eFORCE;
    if (const BpxStatus status = forceTarget(actor, mode, body, pxMode); status != BPX_OK) return status;
    const PxVec3 center = body->getGlobalPose().transform(body->getCMassLocalPose().p);
    const PxVec3 torque = (toPx(point) - center).cross(toPx(force));
    if (!torque.isFinite()) return BPX_ERR_INVALID_ARGUMENT;
    body->addForce(toPx(force), pxMode, wake);
    body->addTorque(torque, pxMode, wake);
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_wake_up(BpxActor* actor) {
    if (actor != nullptr) {
        if (auto* link = px(actor)->is<PxArticulationLink>()) {
            if (link->getScene() == nullptr) return BPX_ERR_INVALID_ARGUMENT;
            link->getArticulation().wakeUp();
            return BPX_OK;
        }
    }
    PxRigidDynamic* body = asDynamic(actor);
    if (body == nullptr || isKinematic(*body)) return BPX_ERR_INVALID_ARGUMENT;
    body->wakeUp();
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_put_to_sleep(BpxActor* actor) {
    if (actor != nullptr) {
        if (auto* link = px(actor)->is<PxArticulationLink>()) {
            if (link->getScene() == nullptr) return BPX_ERR_INVALID_ARGUMENT;
            link->getArticulation().putToSleep();
            return BPX_OK;
        }
    }
    PxRigidDynamic* body = asDynamic(actor);
    if (body == nullptr || isKinematic(*body)) return BPX_ERR_INVALID_ARGUMENT;
    if (usesDirectGpu(*body)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    body->putToSleep();
    return BPX_OK;
}

extern "C" BpxStatus bpx_scene_set_actor_enabled(BpxScene* scene, BpxActor* actor, bool enabled) {
    if (scene == nullptr || actor == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    PxRigidActor& rigid = *px(actor);
    if (rigid.is<PxArticulationLink>() != nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (bpx_scene_uses_direct_gpu(scene)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    PxScene* current = rigid.getScene();
    if (current != nullptr && current != scene->scene) return BPX_ERR_INVALID_ARGUMENT;
    if (enabled && current == nullptr) {
        if (!scene->scene->addActor(rigid)) return BPX_ERR_CREATION_FAILED;
    } else if (!enabled && current != nullptr) {
        // Pairs of the removed shapes report their end in the next step.
        recordRemovedShapes(rigid);
        scene->scene->removeActor(rigid);
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_actor_is_sleeping(const BpxActor* actor, bool* out_sleeping) {
    const PxRigidDynamic* body = actor == nullptr ? nullptr : px(actor)->is<PxRigidDynamic>();
    if (body == nullptr || out_sleeping == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    *out_sleeping = body->isSleeping();
    return BPX_OK;
}

// ---------------------------------------------------------------------------
// Aggregates
// ---------------------------------------------------------------------------

struct BpxAggregate {
    BpxScene* scene = nullptr;
    // userData points back to this wrapper.
    PxAggregate* aggregate = nullptr;
    bool selfCollision = false;
};

namespace {
PxAggregate* createPxAggregate(BpxAggregate& owner, PxU32 actors, PxU32 shapes) {
    PxAggregate* aggregate = owner.scene->owner->physics->createAggregate(
        actors, shapes, PxGetAggregateFilterHint(PxAggregateType::eGENERIC, owner.selfCollision));
    if (aggregate == nullptr) return nullptr;
    if (!owner.scene->scene->addAggregate(*aggregate)) {
        aggregate->release();
        return nullptr;
    }
    aggregate->userData = &owner;
    return aggregate;
}

std::vector<PxRigidActor*> aggregateMembers(const PxAggregate& aggregate) {
    std::vector<PxActor*> actors(aggregate.getNbActors());
    aggregate.getActors(actors.data(), static_cast<PxU32>(actors.size()));
    std::vector<PxRigidActor*> rigid;
    rigid.reserve(actors.size());
    for (PxActor* actor : actors) rigid.push_back(actor->is<PxRigidActor>());
    return rigid;
}

PxU32 aggregateShapes(const PxAggregate& aggregate) {
    PxU32 shapes = 0;
    for (const PxRigidActor* actor : aggregateMembers(aggregate)) shapes += actor->getNbShapes();
    return shapes;
}

// Makes room for `actors` more actors with `shapes` more shapes, moving the members
// to a larger PhysX aggregate if needed.
bool reserveAggregate(BpxAggregate& owner, PxU32 actors, PxU32 shapes) {
    PxAggregate& current = *owner.aggregate;
    const PxU32 neededActors = current.getNbActors() + actors;
    const PxU32 neededShapes = aggregateShapes(current) + shapes;
    if (neededActors <= current.getMaxNbActors() && neededShapes <= current.getMaxNbShapes()) return true;
    PxAggregate* larger = createPxAggregate(owner, PxMax(neededActors, 2 * current.getMaxNbActors()),
                                            PxMax(neededShapes, 2 * current.getMaxNbShapes()));
    if (larger == nullptr) return false;
    // Removing an actor from the scene also removes it from its aggregate.
    const std::vector<PxRigidActor*> members = aggregateMembers(current);
    for (PxRigidActor* member : members) {
        recordRemovedShapes(*member);
        owner.scene->scene->removeActor(*member);
    }
    current.release();
    owner.aggregate = larger;
    for (PxRigidActor* member : members) larger->addActor(*member);
    return true;
}

// Before `shapes` new shapes are attached to `actor`.
bool reserveAggregateShapes(PxRigidActor& actor, PxU32 shapes) {
    PxAggregate* aggregate = actor.getAggregate();
    if (aggregate == nullptr || aggregate->userData == nullptr) return true;
    return reserveAggregate(*static_cast<BpxAggregate*>(aggregate->userData), 0, shapes);
}
}  // namespace

extern "C" BpxStatus bpx_aggregate_create(BpxScene* scene, bool self_collision, uint32_t capacity,
                                          BpxAggregate** out) {
    if (scene == nullptr || out == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (bpx_scene_uses_direct_gpu(scene)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    auto* owner = new (std::nothrow) BpxAggregate();
    if (owner == nullptr) return BPX_ERR_CREATION_FAILED;
    owner->scene = scene;
    owner->selfCollision = self_collision;
    const PxU32 actors = PxClamp<PxU32>(capacity, 4, 1024);
    owner->aggregate = createPxAggregate(*owner, actors, 2 * actors);
    if (owner->aggregate == nullptr) {
        delete owner;
        return BPX_ERR_CREATION_FAILED;
    }
    *out = owner;
    return BPX_OK;
}

extern "C" BpxStatus bpx_aggregate_add_actor(BpxAggregate* owner, BpxActor* actor) {
    if (owner == nullptr || actor == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    PxRigidActor& rigid = *px(actor);
    if (rigid.getAggregate() == owner->aggregate) return BPX_OK;
    if (rigid.is<PxArticulationLink>() != nullptr || rigid.getAggregate() != nullptr ||
        rigid.getScene() != owner->scene->scene) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (!reserveAggregate(*owner, 1, rigid.getNbShapes())) return BPX_ERR_CREATION_FAILED;
    // PhysX adds only actors outside a scene; the aggregate puts it back.
    recordRemovedShapes(rigid);
    owner->scene->scene->removeActor(rigid);
    if (!owner->aggregate->addActor(rigid)) {
        owner->scene->scene->addActor(rigid);
        return BPX_ERR_CREATION_FAILED;
    }
    // New pairs between sleeping bodies do not wake them.
    wakeJointActor(&rigid);
    return BPX_OK;
}

extern "C" BpxStatus bpx_aggregate_remove_actor(BpxAggregate* owner, BpxActor* actor) {
    if (owner == nullptr || actor == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    PxRigidActor& rigid = *px(actor);
    if (rigid.getAggregate() == nullptr) return BPX_OK;
    if (rigid.getAggregate() != owner->aggregate) return BPX_ERR_INVALID_ARGUMENT;
    if (!owner->aggregate->removeActor(rigid)) return BPX_ERR_CREATION_FAILED;
    wakeJointActor(&rigid);
    return BPX_OK;
}

extern "C" void bpx_aggregate_release(BpxAggregate* owner) {
    if (owner == nullptr) return;
    const std::vector<PxRigidActor*> members = aggregateMembers(*owner->aggregate);
    owner->aggregate->release();
    for (PxRigidActor* member : members) wakeJointActor(member);
    delete owner;
}

// ---------------------------------------------------------------------------
// Joints
// ---------------------------------------------------------------------------

namespace {
bool validBounds(float min, float max) {
    return isFinite(min) && isFinite(max) && min <= max && isFinite(max - min);
}

bool validAngles(float min, float max, float bound) {
    return validBounds(min, max) && min > -bound && max < bound;
}

bool nonnegative(float v) { return isFinite(v) && v >= 0.0f; }

bool hard(const BpxLimitSpring& s) { return s.stiffness == 0.0f && s.damping == 0.0f; }

/* Hard, or a spring whose stiffness keeps the joint near the limit: damping alone
 * would let the joint pass through it. */
bool validSpring(const BpxLimitSpring& s) {
    return hard(s) || (isFinite(s.stiffness) && s.stiffness > 0.0f && nonnegative(s.damping));
}

bool sameSpring(const BpxLimitSpring& a, const BpxLimitSpring& b) {
    return a.stiffness == b.stiffness && a.damping == b.damping;
}

/* Applies `s` to any PhysX joint limit. */
template <typename Limit>
Limit soften(Limit limit, const BpxLimitSpring& s) {
    limit.stiffness = s.stiffness;
    limit.damping = s.damping;
    return limit;
}

constexpr PxD6Axis::Enum kD6Axes[] = {
    PxD6Axis::eX, PxD6Axis::eY, PxD6Axis::eZ, PxD6Axis::eTWIST, PxD6Axis::eSWING1, PxD6Axis::eSWING2,
};
constexpr PxD6Motion::Enum kD6Motions[] = {PxD6Motion::eLOCKED, PxD6Motion::eLIMITED, PxD6Motion::eFREE};
constexpr PxD6Drive::Enum kD6Drives[] = {
    PxD6Drive::eX, PxD6Drive::eY, PxD6Drive::eZ, PxD6Drive::eTWIST, PxD6Drive::eSWING1, PxD6Drive::eSWING2,
};
constexpr size_t kD6Twist = 3, kD6SwingY = 4, kD6SwingZ = 5;

bool validD6Drive(const BpxD6Drive& drive) {
    return !drive.enabled ||
           (nonnegative(drive.stiffness) && nonnegative(drive.damping) && nonnegative(drive.force_limit));
}

bool validD6Swing(const BpxD6AxisMotion& swing, const BpxD6AxisMotion& other) {
    if (swing.mode != BPX_D6_LIMITED) return true;
    if (other.mode != BPX_D6_FREE) return validAngles(swing.min, swing.max, PxPi);
    // PhysX uses a dual cone for a single limit with the other swing free.
    return swing.min == -swing.max && swing.max > 0.0f && swing.max < PxPiDivTwo;
}

bool validD6(const BpxD6JointOptions& d) {
    if (!isValid(d.drive_pose) || !isFinite(d.drive_linear_velocity) || !isFinite(d.drive_angular_velocity) ||
        !validD6Drive(d.slerp_drive)) {
        return false;
    }
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const BpxD6AxisMotion& motion = d.motion[i];
        const BpxD6Drive& drive = d.drives[i];
        if (motion.mode > BPX_D6_FREE || !validD6Drive(drive) ||
            (drive.enabled && motion.mode == BPX_D6_LOCKED) ||
            (d.slerp_drive.enabled && i >= kD6Twist && (motion.mode == BPX_D6_LOCKED || drive.enabled))) {
            return false;
        }
        if (motion.mode == BPX_D6_LIMITED &&
            (!validSpring(motion.spring) || (i < kD6Twist && !validBounds(motion.min, motion.max)))) {
            return false;
        }
    }
    const BpxD6AxisMotion& swingY = d.motion[kD6SwingY];
    const BpxD6AxisMotion& swingZ = d.motion[kD6SwingZ];
    if (swingY.mode == BPX_D6_LIMITED && swingZ.mode == BPX_D6_LIMITED &&
        !sameSpring(swingY.spring, swingZ.spring)) {
        return false;
    }
    const BpxD6AxisMotion& twist = d.motion[kD6Twist];
    return (twist.mode != BPX_D6_LIMITED || validAngles(twist.min, twist.max, PxTwoPi)) &&
           validD6Swing(d.motion[kD6SwingY], d.motion[kD6SwingZ]) &&
           validD6Swing(d.motion[kD6SwingZ], d.motion[kD6SwingY]);
}

PxD6JointDrive toPxDrive(const BpxD6Drive& drive) {
    return PxD6JointDrive(drive.stiffness, drive.damping, drive.force_limit, drive.acceleration);
}

void configureD6(PxD6Joint& joint, const BpxD6JointOptions& d, const PxTolerancesScale& scale) {
    joint.setAngularDriveConfig(d.slerp_drive.enabled ? PxD6AngularDriveConfig::eSLERP
                                                     : PxD6AngularDriveConfig::eSWING_TWIST);
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const BpxD6AxisMotion& motion = d.motion[i];
        joint.setMotion(kD6Axes[i], kD6Motions[motion.mode]);
        if (motion.mode == BPX_D6_LIMITED && i < kD6Twist) {
            joint.setLinearLimit(kD6Axes[i],
                                 soften(PxJointLinearLimitPair(scale, motion.min, motion.max), motion.spring));
        }
        if (d.drives[i].enabled) joint.setDrive(kD6Drives[i], toPxDrive(d.drives[i]));
    }
    const BpxD6AxisMotion& twist = d.motion[kD6Twist];
    if (twist.mode == BPX_D6_LIMITED) {
        joint.setTwistLimit(soften(PxJointAngularLimitPair(twist.min, twist.max), twist.spring));
    }

    const BpxD6AxisMotion& y = d.motion[kD6SwingY];
    const BpxD6AxisMotion& z = d.motion[kD6SwingZ];
    const bool limitY = y.mode == BPX_D6_LIMITED;
    const bool limitZ = z.mode == BPX_D6_LIMITED;
    // Equal when both are limited (validD6), so either serves.
    const BpxLimitSpring& swingSpring = limitY ? y.spring : z.spring;
    if ((limitY && z.mode == BPX_D6_FREE) || (limitZ && y.mode == BPX_D6_FREE)) {
        joint.setSwingLimit(
            soften(PxJointLimitCone(limitY ? y.max : PxPiDivTwo, limitZ ? z.max : PxPiDivTwo), swingSpring));
    } else if (limitY || limitZ) {
        joint.setPyramidSwingLimit(soften(PxJointLimitPyramid(limitY ? y.min : 0.0f, limitY ? y.max : 0.0f,
                                                              limitZ ? z.min : 0.0f, limitZ ? z.max : 0.0f),
                                          swingSpring));
    }
    if (d.slerp_drive.enabled) joint.setDrive(PxD6Drive::eSLERP, toPxDrive(d.slerp_drive));
    joint.setDrivePosition(toPx(d.drive_pose), false);
    joint.setDriveVelocity(toPx(d.drive_linear_velocity), toPx(d.drive_angular_velocity), false);
}

BpxStatus createJoint(PxPhysics& physics, PxRigidActor* a, PxRigidActor* b, const BpxJointDesc& desc,
                      PxJoint*& joint) {
    const PxTransform f0 = toPx(desc.base.local_frame0);
    const PxTransform f1 = toPx(desc.base.local_frame1);
    switch (desc.kind) {
        case BPX_JOINT_FIXED:
            joint = PxFixedJointCreate(physics, a, f0, b, f1);
            break;
        case BPX_JOINT_REVOLUTE: {
            const BpxRevoluteJointOptions& r = desc.options.revolute;
            if ((r.limit.enabled &&
                 (!validAngles(r.limit.min, r.limit.max, PxTwoPi) || !validSpring(r.limit.spring))) ||
                (r.drive_enabled && (!isFinite(r.target_velocity) || !nonnegative(r.torque_limit)))) {
                return BPX_ERR_INVALID_ARGUMENT;
            }
            PxRevoluteJoint* revolute = PxRevoluteJointCreate(physics, a, f0, b, f1);
            joint = revolute;
            if (revolute == nullptr) break;
            if (r.limit.enabled) {
                revolute->setLimit(soften(PxJointAngularLimitPair(r.limit.min, r.limit.max), r.limit.spring));
                revolute->setRevoluteJointFlag(PxRevoluteJointFlag::eLIMIT_ENABLED, true);
            }
            if (r.drive_enabled) {
                revolute->setDriveVelocity(r.target_velocity, false);
                revolute->setDriveForceLimit(r.torque_limit);
                revolute->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_FREESPIN, r.free_spin);
                revolute->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, true);
            }
            break;
        }
        case BPX_JOINT_PRISMATIC: {
            const BpxJointRange& limit = desc.options.prismatic;
            if (limit.enabled && (!validBounds(limit.min, limit.max) || !validSpring(limit.spring))) {
                return BPX_ERR_INVALID_ARGUMENT;
            }
            PxPrismaticJoint* prismatic = PxPrismaticJointCreate(physics, a, f0, b, f1);
            joint = prismatic;
            if (prismatic != nullptr && limit.enabled) {
                prismatic->setLimit(
                    soften(PxJointLinearLimitPair(physics.getTolerancesScale(), limit.min, limit.max), limit.spring));
                prismatic->setPrismaticJointFlag(PxPrismaticJointFlag::eLIMIT_ENABLED, true);
            }
            break;
        }
        case BPX_JOINT_SPHERICAL: {
            const BpxSphericalJointOptions& s = desc.options.spherical;
            const PxJointLimitCone cone(s.y_angle, s.z_angle);
            if (s.cone_enabled && !cone.isValid()) return BPX_ERR_INVALID_ARGUMENT;
            PxSphericalJoint* spherical = PxSphericalJointCreate(physics, a, f0, b, f1);
            joint = spherical;
            if (spherical != nullptr && s.cone_enabled) {
                spherical->setLimitCone(cone);
                spherical->setSphericalJointFlag(PxSphericalJointFlag::eLIMIT_ENABLED, true);
            }
            break;
        }
        case BPX_JOINT_DISTANCE: {
            const BpxDistanceJointOptions& d = desc.options.distance;
            if (!isPositive(d.tolerance) || (d.min_enabled && !nonnegative(d.min_distance)) ||
                (d.max_enabled && !nonnegative(d.max_distance)) ||
                (d.min_enabled && d.max_enabled && d.min_distance > d.max_distance) ||
                (d.spring_enabled && (!nonnegative(d.stiffness) || !nonnegative(d.damping)))) {
                return BPX_ERR_INVALID_ARGUMENT;
            }
            PxDistanceJoint* distance = PxDistanceJointCreate(physics, a, f0, b, f1);
            joint = distance;
            if (distance == nullptr) break;
            if (d.min_enabled) distance->setMinDistance(d.min_distance);
            if (d.max_enabled) distance->setMaxDistance(d.max_distance);
            if (d.spring_enabled) {
                distance->setStiffness(d.stiffness);
                distance->setDamping(d.damping);
            }
            distance->setTolerance(d.tolerance);
            distance->setDistanceJointFlag(PxDistanceJointFlag::eMIN_DISTANCE_ENABLED, d.min_enabled);
            distance->setDistanceJointFlag(PxDistanceJointFlag::eMAX_DISTANCE_ENABLED, d.max_enabled);
            distance->setDistanceJointFlag(PxDistanceJointFlag::eSPRING_ENABLED, d.spring_enabled);
            break;
        }
        case BPX_JOINT_D6: {
            const BpxD6JointOptions& d = desc.options.d6;
            if (!validD6(d)) return BPX_ERR_INVALID_ARGUMENT;
            PxD6Joint* d6 = PxD6JointCreate(physics, a, f0, b, f1);
            joint = d6;
            if (d6 != nullptr) configureD6(*d6, d, physics.getTolerancesScale());
            break;
        }
        default:
            return BPX_ERR_INVALID_ARGUMENT;
    }
    return joint != nullptr ? BPX_OK : BPX_ERR_CREATION_FAILED;
}
}  // namespace

extern "C" BpxStatus bpx_joint_create(BpxScene* scene, BpxActor* actor0, BpxActor* actor1,
                                      const BpxJointDesc* desc, BpxJoint** out_joint) {
    if (scene == nullptr || actor0 == nullptr || actor1 == nullptr || actor0 == actor1 || desc == nullptr ||
        out_joint == nullptr) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxRigidActor* a = px(actor0);
    PxRigidActor* b = px(actor1);
    const BpxFixedJointDesc& base = desc->base;
    if (bpx_scene_uses_direct_gpu(scene) && desc->kind != BPX_JOINT_D6) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    // A removed actor (bpx_scene_set_actor_enabled) has no scene; the joint joins the
    // simulation once both actors are in it.
    const auto inScene = [&](const PxRigidActor* actor) {
        return actor->getScene() == scene->scene || actor->getScene() == nullptr;
    };
    if (!inScene(a) || !inScene(b) ||
        (!a->is<PxRigidBody>() && !b->is<PxRigidBody>()) ||
        !isValid(base.local_frame0) || !isValid(base.local_frame1) ||
        !nonnegative(base.break_force) || !nonnegative(base.break_torque) ||
        (base.flags & ~BPX_JOINT_FLAG_COLLISION) != 0) {
        return BPX_ERR_INVALID_ARGUMENT;
    }

    PxJoint* joint = nullptr;
    const BpxStatus status = createJoint(*scene->owner->physics, a, b, *desc, joint);
    if (status != BPX_OK) return status;
    joint->userData = reinterpret_cast<void*>(static_cast<uintptr_t>(base.user_data));
    joint->setBreakForce(base.break_force, base.break_torque);
    joint->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, (base.flags & BPX_JOINT_FLAG_COLLISION) != 0);
    if ((base.flags & BPX_JOINT_FLAG_COLLISION) == 0) refilterJointPair(a, b);
    wakeJointActor(a);
    wakeJointActor(b);
    *out_joint = reinterpret_cast<BpxJoint*>(joint);
    return BPX_OK;
}

extern "C" BpxStatus bpx_fixed_joint_create(BpxScene* scene, BpxActor* actor0, BpxActor* actor1,
                                             const BpxFixedJointDesc* desc, BpxJoint** out_joint) {
    if (desc == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    BpxJointDesc joint{};
    joint.base = *desc;
    joint.kind = BPX_JOINT_FIXED;
    return bpx_joint_create(scene, actor0, actor1, &joint, out_joint);
}

extern "C" BpxStatus bpx_joint_force(const BpxJoint* raw, BpxVec3* out_force, BpxVec3* out_torque) {
    if (raw == nullptr || out_force == nullptr || out_torque == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    const PxConstraint* constraint = reinterpret_cast<const PxJoint*>(raw)->getConstraint();
    PxVec3 force(0.0f), torque(0.0f);
    // A joint whose actors are not both in a scene was not simulated.
    if (constraint != nullptr && constraint->getScene() != nullptr) constraint->getForce(force, torque);
    *out_force = fromPx(force);
    *out_torque = fromPx(torque);
    return BPX_OK;
}

extern "C" void bpx_joint_release(BpxJoint* raw) {
    if (raw == nullptr) return;
    auto* joint = reinterpret_cast<PxJoint*>(raw);
    PxRigidActor* a = nullptr;
    PxRigidActor* b = nullptr;
    joint->getActors(a, b);
    const bool collided = joint->getConstraintFlags().isSet(PxConstraintFlag::eCOLLISION_ENABLED);
    joint->release();
    if (!collided) refilterJointPair(a, b);
    wakeJointActor(a);
    wakeJointActor(b);
}

// ---------------------------------------------------------------------------
// Reduced-coordinate articulations
// ---------------------------------------------------------------------------

namespace {
PxArticulationReducedCoordinate* px(BpxArticulation* articulation) {
    return reinterpret_cast<PxArticulationReducedCoordinate*>(articulation);
}

constexpr PxArticulationAxis::Enum kArticulationAxes[] = {
    PxArticulationAxis::eX, PxArticulationAxis::eY, PxArticulationAxis::eZ,
    PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2,
};
constexpr PxArticulationJointType::Enum kArticulationJointTypes[] = {
    PxArticulationJointType::eFIX, PxArticulationJointType::eREVOLUTE,
    PxArticulationJointType::ePRISMATIC, PxArticulationJointType::eSPHERICAL,
};
constexpr PxArticulationMotion::Enum kArticulationMotions[] = {
    PxArticulationMotion::eLOCKED, PxArticulationMotion::eLIMITED, PxArticulationMotion::eFREE,
};

bool validArticulationJoint(const BpxArticulationJointDesc& desc) {
    if (desc.kind > BPX_ARTICULATION_SPHERICAL ||
        !isValid(desc.parent_frame) || !isValid(desc.child_frame)) {
        return false;
    }
    size_t linear = 0, angular = 0;
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const BpxD6AxisMotion& motion = desc.motion[i];
        if (motion.mode > BPX_D6_FREE) return false;
        if (motion.mode == BPX_D6_LOCKED) continue;
        if (i < kD6Twist) ++linear;
        else ++angular;
        const BpxArticulationAxis& axis = desc.axes[i];
        if (!nonnegative(axis.armature) || !nonnegative(axis.max_velocity) ||
            !nonnegative(axis.static_friction) || !nonnegative(axis.dynamic_friction) ||
            !nonnegative(axis.viscous_friction) || axis.dynamic_friction > axis.static_friction) {
            return false;
        }
        if (motion.mode == BPX_D6_LIMITED) {
            if (!validBounds(motion.min, motion.max) || motion.min == motion.max || !hard(motion.spring)) {
                return false;
            }
            const float bound = desc.kind == BPX_ARTICULATION_SPHERICAL ? PxPi : PxTwoPi;
            if (i >= kD6Twist && (motion.min < -bound || motion.max > bound)) return false;
        }
    }
    switch (desc.kind) {
        case BPX_ARTICULATION_FIXED: return linear == 0 && angular == 0;
        case BPX_ARTICULATION_REVOLUTE: return linear == 0 && angular == 1;
        case BPX_ARTICULATION_PRISMATIC: return linear == 1 && angular == 0;
        case BPX_ARTICULATION_SPHERICAL: return linear == 0 && angular > 0;
        default: return false;
    }
}

void configureArticulationJoint(PxArticulationJointReducedCoordinate& joint,
                                const BpxArticulationJointDesc& desc) {
    joint.setParentPose(toPx(desc.parent_frame));
    joint.setChildPose(toPx(desc.child_frame));
    joint.setJointType(kArticulationJointTypes[desc.kind]);
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const BpxD6AxisMotion& motion = desc.motion[i];
        if (motion.mode == BPX_D6_LOCKED) continue;
        const auto axis = kArticulationAxes[i];
        joint.setMotion(axis, kArticulationMotions[motion.mode]);
        if (motion.mode == BPX_D6_LIMITED) {
            joint.setLimitParams(axis, PxArticulationLimit(motion.min, motion.max));
        }
        const BpxArticulationAxis& properties = desc.axes[i];
        joint.setArmature(axis, properties.armature);
        if (properties.max_velocity > 0.0f) joint.setMaxJointVelocity(axis, properties.max_velocity);
        joint.setFrictionParams(axis, PxJointFrictionParams(properties.static_friction, properties.dynamic_friction,
                                                            properties.viscous_friction));
    }
}

// Held in PxArticulationReducedCoordinate::userData.
struct ArticulationData {
    // Created on first read while in a scene; a topology change invalidates it.
    PxArticulationCache* cache = nullptr;

    void releaseCache() {
        if (cache != nullptr) cache->release();
        cache = nullptr;
    }
};

ArticulationData& articulationData(PxArticulationReducedCoordinate& articulation) {
    return *static_cast<ArticulationData*>(articulation.userData);
}

void recordArticulationShapes(PxArticulationReducedCoordinate& articulation) {
    PxArticulationLink* links[16];
    const PxU32 total = articulation.getNbLinks();
    for (PxU32 start = 0; start < total; start += 16) {
        const PxU32 n = articulation.getLinks(links, 16, start);
        for (PxU32 i = 0; i < n; ++i) recordRemovedShapes(*links[i]);
    }
}
}  // namespace

extern "C" BpxStatus bpx_articulation_create(BpxScene* scene, bool fixed_base, bool self_collision,
                                              BpxArticulation** out) {
    if (scene == nullptr || out == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    if (bpx_scene_uses_direct_gpu(scene)) return BPX_ERR_DIRECT_GPU_UNSUPPORTED;
    auto* data = new (std::nothrow) ArticulationData();
    if (data == nullptr) return BPX_ERR_CREATION_FAILED;
    PxArticulationReducedCoordinate* articulation = scene->owner->physics->createArticulationReducedCoordinate();
    if (articulation == nullptr) {
        delete data;
        return BPX_ERR_CREATION_FAILED;
    }
    articulation->userData = data;
    articulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, fixed_base);
    articulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, !self_collision);
    *out = reinterpret_cast<BpxArticulation*>(articulation);
    return BPX_OK;
}

extern "C" void bpx_articulation_release(BpxArticulation* raw) {
    if (raw == nullptr) return;
    auto& articulation = *px(raw);
    ArticulationData* data = &articulationData(articulation);
    data->releaseCache();
    // Remove the articulation while the shape and joint pointers are all live.
    if (PxScene* scene = articulation.getScene()) {
        recordArticulationShapes(articulation);
        scene->removeArticulation(articulation);
    }
    // Mimic joints may only be released off-scene, and before the articulation.
    while (articulation.getNbMimicJoints() > 0) {
        PxArticulationMimicJoint* mimic = nullptr;
        articulation.getMimicJoints(&mimic, 1);
        mimic->release();
        gMimicJoints.fetch_sub(1, std::memory_order_relaxed);
    }
    articulation.release();
    delete data;
}

extern "C" BpxStatus bpx_articulation_set_active(BpxScene* scene, BpxArticulation* raw, bool active) {
    if (scene == nullptr || raw == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    auto& articulation = *px(raw);
    PxScene* owner = articulation.getScene();
    if (owner != nullptr && owner != scene->scene) return BPX_ERR_INVALID_ARGUMENT;
    if (active && owner == nullptr) {
        if (articulation.getNbLinks() == 0) return BPX_ERR_INVALID_ARGUMENT;
        if (!scene->scene->addArticulation(articulation)) return BPX_ERR_CREATION_FAILED;
        // A sleeping articulation stays asleep when re-added, even with new links or
        // mimic joints that should move it.
        articulation.wakeUp();
    } else if (!active && owner != nullptr) {
        articulationData(articulation).releaseCache();
        recordArticulationShapes(articulation);
        owner->removeArticulation(articulation);
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_articulation_link_create(BpxArticulation* raw, BpxActor* parent,
                                                   BpxTransform pose, uint64_t user_data,
                                                   const BpxArticulationJointDesc* desc, BpxActor** out) {
    if (raw == nullptr || out == nullptr || !isValid(pose)) return BPX_ERR_INVALID_ARGUMENT;
    auto& articulation = *px(raw);
    if (articulation.getScene() != nullptr) return BPX_ERR_INVALID_ARGUMENT;
    PxArticulationLink* parent_link = parent == nullptr ? nullptr : px(parent)->is<PxArticulationLink>();
    if (parent == nullptr) {
        if (desc != nullptr || articulation.getNbLinks() != 0) return BPX_ERR_INVALID_ARGUMENT;
    } else if (parent_link == nullptr || &parent_link->getArticulation() != &articulation ||
               desc == nullptr || !validArticulationJoint(*desc)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    auto* link = articulation.createLink(parent_link, toPx(pose));
    if (link == nullptr) return BPX_ERR_CREATION_FAILED;
    link->userData = reinterpret_cast<void*>(static_cast<uintptr_t>(user_data));
    link->setAngularDamping(0.0f);
    link->setActorFlag(PxActorFlag::eSEND_SLEEP_NOTIFIES, true);
    if (desc != nullptr) configureArticulationJoint(*link->getInboundJoint(), *desc);
    *out = reinterpret_cast<BpxActor*>(static_cast<PxRigidActor*>(link));
    return BPX_OK;
}

extern "C" BpxStatus bpx_articulation_link_release(BpxActor* actor) {
    auto* link = actor == nullptr ? nullptr : px(actor)->is<PxArticulationLink>();
    if (link == nullptr || link->getScene() != nullptr || link->getNbChildren() != 0) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    link->release();
    return BPX_OK;
}

extern "C" BpxStatus bpx_articulation_set_drives(BpxActor* actor, const BpxArticulationDrive* drives) {
    auto* link = actor == nullptr ? nullptr : px(actor)->is<PxArticulationLink>();
    if (link == nullptr || drives == nullptr || link->getInboundJoint() == nullptr) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    auto& joint = *link->getInboundJoint();
    float position_bound = PX_MAX_F32;
    if (joint.getJointType() == PxArticulationJointType::eSPHERICAL) position_bound = PxPi;
    if (joint.getJointType() == PxArticulationJointType::eREVOLUTE) position_bound = PxTwoPi;
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const BpxArticulationDrive& d = drives[i];
        if (d.drive.enabled && (!validD6Drive(d.drive) || !isFinite(d.position) ||
            PxAbs(d.position) > position_bound || !isFinite(d.velocity) ||
            joint.getMotion(kArticulationAxes[i]) == PxArticulationMotion::eLOCKED)) {
            return BPX_ERR_INVALID_ARGUMENT;
        }
    }
    for (size_t i = 0; i < BPX_D6_AXIS_COUNT; ++i) {
        const auto axis = kArticulationAxes[i];
        if (joint.getMotion(axis) == PxArticulationMotion::eLOCKED) continue;
        const BpxArticulationDrive& d = drives[i];
        if (d.drive.enabled) {
            const auto mode = d.drive.acceleration ? PxArticulationDriveType::eACCELERATION
                                                   : PxArticulationDriveType::eFORCE;
            joint.setDriveParams(axis, PxArticulationDrive(d.drive.stiffness, d.drive.damping,
                                                           PxPerformanceEnvelope(d.drive.force_limit), mode));
            joint.setDriveTarget(axis, d.position, false);
            joint.setDriveVelocity(axis, d.velocity, false);
        } else {
            joint.setDriveParams(axis, PxArticulationDrive(0.0f, 0.0f, PxPerformanceEnvelope(),
                                                           PxArticulationDriveType::eNONE));
        }
    }
    if (link->getScene() != nullptr) link->getArticulation().wakeUp();
    return BPX_OK;
}

extern "C" uint32_t bpx_articulation_joint_states(BpxArticulation* raw,
                                                  BpxArticulationJointState* out, uint32_t capacity) {
    if (raw == nullptr) return 0;
    auto& articulation = *px(raw);
    const PxU32 total = articulation.getNbLinks();
    if (total == 0 || articulation.getScene() == nullptr) return 0;
    // The root is the first link created and has no inbound joint.
    if (out == nullptr) return total - 1;
    ArticulationData& data = articulationData(articulation);
    if (data.cache == nullptr) data.cache = articulation.createCache();
    if (data.cache != nullptr) {
        articulation.copyInternalStateToCache(*data.cache, PxArticulationCacheFlag::eLINK_INCOMING_JOINT_FORCE);
    }
    PxArticulationLink* links[16];
    const PxU32 end = PxMin(total - 1, capacity);
    for (PxU32 start = 0; start < end; start += 16) {
        const PxU32 n = articulation.getLinks(links, PxMin(16u, end - start), start + 1);
        for (PxU32 i = 0; i < n; ++i) {
            auto& state = out[start + i];
            state = {};
            state.link = userData(links[i]->userData);
            const auto& joint = *links[i]->getInboundJoint();
            for (size_t j = 0; j < BPX_D6_AXIS_COUNT; ++j) {
                const auto axis = kArticulationAxes[j];
                if (joint.getMotion(axis) == PxArticulationMotion::eLOCKED) continue;
                state.position[j] = joint.getJointPosition(axis);
                state.velocity[j] = joint.getJointVelocity(axis);
            }
            if (data.cache != nullptr) {
                const PxSpatialForce& force = data.cache->linkIncomingJointForce[links[i]->getLinkIndex()];
                state.force = fromPx(force.force);
                state.torque = fromPx(force.torque);
            }
        }
    }
    return total - 1;
}

namespace {
PxArticulationLink* childLink(BpxArticulation* articulation, BpxActor* actor) {
    auto* link = actor == nullptr ? nullptr : px(actor)->is<PxArticulationLink>();
    if (link == nullptr || &link->getArticulation() != px(articulation) || link->getInboundJoint() == nullptr) {
        return nullptr;
    }
    return link;
}
}  // namespace

extern "C" BpxStatus bpx_articulation_mimic_create(BpxArticulation* raw, const BpxArticulationMimicDesc* desc,
                                                    BpxArticulationMimic** out) {
    if (raw == nullptr || desc == nullptr || out == nullptr || px(raw)->getScene() != nullptr) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxArticulationLink* a = childLink(raw, desc->link_a);
    PxArticulationLink* b = childLink(raw, desc->link_b);
    if (a == nullptr || b == nullptr || desc->axis_a >= BPX_D6_AXIS_COUNT || desc->axis_b >= BPX_D6_AXIS_COUNT ||
        (a == b && desc->axis_a == desc->axis_b) || !isFinite(desc->gear_ratio) || desc->gear_ratio == 0.0f ||
        !isFinite(desc->offset) || !isFinite(desc->natural_frequency) || !isFinite(desc->damping_ratio)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const auto axisA = kArticulationAxes[desc->axis_a];
    const auto axisB = kArticulationAxes[desc->axis_b];
    const auto& jointA = *a->getInboundJoint();
    const auto& jointB = *b->getInboundJoint();
    if (jointA.getMotion(axisA) == PxArticulationMotion::eLOCKED ||
        jointB.getMotion(axisB) == PxArticulationMotion::eLOCKED) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxArticulationMimicJoint* mimic = px(raw)->createMimicJoint(
        jointA, axisA, jointB, axisB, desc->gear_ratio, desc->offset, desc->natural_frequency, desc->damping_ratio);
    if (mimic == nullptr) return BPX_ERR_CREATION_FAILED;
    gMimicJoints.fetch_add(1, std::memory_order_relaxed);
    *out = reinterpret_cast<BpxArticulationMimic*>(mimic);
    return BPX_OK;
}

extern "C" BpxStatus bpx_articulation_mimic_release(BpxArticulationMimic* raw) {
    if (raw == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    auto* mimic = reinterpret_cast<PxArticulationMimicJoint*>(raw);
    if (mimic->getArticulation().getScene() != nullptr) return BPX_ERR_INVALID_ARGUMENT;
    mimic->release();
    gMimicJoints.fetch_sub(1, std::memory_order_relaxed);
    return BPX_OK;
}

namespace {
// Builds the geometry `g` describes; false if it is invalid.
bool makeGeometry(const BpxGeometry& g, PxGeometryHolder& out) {
    const float* p = g.params;
    switch (g.kind) {
        case BPX_GEOMETRY_SPHERE:
            if (!isPositive(p[0])) return false;
            out.storeAny(PxSphereGeometry(p[0]));
            return true;
        case BPX_GEOMETRY_BOX:
            if (!isPositive(p[0]) || !isPositive(p[1]) || !isPositive(p[2])) return false;
            out.storeAny(PxBoxGeometry(p[0], p[1], p[2]));
            return true;
        case BPX_GEOMETRY_CAPSULE:
            if (!isPositive(p[0]) || !isPositive(p[1])) return false;
            out.storeAny(PxCapsuleGeometry(p[0], p[1]));
            return true;
        case BPX_GEOMETRY_PLANE: out.storeAny(PxPlaneGeometry()); return true;
        case BPX_GEOMETRY_CYLINDER:
            if (!isPositive(p[0]) || !isPositive(p[1])) return false;
            out.storeAny(PxConvexCoreGeometry(PxConvexCore::Cylinder(p[1], p[0])));
            return true;
        case BPX_GEOMETRY_CONE:
            if (!isPositive(p[0]) || !isPositive(p[1])) return false;
            out.storeAny(PxConvexCoreGeometry(PxConvexCore::Cone(p[1], p[0])));
            return true;
        default: break;
    }
    if (g.mesh == nullptr) return false;
    const PxBase& mesh = *reinterpret_cast<const PxBase*>(g.mesh);
    switch (g.kind) {
        case BPX_GEOMETRY_CONVEX: {
            const PxConvexMesh* convex = mesh.is<PxConvexMesh>();
            if (convex == nullptr || !isPositive(p[0]) || !isPositive(p[1]) || !isPositive(p[2])) return false;
            out.storeAny(PxConvexMeshGeometry(const_cast<PxConvexMesh*>(convex), PxMeshScale(PxVec3(p[0], p[1], p[2]))));
            return true;
        }
        case BPX_GEOMETRY_TRIANGLE_MESH: {
            const PxTriangleMesh* triangles = mesh.is<PxTriangleMesh>();
            if (triangles == nullptr || !isPositive(p[0]) || !isPositive(p[1]) || !isPositive(p[2])) return false;
            out.storeAny(
                PxTriangleMeshGeometry(const_cast<PxTriangleMesh*>(triangles), PxMeshScale(PxVec3(p[0], p[1], p[2]))));
            return true;
        }
        case BPX_GEOMETRY_HEIGHT_FIELD: {
            const PxHeightField* field = mesh.is<PxHeightField>();
            if (field == nullptr || !isPositive(p[0]) || !isPositive(p[1]) || !isPositive(p[2])) return false;
            out.storeAny(PxHeightFieldGeometry(const_cast<PxHeightField*>(field), PxMeshGeometryFlags(), p[1], p[0], p[2]));
            return true;
        }
        default: return false;
    }
}

}  // namespace

extern "C" BpxStatus bpx_actor_attach_shape(BpxActor* actor, const BpxShapeDesc* desc, BpxShape** out_shape) {
    if (actor == nullptr || desc == nullptr || desc->material == nullptr || out_shape == nullptr) {
        return BPX_ERR_INVALID_ARGUMENT;
    }

    if (!isValid(desc->local_pose)) return BPX_ERR_INVALID_ARGUMENT;
    const PxTransform localPose = toPx(desc->local_pose);

    PxShapeFlags flags;
    if (desc->flags & BPX_SHAPE_FLAG_SIMULATION) flags |= PxShapeFlag::eSIMULATION_SHAPE;
    if (desc->flags & BPX_SHAPE_FLAG_SCENE_QUERY) flags |= PxShapeFlag::eSCENE_QUERY_SHAPE;
    if (desc->flags & BPX_SHAPE_FLAG_TRIGGER) flags |= PxShapeFlag::eTRIGGER_SHAPE;
    if (desc->flags & BPX_SHAPE_FLAG_VISUALIZATION) flags |= PxShapeFlag::eVISUALIZATION;
    // PhysX rejects shapes that are both simulation and trigger shapes.
    if ((desc->flags & BPX_SHAPE_FLAG_SIMULATION) && (desc->flags & BPX_SHAPE_FLAG_TRIGGER)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }

    const PxMaterial& material = *px(desc->material);
    PxRigidActor& rigid = *px(actor);
    PxGeometryHolder geometry;
    if (!makeGeometry(desc->geometry, geometry)) return BPX_ERR_INVALID_ARGUMENT;
    if (desc->geometry.kind == BPX_GEOMETRY_PLANE && rigid.getConcreteType() != PxConcreteType::eRIGID_STATIC) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (!hasVolume(geometry.any())) {
        const PxRigidBody* body = rigid.is<PxRigidBody>();
        if (body != nullptr && !isKinematic(*body)) return BPX_ERR_INVALID_ARGUMENT;
    }
    // A cylinder or cone may bring a controller companion.
    if (!reserveAggregateShapes(rigid, 2)) return BPX_ERR_CREATION_FAILED;
    PxShape* shape = nullptr;
    if (desc->extra_material_count == 0) {
        shape = PxRigidActorExt::createExclusiveShape(rigid, geometry.any(), material, flags);
    } else {
        const uint32_t kind = desc->geometry.kind;
        if (desc->extra_materials == nullptr || desc->extra_material_count >= 0xffff ||
            (kind != BPX_GEOMETRY_TRIANGLE_MESH && kind != BPX_GEOMETRY_HEIGHT_FIELD)) {
            return BPX_ERR_INVALID_ARGUMENT;
        }
        // createExclusiveShape takes non-const pointers but does not modify the materials.
        std::vector<PxMaterial*> slots{const_cast<PxMaterial*>(&material)};
        for (uint32_t i = 0; i < desc->extra_material_count; ++i) {
            if (desc->extra_materials[i] == nullptr) return BPX_ERR_INVALID_ARGUMENT;
            slots.push_back(const_cast<PxMaterial*>(px(desc->extra_materials[i])));
        }
        shape = PxRigidActorExt::createExclusiveShape(rigid, geometry.any(), slots.data(),
                                                      static_cast<PxU16>(slots.size()), flags);
    }
    if (shape == nullptr) return BPX_ERR_CREATION_FAILED;

    // NaN keeps the default; the pair must satisfy rest < contact, contact >= 0.
    const PxReal contactOffset = std::isnan(desc->contact_offset) ? shape->getContactOffset() : desc->contact_offset;
    const PxReal restOffset = std::isnan(desc->rest_offset) ? shape->getRestOffset() : desc->rest_offset;
    if (!isFinite(contactOffset) || !isFinite(restOffset) || contactOffset < 0.0f || restOffset >= contactOffset) {
        rigid.detachShape(*shape);
        return BPX_ERR_INVALID_ARGUMENT;
    }
    // Set in an order that keeps rest < contact at every point.
    if (restOffset < shape->getContactOffset()) {
        shape->setRestOffset(restOffset);
        shape->setContactOffset(contactOffset);
    } else {
        shape->setContactOffset(contactOffset);
        shape->setRestOffset(restOffset);
    }

    shape->setLocalPose(localPose);
    shape->userData = reinterpret_cast<void*>(static_cast<uintptr_t>(desc->user_data));
    shape->setSimulationFilterData(toFilterData(desc->filter, desc->filter_id));
    shape->setQueryFilterData(PxFilterData(desc->filter.memberships, 0, 0, 0));
    if (!attachCompanion(rigid, *shape, desc->geometry, material)) {
        rigid.detachShape(*shape);
        return BPX_ERR_CREATION_FAILED;
    }

    *out_shape = reinterpret_cast<BpxShape*>(shape);
    return BPX_OK;
}

extern "C" void bpx_actor_detach_shape(BpxActor* actor, BpxShape* shape) {
    if (actor == nullptr || shape == nullptr) return;
    // Exclusive shapes are owned by the actor alone, so detaching releases them.
    const PxScene* pxScene = px(actor)->getScene();
    if (pxScene != nullptr && pxScene->userData != nullptr) {
        static_cast<BpxScene*>(pxScene->userData)->events.recordRemoved(px(shape), *px(actor));
    }
    if (PxShape* companion = findCompanion(*px(actor), *px(shape))) px(actor)->detachShape(*companion);
    px(actor)->detachShape(*px(shape));
}

extern "C" BpxStatus bpx_shape_set_local_pose(BpxShape* shape, BpxTransform local_pose) {
    if (shape == nullptr || !isValid(local_pose)) return BPX_ERR_INVALID_ARGUMENT;
    px(shape)->setLocalPose(toPx(local_pose));
    if (const PxRigidActor* actor = px(shape)->getActor()) {
        if (PxShape* companion = findCompanion(*actor, *px(shape))) companion->setLocalPose(toPx(local_pose));
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_shape_set_filter(BpxShape* shape, BpxFilter filter) {
    if (shape == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    PxShape& native = *px(shape);
    const PxFilterData previous = native.getSimulationFilterData();
    if (previous.word0 != filter.memberships || previous.word1 != filter.filters) {
        if (const PxRigidActor* actor = native.getActor()) {
            if (BpxScene* scene = actorScene(*actor)) scene->controllerFiltersChanged = true;
        }
    }
    native.setSimulationFilterData(toFilterData(filter, previous.word3));
    native.setQueryFilterData(PxFilterData(filter.memberships, 0, 0, 0));
    if (const PxRigidActor* actor = native.getActor()) {
        if (PxShape* companion = findCompanion(*actor, native)) {
            companion->setSimulationFilterData(native.getSimulationFilterData());
        }
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_shape_set_material(BpxShape* shape, const BpxMaterial* material) {
    if (shape == nullptr || material == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    // setMaterials takes non-const pointers but does not modify the materials.
    PxMaterial* m = const_cast<PxMaterial*>(px(material));
    px(shape)->setMaterials(&m, 1);
    return BPX_OK;
}

// ---------------------------------------------------------------------------
// Scene queries
// ---------------------------------------------------------------------------

namespace {

// Skips shapes and actors whose user data is in a sorted list. Runs on the calling
// thread; holds no state that queries share.
class ExcludeFilter final : public PxQueryFilterCallback {
public:
    ExcludeFilter(const uint64_t* exclude, uint32_t count) : begin(exclude), end(exclude + count) {}

    PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape, const PxRigidActor* actor,
                                   PxHitFlags&) override {
        if (excluded(userData(shape->userData)) || excluded(userData(actor->userData))) return PxQueryHitType::eNONE;
        return PxQueryHitType::eBLOCK;
    }

    PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit&, const PxShape*,
                                    const PxRigidActor*) override {
        return PxQueryHitType::eBLOCK;
    }

private:
    const uint64_t* begin;
    const uint64_t* end;

    bool excluded(uint64_t value) const { return std::binary_search(begin, end, value); }
};

// A query's filter data and callback, or `valid == false` if it can hit nothing.
struct QuerySetup {
    PxQueryFilterData data;
    ExcludeFilter exclude;
    bool hasExclude;
    bool valid;

    QuerySetup(const BpxScene* scene, const BpxQueryFilter* f, bool touches)
        : exclude(f != nullptr ? f->exclude : nullptr, f != nullptr && f->exclude != nullptr ? f->exclude_count : 0),
          hasExclude(f != nullptr && f->exclude != nullptr && f->exclude_count > 0),
          valid(f != nullptr) {
        if (!valid) return;
        PxQueryFlags flags;
        if (f->flags & BPX_QUERY_STATIC) flags |= PxQueryFlag::eSTATIC;
        // Direct GPU does not keep CPU scene-query poses current for moving actors.
        if ((f->flags & BPX_QUERY_DYNAMIC) && !bpx_scene_uses_direct_gpu(scene)) flags |= PxQueryFlag::eDYNAMIC;
        valid = f->mask != 0 && (flags.isSet(PxQueryFlag::eSTATIC) || flags.isSet(PxQueryFlag::eDYNAMIC));
        if (hasExclude) flags |= PxQueryFlag::ePREFILTER;
        if (touches) flags |= PxQueryFlag::eNO_BLOCK;
        else if (f->flags & BPX_QUERY_ANY_HIT) flags |= PxQueryFlag::eANY_HIT;
        data = PxQueryFilterData(PxFilterData(f->mask, 0, 0, 0), flags);
    }

    PxQueryFilterCallback* callback() { return hasExclude ? &exclude : nullptr; }
};

BpxQueryHit toHit(const PxActorShape& target) {
    BpxQueryHit out{};
    out.collider = userData(target.shape->userData);
    out.body = userData(target.actor->userData);
    out.flags = BPX_HIT_FOUND;
    out.face_index = BPX_NO_FACE;
    out.material_index = BPX_NO_FACE;
    return out;
}

BpxQueryHit toHit(const PxActorShape& target, const PxLocationHit& hit) {
    BpxQueryHit out = toHit(target);
    out.position = BpxVec3{hit.position.x, hit.position.y, hit.position.z};
    out.normal = BpxVec3{hit.normal.x, hit.normal.y, hit.normal.z};
    out.distance = hit.distance;
    if (hit.hadInitialOverlap()) out.flags |= BPX_HIT_INITIAL_OVERLAP;
    // Convex meshes report polygon indices, which are not triangles.
    if (hit.flags.isSet(PxHitFlag::eFACE_INDEX) && hasTriangles(*target.shape)) {
        out.face_index = originalFace(*target.shape, hit.faceIndex);
        out.material_index = faceMaterial(*target.shape, hit.faceIndex);
    }
    return out;
}

BpxQueryHit toHit(const PxOverlapHit& hit) { return toHit(static_cast<const PxActorShape&>(hit)); }
BpxQueryHit toHit(const PxRaycastHit& hit) {
    BpxQueryHit out = toHit(hit, hit);
    if (out.face_index != BPX_NO_FACE && hit.flags.isSet(PxHitFlag::eUV)) {
        out.u = hit.u;
        out.v = hit.v;
    }
    return out;
}
BpxQueryHit toHit(const PxSweepHit& hit) { return toHit(hit, hit); }

const PxHitFlags RAY_HIT_FLAGS = PxHitFlag::eDEFAULT | PxHitFlag::eUV;

// Collects every touching hit, however many there are.
template <typename Hit>
class CollectAll final : public PxHitCallback<Hit> {
public:
    std::vector<BpxQueryHit> hits;

    CollectAll() : PxHitCallback<Hit>(buffer, 64) {}

    PxAgain processTouches(const Hit* touches, PxU32 count) override {
        for (PxU32 i = 0; i < count; ++i) hits.push_back(toHit(touches[i]));
        return true;
    }

    // Moves hits PhysX left in the buffer into `hits`.
    void flush() {
        if (this->nbTouches > 0) {
            processTouches(buffer, this->nbTouches);
            this->nbTouches = 0;
        }
    }

    // Copies the hits, including any PhysX left in the buffer, and returns the total.
    uint32_t copy(BpxQueryHit* out, uint32_t capacity) {
        flush();
        const uint32_t total = static_cast<uint32_t>(hits.size());
        if (out != nullptr) {
            const uint32_t n = total < capacity ? total : capacity;
            if (n > 0) std::memcpy(out, hits.data(), sizeof(BpxQueryHit) * n);
        }
        return total;
    }

private:
    Hit buffer[64];
};

bool validRay(const BpxRay& ray) {
    return isFinite(ray.origin) && isFinite(ray.direction) && isFinite(ray.max_distance) && ray.max_distance >= 0.0f &&
           toPx(ray.direction).isNormalized();
}

// Geometry for sweeps and overlaps, which PhysX does not support for planes.
bool queryGeometry(const BpxGeometry* g, BpxTransform pose, PxGeometryHolder& out) {
    return g != nullptr && g->kind != BPX_GEOMETRY_PLANE && g->kind != BPX_GEOMETRY_TRIANGLE_MESH &&
           g->kind != BPX_GEOMETRY_HEIGHT_FIELD && isValid(pose) && makeGeometry(*g, out);
}

}  // namespace

extern "C" uint32_t bpx_scene_raycast(const BpxScene* scene, const BpxRay* rays, uint32_t count,
                                      const BpxQueryFilter* filter, BpxQueryHit* out) {
    if (scene == nullptr || (count > 0 && (rays == nullptr || out == nullptr))) return 0;
    QuerySetup setup(scene, filter, false);
    uint32_t found = 0;
    for (uint32_t i = 0; i < count; ++i) {
        out[i] = BpxQueryHit{};
        const BpxRay& ray = rays[i];
        if (!setup.valid || !validRay(ray)) continue;
        PxRaycastBuffer hit;
        if (scene->scene->raycast(toPx(ray.origin), toPx(ray.direction), ray.max_distance, hit, RAY_HIT_FLAGS,
                                  setup.data, setup.callback()) &&
            hit.hasBlock) {
            out[i] = toHit(hit.block);
            ++found;
        }
    }
    return found;
}

extern "C" uint32_t bpx_scene_raycast_all(const BpxScene* scene, const BpxRay* ray, const BpxQueryFilter* filter,
                                          BpxQueryHit* out, uint32_t capacity) {
    if (scene == nullptr || ray == nullptr || !validRay(*ray)) return 0;
    QuerySetup setup(scene, filter, true);
    if (!setup.valid) return 0;
    CollectAll<PxRaycastHit> hits;
    scene->scene->raycast(toPx(ray->origin), toPx(ray->direction), ray->max_distance, hits, RAY_HIT_FLAGS,
                          setup.data, setup.callback());
    return hits.copy(out, capacity);
}

namespace {

bool sweepOne(const BpxScene& scene, QuerySetup& setup, const BpxGeometry* geometry, BpxTransform pose,
              BpxVec3 direction, float max_distance, BpxQueryHit& out) {
    out = BpxQueryHit{};
    out.face_index = BPX_NO_FACE;
    PxGeometryHolder holder;
    if (!setup.valid || !queryGeometry(geometry, pose, holder) || !isFinite(direction) ||
        !toPx(direction).isNormalized() || !isFinite(max_distance) || max_distance < 0.0f) {
        return false;
    }
    PxSweepBuffer hit;
    if (!scene.scene->sweep(holder.any(), toPx(pose), toPx(direction), max_distance, hit, PxHitFlag::eDEFAULT,
                            setup.data, setup.callback()) ||
        !hit.hasBlock) {
        return false;
    }
    out = toHit(hit.block);
    return true;
}

}  // namespace

extern "C" bool bpx_scene_sweep(const BpxScene* scene, const BpxGeometry* geometry, BpxTransform pose,
                                BpxVec3 direction, float max_distance, const BpxQueryFilter* filter,
                                BpxQueryHit* out) {
    if (scene == nullptr || out == nullptr) return false;
    QuerySetup setup(scene, filter, false);
    return sweepOne(*scene, setup, geometry, pose, direction, max_distance, *out);
}

extern "C" uint32_t bpx_scene_sweep_batch(const BpxScene* scene, const BpxShapeCast* casts, uint32_t count,
                                          const BpxQueryFilter* filter, BpxQueryHit* out) {
    if (scene == nullptr || (count > 0 && (casts == nullptr || out == nullptr))) return 0;
    QuerySetup setup(scene, filter, false);
    uint32_t found = 0;
    for (uint32_t i = 0; i < count; ++i) {
        const BpxShapeCast& c = casts[i];
        if (sweepOne(*scene, setup, &c.geometry, c.pose, c.direction, c.max_distance, out[i])) ++found;
    }
    return found;
}

extern "C" uint32_t bpx_scene_overlap(const BpxScene* scene, const BpxGeometry* geometry, BpxTransform pose,
                                      const BpxQueryFilter* filter, BpxQueryHit* out, uint32_t capacity) {
    if (scene == nullptr) return 0;
    PxGeometryHolder holder;
    if (!queryGeometry(geometry, pose, holder)) return 0;
    QuerySetup setup(scene, filter, true);
    if (!setup.valid) return 0;
    CollectAll<PxOverlapHit> hits;
    scene->scene->overlap(holder.any(), toPx(pose), hits, setup.data, setup.callback());
    return hits.copy(out, capacity);
}

extern "C" uint32_t bpx_scene_overlap_batch(const BpxScene* scene, const BpxShapeOverlap* queries, uint32_t count,
                                            const BpxQueryFilter* filter, BpxQueryHit* out, uint32_t capacity,
                                            uint32_t* out_ends) {
    if (scene == nullptr || (count > 0 && (queries == nullptr || out_ends == nullptr))) return 0;
    QuerySetup setup(scene, filter, true);
    CollectAll<PxOverlapHit> hits;
    for (uint32_t i = 0; i < count; ++i) {
        PxGeometryHolder holder;
        if (setup.valid && queryGeometry(&queries[i].geometry, queries[i].pose, holder)) {
            scene->scene->overlap(holder.any(), toPx(queries[i].pose), hits, setup.data, setup.callback());
            hits.flush();
        }
        out_ends[i] = static_cast<uint32_t>(hits.hits.size());
    }
    return hits.copy(out, capacity);
}

namespace {

// Squared distance from `point` to the shape, 0 inside, or a negative value if the
// geometry is not supported. Writes the closest point when the distance is positive.
PxReal shapePointDistance(const PxShape& shape, const PxTransform& pose, const PxVec3& point, PxVec3* closest) {
    const PxGeometry& geometry = shape.getGeometry();
    switch (geometry.getType()) {
        case PxGeometryType::ePLANE: {
            // The solid side of a plane is x <= 0 in its frame.
            const PxVec3 local = pose.transformInv(point);
            if (local.x <= 0.0f) return 0.0f;
            if (closest != nullptr) *closest = pose.transform(PxVec3(0.0f, local.y, local.z));
            return local.x * local.x;
        }
        case PxGeometryType::eHEIGHTFIELD: return -1.0f;
        default: return PxGeometryQuery::pointDistance(point, geometry, pose, closest);
    }
}

// Every overlap hit, with its shape and actor.
class CollectOverlaps final : public PxHitCallback<PxOverlapHit> {
public:
    std::vector<PxOverlapHit> hits;

    CollectOverlaps() : PxHitCallback<PxOverlapHit>(buffer, 64) {}

    PxAgain processTouches(const PxOverlapHit* touches, PxU32 count) override {
        hits.insert(hits.end(), touches, touches + count);
        return true;
    }

    void flush() {
        if (this->nbTouches > 0) {
            processTouches(buffer, this->nbTouches);
            this->nbTouches = 0;
        }
    }

private:
    PxOverlapHit buffer[64];
};

}  // namespace

extern "C" uint32_t bpx_scene_point_overlap(const BpxScene* scene, BpxVec3 point, const BpxQueryFilter* filter,
                                            BpxQueryHit* out, uint32_t capacity) {
    if (scene == nullptr || !isFinite(point)) return 0;
    QuerySetup setup(scene, filter, true);
    if (!setup.valid) return 0;
    // Candidates from a tiny sphere, then an exact test against each shape.
    const PxVec3 p = toPx(point);
    CollectOverlaps candidates;
    scene->scene->overlap(PxSphereGeometry(1e-4f * scene->owner->scale.length), PxTransform(p), candidates,
                          setup.data, setup.callback());
    candidates.flush();
    uint32_t total = 0;
    for (const PxOverlapHit& hit : candidates.hits) {
        const PxGeometryType::Enum type = hit.shape->getGeometry().getType();
        if (type == PxGeometryType::eTRIANGLEMESH || type == PxGeometryType::eHEIGHTFIELD) continue;
        if (shapePointDistance(*hit.shape, PxShapeExt::getGlobalPose(*hit.shape, *hit.actor), p, nullptr) != 0.0f) {
            continue;
        }
        if (out != nullptr && total < capacity) out[total] = toHit(hit);
        ++total;
    }
    return total;
}

extern "C" BpxStatus bpx_shape_closest_point(const BpxShape* shape, BpxVec3 point, BpxVec3* out_point,
                                            float* out_distance) {
    if (shape == nullptr || out_point == nullptr || out_distance == nullptr || !isFinite(point)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const PxShape& s = *reinterpret_cast<const PxShape*>(shape);
    const PxRigidActor* actor = s.getActor();
    if (actor == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    const PxVec3 p = toPx(point);
    PxVec3 closest = p;
    const PxReal squared = shapePointDistance(s, PxShapeExt::getGlobalPose(s, *actor), p, &closest);
    if (!(squared >= 0.0f)) return BPX_ERR_INVALID_ARGUMENT;
    if (squared == 0.0f) closest = p;
    *out_point = BpxVec3{closest.x, closest.y, closest.z};
    *out_distance = PxSqrt(squared);
    return BPX_OK;
}

extern "C" bool bpx_shape_penetration(const BpxShape* shape, const BpxGeometry* geometry, BpxTransform pose,
                                      BpxVec3* out_direction, float* out_depth) {
    if (shape == nullptr || out_direction == nullptr || out_depth == nullptr) return false;
    const PxShape& s = *reinterpret_cast<const PxShape*>(shape);
    const PxRigidActor* actor = s.getActor();
    PxGeometryHolder holder;
    if (actor == nullptr || !queryGeometry(geometry, pose, holder)) return false;
    PxVec3 direction;
    PxReal depth = 0.0f;
    if (!PxGeometryQuery::computePenetration(direction, depth, holder.any(), toPx(pose), s.getGeometry(),
                                             PxShapeExt::getGlobalPose(s, *actor))) {
        return false;
    }
    *out_direction = BpxVec3{direction.x, direction.y, direction.z};
    *out_depth = depth;
    return true;
}

// ---------------------------------------------------------------------------
// Meshes
// ---------------------------------------------------------------------------

namespace {

PxCookingParams cookingParams(const BpxPhysics& physics, bool gpu) {
    PxCookingParams params(physics.scale);
    // Only a CUDA scene needs the extra narrow-phase data.
    params.buildGPUData = gpu;
    return params;
}

// Moves the stream's bytes into a malloc'd buffer the caller frees with bpx_bytes_free.
BpxStatus takeBytes(PxDefaultMemoryOutputStream& stream, BpxBytes* out) {
    const PxU32 size = stream.getSize();
    if (size == 0) return BPX_ERR_CREATION_FAILED;
    uint8_t* data = static_cast<uint8_t*>(std::malloc(size));
    if (data == nullptr) return BPX_ERR_CREATION_FAILED;
    std::memcpy(data, stream.getData(), size);
    out->data = data;
    out->len = size;
    return BPX_OK;
}

bool validPoints(const BpxVec3* points, uint32_t count) {
    if (points == nullptr) return false;
    for (uint32_t i = 0; i < count; ++i) {
        if (!isFinite(points[i])) return false;
    }
    return true;
}

}  // namespace

extern "C" void bpx_bytes_free(BpxBytes bytes) { std::free(bytes.data); }

extern "C" BpxStatus bpx_cook_convex(const BpxPhysics* physics, const BpxVec3* points, uint32_t count,
                                    bool gpu, BpxBytes* out) {
    if (physics == nullptr || out == nullptr || count < 4 || !validPoints(points, count)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    *out = BpxBytes{nullptr, 0};
    PxConvexMeshDesc desc;
    desc.points.count = count;
    desc.points.stride = sizeof(BpxVec3);
    desc.points.data = points;
    desc.flags = PxConvexFlag::eCOMPUTE_CONVEX | PxConvexFlag::eSHIFT_VERTICES;
    PxDefaultMemoryOutputStream stream;
    PxConvexMeshCookingResult::Enum result;
    if (!PxCookConvexMesh(cookingParams(*physics, gpu), desc, stream, &result) ||
        result != PxConvexMeshCookingResult::eSUCCESS) {
        return BPX_ERR_CREATION_FAILED;
    }
    return takeBytes(stream, out);
}

extern "C" BpxStatus bpx_cook_triangle_mesh(const BpxPhysics* physics, const BpxVec3* vertices,
                                            uint32_t vertex_count, const uint32_t* indices,
                                            uint32_t triangle_count, const uint16_t* material_indices,
                                            float sdf_spacing, bool gpu, BpxBytes* out) {
    if (physics == nullptr || out == nullptr || vertex_count < 3 || triangle_count == 0 || indices == nullptr ||
        !validPoints(vertices, vertex_count) || !std::isfinite(sdf_spacing) || sdf_spacing < 0.0f ||
        (sdf_spacing > 0.0f && material_indices != nullptr)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    for (uint64_t i = 0; i < uint64_t{triangle_count} * 3; ++i) {
        if (indices[i] >= vertex_count) return BPX_ERR_INVALID_ARGUMENT;
    }
    *out = BpxBytes{nullptr, 0};
    PxTriangleMeshDesc desc;
    desc.points.count = vertex_count;
    desc.points.stride = sizeof(BpxVec3);
    desc.points.data = vertices;
    desc.triangles.count = triangle_count;
    desc.triangles.stride = 3 * sizeof(uint32_t);
    desc.triangles.data = indices;
    if (material_indices != nullptr) {
        desc.materialIndices.stride = sizeof(PxMaterialTableIndex);
        desc.materialIndices.data = material_indices;
    }
    PxSDFDesc sdf;
    if (sdf_spacing > 0.0f) {
        PxBounds3 bounds = PxBounds3::empty();
        for (uint32_t i = 0; i < vertex_count; ++i) bounds.include(toPx(vertices[i]));
        const PxVec3 cells = bounds.getDimensions() / sdf_spacing;
        if (cells.maxElement() > float(BPX_SDF_MAX_CELLS)) return BPX_ERR_INVALID_ARGUMENT;
        // Values from the PhysX SDF snippets: sparse 6^3 subgrids with 16-bit samples.
        sdf.spacing = sdf_spacing;
        sdf.subgridSize = 6;
        sdf.bitsPerSubgridPixel = PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL;
        sdf.numThreadsForSdfConstruction = PxMax(1u, PxU32(std::thread::hardware_concurrency()));
        desc.sdfDesc = &sdf;
    }
    PxDefaultMemoryOutputStream stream;
    PxTriangleMeshCookingResult::Enum result;
    if (!PxCookTriangleMesh(cookingParams(*physics, gpu), desc, stream, &result) ||
        result == PxTriangleMeshCookingResult::eFAILURE) {
        return BPX_ERR_CREATION_FAILED;
    }
    return takeBytes(stream, out);
}

extern "C" BpxStatus bpx_mesh_create(BpxPhysics* physics, uint32_t kind, const uint8_t* data, size_t len,
                                     BpxMesh** out) {
    if (physics == nullptr || physics->physics == nullptr || data == nullptr || len == 0 || out == nullptr ||
        len > UINT32_MAX) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxDefaultMemoryInputData input(const_cast<PxU8*>(data), static_cast<PxU32>(len));
    PxBase* mesh = nullptr;
    switch (kind) {
        case BPX_MESH_CONVEX: mesh = physics->physics->createConvexMesh(input); break;
        case BPX_MESH_TRIANGLES: mesh = physics->physics->createTriangleMesh(input); break;
        default: return BPX_ERR_INVALID_ARGUMENT;
    }
    if (mesh == nullptr) return BPX_ERR_CREATION_FAILED;
    *out = reinterpret_cast<BpxMesh*>(mesh);
    return BPX_OK;
}

extern "C" BpxStatus bpx_height_field_create(BpxPhysics* physics, uint32_t rows, uint32_t columns,
                                             const int16_t* heights, const uint8_t* materials, BpxMesh** out) {
    if (physics == nullptr || physics->physics == nullptr || rows < 2 || columns < 2 || heights == nullptr ||
        out == nullptr || uint64_t{rows} * columns > UINT32_MAX) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    std::vector<PxHeightFieldSample> samples(size_t{rows} * columns);
    for (size_t i = 0; i < samples.size(); ++i) {
        samples[i].height = heights[i];
        samples[i].materialIndex0 = 0;
        samples[i].materialIndex1 = 0;
    }
    if (materials != nullptr) {
        // A cell's two triangles take their materials from its first sample.
        for (uint32_t row = 0; row + 1 < rows; ++row) {
            for (uint32_t column = 0; column + 1 < columns; ++column) {
                const uint8_t material = materials[size_t{row} * (columns - 1) + column];
                if (material > BPX_HEIGHT_FIELD_HOLE) return BPX_ERR_INVALID_ARGUMENT;
                PxHeightFieldSample& sample = samples[size_t{row} * columns + column];
                sample.materialIndex0 = material;
                sample.materialIndex1 = material;
            }
        }
    }
    PxHeightFieldDesc desc;
    desc.nbRows = rows;
    desc.nbColumns = columns;
    desc.samples.data = samples.data();
    desc.samples.stride = sizeof(PxHeightFieldSample);
    PxHeightField* field = PxCreateHeightField(desc, physics->physics->getPhysicsInsertionCallback());
    if (field == nullptr) return BPX_ERR_CREATION_FAILED;
    *out = reinterpret_cast<BpxMesh*>(field);
    return BPX_OK;
}

extern "C" uint32_t bpx_mesh_max_material_index(const BpxMesh* mesh) {
    if (mesh == nullptr) return 0;
    const PxBase* base = reinterpret_cast<const PxBase*>(mesh);
    PxU32 highest = 0;
    if (const PxTriangleMesh* triangles = base->is<PxTriangleMesh>()) {
        // Meshes cooked without material indices report 0xffff.
        for (PxU32 i = 0; i < triangles->getNbTriangles(); ++i) {
            const PxMaterialTableIndex index = triangles->getTriangleMaterialIndex(i);
            if (index != 0xffff) highest = PxMax(highest, PxU32(index));
        }
    } else if (const PxHeightField* field = base->is<PxHeightField>()) {
        const PxU32 count = 2 * field->getNbRows() * field->getNbColumns();
        for (PxU32 i = 0; i < count; ++i) {
            const PxMaterialTableIndex index = field->getTriangleMaterialIndex(i);
            if (index != PxHeightFieldMaterial::eHOLE) highest = PxMax(highest, PxU32(index));
        }
    }
    return highest;
}

extern "C" bool bpx_mesh_has_sdf(const BpxMesh* mesh) {
    if (mesh == nullptr) return false;
    const PxTriangleMesh* triangles = reinterpret_cast<const PxBase*>(mesh)->is<PxTriangleMesh>();
    return triangles != nullptr && triangles->getSDF() != nullptr;
}

extern "C" void bpx_mesh_release(BpxMesh* mesh) {
    if (mesh == nullptr) return;
    PxBase* base = reinterpret_cast<PxBase*>(mesh);
    if (PxConvexMesh* convex = base->is<PxConvexMesh>()) {
        convex->release();
    } else if (PxTriangleMesh* triangles = base->is<PxTriangleMesh>()) {
        triangles->release();
    } else if (PxHeightField* field = base->is<PxHeightField>()) {
        field->release();
    }
}

// ---------------------------------------------------------------------------
// Cloth
// ---------------------------------------------------------------------------

#if PX_SUPPORT_GPU_PHYSX
struct BpxClothPin {
    BpxCloth* cloth = nullptr;
    PxDeformableAttachment* attachment = nullptr;
};

struct BpxCloth {
    BpxScene* scene = nullptr;
    PxDeformableSurface* surface = nullptr;
    PxDeformableSurfaceMaterial* material = nullptr;
    PxTriangleMesh* mesh = nullptr;
    PxU32 vertexCount = 0;
    // Pinned host mirrors. `positions` holds the positions last read from the GPU.
    PxVec4* positions = nullptr;
    PxVec4* velocities = nullptr;
    PxVec4* restPositions = nullptr;
    std::vector<BpxClothPin*> pins;
};

namespace {
// The frame a pin's local coordinates are given in: the body at `pose` if given, its
// CPU pose otherwise, or the world without a body.
PxTransform pinFrame(BpxActor* body, const BpxTransform* pose) {
    if (body == nullptr) return PxTransform(PxIdentity);
    if (pose != nullptr) {
        PxTransform frame = toPx(*pose);
        if (frame.p.isFinite() && frame.q.isFinite() && frame.q.magnitudeSquared() > 0.0f) {
            frame.q.normalize();
            return frame;
        }
    }
    return px(body)->getGlobalPose();
}

bool validClothDesc(const BpxClothDesc& d) {
    const auto nonNegative = [](float v) { return std::isfinite(v) && v >= 0.0f; };
    if (d.vertex_count < 3 || d.triangle_count == 0 || d.indices == nullptr || d.vertex_count > 0x000fffff ||
        !validPoints(d.vertices, d.vertex_count)) {
        return false;
    }
    // Every vertex needs a triangle with area around it, or it gets no mass.
    std::vector<bool> used(d.vertex_count, false);
    for (uint64_t t = 0; t < d.triangle_count; ++t) {
        const uint32_t* tri = d.indices + 3 * t;
        if (tri[0] >= d.vertex_count || tri[1] >= d.vertex_count || tri[2] >= d.vertex_count) return false;
        if (tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2]) continue;
        used[tri[0]] = used[tri[1]] = used[tri[2]] = true;
    }
    if (std::find(used.begin(), used.end(), false) != used.end()) return false;
    return isPositive(d.mass) && isPositive(d.stretch_stiffness) && nonNegative(d.poissons_ratio) &&
           d.poissons_ratio < 0.5f && nonNegative(d.friction) && isPositive(d.thickness) &&
           nonNegative(d.bending_stiffness) && nonNegative(d.stretch_damping) && nonNegative(d.bending_damping) &&
           nonNegative(d.linear_damping) && d.solver_iterations >= 1 && d.solver_iterations <= 255;
}

// Releases whatever parts of `cloth` exist, then the cloth itself.
void destroyCloth(BpxCloth* cloth) {
    for (BpxClothPin* pin : cloth->pins) {
        pin->attachment->release();
        delete pin;
        gClothPins.fetch_sub(1, std::memory_order_relaxed);
    }
    // The actor releases its exclusive shape, which holds the mesh and material.
    if (cloth->surface != nullptr) cloth->surface->release();
    if (cloth->material != nullptr) cloth->material->release();
    if (cloth->mesh != nullptr) cloth->mesh->release();
    PxCudaContextManager& cuda = *cloth->scene->cuda;
    if (cloth->positions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, cloth->positions);
    if (cloth->velocities != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, cloth->velocities);
    if (cloth->restPositions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, cloth->restPositions);
    delete cloth;
}
}  // namespace

extern "C" BpxStatus bpx_cloth_create(BpxScene* scene, const BpxClothDesc* desc, BpxCloth** out_cloth) {
    if (scene == nullptr || desc == nullptr || out_cloth == nullptr || !validClothDesc(*desc)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (scene->cuda == nullptr || !bpx_scene_uses_gpu(scene)) return BPX_ERR_GPU_UNAVAILABLE;
    PxPhysics& physics = *scene->owner->physics;

    BpxCloth* cloth = new (std::nothrow) BpxCloth();
    if (cloth == nullptr) return BPX_ERR_CREATION_FAILED;
    cloth->scene = scene;
    cloth->vertexCount = desc->vertex_count;

    // Cleaning would merge, drop or reorder vertices; the caller's indices must stay
    // valid, so the vertices are kept exactly as given.
    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = desc->vertex_count;
    meshDesc.points.stride = sizeof(BpxVec3);
    meshDesc.points.data = desc->vertices;
    meshDesc.triangles.count = desc->triangle_count;
    meshDesc.triangles.stride = 3 * sizeof(uint32_t);
    meshDesc.triangles.data = desc->indices;
    PxCookingParams params = cookingParams(*scene->owner, true);
    params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_CLEAN_MESH;
    cloth->mesh = PxCreateTriangleMesh(params, meshDesc, physics.getPhysicsInsertionCallback());
    if (cloth->mesh == nullptr || cloth->mesh->getNbVertices() != desc->vertex_count) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }

    cloth->material = physics.createDeformableSurfaceMaterial(
        desc->stretch_stiffness, desc->poissons_ratio, desc->friction, desc->thickness, desc->bending_stiffness,
        desc->stretch_damping, desc->bending_damping);
    cloth->surface = physics.createDeformableSurface(*scene->cuda);
    if (cloth->material == nullptr || cloth->surface == nullptr) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }
    PxShape* shape = physics.createShape(PxTriangleMeshGeometry(cloth->mesh), *cloth->material, true,
                                         PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eVISUALIZATION);
    if (shape == nullptr) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }
    shape->setSimulationFilterData(toFilterData(desc->filter, 0));
    const bool attached = cloth->surface->attachShape(*shape);
    // The surface holds its own reference when attached.
    shape->release();
    if (!attached) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }
    cloth->surface->setDeformableBodyFlag(PxDeformableBodyFlag::eDISABLE_SELF_COLLISION, !desc->self_collision);
    cloth->surface->setSolverIterationCounts(desc->solver_iterations);
    cloth->surface->setLinearDamping(desc->linear_damping);
    if (!scene->scene->addActor(*cloth->surface)) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }

    // Allocated here rather than by PxDeformableSurfaceExt::allocateAndInitializeHostMirror,
    // which writes to the buffers without checking that the allocation succeeded.
    PxCudaContextManager& cuda = *scene->cuda;
    cloth->positions = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, cuda, cloth->vertexCount);
    cloth->velocities = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, cuda, cloth->vertexCount);
    cloth->restPositions = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, cuda, cloth->vertexCount);
    if (cloth->positions == nullptr || cloth->velocities == nullptr || cloth->restPositions == nullptr) {
        destroyCloth(cloth);
        return BPX_ERR_CREATION_FAILED;
    }
    for (uint32_t i = 0; i < cloth->vertexCount; ++i) {
        const PxVec3 p = toPx(desc->vertices[i]);
        cloth->positions[i] = PxVec4(p, 1.0f);
        cloth->velocities[i] = PxVec4(0.0f, 0.0f, 0.0f, 1.0f);
        cloth->restPositions[i] = PxVec4(p, 1.0f);
    }
    PxDeformableSurfaceExt::distributeMassToVertices(*cloth->surface, desc->mass, cloth->positions);
    PxDeformableSurfaceExt::copyToDevice(*cloth->surface, PxDeformableSurfaceDataFlag::eALL, cloth->vertexCount,
                                         cloth->positions, cloth->velocities, cloth->restPositions);

    gCloths.fetch_add(1, std::memory_order_relaxed);
    *out_cloth = cloth;
    return BPX_OK;
}

extern "C" BpxStatus bpx_cloth_pin(BpxCloth* cloth, const uint32_t* vertices, uint32_t count, BpxActor* body,
                                   const BpxTransform* body_pose, BpxClothPin** out_pin) {
    if (cloth == nullptr || vertices == nullptr || count == 0 || out_pin == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    std::vector<PxVec4> points(count);
    const PxTransform frame = pinFrame(body, body_pose);
    for (uint32_t i = 0; i < count; ++i) {
        if (vertices[i] >= cloth->vertexCount) return BPX_ERR_INVALID_ARGUMENT;
        const PxVec3 local = frame.transformInv(cloth->positions[vertices[i]].getXYZ());
        points[i] = PxVec4(local, 0.0f);
    }

    PxDeformableAttachmentData data;
    data.actor[0] = cloth->surface;
    data.type[0] = PxDeformableAttachmentTargetType::eVERTEX;
    data.indices[0].data = vertices;
    data.indices[0].count = count;
    data.indices[0].stride = sizeof(uint32_t);
    data.actor[1] = body != nullptr ? px(body) : nullptr;
    data.type[1] = body != nullptr ? PxDeformableAttachmentTargetType::eRIGID : PxDeformableAttachmentTargetType::eWORLD;
    data.coords[1].data = points.data();
    data.coords[1].count = count;
    data.coords[1].stride = sizeof(PxVec4);

    BpxClothPin* pin = new (std::nothrow) BpxClothPin();
    if (pin == nullptr) return BPX_ERR_CREATION_FAILED;
    pin->cloth = cloth;
    pin->attachment = cloth->scene->owner->physics->createDeformableAttachment(data);
    if (pin->attachment == nullptr) {
        delete pin;
        return BPX_ERR_CREATION_FAILED;
    }
    cloth->pins.push_back(pin);
    gClothPins.fetch_add(1, std::memory_order_relaxed);
    *out_pin = pin;
    return BPX_OK;
}

extern "C" void bpx_cloth_pin_release(BpxClothPin* pin) {
    if (pin == nullptr) return;
    auto& pins = pin->cloth->pins;
    pins.erase(std::remove(pins.begin(), pins.end(), pin), pins.end());
    pin->attachment->release();
    delete pin;
    gClothPins.fetch_sub(1, std::memory_order_relaxed);
}

extern "C" BpxStatus bpx_cloth_read_positions(BpxCloth* cloth, BpxVec3* out_positions, uint32_t count) {
    if (cloth == nullptr || out_positions == nullptr || count != cloth->vertexCount) return BPX_ERR_INVALID_ARGUMENT;
    PxCudaContextManager& manager = *cloth->scene->cuda;
    {
        PxScopedCudaLock lock(manager);
        const PxCUresult result = manager.getCudaContext()->memcpyDtoH(
            cloth->positions, reinterpret_cast<CUdeviceptr>(cloth->surface->getPositionInvMassBufferD()),
            sizeof(PxVec4) * count);
        if (result != 0) return BPX_ERR_GPU_TRANSFER;
    }
    for (uint32_t i = 0; i < count; ++i) out_positions[i] = fromPx(cloth->positions[i].getXYZ());
    return BPX_OK;
}

extern "C" void bpx_cloth_release(BpxCloth* cloth) {
    if (cloth == nullptr) return;
    destroyCloth(cloth);
    gCloths.fetch_sub(1, std::memory_order_relaxed);
}
#else
extern "C" BpxStatus bpx_cloth_create(BpxScene* scene, const BpxClothDesc* desc, BpxCloth** out_cloth) {
    if (scene == nullptr || desc == nullptr || out_cloth == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    return BPX_ERR_GPU_UNAVAILABLE;
}

extern "C" BpxStatus bpx_cloth_pin(BpxCloth*, const uint32_t*, uint32_t, BpxActor*, const BpxTransform*,
                                   BpxClothPin**) {
    return BPX_ERR_INVALID_ARGUMENT;
}

extern "C" void bpx_cloth_pin_release(BpxClothPin*) {}

extern "C" BpxStatus bpx_cloth_read_positions(BpxCloth*, BpxVec3*, uint32_t) { return BPX_ERR_INVALID_ARGUMENT; }

extern "C" void bpx_cloth_release(BpxCloth*) {}
#endif

// ---------------------------------------------------------------------------
// Particles
// ---------------------------------------------------------------------------

#if PX_SUPPORT_GPU_PHYSX
struct BpxParticles {
    BpxScene* scene = nullptr;
    PxPBDParticleSystem* system = nullptr;
    PxPBDMaterial* material = nullptr;
    PxParticleBuffer* buffer = nullptr;
    bool bufferAdded = false;
    PxU32 capacity = 0;
    PxU32 phase = 0;
    float invMass = 0.0f;
    // Pinned staging buffers of `capacity` elements.
    PxVec4* positions = nullptr;
    PxVec4* velocities = nullptr;
    PxU32* phases = nullptr;
};

namespace {
bool validParticlesDesc(const BpxParticlesDesc& d) {
    const auto nonNegative = [](float v) { return std::isfinite(v) && v >= 0.0f; };
    return d.capacity > 0 && d.capacity <= (1u << 24) && isPositive(d.spacing) && isPositive(d.particle_mass) &&
           nonNegative(d.friction) && nonNegative(d.damping) && nonNegative(d.adhesion) && nonNegative(d.viscosity) &&
           nonNegative(d.vorticity_confinement) && nonNegative(d.surface_tension) && nonNegative(d.cohesion) &&
           d.solver_iterations >= 1 && d.solver_iterations <= 255;
}

void destroyParticles(BpxParticles* particles) {
    if (particles->system != nullptr) {
        if (particles->bufferAdded) particles->system->removeParticleBuffer(particles->buffer);
        particles->system->release();
    }
    if (particles->buffer != nullptr) particles->buffer->release();
    if (particles->material != nullptr) particles->material->release();
    PxCudaContextManager& cuda = *particles->scene->cuda;
    if (particles->positions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, particles->positions);
    if (particles->velocities != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, particles->velocities);
    if (particles->phases != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, particles->phases);
    delete particles;
}
}  // namespace

extern "C" BpxStatus bpx_particles_create(BpxScene* scene, const BpxParticlesDesc* desc,
                                          BpxParticles** out_particles) {
    if (scene == nullptr || desc == nullptr || out_particles == nullptr || !validParticlesDesc(*desc)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (scene->cuda == nullptr || !bpx_scene_uses_gpu(scene)) return BPX_ERR_GPU_UNAVAILABLE;
    PxPhysics& physics = *scene->owner->physics;
    PxCudaContextManager& cuda = *scene->cuda;

    BpxParticles* particles = new (std::nothrow) BpxParticles();
    if (particles == nullptr) return BPX_ERR_CREATION_FAILED;
    particles->scene = scene;
    particles->capacity = desc->capacity;
    particles->invMass = 1.0f / desc->particle_mass;

    particles->positions = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, cuda, desc->capacity);
    particles->velocities = PX_EXT_PINNED_MEMORY_ALLOC(PxVec4, cuda, desc->capacity);
    particles->phases = PX_EXT_PINNED_MEMORY_ALLOC(PxU32, cuda, desc->capacity);
    particles->system = physics.createPBDParticleSystem(cuda);
    particles->material = physics.createPBDMaterial(desc->friction, desc->damping, desc->adhesion, desc->viscosity,
                                                    desc->vorticity_confinement, desc->surface_tension,
                                                    desc->cohesion, 0.0f, 0.0f);
    particles->buffer = physics.createParticleBuffer(desc->capacity, &cuda);
    if (particles->positions == nullptr || particles->velocities == nullptr || particles->phases == nullptr ||
        particles->system == nullptr || particles->material == nullptr || particles->buffer == nullptr) {
        destroyParticles(particles);
        return BPX_ERR_CREATION_FAILED;
    }

    // Offsets as in the PhysX fluid snippet: fluid particles overlap at rest, so
    // their density constraints see their neighbors. Neighbors are found a little
    // before they touch, so fast particles do not pass into each other.
    PxPBDParticleSystem& system = *particles->system;
    const float rest = desc->fluid ? 0.5f * desc->spacing / 0.6f : 0.5f * desc->spacing;
    const float fluidRest = rest * 0.6f;
    system.setRestOffset(rest);
    system.setContactOffset(rest + 0.1f * desc->spacing);
    system.setParticleContactOffset(PxMax(rest + 0.05f * desc->spacing, fluidRest / 0.6f));
    system.setSolidRestOffset(rest);
    system.setFluidRestOffset(fluidRest);
    system.setSolverIterationCounts(desc->solver_iterations);
    system.setSimulationFilterData(toFilterData(desc->filter, 0));
    PxParticlePhaseFlags flags = PxParticlePhaseFlag::eParticlePhaseSelfCollide;
    if (desc->fluid) flags |= PxParticlePhaseFlag::eParticlePhaseFluid;
    particles->phase = system.createPhase(particles->material, flags);
    particles->buffer->setNbActiveParticles(0);
    // The buffer can only join a system that is in a scene.
    if (!scene->scene->addActor(system)) {
        destroyParticles(particles);
        return BPX_ERR_CREATION_FAILED;
    }
    system.addParticleBuffer(particles->buffer);
    particles->bufferAdded = true;
    gParticleSystems.fetch_add(1, std::memory_order_relaxed);
    *out_particles = particles;
    return BPX_OK;
}

extern "C" BpxStatus bpx_particles_set(BpxParticles* particles, const BpxVec3* positions,
                                       const BpxVec3* velocities, uint32_t count) {
    if (particles == nullptr || count > particles->capacity ||
        (count > 0 && (!validPoints(positions, count) ||
                       (velocities != nullptr && !validPoints(velocities, count))))) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    for (uint32_t i = 0; i < count; ++i) {
        particles->positions[i] = PxVec4(toPx(positions[i]), particles->invMass);
        particles->velocities[i] = PxVec4(velocities != nullptr ? toPx(velocities[i]) : PxVec3(0.0f), 0.0f);
        particles->phases[i] = particles->phase;
    }
    PxCudaContextManager& manager = *particles->scene->cuda;
    {
        PxScopedCudaLock lock(manager);
        PxCudaContext& context = *manager.getCudaContext();
        PxParticleBuffer& buffer = *particles->buffer;
        if (count > 0) {
            const bool copied =
                context.memcpyHtoDAsync(CUdeviceptr(buffer.getPositionInvMasses()), particles->positions,
                                        count * sizeof(PxVec4), 0) == 0 &&
                context.memcpyHtoDAsync(CUdeviceptr(buffer.getVelocities()), particles->velocities,
                                        count * sizeof(PxVec4), 0) == 0 &&
                context.memcpyHtoDAsync(CUdeviceptr(buffer.getPhases()), particles->phases, count * sizeof(PxU32),
                                        0) == 0;
            if (context.streamSynchronize(0) != 0 || !copied) return BPX_ERR_GPU_TRANSFER;
        }
        buffer.setNbActiveParticles(count);
        buffer.raiseFlags(PxParticleBufferFlag::eUPDATE_POSITION);
        buffer.raiseFlags(PxParticleBufferFlag::eUPDATE_VELOCITY);
        buffer.raiseFlags(PxParticleBufferFlag::eUPDATE_PHASE);
    }
    return BPX_OK;
}

extern "C" BpxStatus bpx_particles_read(BpxParticles* particles, BpxVec3* positions, BpxVec3* velocities,
                                        uint32_t capacity, uint32_t* out_count) {
    if (particles == nullptr || positions == nullptr || out_count == nullptr || capacity < particles->capacity) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxParticleBuffer& buffer = *particles->buffer;
    const PxU32 count = buffer.getNbActiveParticles();
    PxCudaContextManager& manager = *particles->scene->cuda;
    if (count > 0) {
        PxScopedCudaLock lock(manager);
        PxCudaContext& context = *manager.getCudaContext();
        if (context.memcpyDtoH(particles->positions, CUdeviceptr(buffer.getPositionInvMasses()),
                               count * sizeof(PxVec4)) != 0) {
            return BPX_ERR_GPU_TRANSFER;
        }
        if (velocities != nullptr && context.memcpyDtoH(particles->velocities, CUdeviceptr(buffer.getVelocities()),
                                                        count * sizeof(PxVec4)) != 0) {
            return BPX_ERR_GPU_TRANSFER;
        }
    }
    for (PxU32 i = 0; i < count; ++i) {
        positions[i] = fromPx(particles->positions[i].getXYZ());
        if (velocities != nullptr) velocities[i] = fromPx(particles->velocities[i].getXYZ());
    }
    *out_count = count;
    return BPX_OK;
}

extern "C" void bpx_particles_release(BpxParticles* particles) {
    if (particles == nullptr) return;
    destroyParticles(particles);
    gParticleSystems.fetch_sub(1, std::memory_order_relaxed);
}
#else
extern "C" BpxStatus bpx_particles_create(BpxScene* scene, const BpxParticlesDesc* desc,
                                          BpxParticles** out_particles) {
    if (scene == nullptr || desc == nullptr || out_particles == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    return BPX_ERR_GPU_UNAVAILABLE;
}

extern "C" BpxStatus bpx_particles_set(BpxParticles*, const BpxVec3*, const BpxVec3*, uint32_t) {
    return BPX_ERR_INVALID_ARGUMENT;
}

extern "C" BpxStatus bpx_particles_read(BpxParticles*, BpxVec3*, BpxVec3*, uint32_t, uint32_t*) {
    return BPX_ERR_INVALID_ARGUMENT;
}

extern "C" void bpx_particles_release(BpxParticles*) {}
#endif

// ---------------------------------------------------------------------------
// Soft bodies
// ---------------------------------------------------------------------------

extern "C" BpxStatus bpx_cook_soft_body(const BpxPhysics* physics, const BpxVec3* vertices, uint32_t vertex_count,
                                        const uint32_t* indices, uint32_t triangle_count, uint32_t resolution,
                                        BpxBytes* out) {
    if (physics == nullptr || out == nullptr || vertex_count < 4 || triangle_count < 4 || indices == nullptr ||
        !validPoints(vertices, vertex_count) || resolution < 1 || resolution > 64) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    for (uint64_t i = 0; i < uint64_t{triangle_count} * 3; ++i) {
        if (indices[i] >= vertex_count) return BPX_ERR_INVALID_ARGUMENT;
    }
    *out = BpxBytes{nullptr, 0};
    // Large triangles make slivers in the collision mesh, so the surface is first
    // subdivided to edges no longer than a simulation voxel, as PhysX does for boxes.
    PxArray<PxVec3> points;
    points.reserve(vertex_count);
    PxBounds3 bounds = PxBounds3::empty();
    for (uint32_t i = 0; i < vertex_count; ++i) {
        points.pushBack(toPx(vertices[i]));
        bounds.include(points[i]);
    }
    PxArray<PxU32> triangles(triangle_count * 3);
    for (uint32_t i = 0; i < triangle_count * 3; ++i) triangles[i] = indices[i];
    const PxReal maxEdge = bounds.getDimensions().maxElement() / PxReal(resolution);
    if (!(maxEdge > 0.0f)) return BPX_ERR_INVALID_ARGUMENT;
    PxRemeshingExt::limitMaxEdgeLength(triangles, points, maxEdge, 3);

    PxSimpleTriangleMesh surface;
    surface.points.count = points.size();
    surface.points.stride = sizeof(PxVec3);
    surface.points.data = points.begin();
    surface.triangles.count = triangles.size() / 3;
    surface.triangles.stride = 3 * sizeof(PxU32);
    surface.triangles.data = triangles.begin();

    // The steps of PxDeformableVolumeExt::createDeformableVolumeMesh, cooked to bytes.
    PxArray<PxVec3> collisionVertices;
    PxArray<PxU32> collisionIndices;
    if (!PxTetMaker::createConformingTetrahedronMesh(surface, collisionVertices, collisionIndices, true)) {
        return BPX_ERR_CREATION_FAILED;
    }
    PxTetrahedronMeshDesc collisionDesc(collisionVertices, collisionIndices);
    PxArray<PxI32> vertexToTet(collisionDesc.points.count);
    PxArray<PxVec3> simulationVertices;
    PxArray<PxU32> simulationIndices;
    if (!PxTetMaker::createVoxelTetrahedronMesh(collisionDesc, resolution, simulationVertices, simulationIndices,
                                                vertexToTet.begin())) {
        return BPX_ERR_CREATION_FAILED;
    }
    PxTetrahedronMeshDesc simulationDesc(simulationVertices, simulationIndices,
                                         PxTetrahedronMeshDesc::PxMeshFormat::eHEX_MESH);
    PxDeformableVolumeSimulationDataDesc dataDesc(vertexToTet);
    PxDefaultMemoryOutputStream stream;
    if (!PxCookDeformableVolumeMesh(cookingParams(*physics, true), simulationDesc, collisionDesc, dataDesc, stream)) {
        return BPX_ERR_CREATION_FAILED;
    }
    return takeBytes(stream, out);
}

#if PX_SUPPORT_GPU_PHYSX
struct BpxSoftBodyPin {
    BpxSoftBody* body = nullptr;
    PxDeformableAttachment* attachment = nullptr;
};

struct BpxSoftBody {
    BpxScene* scene = nullptr;
    PxDeformableVolume* volume = nullptr;
    PxDeformableVolumeMaterial* material = nullptr;
    PxDeformableVolumeMesh* mesh = nullptr;
    // Each surface vertex lies in a tetrahedron of the collision mesh.
    std::vector<PxU32> surfaceTets;
    std::vector<PxVec4> surfaceBary;
    std::vector<PxU32> collisionTets;  // four vertex indices per tetrahedron
    PxU32 collisionVertexCount = 0;
    // Pinned host mirrors. `collPositions` holds the positions last read from the GPU.
    PxVec4* simPositions = nullptr;
    PxVec4* simVelocities = nullptr;
    PxVec4* collPositions = nullptr;
    PxVec4* restPositions = nullptr;
    std::vector<BpxSoftBodyPin*> pins;

    PxVec3 surfacePosition(PxU32 vertex) const {
        const PxU32* tet = &collisionTets[4 * surfaceTets[vertex]];
        const PxVec4& b = surfaceBary[vertex];
        return collPositions[tet[0]].getXYZ() * b.x + collPositions[tet[1]].getXYZ() * b.y +
               collPositions[tet[2]].getXYZ() * b.z + collPositions[tet[3]].getXYZ() * b.w;
    }
};

namespace {
bool validSoftBodyDesc(const BpxSoftBodyDesc& d) {
    const auto nonNegative = [](float v) { return std::isfinite(v) && v >= 0.0f; };
    return d.cooked != nullptr && d.cooked_len > 0 && d.cooked_len <= UINT32_MAX && d.vertex_count > 0 &&
           validPoints(d.vertices, d.vertex_count) && isPositive(d.density) && isPositive(d.stiffness) &&
           nonNegative(d.poissons_ratio) && d.poissons_ratio < 0.5f && nonNegative(d.friction) &&
           nonNegative(d.damping) && nonNegative(d.linear_damping) && d.solver_iterations >= 1 &&
           d.solver_iterations <= 255;
}

void destroySoftBody(BpxSoftBody* body) {
    for (BpxSoftBodyPin* pin : body->pins) {
        pin->attachment->release();
        delete pin;
        gSoftBodyPins.fetch_sub(1, std::memory_order_relaxed);
    }
    // The actor releases its exclusive shape and its references to the meshes.
    if (body->volume != nullptr) body->volume->release();
    if (body->material != nullptr) body->material->release();
    if (body->mesh != nullptr) body->mesh->release();
    PxCudaContextManager& cuda = *body->scene->cuda;
    if (body->simPositions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, body->simPositions);
    if (body->simVelocities != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, body->simVelocities);
    if (body->collPositions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, body->collPositions);
    if (body->restPositions != nullptr) PX_EXT_PINNED_MEMORY_FREE(cuda, body->restPositions);
    delete body;
}
}  // namespace

extern "C" BpxStatus bpx_soft_body_create(BpxScene* scene, const BpxSoftBodyDesc* desc, BpxSoftBody** out_body) {
    if (scene == nullptr || desc == nullptr || out_body == nullptr || !validSoftBodyDesc(*desc)) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    if (scene->cuda == nullptr || !bpx_scene_uses_gpu(scene)) return BPX_ERR_GPU_UNAVAILABLE;
    PxPhysics& physics = *scene->owner->physics;

    BpxSoftBody* body = new (std::nothrow) BpxSoftBody();
    if (body == nullptr) return BPX_ERR_CREATION_FAILED;
    body->scene = scene;

    PxDefaultMemoryInputData input(const_cast<PxU8*>(desc->cooked), static_cast<PxU32>(desc->cooked_len));
    body->mesh = physics.createDeformableVolumeMesh(input);
    if (body->mesh == nullptr) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }
    PxTetrahedronMesh& collision = *body->mesh->getCollisionMesh();

    body->material = physics.createDeformableVolumeMaterial(desc->stiffness, desc->poissons_ratio, desc->friction,
                                                            desc->damping);
    body->volume = physics.createDeformableVolume(*scene->cuda);
    if (body->material == nullptr || body->volume == nullptr) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }
    PxShape* shape = physics.createShape(PxTetrahedronMeshGeometry(&collision), *body->material, true,
                                         PxShapeFlag::eSIMULATION_SHAPE | PxShapeFlag::eVISUALIZATION);
    if (shape == nullptr) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }
    shape->setSimulationFilterData(toFilterData(desc->filter, 0));
    const bool attached = body->volume->attachShape(*shape);
    shape->release();
    if (!attached || !body->volume->attachSimulationMesh(*body->mesh->getSimulationMesh(),
                                                         *body->mesh->getDeformableVolumeAuxData())) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }
    body->volume->setDeformableBodyFlag(PxDeformableBodyFlag::eDISABLE_SELF_COLLISION, !desc->self_collision);
    body->volume->setSolverIterationCounts(desc->solver_iterations);
    body->volume->setLinearDamping(desc->linear_damping);
    if (!scene->scene->addActor(*body->volume)) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }

    PxDeformableVolumeExt::allocateAndInitializeHostMirror(*body->volume, scene->cuda, body->simPositions,
                                                           body->simVelocities, body->collPositions,
                                                           body->restPositions);
    // On a failed allocation the helper frees all four buffers and leaves them null.
    if (body->simPositions == nullptr || body->simVelocities == nullptr || body->collPositions == nullptr ||
        body->restPositions == nullptr) {
        destroySoftBody(body);
        return BPX_ERR_CREATION_FAILED;
    }
    // The surface is already in world space, so no transform is applied.
    PxDeformableVolumeExt::updateMass(*body->volume, desc->density, 50.0f, body->simPositions);
    PxDeformableVolumeExt::copyToDevice(*body->volume, PxDeformableVolumeDataFlag::eALL, body->simPositions,
                                        body->simVelocities, body->collPositions, body->restPositions);

    // Embed the surface vertices in the collision mesh.
    body->collisionVertexCount = collision.getNbVertices();
    const PxU32 tetCount = collision.getNbTetrahedrons();
    body->collisionTets.resize(size_t{tetCount} * 4);
    const bool small = collision.getTetrahedronMeshFlags() & PxTetrahedronMeshFlag::e16_BIT_INDICES;
    for (PxU32 i = 0; i < tetCount * 4; ++i) {
        body->collisionTets[i] = small ? static_cast<const PxU16*>(collision.getTetrahedrons())[i]
                                       : static_cast<const PxU32*>(collision.getTetrahedrons())[i];
    }
    body->surfaceTets.resize(desc->vertex_count);
    body->surfaceBary.resize(desc->vertex_count);
    for (uint32_t i = 0; i < desc->vertex_count; ++i) {
        PxVec4 bary;
        const PxI32 tet = PxTetrahedronMeshExt::findTetrahedronClosestToPoint(&collision, toPx(desc->vertices[i]), bary);
        if (tet < 0) {
            destroySoftBody(body);
            return BPX_ERR_CREATION_FAILED;
        }
        body->surfaceTets[i] = PxU32(tet);
        body->surfaceBary[i] = bary;
    }

    gSoftBodies.fetch_add(1, std::memory_order_relaxed);
    *out_body = body;
    return BPX_OK;
}

extern "C" BpxStatus bpx_soft_body_pin(BpxSoftBody* soft_body, const uint32_t* vertices, uint32_t count,
                                       BpxActor* body, const BpxTransform* body_pose, BpxSoftBodyPin** out_pin) {
    if (soft_body == nullptr || vertices == nullptr || count == 0 || out_pin == nullptr) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    const PxTransform frame = pinFrame(body, body_pose);
    std::vector<PxU32> tets(count);
    std::vector<PxVec4> bary(count);
    std::vector<PxVec4> points(count);
    for (uint32_t i = 0; i < count; ++i) {
        if (vertices[i] >= soft_body->surfaceTets.size()) return BPX_ERR_INVALID_ARGUMENT;
        PxDeformableVolumeExt::convertCollisionToSimulationTet(*soft_body->volume, soft_body->surfaceTets[vertices[i]],
                                                              soft_body->surfaceBary[vertices[i]], tets[i], bary[i]);
        points[i] = PxVec4(frame.transformInv(soft_body->surfacePosition(vertices[i])), 0.0f);
    }

    PxDeformableAttachmentData data;
    data.actor[0] = soft_body->volume;
    data.type[0] = PxDeformableAttachmentTargetType::eTETRAHEDRON;
    data.indices[0].data = tets.data();
    data.indices[0].count = count;
    data.indices[0].stride = sizeof(PxU32);
    data.coords[0].data = bary.data();
    data.coords[0].count = count;
    data.coords[0].stride = sizeof(PxVec4);
    data.actor[1] = body != nullptr ? px(body) : nullptr;
    data.type[1] = body != nullptr ? PxDeformableAttachmentTargetType::eRIGID : PxDeformableAttachmentTargetType::eWORLD;
    data.coords[1].data = points.data();
    data.coords[1].count = count;
    data.coords[1].stride = sizeof(PxVec4);

    BpxSoftBodyPin* pin = new (std::nothrow) BpxSoftBodyPin();
    if (pin == nullptr) return BPX_ERR_CREATION_FAILED;
    pin->body = soft_body;
    pin->attachment = soft_body->scene->owner->physics->createDeformableAttachment(data);
    if (pin->attachment == nullptr) {
        delete pin;
        return BPX_ERR_CREATION_FAILED;
    }
    soft_body->pins.push_back(pin);
    gSoftBodyPins.fetch_add(1, std::memory_order_relaxed);
    *out_pin = pin;
    return BPX_OK;
}

extern "C" void bpx_soft_body_pin_release(BpxSoftBodyPin* pin) {
    if (pin == nullptr) return;
    auto& pins = pin->body->pins;
    pins.erase(std::remove(pins.begin(), pins.end(), pin), pins.end());
    pin->attachment->release();
    delete pin;
    gSoftBodyPins.fetch_sub(1, std::memory_order_relaxed);
}

extern "C" BpxStatus bpx_soft_body_read(BpxSoftBody* soft_body, BpxVec3* out_positions, uint32_t count) {
    if (soft_body == nullptr || out_positions == nullptr || count != soft_body->surfaceTets.size()) {
        return BPX_ERR_INVALID_ARGUMENT;
    }
    PxCudaContextManager& manager = *soft_body->scene->cuda;
    {
        PxScopedCudaLock lock(manager);
        const PxCUresult result = manager.getCudaContext()->memcpyDtoH(
            soft_body->collPositions, reinterpret_cast<CUdeviceptr>(soft_body->volume->getPositionInvMassBufferD()),
            sizeof(PxVec4) * soft_body->collisionVertexCount);
        if (result != 0) return BPX_ERR_GPU_TRANSFER;
    }
    for (uint32_t i = 0; i < count; ++i) out_positions[i] = fromPx(soft_body->surfacePosition(i));
    return BPX_OK;
}

extern "C" void bpx_soft_body_release(BpxSoftBody* soft_body) {
    if (soft_body == nullptr) return;
    destroySoftBody(soft_body);
    gSoftBodies.fetch_sub(1, std::memory_order_relaxed);
}
#else
extern "C" BpxStatus bpx_soft_body_create(BpxScene* scene, const BpxSoftBodyDesc* desc, BpxSoftBody** out_body) {
    if (scene == nullptr || desc == nullptr || out_body == nullptr) return BPX_ERR_INVALID_ARGUMENT;
    return BPX_ERR_GPU_UNAVAILABLE;
}

extern "C" BpxStatus bpx_soft_body_pin(BpxSoftBody*, const uint32_t*, uint32_t, BpxActor*, const BpxTransform*,
                                       BpxSoftBodyPin**) {
    return BPX_ERR_INVALID_ARGUMENT;
}

extern "C" void bpx_soft_body_pin_release(BpxSoftBodyPin*) {}

extern "C" BpxStatus bpx_soft_body_read(BpxSoftBody*, BpxVec3*, uint32_t) { return BPX_ERR_INVALID_ARGUMENT; }

extern "C" void bpx_soft_body_release(BpxSoftBody*) {}
#endif
