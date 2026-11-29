// SPDX-License-Identifier: MIT OR Apache-2.0
#pragma once

#include "bpx_bridge.h"
#include "PxPhysicsAPI.h"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <cudamanager/PxCudaContext.h>

namespace bpx {

// The context manager outlives these buffers. Transfers are complete when read returns.
class DirectGpu {
public:
    explicit DirectGpu(physx::PxCudaContextManager& manager)
        : manager(manager), cuda(*manager.getCudaContext()) {}

    ~DirectGpu() {
        physx::PxScopedCudaLock lock(manager);
        if (event != nullptr) cuda.eventDestroy(event);
        if (device != 0) cuda.memFree(device);
        if (host != nullptr) cuda.memFreeHost(host);
    }

    bool hasStepped() const { return initialized; }
    bool canRead() const { return resultsReady; }
    void beginStep() { resultsReady = false; }

    void add(physx::PxRigidDynamic& body) {
        if (initialized) newBodies.insert(&body);
    }

    bool isNew(const physx::PxRigidDynamic& body) const { return newBodies.count(&body) != 0; }

    void finishStep() {
        initialized = true;
        resultsReady = true;
        newBodies.clear();
    }

    void setPose(physx::PxRigidDynamic& body, const physx::PxTransform& pose) {
        changes[&body].pose = pose;
    }

    void setVelocities(physx::PxRigidDynamic& body, const physx::PxVec3& linear, const physx::PxVec3& angular) {
        auto& change = changes[&body];
        change.velocities = Velocities{linear, angular};
    }

    void discard(physx::PxRigidDynamic& body) {
        newBodies.erase(&body);
        changes.erase(&body);
    }

    bool apply(physx::PxScene& scene) {
        using namespace physx;
        using Write = PxRigidDynamicGPUAPIWriteType;
        if (changes.empty()) return true;

        PxScopedCudaLock lock(manager);
        if (!reserve(changes.size() * (sizeof(PxRigidDynamicGPUIndex) + sizeof(PxTransform)))) return false;
        PxDirectGPUAPI& api = scene.getDirectGPUAPI();
        const bool written =
            upload<PxTransform>(api, Write::eGLOBAL_POSE, [](const Change& c) { return c.pose; }) &&
            upload<PxVec3>(api, Write::eLINEAR_VELOCITY, [](const Change& c) -> std::optional<PxVec3> {
                if (c.velocities) return c.velocities->linear;
                return std::nullopt;
            }) &&
            upload<PxVec3>(api, Write::eANGULAR_VELOCITY, [](const Change& c) -> std::optional<PxVec3> {
                if (c.velocities) return c.velocities->angular;
                return std::nullopt;
            });
        if (written) changes.clear();
        return written;
    }

    bool read(physx::PxScene& scene, BpxActiveActor* out, uint32_t count) {
        using namespace physx;
        using Read = PxRigidDynamicGPUAPIReadType;
        const size_t indicesBytes = count * sizeof(PxRigidDynamicGPUIndex);
        const size_t posesBytes = count * sizeof(PxTransform);
        const size_t velocitiesBytes = count * sizeof(PxVec3);
        const size_t stateBytes = posesBytes + 2 * velocitiesBytes;

        PxScopedCudaLock lock(manager);
        if (!reserve(indicesBytes + stateBytes)) return false;

        if (!newBodies.empty()) return false;
        actors.resize(count);
        scene.getActors(PxActorTypeFlag::eRIGID_DYNAMIC, actors.data(), count);
        for (PxU32 i = 0; i < count; ++i) {
            const auto index = static_cast<PxRigidDynamic*>(actors[i])->getGPUIndex();
            if (index == PX_INVALID_U32) return false;
            std::memcpy(host + i * sizeof(index), &index, sizeof(index));
        }
        if (!ok(cuda.memcpyHtoD(device, host, indicesBytes))) return false;

        const auto indices = reinterpret_cast<const PxRigidDynamicGPUIndex*>(device);
        const CUdeviceptr poses = device + indicesBytes;
        const CUdeviceptr linear = poses + posesBytes;
        const CUdeviceptr angular = linear + velocitiesBytes;
        PxDirectGPUAPI& api = scene.getDirectGPUAPI();
        // All three calls enqueue on the same PhysX stream. The last one blocks
        // until the three gathers have completed, before downloading their outputs.
        const bool posesOk = api.getRigidDynamicData(reinterpret_cast<void*>(poses), indices,
                                                    Read::eGLOBAL_POSE, count, nullptr, event);
        const bool linearOk = api.getRigidDynamicData(reinterpret_cast<void*>(linear), indices,
                                                      Read::eLINEAR_VELOCITY, count, nullptr, event);
        const bool angularOk = api.getRigidDynamicData(reinterpret_cast<void*>(angular), indices,
                                                       Read::eANGULAR_VELOCITY, count);
        if (!posesOk || !linearOk || !angularOk ||
            !ok(cuda.memcpyDtoH(host, poses, stateBytes))) return false;

        // PhysX writes arrays of PxTransform and PxVec3. Verify the bridge POD
        // layout so the copy can use those arrays without calling CPU pose getters.
        static_assert(sizeof(BpxTransform) == sizeof(PxTransform));
        static_assert(offsetof(BpxTransform, rotation) == offsetof(PxTransform, q));
        static_assert(offsetof(BpxTransform, translation) == offsetof(PxTransform, p));
        static_assert(sizeof(BpxVec3) == sizeof(PxVec3));
        for (PxU32 i = 0; i < count; ++i) {
            out[i].user_data = reinterpret_cast<uintptr_t>(actors[i]->userData);
            std::memcpy(&out[i].pose, host + i * sizeof(PxTransform), sizeof(PxTransform));
            std::memcpy(&out[i].linear_velocity, host + posesBytes + i * sizeof(PxVec3), sizeof(PxVec3));
            std::memcpy(&out[i].angular_velocity, host + posesBytes + velocitiesBytes + i * sizeof(PxVec3),
                        sizeof(PxVec3));
        }
        return true;
    }

private:
    bool initialized = false;
    bool resultsReady = false;

    struct Velocities {
        physx::PxVec3 linear;
        physx::PxVec3 angular;
    };

    struct Change {
        std::optional<physx::PxTransform> pose;
        std::optional<Velocities> velocities;
    };

    template<class T, class Value>
    bool upload(physx::PxDirectGPUAPI& api, physx::PxRigidDynamicGPUAPIWriteType::Enum type, Value value) {
        using namespace physx;
        const size_t indicesBytes = changes.size() * sizeof(PxRigidDynamicGPUIndex);
        PxU32 count = 0;
        for (const auto& entry : changes) {
            const auto data = value(entry.second);
            if (!data) continue;
            const auto index = entry.first->getGPUIndex();
            if (index == PX_INVALID_U32) return false;
            std::memcpy(host + count * sizeof(index), &index, sizeof(index));
            std::memcpy(host + indicesBytes + count * sizeof(T), &*data, sizeof(T));
            ++count;
        }
        if (count == 0) return true;
        const CUdeviceptr data = device + indicesBytes;
        return ok(cuda.memcpyHtoD(device, host, count * sizeof(PxRigidDynamicGPUIndex))) &&
               ok(cuda.memcpyHtoD(data, host + indicesBytes, count * sizeof(T))) &&
               api.setRigidDynamicData(reinterpret_cast<const void*>(data),
                                       reinterpret_cast<const PxRigidDynamicGPUIndex*>(device), type, count);
    }

    static bool ok(physx::PxCUresult result) { return static_cast<physx::PxU32>(result) == 0; }

    bool reserve(size_t bytes) {
        if (event == nullptr && !ok(cuda.eventCreate(&event, 0))) return false;
        if (bytes <= capacity) return true;
        const size_t newCapacity = std::max(bytes, capacity * 2);
        CUdeviceptr newDevice;
        if (!ok(cuda.memAlloc(&newDevice, newCapacity))) return false;
        void* newHost;
        if (!ok(cuda.memHostAlloc(&newHost, newCapacity, 0))) {
            cuda.memFree(newDevice);
            return false;
        }
        if (device != 0) cuda.memFree(device);
        if (host != nullptr) cuda.memFreeHost(host);
        device = newDevice;
        host = static_cast<unsigned char*>(newHost);
        capacity = newCapacity;
        return true;
    }

    physx::PxCudaContextManager& manager;
    physx::PxCudaContext& cuda;
    CUdeviceptr device = 0;
    CUevent event = nullptr;
    unsigned char* host = nullptr;
    size_t capacity = 0;
    std::vector<physx::PxActor*> actors;
    std::unordered_map<physx::PxRigidDynamic*, Change> changes;
    // Actors added after Direct GPU initialization only acquire GPU state after
    // their first simulation step. The CPU creation state is valid until then.
    std::unordered_set<const physx::PxRigidDynamic*> newBodies;
};

} // namespace bpx
