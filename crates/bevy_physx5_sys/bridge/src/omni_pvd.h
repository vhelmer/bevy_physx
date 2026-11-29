// File transport for the PhysX OmniPVD writer.
//
// SPDX-License-Identifier: MIT OR Apache-2.0

#pragma once

#include <atomic>
#include <cstdio>
#include <utility>

#include "OmniPvdWriteStream.h"
#include "OmniPvdWriter.h"
#include "omnipvd/PxOmniPvd.h"

namespace bpx {

// PhysX serializes writes. Setup and finalization happen outside scene lifetime.
class OmniPvdFile final : public OmniPvdWriteStream {
public:
    explicit OmniPvdFile(physx::PxErrorCallback& errors) : errors(errors) {}
    ~OmniPvdFile() override { closeStream(); }

    bool create(const void* nativePath) {
#if defined(_WIN32)
        if (_wfopen_s(&file, static_cast<const wchar_t*>(nativePath), L"wbx") != 0) return false;
#else
        file = std::fopen(static_cast<const char*>(nativePath), "wbx");
#endif
        return file != nullptr;
    }

    bool healthy() const { return !failed.load(std::memory_order_relaxed); }

    uint64_t OMNI_PVD_CALL writeBytes(const uint8_t* bytes, uint64_t size) override {
        if (!file || !healthy()) return 0;
        const size_t written = std::fwrite(bytes, 1, size, file);
        if (written != size) reportFailure();
        return written;
    }

    bool OMNI_PVD_CALL flush() override {
        if (!file || !healthy()) return false;
        if (std::fflush(file) == 0) return true;
        reportFailure();
        return false;
    }

    bool OMNI_PVD_CALL openStream() override { return file && healthy(); }

    bool OMNI_PVD_CALL closeStream() override {
        auto* handle = std::exchange(file, nullptr);
        return !handle || std::fclose(handle) == 0;
    }

private:
    void reportFailure() {
        if (!failed.exchange(true, std::memory_order_relaxed)) {
            errors.reportError(physx::PxErrorCode::eINTERNAL_ERROR,
                               "bevy_physx5: could not write the OmniPVD capture", __FILE__, __LINE__);
        }
    }

    physx::PxErrorCallback& errors;
    std::FILE* file = nullptr;
    std::atomic<bool> failed{false};
};

}  // namespace bpx
