#!/usr/bin/env bash
# Run the CUDA checks from a shell with the native build tools and CUDA toolkit.
# On Windows use Git Bash. --fallback-only also works on a host without a CUDA driver.
# Any remaining arguments are passed to cargo test (for example --release or --offline).
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
fallback_only=false
if [[ "${1:-}" == "--fallback-only" ]]; then
    fallback_only=true
    shift
fi

gpu_flags=(-p bevy_physx5 --features gpu "$@")
temp_dir="$(mktemp -d)"
trap 'rmdir "$temp_dir"' EXIT

# Use separate processes so the SDK cannot reuse the module selected in a prior test.
if [[ "${OS:-}" == "Windows_NT" ]]; then
    missing_module="$(cygpath -m "$temp_dir")/Missing PhysXGpu_64.dll"
else
    missing_module="$temp_dir/libMissing PhysXGpu_64.so"
fi
PHYSX5_GPU_LIBRARY="$missing_module" cargo test "${gpu_flags[@]}" --test gpu \
    -- missing_gpu_module --ignored --test-threads=1

if [[ "$fallback_only" == true ]]; then
    exit 0
fi

BEVY_PHYSX_TEST_GPU=1 cargo test "${gpu_flags[@]}" --tests -- --test-threads=1
cargo test "${gpu_flags[@]}" --test gpu \
    -- gpu_dynamics_and_broad_phase_step_a_rigid_body --ignored --exact
cargo test "${gpu_flags[@]}" --test gpu --test lifecycle --test contact_rules \
    -- direct_gpu_ --ignored --test-threads=1
# Cloth exists only in GPU scenes; its tests also check process-wide object counts.
cargo test "${gpu_flags[@]}" --test cloth -- --ignored --test-threads=1
cargo test "${gpu_flags[@]}" --test particles -- --ignored --test-threads=1
cargo test "${gpu_flags[@]}" --test soft_bodies -- --ignored --test-threads=1
