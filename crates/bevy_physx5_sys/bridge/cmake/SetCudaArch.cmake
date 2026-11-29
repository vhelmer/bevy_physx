# Let CMake generate CUDA flags from CUDAARCHS in place of the upstream all-GPU list.
# Included only when the caller explicitly sets CUDAARCHS.
macro(GENERATE_ARCH_CODE_LIST)
    set(ARCH_CODE_LIST "" CACHE INTERNAL "" FORCE)
endmacro()
