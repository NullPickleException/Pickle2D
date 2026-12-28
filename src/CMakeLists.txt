
#*****************************************************************************
# Pickle2D Physics Library
#*****************************************************************************

add_library(Pickle2D STATIC
    AABB.cpp
    Body.cpp
    BroadPhase.cpp
    CollisionDetection.cpp
    Constraint.cpp
    ConstraintGraph.cpp
    Island.cpp
    Joint.cpp
    Shape.cpp
    World.cpp

    # Math
    math/Mat3.cpp
    math/Mat4.cpp
    math/Quaternion.cpp
    math/Vec2.cpp
    math/Vec3.cpp
    math/Vec4.cpp

    # SIMD
    simd/Simd.cpp
    simd/SimdScalar.cpp
    simd/SimdSSE2.cpp
    simd/SimdAVX2.cpp

    # Solver
    solver/Solver.cpp
    solver/PenetrationSolver.cpp
    solver/DistanceSolver.cpp

    # Threading
    threading/ThreadPool.cpp
)

add_library(Pickle2D::Pickle2D ALIAS Pickle2D)

target_include_directories(Pickle2D
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

# ========================================================================================
# SIMD Configuration
# ========================================================================================

include(CheckCXXCompilerFlag)

# ----------------------------------------------------------------------------------------
# SSE2
# ----------------------------------------------------------------------------------------

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")

    check_cxx_compiler_flag("-msse2" COMPILER_SUPPORTS_SSE2)

    if(COMPILER_SUPPORTS_SSE2)
        set_source_files_properties(
            simd/SimdSSE2.cpp
            PROPERTIES COMPILE_OPTIONS "-msse2"
        )
    endif()

endif()

# ----------------------------------------------------------------------------------------
# AVX2
# ----------------------------------------------------------------------------------------

if(MSVC)

    check_cxx_compiler_flag("/arch:AVX2" COMPILER_SUPPORTS_AVX2)

    if(COMPILER_SUPPORTS_AVX2)
        set_source_files_properties(
            simd/SimdAVX2.cpp
            PROPERTIES COMPILE_OPTIONS "/arch:AVX2"
        )
    else()
        message(FATAL_ERROR "Compiler does not support AVX2")
    endif()

elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")

    check_cxx_compiler_flag("-mavx2" COMPILER_SUPPORTS_AVX2)

    if(COMPILER_SUPPORTS_AVX2)
        set_source_files_properties(
            simd/SimdAVX2.cpp
            PROPERTIES COMPILE_OPTIONS "-mavx2"
        )
    else()
        message(FATAL_ERROR "Compiler does not support AVX2")
    endif()

endif()
