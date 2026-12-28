//*****************************************************************************
// Constants.h
//*****************************************************************************

#pragma once

#include <cstdint>

namespace PhysicsConstants
{
    //===================================================================
    // Memory
    //===================================================================

    constexpr uint32_t RESERVED_BODY_CAPACITY = 10000;
    constexpr uint32_t RESERVED_JOINT_CAPACITY = 2000;
    constexpr uint32_t RESERVED_CONSTRAINT_CAPACITY = 20000;

    //===================================================================
    // Solver
    //===================================================================

    constexpr uint32_t VELOCITY_SOLVER_ITERATIONS = 25;
    constexpr uint32_t POSITION_SOLVER_ITERATIONS = 1;

    // Baumgarte stabilization factors.

    constexpr float DISTANCE_BAUMGARTE_FACTOR = 0.15f;
    constexpr float PENETRATION_BAUMGARTE_FACTOR = 0.25f;

    //===================================================================
    // AABB
    //===================================================================

    constexpr float AABB_BASE_MARGIN = 0.05f;
    constexpr float AABB_VELOCITY_EXPANSION_FACTOR = 2.0f;

    //===================================================================
    // Sleeping
    //===================================================================

    constexpr float SLEEP_LINEAR_VELOCITY_THRESHOLD = 0.7f;
    constexpr float SLEEP_ANGULAR_VELOCITY_THRESHOLD = 0.10f;
    constexpr float SLEEP_TIME_THRESHOLD = 0.18f;
}