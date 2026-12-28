
//*****************************************************************************
// Solver.h
//*****************************************************************************

#pragma once

#include "../Body.h"
#include "../Contact.h"
#include "../ConstraintGraph.h"
#include "../Joint.h"
#include "../threading/ThreadPool.h"

#include "DistanceSolver.h"
#include "PenetrationSolver.h"

#include <array>
#include <cstdint>
#include <vector>

//*****************************************************************************
// Solver
//*****************************************************************************

class Solver
{
public:
    //===================================================================
    // Construction
    //===================================================================

    Solver();
    ~Solver();

    //===================================================================
    // Main Pipeline
    //===================================================================

    void PreSolve(
        BodyStorage &bodies,
        const std::vector<ContactManifold> &contactManifolds,
        const JointStorage &joints,
        float dt);

    void SolveVelocity(BodyStorage &bodies);
    void SolvePosition(BodyStorage &bodies);

    void PostSolve(BodyStorage &bodies);

    void Clear();

private:
    //===================================================================
    // Thread Pool Configuration
    //===================================================================

    // Total threads, including the main thread.

    static constexpr uint32_t SOLVER_THREAD_COUNT = 6;
    static constexpr uint32_t MIN_PARALLEL_CHUNK_SIZE = 32;

    //===================================================================
    // Thread Tasks
    //===================================================================

    enum class PenetrationTaskType : uint8_t
    {
        NONE,
        PRE_SOLVE,
        SOLVE_VELOCITY,
        SOLVE_POSITION
    };

    //===================================================================
    // Work Ranges
    //===================================================================

    struct WorkRange
    {
        uint32_t start = 0;
        uint32_t end = 0;
    };

    //===================================================================
    // Thread Pool
    //===================================================================

    ThreadPool threadPool;

    //===================================================================
    // Thread Pool Functions
    //===================================================================

    void RunPenetrationChunks(
        const PenetrationConstraintStorage &constraints,
        const ConstraintColor &color,
        PenetrationTaskType task,
        float dt = 0.0f);

    void ExecutePenetrationTask(
        PenetrationTaskType task,
        const ConstraintColor &color,
        float dt,
        uint32_t start,
        uint32_t end,
        uint32_t simdWidth);

    //===================================================================
    // Solver Body Storage
    //===================================================================

    SolverBodyStorage solverBodies{};

    //===================================================================
    // Specialized Solvers
    //===================================================================

    PenetrationSolver penetrationSolver{};
    DistanceSolver distanceSolver{};

    //===================================================================
    // Constraint Graph
    //===================================================================

    ConstraintGraph constraintGraph{};
};
