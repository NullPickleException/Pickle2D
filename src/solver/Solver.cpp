
//*****************************************************************************
// Solver.cpp
//*****************************************************************************

#include "Solver.h"

#include "../simd/Simd.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>

//===================================================================
// Constraint Chunk Boundaries
//===================================================================

namespace
{
    template <size_t N>
    void CalculateChunkBoundaries(
        const PenetrationConstraintStorage &constraints,
        const std::vector<uint32_t> &indices,
        uint32_t workerCount,
        std::array<uint32_t, N> &boundaries)
    {
        const uint32_t count =
            static_cast<uint32_t>(indices.size());

        // There must be one more boundary than there are chunks.
        if (workerCount == 0 || workerCount + 1 > N)
            return;

        boundaries[0] = 0;

        // ---------- Calculate Intermediate Boundaries ----------
        for (uint32_t worker = 1; worker < workerCount; ++worker)
        {
            uint32_t boundary =
                (count * worker) / workerCount;

            boundary = std::max(
                boundary,
                boundaries[worker - 1]);

            // ---------- Keep Contact Blocks Together ----------
            while (boundary > 0 && boundary < count)
            {
                const uint32_t previousConstraint =
                    indices[boundary - 1];

                const uint32_t nextConstraint =
                    indices[boundary];

                const uint32_t previousBlock =
                    previousConstraint < constraints.contactBlockIndices.size()
                        ? constraints.contactBlockIndices[previousConstraint]
                        : UINT32_MAX;

                const uint32_t nextBlock =
                    nextConstraint < constraints.contactBlockIndices.size()
                        ? constraints.contactBlockIndices[nextConstraint]
                        : UINT32_MAX;

                if (previousBlock == UINT32_MAX ||
                    previousBlock != nextBlock)
                {
                    break;
                }

                ++boundary;
            }

            boundaries[worker] = boundary;
        }

        boundaries[workerCount] = count;
    }
}

//===================================================================
// Construction
//===================================================================

Solver::Solver()
    : threadPool(SOLVER_THREAD_COUNT)
{
}

Solver::~Solver() = default;

//===================================================================
// Execute Penetration Task
//===================================================================

void Solver::ExecutePenetrationTask(
    PenetrationTaskType task,
    const ConstraintColor &color,
    float dt,
    uint32_t start,
    uint32_t end,
    uint32_t simdWidth)
{
    switch (task)
    {
        case PenetrationTaskType::PRE_SOLVE:

            penetrationSolver.PreSolveColor(
                solverBodies,
                color,
                dt,
                start,
                end,
                simdWidth);

            break;

        case PenetrationTaskType::SOLVE_VELOCITY:

            penetrationSolver.SolveVelocityColor(
                solverBodies,
                color,
                start,
                end,
                simdWidth);

            break;

        case PenetrationTaskType::SOLVE_POSITION:

            penetrationSolver.SolvePositionColor(
                solverBodies,
                color,
                start,
                end,
                simdWidth);

            break;

        default:
            break;
    }
}

//===================================================================
// Parallel Penetration Processing
//===================================================================

void Solver::RunPenetrationChunks(
    const PenetrationConstraintStorage &constraints,
    const ConstraintColor &color,
    PenetrationTaskType task,
    float dt)
{
    const std::vector<uint32_t> &indices =
        color.penetrationConstraints;

    const uint32_t count =
        static_cast<uint32_t>(indices.size());

    if (count == 0)
        return;

    // ---------- Get SIMD Width ----------
    const uint32_t simdWidth = Simd::GetWidth();

    // ---------- Calculate Worker Count ----------
    const uint32_t totalWorkerCount =
        std::min(
            SOLVER_THREAD_COUNT,
            count / MIN_PARALLEL_CHUNK_SIZE);

    // Not enough work for multiple threads.
    if (totalWorkerCount < 2)
    {
        ExecutePenetrationTask(
            task,
            color,
            dt,
            0,
            count,
            simdWidth);

        return;
    }

    // ---------- Calculate Chunk Boundaries ----------
    std::array<uint32_t, SOLVER_THREAD_COUNT + 1> boundaries{};

    CalculateChunkBoundaries(
        constraints,
        indices,
        totalWorkerCount,
        boundaries);

    // ---------- Prepare Work Ranges ----------
    std::array<WorkRange, SOLVER_THREAD_COUNT> ranges{};

    uint32_t taskCount = 0;

    // Main thread's range.
    ranges[taskCount].start = boundaries[0];
    ranges[taskCount].end = boundaries[1];

    ++taskCount;

    // Background ranges.
    for (uint32_t i = 1; i < totalWorkerCount; ++i)
    {
        const uint32_t start = boundaries[i];
        const uint32_t end = boundaries[i + 1];

        if (start >= end)
            continue;

        ranges[taskCount].start = start;
        ranges[taskCount].end = end;

        ++taskCount;
    }

    // ---------- Fall Back to Serial Execution ----------
    if (taskCount < 2)
    {
        ExecutePenetrationTask(
            task,
            color,
            dt,
            0,
            count,
            simdWidth);

        return;
    }

    // ---------- Submit Work ----------
    threadPool.Execute(
        taskCount,
        [this, &ranges, &color, task, dt, simdWidth](uint32_t taskIndex)
        {
            const WorkRange &range = ranges[taskIndex];

            ExecutePenetrationTask(
                task,
                color,
                dt,
                range.start,
                range.end,
                simdWidth);
        });
}

//===================================================================
// Main Pipeline
//===================================================================

void Solver::PreSolve(
    BodyStorage &bodies,
    const std::vector<ContactManifold> &contactManifolds,
    const JointStorage &joints,
    float dt)
{
    //===================================================================
    // Synchronize Solver Bodies
    //===================================================================

    solverBodies.CopyFromBodyStorage(bodies);

    //===================================================================
    // Prepare Constraints
    //===================================================================

    penetrationSolver.Prepare(
        bodies,
        solverBodies,
        contactManifolds);

    distanceSolver.Prepare(
        bodies,
        solverBodies,
        joints);

    //===================================================================
    // Build Constraint Graph
    //===================================================================

    constraintGraph.Build(
        bodies,
        solverBodies,
        penetrationSolver.GetConstraints(),
        distanceSolver.GetConstraints());

    //===================================================================
    // Velocity Pre-Solve
    //===================================================================

    const std::vector<ConstraintColor> &colors =
        constraintGraph.GetColors();

    const PenetrationConstraintStorage &penetrationConstraints =
        penetrationSolver.GetConstraints();

    for (const ConstraintColor &color : colors)
    {
        distanceSolver.PreSolveColor(
            bodies,
            solverBodies,
            color,
            dt);

        RunPenetrationChunks(
            penetrationConstraints,
            color,
            PenetrationTaskType::PRE_SOLVE,
            dt);
    }
}

void Solver::SolveVelocity(BodyStorage &bodies)
{
    const std::vector<ConstraintColor> &colors =
        constraintGraph.GetColors();

    const PenetrationConstraintStorage &penetrationConstraints =
        penetrationSolver.GetConstraints();

    for (const ConstraintColor &color : colors)
    {
        distanceSolver.SolveVelocityColor(
            bodies,
            solverBodies,
            color);

        RunPenetrationChunks(
            penetrationConstraints,
            color,
            PenetrationTaskType::SOLVE_VELOCITY);
    }
}

void Solver::SolvePosition(BodyStorage &bodies)
{
    const std::vector<ConstraintColor> &colors =
        constraintGraph.GetColors();

    const PenetrationConstraintStorage &penetrationConstraints =
        penetrationSolver.GetConstraints();

    for (const ConstraintColor &color : colors)
    {
        RunPenetrationChunks(
            penetrationConstraints,
            color,
            PenetrationTaskType::SOLVE_POSITION);

        distanceSolver.SolvePositionColor(
            bodies,
            solverBodies,
            color);
    }
}

//===================================================================
// Storage
//===================================================================

void Solver::PostSolve(BodyStorage &bodies)
{
    // ---------- Persistent Constraint Data ----------
    distanceSolver.PostSolve();

    // ---------- Commit Solver Bodies ----------
    solverBodies.ApplyToBodyStorage(bodies);
}

void Solver::Clear()
{
    penetrationSolver.Clear();
    distanceSolver.Clear();

    constraintGraph.Clear();
    solverBodies.Clear();
}
