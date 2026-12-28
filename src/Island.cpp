//*****************************************************************************
// Island.cpp
//*****************************************************************************
#include "Island.h"

#include "Contact.h"
#include "Joint.h"
#include "Constants.h"

#include <algorithm>
#include <cstdint>
#include <vector>

//===================================================================
// Build Islands
//===================================================================
void IslandGraph::Build(
    const BodyStorage &bodies,
    const std::vector<ContactManifold> &contacts,
    const JointStorage &joints)
{
    islands.clear();

    uint32_t bodyCapacity = static_cast<uint32_t>(bodies.activeBodies.size());

    std::vector<std::vector<uint32_t>> bodyConnections(bodyCapacity);
    std::vector<uint8_t> visited(bodyCapacity, 0);

    // ---------- Build Connections From Contacts ----------
    for (const ContactManifold &contact : contacts)
    {
        BodyId a = contact.a;
        BodyId b = contact.b;

        if (!bodies.IsValid(a) || !bodies.IsValid(b))
            continue;

        if (bodies.types[a.index] != BodyType::DYNAMIC ||
            bodies.types[b.index] != BodyType::DYNAMIC)
            continue;

        if (!bodies.flags[a.index].isEnabled ||
            !bodies.flags[b.index].isEnabled)
            continue;

        bodyConnections[a.index].push_back(b.index);
        bodyConnections[b.index].push_back(a.index);
    }

    // ---------- Build Connections From Distance Joints ----------
    const DistanceJointStorage &distanceJoints = joints.distanceJoints;

    for (uint32_t i = 0; i < distanceJoints.active.size(); i++)
    {
        if (!distanceJoints.active[i])
            continue;

        if (i >= distanceJoints.bodyA.size() ||
            i >= distanceJoints.bodyB.size())
            continue;

        BodyId a = distanceJoints.bodyA[i];
        BodyId b = distanceJoints.bodyB[i];

        if (!bodies.IsValid(a) || !bodies.IsValid(b))
            continue;

        if (bodies.types[a.index] != BodyType::DYNAMIC ||
            bodies.types[b.index] != BodyType::DYNAMIC)
            continue;

        if (!bodies.flags[a.index].isEnabled ||
            !bodies.flags[b.index].isEnabled)
            continue;

        bodyConnections[a.index].push_back(b.index);
        bodyConnections[b.index].push_back(a.index);
    }

    // ---------- Find Connected Components ----------
    std::vector<uint32_t> stack;

    for (uint32_t i = 0; i < bodyCapacity; i++)
    {
        if (!bodies.activeBodies[i] || visited[i])
            continue;

        if (!bodies.flags[i].isEnabled ||
            bodies.types[i] != BodyType::DYNAMIC)
            continue;

        Island island{};

        stack.clear();
        stack.push_back(i);
        visited[i] = 1;

        while (!stack.empty())
        {
            uint32_t index = stack.back();
            stack.pop_back();

            island.connectedBodies.push_back(bodies.GetBodyId(index));

            for (uint32_t neighbor : bodyConnections[index])
            {
                if (visited[neighbor])
                    continue;

                visited[neighbor] = 1;
                stack.push_back(neighbor);
            }
        }

        islands.push_back(std::move(island));
    }
}

//===================================================================
// Update Sleeping State
//===================================================================
void IslandGraph::UpdateSleepingState(BodyStorage &bodies, float dt)
{
    if (dt <= 0.0f)
        return;

    for (Island &island : islands)
    {
        bool canSleep = true;

        // ---------- Check Every Body ----------
        for (BodyId id : island.connectedBodies)
        {
            if (!bodies.IsValid(id))
                continue;

            if (!bodies.CanSleep(id))
            {
                canSleep = false;
                break;
            }
        }

        // ---------- Reset Timers If Island Is Moving ----------
        if (!canSleep)
        {
            for (BodyId id : island.connectedBodies)
            {
                if (!bodies.IsValid(id))
                    continue;

                bodies.sleepTimers[id.index] = 0.0f;
            }

            continue;
        }

        // ---------- Accumulate Sleep Timers ----------
        bool allReady = true;

        for (BodyId id : island.connectedBodies)
        {
            if (!bodies.IsValid(id))
                continue;

            bodies.sleepTimers[id.index] += dt;

            if (bodies.sleepTimers[id.index] <
                PhysicsConstants::SLEEP_TIME_THRESHOLD)
            {
                allReady = false;
            }
        }

        // ---------- Sleep Entire Island ----------
        if (allReady)
        {
            for (BodyId id : island.connectedBodies)
            {
                if (!bodies.IsValid(id))
                    continue;

                bodies.Sleep(id);
            }
        }
    }
}

//===================================================================
// Update Wake State
//===================================================================
void IslandGraph::UpdateWakeState(BodyStorage &bodies)
{
    for (const Island &island : islands)
    {
        bool hasAwakeBody = false;

        // ---------- Check For Awake Bodies ----------
        for (BodyId id : island.connectedBodies)
        {
            if (!bodies.IsValid(id))
                continue;

            if (!bodies.IsSleep(id))
            {
                hasAwakeBody = true;
                break;
            }
        }

        if (!hasAwakeBody)
            continue;

        // ---------- Wake Entire Island ----------
        for (BodyId id : island.connectedBodies)
        {
            if (!bodies.IsValid(id))
                continue;

            if (bodies.IsSleep(id))
                bodies.WakeUp(id);
        }
    }
}

//===================================================================
// Get Islands
//===================================================================
const std::vector<Island> &IslandGraph::GetIslands() const
{
    return islands;
}

//===================================================================
// Clear
//===================================================================
void IslandGraph::Clear()
{
    islands.clear();
}
