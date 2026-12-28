
//*****************************************************************************
// World.cpp
//*****************************************************************************

#include "World.h"

#include "Body.h"
#include "Shape.h"
#include "AABB.h"
#include "Contact.h"
#include "CollisionDetection.h"
#include "Constants.h"
#include "solver/Solver.h"
#include "simd/Simd.h"

#include <iostream>
#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <utility>

//*****************************************************************************
// Contact Lookup
//*****************************************************************************

namespace
{
    struct ContactKey
    {
        uint64_t a = 0;
        uint64_t b = 0;

        bool operator==(const ContactKey &other) const
        {
            return a == other.a && b == other.b;
        }
    };

    struct ContactKeyHash
    {
        size_t operator()(const ContactKey &key) const
        {
            const size_t hashA = std::hash<uint64_t>{}(key.a);
            const size_t hashB = std::hash<uint64_t>{}(key.b);

            return hashA ^ (hashB + 0x9e3779b9 + (hashA << 6) + (hashA >> 2));
        }
    };

    uint64_t PackBodyId(BodyId id)
    {
        return (static_cast<uint64_t>(id.index) << 32) |
               static_cast<uint64_t>(id.generation);
    }

    ContactKey MakeContactKey(BodyId a, BodyId b)
    {
        uint64_t keyA = PackBodyId(a);
        uint64_t keyB = PackBodyId(b);

        // Ensure A-B and B-A produce the same key.
        if (keyA > keyB)
            std::swap(keyA, keyB);

        return {keyA, keyB};
    }
}

//===================================================================
// Constructor / Destructor
//===================================================================

World::World(const Vec2 &gravity)
    : gravity(gravity)
{
    Simd::Initialize();

    std::cout << "World Constructor Called!" << std::endl;

    switch (Simd::GetBackend())
    {
    case Simd::Backend::SCALAR:
        std::cout << "SIMD Backend: Scalar\n";
        break;

    case Simd::Backend::SSE2:
        std::cout << "SIMD Backend: SSE2\n";
        break;

    case Simd::Backend::AVX2:
        std::cout << "SIMD Backend: AVX2\n";
        break;
    }
}

//===================================================================
// Body Management
//===================================================================

//---------------------------------------------------------
// Add Body
//---------------------------------------------------------
BodyId World::AddBody(BodyDefinition definition)
{
    BodyId id = bodies.CreateBody(std::move(definition));

    if (!bodies.IsValid(id))
        return {};

    bodyIds.push_back(id);

    return id;
}

//---------------------------------------------------------
// Destroy Body
//---------------------------------------------------------
void World::DestroyBody(BodyId id)
{
    if (!bodies.IsValid(id))
        return;

    // ---------- Destroy Attached Joints ----------
    DistanceJointStorage &storage = joints.distanceJoints;

    for (uint32_t i = 0; i < storage.active.size(); i++)
    {
        if (!storage.active[i])
            continue;

        if (storage.bodyA[i] == id || storage.bodyB[i] == id)
        {
            DestroyDistanceJoint(
                JointId{i, storage.generations[i]});
        }
    }

    // ---------- Destroy Body ----------
    bodies.DestroyBody(id);

    // ---------- Remove From World List ----------
    auto it = std::find(bodyIds.begin(), bodyIds.end(), id);

    if (it != bodyIds.end())
        bodyIds.erase(it);

    // ---------- Remove Attached Contacts ----------
    contacts.erase(
        std::remove_if(
            contacts.begin(),
            contacts.end(),
            [id](const ContactManifold &contact)
            {
                return contact.a == id || contact.b == id;
            }),
        contacts.end());

    // ---------- Clear Collision Flag ----------
    if (id.index < collidingBodyFlags.size())
        collidingBodyFlags[id.index] = 0;
}

//---------------------------------------------------------
// Get Body Count
//---------------------------------------------------------
uint32_t World::GetBodyCount() const
{
    return static_cast<uint32_t>(bodyIds.size());
}

//---------------------------------------------------------
// Get Body ID
//---------------------------------------------------------
BodyId World::GetBodyId(uint32_t index) const
{
    if (index >= bodyIds.size())
        return {};

    return bodyIds[index];
}

//---------------------------------------------------------
// Get Body View
//---------------------------------------------------------
bool World::GetBodyView(BodyId id, BodyView &view) const
{
    return bodies.GetBodyView(id, view);
}

//---------------------------------------------------------
// Apply Force
//---------------------------------------------------------
void World::ApplyForce(BodyId id, const Vec2 &force)
{
    if (!bodies.IsValid(id))
        return;

    bodies.AddForce(id, force);
}

//===================================================================
// Body Storage Access
//===================================================================

BodyStorage &World::GetBodyStorage()
{
    return bodies;
}

const BodyStorage &World::GetBodyStorage() const
{
    return bodies;
}

//===================================================================
// Joint Management
//===================================================================

//---------------------------------------------------------
// Add Distance Joint
//---------------------------------------------------------
JointId World::AddDistanceJoint(const DistanceJointDefinition &definition)
{
    if (!bodies.IsValid(definition.bodyA) ||
        !bodies.IsValid(definition.bodyB))
    {
        return {};
    }

    DistanceJointDefinition validatedDefinition = definition;

    // ---------- Validate Parameters ----------
    validatedDefinition.length = std::max(0.0f, definition.length);
    validatedDefinition.frequencyHz = std::max(0.0f, definition.frequencyHz);
    validatedDefinition.dampingRatio = std::max(0.0f, definition.dampingRatio);

    // ---------- Create Joint ----------
    return joints.distanceJoints.CreateDistanceJoint(validatedDefinition);
}

//---------------------------------------------------------
// Destroy Distance Joint
//---------------------------------------------------------
void World::DestroyDistanceJoint(JointId id)
{
    DistanceJointStorage &storage = joints.distanceJoints;

    if (id.index >= storage.active.size())
        return;

    if (!storage.active[id.index])
        return;

    if (storage.generations[id.index] != id.generation)
        return;

    const uint32_t index = id.index;

    // ---------- Joint State ----------
    storage.active[index] = 0;
    storage.generations[index]++;

    // ---------- Bodies ----------
    storage.bodyA[index] = BodyId{};
    storage.bodyB[index] = BodyId{};

    // ---------- Anchors ----------
    storage.localAnchorsA[index] = Vec2{};
    storage.localAnchorsB[index] = Vec2{};

    // ---------- Distance ----------
    storage.lengths[index] = 0.0f;

    // ---------- Spring Parameters ----------
    storage.enableSpring[index] = 0;
    storage.frequencyHz[index] = 0.0f;
    storage.dampingRatio[index] = 0.0f;
}

//---------------------------------------------------------
// Get Distance Joint View
//---------------------------------------------------------
bool World::GetDistanceJointView(JointId id, DistanceJointView &view) const
{
    return joints.distanceJoints.GetDistanceJointView(id, view);
}

//===================================================================
// Collision Information
//===================================================================

bool World::IsBodyColliding(BodyId id) const
{
    if (!bodies.IsValid(id))
        return false;

    if (id.index >= collidingBodyFlags.size())
        return false;

    return collidingBodyFlags[id.index] != 0;
}

const std::vector<ContactManifold> &World::GetContacts() const
{
    return contacts;
}

//===================================================================
// Gravity
//===================================================================

void World::SetGravity(const Vec2 &gravity)
{
    World::gravity = gravity;
}

const Vec2 &World::GetGravity() const
{
    return gravity;
}

//===================================================================
// Simulation
//===================================================================

void World::Step(float dt)
{
    if (dt <= 0.0f)
        return;

    //===================================================================
    // 1. Clear Previous Frame Data
    //===================================================================

    collidingBodies.clear();

    ++contactFrame;

    if (collidingBodyFlags.size() != bodies.flags.size())
        collidingBodyFlags.resize(bodies.flags.size(), 0);

    std::fill(
        collidingBodyFlags.begin(),
        collidingBodyFlags.end(),
        0);

    //===================================================================
    // 2. Integrate Forces
    //===================================================================

    for (const BodyId &id : bodyIds)
    {
        if (!bodies.IsValid(id))
            continue;

        if (bodies.IsSleep(id))
            continue;

        bodies.AddForce(id, gravity * bodies.GetMass(id));
    }

    bodies.IntegrateForces(dt);

    //===================================================================
    // 3. Broad Phase
    //===================================================================

    broadPhase.Build(bodies, bodyIds);

    //===================================================================
    // 4. Build Contact Lookup
    //===================================================================

    std::unordered_map<ContactKey, uint32_t, ContactKeyHash> contactLookup;

    contactLookup.reserve(contacts.size() * 2 + 1);

    for (uint32_t i = 0; i < contacts.size(); ++i)
    {
        const ContactManifold &contact = contacts[i];

        const ContactKey key = MakeContactKey(
            contact.a,
            contact.b);

        contactLookup.emplace(key, i);
    }

    //===================================================================
    // 5. Update Persistent Contacts
    //===================================================================

    const std::vector<BodyPair> &pairs =
        broadPhase.GetPairs();

    for (const BodyPair &pair : pairs)
    {
        const BodyType typeA = bodies.GetBodyType(pair.a);
        const BodyType typeB = bodies.GetBodyType(pair.b);

        // ---------- Skip Non-Dynamic Pairs ----------

        // Kinematic collision handling is not implemented yet.
        // For now, only pairs involving at least one dynamic body
        // are considered for narrow-phase collision detection.

        if (typeA != BodyType::DYNAMIC &&
            typeB != BodyType::DYNAMIC)
        {
            continue;
        }

        // ---------- Skip Sleeping Pairs ----------

        const bool sleepingA =
            typeA == BodyType::DYNAMIC &&
            bodies.IsSleep(pair.a);

        const bool sleepingB =
            typeB == BodyType::DYNAMIC &&
            bodies.IsSleep(pair.b);

        // Neither body can move, so collision detection is unnecessary.
        // Preserve existing contacts for island construction and wake-up.

        if (sleepingA && sleepingB)
        {
            const ContactKey key = MakeContactKey(
                pair.a,
                pair.b);

            auto existing = contactLookup.find(key);

            if (existing != contactLookup.end())
            {
                contacts[existing->second].lastUpdatedFrame =
                    contactFrame;
            }

            continue;
        }

        //===================================================================
        // Narrow Phase
        //===================================================================

        detectedContacts.clear();

        if (!CollisionDetection::IsColliding(
                bodies,
                pair.a,
                pair.b,
                detectedContacts))
        {
            continue;
        }

        //===================================================================
        // Process Detected Manifolds
        //===================================================================

        for (ContactManifold &detected : detectedContacts)
        {
            detected.lastUpdatedFrame = contactFrame;

            const ContactKey key = MakeContactKey(
                detected.a,
                detected.b);

            auto existing = contactLookup.find(key);

            if (existing != contactLookup.end())
            {
                contacts[existing->second] = detected;
            }
            else
            {
                const uint32_t index =
                    static_cast<uint32_t>(contacts.size());

                contacts.push_back(detected);

                contactLookup.emplace(key, index);
            }

            // ---------- Record Colliding Bodies ----------

            if (!collidingBodyFlags[detected.a.index])
            {
                collidingBodyFlags[detected.a.index] = 1;
                collidingBodies.push_back(detected.a);
            }

            if (!collidingBodyFlags[detected.b.index])
            {
                collidingBodyFlags[detected.b.index] = 1;
                collidingBodies.push_back(detected.b);
            }
        }
    }

    //===================================================================
    // 6. Remove Stale Contacts
    //===================================================================

    contacts.erase(
        std::remove_if(
            contacts.begin(),
            contacts.end(),
            [this](const ContactManifold &contact)
            {
                return contact.lastUpdatedFrame != contactFrame;
            }),
        contacts.end());

    //===================================================================
    // 7. Build Constraint Islands
    //===================================================================

    islandGraph.Build(bodies, contacts, joints);

    //===================================================================
    // 8. Wake-Up Islands
    //===================================================================

    islandGraph.UpdateWakeState(bodies);

    //===================================================================
    // 9. Prepare Solver
    //===================================================================

    solver.PreSolve(bodies, contacts, joints, dt);

    //===================================================================
    // 10. Solve Constraints
    //===================================================================

    for (uint32_t i = 0;
         i < PhysicsConstants::VELOCITY_SOLVER_ITERATIONS;
         i++)
    {
        solver.SolveVelocity(bodies);
    }

    for (uint32_t i = 0;
         i < PhysicsConstants::POSITION_SOLVER_ITERATIONS;
         i++)
    {
        solver.SolvePosition(bodies);
    }

    // ---------- Commit Solver Bodies ----------
    solver.PostSolve(bodies);

    //===================================================================
    // 11. Integrate Velocities
    //===================================================================

    bodies.IntegrateVelocities(dt);

    //===================================================================
    // 12. Update Transform Data
    //===================================================================

    bodies.UpdateTransformData();

    //===================================================================
    // 13. Update Sleeping State
    //===================================================================

    islandGraph.UpdateSleepingState(bodies, dt);

    //===================================================================
    // 14. Update World State
    //===================================================================

    bodies.UpdateAABBs(dt);
}

//===================================================================
// Teardown
//===================================================================

void World::Clear()
{
    // ---------- Clear Bodies ----------
    bodies.Clear();
    bodyIds.clear();

    // ---------- Invalidate All Joints ----------
    DistanceJointStorage &storage = joints.distanceJoints;

    for (uint32_t i = 0; i < storage.active.size(); i++)
    {
        storage.active[i] = 0;
        storage.generations[i]++;

        storage.bodyA[i] = BodyId{};
        storage.bodyB[i] = BodyId{};

        storage.localAnchorsA[i] = Vec2{};
        storage.localAnchorsB[i] = Vec2{};

        storage.lengths[i] = 0.0f;

        storage.enableSpring[i] = 0;
        storage.frequencyHz[i] = 0.0f;
        storage.dampingRatio[i] = 0.0f;
    }

    // ---------- Clear Collision Data ----------
    broadPhase.Clear();

    collidingBodies.clear();
    collidingBodyFlags.clear();

    contacts.clear();
    detectedContacts.clear();

    contactFrame = 0;

    // ---------- Clear Solver Data ----------
    solver.Clear();

    // ---------- Clear Island Graph ----------
    islandGraph.Clear();
}

//===================================================================
// Logging
//===================================================================

void World::Log() const
{
    uint32_t totalBodies = 0;
    uint32_t dynamicBodies = 0;
    uint32_t staticBodies = 0;
    uint32_t kinematicBodies = 0;
    uint32_t sleepingBodies = 0;

    // ---------- Count Bodies ----------

    for (const BodyId &id : bodyIds)
    {
        if (!bodies.IsValid(id))
            continue;

        totalBodies++;

        switch (bodies.GetBodyType(id))
        {
        case BodyType::STATIC:
            staticBodies++;
            break;

        case BodyType::KINEMATIC:
            kinematicBodies++;
            break;

        case BodyType::DYNAMIC:
            dynamicBodies++;
            break;
        }

        if (bodies.IsSleep(id))
            sleepingBodies++;
    }

    // ---------- Count Contacts ----------

    uint32_t contactManifolds =
        static_cast<uint32_t>(contacts.size());

    uint32_t contactPoints = 0;

    for (const ContactManifold &contact : contacts)
        contactPoints += contact.contactCount;

    // ---------- Count Broad Phase Pairs ----------

    const uint32_t broadPhasePairs =
        static_cast<uint32_t>(broadPhase.GetPairs().size());

    // ---------- Count Distance Joints ----------

    uint32_t distanceJointCount = 0;

    const DistanceJointStorage &distanceJoints =
        joints.distanceJoints;

    for (uint8_t active : distanceJoints.active)
    {
        if (active)
            distanceJointCount++;
    }

    // ---------- SIMD Backend ----------

    const char *simdBackend = "Unknown";

    switch (Simd::GetBackend())
    {
    case Simd::Backend::SCALAR:
        simdBackend = "Scalar";
        break;

    case Simd::Backend::SSE2:
        simdBackend = "SSE2";
        break;

    case Simd::Backend::AVX2:
        simdBackend = "AVX2";
        break;
    }

    // ---------- Print Information ----------

    std::cout
        << "\n========== World Information ==========\n"

        << "\nBodies:\n"
        << "  Total:       " << totalBodies << '\n'
        << "  Dynamic:     " << dynamicBodies << '\n'
        << "  Static:      " << staticBodies << '\n'
        << "  Kinematic:   " << kinematicBodies << '\n'
        << "  Sleeping:    " << sleepingBodies << '\n'

        << "\nCollision:\n"
        << "  Broad Phase Pairs: " << broadPhasePairs << '\n'
        << "  Contact Manifolds: " << contactManifolds << '\n'
        << "  Contact Points:    " << contactPoints << '\n'

        << "\nJoints:\n"
        << "  Distance Joints: " << distanceJointCount << '\n'

        << "\nExecution:\n"
        << "  SIMD Backend: " << simdBackend << '\n'

        << "=======================================\n"
        << std::endl;
}
