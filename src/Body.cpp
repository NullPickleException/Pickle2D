//*****************************************************************************
// Body.cpp
//*****************************************************************************

#include "Body.h"
#include "Constants.h"
#include "Shape.h"

#include <cmath>

//===================================================================
// Solver Body Storage
//===================================================================

void SolverBodyStorage::Resize(uint32_t capacity)
{
    positions.resize(capacity);
    rotations.resize(capacity);

    localCenters.resize(capacity);
    worldCenters.resize(capacity);

    linearVelocities.resize(capacity);
    angularVelocities.resize(capacity);

    inverseMasses.resize(capacity);
    inverseInertias.resize(capacity);

    frictions.resize(capacity);
    rollingResistances.resize(capacity);
}

//===================================================================

void SolverBodyStorage::Clear()
{
    positions.clear();
    rotations.clear();

    localCenters.clear();
    worldCenters.clear();

    linearVelocities.clear();
    angularVelocities.clear();

    inverseMasses.clear();
    inverseInertias.clear();

    frictions.clear();
    rollingResistances.clear();
}

//===================================================================
// Synchronization
//===================================================================

void SolverBodyStorage::CopyFromBodyStorage(const BodyStorage &bodies)
{
    const uint32_t capacity =
        static_cast<uint32_t>(bodies.positions.size());

    Resize(capacity);

    for (uint32_t i = 0; i < capacity; ++i)
    {
        positions[i] = bodies.positions[i];
        rotations[i] = bodies.rotations[i];

        localCenters[i] = bodies.localCenters[i];
        worldCenters[i] = bodies.worldCenters[i];

        linearVelocities[i] = bodies.linearVelocities[i];
        angularVelocities[i] = bodies.angularVelocities[i];

        frictions[i] = bodies.frictions[i];
        rollingResistances[i] = bodies.rollingResistances[i];

        // ---------- Inverse Mass & Inertia ----------

        if (!bodies.activeBodies[i] ||
            !bodies.flags[i].isEnabled ||
            (bodies.types[i] == BodyType::DYNAMIC &&
             bodies.flags[i].isSleeping))
        {
            inverseMasses[i] = 0.0f;
            inverseInertias[i] = 0.0f;
            continue;
        }

        const BodyId id = bodies.GetBodyId(i);

        inverseMasses[i] = bodies.GetInverseMass(id);
        inverseInertias[i] = bodies.GetInverseInertia(id);
    }
}

//===================================================================

void SolverBodyStorage::ApplyToBodyStorage(BodyStorage &bodies) const
{
    const uint32_t capacity =
        static_cast<uint32_t>(positions.size());

    for (uint32_t i = 0; i < capacity; ++i)
    {
        if (!bodies.activeBodies[i] ||
            !bodies.flags[i].isEnabled ||
            (bodies.types[i] == BodyType::DYNAMIC &&
             bodies.flags[i].isSleeping))
        {
            continue;
        }

        bodies.positions[i] = positions[i];
        bodies.rotations[i] = rotations[i];

        bodies.worldCenters[i] = worldCenters[i];

        bodies.linearVelocities[i] = linearVelocities[i];
        bodies.angularVelocities[i] = angularVelocities[i];
    }
}

//===================================================================
// BodyStorage
//===================================================================

//---------------------------------------------------------
// Constructor / Destructor
//---------------------------------------------------------

BodyStorage::BodyStorage()
{
    // ---------- Active Bodies ----------
    activeBodies.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Transform ----------
    positions.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    rotations.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Center of Mass ----------
    localCenters.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    worldCenters.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Motion Properties ----------
    linearVelocities.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    linearAccelerations.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    angularVelocities.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    angularAccelerations.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Material Properties ----------
    frictions.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    restitutions.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    rollingResistances.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Damping ----------
    linearDamping.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    angularDamping.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Gravity ----------
    gravityScales.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Collision ----------
    shapes.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    aabbs.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    collisionLayers.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Configuration ----------
    types.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- State ----------
    flags.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    sleepTimers.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Mass & Inertia ----------
    masses.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    inverseMasses.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    inertias.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    inverseInertias.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Body ID Management ----------
    generations.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    freeIndices.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);

    // ---------- Forces & Torques ----------
    sumForces.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
    sumTorques.reserve(PhysicsConstants::RESERVED_BODY_CAPACITY);
}

//---------------------------------------------------------
// Destructor
//---------------------------------------------------------

BodyStorage::~BodyStorage() = default;

//===================================================================
// Body Creation
//===================================================================

BodyId BodyStorage::CreateBody(BodyDefinition definition)
{
    if (definition.shape == nullptr || definition.mass < 0.0f)
        return {};

    uint32_t index;

    // ---------- Get Body Index ----------
    if (!freeIndices.empty())
    {
        index = freeIndices.back();
        freeIndices.pop_back();
    }
    else
    {
        index = static_cast<uint32_t>(positions.size());

        // ---------- Active Bodies ----------
        activeBodies.push_back(0);

        // ---------- Transform ----------
        positions.push_back(Vec2{});
        rotations.push_back(0.0f);

        // ---------- Center of Mass ----------
        localCenters.push_back(Vec2{});
        worldCenters.push_back(Vec2{});

        // ---------- Motion Properties ----------
        linearVelocities.push_back(Vec2{});
        linearAccelerations.push_back(Vec2{});
        angularVelocities.push_back(0.0f);
        angularAccelerations.push_back(0.0f);

        // ---------- Material Properties ----------
        frictions.push_back(0.3f);
        restitutions.push_back(0.5f);
        rollingResistances.push_back(0.001f);

        // ---------- Damping ----------
        linearDamping.push_back(0.5f);
        angularDamping.push_back(0.5f);

        // ---------- Gravity ----------
        gravityScales.push_back(1.0f);

        // ---------- Collision ----------
        shapes.push_back(nullptr);
        aabbs.push_back(AABB{});
        collisionLayers.push_back(0);

        // ---------- Configuration ----------
        types.push_back(BodyType::DYNAMIC);

        // ---------- State ----------
        flags.push_back(BodyFlags{});
        sleepTimers.push_back(0.0f);

        // ---------- Mass & Inertia ----------
        masses.push_back(0.0f);
        inverseMasses.push_back(0.0f);
        inertias.push_back(0.0f);
        inverseInertias.push_back(0.0f);

        // ---------- Body ID Management ----------
        generations.push_back(0);

        // ---------- Forces & Torques ----------
        sumForces.push_back(Vec2{});
        sumTorques.push_back(0.0f);
    }

    // ---------- Initialize Body ----------

    // Transform
    positions[index] = definition.position;
    rotations[index] = definition.rotation;

    // Center of Mass
    localCenters[index] = Vec2{};
    worldCenters[index] = definition.position;

    // Motion Properties
    linearVelocities[index] = Vec2{};
    linearAccelerations[index] = Vec2{};
    angularVelocities[index] = 0.0f;
    angularAccelerations[index] = 0.0f;

    // Material Properties
    frictions[index] = definition.friction;
    restitutions[index] = definition.restitution;
    rollingResistances[index] = definition.rollingResistance;

    // Damping
    linearDamping[index] = definition.linearDamping;
    angularDamping[index] = definition.angularDamping;

    // Gravity
    gravityScales[index] = definition.gravityScale;

    // Mass & Inertia
    masses[index] = definition.mass;

    inertias[index] = (definition.mass > 0.0f)
                          ? definition.shape->GetMomentOfInertiaPerMass() * definition.mass
                          : 0.0f;

    inverseMasses[index] = (definition.mass > 0.0f)
                               ? 1.0f / definition.mass
                               : 0.0f;

    inverseInertias[index] = (inertias[index] > 0.0f)
                                 ? 1.0f / inertias[index]
                                 : 0.0f;

    // Collision
    shapes[index] = std::move(definition.shape);

    aabbs[index] = shapes[index]->ComputeAABB(
        positions[index],
        rotations[index]);
    collisionLayers[index] = 0;

    // Configuration
    types[index] = (definition.mass > 0.0f)
                       ? BodyType::DYNAMIC
                       : BodyType::STATIC;

    // State
    flags[index] = definition.flags;
    sleepTimers[index] = 0.0f;

    // Forces & Torques
    sumForces[index] = Vec2{};
    sumTorques[index] = 0.0f;

    // ---------- Activate Body ----------
    activeBodies[index] = 1;
    activeBodiesCount++;

    return {index, generations[index]};
}

void BodyStorage::DestroyBody(BodyId id)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    activeBodies[index] = 0;
    shapes[index] = nullptr;

    sumForces[index] = Vec2{};
    sumTorques[index] = 0.0f;

    generations[index]++;
    freeIndices.push_back(index);

    activeBodiesCount--;
}

uint32_t BodyStorage::GetBodiesCount() const
{
    return activeBodiesCount;
}

BodyId BodyStorage::GetBodyId(uint32_t index) const
{
    if (index >= activeBodies.size() || !activeBodies[index])
        return BodyId();

    return BodyId{index, generations[index]};
}

bool BodyStorage::IsValid(BodyId id) const
{
    if (!id.IsInitialized())
        return false;

    if (id.index >= generations.size() ||
        id.index >= activeBodies.size())
    {
        return false;
    }

    return activeBodies[id.index] == 1 &&
           generations[id.index] == id.generation;
}

void BodyStorage::Clear()
{
    freeIndices.clear();
    freeIndices.reserve(activeBodies.size());

    for (uint32_t i = 0; i < activeBodies.size(); i++)
    {
        activeBodies[i] = 0;

        generations[i]++;

        shapes[i] = nullptr;
        sumForces[i] = Vec2{};
        sumTorques[i] = 0.0f;

        flags[i] = BodyFlags{};
        sleepTimers[i] = 0.0f;

        freeIndices.push_back(i);
    }

    activeBodiesCount = 0;
}

//===================================================================
// Body View
//===================================================================

bool BodyStorage::GetBodyView(BodyId id, BodyView &view) const
{
    if (!IsValid(id))
        return false;

    const uint32_t index = id.index;

    // ---------- Shape ----------
    view.shape = shapes[index].get();

    // ---------- Transform ----------
    view.position = positions[index];
    view.rotation = rotations[index];

    // ---------- Type & State ----------
    view.type = types[index];
    view.isSleeping = flags[index].isSleeping;

    // ---------- Bounding Box ----------
    view.aabb = aabbs[index];

    return true;
}

//---------------------------------------------------------
// Transform
//---------------------------------------------------------

Vec2 BodyStorage::LocalToWorld(
    const Vec2 &position,
    float rotation,
    const Vec2 &localPoint)
{
    return position + localPoint.Rotate(rotation);
}

Vec2 BodyStorage::WorldToLocal(
    const Vec2 &position,
    float rotation,
    const Vec2 &worldPoint)
{
    return (worldPoint - position).Rotate(-rotation);
}

//---------------------------------------------------------
// Forces & Torques
//---------------------------------------------------------

void BodyStorage::AddForce(BodyId id, const Vec2 &force)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    if (types[index] != BodyType::DYNAMIC ||
        !flags[index].isEnabled)
    {
        return;
    }

    // ---------- Wake Body ----------
    WakeUp(id);

    sumForces[index] += force;
}

void BodyStorage::AddTorque(BodyId id, float torque)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    if (types[index] != BodyType::DYNAMIC ||
        !flags[index].isEnabled)
    {
        return;
    }

    // ---------- Wake Body ----------
    WakeUp(id);

    sumTorques[index] += torque;
}

void BodyStorage::ClearForces()
{
    for (uint32_t i = 0; i < sumForces.size(); ++i)
    {
        if (!activeBodies[i] ||
            (types[i] == BodyType::DYNAMIC && flags[i].isSleeping))
        {
            continue;
        }

        sumForces[i] = Vec2{};
    }
}

//---------------------------------------------------------

void BodyStorage::ClearTorques()
{
    for (uint32_t i = 0; i < sumTorques.size(); ++i)
    {
        if (!activeBodies[i] ||
            (types[i] == BodyType::DYNAMIC && flags[i].isSleeping))
        {
            continue;
        }

        sumTorques[i] = 0.0f;
    }
}

void BodyStorage::IntegrateForces(float dt)
{
    for (uint32_t i = 0; i < positions.size(); i++)
    {
        if (activeBodies[i] == 0 ||
            !flags[i].isEnabled ||
            types[i] != BodyType::DYNAMIC ||
            flags[i].isSleeping)
        {
            continue;
        }

        // ---------- Linear ----------
        linearAccelerations[i] = sumForces[i] * inverseMasses[i];
        linearVelocities[i] += linearAccelerations[i] * dt;

        // ---------- Angular ----------
        angularAccelerations[i] = sumTorques[i] * inverseInertias[i];
        angularVelocities[i] += angularAccelerations[i] * dt;
    }

    ClearForces();
    ClearTorques();
}

void BodyStorage::IntegrateVelocities(float dt)
{
    for (uint32_t i = 0; i < positions.size(); i++)
    {
        if (activeBodies[i] == 0 ||
            !flags[i].isEnabled ||
            types[i] == BodyType::STATIC ||
            (types[i] == BodyType::DYNAMIC && flags[i].isSleeping))
        {
            continue;
        }

        // ---------- Linear Damping ----------
        linearVelocities[i] *= 1.0f / (1.0f + linearDamping[i] * dt);

        // ---------- Angular Damping ----------
        angularVelocities[i] *= 1.0f / (1.0f + angularDamping[i] * dt);

        // ---------- Linear ----------
        positions[i] += linearVelocities[i] * dt;

        // ---------- Angular ----------
        rotations[i] += angularVelocities[i] * dt;
    }
}

void BodyStorage::UpdateTransformData()
{
    for (uint32_t i = 0; i < positions.size(); ++i)
    {
        if (!activeBodies[i] ||
            !flags[i].isEnabled ||
            (types[i] == BodyType::DYNAMIC && flags[i].isSleeping))
        {
            continue;
        }

        worldCenters[i] = LocalToWorld(
            positions[i],
            rotations[i],
            localCenters[i]);
    }
}

//---------------------------------------------------------
// Impulses
//---------------------------------------------------------

void BodyStorage::ApplyImpulseLinear(
    BodyId id,
    const Vec2 &impulse)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    if (types[index] != BodyType::DYNAMIC ||
        !flags[index].isEnabled)
    {
        return;
    }

    // ---------- Wake Body ----------
    WakeUp(id);

    linearVelocities[index] += impulse * inverseMasses[index];
}

void BodyStorage::ApplyImpulseAngular(BodyId id, float impulse)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    if (types[index] != BodyType::DYNAMIC ||
        !flags[index].isEnabled)
    {
        return;
    }

    // ---------- Wake Body ----------
    WakeUp(id);

    angularVelocities[index] += impulse * inverseInertias[index];
}

//---------------------------------------------------------
// Mass & Inertia
//---------------------------------------------------------

void BodyStorage::SetMass(BodyId id, float mass)
{
    if (!IsValid(id) || mass < 0.0f)
        return;

    uint32_t index = id.index;

    masses[index] = mass;

    if (types[index] == BodyType::DYNAMIC && mass > 0.0f)
        inverseMasses[index] = 1.0f / mass;
    else
        inverseMasses[index] = 0.0f;

    WakeUp(id);
}

void BodyStorage::SetInertia(BodyId id, float inertia)
{
    if (!IsValid(id) || inertia < 0.0f)
        return;

    uint32_t index = id.index;

    inertias[index] = inertia;

    if (types[index] == BodyType::DYNAMIC &&
        !flags[index].fixedRotation &&
        inertia > 0.0f)
    {
        inverseInertias[index] = 1.0f / inertia;
    }
    else
    {
        inverseInertias[index] = 0.0f;
    }

    WakeUp(id);
}

float BodyStorage::GetMass(BodyId id) const
{
    if (!IsValid(id))
        return 0.0f;

    return masses[id.index];
}

float BodyStorage::GetInverseMass(BodyId id) const
{
    if (!IsValid(id))
        return 0.0f;

    return inverseMasses[id.index];
}

float BodyStorage::GetInertia(BodyId id) const
{
    if (!IsValid(id))
        return 0.0f;

    return inertias[id.index];
}

float BodyStorage::GetInverseInertia(BodyId id) const
{
    if (!IsValid(id))
        return 0.0f;

    return inverseInertias[id.index];
}

//---------------------------------------------------------
// Body Type
//---------------------------------------------------------

BodyType BodyStorage::GetBodyType(BodyId id) const
{
    if (!IsValid(id))
        return BodyType::STATIC;

    return types[id.index];
}

void BodyStorage::SetBodyType(BodyId id, BodyType type)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    types[index] = type;

    switch (type)
    {
    case BodyType::STATIC:
    {
        inverseMasses[index] = 0.0f;
        inverseInertias[index] = 0.0f;

        linearVelocities[index] = Vec2{};
        angularVelocities[index] = 0.0f;

        break;
    }

    case BodyType::KINEMATIC:
    {
        inverseMasses[index] = 0.0f;
        inverseInertias[index] = 0.0f;

        break;
    }

    case BodyType::DYNAMIC:
    {
        inverseMasses[index] =
            (masses[index] > 0.0f)
                ? 1.0f / masses[index]
                : 0.0f;

        inverseInertias[index] =
            (!flags[index].fixedRotation && inertias[index] > 0.0f)
                ? 1.0f / inertias[index]
                : 0.0f;

        break;
    }
    }

    WakeUp(id);
}

bool BodyStorage::IsStatic(BodyId id) const
{
    if (!IsValid(id))
        return false;

    return types[id.index] == BodyType::STATIC;
}

//---------------------------------------------------------
// Bounding Boxes
//---------------------------------------------------------

void BodyStorage::UpdateAABBs(float dt)
{
    for (uint32_t i = 0; i < positions.size(); ++i)
    {
        if (!activeBodies[i] ||
            !flags[i].isEnabled ||
            (types[i] == BodyType::DYNAMIC && flags[i].isSleeping))
        {
            continue;
        }

        // ---------- Compute Current AABB ----------

        aabbs[i] = shapes[i]->ComputeAABB(
            positions[i],
            rotations[i]);

        // ---------- Calculate Expansion ----------

        const Vec2 displacement = linearVelocities[i] * dt;

        const float velocityMargin =
            PhysicsConstants::AABB_BASE_MARGIN +
            PhysicsConstants::AABB_VELOCITY_EXPANSION_FACTOR *
                linearVelocities[i].Magnitude() * dt;

        const float horizontalMargin =
            velocityMargin + std::abs(displacement.x);

        const float verticalMargin =
            velocityMargin + std::abs(displacement.y);

        // ---------- Expand AABB ----------

        aabbs[i].Expand(horizontalMargin, verticalMargin);
    }
}

//---------------------------------------------------------
// Sleeping
//---------------------------------------------------------

void BodyStorage::Sleep(BodyId id)
{
    if (!CanSleep(id))
        return;

    uint32_t index = id.index;

    // ---------- Stop Motion ----------
    linearVelocities[index] = Vec2{};
    angularVelocities[index] = 0.0f;

    linearAccelerations[index] = Vec2{};
    angularAccelerations[index] = 0.0f;

    // ---------- Clear Accumulated Forces ----------
    sumForces[index] = Vec2{};
    sumTorques[index] = 0.0f;

    // ---------- Update State ----------
    flags[index].isSleeping = true;
    sleepTimers[index] = 0.0f;
}

void BodyStorage::WakeUp(BodyId id)
{
    if (!IsValid(id))
        return;

    uint32_t index = id.index;

    if (!flags[index].isSleeping)
        return;

    flags[index].isSleeping = false;
    sleepTimers[index] = 0.0f;
}

bool BodyStorage::IsSleep(BodyId id) const
{
    if (!IsValid(id))
        return false;

    return flags[id.index].isSleeping;
}

bool BodyStorage::CanSleep(BodyId id) const
{
    if (!IsValid(id))
        return false;

    uint32_t index = id.index;

    if (types[index] != BodyType::DYNAMIC ||
        !flags[index].isEnabled ||
        !flags[index].allowSleep)
    {
        return false;
    }

    // Do not sleep while there are unapplied forces or torques.
    if (sumForces[index].Magnitude() > 0.0f ||
        std::abs(sumTorques[index]) > 0.0f)
    {
        return false;
    }

    return linearVelocities[index].Magnitude() < PhysicsConstants::SLEEP_LINEAR_VELOCITY_THRESHOLD &&
           std::abs(angularVelocities[index]) < PhysicsConstants::SLEEP_ANGULAR_VELOCITY_THRESHOLD;
}
