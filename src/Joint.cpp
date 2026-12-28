//*****************************************************************************
// Joint.cpp
//*****************************************************************************

#include "Joint.h"
#include "Constants.h"

//===================================================================
// Distance Joint Storage
//===================================================================

//---------------------------------------------------------
// Create Distance Joint
//---------------------------------------------------------
JointId DistanceJointStorage::CreateDistanceJoint(const DistanceJointDefinition &definition)
{
    const uint32_t index = static_cast<uint32_t>(active.size());

    // ---------- Joint State ----------
    active.push_back(1);
    generations.push_back(0);

    // ---------- Bodies ----------
    bodyA.push_back(definition.bodyA);
    bodyB.push_back(definition.bodyB);

    // ---------- Anchors ----------
    localAnchorsA.push_back(definition.localAnchorA);
    localAnchorsB.push_back(definition.localAnchorB);

    // ---------- Distance ----------
    lengths.push_back(definition.length);

    // ---------- Spring Parameters ----------
    enableSpring.push_back(definition.enableSpring ? 1 : 0);
    frequencyHz.push_back(definition.frequencyHz);
    dampingRatio.push_back(definition.dampingRatio);

    return {index, generations[index]};
}

//===================================================================
// Distance Joint Storage
//===================================================================

//---------------------------------------------------------
// Get Distance Joint View
//---------------------------------------------------------
bool DistanceJointStorage::GetDistanceJointView(JointId id, DistanceJointView &view) const
{
    if (id.index >= active.size())
        return false;

    if (!active[id.index] || generations[id.index] != id.generation)
        return false;

    const uint32_t index = id.index;

    // ---------- Bodies ----------
    view.bodyA = bodyA[index];
    view.bodyB = bodyB[index];

    // ---------- Anchors ----------
    view.localAnchorA = localAnchorsA[index];
    view.localAnchorB = localAnchorsB[index];

    // ---------- Distance ----------
    view.length = lengths[index];

    // ---------- Spring Parameters ----------
    view.enableSpring = enableSpring[index] != 0;
    view.frequencyHz = frequencyHz[index];
    view.dampingRatio = dampingRatio[index];

    return true;
}

//===================================================================
// Joint Storage
//===================================================================

//---------------------------------------------------------
// Constructor
//---------------------------------------------------------
JointStorage::JointStorage()
{
    // ---------- Joint State ----------
    distanceJoints.active.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
    distanceJoints.generations.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);

    // ---------- Bodies ----------
    distanceJoints.bodyA.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
    distanceJoints.bodyB.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);

    // ---------- Anchors ----------
    distanceJoints.localAnchorsA.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
    distanceJoints.localAnchorsB.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);

    // ---------- Distance ----------
    distanceJoints.lengths.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);

    // ---------- Spring Parameters ----------
    distanceJoints.enableSpring.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
    distanceJoints.frequencyHz.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
    distanceJoints.dampingRatio.reserve(PhysicsConstants::RESERVED_JOINT_CAPACITY);
}