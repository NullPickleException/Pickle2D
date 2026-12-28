//*****************************************************************************
// Joint.h
//*****************************************************************************

#pragma once

#include "Body.h"
#include "math/Vec2.h"

#include <vector>
#include <cstdint>

//===================================================================
// Joint ID
//===================================================================

struct JointId
{
    uint32_t index = UINT32_MAX;
    uint32_t generation = 0;
};

//===================================================================
// Distance Joint Definition
//===================================================================

struct DistanceJointDefinition
{
    // ---------- Bodies ----------
    BodyId bodyA{};
    BodyId bodyB{};

    // ---------- Anchors ----------
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};

    // ---------- Distance ----------
    float length = 0.0f;

    // ---------- Spring Parameters ----------
    bool enableSpring = false;
    float frequencyHz = 3.0f;
    float dampingRatio = 0.7f;
};

//===================================================================
// Distance Joint View
//===================================================================

struct DistanceJointView
{
    // ---------- Bodies ----------
    BodyId bodyA{};
    BodyId bodyB{};

    // ---------- Anchors ----------
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};

    // ---------- Distance ----------
    float length = 0.0f;

    // ---------- Spring Parameters ----------
    bool enableSpring = false;
    float frequencyHz = 0.0f;
    float dampingRatio = 0.0f;
};

//===================================================================
// Distance Joint Storage
//===================================================================

struct DistanceJointStorage
{
    // ---------- Management ----------
    JointId CreateDistanceJoint(const DistanceJointDefinition &definition);

    // ---------- Joint State ----------
    std::vector<uint8_t> active{};
    std::vector<uint32_t> generations{};

    // ---------- Bodies ----------
    std::vector<BodyId> bodyA{};
    std::vector<BodyId> bodyB{};

    // ---------- Anchors ----------
    std::vector<Vec2> localAnchorsA{};
    std::vector<Vec2> localAnchorsB{};

    // ---------- Distance ----------
    std::vector<float> lengths{};

    // ---------- Spring Parameters ----------
    std::vector<uint8_t> enableSpring{};
    std::vector<float> frequencyHz{};
    std::vector<float> dampingRatio{};

    // ---------- View ----------
    bool GetDistanceJointView(JointId id, DistanceJointView &view) const;
};

//===================================================================
// Joint Storage
//===================================================================

struct JointStorage
{
    JointStorage();

    DistanceJointStorage distanceJoints{};
};