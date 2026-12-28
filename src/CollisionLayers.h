//*****************************************************************************
// CollisionLayers.h
//*****************************************************************************
#pragma once

#include <string>
#include <cstdint>
#include <array>

constexpr uint32_t MAX_COLLISION_LAYERS = 10;

//===================================================================
// Collision Layer
//===================================================================
struct CollisionLayer
{
    std::string name;
    bool enabled = true;
};

//===================================================================
// Collision Layers
//===================================================================
struct CollisionLayers
{
    std::array<CollisionLayer, MAX_COLLISION_LAYERS> layers{};

    std::array<std::array<bool, MAX_COLLISION_LAYERS>, MAX_COLLISION_LAYERS> collisionMatrix{};

    bool CanCollide(uint32_t layerA, uint32_t layerB) const;
    void SetCollision(uint32_t layerA, uint32_t layerB, bool enabled);
};