#pragma once

#include <vector>

#include "PxPhysicsAPI.h"

#include "NvCloth/Factory.h"
#include "NvCloth/Cloth.h"
#include "NvCloth/Fabric.h"

#include "NvClothExt/ClothFabricCooker.h"

class Cloth
{
public:

    Cloth(
        const std::vector<physx::PxVec3>& points,
        const std::vector<uint32_t>& triangles,
        const std::vector<float>& invMasses
    );

    ~Cloth();

    nv::cloth::Cloth* Get() const;

    uint32_t GetNumParticles() const;

    physx::PxVec4* GetCurrentParticles() const;

    std::vector<uint32_t> GetMeshIndices() const;

    void SetWindVelocity(const physx::PxVec3& wind);

    void SetDamping(const physx::PxVec3& damping);

    void SetDragCoefficient(float coefficient);

    void SetLiftCoefficient(float coefficient);

private:

    nv::cloth::Fabric* fabric = nullptr;

    nv::cloth::Cloth* cloth = nullptr;

    std::vector<uint32_t> indices;
};