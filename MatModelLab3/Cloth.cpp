#include "Cloth.h"
#include "PhysicsEngine.h"

extern PhysicsEngine* physicsEngine;

Cloth::Cloth(
    const std::vector<physx::PxVec3>& points,
    const std::vector<uint32_t>& triangles,
    const std::vector<float>& invMasses
)
{
    nv::cloth::Factory* factory =
        physicsEngine->GetClothFactory();

    nv::cloth::ClothMeshDesc meshDesc;

    meshDesc.setToDefault();

    meshDesc.points.data = points.data();
    meshDesc.points.count = points.size();
    meshDesc.points.stride = sizeof(physx::PxVec3);

    meshDesc.triangles.data = triangles.data();
    meshDesc.triangles.count = triangles.size() / 3;
    meshDesc.triangles.stride = sizeof(uint32_t) * 3;

    meshDesc.invMasses.data = invMasses.data();
    meshDesc.invMasses.count = invMasses.size();
    meshDesc.invMasses.stride = sizeof(float);

    fabric =
        NvClothCookFabricFromMesh(
            factory,
            meshDesc,
            physicsEngine->GetScene()->getGravity()
        );

    std::vector<physx::PxVec4> particles(points.size());

    for (size_t i = 0; i < points.size(); i++)
    {
        particles[i] =
            physx::PxVec4(
                points[i].x,
                points[i].y,
                points[i].z,
                invMasses[i]
            );
    }

    nv::cloth::Range<physx::PxVec4> particleRange(
        particles.data(),
        particles.data() + particles.size()
    );

    cloth =
        factory->createCloth(
            particleRange,
            *fabric
        );

    cloth->setGravity(
        physicsEngine->GetScene()->getGravity()
    );

    indices = triangles;
}

Cloth::~Cloth()
{
    if (cloth)
    {
        NV_CLOTH_DELETE(cloth);
        cloth = nullptr;
    }

    if (fabric)
    {
        fabric->decRefCount();
        fabric = nullptr;
    }
}

nv::cloth::Cloth* Cloth::Get() const
{
    return cloth;
}

uint32_t Cloth::GetNumParticles() const
{
    return cloth->getNumParticles();
}

physx::PxVec4* Cloth::GetCurrentParticles() const
{
    return &cloth->getCurrentParticles()[0];
}

std::vector<uint32_t> Cloth::GetMeshIndices() const
{
    return indices;
}

void Cloth::SetWindVelocity(const physx::PxVec3& wind)
{
    cloth->setWindVelocity(wind);
}

void Cloth::SetDamping(const physx::PxVec3& damping)
{
    cloth->setDamping(damping);
}

void Cloth::SetDragCoefficient(float coefficient)
{
    cloth->setDragCoefficient(coefficient);
}

void Cloth::SetLiftCoefficient(float coefficient)
{
    cloth->setLiftCoefficient(coefficient);
}