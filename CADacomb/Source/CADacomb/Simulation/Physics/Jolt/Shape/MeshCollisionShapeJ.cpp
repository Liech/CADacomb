#include "CADacomb/Simulation/Physics/Jolt/Shape/MeshCollisionShapeJ.h"

#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "CADacomb/Simulation/Physics/Jolt/RigidBodyJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.h"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <algorithm>
#include <vector>

namespace CADacomb::Physics
{
    MeshCollisionShapeJ::MeshCollisionShapeJ(const Triangulation& triangulation, bool isStatic, const glm::dmat4& localTransform, double friction, double restitution)
      : CollisionShapeJ(localTransform, friction, restitution)
    {
        glm::dvec3 subPos;
        glm::dquat subRot;
        glm::dmat4 subScale;
        RigidBodyJ::decomposeTransformation(localTransform, subPos, subRot, subScale);

        JPH::RefConst<JPH::PhysicsMaterial> material  = new PhysicsMaterialJ(static_cast<float>(friction), static_cast<float>(restitution));
        JPH::RefConst<JPH::Shape>           meshShape = buildMeshShape(triangulation, subScale, isStatic, material.GetPtr());
        setBuiltShape(meshShape, subPos, subRot);
    }

    MeshCollisionShapeJ::~MeshCollisionShapeJ() {}

    JPH::RefConst<JPH::Shape> MeshCollisionShapeJ::buildMeshShape(const Triangulation& triangulation, const glm::dmat4& localScale, bool isStatic, const JPH::PhysicsMaterial* material)
    {
        std::vector<glm::vec3> scaledVertices;
        scaledVertices.reserve(triangulation.vertices.size());
        glm::vec3 minCorner(1e30f);
        glm::vec3 maxCorner(-1e30f);

        for (const auto& v : triangulation.vertices)
        {
            glm::dvec3 sv = glm::dvec3(localScale * glm::dvec4(v, 1.0));
            glm::vec3  fv(static_cast<float>(sv.x), static_cast<float>(sv.y), static_cast<float>(sv.z));
            scaledVertices.push_back(fv);
            minCorner = glm::min(minCorner, fv);
            maxCorner = glm::max(maxCorner, fv);
        }

        if (isStatic && triangulation.indices.size() >= 3)
        {
            JPH::TriangleList triangles;
            triangles.reserve(triangulation.indices.size() / 3);
            for (size_t i = 0; i + 2 < triangulation.indices.size(); i += 3)
            {
                size_t i0 = triangulation.indices[i];
                size_t i1 = triangulation.indices[i + 1];
                size_t i2 = triangulation.indices[i + 2];
                if (i0 < scaledVertices.size() && i1 < scaledVertices.size() && i2 < scaledVertices.size())
                {
                    const glm::vec3& v0 = scaledVertices[i0];
                    const glm::vec3& v1 = scaledVertices[i1];
                    const glm::vec3& v2 = scaledVertices[i2];
                    triangles.push_back(JPH::Triangle(JPH::Float3(v0.x, v0.y, v0.z), JPH::Float3(v1.x, v1.y, v1.z), JPH::Float3(v2.x, v2.y, v2.z)));
                }
            }
            if (!triangles.empty())
            {
                JPH::PhysicsMaterialList materials;
                if (material != nullptr)
                {
                    materials.push_back(material);
                }
                JPH::MeshShapeSettings          meshSettings(triangles, materials);
                JPH::ShapeSettings::ShapeResult meshResult = meshSettings.Create();
                if (meshResult.IsValid())
                {
                    return meshResult.Get();
                }
            }
        }

        if (!scaledVertices.empty())
        {
            JPH::Array<JPH::Vec3> hullPoints;
            hullPoints.reserve(scaledVertices.size());
            for (const auto& fv : scaledVertices)
            {
                hullPoints.push_back(JPH::Vec3(fv.x, fv.y, fv.z));
            }
            JPH::ConvexHullShapeSettings    hullSettings(hullPoints, JPH::cDefaultConvexRadius, material);
            JPH::ShapeSettings::ShapeResult hullResult = hullSettings.Create();
            if (hullResult.IsValid())
            {
                return hullResult.Get();
            }

            glm::vec3                 halfExtents = glm::max((maxCorner - minCorner) * 0.5f, glm::vec3(0.05f));
            glm::vec3                 center      = (minCorner + maxCorner) * 0.5f;
            float                     convexRad   = std::min({ JPH::cDefaultConvexRadius, halfExtents.x * 0.5f, halfExtents.y * 0.5f, halfExtents.z * 0.5f });
            JPH::RefConst<JPH::Shape> box         = new JPH::BoxShape(JPH::Vec3(halfExtents.x, halfExtents.y, halfExtents.z), convexRad, material);
            if (glm::length(center) > 1e-5f)
            {
                JPH::RotatedTranslatedShapeSettings rtSettings(JPH::Vec3(center.x, center.y, center.z), JPH::Quat::sIdentity(), box);
                JPH::ShapeSettings::ShapeResult     rtResult = rtSettings.Create();
                if (rtResult.IsValid())
                {
                    return rtResult.Get();
                }
            }
            return box;
        }

        return new JPH::BoxShape(JPH::Vec3(0.5f, 0.5f, 0.5f), JPH::cDefaultConvexRadius, material);
    }
}
