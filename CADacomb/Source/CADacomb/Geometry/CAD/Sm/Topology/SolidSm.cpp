#include "SolidSm.h"

#include "BrepTransformSm.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "ShellSm.h"
#include "SmPyError.h"
#include "TopologyIdsSm.h"
#include "ext_shared.h"
#include "measure.h"
#include <SmApiQueries.h>
#include <SmBrep.h>
#include <SmRegion.h>
#include <SmShell.h>

namespace CADacomb::CAD
{
    SolidSm::SolidSm(SmBrep* brepInput)
      : brep(brepInput, &smlibpy::delete_brep)
    {
        TopologyIdsSm::stamp(brep.get());
    }

    SolidSm::SolidSm(const std::shared_ptr<SmBrep>& brepInput)
      : brep(brepInput)
    {
        TopologyIdsSm::stamp(brep.get());
    }

    SolidSm::~SolidSm() {}

    ShapeType SolidSm::getShapeType() const
    {
        return ShapeType::Solid;
    }

    AABB3 SolidSm::getAABB() const
    {
        SmPoint3d minCorner;
        SmPoint3d maxCorner;
        SmStatus  status = SmApiBrepBoundingBox(brep.get(), TRUE, minCorner, maxCorner);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiBrepBoundingBox", __FILE__, __LINE__);
        }
        return AABB3(glm::dvec3(minCorner.x, minCorner.y, minCorner.z), glm::dvec3(maxCorner.x, maxCorner.y, maxCorner.z));
    }

    void SolidSm::transform(const glm::dmat4& transformationMatrix)
    {
        BrepTransformSm::transform(brep.get(), transformationMatrix);
    }

    void SolidSm::translate(const glm::dvec3& translationVector)
    {
        BrepTransformSm::translate(brep.get(), translationVector);
    }

    void SolidSm::rotate(const glm::dvec3& axisOrigin, const glm::dvec3& axisDirection, double angleRadians)
    {
        BrepTransformSm::rotate(brep.get(), axisOrigin, axisDirection, angleRadians);
    }

    void SolidSm::scale(const glm::dvec3& centerPoint, double scaleFactor)
    {
        BrepTransformSm::scale(brep.get(), centerPoint, scaleFactor);
    }

    std::string SolidSm::getName() const
    {
        return name;
    }

    void SolidSm::setName(const std::string& newName)
    {
        name = newName;
    }

    bool SolidSm::isManifold() const
    {
        SmBoolean manifoldFlag = FALSE;
        SmStatus  status       = SmApiBrepIsManifoldSolid(brep.get(), manifoldFlag);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiBrepIsManifoldSolid", __FILE__, __LINE__);
        }
        return manifoldFlag != FALSE;
    }

    double SolidSm::getVolume() const
    {
        smlibpy::BrepMeasure measure = smlibpy::brep_measure(brep.get(), 1e-7);
        return measure.volume;
    }

    double SolidSm::getSurfaceArea() const
    {
        smlibpy::BrepMeasure measure = smlibpy::brep_measure(brep.get(), 1e-7);
        return measure.area;
    }

    glm::dvec3 SolidSm::getCenterOfMass() const
    {
        double     area   = 0.0;
        double     volume = 0.0;
        double     mass   = 0.0;
        SmPoint3d  centroid;
        SmVector3d momentsOfInertia;
        SmVector3d productsOfInertia;
        SmStatus   status = SmApiBrepComputeMassProperties(brep.get(), 1e-2, 1.0, SmPoint3d(0.0, 0.0, 0.0), area, volume, mass, centroid, momentsOfInertia, productsOfInertia);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiBrepComputeMassProperties", __FILE__, __LINE__);
        }
        return glm::dvec3(centroid.x, centroid.y, centroid.z);
    }

    std::vector<std::unique_ptr<Shell>> SolidSm::getShells() const
    {
        std::vector<std::unique_ptr<Shell>> shells;
        SmTArray<SmRegion*>                 regions;
        brep->GetRegions(regions);
        SmRegion* infiniteRegion = brep->GetInfiniteRegion();

        for (ULONG regionIndex = 0; regionIndex < regions.GetSize(); regionIndex++)
        {
            SmRegion* region = regions[regionIndex];
            if (region == infiniteRegion)
            {
                continue;
            }
            SmTArray<SmShell*> regionShells;
            region->GetShells(regionShells);
            for (ULONG shellIndex = 0; shellIndex < regionShells.GetSize(); shellIndex++)
            {
                shells.push_back(std::make_unique<ShellSm>(brep, regionShells[shellIndex]));
            }
        }

        if (shells.empty() && infiniteRegion != nullptr)
        {
            SmTArray<SmShell*> infiniteShells;
            infiniteRegion->GetShells(infiniteShells);
            for (ULONG shellIndex = 0; shellIndex < infiniteShells.GetSize(); shellIndex++)
            {
                shells.push_back(std::make_unique<ShellSm>(brep, infiniteShells[shellIndex]));
            }
        }

        return shells;
    }

    std::vector<std::unique_ptr<Shape>> SolidSm::getChildren() const
    {
        std::vector<std::unique_ptr<Shell>> shells = getShells();
        std::vector<std::unique_ptr<Shape>> children;
        children.reserve(shells.size());
        for (size_t index = 0; index < shells.size(); index++)
        {
            children.push_back(std::move(shells[index]));
        }
        return children;
    }

    SmBrep* SolidSm::getBrep() const
    {
        return brep.get();
    }

    const std::shared_ptr<SmBrep>& SolidSm::getSharedBrep() const
    {
        return brep;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Face.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Shell.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Vertex.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"
#include <SmApiPrimitives.h>
#include <catch2/catch_test_macros.hpp>
#include <set>

TEST_CASE("SolidSm/ConstructorStampsStableIdsOnWholeBrep")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    CADacomb::CAD::SolidSm solid(brep);

    std::set<long> allIds;
    std::vector<std::unique_ptr<CADacomb::CAD::Shell>> shells = solid.getShells();
    REQUIRE(shells.size() == 1);

    for (const std::unique_ptr<CADacomb::CAD::Shell>& shell : shells)
    {
        std::vector<std::unique_ptr<CADacomb::CAD::Face>> faces = shell->getFaces();
        for (const std::unique_ptr<CADacomb::CAD::Face>& face : faces)
        {
            REQUIRE(face->getStableId() != 0);
            allIds.insert(face->getStableId());

            for (const std::unique_ptr<CADacomb::CAD::Wire>& wire : face->getWires())
            {
                for (const std::unique_ptr<CADacomb::CAD::Edge>& edge : wire->getEdges())
                {
                    REQUIRE(edge->getStableId() != 0);
                    allIds.insert(edge->getStableId());

                    std::unique_ptr<CADacomb::CAD::Vertex> start = edge->getStart();
                    std::unique_ptr<CADacomb::CAD::Vertex> end   = edge->getEnd();
                    REQUIRE(start->getStableId() != 0);
                    REQUIRE(end->getStableId() != 0);
                    allIds.insert(start->getStableId());
                    allIds.insert(end->getStableId());
                }
            }
        }
    }

    REQUIRE(allIds.size() == 26);
}
#endif
