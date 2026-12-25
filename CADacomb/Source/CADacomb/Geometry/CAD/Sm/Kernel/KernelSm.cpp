#include "KernelSm.h"

#include "SmPyError.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Face.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Shell.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Solid.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Vertex.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"

namespace CADacomb::CAD
{
    KernelSm::KernelSm()
    {
        install_sm_error_callback();
    }

    KernelSm::~KernelSm() {}

    const CurveBuilder& KernelSm::getCurveBuilder() const
    {
        return curveBuilder;
    }

    const ShapeBuilder& KernelSm::getShapeBuilder() const
    {
        return shapeBuilder;
    }

    const ShapeOperations& KernelSm::getOperations() const
    {
        return operations;
    }

    const Tessellator& KernelSm::getTessellator() const
    {
        return tessellator;
    }

    const StepIO& KernelSm::getStepIO() const
    {
        return stepIO;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <sstream>

TEST_CASE("KernelSm/CreateBoxWithHoleAndTessellate")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.getShapeBuilder().createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.getShapeBuilder().createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> result   = kernel.getOperations().booleanDifference(*box, *cylinder);

    REQUIRE(result != nullptr);
    REQUIRE(result->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& resultSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*result);
    REQUIRE(resultSolid.isManifold());

    CADacomb::AABB3 bounds = resultSolid.getAABB();
    REQUIRE(bounds.getMin().x == Catch::Approx(-30.0));
    REQUIRE(bounds.getMin().y == Catch::Approx(-20.0));
    REQUIRE(bounds.getMin().z == Catch::Approx(-10.0));
    REQUIRE(bounds.getMax().x == Catch::Approx(30.0));
    REQUIRE(bounds.getMax().y == Catch::Approx(20.0));
    REQUIRE(bounds.getMax().z == Catch::Approx(10.0));

    double expectedVolume = (60.0 * 40.0 * 20.0) - (3.14159265358979323846 * 10.0 * 10.0 * 20.0);
    REQUIRE(resultSolid.getVolume() == Catch::Approx(expectedVolume).epsilon(1e-3));
    REQUIRE(resultSolid.getSurfaceArea() > 0.0);

    CADacomb::CAD::TessellationOptions options;
    options.setChordHeightTolerance(0.05);
    options.setSurfaceAngleToleranceDeg(15.0);

    std::unique_ptr<CADacomb::Triangulation> mesh = kernel.getTessellator().tessellate(*result, options);
    REQUIRE(mesh != nullptr);
    REQUIRE(!mesh->vertices.empty());
    REQUIRE(!mesh->indices.empty());
    REQUIRE(mesh->indices.size() % 3 == 0);
}

TEST_CASE("KernelSm/SubshapeHierarchyTraversal")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.getShapeBuilder().createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.getShapeBuilder().createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> result   = kernel.getOperations().booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid& resultSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*result);

    std::vector<std::unique_ptr<CADacomb::CAD::Shell>> shells = resultSolid.getShells();
    REQUIRE(shells.size() == 1);
    REQUIRE(shells[0]->getShapeType() == CADacomb::CAD::ShapeType::Shell);
    REQUIRE(shells[0]->isClosed());

    std::vector<std::unique_ptr<CADacomb::CAD::Face>> faces = shells[0]->getFaces();
    REQUIRE(faces.size() >= 7);

    double totalFaceArea  = 0.0;
    size_t planeCount     = 0;
    size_t cylinderCount  = 0;
    size_t innerWireCount = 0;

    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        const CADacomb::CAD::Face& face = *faces[faceIndex];
        REQUIRE(face.getShapeType() == CADacomb::CAD::ShapeType::Face);
        totalFaceArea += face.getSurfaceArea();

        if (face.getSurfaceType() == CADacomb::CAD::SurfaceType::Plane)
        {
            planeCount++;
        }
        else if (face.getSurfaceType() == CADacomb::CAD::SurfaceType::Cylinder)
        {
            cylinderCount++;
        }

        std::vector<std::unique_ptr<CADacomb::CAD::Wire>> wires = face.getWires();
        REQUIRE(!wires.empty());
        REQUIRE(wires[0]->getShapeType() == CADacomb::CAD::ShapeType::Wire);
        REQUIRE(wires[0]->isOuterWire());
        REQUIRE(wires[0]->isClosed());

        for (size_t wireIndex = 0; wireIndex < wires.size(); wireIndex++)
        {
            if (!wires[wireIndex]->isOuterWire())
            {
                innerWireCount++;
            }

            std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = wires[wireIndex]->getEdges();
            REQUIRE(!edges.empty());

            for (size_t edgeIndex = 0; edgeIndex < edges.size(); edgeIndex++)
            {
                const CADacomb::CAD::Edge& edge = *edges[edgeIndex];
                REQUIRE(edge.getShapeType() == CADacomb::CAD::ShapeType::Edge);
                REQUIRE((edge.getCurveType() == CADacomb::CAD::CurveType::Line || edge.getCurveType() == CADacomb::CAD::CurveType::Circle));

                std::unique_ptr<CADacomb::CAD::Vertex> startVertex = edge.getStart();
                std::unique_ptr<CADacomb::CAD::Vertex> endVertex   = edge.getEnd();
                REQUIRE(startVertex != nullptr);
                REQUIRE(endVertex != nullptr);
                REQUIRE(startVertex->getShapeType() == CADacomb::CAD::ShapeType::Vertex);
                REQUIRE(endVertex->getShapeType() == CADacomb::CAD::ShapeType::Vertex);
            }
        }
    }

    REQUIRE(planeCount == 6);
    REQUIRE(cylinderCount >= 1);
    REQUIRE(innerWireCount == 2);
    REQUIRE(totalFaceArea == Catch::Approx(resultSolid.getSurfaceArea()).epsilon(1e-3));
}

TEST_CASE("KernelSm/StepExportAndImportRoundTrip")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.getShapeBuilder().createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.getShapeBuilder().createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> original = kernel.getOperations().booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid& originalSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*original);
    double                      originalVol   = originalSolid.getVolume();
    double                      originalArea  = originalSolid.getSurfaceArea();

    std::string tempStepPath = (std::filesystem::temp_directory_path() / "cadacomb_roundtrip_test.step").string();
    kernel.getStepIO().saveStepFile(*original, tempStepPath, "BoxWithHole");

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> loadedShapes = kernel.getStepIO().loadStepFile(tempStepPath);
    std::filesystem::remove(tempStepPath);

    REQUIRE(loadedShapes.size() == 1);
    REQUIRE(loadedShapes[0] != nullptr);
    REQUIRE(loadedShapes[0]->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& loadedSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*loadedShapes[0]);
    REQUIRE(loadedSolid.getName() == "BoxWithHole");
    REQUIRE(loadedSolid.isManifold());
    REQUIRE(loadedSolid.getVolume() == Catch::Approx(originalVol).epsilon(1e-3));
    REQUIRE(loadedSolid.getSurfaceArea() == Catch::Approx(originalArea).epsilon(1e-3));

    CADacomb::AABB3 bounds = loadedSolid.getAABB();
    REQUIRE(bounds.getMin().x == Catch::Approx(-30.0).margin(1e-3));
    REQUIRE(bounds.getMin().y == Catch::Approx(-20.0).margin(1e-3));
    REQUIRE(bounds.getMin().z == Catch::Approx(-10.0).margin(1e-3));
    REQUIRE(bounds.getMax().x == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(bounds.getMax().y == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(bounds.getMax().z == Catch::Approx(10.0).margin(1e-3));

    CADacomb::CAD::TessellationOptions options;
    options.setChordHeightTolerance(0.05);
    options.setSurfaceAngleToleranceDeg(15.0);

    std::unique_ptr<CADacomb::Triangulation> mesh = kernel.getTessellator().tessellate(*loadedShapes[0], options);
    REQUIRE(mesh != nullptr);
    REQUIRE(!mesh->vertices.empty());
    REQUIRE(!mesh->indices.empty());
}

TEST_CASE("KernelSm/ShapeTransformations")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box = kernel.getShapeBuilder().createBox(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(10.0, 20.0, 30.0));
    REQUIRE(box != nullptr);

    glm::dvec3 initialCenter = box->getCenterOfMass();
    REQUIRE(initialCenter.x == Catch::Approx(5.0).margin(1e-3));
    REQUIRE(initialCenter.y == Catch::Approx(10.0).margin(1e-3));
    REQUIRE(initialCenter.z == Catch::Approx(15.0).margin(1e-3));

    box->translate(glm::dvec3(10.0, 20.0, 30.0));
    glm::dvec3 translatedCenter = box->getCenterOfMass();
    REQUIRE(translatedCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(translatedCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(translatedCenter.z == Catch::Approx(45.0).margin(1e-3));

    CADacomb::AABB3 translatedBounds = box->getAABB();
    REQUIRE(translatedBounds.getMin().x == Catch::Approx(10.0).margin(1e-3));
    REQUIRE(translatedBounds.getMin().y == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(translatedBounds.getMin().z == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().x == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().y == Catch::Approx(40.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().z == Catch::Approx(60.0).margin(1e-3));

    double originalVolume = box->getVolume();
    box->scale(translatedCenter, 2.0);
    REQUIRE(box->getVolume() == Catch::Approx(originalVolume * 8.0).epsilon(1e-3));

    glm::dvec3 scaledCenter = box->getCenterOfMass();
    REQUIRE(scaledCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(scaledCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(scaledCenter.z == Catch::Approx(45.0).margin(1e-3));

    box->rotate(scaledCenter, glm::dvec3(0.0, 0.0, 1.0), glm::radians(90.0));
    glm::dvec3 rotatedCenter = box->getCenterOfMass();
    REQUIRE(rotatedCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(rotatedCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(rotatedCenter.z == Catch::Approx(45.0).margin(1e-3));
}

TEST_CASE("KernelSm/GeometricEvaluations")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.getShapeBuilder().createCylinder(glm::dvec3(0.0, 0.0, 0.0), 5.0, 20.0);
    REQUIRE(cylinder != nullptr);

    std::vector<std::unique_ptr<CADacomb::CAD::Shell>> shells = cylinder->getShells();
    REQUIRE(!shells.empty());

    std::vector<std::unique_ptr<CADacomb::CAD::Face>> faces = shells[0]->getFaces();
    REQUIRE(!faces.empty());

    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        const CADacomb::CAD::Face&        face     = *faces[faceIndex];
        std::pair<glm::dvec2, glm::dvec2> uvBounds = face.getUVBounds();
        REQUIRE(uvBounds.first.x <= uvBounds.second.x);
        REQUIRE(uvBounds.first.y <= uvBounds.second.y);

        double midU = 0.5 * (uvBounds.first.x + uvBounds.second.x);
        double midV = 0.5 * (uvBounds.first.y + uvBounds.second.y);

        glm::dvec3      surfacePoint = face.evaluatePoint(midU, midV);
        CADacomb::AABB3 solidBounds  = cylinder->getAABB();
        REQUIRE(solidBounds.contains(surfacePoint));

        glm::dvec3 normal = face.evaluateNormal(midU, midV);
        REQUIRE(glm::length(normal) == Catch::Approx(1.0).margin(1e-3));

        std::pair<glm::dvec3, glm::dvec3> tangents = face.evaluateTangents(midU, midV);
        REQUIRE(glm::length(tangents.first) > 0.0);
        REQUIRE(glm::length(tangents.second) > 0.0);

        std::vector<std::unique_ptr<CADacomb::CAD::Wire>> wires = face.getWires();
        for (size_t wireIndex = 0; wireIndex < wires.size(); wireIndex++)
        {
            std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = wires[wireIndex]->getEdges();
            for (size_t edgeIndex = 0; edgeIndex < edges.size(); edgeIndex++)
            {
                const CADacomb::CAD::Edge& edge = *edges[edgeIndex];
                REQUIRE(edge.getLength() > 0.0);

                std::pair<double, double> range = edge.getParameterRange();
                REQUIRE(range.first < range.second);

                glm::dvec3 startPoint = edge.evaluatePoint(range.first);
                glm::dvec3 endPoint   = edge.evaluatePoint(range.second);
                REQUIRE(edge.getStart() != nullptr);
                REQUIRE(edge.getEnd() != nullptr);

                double     midParam = 0.5 * (range.first + range.second);
                glm::dvec3 tangent  = edge.evaluateTangent(midParam);
                REQUIRE(glm::length(tangent) == Catch::Approx(1.0).margin(1e-3));
            }
        }
    }
}

TEST_CASE("KernelSm/PlanarFaceMergeAndStitch")
{
    CADacomb::CAD::KernelSm kernel;

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> faces;
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                                              glm::dvec3(0.0, 0.0, -1.0),
                                                              {
                                                                { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(1.0, 1.0, 0.0), glm::dvec3(1.0, 0.0, 0.0) }
    }));
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(0.0, 0.0, 1.0),
                                                              glm::dvec3(0.0, 0.0, 1.0),
                                                              {
                                                                { glm::dvec3(0.0, 0.0, 1.0), glm::dvec3(1.0, 0.0, 1.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(0.0, 1.0, 1.0) }
    }));
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                                              glm::dvec3(0.0, -1.0, 0.0),
                                                              {
                                                                { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(1.0, 0.0, 1.0), glm::dvec3(0.0, 0.0, 1.0) }
    }));
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(0.0, 1.0, 0.0),
                                                              glm::dvec3(0.0, 1.0, 0.0),
                                                              {
                                                                { glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(0.0, 1.0, 1.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(1.0, 1.0, 0.0) }
    }));
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                                              glm::dvec3(-1.0, 0.0, 0.0),
                                                              {
                                                                { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), glm::dvec3(0.0, 1.0, 1.0), glm::dvec3(0.0, 1.0, 0.0) }
    }));
    faces.push_back(kernel.getShapeBuilder().createPlanarFace(glm::dvec3(1.0, 0.0, 0.0),
                                                              glm::dvec3(1.0, 0.0, 0.0),
                                                              {
                                                                { glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(1.0, 1.0, 0.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(1.0, 0.0, 1.0) }
    }));

    std::vector<const CADacomb::CAD::Shape*> facePtrs;
    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        facePtrs.push_back(faces[faceIndex].get());
    }

    std::unique_ptr<CADacomb::CAD::Shape> merged   = kernel.getOperations().mergeShapes(facePtrs);
    std::unique_ptr<CADacomb::CAD::Shape> stitched = kernel.getOperations().stitch(*merged, 1e-4, true);
    kernel.getOperations().unifyNormals(*stitched);

    CADacomb::CAD::TessellationOptions       tessOptions;
    std::unique_ptr<CADacomb::Triangulation> tri = kernel.getTessellator().tessellate(*stitched, tessOptions);
    REQUIRE(tri != nullptr);
    REQUIRE(tri->indices.size() >= 36);
}

TEST_CASE("KernelSm/StepStreamRoundTrip")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.getShapeBuilder().createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.getShapeBuilder().createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> original = kernel.getOperations().booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid& originalSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*original);
    double                      originalVol   = originalSolid.getVolume();

    std::stringstream stepStream(std::ios::in | std::ios::out | std::ios::binary);
    kernel.getStepIO().saveStepStream(*original, stepStream, "StreamBoxWithHole");
    REQUIRE_FALSE(stepStream.str().empty());

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> loadedShapes = kernel.getStepIO().loadStepStream(stepStream);
    REQUIRE(loadedShapes.size() == 1);
    REQUIRE(loadedShapes[0] != nullptr);
    REQUIRE(loadedShapes[0]->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& loadedSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*loadedShapes[0]);
    CHECK(loadedSolid.getName() == "StreamBoxWithHole");
    CHECK(loadedSolid.isManifold());
    CHECK(loadedSolid.getVolume() == Catch::Approx(originalVol).epsilon(1e-3));

    CADacomb::AABB3 bounds = loadedSolid.getAABB();
    CHECK(bounds.getMin().x == Catch::Approx(-30.0).margin(1e-3));
    CHECK(bounds.getMin().y == Catch::Approx(-20.0).margin(1e-3));
    CHECK(bounds.getMin().z == Catch::Approx(-10.0).margin(1e-3));
    CHECK(bounds.getMax().x == Catch::Approx(30.0).margin(1e-3));
    CHECK(bounds.getMax().y == Catch::Approx(20.0).margin(1e-3));
    CHECK(bounds.getMax().z == Catch::Approx(10.0).margin(1e-3));
}
#endif
