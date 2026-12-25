#include "TessellatorSm.h"

#include "CADacomb/Geometry/CAD/Sm/Topology/SolidSm.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "SmPyError.h"
#include "ext_shared.h"
#include "tessellate.h"
#include <SmPoly.h>
#include <unordered_map>

namespace CADacomb::CAD
{
    TessellatorSm::TessellatorSm() {}

    TessellatorSm::~TessellatorSm() {}

    std::unique_ptr<Triangulation> TessellatorSm::tessellate(const Shape& shape, const TessellationOptions& options) const
    {
        std::vector<size_t> unusedFaceIndices;
        return tessellateWithFaceIndices(shape, options, unusedFaceIndices);
    }

    std::unique_ptr<Triangulation> TessellatorSm::tessellateWithFaceIndices(const Shape& shape, const TessellationOptions& options, std::vector<size_t>& outTriangleFaceIndices) const
    {
        outTriangleFaceIndices.clear();

        const SolidSm&             solid = dynamic_cast<const SolidSm&>(shape);
        smlibpy::TessellateOptions smOptions;
        smOptions.chord_height_tolerance      = options.getChordHeightTolerance();
        smOptions.surface_angle_tolerance_deg = options.getSurfaceAngleToleranceDeg();

        smlibpy::Tessellation tessellation = smlibpy::tessellate(solid.getBrep(), smOptions);
        if (tessellation.status != SM_SUCCESS)
        {
            SmPyRaise(tessellation.status, "smlibpy::tessellate", __FILE__, __LINE__);
        }

        std::vector<int32_t> polyFaceIds = smlibpy::poly_face_indices(tessellation.mesh, solid.getBrep());

        std::unique_ptr<Triangulation> result = std::make_unique<Triangulation>();

        SmTArray<SmPolyVertex*> polyVertices;
        SmTArray<SmPolyFace*>   polyFaces;
        tessellation.mesh->GetPolyVertices(polyVertices);
        tessellation.mesh->GetPolyFaces(polyFaces);

        std::unordered_map<SmPolyVertex*, size_t> vertexIndexMap;
        vertexIndexMap.reserve(polyVertices.GetSize());
        result->vertices.reserve(polyVertices.GetSize());

        for (ULONG vertexIndex = 0; vertexIndex < polyVertices.GetSize(); vertexIndex++)
        {
            SmPolyVertex*    polyVertex = polyVertices[vertexIndex];
            const SmPoint3d& point      = polyVertex->GetPoint();
            vertexIndexMap[polyVertex]  = vertexIndex;
            result->vertices.push_back(glm::dvec3(point.x, point.y, point.z));
        }

        size_t validPolyIndex = 0;
        for (ULONG faceIndex = 0; faceIndex < polyFaces.GetSize(); faceIndex++)
        {
            SmPolyLoop* outerLoop = polyFaces[faceIndex]->GetOuterPolyLoop();
            if (outerLoop == nullptr)
            {
                continue;
            }
            SmTArray<SmPolyEdge*> loopEdges;
            outerLoop->GetPolyEdges(loopEdges);
            if (loopEdges.GetSize() < 3)
            {
                continue;
            }

            size_t brepFaceId = 0;
            if (validPolyIndex < polyFaceIds.size() && polyFaceIds[validPolyIndex] >= 0)
            {
                brepFaceId = static_cast<size_t>(polyFaceIds[validPolyIndex]);
            }
            validPolyIndex++;

            size_t firstVertexIndex = vertexIndexMap[loopEdges[0]->GetStartPolyVertex()];
            for (ULONG edgeIndex = 1; edgeIndex + 1 < loopEdges.GetSize(); edgeIndex++)
            {
                size_t secondVertexIndex = vertexIndexMap[loopEdges[edgeIndex]->GetStartPolyVertex()];
                size_t thirdVertexIndex  = vertexIndexMap[loopEdges[edgeIndex + 1]->GetStartPolyVertex()];
                result->indices.push_back(firstVertexIndex);
                result->indices.push_back(secondVertexIndex);
                result->indices.push_back(thirdVertexIndex);
                outTriangleFaceIndices.push_back(brepFaceId);
            }
        }

        smlibpy::delete_polybrep(tessellation.mesh);
        return result;
    }
}
