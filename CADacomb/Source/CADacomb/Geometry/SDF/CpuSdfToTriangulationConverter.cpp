#include "CADacomb/Geometry/SDF/CpuSdfToTriangulationConverter.h"

#include "CADacomb/Core/Util/ProgressBar.h"
#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "CADacomb/Math/Formula/Formula.h"
#include "CADacomb/Geometry/Volume/Flat/SurfaceNets.h"
#include "CADacomb/Math/Formula/FormulaLuaEvaluator.h"

#include <algorithm>
#include <cmath>
#include <vector>

#if defined(_OPENMP)
#include <omp.h>
#endif

namespace CADacomb
{
    CpuSdfToTriangulationConverter::CpuSdfToTriangulationConverter() {}

    CpuSdfToTriangulationConverter::~CpuSdfToTriangulationConverter() {}

    std::unique_ptr<Triangulation> CpuSdfToTriangulationConverter::convert(const Sdf& sdf, uint32_t resolution, std::string& outError)
    {
        outError.clear();
        if (resolution < 2)
        {
            outError = "Resolution must be at least 2.";
            return nullptr;
        }

        int threadCount = 1;
#if defined(_OPENMP)
        threadCount = std::max(1, omp_get_max_threads());
#endif

        Formula                          standaloneFormula = sdf.toStandaloneFormula();
        std::vector<FormulaLuaEvaluator> evaluators(static_cast<size_t>(threadCount));
        for (size_t i = 0; i < evaluators.size(); i++)
        {
            if (!evaluators[i].compile(standaloneFormula, outError))
            {
                return nullptr;
            }
        }

        const uint64_t   gridDim   = static_cast<uint64_t>(resolution) + 1;
        const glm::dvec3 origin    = sdf.getAABB().getMin();
        const glm::dvec3 voxelSize = sdf.getAABB().getSize() / static_cast<double>(resolution);

        std::vector<double> field(static_cast<size_t>(gridDim * gridDim * gridDim), 1.0);

        constexpr uint64_t blockSize      = 4;
        const uint64_t     blocksPerAxis  = (gridDim + blockSize - 1) / blockSize;
        const double       halfBlockDiag  = 0.5 * glm::length(voxelSize * static_cast<double>(blockSize));
        const double       pruneThreshold = 4.0 * halfBlockDiag;

        {
            ProgressBar evalBar(static_cast<size_t>(blocksPerAxis), "Evaluating SDF grid");

#if defined(_OPENMP)
#pragma omp parallel for schedule(dynamic)
#endif
            for (int64_t bz = 0; bz < static_cast<int64_t>(blocksPerAxis); bz++)
            {
                if (evalBar.isCanceled())
                {
                    continue;
                }

                size_t tid = 0;
#if defined(_OPENMP)
                tid = static_cast<size_t>(omp_get_thread_num());
#endif

                const uint64_t zStart = static_cast<uint64_t>(bz) * blockSize;
                const uint64_t zEnd   = std::min(zStart + blockSize, gridDim);
                const double   cz     = origin.z + 0.5 * static_cast<double>(zStart + zEnd - 1) * voxelSize.z;

                for (uint64_t by = 0; by < blocksPerAxis; by++)
                {
                    if (evalBar.isCanceled())
                    {
                        break;
                    }

                    const uint64_t yStart = by * blockSize;
                    const uint64_t yEnd   = std::min(yStart + blockSize, gridDim);
                    const double   cy     = origin.y + 0.5 * static_cast<double>(yStart + yEnd - 1) * voxelSize.y;

                    for (uint64_t bx = 0; bx < blocksPerAxis; bx++)
                    {
                        const uint64_t xStart = bx * blockSize;
                        const uint64_t xEnd   = std::min(xStart + blockSize, gridDim);
                        const double   cx     = origin.x + 0.5 * static_cast<double>(xStart + xEnd - 1) * voxelSize.x;

                        double centerDist = evaluators[tid].evaluateSingle3D(cx, cy, cz);
                        if (std::abs(centerDist) > pruneThreshold)
                        {
                            for (uint64_t z = zStart; z < zEnd; z++)
                            {
                                for (uint64_t y = yStart; y < yEnd; y++)
                                {
                                    size_t rowOffset = static_cast<size_t>((z * gridDim + y) * gridDim + xStart);
                                    for (uint64_t x = 0; x < (xEnd - xStart); x++)
                                    {
                                        field[rowOffset + x] = centerDist;
                                    }
                                }
                            }
                            continue;
                        }

                        const size_t rowCount = static_cast<size_t>(xEnd - xStart);
                        const double x0       = origin.x + static_cast<double>(xStart) * voxelSize.x;
                        for (uint64_t z = zStart; z < zEnd; z++)
                        {
                            const double pz = origin.z + static_cast<double>(z) * voxelSize.z;
                            for (uint64_t y = yStart; y < yEnd; y++)
                            {
                                const double py        = origin.y + static_cast<double>(y) * voxelSize.y;
                                size_t       rowOffset = static_cast<size_t>((z * gridDim + y) * gridDim + xStart);
                                evaluators[tid].evaluateRow3D(x0, voxelSize.x, py, pz, rowCount, &field[rowOffset]);
                            }
                        }
                    }
                }

                evalBar.addProgress(1);
            }

            if (evalBar.isCanceled())
            {
                outError = "Canceled";
                return nullptr;
            }
        }

        ProgressBar meshBar(1, "Extracting surface mesh");
        auto        result = SurfaceNets::triangulate(field, origin, voxelSize, glm::u64vec3(gridDim, gridDim, gridDim), 0.0);
        meshBar.addProgress(1);
        return result;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("CpuSdfToTriangulationConverter/ConvertsSphereSdfToMesh")
{
    CADacomb::Sdf                            sdf;
    std::string                              error;
    CADacomb::CpuSdfToTriangulationConverter converter;
    auto                                     mesh = converter.convert(sdf, 16, error);

    REQUIRE(mesh != nullptr);
    CHECK(error.empty());
    CHECK(mesh->vertices.size() > 0);
    CHECK(mesh->indices.size() > 0);
}
#endif
