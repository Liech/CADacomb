#include "CADacomb/Geometry/SDF/SdfToTriangulationConverter.h"

#include "CADacomb/Geometry/SDF/CpuSdfToTriangulationConverter.h"
#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"

#include <utility>

namespace CADacomb
{
    std::function<std::unique_ptr<SdfToTriangulationConverter>()> SdfToTriangulationConverter::instantiator = []() -> std::unique_ptr<SdfToTriangulationConverter>
    { return std::make_unique<CpuSdfToTriangulationConverter>(); };

    SdfToTriangulationConverter::SdfToTriangulationConverter() {}

    SdfToTriangulationConverter::~SdfToTriangulationConverter() {}

    std::unique_ptr<SdfToTriangulationConverter> SdfToTriangulationConverter::create()
    {
        return instantiator();
    }

    void SdfToTriangulationConverter::setInstantiator(std::function<std::unique_ptr<SdfToTriangulationConverter>()> callback)
    {
        instantiator = std::move(callback);
    }

    void SdfToTriangulationConverter::resetInstantiator()
    {
        instantiator = []() -> std::unique_ptr<SdfToTriangulationConverter> { return std::make_unique<CpuSdfToTriangulationConverter>(); };
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("SdfToTriangulationConverter/CreateDefaultsToCpuImplementation")
{
    CADacomb::SdfToTriangulationConverter::resetInstantiator();
    auto converter = CADacomb::SdfToTriangulationConverter::create();
    REQUIRE(converter != nullptr);

    CADacomb::Sdf sdf;
    std::string   error;
    auto          mesh = converter->convert(sdf, 16, error);

    REQUIRE(mesh != nullptr);
    CHECK(error.empty());
    CHECK(mesh->vertices.size() > 0);
    CHECK(mesh->indices.size() > 0);
}

TEST_CASE("SdfToTriangulationConverter/InstantiatorCanBeReplaced")
{
    bool invoked = false;
    CADacomb::SdfToTriangulationConverter::setInstantiator(
      [&invoked]() -> std::unique_ptr<CADacomb::SdfToTriangulationConverter>
      {
          invoked = true;
          return std::make_unique<CADacomb::CpuSdfToTriangulationConverter>();
      });

    auto converter = CADacomb::SdfToTriangulationConverter::create();
    CADacomb::SdfToTriangulationConverter::resetInstantiator();

    CHECK(invoked);
    REQUIRE(converter != nullptr);
}
#endif
