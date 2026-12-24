#include "CADacomb/Geometry/SDF/SdfToSVOConverter.h"

#include "CADacomb/Geometry/SDF/CpuSdfToSVOConverter.h"
#include "CADacomb/Geometry/SDF/Sdf.h"

#include <utility>

namespace CADacomb
{
    std::function<std::unique_ptr<SdfToSVOConverter>()> SdfToSVOConverter::instantiator = []() -> std::unique_ptr<SdfToSVOConverter> { return std::make_unique<CpuSdfToSVOConverter>(); };

    SdfToSVOConverter::SdfToSVOConverter() {}

    SdfToSVOConverter::~SdfToSVOConverter() {}

    std::unique_ptr<SdfToSVOConverter> SdfToSVOConverter::create()
    {
        return instantiator();
    }

    void SdfToSVOConverter::setInstantiator(std::function<std::unique_ptr<SdfToSVOConverter>()> callback)
    {
        instantiator = std::move(callback);
    }

    void SdfToSVOConverter::resetInstantiator()
    {
        instantiator = []() -> std::unique_ptr<SdfToSVOConverter> { return std::make_unique<CpuSdfToSVOConverter>(); };
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("SdfToSVOConverter/CreateDefaultsToCpuImplementation")
{
    CADacomb::SdfToSVOConverter::resetInstantiator();
    auto converter = CADacomb::SdfToSVOConverter::create();
    REQUIRE(converter != nullptr);

    CADacomb::Sdf sdf;
    std::string   error;
    auto          svo = converter->convert(sdf, 16, error);

    REQUIRE(svo != nullptr);
    CHECK(error.empty());
    CHECK(svo->getVoxel({ 8, 8, 8 }) == true);
    CHECK(svo->getVoxel({ 0, 0, 0 }) == false);
}

TEST_CASE("SdfToSVOConverter/InstantiatorCanBeReplaced")
{
    bool invoked = false;
    CADacomb::SdfToSVOConverter::setInstantiator(
      [&invoked]() -> std::unique_ptr<CADacomb::SdfToSVOConverter>
      {
          invoked = true;
          return std::make_unique<CADacomb::CpuSdfToSVOConverter>();
      });

    auto converter = CADacomb::SdfToSVOConverter::create();
    CADacomb::SdfToSVOConverter::resetInstantiator();

    CHECK(invoked);
    REQUIRE(converter != nullptr);
}
#endif
