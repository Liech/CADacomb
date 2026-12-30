#include "CADacomb/Scene/SceneGraph/Port/Roadblock.h"

namespace CADacomb::SceneGraph
{
    Roadblock::Roadblock() {}

    Roadblock::~Roadblock() {}

    bool Roadblock::isRoadblock() const
    {
        return true;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

class StaticRoadblockMock final : public CADacomb::SceneGraph::Roadblock
{
  public:
    StaticRoadblockMock();
    virtual ~StaticRoadblockMock();
};

StaticRoadblockMock::StaticRoadblockMock() {}

StaticRoadblockMock::~StaticRoadblockMock() {}

class DynamicRoadblockMock final : public CADacomb::SceneGraph::Roadblock
{
  public:
    explicit DynamicRoadblockMock(bool enabled);
    virtual ~DynamicRoadblockMock();

    bool isRoadblock() const override;
    void setEnabled(bool newEnabled);

  private:
    bool enabled = false;
};

DynamicRoadblockMock::DynamicRoadblockMock(bool initialEnabled)
  : enabled(initialEnabled)
{
}

DynamicRoadblockMock::~DynamicRoadblockMock() {}

bool DynamicRoadblockMock::isRoadblock() const
{
    return enabled;
}

void DynamicRoadblockMock::setEnabled(bool newEnabled)
{
    enabled = newEnabled;
}

TEST_CASE("Roadblock/StaticAndDynamicBehavior")
{
    StaticRoadblockMock staticBlock;
    CHECK(staticBlock.isRoadblock());

    DynamicRoadblockMock dynamicBlock(false);
    CHECK_FALSE(dynamicBlock.isRoadblock());
    dynamicBlock.setEnabled(true);
    CHECK(dynamicBlock.isRoadblock());
}
#endif
