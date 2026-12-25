#include "RootAsset.h"

#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"

namespace CADacomb::Scene
{
    RootAsset::RootAsset()
    {
        setName("Root");

        std::shared_ptr<SceneGraph::BasePort> childrenPort = std::make_shared<SceneGraph::BasePort>();
        childrenPort->setName("Children");
        addPort(childrenPort);
    }

    RootAsset::~RootAsset() {}

    std::string RootAsset::getType() const
    {
        return "Root";
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("RootAsset/DefaultsAndJsonRoundTrip")
{
    CADacomb::Scene::RootAsset root;
    CHECK(root.getType() == "Root");
    CHECK(root.getName() == "Root");
    REQUIRE(root.getPorts().size() == 1);
    CHECK(root.getPorts()[0]->getName() == "Children");
    CHECK(root.getPorts()[0]->getType() == "Base");
    CHECK(root.getPorts()[0]->getGender() == CADacomb::SceneGraph::PortGender::Female);

    CADacomb::MemoryResourceStore store;
    nlohmann::json                json = root.toJson(store);

    CADacomb::Scene::RootAsset loaded;
    loaded.fromJson(json, store);

    CHECK(loaded.getId() == root.getId());
    CHECK(loaded.getName() == "Root");
    REQUIRE(loaded.getPorts().size() == 1);
    CHECK(loaded.getPorts()[0]->getId() == root.getPorts()[0]->getId());
}
#endif
