#include "CADacomb/Scene/SceneGraph/SceneGraphSerialization.h"

#include "CADacomb/Scene/SceneGraph/SceneGraph.h"
#include "CADacomb/Util/GUID.h"

#include <stdexcept>
#include <string>

namespace CADacomb::SceneGraph
{
    SceneGraphSerialization::SceneGraphSerialization() {}

    SceneGraphSerialization::~SceneGraphSerialization() {}

    nlohmann::json SceneGraphSerialization::toJson(const SceneGraph& graph)
    {
        nlohmann::json                   json;
        std::shared_ptr<const SceneNode> rootNode = graph.getRootNode().lock();

        json["Version"]    = 1;
        json["RootNodeId"] = rootNode->getId().toString();

        nlohmann::json nodesJson = nlohmann::json::array();
        for (const std::shared_ptr<SceneNode>& node : graph.getNodes())
        {
            nodesJson.push_back(node->toJson());
        }
        json["Nodes"] = nodesJson;

        nlohmann::json connectionsJson = nlohmann::json::array();
        for (const std::shared_ptr<PortConnection>& connection : graph.getConnections())
        {
            connectionsJson.push_back(connection->toJson());
        }
        json["Connections"] = connectionsJson;

        return json;
    }

    void SceneGraphSerialization::fromJson(const nlohmann::json&                    json,
                                           const PortFactory&                       portFactory,
                                           std::shared_ptr<SceneNode>&              outRootNode,
                                           std::vector<std::shared_ptr<SceneNode>>& outNodes,
                                           std::vector<PortConnection>&             outConnections)
    {
        int version = json.at("Version").get<int>();
        if (version != 1)
        {
            throw std::runtime_error("Unsupported SceneGraph version");
        }

        GUID                                    loadedRootId(json.at("RootNodeId").get<std::string>());
        std::shared_ptr<SceneNode>              loadedRootNode;
        std::vector<std::shared_ptr<SceneNode>> loadedNodes;

        const nlohmann::json& nodesJson = json.at("Nodes");
        for (const nlohmann::json& nodeJson : nodesJson)
        {
            std::shared_ptr<SceneNode> loadedNode = std::shared_ptr<SceneNode>(SceneNode::fromJson(nodeJson, portFactory));
            if (loadedNode->getId() == loadedRootId)
            {
                loadedRootNode = loadedNode;
            }
            loadedNodes.push_back(loadedNode);
        }

        if (loadedRootNode == nullptr)
        {
            throw std::runtime_error("RootNodeId not found in SceneGraph JSON");
        }

        std::vector<PortConnection> loadedConnections;
        const nlohmann::json&       connectionsJson = json.at("Connections");
        for (const nlohmann::json& connectionJson : connectionsJson)
        {
            loadedConnections.push_back(PortConnection::fromJson(connectionJson));
        }

        outRootNode    = loadedRootNode;
        outNodes       = std::move(loadedNodes);
        outConnections = std::move(loadedConnections);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("SceneGraph/JsonRoundTrip")
{
    CADacomb::SceneGraph::SceneGraph                 graph;
    std::shared_ptr<CADacomb::SceneGraph::SceneNode> root             = graph.getRootNode().lock();
    CADacomb::GUID                                   rootId           = root->getId();
    CADacomb::GUID                                   rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  parent         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    parentId       = parent->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> parentOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    parentOriginId = parentOrigin->getId();
    std::unique_ptr<CADacomb::SceneGraph::FixedPort>  parentSocket   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                    parentSocketId = parentSocket->getId();
    glm::dmat4                                        socketOffset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0));
    parentSocket->setTransformation(socketOffset);
    parent->addPort(std::move(parentOrigin));
    parent->addPort(std::move(parentSocket));
    graph.addNode(std::move(parent));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  child         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    childId       = child->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> childOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    childOriginId = childOrigin->getId();
    child->addPort(std::move(childOrigin));
    graph.addNode(std::move(child));

    glm::dmat4                           parentTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 5.0, 6.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(rootId);
    rootToParent.setParentPortId(rootMatrixPortId);
    rootToParent.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(parentTransform));
    rootToParent.setChildNodeId(parentId);
    rootToParent.setChildPortId(parentOriginId);
    REQUIRE(graph.connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parentId);
    parentToChild.setParentPortId(parentSocketId);
    parentToChild.setChildNodeId(childId);
    parentToChild.setChildPortId(childOriginId);
    REQUIRE(graph.connect(parentToChild));

    nlohmann::json                    json = graph.toJson();
    CADacomb::SceneGraph::PortFactory portFactory;
    CADacomb::SceneGraph::SceneGraph  loaded;
    loaded.fromJson(json, portFactory);

    REQUIRE(loaded.getRootNode().lock() != nullptr);
    CHECK(loaded.getRootNode().lock()->getId() == rootId);
    CHECK(loaded.getNodes().size() == 3);
    CHECK(loaded.getConnections().size() == 2);
    CHECK(loaded.getWorldTransform(parentId) == parentTransform);
    CHECK(loaded.getWorldTransform(childId) == parentTransform * socketOffset);
}
#endif
