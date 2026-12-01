#include "PortConnection.h"

namespace CADacomb::SceneGraph
{
    PortConnection::PortConnection()
      : id(GUID::random())
    {
    }

    PortConnection::~PortConnection() {}

    void PortConnection::setId(const GUID& id)
    {
        this->id = id;
    }

    const GUID& PortConnection::getId() const
    {
        return id;
    }

    void PortConnection::setMode(ConnectionMode mode)
    {
        this->mode = mode;
    }

    ConnectionMode PortConnection::getMode() const
    {
        return mode;
    }

    void PortConnection::setParentNodeId(const GUID& parentNodeId)
    {
        this->parentNodeId = parentNodeId;
    }

    const GUID& PortConnection::getParentNodeId() const
    {
        return parentNodeId;
    }

    void PortConnection::setParentPortId(const GUID& parentPortId)
    {
        this->parentPortId = parentPortId;
    }

    const GUID& PortConnection::getParentPortId() const
    {
        return parentPortId;
    }

    void PortConnection::setParentParameters(const std::vector<double>& parentParameters)
    {
        this->parentParameters = parentParameters;
    }

    const std::vector<double>& PortConnection::getParentParameters() const
    {
        return parentParameters;
    }

    void PortConnection::setChildNodeId(const GUID& childNodeId)
    {
        this->childNodeId = childNodeId;
    }

    const GUID& PortConnection::getChildNodeId() const
    {
        return childNodeId;
    }

    void PortConnection::setChildPortId(const GUID& childPortId)
    {
        this->childPortId = childPortId;
    }

    const GUID& PortConnection::getChildPortId() const
    {
        return childPortId;
    }

    void PortConnection::setChildParameters(const std::vector<double>& childParameters)
    {
        this->childParameters = childParameters;
    }

    const std::vector<double>& PortConnection::getChildParameters() const
    {
        return childParameters;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("PortConnection/ConstructionAndSetters")
{
    CADacomb::GUID                       customId     = CADacomb::GUID::random();
    CADacomb::GUID                       parentNodeId = CADacomb::GUID::random();
    CADacomb::GUID                       parentPortId = CADacomb::GUID::random();
    CADacomb::GUID                       childNodeId  = CADacomb::GUID::random();
    CADacomb::GUID                       childPortId  = CADacomb::GUID::random();
    CADacomb::SceneGraph::PortConnection connection;

    CHECK_FALSE(connection.getId().toString().empty());
    CHECK(connection.getMode() == CADacomb::SceneGraph::ConnectionMode::Attach);

    connection.setId(customId);
    connection.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    connection.setParentNodeId(parentNodeId);
    connection.setParentPortId(parentPortId);
    connection.setParentParameters({ 1.0, 2.0 });
    connection.setChildNodeId(childNodeId);
    connection.setChildPortId(childPortId);
    connection.setChildParameters({ 0.5 });

    CHECK(connection.getId() == customId);
    CHECK(connection.getMode() == CADacomb::SceneGraph::ConnectionMode::Link);
    CHECK(connection.getParentNodeId() == parentNodeId);
    CHECK(connection.getParentPortId() == parentPortId);
    CHECK(connection.getParentParameters() == std::vector<double>{ 1.0, 2.0 });
    CHECK(connection.getChildNodeId() == childNodeId);
    CHECK(connection.getChildPortId() == childPortId);
    CHECK(connection.getChildParameters() == std::vector<double>{ 0.5 });
}
#endif
