#include "PortConnection.h"

#include <stdexcept>
#include <string>

namespace CADacomb::SceneGraph
{
    PortConnection::PortConnection()
      : id(GUID::random())
    {
    }

    PortConnection::~PortConnection() {}

    nlohmann::json PortConnection::toJson() const
    {
        nlohmann::json offsetJson = nlohmann::json::array();
        for (int col = 0; col < 4; col++)
        {
            for (int row = 0; row < 4; row++)
            {
                offsetJson.push_back(localOffset[col][row]);
            }
        }

        nlohmann::json json;
        json["Version"]          = 1;
        json["Id"]               = id.toString();
        json["Mode"]             = toString(mode);
        json["ParentNodeId"]     = parentNodeId.toString();
        json["ParentPortId"]     = parentPortId.toString();
        json["ParentParameters"] = parentParameters;
        json["ChildNodeId"]      = childNodeId.toString();
        json["ChildPortId"]      = childPortId.toString();
        json["ChildParameters"]  = childParameters;
        json["LocalOffset"]      = offsetJson;
        return json;
    }

    PortConnection PortConnection::fromJson(const nlohmann::json& json)
    {
        int version = json.at("Version").get<int>();
        if (version != 1)
        {
            throw std::runtime_error("Unsupported PortConnection version");
        }

        PortConnection connection;
        connection.setId(GUID(json.at("Id").get<std::string>()));

        connection.setMode(connectionModeFromString(json.at("Mode").get<std::string>()));

        connection.setParentNodeId(GUID(json.at("ParentNodeId").get<std::string>()));
        connection.setParentPortId(GUID(json.at("ParentPortId").get<std::string>()));
        connection.setParentParameters(json.at("ParentParameters").get<std::vector<double>>());
        connection.setChildNodeId(GUID(json.at("ChildNodeId").get<std::string>()));
        connection.setChildPortId(GUID(json.at("ChildPortId").get<std::string>()));
        connection.setChildParameters(json.at("ChildParameters").get<std::vector<double>>());
        const nlohmann::json& offsetJson = json.at("LocalOffset");
        glm::dmat4            offset(1.0);
        for (int col = 0; col < 4; col++)
        {
            for (int row = 0; row < 4; row++)
            {
                offset[col][row] = offsetJson.at(static_cast<size_t>(col * 4 + row)).get<double>();
            }
        }
        connection.setLocalOffset(offset);
        return connection;
    }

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

    void PortConnection::setLocalOffset(const glm::dmat4& localOffset)
    {
        this->localOffset = localOffset;
    }

    const glm::dmat4& PortConnection::getLocalOffset() const
    {
        return localOffset;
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

    CHECK_FALSE(connection.getId().isEmpty());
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

TEST_CASE("PortConnection/JsonRoundTripAttachAndLink")
{
    CADacomb::SceneGraph::PortConnection attachConn;
    attachConn.setMode(CADacomb::SceneGraph::ConnectionMode::Attach);
    attachConn.setParentNodeId(CADacomb::GUID::random());
    attachConn.setParentPortId(CADacomb::GUID::random());
    attachConn.setParentParameters({ 3.0, 4.0 });
    attachConn.setChildNodeId(CADacomb::GUID::random());
    attachConn.setChildPortId(CADacomb::GUID::random());
    attachConn.setChildParameters({});

    CADacomb::SceneGraph::PortConnection loadedAttach = CADacomb::SceneGraph::PortConnection::fromJson(attachConn.toJson());
    CHECK(loadedAttach.getId() == attachConn.getId());
    CHECK(loadedAttach.getMode() == CADacomb::SceneGraph::ConnectionMode::Attach);
    CHECK(loadedAttach.getParentNodeId() == attachConn.getParentNodeId());
    CHECK(loadedAttach.getParentPortId() == attachConn.getParentPortId());
    CHECK(loadedAttach.getParentParameters() == attachConn.getParentParameters());
    CHECK(loadedAttach.getChildNodeId() == attachConn.getChildNodeId());
    CHECK(loadedAttach.getChildPortId() == attachConn.getChildPortId());
    CHECK(loadedAttach.getChildParameters().empty());

    CADacomb::SceneGraph::PortConnection linkConn;
    linkConn.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    linkConn.setParentNodeId(CADacomb::GUID::random());
    linkConn.setParentPortId(CADacomb::GUID::random());
    linkConn.setChildNodeId(CADacomb::GUID::random());
    linkConn.setChildPortId(CADacomb::GUID::random());

    CADacomb::SceneGraph::PortConnection loadedLink = CADacomb::SceneGraph::PortConnection::fromJson(linkConn.toJson());
    CHECK(loadedLink.getId() == linkConn.getId());
    CHECK(loadedLink.getMode() == CADacomb::SceneGraph::ConnectionMode::Link);
}
#endif
