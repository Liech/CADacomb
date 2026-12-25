#include "Port.h"

#include <cassert>
#include <limits>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    Port::Port()
      : id(GUID::random())
    {
    }

    Port::~Port() {}

    size_t Port::getMaxConnections() const
    {
        return std::numeric_limits<size_t>::max();
    }

    std::vector<double> Port::getDefaultParameters() const
    {
        return std::vector<double>(getDimensionCount(), 0.0);
    }

    std::vector<double> Port::matrixToPort(const glm::dmat4& matrix) const
    {
        (void)matrix;
        return getDefaultParameters();
    }

    bool Port::isCompatibleWith(const Port& other) const
    {
        if (getType() != other.getType())
        {
            return false;
        }

        PortGender myGender    = getGender();
        PortGender otherGender = other.getGender();

        if (myGender == PortGender::Neutral && otherGender == PortGender::Neutral)
        {
            return true;
        }

        if (myGender == PortGender::Male && otherGender == PortGender::Female)
        {
            return true;
        }

        if (myGender == PortGender::Female && otherGender == PortGender::Male)
        {
            return true;
        }

        return false;
    }

    nlohmann::json Port::toJson() const
    {
        nlohmann::json json;
        json["Version"]   = 1;
        json["ClassName"] = getClassName();
        json["Id"]        = id.toString();
        json["Name"]      = name;
        return json;
    }

    void Port::fromJson(const nlohmann::json& json)
    {
        assert(json.at("Version").get<int>() == 1);

        id   = GUID(json.at("Id").get<std::string>());
        name = json.at("Name").get<std::string>();
    }

    void Port::setId(const GUID& id)
    {
        this->id = id;
    }

    const GUID& Port::getId() const
    {
        return id;
    }

    const std::string& Port::getName() const
    {
        return name;
    }

    void Port::setName(const std::string& name)
    {
        this->name = name;
    }
}

#ifdef ISTESTPROJECT
#include <cassert>
#include <catch2/catch_test_macros.hpp>

class MockCompatibilityPort : public CADacomb::SceneGraph::Port
{
  public:
    MockCompatibilityPort(const std::string& type, CADacomb::SceneGraph::PortGender gender);
    virtual ~MockCompatibilityPort();

    std::string                      getClassName() const override;
    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    bool                             isRoadblock() const override;
    glm::dmat4                       portToMatrix(const std::vector<double>& parameters) const override;

  private:
    std::string                      type;
    CADacomb::SceneGraph::PortGender gender;
};

MockCompatibilityPort::MockCompatibilityPort(const std::string& type, CADacomb::SceneGraph::PortGender gender)
  : type(type)
  , gender(gender)
{
}

MockCompatibilityPort::~MockCompatibilityPort() {}

std::string MockCompatibilityPort::getClassName() const
{
    return "MockCompatibilityPort";
}

std::string MockCompatibilityPort::getType() const
{
    return type;
}

size_t MockCompatibilityPort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender MockCompatibilityPort::getGender() const
{
    return gender;
}

size_t MockCompatibilityPort::getMaxAttachments() const
{
    return 1;
}

size_t MockCompatibilityPort::getMaxLinks() const
{
    return 1;
}

bool MockCompatibilityPort::isRoadblock() const
{
    return false;
}

glm::dmat4 MockCompatibilityPort::portToMatrix(const std::vector<double>&) const
{
    return glm::dmat4(1.0);
}

TEST_CASE("Port/CompatibilityMatrix")
{
    MockCompatibilityPort maleFlange("Flange", CADacomb::SceneGraph::PortGender::Male);
    MockCompatibilityPort femaleFlange("Flange", CADacomb::SceneGraph::PortGender::Female);
    MockCompatibilityPort neutralFlange("Flange", CADacomb::SceneGraph::PortGender::Neutral);
    MockCompatibilityPort femaleBolt("Bolt", CADacomb::SceneGraph::PortGender::Female);

    CHECK(maleFlange.isCompatibleWith(femaleFlange));
    CHECK(femaleFlange.isCompatibleWith(maleFlange));
    CHECK(neutralFlange.isCompatibleWith(neutralFlange));

    CHECK_FALSE(maleFlange.isCompatibleWith(maleFlange));
    CHECK_FALSE(femaleFlange.isCompatibleWith(femaleFlange));
    CHECK_FALSE(maleFlange.isCompatibleWith(neutralFlange));
    CHECK_FALSE(femaleFlange.isCompatibleWith(neutralFlange));
    CHECK_FALSE(maleFlange.isCompatibleWith(femaleBolt));
}

TEST_CASE("Port/SetIdDefaultParametersAndJsonRoundTrip")
{
    MockCompatibilityPort port("Flange", CADacomb::SceneGraph::PortGender::Male);
    CADacomb::GUID        customId = CADacomb::GUID::random();
    port.setId(customId);
    port.setName("MainConnector");

    CHECK(port.getId() == customId);
    CHECK(port.getName() == "MainConnector");
    CHECK(port.getDefaultParameters().empty());

    nlohmann::json        json = port.toJson();
    MockCompatibilityPort loaded("Flange", CADacomb::SceneGraph::PortGender::Male);
    loaded.fromJson(json);

    CHECK(json.at("Version").get<int>() == 1);
    CHECK(json.at("ClassName").get<std::string>() == "MockCompatibilityPort");
    CHECK(loaded.getId() == customId);
    CHECK(loaded.getName() == "MainConnector");
}
#endif
