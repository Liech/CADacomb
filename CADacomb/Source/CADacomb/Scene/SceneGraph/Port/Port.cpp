#include "Port.h"

namespace CADacomb::SceneGraph
{
    Port::Port()
      : id(GUID::random())
    {
    }

    Port::~Port() {}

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
#include <catch2/catch_test_macros.hpp>

class MockCompatibilityPort : public CADacomb::SceneGraph::Port
{
  public:
    MockCompatibilityPort(const std::string& type, CADacomb::SceneGraph::PortGender gender);
    virtual ~MockCompatibilityPort();

    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    glm::dmat4                       evaluate(const std::vector<double>& parameters) const override;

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

glm::dmat4 MockCompatibilityPort::evaluate(const std::vector<double>& parameters) const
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

TEST_CASE("Port/NameAndId")
{
    MockCompatibilityPort port("Flange", CADacomb::SceneGraph::PortGender::Male);
    CHECK_FALSE(port.getId().toString().empty());
    CHECK(port.getName().empty());

    port.setName("MainConnector");
    CHECK(port.getName() == "MainConnector");
}
#endif
