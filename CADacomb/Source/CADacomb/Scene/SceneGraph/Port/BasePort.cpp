#include "BasePort.h"

#include <limits>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    BasePort::BasePort()
    {
        setName("BasePort");
    }

    BasePort::~BasePort() {}

    std::string BasePort::getClassName() const
    {
        return "BasePort";
    }

    std::string BasePort::getType() const
    {
        return "Base";
    }

    size_t BasePort::getDimensionCount() const
    {
        return 0;
    }

    PortGender BasePort::getGender() const
    {
        return PortGender::Female;
    }

    size_t BasePort::getMaxAttachments() const
    {
        return std::numeric_limits<size_t>::max();
    }

    size_t BasePort::getMaxLinks() const
    {
        return std::numeric_limits<size_t>::max();
    }

    bool BasePort::isRoadblock() const
    {
        return false;
    }

    glm::dmat4 BasePort::portToMatrix(const std::vector<double>& parameters) const
    {
        if (!parameters.empty())
        {
            throw std::invalid_argument("BasePort expects 0 parameters");
        }
        return glm::dmat4(1.0);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("BasePort/PropertiesAndCompatibilityWithOriginPort")
{
    CADacomb::SceneGraph::BasePort   basePort;
    CADacomb::SceneGraph::OriginPort originPort;

    CHECK(basePort.getClassName() == "BasePort");
    CHECK(basePort.getName() == "BasePort");
    CHECK(basePort.getType() == "Base");
    CHECK(basePort.getDimensionCount() == 0);
    CHECK(basePort.getGender() == CADacomb::SceneGraph::PortGender::Female);
    CHECK(basePort.getMaxAttachments() == std::numeric_limits<size_t>::max());
    CHECK(basePort.getMaxLinks() == std::numeric_limits<size_t>::max());
    CHECK(basePort.portToMatrix(basePort.getDefaultParameters()) == glm::dmat4(1.0));

    CHECK(basePort.isCompatibleWith(originPort));
    CHECK(originPort.isCompatibleWith(basePort));
    CHECK_FALSE(basePort.isCompatibleWith(basePort));
    CHECK_THROWS_AS(basePort.portToMatrix({ 1.0 }), std::invalid_argument);
}
#endif
