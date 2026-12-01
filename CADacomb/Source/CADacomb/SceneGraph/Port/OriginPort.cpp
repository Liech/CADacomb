#include "OriginPort.h"

#include <stdexcept>

namespace CADacomb::SceneGraph
{
    OriginPort::OriginPort()
    {
        setName("OriginPort");
    }

    OriginPort::~OriginPort() {}

    std::string OriginPort::getType() const
    {
        return "Base";
    }

    size_t OriginPort::getDimensionCount() const
    {
        return 0;
    }

    PortGender OriginPort::getGender() const
    {
        return PortGender::Male;
    }

    size_t OriginPort::getMaxConnections() const
    {
        return 1;
    }

    glm::dmat4 OriginPort::evaluate(const std::vector<double>& parameters) const
    {
        if (!parameters.empty())
        {
            throw std::invalid_argument("OriginPort expects 0 parameters");
        }

        return glm::dmat4(1.0);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("OriginPort/PropertiesAndEvaluate")
{
    CADacomb::SceneGraph::OriginPort port;

    CHECK(port.getName() == "OriginPort");
    CHECK(port.getType() == "Base");
    CHECK(port.getDimensionCount() == 0);
    CHECK(port.getGender() == CADacomb::SceneGraph::PortGender::Male);
    CHECK(port.getMaxConnections() == 1);
    CHECK(port.evaluate({}) == glm::dmat4(1.0));
}

TEST_CASE("OriginPort/RejectsNonEmptyParameters")
{
    CADacomb::SceneGraph::OriginPort port;
    CHECK_THROWS_AS(port.evaluate({ 1.0 }), std::invalid_argument);
}
#endif
