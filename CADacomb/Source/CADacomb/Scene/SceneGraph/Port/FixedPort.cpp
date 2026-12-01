#include "FixedPort.h"

#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"

#include <limits>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    FixedPort::FixedPort()
    {
        setName("FixedPort");
    }

    FixedPort::~FixedPort() {}

    std::string FixedPort::getClassName() const
    {
        return "FixedPort";
    }

    std::string FixedPort::getType() const
    {
        return "Base";
    }

    size_t FixedPort::getDimensionCount() const
    {
        return 0;
    }

    PortGender FixedPort::getGender() const
    {
        return PortGender::Female;
    }

    size_t FixedPort::getMaxAttachments() const
    {
        return 1;
    }

    size_t FixedPort::getMaxLinks() const
    {
        return std::numeric_limits<size_t>::max();
    }

    glm::dmat4 FixedPort::evaluate(const std::vector<double>& parameters) const
    {
        if (!parameters.empty())
        {
            throw std::invalid_argument("FixedPort expects 0 parameters");
        }

        return transformation;
    }

    nlohmann::json FixedPort::toJson() const
    {
        nlohmann::json json    = Port::toJson();
        json["Transformation"] = MatrixPort::toParameters(transformation);
        return json;
    }

    void FixedPort::fromJson(const nlohmann::json& json)
    {
        Port::fromJson(json);
        transformation = MatrixPort::fromParameters(json.at("Transformation").get<std::vector<double>>());
    }

    const glm::dmat4& FixedPort::getTransformation() const
    {
        return transformation;
    }

    void FixedPort::setTransformation(const glm::dmat4& transformation)
    {
        this->transformation = transformation;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("FixedPort/PropertiesAndTransformation")
{
    CADacomb::SceneGraph::FixedPort port;

    CHECK(port.getName() == "FixedPort");
    CHECK(port.getType() == "Base");
    CHECK(port.getDimensionCount() == 0);
    CHECK(port.getGender() == CADacomb::SceneGraph::PortGender::Female);
    CHECK(port.getMaxAttachments() == 1);
    CHECK(port.getMaxLinks() == std::numeric_limits<size_t>::max());
    CHECK(port.getTransformation() == glm::dmat4(1.0));
    CHECK(port.evaluate({}) == glm::dmat4(1.0));

    glm::dmat4 transform = glm::translate(glm::dmat4(1.0), glm::dvec3(1.0, 2.0, 3.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(45.0), glm::dvec3(0.0, 0.0, 1.0));
    port.setTransformation(transform);
    CHECK(port.getTransformation() == transform);
    CHECK(port.evaluate({}) == transform);
}

TEST_CASE("FixedPort/RejectsNonEmptyParameters")
{
    CADacomb::SceneGraph::FixedPort port;
    CHECK_THROWS_AS(port.evaluate({ 0.5 }), std::invalid_argument);
}

TEST_CASE("FixedPort/CompatibilityWithOriginPortAndMatrixPort")
{
    CADacomb::SceneGraph::FixedPort  fixedPort;
    CADacomb::SceneGraph::OriginPort originPort;
    CADacomb::SceneGraph::MatrixPort matrixPort;

    CHECK(fixedPort.isCompatibleWith(originPort));
    CHECK(originPort.isCompatibleWith(fixedPort));
    CHECK_FALSE(fixedPort.isCompatibleWith(matrixPort));
    CHECK_FALSE(fixedPort.isCompatibleWith(fixedPort));
}

TEST_CASE("FixedPort/JsonRoundTrip")
{
    CADacomb::SceneGraph::FixedPort port;
    CADacomb::GUID                  customId  = CADacomb::GUID::random();
    glm::dmat4                      transform = glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 5.0, 6.0));
    port.setId(customId);
    port.setName("FlangeMount");
    port.setTransformation(transform);

    nlohmann::json                  json = port.toJson();
    CADacomb::SceneGraph::FixedPort loaded;
    loaded.fromJson(json);

    CHECK(json.at("ClassName").get<std::string>() == "FixedPort");
    CHECK(loaded.getId() == customId);
    CHECK(loaded.getName() == "FlangeMount");
    CHECK(loaded.getTransformation() == transform);
}
#endif
