#include "MatrixPort.h"

#include <limits>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    MatrixPort::MatrixPort()
    {
        setName("MatrixPort");
    }

    MatrixPort::~MatrixPort() {}

    std::string MatrixPort::getClassName() const
    {
        return "MatrixPort";
    }

    std::string MatrixPort::getType() const
    {
        return "Base";
    }

    size_t MatrixPort::getDimensionCount() const
    {
        return 16;
    }

    PortGender MatrixPort::getGender() const
    {
        return PortGender::Female;
    }

    size_t MatrixPort::getMaxAttachments() const
    {
        return std::numeric_limits<size_t>::max();
    }

    size_t MatrixPort::getMaxLinks() const
    {
        return std::numeric_limits<size_t>::max();
    }

    std::vector<double> MatrixPort::getDefaultParameters() const
    {
        return toParameters(glm::dmat4(1.0));
    }

    glm::dmat4 MatrixPort::evaluate(const std::vector<double>& parameters) const
    {
        return fromParameters(parameters);
    }

    std::vector<double> MatrixPort::toParameters(const glm::dmat4& matrix)
    {
        std::vector<double> parameters;
        parameters.reserve(16);
        for (int col = 0; col < 4; col++)
        {
            for (int row = 0; row < 4; row++)
            {
                parameters.push_back(matrix[col][row]);
            }
        }
        return parameters;
    }

    glm::dmat4 MatrixPort::fromParameters(const std::vector<double>& parameters)
    {
        if (parameters.size() != 16)
        {
            throw std::invalid_argument("MatrixPort expects 16 parameters");
        }

        glm::dmat4 matrix(1.0);
        for (int col = 0; col < 4; col++)
        {
            for (int row = 0; row < 4; row++)
            {
                matrix[col][row] = parameters[col * 4 + row];
            }
        }
        return matrix;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("MatrixPort/PropertiesAndCompatibilityWithOriginPort")
{
    CADacomb::SceneGraph::MatrixPort matrixPort;
    CADacomb::SceneGraph::OriginPort originPort;

    CHECK(matrixPort.getClassName() == "MatrixPort");
    CHECK(matrixPort.getName() == "MatrixPort");
    CHECK(matrixPort.getType() == "Base");
    CHECK(matrixPort.getDimensionCount() == 16);
    CHECK(matrixPort.getGender() == CADacomb::SceneGraph::PortGender::Female);
    CHECK(matrixPort.getMaxAttachments() == std::numeric_limits<size_t>::max());
    CHECK(matrixPort.getMaxLinks() == std::numeric_limits<size_t>::max());
    CHECK(matrixPort.evaluate(matrixPort.getDefaultParameters()) == glm::dmat4(1.0));

    CHECK(matrixPort.isCompatibleWith(originPort));
    CHECK(originPort.isCompatibleWith(matrixPort));
    CHECK_FALSE(matrixPort.isCompatibleWith(matrixPort));
}

TEST_CASE("MatrixPort/RoundTripAndEvaluate")
{
    glm::dmat4 expected = glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, -2.5, 7.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(35.0), glm::dvec3(0.0, 1.0, 0.0)) *
                          glm::scale(glm::dmat4(1.0), glm::dvec3(2.0, 0.5, 1.5));

    std::vector<double>              parameters = CADacomb::SceneGraph::MatrixPort::toParameters(expected);
    CADacomb::SceneGraph::MatrixPort matrixPort;
    glm::dmat4                       actual = matrixPort.evaluate(parameters);

    CHECK(parameters.size() == 16);
    for (int col = 0; col < 4; col++)
    {
        for (int row = 0; row < 4; row++)
        {
            CHECK(actual[col][row] == Catch::Approx(expected[col][row]).margin(1e-12));
        }
    }
}

TEST_CASE("MatrixPort/RejectsInvalidParameterCount")
{
    CADacomb::SceneGraph::MatrixPort matrixPort;
    CHECK_THROWS_AS(matrixPort.evaluate({}), std::invalid_argument);
    CHECK_THROWS_AS(matrixPort.evaluate(std::vector<double>(15, 0.0)), std::invalid_argument);
    CHECK_THROWS_AS(matrixPort.evaluate(std::vector<double>(17, 0.0)), std::invalid_argument);
}
#endif
