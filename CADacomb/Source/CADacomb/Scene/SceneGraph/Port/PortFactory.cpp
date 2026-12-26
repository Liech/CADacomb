#include "PortFactory.h"

#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"
#include "CADacomb/Scene/SceneGraph/Port/Port.h"

#include <stdexcept>

namespace CADacomb::SceneGraph
{
    PortFactory::PortFactory()
    {
        registerPort("OriginPort", []() { return std::make_unique<OriginPort>(); });
        registerPort("BasePort", []() { return std::make_unique<BasePort>(); });
        registerPort("FixedPort", []() { return std::make_unique<FixedPort>(); });
    }

    PortFactory::~PortFactory() {}

    PortFactory& PortFactory::instance()
    {
        static PortFactory inst;
        return inst;
    }

    void PortFactory::registerPort(const std::string& className, const std::function<std::unique_ptr<Port>()>& creator)
    {
        creators[className] = creator;
    }

    bool PortFactory::isRegistered(const std::string& className) const
    {
        return creators.find(className) != creators.end();
    }

    std::unique_ptr<Port> PortFactory::create(const std::string& className) const
    {
        std::unordered_map<std::string, std::function<std::unique_ptr<Port>()>>::const_iterator it = creators.find(className);
        if (it == creators.end())
        {
            throw std::runtime_error("Unknown Port className: " + className);
        }

        return it->second();
    }

    std::unique_ptr<Port> PortFactory::fromJson(const nlohmann::json& json) const
    {
        std::string           className = json.at("ClassName").get<std::string>();
        std::unique_ptr<Port> port      = create(className);
        port->fromJson(json);
        return port;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class CustomFactoryPort : public CADacomb::SceneGraph::Port
{
  public:
    CustomFactoryPort();
    virtual ~CustomFactoryPort();

    std::string                      getClassName() const override;
    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    bool                             isRoadblock() const override;
    glm::dmat4                       portToMatrix(const std::vector<double>& parameters) const override;
};

CustomFactoryPort::CustomFactoryPort() {}

CustomFactoryPort::~CustomFactoryPort() {}

std::string CustomFactoryPort::getClassName() const
{
    return "CustomFactoryPort";
}

std::string CustomFactoryPort::getType() const
{
    return "Custom";
}

size_t CustomFactoryPort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender CustomFactoryPort::getGender() const
{
    return CADacomb::SceneGraph::PortGender::Neutral;
}

size_t CustomFactoryPort::getMaxAttachments() const
{
    return 1;
}

size_t CustomFactoryPort::getMaxLinks() const
{
    return 1;
}

bool CustomFactoryPort::isRoadblock() const
{
    return false;
}

glm::dmat4 CustomFactoryPort::portToMatrix(const std::vector<double>&) const
{
    return glm::dmat4(1.0);
}

TEST_CASE("PortFactory/BuiltInPortsAndJsonRoundTrip")
{
    CADacomb::SceneGraph::PortFactory& singleton = CADacomb::SceneGraph::PortFactory::instance();
    CHECK(&singleton == &CADacomb::SceneGraph::PortFactory::instance());
    CHECK(singleton.isRegistered("OriginPort"));
    CHECK(singleton.isRegistered("BasePort"));
    CHECK(singleton.isRegistered("FixedPort"));

    CADacomb::SceneGraph::PortFactory factory;
    CHECK(factory.isRegistered("OriginPort"));
    CHECK(factory.isRegistered("BasePort"));
    CHECK(factory.isRegistered("FixedPort"));
    CHECK_FALSE(factory.isRegistered("MissingPort"));

    CADacomb::SceneGraph::FixedPort original;
    CADacomb::GUID                  portId    = CADacomb::GUID::random();
    glm::dmat4                      transform = glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 4.0, 6.0));
    original.setId(portId);
    original.setName("CustomFixed");
    original.setTransformation(transform);

    std::unique_ptr<CADacomb::SceneGraph::Port> loaded = factory.fromJson(original.toJson());
    REQUIRE(loaded != nullptr);
    CHECK(loaded->getClassName() == "FixedPort");
    CHECK(loaded->getId() == portId);
    CHECK(loaded->getName() == "CustomFixed");
    CHECK(loaded->portToMatrix({}) == transform);

    CHECK_THROWS_AS(factory.create("UnknownPort"), std::runtime_error);
}

TEST_CASE("PortFactory/CustomPortRegistration")
{
    CADacomb::SceneGraph::PortFactory factory;
    factory.registerPort("CustomFactoryPort", []() { return std::make_unique<CustomFactoryPort>(); });

    CHECK(factory.isRegistered("CustomFactoryPort"));

    CustomFactoryPort original;
    original.setName("MyCustom");
    std::unique_ptr<CADacomb::SceneGraph::Port> loaded = factory.fromJson(original.toJson());
    REQUIRE(loaded != nullptr);
    CHECK(loaded->getClassName() == "CustomFactoryPort");
    CHECK(loaded->getType() == "Custom");
    CHECK(loaded->getId() == original.getId());
    CHECK(loaded->getName() == "MyCustom");
}
#endif
