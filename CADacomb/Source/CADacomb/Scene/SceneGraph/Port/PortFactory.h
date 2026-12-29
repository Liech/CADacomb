#pragma once

#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>

namespace CADacomb::SceneGraph
{
    class Port;

    // Factory creating concrete Port instances by class name, pre-populated with built-in ports.
    class PortFactory final
    {
      public:
        PortFactory();
        virtual ~PortFactory();

        static PortFactory& instance();

        void                  registerPort(const std::string& className, const std::function<std::unique_ptr<Port>()>& creator);
        bool                  isRegistered(const std::string& className) const;
        std::unique_ptr<Port> create(const std::string& className) const;
        std::unique_ptr<Port> fromJson(const nlohmann::json& json) const;

      private:
        std::unordered_map<std::string, std::function<std::unique_ptr<Port>()>> creators;
    };
}
