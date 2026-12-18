#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"
#include "CADacomb/Core/Util/GUID.h"

#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::SceneGraph
{
    // Node inside a SceneGraph owning a set of connectable Ports.
    class SceneNode
    {
      public:
        SceneNode();
        virtual ~SceneNode();

        void                      addPort(std::unique_ptr<Port> port);
        bool                      removePort(const GUID& portId);
        std::weak_ptr<Port>       getPort(const GUID& portId);
        std::weak_ptr<const Port> getPort(const GUID& portId) const;

        nlohmann::json                    toJson() const;
        static std::unique_ptr<SceneNode> fromJson(const nlohmann::json& json, const PortFactory& portFactory);

        void                                      setId(const GUID& id);
        const GUID&                               getId() const;
        const std::vector<std::shared_ptr<Port>>& getPorts() const;

      private:
        GUID                               id;
        std::vector<std::shared_ptr<Port>> ports;
    };
}
