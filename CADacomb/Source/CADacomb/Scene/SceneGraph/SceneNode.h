#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Util/GUID.h"

#include <memory>
#include <string>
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

        void                                      setId(const GUID& id);
        const GUID&                               getId() const;
        const std::string&                        getName() const;
        void                                      setName(const std::string& name);
        const std::vector<std::shared_ptr<Port>>& getPorts() const;

      private:
        GUID                               id;
        std::string                        name = "SceneNode";
        std::vector<std::shared_ptr<Port>> ports;
    };
}
