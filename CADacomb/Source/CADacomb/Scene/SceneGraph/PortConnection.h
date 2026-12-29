#pragma once

#include "CADacomb/Core/Util/GUID.h"
#include "CADacomb/Scene/SceneGraph/ConnectionMode.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::SceneGraph
{
    // Directed attachment or link between a parent node port and a child node port with per-side parameters.
    class PortConnection final
    {
      public:
        PortConnection();
        virtual ~PortConnection();

        nlohmann::json        toJson() const;
        static PortConnection fromJson(const nlohmann::json& json);

        void           setId(const GUID& id);
        const GUID&    getId() const;
        void           setMode(ConnectionMode mode);
        ConnectionMode getMode() const;

        void                       setParentNodeId(const GUID& parentNodeId);
        const GUID&                getParentNodeId() const;
        void                       setParentPortId(const GUID& parentPortId);
        const GUID&                getParentPortId() const;
        void                       setParentParameters(const std::vector<double>& parentParameters);
        const std::vector<double>& getParentParameters() const;
        void                       setChildNodeId(const GUID& childNodeId);
        const GUID&                getChildNodeId() const;
        void                       setChildPortId(const GUID& childPortId);
        const GUID&                getChildPortId() const;
        void                       setChildParameters(const std::vector<double>& childParameters);
        const std::vector<double>& getChildParameters() const;
        void                       setLocalOffset(const glm::dmat4& localOffset);
        const glm::dmat4&          getLocalOffset() const;

      private:
        GUID                id;
        ConnectionMode      mode = ConnectionMode::Attach;
        GUID                parentNodeId;
        GUID                parentPortId;
        std::vector<double> parentParameters;
        GUID                childNodeId;
        GUID                childPortId;
        std::vector<double> childParameters;
        glm::dmat4          localOffset = glm::dmat4(1.0);
    };
}
