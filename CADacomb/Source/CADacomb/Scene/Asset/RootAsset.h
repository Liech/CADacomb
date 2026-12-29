#pragma once

#include "CADacomb/Scene/Asset/Asset.h"

#include <string>

namespace CADacomb::Scene
{
    // Scene root asset providing a Female BasePort for top-level attachments.
    class RootAsset final : public Asset
    {
      public:
        RootAsset();
        virtual ~RootAsset();

        std::string getType() const override;
    };
}
