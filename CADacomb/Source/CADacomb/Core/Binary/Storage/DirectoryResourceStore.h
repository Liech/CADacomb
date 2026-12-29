#pragma once

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"

namespace CADacomb
{
    // Filesystem-backed ResourceStore writing raw payload files under a root directory.
    class DirectoryResourceStore final : public ResourceStore
    {
      public:
        DirectoryResourceStore();
        virtual ~DirectoryResourceStore();

        std::string          write(const std::string& key, const std::vector<uint8_t>& data) override;
        std::vector<uint8_t> read(const std::string& key) const override;
        bool                 exists(const std::string& key) const override;
        bool                 remove(const std::string& key) override;

        void               setRootDirectory(const std::string& rootDirectory);
        const std::string& getRootDirectory() const;

      private:
        std::string rootDirectory;
    };
}
