#pragma once

namespace CADacomb::SceneGraph
{
    // Mixin interface marking a Port as a traversal roadblock that can optionally toggle dynamically.
    class Roadblock
    {
      public:
        Roadblock();
        virtual ~Roadblock() = 0;

        virtual bool isRoadblock() const;
    };
}
