#pragma once

class SmBrep;
class SmContext;
class SmTopology;

namespace CADacomb::CAD
{
    // Stamps persistent SmTagAttribute IDs onto all topology entities of a brep and reads them back.
    class TopologyIdsSm final
    {
      public:
        TopologyIdsSm();
        virtual ~TopologyIdsSm();

        static void stamp(SmBrep* brep);
        static long readStableId(const SmTopology* topology);

      private:
        static long stampEntity(SmTopology* entity, const SmContext& context, long nextStableId);
    };
}