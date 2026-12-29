#pragma once

#include "CADacomb/Simulation/Physics/Jolt/SoftBody/SoftBodyBuilderJ.h"

namespace CADacomb::Physics
{
    // Builds a hollow surface-shell soft body inflated by internal gas pressure.
    class BalloonSoftBodyBuilderJ final : public SoftBodyBuilderJ
    {
      public:
        BalloonSoftBodyBuilderJ();
        virtual ~BalloonSoftBodyBuilderJ();

        JPH::Ref<JPH::SoftBodySharedSettings> build(const Triangulation& triangulation,
                                                    const glm::dmat4&    localScale,
                                                    double               mass,
                                                    double               edgeCompliance,
                                                    double               bendCompliance,
                                                    double               volumeCompliance,
                                                    int                  internalResolution,
                                                    std::vector<size_t>& originalToWeldedOut) const override;

        float resolvePressure(double requestedPressure) const override;
    };
}
