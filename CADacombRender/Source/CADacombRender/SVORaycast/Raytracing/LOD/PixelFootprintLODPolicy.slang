module PixelFootprintLODPolicy;

import SVORaycast.Raytracing.LOD.ILODPolicy;

// Continuous screen-space pixel-footprint LOD policy.
public struct PixelFootprintLODPolicy : ILODPolicy
{
    public bool shouldStopAtNode(float tVoxel, float nodeSizeVoxels, uint depth)
    {
        if (maxDepth > 0u && depth >= maxDepth)
        {
            return true;
        }
        return nodeSizeVoxels <= max(tVoxel * pixelConeSlope, minVoxelSize);
    }

    public float pixelConeSlope;
    public float minVoxelSize;
    public uint  maxDepth;
};
