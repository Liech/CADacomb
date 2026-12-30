import SVORaycast.Raytracing.Beam.CoarseBeamAccelerator;
import SVORaycast.Raytracing.LOD.PixelFootprintLODPolicy;
import SVORaycast.Pipeline.ProxyVertexOutput;
import SVORaycast.Pipeline.RaycastFragmentOutput;
import SVORaycast.Pipeline.SVORaycastPipeline;
import SVORaycast.Proxy.AABBProxy;
import SVORaycast.Raytracing.Shading.DirectionalSVOShading;
import SVORaycast.Storage.FlatSVOStorage;

[shader("fragment")]
RaycastFragmentOutput main(ProxyVertexOutput input)
{
    FlatSVOStorage storage;
    storage.dimension = raycastParams.svoDimension;
    storage.nodes     = svoNodes;

    AABBProxy proxy;
    proxy.modelMatrix    = raycastParams.modelMatrix;
    proxy.invModelMatrix = raycastParams.invModelMatrix;
    proxy.normalMatrix   = raycastParams.normalMatrix;
    proxy.aabbMin        = raycastParams.aabbMin.xyz;
    proxy.aabbSize       = raycastParams.aabbSize.xyz;
    proxy.svoDimension   = float(raycastParams.svoDimension);

    float cotFovHalf = max(abs(scene.projectionMatrix[1][1]), 1e-4);
    float projFactor = 0.5 * cotFovHalf * max(scene.resolution.y, 1.0);
    bool  isOrtho    = (abs(scene.projectionMatrix[3][3] - 1.0) < 1e-4) && (abs(scene.projectionMatrix[2][3]) < 1e-4);

    PixelFootprintLODPolicy lodPolicy;
    if (isOrtho)
    {
        float3 invSize          = float3(raycastParams.svoDimension) / max(raycastParams.aabbSize.xyz, float3(1e-6));
        float3 viewForward      = -normalize(scene.invViewMatrix[2].xyz);
        float  worldToVoxel     = length(mul((float3x3)raycastParams.invModelMatrix, viewForward) * invSize);
        lodPolicy.pixelConeSlope = 0.0;
        lodPolicy.minVoxelSize   = (raycastParams.pixelLodScale / max(projFactor, 1e-6)) * worldToVoxel;
    }
    else
    {
        lodPolicy.pixelConeSlope = raycastParams.pixelLodScale / max(projFactor, 1.0);
        lodPolicy.minVoxelSize   = 0.0;
    }
    lodPolicy.maxDepth = raycastParams.maxDepth;

    CoarseBeamAccelerator beamAccelerator;
    beamAccelerator.beamWidth    = raycastParams.beamWidth;
    beamAccelerator.beamHeight   = raycastParams.beamHeight;
    beamAccelerator.beamTileSize = raycastParams.beamTileSize;
    beamAccelerator.beamEnabled  = raycastParams.beamEnabled;
    beamAccelerator.beamDepths   = beamDepths;

    DirectionalSVOShading shading;

    RaycastFragmentOutput output = executeRaycastFragment(input, storage, proxy, lodPolicy, shading, beamAccelerator);
    if (raycastParams.maskMode != 0)
    {
        output.color = float4(1.0, 1.0, 1.0, 1.0);
    }
    return output;
}
