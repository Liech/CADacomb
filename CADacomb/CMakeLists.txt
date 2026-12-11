cmake_minimum_required(VERSION 3.20...3.30)

project(CADacomb)

find_package(glm REQUIRED)
find_package(Stb REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(smlib CONFIG REQUIRED)
find_package(Jolt CONFIG REQUIRED)
find_package(ufbx CONFIG REQUIRED)
find_package(miniz CONFIG REQUIRED)
find_package(OpenMP)
if(NOT TARGET Polyglot::Polyglot)
    find_package(Polyglot CONFIG REQUIRED)
endif()

set(Animation_Files
    "Source/CADacomb/Animation/Transform.h"
    "Source/CADacomb/Animation/Transform.cpp"
)
source_group("Source/Animation" FILES ${Animation_Files})

set(Animation_Skeleton_Files
    "Source/CADacomb/Animation/Skeleton/Joint.h"
    "Source/CADacomb/Animation/Skeleton/Joint.cpp"
    "Source/CADacomb/Animation/Skeleton/Skeleton.h"
    "Source/CADacomb/Animation/Skeleton/Skeleton.cpp"
    "Source/CADacomb/Animation/Skeleton/SkeletonPose.h"
    "Source/CADacomb/Animation/Skeleton/SkeletonPose.cpp"
)
source_group("Source/Animation/Skeleton" FILES ${Animation_Skeleton_Files})

set(Animation_KeyframeAnimation_Files
    "Source/CADacomb/Animation/KeyframeAnimation/AnimationClip.h"
    "Source/CADacomb/Animation/KeyframeAnimation/AnimationClip.cpp"
    "Source/CADacomb/Animation/KeyframeAnimation/InterpolationMode.h"
)
source_group("Source/Animation/KeyframeAnimation" FILES ${Animation_KeyframeAnimation_Files})

set(Animation_KeyframeAnimation_Track_Files
    "Source/CADacomb/Animation/KeyframeAnimation/Track/JointTrack.h"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/JointTrack.cpp"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/QuatKeyframe.h"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/QuatKeyframe.cpp"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/QuatTrack.h"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/QuatTrack.cpp"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/Vec3Keyframe.h"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/Vec3Keyframe.cpp"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/Vec3Track.h"
    "Source/CADacomb/Animation/KeyframeAnimation/Track/Vec3Track.cpp"
)
source_group("Source/Animation/KeyframeAnimation/Track" FILES ${Animation_KeyframeAnimation_Track_Files})

set(Animation_Skinning_Files
    "Source/CADacomb/Animation/Skinning/TriangulationSkinning.h"
    "Source/CADacomb/Animation/Skinning/TriangulationSkinning.cpp"
    "Source/CADacomb/Animation/Skinning/VertexSkinWeights.h"
    "Source/CADacomb/Animation/Skinning/VertexSkinWeights.cpp"
)
source_group("Source/Animation/Skinning" FILES ${Animation_Skinning_Files})

set(Texture_Files
    "Source/CADacomb/Texture/Texture.h"
    "Source/CADacomb/Texture/Texture.cpp"
    "Source/CADacomb/Texture/TextureColorSpace.h"
    "Source/CADacomb/Texture/TextureFilterMode.h"
    "Source/CADacomb/Texture/TextureWrapMode.h"
)
source_group("Source/Texture" FILES ${Texture_Files})

set(Texture_Mapping_Files
    "Source/CADacomb/Texture/Mapping/TriangulationUVs.h"
    "Source/CADacomb/Texture/Mapping/TriangulationUVs.cpp"
)
source_group("Source/Texture/Mapping" FILES ${Texture_Mapping_Files})

set(VectorGraphics_Data_Files
    "Source/CADacomb/VectorGraphics/Data/VectorBounds.h"
    "Source/CADacomb/VectorGraphics/Data/VectorBounds.cpp"
    "Source/CADacomb/VectorGraphics/Data/VectorElement.h"
    "Source/CADacomb/VectorGraphics/Data/VectorElement.cpp"
    "Source/CADacomb/VectorGraphics/Data/VectorElementType.h"
    "Source/CADacomb/VectorGraphics/Data/VectorFillRule.h"
    "Source/CADacomb/VectorGraphics/Data/VectorGraphics.h"
    "Source/CADacomb/VectorGraphics/Data/VectorGraphics.cpp"
    "Source/CADacomb/VectorGraphics/Data/VectorGroup.h"
    "Source/CADacomb/VectorGraphics/Data/VectorGroup.cpp"
    "Source/CADacomb/VectorGraphics/Data/VectorStyle.h"
    "Source/CADacomb/VectorGraphics/Data/VectorStyle.cpp"
    "Source/CADacomb/VectorGraphics/Data/VectorText.h"
    "Source/CADacomb/VectorGraphics/Data/VectorText.cpp"
)
source_group("Source/VectorGraphics/Data" FILES ${VectorGraphics_Data_Files})

set(VectorGraphics_Data_Path_Files
    "Source/CADacomb/VectorGraphics/Data/Path/VectorPath.h"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorPath.cpp"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorSegment.h"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorSegment.cpp"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorSegmentType.h"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorSubpath.h"
    "Source/CADacomb/VectorGraphics/Data/Path/VectorSubpath.cpp"
)
source_group("Source/VectorGraphics/Data/Path" FILES ${VectorGraphics_Data_Path_Files})

set(VectorGraphics_Svg_Files
    "Source/CADacomb/VectorGraphics/Svg/SvgPathParser.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgPathParser.cpp"
    "Source/CADacomb/VectorGraphics/Svg/SvgReader.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgReader.cpp"
    "Source/CADacomb/VectorGraphics/Svg/SvgStyleParser.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgStyleParser.cpp"
    "Source/CADacomb/VectorGraphics/Svg/SvgWriter.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgWriter.cpp"
    "Source/CADacomb/VectorGraphics/Svg/SvgXmlNode.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgXmlNode.cpp"
    "Source/CADacomb/VectorGraphics/Svg/SvgXmlParser.h"
    "Source/CADacomb/VectorGraphics/Svg/SvgXmlParser.cpp"
)
source_group("Source/VectorGraphics/Svg" FILES ${VectorGraphics_Svg_Files})

set(VectorGraphics_Rasterizer_Files
    "Source/CADacomb/VectorGraphics/Rasterizer/VectorGraphicsRasterizer.h"
    "Source/CADacomb/VectorGraphics/Rasterizer/VectorGraphicsRasterizer.cpp"
)
source_group("Source/VectorGraphics/Rasterizer" FILES ${VectorGraphics_Rasterizer_Files})

set(IO_Files
    "Source/CADacomb/IO/FbxReader.h"
    "Source/CADacomb/IO/FbxReader.cpp"
    "Source/CADacomb/IO/FbxSceneData.h"
    "Source/CADacomb/IO/FbxSceneData.cpp"
)
source_group("Source/IO" FILES ${IO_Files})

set(Physics_Files
    "Source/CADacomb/Physics/README.md"
    "Source/CADacomb/Physics/SoftBodyMode.h"
)
source_group("Source/Physics" FILES ${Physics_Files})

set(Physics_Interface_Files
    "Source/CADacomb/Physics/Interface/Joint.h"
    "Source/CADacomb/Physics/Interface/Joint.cpp"
    "Source/CADacomb/Physics/Interface/Physics.h"
    "Source/CADacomb/Physics/Interface/Physics.cpp"
    "Source/CADacomb/Physics/Interface/RigidBody.h"
    "Source/CADacomb/Physics/Interface/RigidBody.cpp"
    "Source/CADacomb/Physics/Interface/SoftBody.h"
    "Source/CADacomb/Physics/Interface/SoftBody.cpp"
)
source_group("Source/Physics/Interface" FILES ${Physics_Interface_Files})

set(Physics_Joint_Files
    "Source/CADacomb/Physics/Joint/HardLimit.h"
    "Source/CADacomb/Physics/Joint/HardLimit.cpp"
    "Source/CADacomb/Physics/Joint/JointAxis.h"
    "Source/CADacomb/Physics/Joint/JointAxis.cpp"
    "Source/CADacomb/Physics/Joint/JointAxisFeedback.h"
    "Source/CADacomb/Physics/Joint/JointAxisFeedback.cpp"
    "Source/CADacomb/Physics/Joint/JointBreakConfig.h"
    "Source/CADacomb/Physics/Joint/JointBreakConfig.cpp"
    "Source/CADacomb/Physics/Joint/JointDofMode.h"
    "Source/CADacomb/Physics/Joint/JointDofMode.cpp"
    "Source/CADacomb/Physics/Joint/JointMotor.h"
    "Source/CADacomb/Physics/Joint/JointMotor.cpp"
    "Source/CADacomb/Physics/Joint/JointMotorMode.h"
    "Source/CADacomb/Physics/Joint/JointMotorMode.cpp"
    "Source/CADacomb/Physics/Joint/JointPreset.h"
    "Source/CADacomb/Physics/Joint/JointPreset.cpp"
    "Source/CADacomb/Physics/Joint/JointSwingType.h"
    "Source/CADacomb/Physics/Joint/JointSwingType.cpp"
    "Source/CADacomb/Physics/Joint/SoftLimit.h"
    "Source/CADacomb/Physics/Joint/SoftLimit.cpp"
)
source_group("Source/Physics/Joint" FILES ${Physics_Joint_Files})

set(Physics_Jolt_Files
    "Source/CADacomb/Physics/Jolt/JointJ.h"
    "Source/CADacomb/Physics/Jolt/JointJ.cpp"
    "Source/CADacomb/Physics/Jolt/PhysicsJ.h"
    "Source/CADacomb/Physics/Jolt/PhysicsJ.cpp"
    "Source/CADacomb/Physics/Jolt/RigidBodyJ.h"
    "Source/CADacomb/Physics/Jolt/RigidBodyJ.cpp"
    "Source/CADacomb/Physics/Jolt/SoftBodyJ.h"
    "Source/CADacomb/Physics/Jolt/SoftBodyJ.cpp"
    "Source/CADacomb/Physics/Jolt/SVOShapeJ.h"
    "Source/CADacomb/Physics/Jolt/SVOShapeJ.cpp"
)
source_group("Source/Physics/Jolt" FILES ${Physics_Jolt_Files})

set(Physics_Jolt_Filter_Files
    "Source/CADacomb/Physics/Jolt/Filter/BroadPhaseLayerInterfaceJ.h"
    "Source/CADacomb/Physics/Jolt/Filter/BroadPhaseLayerInterfaceJ.cpp"
    "Source/CADacomb/Physics/Jolt/Filter/ObjectLayerPairFilterJ.h"
    "Source/CADacomb/Physics/Jolt/Filter/ObjectLayerPairFilterJ.cpp"
    "Source/CADacomb/Physics/Jolt/Filter/ObjectVsBroadPhaseLayerFilterJ.h"
    "Source/CADacomb/Physics/Jolt/Filter/ObjectVsBroadPhaseLayerFilterJ.cpp"
)
source_group("Source/Physics/Jolt/Filter" FILES ${Physics_Jolt_Filter_Files})

set(Physics_Jolt_SoftBody_Files
    "Source/CADacomb/Physics/Jolt/SoftBody/BalloonSoftBodyBuilderJ.h"
    "Source/CADacomb/Physics/Jolt/SoftBody/BalloonSoftBodyBuilderJ.cpp"
    "Source/CADacomb/Physics/Jolt/SoftBody/InternalStrutsSoftBodyBuilderJ.h"
    "Source/CADacomb/Physics/Jolt/SoftBody/InternalStrutsSoftBodyBuilderJ.cpp"
    "Source/CADacomb/Physics/Jolt/SoftBody/SoftBodyBuilderJ.h"
    "Source/CADacomb/Physics/Jolt/SoftBody/SoftBodyBuilderJ.cpp"
    "Source/CADacomb/Physics/Jolt/SoftBody/VolumetricSoftBodyBuilderJ.h"
    "Source/CADacomb/Physics/Jolt/SoftBody/VolumetricSoftBodyBuilderJ.cpp"
)
source_group("Source/Physics/Jolt/SoftBody" FILES ${Physics_Jolt_SoftBody_Files})

set(Binary_Files
    "Source/CADacomb/Binary/base64.h"
    "Source/CADacomb/Binary/base64.cpp"
    "Source/CADacomb/Binary/BinaryReader.h"
    "Source/CADacomb/Binary/BinaryReader.cpp"
    "Source/CADacomb/Binary/BinaryWriter.h"
    "Source/CADacomb/Binary/BinaryWriter.cpp"
    "Source/CADacomb/Binary/BufferRange.h"
    "Source/CADacomb/Binary/BufferRange.cpp"
    "Source/CADacomb/Binary/BufferSpan.h"
    "Source/CADacomb/Binary/BufferSpan.cpp"
    "Source/CADacomb/Binary/DefragmentationBuffer.h"
    "Source/CADacomb/Binary/DefragmentationBuffer.cpp"
)
source_group("Source/Binary" FILES ${Binary_Files})

set(Binary_Storage_Files
    "Source/CADacomb/Binary/Storage/DirectoryResourceStore.h"
    "Source/CADacomb/Binary/Storage/DirectoryResourceStore.cpp"
    "Source/CADacomb/Binary/Storage/MemoryResourceStore.h"
    "Source/CADacomb/Binary/Storage/MemoryResourceStore.cpp"
    "Source/CADacomb/Binary/Storage/ResourceStore.h"
    "Source/CADacomb/Binary/Storage/ResourceStore.cpp"
    "Source/CADacomb/Binary/Storage/ZipResourceStore.h"
    "Source/CADacomb/Binary/Storage/ZipResourceStore.cpp"
)
source_group("Source/Binary/Storage" FILES ${Binary_Storage_Files})

set(Util_Compression_Files
    "Source/CADacomb/Util/Compression/Compression.h"
    "Source/CADacomb/Util/Compression/Compression.cpp"
    "Source/CADacomb/Util/Compression/MinizCompression.h"
    "Source/CADacomb/Util/Compression/MinizCompression.cpp"
)
source_group("Source/Util/Compression" FILES ${Util_Compression_Files})

set(Util_Files
    "Source/CADacomb/Util/AABB3.h"
    "Source/CADacomb/Util/AABB3.cpp"
    "Source/CADacomb/Util/GUID.h"
    "Source/CADacomb/Util/GUID.cpp"
    "Source/CADacomb/Util/PagedVector.h"
    "Source/CADacomb/Util/PagedVector.cpp"
    "Source/CADacomb/Util/ProgressBar.h"
    "Source/CADacomb/Util/ProgressBar.cpp"
    "Source/CADacomb/Util/Ray.h"
    "Source/CADacomb/Util/Ray.cpp"
)
source_group("Source/Util" FILES ${Util_Files})

set(Scene_Asset_Files
    "Source/CADacomb/Scene/Asset/Asset.h"
    "Source/CADacomb/Scene/Asset/Asset.cpp"
    "Source/CADacomb/Scene/Asset/AssetFactory.h"
    "Source/CADacomb/Scene/Asset/AssetFactory.cpp"
    "Source/CADacomb/Scene/Asset/AssetRegistry.h"
    "Source/CADacomb/Scene/Asset/AssetRegistry.cpp"
    "Source/CADacomb/Scene/Asset/UndoSnapshot.h"
    "Source/CADacomb/Scene/Asset/UndoSnapshot.cpp"
)
source_group("Source/Scene/Asset" FILES ${Scene_Asset_Files})

set(SceneGraph_Files
    "Source/CADacomb/Scene/SceneGraph/ConnectionMode.h"
    "Source/CADacomb/Scene/SceneGraph/ConnectionMode.cpp"
    "Source/CADacomb/Scene/SceneGraph/PortConnection.h"
    "Source/CADacomb/Scene/SceneGraph/PortConnection.cpp"
    "Source/CADacomb/Scene/SceneGraph/SceneGraph.h"
    "Source/CADacomb/Scene/SceneGraph/SceneGraph.cpp"
    "Source/CADacomb/Scene/SceneGraph/SceneGraphSerialization.h"
    "Source/CADacomb/Scene/SceneGraph/SceneGraphSerialization.cpp"
    "Source/CADacomb/Scene/SceneGraph/SceneGraphValidation.h"
    "Source/CADacomb/Scene/SceneGraph/SceneGraphValidation.cpp"
    "Source/CADacomb/Scene/SceneGraph/SceneNode.h"
    "Source/CADacomb/Scene/SceneGraph/SceneNode.cpp"
)
source_group("Source/Scene/SceneGraph" FILES ${SceneGraph_Files})

set(SceneGraph_Port_Files
    "Source/CADacomb/Scene/SceneGraph/Port/BasePort.h"
    "Source/CADacomb/Scene/SceneGraph/Port/BasePort.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/FixedPort.h"
    "Source/CADacomb/Scene/SceneGraph/Port/FixedPort.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/OriginPort.h"
    "Source/CADacomb/Scene/SceneGraph/Port/OriginPort.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/Port.h"
    "Source/CADacomb/Scene/SceneGraph/Port/Port.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/PortColorRegistry.h"
    "Source/CADacomb/Scene/SceneGraph/Port/PortColorRegistry.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/PortFactory.h"
    "Source/CADacomb/Scene/SceneGraph/Port/PortFactory.cpp"
    "Source/CADacomb/Scene/SceneGraph/Port/PortGender.h"
    "Source/CADacomb/Scene/SceneGraph/Port/PortGender.cpp"
)
source_group("Source/Scene/SceneGraph/Port" FILES ${SceneGraph_Port_Files})

set(Formula_Files
    "Source/CADacomb/Formula/Formula.h"
    "Source/CADacomb/Formula/Formula.cpp"
    "Source/CADacomb/Formula/FormulaLuaEmitter.h"
    "Source/CADacomb/Formula/FormulaLuaEmitter.cpp"
    "Source/CADacomb/Formula/FormulaLuaEvaluator.h"
    "Source/CADacomb/Formula/FormulaLuaEvaluator.cpp"
    "Source/CADacomb/Formula/SlangToLuaTranspiler.h"
    "Source/CADacomb/Formula/SlangToLuaTranspiler.cpp"
)
source_group("Source/Formula" FILES ${Formula_Files})

set(SDF_Files
    "Source/CADacomb/SDF/Sdf.h"
    "Source/CADacomb/SDF/Sdf.cpp"
    "Source/CADacomb/SDF/SdfToSVOConverter.h"
    "Source/CADacomb/SDF/SdfToSVOConverter.cpp"
    "Source/CADacomb/SDF/SdfToTriangulationConverter.h"
    "Source/CADacomb/SDF/SdfToTriangulationConverter.cpp"
)
source_group("Source/SDF" FILES ${SDF_Files})

set(CAD_Curve_Files
    "Source/CADacomb/CAD/Curve/SplineSampler.h"
    "Source/CADacomb/CAD/Curve/SplineSampler.cpp"
)
source_group("Source/CAD/Curve" FILES ${CAD_Curve_Files})

set(CAD_Interface_Kernel_Files
    "Source/CADacomb/CAD/Interface/Kernel/CurveBuilder.h"
    "Source/CADacomb/CAD/Interface/Kernel/CurveBuilder.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/Kernel.h"
    "Source/CADacomb/CAD/Interface/Kernel/Kernel.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/ShapeBuilder.h"
    "Source/CADacomb/CAD/Interface/Kernel/ShapeBuilder.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/ShapeOperations.h"
    "Source/CADacomb/CAD/Interface/Kernel/ShapeOperations.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/StepIO.h"
    "Source/CADacomb/CAD/Interface/Kernel/StepIO.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/TessellationOptions.h"
    "Source/CADacomb/CAD/Interface/Kernel/TessellationOptions.cpp"
    "Source/CADacomb/CAD/Interface/Kernel/Tessellator.h"
    "Source/CADacomb/CAD/Interface/Kernel/Tessellator.cpp"
)
source_group("Source/CAD/Interface/Kernel" FILES ${CAD_Interface_Kernel_Files})

set(CAD_Interface_Topology_Files
    "Source/CADacomb/CAD/Interface/Topology/Compound.h"
    "Source/CADacomb/CAD/Interface/Topology/Compound.cpp"
    "Source/CADacomb/CAD/Interface/Topology/CompSolid.h"
    "Source/CADacomb/CAD/Interface/Topology/CompSolid.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Edge.h"
    "Source/CADacomb/CAD/Interface/Topology/Edge.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Face.h"
    "Source/CADacomb/CAD/Interface/Topology/Face.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Shape.h"
    "Source/CADacomb/CAD/Interface/Topology/Shape.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Shell.h"
    "Source/CADacomb/CAD/Interface/Topology/Shell.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Solid.h"
    "Source/CADacomb/CAD/Interface/Topology/Solid.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Vertex.h"
    "Source/CADacomb/CAD/Interface/Topology/Vertex.cpp"
    "Source/CADacomb/CAD/Interface/Topology/Wire.h"
    "Source/CADacomb/CAD/Interface/Topology/Wire.cpp"
)
source_group("Source/CAD/Interface/Topology" FILES ${CAD_Interface_Topology_Files})

set(CAD_Interface_Types_Files
    "Source/CADacomb/CAD/Interface/Types/CurveType.h"
    "Source/CADacomb/CAD/Interface/Types/Orientation.h"
    "Source/CADacomb/CAD/Interface/Types/ShapeType.h"
    "Source/CADacomb/CAD/Interface/Types/SurfaceType.h"
)
source_group("Source/CAD/Interface/Types" FILES ${CAD_Interface_Types_Files})

set(CAD_Sm_Kernel_Files
    "Source/CADacomb/CAD/Sm/Kernel/CurveBuilderSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/CurveBuilderSm.cpp"
    "Source/CADacomb/CAD/Sm/Kernel/KernelSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/KernelSm.cpp"
    "Source/CADacomb/CAD/Sm/Kernel/ShapeBuilderSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/ShapeBuilderSm.cpp"
    "Source/CADacomb/CAD/Sm/Kernel/ShapeOperationsSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/ShapeOperationsSm.cpp"
    "Source/CADacomb/CAD/Sm/Kernel/StepIOSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/StepIOSm.cpp"
    "Source/CADacomb/CAD/Sm/Kernel/TessellatorSm.h"
    "Source/CADacomb/CAD/Sm/Kernel/TessellatorSm.cpp"
)
source_group("Source/CAD/Sm/Kernel" FILES ${CAD_Sm_Kernel_Files})

set(CAD_Sm_Topology_Files
    "Source/CADacomb/CAD/Sm/Topology/BrepTransformSm.h"
    "Source/CADacomb/CAD/Sm/Topology/BrepTransformSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/CompoundSm.h"
    "Source/CADacomb/CAD/Sm/Topology/CompoundSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/CompSolidSm.h"
    "Source/CADacomb/CAD/Sm/Topology/CompSolidSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/EdgeSm.h"
    "Source/CADacomb/CAD/Sm/Topology/EdgeSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/FaceSm.h"
    "Source/CADacomb/CAD/Sm/Topology/FaceSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/ShellSm.h"
    "Source/CADacomb/CAD/Sm/Topology/ShellSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/SolidSm.h"
    "Source/CADacomb/CAD/Sm/Topology/SolidSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/VertexSm.h"
    "Source/CADacomb/CAD/Sm/Topology/VertexSm.cpp"
    "Source/CADacomb/CAD/Sm/Topology/WireSm.h"
    "Source/CADacomb/CAD/Sm/Topology/WireSm.cpp"
)
source_group("Source/CAD/Sm/Topology" FILES ${CAD_Sm_Topology_Files})

set(CAD_Sm_Step_Files
    "Source/CADacomb/CAD/Sm/Step/StepLoopEntrySm.h"
    "Source/CADacomb/CAD/Sm/Step/StepLoopEntrySm.cpp"
    "Source/CADacomb/CAD/Sm/Step/StepReaderSm.h"
    "Source/CADacomb/CAD/Sm/Step/StepReaderSm.cpp"
    "Source/CADacomb/CAD/Sm/Step/StepWriterSm.h"
    "Source/CADacomb/CAD/Sm/Step/StepWriterSm.cpp"
)
source_group("Source/CAD/Sm/Step" FILES ${CAD_Sm_Step_Files})

set(CAD_Conversion_Boundary_Files
    "Source/CADacomb/CAD/Conversion/Boundary/BoundaryChainRefiner.h"
    "Source/CADacomb/CAD/Conversion/Boundary/BoundaryChainRefiner.cpp"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterBoundaryChain.h"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterBoundaryChain.cpp"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterBoundaryGraph.h"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterBoundaryGraph.cpp"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterLoopReference.h"
    "Source/CADacomb/CAD/Conversion/Boundary/ClusterLoopReference.cpp"
)
source_group("Source/CAD/Conversion/Boundary" FILES ${CAD_Conversion_Boundary_Files})

set(CAD_Conversion_SurfaceFit_Files
    "Source/CADacomb/CAD/Conversion/SurfaceFit/ConeSurfaceFit.h"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/ConeSurfaceFit.cpp"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/CylinderSurfaceFit.h"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/CylinderSurfaceFit.cpp"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/NurbsSurfaceFit.h"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/NurbsSurfaceFit.cpp"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/PlanarSurfaceFit.h"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/PlanarSurfaceFit.cpp"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/SphereSurfaceFit.h"
    "Source/CADacomb/CAD/Conversion/SurfaceFit/SphereSurfaceFit.cpp"
)
source_group("Source/CAD/Conversion/SurfaceFit" FILES ${CAD_Conversion_SurfaceFit_Files})

set(CAD_Conversion_Files
    "Source/CADacomb/CAD/Conversion/ClusterToCadConverter.h"
    "Source/CADacomb/CAD/Conversion/ClusterToCadConverter.cpp"
    "Source/CADacomb/CAD/Conversion/NaiveMeshToCadConverter.h"
    "Source/CADacomb/CAD/Conversion/NaiveMeshToCadConverter.cpp"
)
source_group("Source/CAD/Conversion" FILES ${CAD_Conversion_Files})

set(CAD_Step_Files
    "Source/CADacomb/CAD/Step/StepArgument.h"
    "Source/CADacomb/CAD/Step/StepArgument.cpp"
    "Source/CADacomb/CAD/Step/StepArgumentType.h"
    "Source/CADacomb/CAD/Step/StepDocument.h"
    "Source/CADacomb/CAD/Step/StepDocument.cpp"
    "Source/CADacomb/CAD/Step/StepEntityBuffer.h"
    "Source/CADacomb/CAD/Step/StepEntityBuffer.cpp"
    "Source/CADacomb/CAD/Step/StepParser.h"
    "Source/CADacomb/CAD/Step/StepParser.cpp"
    "Source/CADacomb/CAD/Step/StepSurfaceNormalInfo.h"
    "Source/CADacomb/CAD/Step/StepSurfaceNormalInfo.cpp"
)
source_group("Source/CAD/Step" FILES ${CAD_Step_Files})

set(Triangle_Files
    "Source/CADacomb/Triangle/BaseShapeGenerator.h"
    "Source/CADacomb/Triangle/BaseShapeGenerator.cpp"
    "Source/CADacomb/Triangle/Clustering.h"
    "Source/CADacomb/Triangle/Clustering.cpp"
    "Source/CADacomb/Triangle/EdgeCollapseCandidate.h"
    "Source/CADacomb/Triangle/EdgeCollapseCandidate.cpp"
    "Source/CADacomb/Triangle/MeshSimplifier.h"
    "Source/CADacomb/Triangle/MeshSimplifier.cpp"
    "Source/CADacomb/Triangle/SimplificationTriangle.h"
    "Source/CADacomb/Triangle/SimplificationTriangle.cpp"
    "Source/CADacomb/Triangle/Triangulation.h"
    "Source/CADacomb/Triangle/Triangulation.cpp"
)
source_group("Source/Triangle" FILES ${Triangle_Files})

set(Triangle_HalfEdge_Files
    "Source/CADacomb/Triangle/HalfEdge/HalfEdge.h"
    "Source/CADacomb/Triangle/HalfEdge/HalfEdge.cpp"
    "Source/CADacomb/Triangle/HalfEdge/HalfEdgeHealth.h"
    "Source/CADacomb/Triangle/HalfEdge/HalfEdgeHealth.cpp"
    "Source/CADacomb/Triangle/HalfEdge/mesh2halfedge.h"
    "Source/CADacomb/Triangle/HalfEdge/mesh2halfedge.cpp"
)
source_group("Source/Triangle/HalfEdge" FILES ${Triangle_HalfEdge_Files})

set(Triangle_Util_Files
    "Source/CADacomb/Triangle/Util/STLWriter.h"
    "Source/CADacomb/Triangle/Util/STLWriter.cpp"
)
source_group("Source/Triangle/Util" FILES ${Triangle_Util_Files})


set(Volume_BrickSVO_Files
    "Source/CADacomb/Volume/BrickSVO/IBrickSVO.h"
    "Source/CADacomb/Volume/BrickSVO/IBrickSVO.cpp"
    "Source/CADacomb/Volume/BrickSVO/BrickSVONode.h"
    "Source/CADacomb/Volume/BrickSVO/BrickSVONode.cpp"
    "Source/CADacomb/Volume/BrickSVO/Brick.h"
    "Source/CADacomb/Volume/BrickSVO/Brick.cpp"
    "Source/CADacomb/Volume/BrickSVO/BrickSVO.h"
    "Source/CADacomb/Volume/BrickSVO/BrickSVO.cpp"
)
source_group("Source/Volume/BrickSVO" FILES ${Volume_BrickSVO_Files})

set(Volume_Flat_Files
    "Source/CADacomb/Volume/Flat/BinaryVolume.h"
    "Source/CADacomb/Volume/Flat/BinaryVolume.cpp"
    "Source/CADacomb/Volume/Flat/IVec3Compare.h"
    "Source/CADacomb/Volume/Flat/IVec3Compare.cpp"
    "Source/CADacomb/Volume/Flat/BlockyVoxelTriangulation.h"
    "Source/CADacomb/Volume/Flat/BlockyVoxelTriangulation.cpp"
    "Source/CADacomb/Volume/Flat/MarchingCubes.h"
    "Source/CADacomb/Volume/Flat/MarchingCubes.cpp"
    "Source/CADacomb/Volume/Flat/SurfaceNets.h"
    "Source/CADacomb/Volume/Flat/SurfaceNets.cpp"
    "Source/CADacomb/Volume/Flat/Voxelizer.h"
    "Source/CADacomb/Volume/Flat/Voxelizer.cpp"
)
source_group("Source/Volume/Flat" FILES ${Volume_Flat_Files})

set(Volume_MagicaVox_Chunk_Files
    "Source/CADacomb/Volume/MagicaVox/Chunk/Chunk.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Chunk.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/ChunkFactory.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/ChunkFactory.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/ChunkMAIN.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/ChunkMAIN.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/UnkownChunk.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/UnkownChunk.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Color.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Color.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Voxel.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Voxel.cpp"
)
source_group("Source/Volume/MagicaVox/Chunk" FILES ${Volume_MagicaVox_Chunk_Files})

set(Volume_MagicaVox_Chunk_Model_Files
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkMATL.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkMATL.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkPACK.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkPACK.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkRGBA.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkRGBA.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkSIZE.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkSIZE.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkXYZI.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Model/ChunkXYZI.cpp"
)
source_group("Source/Volume/MagicaVox/Chunk/Model" FILES ${Volume_MagicaVox_Chunk_Model_Files})

set(Volume_MagicaVox_Chunk_Scene_Files
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunkLAYR.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunkLAYR.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknGRP.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknGRP.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknSHP.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknSHP.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknTRN.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Scene/ChunknTRN.cpp"
)
source_group("Source/Volume/MagicaVox/Chunk/Scene" FILES ${Volume_MagicaVox_Chunk_Scene_Files})

set(Volume_MagicaVox_Chunk_Render_Files
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkNOTE.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkNOTE.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkRCAM.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkRCAM.cpp"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkrOBJ.h"
    "Source/CADacomb/Volume/MagicaVox/Chunk/Render/ChunkrOBJ.cpp"
)
source_group("Source/Volume/MagicaVox/Chunk/Render" FILES ${Volume_MagicaVox_Chunk_Render_Files})

set(Volume_MagicaVox_IO
    "Source/CADacomb/Volume/MagicaVox/IO/Reader.h"
    "Source/CADacomb/Volume/MagicaVox/IO/Reader.cpp"
    "Source/CADacomb/Volume/MagicaVox/IO/Rotation.h"
    "Source/CADacomb/Volume/MagicaVox/IO/Rotation.cpp"
    "Source/CADacomb/Volume/MagicaVox/IO/Writer.h"
    "Source/CADacomb/Volume/MagicaVox/IO/Writer.cpp"
)
source_group("Source/Volume/MagicaVox/IO" FILES ${Volume_MagicaVox_IO})

set(Volume_MagicaVox_Files
    "Source/CADacomb/Volume/MagicaVox/VoxFile.h"
    "Source/CADacomb/Volume/MagicaVox/VoxFile.cpp"
    "Source/CADacomb/Volume/MagicaVox/VoxFileRaw.h"
    "Source/CADacomb/Volume/MagicaVox/VoxFileRaw.cpp"
)
source_group("Source/Volume/MagicaVox" FILES ${Volume_MagicaVox_Files})

set(Volume_MergeStrategy_Files
    "Source/CADacomb/Volume/MergeStrategy/MergeStrategy.h"
    "Source/CADacomb/Volume/MergeStrategy/MergeStrategy.cpp"
    "Source/CADacomb/Volume/MergeStrategy/MergeStrategyType.h"
    "Source/CADacomb/Volume/MergeStrategy/MergeStrategyType.cpp"
    "Source/CADacomb/Volume/MergeStrategy/MeanMergeStrategy.h"
    "Source/CADacomb/Volume/MergeStrategy/MeanMergeStrategy.cpp"
    "Source/CADacomb/Volume/MergeStrategy/MostPrevalentMergeStrategy.h"
    "Source/CADacomb/Volume/MergeStrategy/MostPrevalentMergeStrategy.cpp"
    "Source/CADacomb/Volume/MergeStrategy/MostPrevalentExceptMergeStrategy.h"
    "Source/CADacomb/Volume/MergeStrategy/MostPrevalentExceptMergeStrategy.cpp"
)
source_group("Source/Volume/MergeStrategy" FILES ${Volume_MergeStrategy_Files})

set(Volume_SVO_Files
    "Source/CADacomb/Volume/SVO/AnySVO.h"
    "Source/CADacomb/Volume/SVO/AnySVO.cpp"
    "Source/CADacomb/Volume/SVO/Datatype.h"
    "Source/CADacomb/Volume/SVO/Datatype.cpp"
    "Source/CADacomb/Volume/SVO/SVONode.h"
    "Source/CADacomb/Volume/SVO/SVOResult.h"
    "Source/CADacomb/Volume/SVO/SVOResult.cpp"
    "Source/CADacomb/Volume/SVO/SVOAxis.h"
    "Source/CADacomb/Volume/SVO/SVO.h"
    "Source/CADacomb/Volume/SVO/SVO.cpp"
    "Source/CADacomb/Volume/SVO/SVOFile.h"
    "Source/CADacomb/Volume/SVO/SVOFile.cpp"
)
source_group("Source/Volume/SVO" FILES ${Volume_SVO_Files})

set(Volume_SVO_Query_Files
    "Source/CADacomb/Volume/SVO/Query/SVOColliderQuery.h"
    "Source/CADacomb/Volume/SVO/Query/SVOColliderQuery.cpp"
    "Source/CADacomb/Volume/SVO/Query/SVODualNode.h"
    "Source/CADacomb/Volume/SVO/Query/SVODualTraversal.h"
    "Source/CADacomb/Volume/SVO/Query/SVODualTraversal.cpp"
    "Source/CADacomb/Volume/SVO/Query/SVOMassProperties.h"
    "Source/CADacomb/Volume/SVO/Query/SVOMassProperties.cpp"
)
source_group("Source/Volume/SVO/Query" FILES ${Volume_SVO_Query_Files})

set(Volume_SVO_Blocky_Files
    "Source/CADacomb/Volume/SVO/Blocky/SVOBlockyOptions.h"
    "Source/CADacomb/Volume/SVO/Blocky/SVOBlockyOptions.cpp"
    "Source/CADacomb/Volume/SVO/Blocky/SVOBlockyTriangulation.h"
    "Source/CADacomb/Volume/SVO/Blocky/SVOBlockyTriangulation.cpp"
)
source_group("Source/Volume/SVO/Blocky" FILES ${Volume_SVO_Blocky_Files})

set(Volume_SVO_Generator_Files
    "Source/CADacomb/Volume/SVO/Generator/BinaryVolumeToSVO.h"
    "Source/CADacomb/Volume/SVO/Generator/BinaryVolumeToSVO.cpp"
    "Source/CADacomb/Volume/SVO/Generator/LandscapeConfig.h"
    "Source/CADacomb/Volume/SVO/Generator/LandscapeConfig.cpp"
    "Source/CADacomb/Volume/SVO/Generator/SVOLandscapeGenerator.h"
    "Source/CADacomb/Volume/SVO/Generator/SVOLandscapeGenerator.cpp"
    "Source/CADacomb/Volume/SVO/Generator/SVOVoxelizer.h"
    "Source/CADacomb/Volume/SVO/Generator/SVOVoxelizer.cpp"
)
source_group("Source/Volume/SVO/Generator" FILES ${Volume_SVO_Generator_Files})

set(Volume_SVOMesher_Files
    "Source/CADacomb/Volume/SVOMesher/README.md"
    "Source/CADacomb/Volume/SVOMesher/PackedQuad.h"
    "Source/CADacomb/Volume/SVOMesher/PackedQuad.cpp"
    "Source/CADacomb/Volume/SVOMesher/MeshChunk.h"
    "Source/CADacomb/Volume/SVOMesher/MeshChunk.cpp"
    "Source/CADacomb/Volume/SVOMesher/SVOMesherOptions.h"
    "Source/CADacomb/Volume/SVOMesher/SVOMesherOptions.cpp"
    "Source/CADacomb/Volume/SVOMesher/SVOCPUMesher.h"
    "Source/CADacomb/Volume/SVOMesher/SVOCPUMesher.cpp"
)
source_group("Source/Volume/SVOMesher" FILES ${Volume_SVOMesher_Files})

set(Volume_LODStrategy_Files
    "Source/CADacomb/Volume/LODStrategy/CapacityTargetLODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/CapacityTargetLODStrategy.cpp"
    "Source/CADacomb/Volume/LODStrategy/DistanceBandLODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/DistanceBandLODStrategy.cpp"
    "Source/CADacomb/Volume/LODStrategy/FixedLODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/FixedLODStrategy.cpp"
    "Source/CADacomb/Volume/LODStrategy/FrustumAdaptiveLODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/FrustumAdaptiveLODStrategy.cpp"
    "Source/CADacomb/Volume/LODStrategy/LODDecision.h"
    "Source/CADacomb/Volume/LODStrategy/LODDecision.cpp"
    "Source/CADacomb/Volume/LODStrategy/LODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/LODStrategy.cpp"
    "Source/CADacomb/Volume/LODStrategy/SceneData.h"
    "Source/CADacomb/Volume/LODStrategy/SceneData.cpp"
    "Source/CADacomb/Volume/LODStrategy/ScreenSpaceLODStrategy.h"
    "Source/CADacomb/Volume/LODStrategy/ScreenSpaceLODStrategy.cpp"
)
source_group("Source/Volume/LODStrategy" FILES ${Volume_LODStrategy_Files})

set(Interpolation_Files
    "Source/CADacomb/Interpolation/InterpolationCurve.h"
     "Source/CADacomb/Interpolation/ColorInterpolation.h"
     "Source/CADacomb/Interpolation/GradientStop.h"
     "Source/CADacomb/Interpolation/CurveInterpolator.h"
     "Source/CADacomb/Interpolation/CurveInterpolator.cpp"
     "Source/CADacomb/Interpolation/Color.h"
     "Source/CADacomb/Interpolation/Color.cpp"
     "Source/CADacomb/Interpolation/Gradient.h"
     "Source/CADacomb/Interpolation/Gradient.cpp"
     "Source/CADacomb/Interpolation/ColorGradient.h"
     "Source/CADacomb/Interpolation/ColorGradient.cpp"
)
source_group("Source/Interpolation" FILES ${Interpolation_Files})

set(ALL_FILES
    ${Animation_Files}
    ${Animation_Skeleton_Files}
    ${Animation_KeyframeAnimation_Files}
    ${Animation_KeyframeAnimation_Track_Files}
    ${Animation_Skinning_Files}
    ${Interpolation_Files}
    ${Texture_Files}
    ${Texture_Mapping_Files}
    ${VectorGraphics_Data_Files}
    ${VectorGraphics_Data_Path_Files}
    ${VectorGraphics_Svg_Files}
    ${VectorGraphics_Rasterizer_Files}
    ${IO_Files}
    ${Physics_Files}
    ${Physics_Interface_Files}
    ${Physics_Joint_Files}
    ${Physics_Jolt_Files}
    ${Physics_Jolt_Filter_Files}
    ${Physics_Jolt_SoftBody_Files}
    ${Binary_Files}
    ${Binary_Storage_Files}
    ${Util_Compression_Files}
    ${Util_Files}
    ${Scene_Asset_Files}
    ${SceneGraph_Files}
    ${SceneGraph_Port_Files}
    ${Formula_Files}
    ${SDF_Files}
    ${CAD_Curve_Files}
    ${CAD_Interface_Kernel_Files}
    ${CAD_Interface_Topology_Files}
    ${CAD_Interface_Types_Files}
    ${CAD_Sm_Kernel_Files}
    ${CAD_Sm_Topology_Files}
    ${CAD_Sm_Step_Files}
    ${CAD_Conversion_Boundary_Files}
    ${CAD_Conversion_SurfaceFit_Files}
    ${CAD_Conversion_Files}
    ${CAD_Step_Files}
    ${Triangle_Files}
    ${Triangle_HalfEdge_Files}
    ${Triangle_Util_Files}
    ${Volume_BrickSVO_Files}
    ${Volume_Flat_Files}
    ${Volume_MergeStrategy_Files}
    ${Volume_MagicaVox_Chunk_Files}
    ${Volume_MagicaVox_Chunk_Model_Files}
    ${Volume_MagicaVox_Chunk_Scene_Files}
    ${Volume_MagicaVox_Chunk_Render_Files}
    ${Volume_MagicaVox_IO}
    ${Volume_MagicaVox_Files}
    ${Volume_SVO_Files}
    ${Volume_SVO_Query_Files}
    ${Volume_SVO_Blocky_Files}
    ${Volume_SVO_Generator_Files}
    ${Volume_SVOMesher_Files}
    ${Volume_LODStrategy_Files}
)

add_library(CADacomb ${ALL_FILES})
add_library(CADacomb::CADacomb ALIAS CADacomb)
set_property(TARGET CADacomb PROPERTY CXX_STANDARD 20)

target_link_libraries(CADacomb PUBLIC 
    glm::glm
    nlohmann_json::nlohmann_json
    smlib::sm_api
    smlib::smlib
    Jolt::Jolt
    ufbx::ufbx
    Polyglot::Polyglot
    miniz::miniz
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(CADacomb PUBLIC OpenMP::OpenMP_CXX)
endif()

target_include_directories(CADacomb
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/Source>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${Stb_INCLUDE_DIR}
)

install(TARGETS CADacomb
    EXPORT CADacombTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(DIRECTORY Source/ DESTINATION include
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

if(CADACOMB_BUILD_TESTS)
    find_package(Catch2 REQUIRED)

    set(Test_Source_Files
        "Source/CADacomb/testMain.cpp"
        ${ALL_FILES}
    )
    add_executable(CADacombTest ${Test_Source_Files})
    set_property(TARGET CADacombTest PROPERTY CXX_STANDARD 20)
    target_link_libraries(CADacombTest PUBLIC 
        Catch2::Catch2
        glm::glm
        nlohmann_json::nlohmann_json
        smlib::sm_api
        smlib::smlib
        Jolt::Jolt
        ufbx::ufbx
        Polyglot::Polyglot
        miniz::miniz
    )
    if(OpenMP_CXX_FOUND)
        target_link_libraries(CADacombTest PUBLIC OpenMP::OpenMP_CXX)
    endif()
    target_include_directories(CADacombTest
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/Source
        PRIVATE
            ${Stb_INCLUDE_DIR}
    )
    set_property(TARGET CADacombTest PROPERTY COMPILE_DEFINITIONS ISTESTPROJECT=1)

    include(CTest)
    include(Catch)
    catch_discover_tests(CADacombTest)
endif()
