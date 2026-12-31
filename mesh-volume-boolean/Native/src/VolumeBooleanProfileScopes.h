#pragma once

namespace clay {

struct VolumeBooleanProfileScopeTag {
    const char* name = "";
    const char* category = "";
};

struct VolumeBooleanProfileCounterTag {
    const char* name = "";
    const char* category = "";
    const char* group = "";
};

struct ProfilerScope {
    explicit constexpr ProfilerScope(const VolumeBooleanProfileScopeTag&) noexcept {}
};

namespace VolumeBooleanProfileScopes {

inline constexpr VolumeBooleanProfileScopeTag Inputs{"VolumeInputSnapshots", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Compute{"VolumeCompute", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Grids{"VolumeGridAllocation", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag BVH{"VolumeBVHBuild", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Normals{"VolumeNormalsAndAdjacency", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Sampling{"VolumeDistanceSampling", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag FloodFill{"VolumeInteriorFloodFill", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Combine{"VolumeCSGCombine", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Extract{"VolumeSurfaceExtraction", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Cells{"VolumeCellSolve", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Merge{"VolumeVertexMerge", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Faces{"VolumeFaceAssembly", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Smooth{"VolumeSmoothing", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileScopeTag Convert{"VolumeDynamicMeshConstruction", "clay.volume_boolean"};
inline constexpr VolumeBooleanProfileCounterTag GridPoints{"VolumeGridPoints", "clay.volume_boolean", "Mesh/Volume Boolean"};
inline constexpr VolumeBooleanProfileCounterTag InputsCount{"VolumeInputs", "clay.volume_boolean", "Mesh/Volume Boolean"};

inline void Register() noexcept {}

} // namespace VolumeBooleanProfileScopes

} // namespace clay
