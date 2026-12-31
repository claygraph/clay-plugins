# Official Open-Source Clay Graph Plugins (`clay-plugins`)

[![CI](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml/badge.svg)](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

First-party open-source native C++20 extensions bundled with Clay Graph (21 shipping plugins). Every plugin in this repository compiles strictly against [`claygraph/clay-sdk`](https://github.com/claygraph/clay-sdk) with zero proprietary core link dependencies — proving the public Host ABI 1.0 surface and serving as forkable production references for studios and AI coding agents.

## Included Official Plugins (21)

| Package ID | Directory | Host ABI Interfaces | External OSS Deps | Description |
| --- | --- | --- | --- | --- |
| `clay.anim.modifiers` | `anim-modifiers/` | `clay.anim_modifier` | SDK only | Animation Mixer modifiers including Stop Motion stepped-hold time remapping. |
| `clay.deformer.alembic` | `deformer-alembic/` | `clay.schema`, `clay.deformer`, `clay.assets` | SDK only | GPU-accelerated Alembic cache deformer with streaming sample playback built on the Clay Graph Extension SDK. |
| `clay.deformer.blendshape` | `deformer-blendshape/` | `clay.schema`, `clay.deformer`, `clay.deformer.blendshape_data`, `clay.ui` | SDK only | GPU-accelerated UsdSkel blendshape and inbetween deformer built on the Clay Graph Extension SDK. |
| `clay.deformer.skin` | `deformer-skin/` | `clay.schema`, `clay.deformer`, `clay.deformer.skel_data`, `clay.commands`, `clay.ui` | SDK only | GPU-accelerated linear blend skinning deformer for UsdSkel meshes built on the Clay Graph Extension SDK. |
| `clay.deformer.twist` | `deformer-twist/` | `clay.schema`, `clay.deformer`, `clay.scene` | SDK only | GPU-accelerated twist deformer built on the Clay Graph Extension SDK. |
| `clay.io.mesh_formats` | `io-mesh-formats/` | `clay.io` | SDK only | Official Wavefront OBJ (+MTL), Stereolithography STL, Stanford PLY, and Object File Format OFF importers and exporters. |
| `clay.curves` | `mesh-curves/` | `clay.commands`, `clay.scene`, `clay.curves`, `clay.selection`, `clay.mesh_edit`, `clay.tools`, `clay.overlay`, `clay.ui` | SDK only | Interactive 3D spline creation and editing tools, curve resampling, curve inspector schema view, and curve manipulation commands. |
| `clay.mesh.laplacian_smooth` | `mesh-laplacian-smooth/` | `clay.mesh_op` | SDK only | Procedural mesh modifier performing iterative Laplacian vertex smoothing with optional boundary preservation. |
| `clay.mesh_modeling` | `mesh-modeling/` | `clay.commands`, `clay.scene`, `clay.selection`, `clay.mesh_edit`, `clay.spatial`, `clay.mesh_kernels`, `clay.tools`, `clay.viewport_domain`, `clay.overlay`, `clay.ui` | eigen3 | Polygon modeling commands, interactive viewport tools, contextual mesh actions, and authoring modals for extrude, bevel, cut, fill, bridge, shaping, cleanup, and normal workflows. |
| `clay.mesh_operators` | `mesh-operators/` | `clay.schema`, `clay.mesh_op`, `clay.mesh_edit`, `clay.mesh_kernels`, `clay.scene` | SDK only | Ordered procedural mesh operators (Mirror, Smooth, Reduce, Remesh, and Retopo) built on the public Clay Graph Extension SDK. |
| `clay.retopo` | `mesh-retopo/` | `clay.prim`, `clay.commands`, `clay.scene`, `clay.selection`, `clay.mesh_edit`, `clay.spatial`, `clay.tools`, `clay.overlay`, `clay.ui` | eigen3, cdt, geometry-central, instant-meshes | Persistent Retopo guide definitions, interactive surface retopology tool, and adaptive quad meshing built on the public Clay Graph Extension SDK. |
| `clay.surface_modeling` | `mesh-surface-modeling/` | `clay.commands`, `clay.scene`, `clay.curves`, `clay.selection`, `clay.mesh_edit`, `clay.mesh_kernels`, `clay.tools`, `clay.overlay`, `clay.ui` | SDK only | Curve-driven surface modeling commands, contextual curve actions, and live-preview viewport tools for Revolve, Loft, Sweep, Extrude Curve, and Patch. |
| `clay.text` | `mesh-text/` | `clay.schema`, `clay.mesh_op`, `clay.commands` | vendored | Procedural 3D text mesh generator with system font discovery, OpenType shaping, contour cleanup, and extrusion. |
| `clay.transfer` | `mesh-transfer/` | `clay.prim`, `clay.assets`, `clay.commands`, `clay.scene`, `clay.selection`, `clay.mesh_edit`, `clay.spatial`, `clay.texturing`, `clay.tools`, `clay.viewport_domain`, `clay.overlay`, `clay.ui` | eigen3 | Non-rigid landmark correspondence and vertex, normal, primvar, and texture transfer between polygon meshes. |
| `clay.volume_boolean` | `mesh-volume-boolean/` | `clay.schema`, `clay.mesh_op`, `clay.commands`, `clay.scene`, `clay.ui` | SDK only | Ordered signed-distance volume boolean mesh operator built on the Clay Graph Extension SDK. |
| `clay.retarget.modifiers` | `retarget-modifiers/` | `clay.retarget` | SDK only | Native retargeting plan-stage modifiers providing FK Rotation, FK Chain, IK Chain, Pelvis Transfer, Pelvis Offset IK, and Plant IK. |
| `clay.rig.behavior_library` | `rig-behavior-library/` | `clay.rig_solver` | SDK only | Native rigging and kinematics solver library providing Two-Bone IK, Limb IK, Dense Chain IK, Chain Dynamics, Pole Angle Chain, Spline IK, and Transform Chain Blend. |
| `clay.tools.camera_target` | `tools-camera-target/` | `clay.tools`, `clay.scene` | SDK only | Interactive viewport tool for clicking any scene surface to set the selected camera focus target. |
| `clay.primitives` | `tools-primitives/` | `clay.commands`, `clay.assets`, `clay.scene`, `clay.selection`, `clay.mesh_edit`, `clay.mesh_kernels`, `clay.tools`, `clay.ui` | SDK only | Parametric geometric primitives, mechanical hardware generators, bundled sample character assets, creation menu actions, and interactive viewport placement tools. |
| `clay.sculpting` | `tools-sculpting/` | `clay.mesh_edit`, `clay.spatial`, `clay.scene`, `clay.selection`, `clay.tools`, `clay.overlay` | eigen3, geometry-central | Interactive viewport sculpting and surface-dragging brush tools with exact geodesic falloff, tangent-surface sliding, and Laplacian relaxation. |
| `clay.selection_tools` | `tools-selection-tools/` | `clay.commands`, `clay.scene`, `clay.curves`, `clay.selection`, `clay.mesh_edit`, `clay.spatial`, `clay.tools`, `clay.overlay`, `clay.ui` | SDK only | Viewport selection tools (Select, Lasso, Brush Select), selection commands, and component selection actions. |

## Building Standalone

All 21 plugins are 100% self-contained offline (each OSS-backed plugin bundles its own minimal `third_party/` dependencies directly inside its plugin subdirectory for standalone & registry installs):

```bash
git clone https://github.com/claygraph/clay-sdk.git
git clone https://github.com/claygraph/clay-plugins.git

cmake -S clay-plugins/mesh-laplacian-smooth -B build-laplacian -DCLAYGRAPH_SDK="$PWD/clay-sdk" -DCMAKE_BUILD_TYPE=Release
cmake --build build-laplacian --config Release
```

## Forking Inside Clay Graph

From Clay Graph's Settings → Extensions panel or via MCP:

```json
{"command": "ext.forkOfficial", "args": {"officialId": "clay.deformer.twist", "projectRoot": "/path/to/project"}}
```

Clay Graph copies the plugin into `<project>/Plugins/` with `"overridesOfficial": true` so you can modify, rebuild, and hot-reload it live.
