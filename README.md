# Official Open-Source Clay Graph Plugins (`clay-plugins`)

[![CI](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml/badge.svg)](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

First-party, MIT-licensed native C++20 extensions bundled with Clay Graph. Every plugin in this repository compiles strictly against [`claygraph/clay-sdk`](https://github.com/claygraph/clay-sdk) with zero proprietary core link dependencies — proving the public ABI and serving as copy-pasteable production references for studios and AI coding agents.

## Included Official Plugins

| Package ID | Directory | Host ABI Interfaces | Description |
| --- | --- | --- | --- |
| `clay.deformer.twist` | `deformer-twist/` | `clay.schema.v1`, `clay.deformer.v1`, `clay.scene.v1` | GPU-accelerated twist deformer built on the public Clay Graph C++20 Extension SDK. |
| `clay.mesh.laplacian_smooth` | `mesh-laplacian-smooth/` | `clay.mesh_op.v1` | Procedural mesh modifier performing iterative Laplacian vertex smoothing with optional boundary preservation via clay.mesh_op.v1. |
| `clay.rig.behavior_library` | `rig-behavior-library/` | `clay.rig_solver.v1` | Native rigging and kinematics solver library providing Two-Bone IK, Limb IK, Dense Chain IK, Chain Dynamics, Pole Angle Chain, Spline IK, and Transform Chain Blend via clay.rig_solver.v1. |
| `clay.tools.camera_target` | `tools-camera-target/` | `clay.tools.v1` | Interactive viewport tool for clicking any scene surface to set the selected camera's focus target via clay.tools.v1. |

## Building Standalone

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
