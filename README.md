# Official Open-Source Clay Graph Plugins (`clay-plugins`)

[![CI](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml/badge.svg)](https://github.com/claygraph/clay-plugins/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

First-party, MIT-licensed native C++20 extensions bundled with Clay Graph. Every plugin in this repository compiles strictly against [`claygraph/clay-sdk`](https://github.com/claygraph/clay-sdk) with zero proprietary core link dependencies — proving the public ABI and serving as copy-pasteable production references for studios and AI coding agents.

## Included Official MIT Plugins

| Package ID | Directory | Host ABI Interfaces | Description |
| --- | --- | --- | --- |
| `clay.deformer.twist` | `deformer-twist/` | `clay.schema.v1`, `clay.deformer.v1`, `clay.scene.v1` | Official MIT GPU-accelerated twist deformer built strictly on the public Clay Graph C++20 Extension SDK. |
| `clay.mesh.subdivide_smooth` | `mesh-subdivide-smooth/` | `clay.mesh_op.v1` | Official MIT procedural mesh operator performing midpoint quad subdivision and iterative Laplacian smoothing via clay.mesh_op.v1. |
| `clay.rig.rbf_pose_driver` | `rig-rbf-pose-driver/` | `clay.rig_solver.v1` | Official MIT Gaussian Radial Basis Function (RBF) pose-space corrective rig solver and C# behavior function via clay.rig_solver.v1. |
| `clay.retarget.ik_contact` | `retarget-ik-contact/` | `clay.retarget.v1` | Official MIT retarget post-solve modifier preventing ground penetration and compensating foot contact height via clay.retarget.v1. |
| `clay.anim.spring_overlap` | `anim-spring-overlap/` | `clay.anim_modifier.v1` | Official MIT stateful second-order spring-damper inertial follow-through Animation Mixer modifier via clay.anim_modifier.v1. |
| `clay.anim.foot_lock` | `anim-foot-lock/` | `clay.anim_modifier.v1` | Official MIT velocity-gated ground contact detection & foot-pinning Animation Mixer modifier via clay.anim_modifier.v1. |

## Building Standalone

```bash
git clone https://github.com/claygraph/clay-sdk.git
git clone https://github.com/claygraph/clay-plugins.git

cmake -S clay-plugins/mesh-subdivide-smooth -B build-subdivide -DCLAYGRAPH_SDK="$PWD/clay-sdk" -DCMAKE_BUILD_TYPE=Release
cmake --build build-subdivide --config Release
```

## Forking Inside Clay Graph

From Clay Graph's Settings → Extensions panel or via MCP:

```json
{"command": "ext.forkOfficial", "args": {"officialId": "clay.deformer.twist", "projectRoot": "/path/to/project"}}
```

Clay Graph copies the plugin into `<project>/Plugins/` with `"overridesOfficial": true` so you can modify, rebuild, and hot-reload it live.
