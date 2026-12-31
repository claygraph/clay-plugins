# clay.text Third-Party Stack

This plugin vendors its text-mesh generation stack under `plugins/mesh/text/third_party/`.
It does not bundle application text fonts; text meshes are generated from
system fonts discovered at runtime or from an explicit user-provided font path.

Included libraries:

- `harfbuzz` `14.1.0`
  - Purpose: text shaping, kerning, ligatures, script-aware glyph selection
  - License: Old MIT-style / HarfBuzz license
  - License file: `third_party/harfbuzz/COPYING`
- `freetype` `2.13.3`
  - Purpose: font loading, metrics, glyph outline extraction
  - License: FreeType License or GPLv2
  - License file: `third_party/freetype/LICENSE.TXT`
- `clipper2` `1.5.4`
  - Purpose: contour cleanup and robust fill normalization before triangulation
  - License: Boost Software License 1.0
  - License file: `third_party/clipper2/LICENSE`
- `CDT` `1.4.4`
  - Purpose: constrained Delaunay triangulation for front/back text caps
  - License: MPL 2.0
  - License files:
    - `third_party/cdt/LICENSE`
    - `third_party/cdt/CDT/LICENSE`

Current usage in the plugin:

- HarfBuzz is built with optional external backends disabled so the shaping layer stays self-contained inside the plugin.
- FreeType optional system integrations for zlib, png, bzip2, and brotli are disabled in plugin CMake.
- Clipper2 is built from plugin-local sources as a private static library.
- CDT is consumed as a plugin-local header-only dependency.
- FreeType is intended to be used under the FreeType License (FTL) option for commercial redistribution.
- Because `CDT` is MPL 2.0, binary redistribution should be paired with source availability for the MPL-covered files.
