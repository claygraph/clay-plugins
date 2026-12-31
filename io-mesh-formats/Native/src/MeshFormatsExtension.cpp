/**
 * @file MeshFormatsExtension.cpp
 * @brief Official Clay Graph mesh I/O plugin registering OBJ, STL, PLY, and OFF via clay.io.
 *
 * Zero Core/USD/third-party dependencies: uses only the public Clay Graph Extension SDK
 * (Host ABI 1.0) and the C++20 standard library.
 */
#include "ObjCodec.hpp"
#include "OffCodec.hpp"
#include "PlyCodec.hpp"
#include "StlCodec.hpp"

#include <clay_ext/clay_ext.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace {

using namespace clay::ext;
using namespace clay::ext::mesh_formats;

constexpr const char* kObjMetadataJson = R"json({
  "previewLayout": "flatArtifacts",
  "targetSpacePolicy": "userSelectable",
  "resourceTextureSlots": ["baseColor", "normal", "emissive"],
  "resourceMaterialsRequireMeshes": true,
  "resourcePathsAreUris": false,
  "capabilities": {
    "hierarchy": {
      "support": "converted",
      "description": "Hierarchy is flattened and transforms are baked.",
      "filterable": false
    },
    "meshes": {
      "support": "preserved",
      "description": "Static mesh geometry is preserved.",
      "filterable": true
    },
    "curves": {
      "support": "converted",
      "description": "Curves are exported as OBJ polylines.",
      "filterable": true
    },
    "materials": {
      "support": "converted",
      "description": "Materials are approximated through MTL.",
      "filterable": true
    },
    "textures": {
      "support": "converted",
      "description": "Material image references are exported.",
      "filterable": true
    },
    "skeletons": {
      "support": "unsupported",
      "description": "Skeletons are not exported.",
      "filterable": false
    },
    "skins": {
      "support": "unsupported",
      "description": "Skin bindings are stripped.",
      "filterable": false
    },
    "blendShapes": {
      "support": "unsupported",
      "description": "Blendshapes are not exported.",
      "filterable": false
    },
    "animations": {
      "support": "unsupported",
      "description": "Animation is not exported.",
      "filterable": false
    },
    "cameras": {
      "support": "unsupported",
      "description": "Cameras are not exported.",
      "filterable": false
    },
    "lights": {
      "support": "unsupported",
      "description": "Lights are not exported.",
      "filterable": false
    }
  }
})json";

constexpr const char* kObjOptionsJson = R"json({
  "options": [
    {
      "id": "geometry.writeNormals",
      "label": "Write Normals",
      "kind": "bool",
      "default": true,
      "section": "meshes",
      "condition": "meshesIncluded"
    },
    {
      "id": "geometry.triangulate",
      "label": "Triangulate",
      "kind": "bool",
      "default": false,
      "presentation": "unavailable",
      "description": "OBJ triangulation is not implemented yet."
    },
    {
      "id": "geometry.applyTransform",
      "label": "Bake Transforms",
      "kind": "bool",
      "default": true,
      "presentation": "hidden"
    },
    {
      "id": "textures.delivery",
      "label": "Delivery",
      "kind": "choice",
      "valueType": "int",
      "default": 1,
      "section": "textures",
      "condition": "texturesIncluded",
      "description": "Copy all images beside the export for portable delivery, or reference original files.",
      "choices": [
        { "value": 1, "label": "Copy" },
        { "value": 0, "label": "Reference" }
      ]
    },
    {
      "id": "textures.referencePaths",
      "label": "Paths",
      "kind": "choice",
      "valueType": "int",
      "default": 0,
      "section": "textures",
      "condition": "texturesIncluded",
      "prerequisiteOptionId": "textures.delivery",
      "prerequisiteOptionValue": 0,
      "prerequisiteValueType": "int",
      "choices": [
        { "value": 0, "label": "Relative" },
        { "value": 1, "label": "Absolute" }
      ]
    }
  ]
})json";

constexpr const char* kStlMetadataJson = R"json({
  "previewLayout": "flatArtifacts",
  "targetSpacePolicy": "userSelectable",
  "capabilities": {
    "hierarchy": {
      "support": "converted",
      "description": "Hierarchy is flattened and transforms are baked.",
      "filterable": false
    },
    "meshes": {
      "support": "converted",
      "description": "Mesh surfaces are triangulated.",
      "filterable": true
    },
    "curves": {
      "support": "unsupported",
      "description": "Curves are not exported.",
      "filterable": false
    },
    "materials": {
      "support": "unsupported",
      "description": "Materials are not exported.",
      "filterable": false
    },
    "textures": {
      "support": "unsupported",
      "description": "Textures are not exported.",
      "filterable": false
    },
    "skeletons": {
      "support": "unsupported",
      "description": "Skeletons are not exported.",
      "filterable": false
    },
    "skins": {
      "support": "unsupported",
      "description": "Skin bindings are stripped.",
      "filterable": false
    },
    "blendShapes": {
      "support": "unsupported",
      "description": "Blendshapes are not exported.",
      "filterable": false
    },
    "animations": {
      "support": "unsupported",
      "description": "Animation is not exported.",
      "filterable": false
    },
    "cameras": {
      "support": "unsupported",
      "description": "Cameras are not exported.",
      "filterable": false
    },
    "lights": {
      "support": "unsupported",
      "description": "Lights are not exported.",
      "filterable": false
    }
  }
})json";

constexpr const char* kStlOptionsJson = R"json({
  "options": [
    {
      "id": "encoding.binary",
      "label": "Encoding",
      "kind": "choice",
      "valueType": "bool",
      "default": true,
      "choices": [
        { "value": true, "label": "Binary" },
        { "value": false, "label": "ASCII" }
      ]
    },
    {
      "id": "geometry.triangulate",
      "label": "Triangulate",
      "kind": "bool",
      "default": false,
      "presentation": "unavailable",
      "description": "STL triangulates polygon faces internally."
    },
    {
      "id": "geometry.applyTransform",
      "label": "Bake Transforms",
      "kind": "bool",
      "default": true,
      "presentation": "hidden"
    }
  ]
})json";

constexpr const char* kPlyOffMetadataJson = R"json({
  "previewLayout": "flatArtifacts",
  "targetSpacePolicy": "userSelectable",
  "capabilities": {
    "hierarchy": {
      "support": "converted",
      "description": "Hierarchy is flattened and transforms are baked.",
      "filterable": false
    },
    "meshes": {
      "support": "converted",
      "description": "Mesh geometry and supported vertex attributes are merged.",
      "filterable": true
    },
    "curves": {
      "support": "converted",
      "description": "Curves are exported as vertices and edge records.",
      "filterable": true
    },
    "materials": {
      "support": "unsupported",
      "description": "Materials are not exported.",
      "filterable": false
    },
    "textures": {
      "support": "unsupported",
      "description": "Textures are not exported.",
      "filterable": false
    },
    "skeletons": {
      "support": "unsupported",
      "description": "Skeletons are not exported.",
      "filterable": false
    },
    "skins": {
      "support": "unsupported",
      "description": "Skin bindings are stripped.",
      "filterable": false
    },
    "blendShapes": {
      "support": "unsupported",
      "description": "Blendshapes are not exported.",
      "filterable": false
    },
    "animations": {
      "support": "unsupported",
      "description": "Animation is not exported.",
      "filterable": false
    },
    "cameras": {
      "support": "unsupported",
      "description": "Cameras are not exported.",
      "filterable": false
    },
    "lights": {
      "support": "unsupported",
      "description": "Lights are not exported.",
      "filterable": false
    }
  }
})json";

constexpr const char* kPlyOptionsJson = R"json({
  "options": [
    {
      "id": "encoding.binary",
      "label": "Encoding",
      "kind": "choice",
      "valueType": "bool",
      "default": true,
      "choices": [
        { "value": true, "label": "Binary" },
        { "value": false, "label": "ASCII" }
      ]
    },
    {
      "id": "geometry.writeNormals",
      "label": "Write Normals",
      "kind": "bool",
      "default": true,
      "section": "meshes",
      "condition": "meshesIncluded"
    },
    {
      "id": "geometry.applyTransform",
      "label": "Bake Transforms",
      "kind": "bool",
      "default": true,
      "section": "transforms"
    }
  ]
})json";

constexpr const char* kOffOptionsJson = R"json({
  "options": [
    {
      "id": "geometry.writeNormals",
      "label": "Write Normals",
      "kind": "bool",
      "default": true,
      "section": "meshes",
      "condition": "meshesIncluded"
    },
    {
      "id": "geometry.applyTransform",
      "label": "Bake Transforms",
      "kind": "bool",
      "default": true,
      "section": "transforms"
    }
  ]
})json";

class MeshFormatsExtension final : public Extension {
public:
    bool Initialize(const HostContext& host, std::string& error) override {
        io_ = IoRegistry(host);

        auto wrapImport = [this](const char* formatId,
                                 bool (*fn)(const std::string&,
                                            const std::string&,
                                            const IoImportBuilder&,
                                            std::string&)) {
            return [this, formatId, fn](const std::string& path,
                                        const std::string& optionsJson,
                                        const IoImportBuilder& builder,
                                        std::string& err) -> bool {
                const bool ok = fn(path, optionsJson, builder, err);
                if (ok) {
                    importCount_.fetch_add(1u, std::memory_order_relaxed);
                    std::lock_guard<std::mutex> lock(stateMutex_);
                    lastFormat_ = formatId;
                }
                return ok;
            };
        };

        auto wrapExport = [this](const char* formatId,
                                 bool (*fn)(const std::string&,
                                            const std::string&,
                                            const ClayIoSceneView&,
                                            const std::function<void(float, const char*)>&,
                                            std::string&)) {
            return [this, formatId, fn](const std::string& path,
                                        const std::string& optionsJson,
                                        const ClayIoSceneView& scene,
                                        const std::function<void(float, const char*)>& progress,
                                        std::string& err) -> bool {
                const bool ok = fn(path, optionsJson, scene, progress, err);
                if (ok) {
                    exportCount_.fetch_add(1u, std::memory_order_relaxed);
                    std::lock_guard<std::mutex> lock(stateMutex_);
                    lastFormat_ = formatId;
                }
                return ok;
            };
        };

        {
            IoFormatSpec obj;
            obj.formatId = "obj";
            obj.displayName = "OBJ";
            obj.pickerLabel = "OBJ (.obj)";
            obj.filterDescription = "Wavefront OBJ";
            obj.optionsHeading = "OBJ Options";
            obj.importExtensions = {"obj"};
            obj.exportExtensions = {"obj"};
            obj.sidecarExtensions = {"mtl"};
            obj.optionsSchemaJson = kObjOptionsJson;
            obj.metadataJson = kObjMetadataJson;
            obj.capabilitiesFlags =
                CLAY_IO_CAP_MESHES | CLAY_IO_CAP_CURVES | CLAY_IO_CAP_MATERIALS |
                CLAY_IO_CAP_TEXTURES | CLAY_IO_CAP_CORNER_NORMALS;
            obj.defaultUpAxis = CLAY_UP_AXIS_Y;
            obj.defaultMetersPerUnit = 1.0;
            obj.workerSafe = true;
            obj.importFile = wrapImport("obj", &ImportObjFile);
            obj.exportScene = wrapExport("obj", &ExportObjFile);
            if (!io_.RegisterFormat(std::move(obj), error))
                return false;
        }

        {
            IoFormatSpec stl;
            stl.formatId = "stl";
            stl.displayName = "STL";
            stl.pickerLabel = "STL (.stl)";
            stl.filterDescription = "Stereolithography STL";
            stl.optionsHeading = "STL Options";
            stl.importExtensions = {"stl"};
            stl.exportExtensions = {"stl"};
            stl.optionsSchemaJson = kStlOptionsJson;
            stl.metadataJson = kStlMetadataJson;
            stl.capabilitiesFlags = CLAY_IO_CAP_MESHES;
            stl.defaultUpAxis = CLAY_UP_AXIS_Z;
            stl.defaultMetersPerUnit = 1.0;
            stl.workerSafe = true;
            stl.importFile = wrapImport("stl", &ImportStlFile);
            stl.exportScene = wrapExport("stl", &ExportStlFile);
            if (!io_.RegisterFormat(std::move(stl), error))
                return false;
        }

        {
            IoFormatSpec ply;
            ply.formatId = "ply";
            ply.displayName = "PLY";
            ply.pickerLabel = "PLY (.ply)";
            ply.filterDescription = "Stanford PLY";
            ply.optionsHeading = "PLY Options";
            ply.importExtensions = {"ply"};
            ply.exportExtensions = {"ply"};
            ply.optionsSchemaJson = kPlyOptionsJson;
            ply.metadataJson = kPlyOffMetadataJson;
            ply.capabilitiesFlags =
                CLAY_IO_CAP_MESHES | CLAY_IO_CAP_CURVES | CLAY_IO_CAP_COLORS;
            ply.defaultUpAxis = CLAY_UP_AXIS_Y;
            ply.defaultMetersPerUnit = 1.0;
            ply.workerSafe = true;
            ply.importFile = wrapImport("ply", &ImportPlyFile);
            ply.exportScene = wrapExport("ply", &ExportPlyFile);
            if (!io_.RegisterFormat(std::move(ply), error))
                return false;
        }

        {
            IoFormatSpec off;
            off.formatId = "off";
            off.displayName = "OFF";
            off.pickerLabel = "OFF (.off)";
            off.filterDescription = "Object File Format";
            off.optionsHeading = "OFF Options";
            off.importExtensions = {"off"};
            off.exportExtensions = {"off"};
            off.optionsSchemaJson = kOffOptionsJson;
            off.metadataJson = kPlyOffMetadataJson;
            off.capabilitiesFlags =
                CLAY_IO_CAP_MESHES | CLAY_IO_CAP_CURVES | CLAY_IO_CAP_COLORS;
            off.defaultUpAxis = CLAY_UP_AXIS_Y;
            off.defaultMetersPerUnit = 1.0;
            off.workerSafe = true;
            off.importFile = wrapImport("off", &ImportOffFile);
            off.exportScene = wrapExport("off", &ExportOffFile);
            if (!io_.RegisterFormat(std::move(off), error))
                return false;
        }

        host.LogInfo("Registered OBJ, STL, PLY, and OFF via clay.io.", "io.mesh_formats");
        return true;
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        std::string lastFmt;
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            lastFmt = lastFormat_;
        }
        const std::string payload = Json::Object({
            {"importCount", importCount_.load(std::memory_order_relaxed)},
            {"exportCount", exportCount_.load(std::memory_order_relaxed)},
            {"lastFormat", std::move(lastFmt)},
        }).Dump();
        outBytes.assign(payload.begin(), payload.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) {
            return true;
        }
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        Json state;
        if (!Json::Parse(text, state) || !state.IsObject()) {
            return true;
        }
        importCount_.store(static_cast<uint64_t>(std::max<int64_t>(0, state.Int("importCount", 0))),
                           std::memory_order_relaxed);
        exportCount_.store(static_cast<uint64_t>(std::max<int64_t>(0, state.Int("exportCount", 0))),
                           std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            lastFormat_ = state.String("lastFormat", "");
        }
        return true;
    }

    void Shutdown() override {
        io_.Clear();
    }

private:
    IoRegistry io_;
    std::atomic<uint64_t> importCount_{0u};
    std::atomic<uint64_t> exportCount_{0u};
    mutable std::mutex stateMutex_;
    std::string lastFormat_;
};

} // namespace

CLAY_REGISTER_EXTENSION(MeshFormatsExtension)
