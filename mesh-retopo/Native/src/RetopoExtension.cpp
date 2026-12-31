#include "RetopoDefinition.h"
#include "RetopoDefinitionCommands.h"
#include "RetopoHostContext.h"
#include "RetopoJson.h"
#include "RetopoMeshCommands.h"
#include "RetopoMeshIndex.h"
#include "RetopoPropertyEditor.h"
#include "tool/RetopoModals.h"
#include "tool/RetopoTool.h"

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <exception>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::retopo {
namespace {

bool RegisterRetopoOverlayChannels(const clay::ext::HostContext& host,
                                   clay::ext::OverlayRegistry& overlays,
                                   std::string& outError) {
    using clay::ext::OverlayChannelSpec;

    const auto reg = [&](const OverlayChannelSpec& spec) -> bool {
        std::string err;
        if (!overlays.RegisterChannel(host, spec, err)) {
            outError = err.empty() ? ("Failed to register overlay channel: " + spec.channelId) : err;
            return false;
        }
        return true;
    };

    const uint64_t kUnlimited = std::numeric_limits<uint64_t>::max();

    auto makeWorldChannel = [&](const char* id, ClayOverlayDepthMode depthMode) {
        OverlayChannelSpec ch;
        ch.channelId = id;
        ch.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        ch.depthMode = depthMode;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.ignoreOwnerVisibility = true;
        ch.maxLines = kUnlimited;
        ch.maxPoints = kUnlimited;
        ch.maxTriangles = kUnlimited;
        ch.maxInstances = kUnlimited;
        return ch;
    };

    auto makeScreenChannel = [&](const char* id,
                                 uint64_t maxLines,
                                 uint64_t maxPoints,
                                 uint64_t maxTriangles) {
        OverlayChannelSpec ch;
        ch.channelId = id;
        ch.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
        ch.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        ch.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        ch.respectIsolation = false;
        ch.ignoreOwnerVisibility = true;
        ch.maxLines = maxLines;
        ch.maxPoints = maxPoints;
        ch.maxTriangles = maxTriangles;
        ch.maxInstances = 0u;
        return ch;
    };

    return reg(makeWorldChannel("mesh.retopo.baked", CLAY_OVERLAY_DEPTH_SCENE)) &&
           reg(makeWorldChannel("mesh.retopo.preview", CLAY_OVERLAY_DEPTH_SCENE)) &&
           reg(makeWorldChannel("mesh.retopo.guides", CLAY_OVERLAY_DEPTH_SCENE)) &&
           reg(makeWorldChannel("mesh.retopo.overlay", CLAY_OVERLAY_DEPTH_SCENE)) &&
           reg(makeWorldChannel("mesh.retopo.suppressedPatchMarkers", CLAY_OVERLAY_DEPTH_ALWAYS)) &&
           reg(makeWorldChannel("mesh.retopo.symmetry", CLAY_OVERLAY_DEPTH_SCENE)) &&
           reg(makeScreenChannel("mesh.retopo.sliceOverlay", 4u, 0u, 0u)) &&
           reg(makeScreenChannel("mesh.retopo.density", 16u, 4u, 8u)) &&
           reg(makeScreenChannel("mesh.retopo.marquee", 8u, 0u, 4u));
}

bool RegisterRetopoPrimType(const clay::ext::HostContext& host,
                            clay::ext::PrimRegistry& prims,
                            std::string& outError) {
    clay::ext::PrimTypeSpec spec;
    spec.typeId = "mesh.retopoDefinition";
    spec.displayName = "Retopo Definition";
    spec.category = "Mesh";
    spec.shortTypeName = "Retopo";
    spec.usdTypeName = "ClayRetopoDefinition";
    spec.iconName = "object";
    spec.capabilityTags = {"mesh.retopoDefinition"};
    spec.inferencePriority = 1000;
    spec.isTransformable = false;
    spec.supportsVisibility = false;

    spec.onAuthorPrim = [host](ClayCommandContext* ctx,
                               std::string_view primPath) -> clay::ext::Result<void> {
        if (primPath.empty())
            return clay::ext::Result<void>::Success();
        const clay::ext::Scene scene(host);
        if (!scene.Available())
            return clay::ext::Result<void>::Success();
        const std::string pathStr(primPath);
        if (scene.HasAuthoredAttribute(ctx, pathStr.c_str(), "clay:retopo:schemaVersion"))
            return clay::ext::Result<void>::Success();
        try {
            WriteRetopoDefinition(scene, ctx, pathStr, RetopoDefinition{});
            return clay::ext::Result<void>::Success();
        } catch (const std::exception& e) {
            return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, e.what());
        }
    };

    auto regRes = prims.RegisterPrimType(host, std::move(spec));
    if (!regRes) {
        outError = regRes.Message();
        return false;
    }
    return true;
}

} // namespace

class RetopoExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        RetopoPluginHost& pluginHost = GetRetopoHost();
        const std::string preservedHotState = std::move(pluginHost.hotStateJson);
        pluginHost = {};
        pluginHost.host = host;
        pluginHost.hotStateJson = std::move(preservedHotState);
        pluginHost.sceneApi = host.QueryInterface<ClaySceneApi>(
            CLAY_IFACE_SCENE, CLAY_ABI_VERSION);
        pluginHost.meshEditApi = host.QueryInterface<ClayMeshEditApi>(
            CLAY_IFACE_MESH_EDIT, CLAY_ABI_VERSION);
        pluginHost.spatialApi = host.QueryInterface<ClaySpatialApi>(
            CLAY_IFACE_SPATIAL, CLAY_ABI_VERSION);
        pluginHost.selectionApi = host.QueryInterface<ClaySelectionApi>(
            CLAY_IFACE_SELECTION, CLAY_ABI_VERSION);
        pluginHost.overlayApi = host.QueryInterface<ClayOverlayApi>(
            CLAY_IFACE_OVERLAY, CLAY_ABI_VERSION);
        pluginHost.uiApi = host.QueryInterface<ClayUiApi>(
            CLAY_IFACE_UI, CLAY_ABI_VERSION);
        pluginHost.toolsApi = host.QueryInterface<ClayToolsApi>(
            CLAY_IFACE_TOOLS, CLAY_ABI_VERSION);

        if (!RegisterRetopoOverlayChannels(host, overlays_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoPrimType(host, prims_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoDefinitionCommands(host, commands_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoMeshingCommands(host, commands_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoPropertyEditor(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoActions(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoModals(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterRetopoTool(host, tools_, error)) {
            Shutdown();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        if (RetopoTool* tool = GetRetopoHost().activeTool) {
            GetRetopoHost().hotStateJson = tool->SerializeHotStateJson();
        }
        tools_.Clear();
        ui_.Clear();
        commands_.Clear();
        prims_.Clear();
        overlays_.Clear();
        GetRetopoMeshCache().Clear();
        const std::string savedHotState = std::move(GetRetopoHost().hotStateJson);
        GetRetopoHost() = {};
        GetRetopoHost().hotStateJson = std::move(savedHotState);
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const auto& pluginHost = GetRetopoHost();
        std::string payload = pluginHost.hotStateJson;
        if (pluginHost.activeTool) {
            const std::string live = pluginHost.activeTool->SerializeHotStateJson();
            if (!live.empty())
                payload = live;
        }
        outBytes.assign(payload.begin(), payload.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        const std::string_view stateJson(
            reinterpret_cast<const char*>(bytes.data()), bytes.size());
        Json parsed;
        std::string error;
        if (!Json::Parse(stateJson, parsed, &error) || !parsed.IsObject()) {
            return false;
        }
        auto& pluginHost = GetRetopoHost();
        pluginHost.hotStateJson = parsed.Dump();
        if (pluginHost.activeTool) {
            return pluginHost.activeTool->DeserializeHotStateJson(pluginHost.hotStateJson, error);
        }
        return true;
    }

private:
    clay::ext::OverlayRegistry overlays_;
    clay::ext::PrimRegistry prims_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::retopo

CLAY_REGISTER_EXTENSION(clay::retopo::RetopoExtension)
