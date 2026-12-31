#include "M2ToolsRegistration.h"
#include "M2Common.h"

#include <string>

namespace clay::mesh_modeling::m2 {

bool RegisterCutTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterFillTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterPolyTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterMergeTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterMergeThresholdTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterSewCommand(const clay::ext::HostContext& host, clay::ext::CommandRegistry& registry, std::string& outError);
bool RegisterSewTool(const clay::ext::HostContext& host, clay::ext::ToolsRegistry& registry, std::string& outError);
bool RegisterMeshCleanerModal(const clay::ext::HostContext& host, clay::ext::UiRegistry& registry, std::string& outError);
bool RegisterRetessellateModal(const clay::ext::HostContext& host, clay::ext::UiRegistry& registry, std::string& outError);

namespace {

bool RegisterChannel(const clay::ext::HostContext& host,
                     clay::ext::OverlayRegistry& overlays,
                     const char* id,
                     ClayOverlayPhase phase,
                     ClayOverlayDepthMode depthMode,
                     ClayOverlayBlendMode blendMode,
                     std::string& outError) {
    clay::ext::OverlayChannelSpec spec;
    spec.channelId = id;
    spec.phase = phase;
    spec.depthMode = depthMode;
    spec.blendMode = blendMode;
    spec.selectedOnly = false;
    spec.respectIsolation = false;
    spec.hiddenByDefault = false;
    spec.ignoreOwnerVisibility = true;
    return overlays.RegisterChannel(host, spec, outError);
}

bool RegisterM2OverlayChannels(const clay::ext::HostContext& host,
                               clay::ext::OverlayRegistry& overlays,
                               std::string& outError) {
    using P = ClayOverlayPhase;
    using D = ClayOverlayDepthMode;
    using B = ClayOverlayBlendMode;

    if (!RegisterChannel(host, overlays, "mesh.cut.path", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.cut.preview", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.cut.edgeLoop", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.cut.snaps", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.cut.points", P::CLAY_OVERLAY_PHASE_SCREEN_SPACE, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.cut.screenSlice", P::CLAY_OVERLAY_PHASE_SCREEN_SPACE, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    if (!RegisterChannel(host, overlays, "mesh.fill.preview", P::CLAY_OVERLAY_PHASE_DEPTH_TESTED, D::CLAY_OVERLAY_DEPTH_SCENE, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    if (!RegisterChannel(host, overlays, "mesh.poly.preview", P::CLAY_OVERLAY_PHASE_DEPTH_TESTED, D::CLAY_OVERLAY_DEPTH_SCENE, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.poly.handles", P::CLAY_OVERLAY_PHASE_SCREEN_SPACE, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    if (!RegisterChannel(host, overlays, "mesh.merge", P::CLAY_OVERLAY_PHASE_SCREEN_SPACE, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    if (!RegisterChannel(host, overlays, "mesh.mergeThreshold", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    if (!RegisterChannel(host, overlays, "mesh.sew.edgeLoop", P::CLAY_OVERLAY_PHASE_OVERLAY, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.sew.quadPreview", P::CLAY_OVERLAY_PHASE_DEPTH_TESTED, D::CLAY_OVERLAY_DEPTH_SCENE, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;
    if (!RegisterChannel(host, overlays, "mesh.sew.overlay", P::CLAY_OVERLAY_PHASE_SCREEN_SPACE, D::CLAY_OVERLAY_DEPTH_ALWAYS, B::CLAY_OVERLAY_BLEND_ALPHA, outError)) return false;

    return true;
}

} // namespace
} // namespace clay::mesh_modeling::m2

namespace clay::mesh_modeling {

bool RegisterM2ToolsAndModals(const clay::ext::HostContext& host, std::string& outError) {
    auto& rt = m2::GetM2Runtime();
    UnregisterM2ToolsAndModals();
    rt.host = host;
    rt.initialized = true;

    if (!m2::RegisterM2OverlayChannels(host, rt.overlays, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }

    if (!m2::RegisterSewCommand(host, rt.commands, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }

    if (!m2::RegisterCutTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterFillTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterPolyTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterMergeTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterMergeThresholdTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterSewTool(host, rt.tools, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }

    if (!m2::RegisterMeshCleanerModal(host, rt.ui, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }
    if (!m2::RegisterRetessellateModal(host, rt.ui, outError)) {
        UnregisterM2ToolsAndModals();
        return false;
    }

    return true;
}

void UnregisterM2ToolsAndModals() {
    auto& rt = m2::GetM2Runtime();
    rt.ui.Clear();
    rt.tools.Clear();
    rt.commands.Clear();
    rt.overlays.Clear();
    rt.initialized = false;
    rt.host = {};
}

} // namespace clay::mesh_modeling
