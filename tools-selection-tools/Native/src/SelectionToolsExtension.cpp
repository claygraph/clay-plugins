#include <clay_ext/clay_ext.hpp>

#include "BrushTool.h"
#include "LassoTool.h"
#include "SelectTool.h"
#include "SelectionActions.h"
#include "SelectionCommands.h"
#include "SelectionStateUtil.h"

#include <string>
#include <vector>

namespace clay::selection_tools {

namespace {

class SelectionToolsExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        host_ = host;

        {
            clay::ext::OverlayChannelSpec marqueeChannel;
            marqueeChannel.channelId = "selection.marquee";
            marqueeChannel.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
            marqueeChannel.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
            marqueeChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            marqueeChannel.respectIsolation = false;
            marqueeChannel.ignoreOwnerVisibility = true;
            if (!overlay_.RegisterChannel(host, marqueeChannel, error))
                return false;
        }

        {
            clay::ext::OverlayChannelSpec lassoChannel;
            lassoChannel.channelId = "selection.lasso";
            lassoChannel.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
            lassoChannel.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
            lassoChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            lassoChannel.respectIsolation = false;
            lassoChannel.ignoreOwnerVisibility = true;
            if (!overlay_.RegisterChannel(host, lassoChannel, error))
                return false;
        }

        if (!RegisterAllSelectionCommands(host, commands_, error))
            return false;

        if (!RegisterSelectionActionProvider(host, ui_, error))
            return false;

        if (!RegisterSelectTool(host, tools_, error))
            return false;
        if (!RegisterLassoTool(host, tools_, error))
            return false;
        if (!RegisterBrushTool(host, tools_, error))
            return false;

        host.LogInfo(
            "clay.selection_tools loaded: 13 selection commands, 3 selection tools, and action provider registered.",
            "selection_tools.load");
        return true;
    }

    void Shutdown() override {
        tools_.Clear();
        ui_.Clear();
        commands_.Clear();
        overlay_.Clear();
        ReleaseAllTrackedSnapshotTokens(host_);
        ResetSelectionToolsHotState();
        host_ = {};
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const SelectionToolsHotState hot = GetSelectionToolsHotState();
        clay::ext::Json root = clay::ext::Json::Object({
            {"brushMode", hot.brushMode},
            {"brushScreenSize", static_cast<double>(hot.brushScreenSize)},
            {"brushSurfaceRadius", static_cast<double>(hot.brushSurfaceRadius)},
        });
        const std::string dump = root.Dump();
        outBytes.assign(dump.begin(), dump.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) return true;
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json root;
        if (!clay::ext::Json::Parse(text, root) || !root.IsObject())
            return false;
        SelectionToolsHotState hot = GetSelectionToolsHotState();
        if (const auto* v = root.Get("brushMode"); v && v->IsNumber())
            hot.brushMode = static_cast<int32_t>(v->AsInt());
        if (const auto* v = root.Get("brushScreenSize"); v && v->IsNumber())
            hot.brushScreenSize = static_cast<float>(v->AsDouble());
        if (const auto* v = root.Get("brushSurfaceRadius"); v && v->IsNumber())
            hot.brushSurfaceRadius = static_cast<float>(v->AsDouble());
        SetSelectionToolsHotState(hot);
        return true;
    }

private:
    clay::ext::HostContext host_{};
    clay::ext::OverlayRegistry overlay_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace

} // namespace clay::selection_tools

CLAY_REGISTER_EXTENSION(clay::selection_tools::SelectionToolsExtension)
