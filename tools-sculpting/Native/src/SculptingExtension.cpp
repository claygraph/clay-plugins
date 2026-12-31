#include "DragTool.h"
#include "SculptMath.h"
#include "SculptTool.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <string_view>

namespace clay::sculpting {

class SculptingExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        // Ensure the brush surface overlay channel is registered (non-fatal if
        // already registered by host or another brush plugin).
        clay::ext::OverlayChannelSpec brushChannel;
        brushChannel.channelId = kBrushSurfaceChannel;
        brushChannel.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        brushChannel.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
        brushChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        brushChannel.maxLines = 128u;
        std::string overlayErr;
        (void)overlays_.RegisterChannel(host, brushChannel, overlayErr);

        int32_t order = 300;
        if (!RegisterDragTool(host, tools_, dragHotState_, order++, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterSculptTool(host, tools_, sculptHotState_, order++, error)) {
            Shutdown();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        tools_.Clear();
        overlays_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const auto& sl = dragHotState_->slideSolverSettings;
        const clay::ext::Json payload = clay::ext::Json::Object({
            {"drag", clay::ext::Json::Object({
                {"mode", dragHotState_->mode == DragBrushMode::Slide ? "Slide" : "Grab"},
                {"falloff", dragHotState_->falloffType == DragFalloffType::World ? "World" : "Surface"},
                {"relaxStrength", static_cast<double>(dragHotState_->relaxStrength)},
                {"hardness", static_cast<double>(dragHotState_->hardness)},
                {"supportRings", static_cast<double>(sl.supportRings)},
                {"maxSubsteps", static_cast<double>(sl.maxSubsteps)},
                {"iterationsPerSubstep", static_cast<double>(sl.iterationsPerSubstep)},
                {"goalStiffness", static_cast<double>(sl.goalStiffness)},
                {"edgeTensionStiffness", static_cast<double>(sl.edgeTensionStiffness)},
                {"angleStiffness", static_cast<double>(sl.angleStiffness)},
            })},
            {"sculpt", clay::ext::Json::Object({
                {"mode", sculptHotState_->mode == SculptMode::Push   ? "Push"
                       : sculptHotState_->mode == SculptMode::Smooth ? "Smooth"
                                                                     : "Pull"},
                {"strength", static_cast<double>(sculptHotState_->strength)},
                {"relaxStrength", static_cast<double>(sculptHotState_->relaxStrength)},
                {"hardness", static_cast<double>(sculptHotState_->hardness)},
            })},
        });
        const std::string text = payload.Dump();
        outBytes.assign(text.begin(), text.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        const std::string_view text(
            reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json root;
        if (!clay::ext::Json::Parse(text, root) || !root.IsObject())
            return true;

        if (const clay::ext::Json* drag = root.Get("drag"); drag && drag->IsObject()) {
            const std::string mode = drag->String("mode", "Grab");
            dragHotState_->mode = (mode == "Slide") ? DragBrushMode::Slide : DragBrushMode::Grab;
            const std::string falloff = drag->String("falloff", "Surface");
            dragHotState_->falloffType =
                (falloff == "World") ? DragFalloffType::World : DragFalloffType::Surface;
            dragHotState_->relaxStrength = std::clamp(
                static_cast<float>(drag->Double("relaxStrength", dragHotState_->relaxStrength)),
                0.01f, 1.0f);
            dragHotState_->hardness = std::clamp(
                static_cast<float>(drag->Double("hardness", dragHotState_->hardness)),
                0.0f, 1.0f);

            auto& sl = dragHotState_->slideSolverSettings;
            sl.supportRings = static_cast<float>(drag->Double("supportRings", sl.supportRings));
            sl.maxSubsteps = static_cast<float>(drag->Double("maxSubsteps", sl.maxSubsteps));
            sl.iterationsPerSubstep =
                static_cast<float>(drag->Double("iterationsPerSubstep", sl.iterationsPerSubstep));
            sl.goalStiffness = static_cast<float>(drag->Double("goalStiffness", sl.goalStiffness));
            sl.edgeTensionStiffness =
                static_cast<float>(drag->Double("edgeTensionStiffness", sl.edgeTensionStiffness));
            sl.angleStiffness = static_cast<float>(drag->Double("angleStiffness", sl.angleStiffness));
        }

        if (const clay::ext::Json* sculpt = root.Get("sculpt"); sculpt && sculpt->IsObject()) {
            const std::string mode = sculpt->String("mode", "Pull");
            if (mode == "Push") sculptHotState_->mode = SculptMode::Push;
            else if (mode == "Smooth") sculptHotState_->mode = SculptMode::Smooth;
            else sculptHotState_->mode = SculptMode::Pull;

            const float str = static_cast<float>(sculpt->Double("strength", sculptHotState_->strength));
            if (std::isfinite(str) && str > 0.0f)
                sculptHotState_->strength = str;
            sculptHotState_->relaxStrength = std::clamp(
                static_cast<float>(sculpt->Double("relaxStrength", sculptHotState_->relaxStrength)),
                0.01f, 1.0f);
            sculptHotState_->hardness = std::clamp(
                static_cast<float>(sculpt->Double("hardness", sculptHotState_->hardness)),
                0.0f, 1.0f);
        }
        return true;
    }

private:
    std::shared_ptr<DragHotState> dragHotState_ = std::make_shared<DragHotState>();
    std::shared_ptr<SculptHotState> sculptHotState_ = std::make_shared<SculptHotState>();
    clay::ext::OverlayRegistry overlays_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::sculpting

CLAY_REGISTER_EXTENSION(clay::sculpting::SculptingExtension)
