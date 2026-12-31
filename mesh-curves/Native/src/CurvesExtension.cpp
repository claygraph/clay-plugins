#include "CurveActions.h"
#include "CurveCommands.h"
#include "CurveOperations.h"
#include "CurvePropertyEditor.h"
#include "CurveResampleTool.h"
#include "CurveTool.h"

#include <clay_ext/clay_ext.hpp>

#include <string>
#include <vector>

namespace clay::curves {

class CurvesExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        // Register viewport overlay channels used by CurveTool
        {
            std::string chErr;
            clay::ext::OverlayChannelSpec previewCh;
            previewCh.channelId = "curves.preview";
            previewCh.phase = CLAY_OVERLAY_PHASE_DEPTH_TESTED;
            previewCh.depthMode = CLAY_OVERLAY_DEPTH_SCENE;
            previewCh.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            previewCh.respectIsolation = false;
            previewCh.ignoreOwnerVisibility = true;
            (void)overlays_.RegisterChannel(host, previewCh, chErr);

            clay::ext::OverlayChannelSpec snapCh;
            snapCh.channelId = "curves.close-snap";
            snapCh.phase = CLAY_OVERLAY_PHASE_OVERLAY;
            snapCh.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
            snapCh.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            snapCh.respectIsolation = false;
            snapCh.ignoreOwnerVisibility = true;
            (void)overlays_.RegisterChannel(host, snapCh, chErr);

            clay::ext::OverlayChannelSpec marqueeCh;
            marqueeCh.channelId = "curves.marquee";
            marqueeCh.phase = CLAY_OVERLAY_PHASE_SCREEN_SPACE;
            marqueeCh.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
            marqueeCh.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            marqueeCh.respectIsolation = false;
            marqueeCh.ignoreOwnerVisibility = true;
            (void)overlays_.RegisterChannel(host, marqueeCh, chErr);
        }

        if (!RegisterCurveCommands(host, commands_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterCurveActions(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterCurveSchemaView(host, ui_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterCurveCategoryAndTool(host, tools_, error)) {
            Shutdown();
            return false;
        }
        if (!RegisterCurveResampleTool(host, tools_, error)) {
            Shutdown();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        tools_.Clear();
        ui_.Clear();
        commands_.Clear();
        overlays_.Clear();
        SetCurvesHotState(CurvesHotState{});
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const CurvesHotState hot = GetCurvesHotState();
        clay::ext::Json root = clay::ext::Json::Object({
            {"editing", hot.editing},
            {"createMode", hot.createMode},
            {"drawInterpolation", hot.drawInterpolation},
            {"drawClosed", hot.drawClosed},
            {"snapToSurface", hot.snapToSurface},
            {"primitiveType", hot.primitiveType},
            {"primitivePlane", hot.primitivePlane},
            {"primitiveRadius", static_cast<double>(hot.primitiveRadius)},
            {"primitiveInnerRadius", static_cast<double>(hot.primitiveInnerRadius)},
            {"primitiveWidth", static_cast<double>(hot.primitiveWidth)},
            {"primitiveHeight", static_cast<double>(hot.primitiveHeight)},
            {"primitiveCornerRadius", static_cast<double>(hot.primitiveCornerRadius)},
            {"primitiveStartAngleDeg", static_cast<double>(hot.primitiveStartAngleDeg)},
            {"primitiveSweepAngleDeg", static_cast<double>(hot.primitiveSweepAngleDeg)},
            {"primitiveTurns", static_cast<double>(hot.primitiveTurns)},
            {"primitiveDivisions", hot.primitiveDivisions},
            {"primitiveCornerDivisions", hot.primitiveCornerDivisions},
            {"primitiveSides", hot.primitiveSides},
            {"primitiveStarPoints", hot.primitiveStarPoints},
            {"resampleEnabled", hot.resampleEnabled},
            {"resampleMethod", hot.resampleMethod},
            {"resampleCount", hot.resampleCount},
            {"resampleDensity", static_cast<double>(hot.resampleDensity)},
            {"smoothEnabled", hot.smoothEnabled},
            {"smoothIterations", hot.smoothIterations},
            {"resampleInterpolation", hot.resampleInterpolation},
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
        CurvesHotState hot = GetCurvesHotState();
        auto readBool = [&](const char* k, bool& dst) {
            if (const auto* v = root.Get(k); v && v->IsBool()) dst = v->AsBool();
        };
        auto readInt = [&](const char* k, int32_t& dst) {
            if (const auto* v = root.Get(k); v && v->IsNumber()) dst = static_cast<int32_t>(v->AsInt());
        };
        auto readFloat = [&](const char* k, float& dst) {
            if (const auto* v = root.Get(k); v && v->IsNumber()) dst = static_cast<float>(v->AsDouble());
        };
        readBool("editing", hot.editing);
        readInt("createMode", hot.createMode);
        readInt("drawInterpolation", hot.drawInterpolation);
        readBool("drawClosed", hot.drawClosed);
        readBool("snapToSurface", hot.snapToSurface);
        readInt("primitiveType", hot.primitiveType);
        readInt("primitivePlane", hot.primitivePlane);
        readFloat("primitiveRadius", hot.primitiveRadius);
        readFloat("primitiveInnerRadius", hot.primitiveInnerRadius);
        readFloat("primitiveWidth", hot.primitiveWidth);
        readFloat("primitiveHeight", hot.primitiveHeight);
        readFloat("primitiveCornerRadius", hot.primitiveCornerRadius);
        readFloat("primitiveStartAngleDeg", hot.primitiveStartAngleDeg);
        readFloat("primitiveSweepAngleDeg", hot.primitiveSweepAngleDeg);
        readFloat("primitiveTurns", hot.primitiveTurns);
        readInt("primitiveDivisions", hot.primitiveDivisions);
        readInt("primitiveCornerDivisions", hot.primitiveCornerDivisions);
        readInt("primitiveSides", hot.primitiveSides);
        readInt("primitiveStarPoints", hot.primitiveStarPoints);
        readBool("resampleEnabled", hot.resampleEnabled);
        readInt("resampleMethod", hot.resampleMethod);
        readInt("resampleCount", hot.resampleCount);
        readFloat("resampleDensity", hot.resampleDensity);
        readBool("smoothEnabled", hot.smoothEnabled);
        readInt("smoothIterations", hot.smoothIterations);
        readInt("resampleInterpolation", hot.resampleInterpolation);
        SetCurvesHotState(hot);
        return true;
    }

private:
    clay::ext::OverlayRegistry overlays_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::curves

CLAY_REGISTER_EXTENSION(clay::curves::CurvesExtension)
