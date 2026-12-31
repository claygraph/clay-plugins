#include "SurfaceActions.h"
#include "SurfaceCommands.h"
#include "SurfaceJson.h"
#include "SurfaceTools.h"

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::surface_modeling {

class SurfaceModelingExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        if (!hotState_)
            hotState_ = std::make_shared<SurfaceToolsHotState>();
        if (!RegisterSurfaceModelingCommands(host, commands_, error))
            return false;
        if (!RegisterSurfaceModelingActions(host, ui_, error)) {
            commands_.Clear();
            return false;
        }
        if (!RegisterSurfaceModelingTools(host, overlays_, tools_, hotState_, error)) {
            ui_.Clear();
            commands_.Clear();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        tools_.Clear();
        overlays_.Clear();
        ui_.Clear();
        commands_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        if (!hotState_)
            return true;
        clay::ext::Json state = clay::ext::Json::Object();
        if (hotState_->hasRevolve)
            state.Set("revolve", EncodeRevolveRequest(hotState_->revolve));
        if (hotState_->hasLoft)
            state.Set("loft", EncodeLoftRequest(hotState_->loft));
        if (hotState_->hasSweep) {
            state.Set("sweep", EncodeSweepRequest(hotState_->sweep));
            state.Set("sweepProfileRotationDegrees",
                      static_cast<double>(hotState_->sweepProfileRotationDegrees));
        }
        if (hotState_->hasExtrude)
            state.Set("extrude", EncodeExtrudeCurveRequest(hotState_->extrude));
        const std::string text = state.Dump();
        outBytes.assign(text.begin(), text.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        if (!hotState_)
            hotState_ = std::make_shared<SurfaceToolsHotState>();
        const std::string_view text(
            reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json state;
        if (!clay::ext::Json::Parse(text, state) || !state.IsObject())
            return false;
        if (const auto* rev = state.Get("revolve"); rev && rev->IsObject()) {
            if (auto dec = DecodeRevolveRequest(*rev); dec.Ok()) {
                hotState_->revolve = std::move(*dec.value);
                hotState_->hasRevolve = true;
                hotState_->restoreRevolve = true;
            }
        }
        if (const auto* loft = state.Get("loft"); loft && loft->IsObject()) {
            if (auto dec = DecodeLoftRequest(*loft); dec.Ok()) {
                hotState_->loft = std::move(*dec.value);
                hotState_->hasLoft = true;
                hotState_->restoreLoft = true;
            }
        }
        if (const auto* sweep = state.Get("sweep"); sweep && sweep->IsObject()) {
            if (auto dec = DecodeSweepRequest(*sweep); dec.Ok()) {
                hotState_->sweep = std::move(*dec.value);
                hotState_->sweepProfileRotationDegrees =
                    static_cast<float>(state.Double("sweepProfileRotationDegrees", 0.0));
                hotState_->hasSweep = true;
                hotState_->restoreSweep = true;
            }
        }
        if (const auto* ext = state.Get("extrude"); ext && ext->IsObject()) {
            if (auto dec = DecodeExtrudeCurveRequest(*ext); dec.Ok()) {
                hotState_->extrude = std::move(*dec.value);
                hotState_->hasExtrude = true;
                hotState_->restoreExtrude = true;
            }
        }
        return true;
    }

private:
    std::shared_ptr<SurfaceToolsHotState> hotState_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::OverlayRegistry overlays_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::surface_modeling

CLAY_REGISTER_EXTENSION(clay::surface_modeling::SurfaceModelingExtension)
