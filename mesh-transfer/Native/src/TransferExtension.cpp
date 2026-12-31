#include "TransferActions.h"
#include "TransferApplyCommand.h"
#include "TransferDefinition.h"
#include "TransferDefinitionCommands.h"
#include "TransferInspector.h"
#include "TransferJson.h"
#include "TransferTool.h"

#include <clay_ext/clay_ext.hpp>

#include <exception>
#include <memory>
#include <string>
#include <string_view>

namespace clay::transfer {

class TransferExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        if (!hotState_) {
            hotState_ = std::make_shared<TransferHotState>();
        }

        // 1. Register viewport overlay channels used by TransferTool
        {
            std::string chErr;
            clay::ext::OverlayChannelSpec mainChannel;
            mainChannel.channelId = "mesh.transfer";
            mainChannel.phase = CLAY_OVERLAY_PHASE_OVERLAY;
            mainChannel.depthMode = CLAY_OVERLAY_DEPTH_XRAY;
            mainChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            mainChannel.respectIsolation = false;
            mainChannel.ignoreOwnerVisibility = true;
            (void)overlays_.RegisterChannel(host, mainChannel, chErr);

            clay::ext::OverlayChannelSpec landmarkChannel;
            landmarkChannel.channelId = "mesh.transfer.landmarks";
            landmarkChannel.phase = CLAY_OVERLAY_PHASE_OVERLAY;
            landmarkChannel.depthMode = CLAY_OVERLAY_DEPTH_ALWAYS;
            landmarkChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
            landmarkChannel.respectIsolation = false;
            landmarkChannel.ignoreOwnerVisibility = true;
            (void)overlays_.RegisterChannel(host, landmarkChannel, chErr);
        }

        // 2. Register custom USD-backed prim type "mesh.transferDefinition"
        {
            clay::ext::PrimTypeSpec primSpec;
            primSpec.typeId = "mesh.transferDefinition";
            primSpec.displayName = "Transfer Definition";
            primSpec.category = "Mesh";
            primSpec.shortTypeName = "Transfer";
            primSpec.usdTypeName = "ClayTransferDefinition";
            primSpec.iconName = "object";
            primSpec.capabilityTags = {"mesh.transferDefinition"};
            primSpec.inferencePriority = 1000;
            primSpec.isTransformable = false;
            primSpec.supportsVisibility = false;
            primSpec.onAuthorPrim = [host](ClayCommandContext* ctx,
                                           std::string_view primPath) -> clay::ext::Result<void> {
                clay::ext::Scene scene(host);
                if (!scene.Available()) {
                    return clay::ext::Result<void>::Fail(
                        CLAY_ERR_UNSUPPORTED, "clay.scene unavailable.");
                }
                const std::string path(primPath);
                if (scene.HasAuthoredAttribute(ctx, path.c_str(), "clay:transfer:schemaVersion")) {
                    return clay::ext::Result<void>::Success();
                }
                try {
                    WriteTransferDefinition(scene, ctx, path.c_str(), TransferDefinition{});
                    return clay::ext::Result<void>::Success();
                } catch (const std::exception& ex) {
                    return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, ex.what());
                }
            };
            const auto regRes = prims_.RegisterPrimType(host, std::move(primSpec));
            if (!regRes) {
                error = regRes.Message().empty()
                    ? "Failed to register Transfer Definition prim type."
                    : regRes.Message();
                Shutdown();
                return false;
            }
        }

        // 3. Register Transfer Definition CRUD commands
        if (!RegisterTransferDefinitionCommands(host, commands_, error)) {
            Shutdown();
            return false;
        }

        // 4. Register mesh.transfer.apply command
        if (!RegisterTransferApplyCommand(host, commands_, error)) {
            Shutdown();
            return false;
        }

        // 5. Register ClayTransferDefinition Inspector Schema View
        if (!RegisterTransferInspector(host, ui_, error)) {
            Shutdown();
            return false;
        }

        // 6. Register Transfer contextual actions
        if (!RegisterTransferActions(host, ui_, error)) {
            Shutdown();
            return false;
        }

        // 7. Register interactive "transfer" viewport tool
        if (!RegisterTransferTool(host, tools_, hotState_, error)) {
            Shutdown();
            return false;
        }

        return true;
    }

    void Shutdown() override {
        ClearPreparedTransferStageForApply();
        tools_.Clear();
        ui_.Clear();
        commands_.Clear();
        prims_.Clear();
        overlays_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        if (!hotState_) {
            return true;
        }
        const Json state = Json::Object({
            {"version", 1},
            {"lastDefinitionId", hotState_->lastDefinitionId},
            {"hasSavedSettings", hotState_->hasSavedSettings},
            {"alignmentEnabled", hotState_->alignmentEnabled},
            {"previewDeformation", hotState_->previewDeformation},
            {"previewError", hotState_->previewError},
            {"allowUniformScale", hotState_->allowUniformScale},
            {"solveSpace", hotState_->solveSpace == TransferSolveSpace::World ? "world" : "local"},
            {"editLandmarks", hotState_->editLandmarks},
        });
        const std::string dumped = state.Dump();
        outBytes.assign(dumped.begin(), dumped.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (!hotState_) {
            hotState_ = std::make_shared<TransferHotState>();
        }
        if (bytes.empty()) {
            return true;
        }
        const std::string text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        Json root;
        if (!Json::Parse(text, root) || !root.IsObject()) {
            return true;
        }
        hotState_->lastDefinitionId = root.String("lastDefinitionId", hotState_->lastDefinitionId);
        hotState_->hasSavedSettings = root.Bool("hasSavedSettings", hotState_->hasSavedSettings);
        hotState_->alignmentEnabled = root.Bool("alignmentEnabled", hotState_->alignmentEnabled);
        hotState_->previewDeformation = root.Bool("previewDeformation", hotState_->previewDeformation);
        hotState_->previewError = root.Bool("previewError", hotState_->previewError);
        hotState_->allowUniformScale = root.Bool("allowUniformScale", hotState_->allowUniformScale);
        hotState_->solveSpace =
            (root.String("solveSpace", "local") == "world")
                ? TransferSolveSpace::World
                : TransferSolveSpace::Local;
        hotState_->editLandmarks = root.Bool("editLandmarks", hotState_->editLandmarks);
        return true;
    }

private:
    std::shared_ptr<TransferHotState> hotState_;
    clay::ext::OverlayRegistry overlays_;
    clay::ext::PrimRegistry prims_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    clay::ext::ToolsRegistry tools_;
};

} // namespace clay::transfer

CLAY_REGISTER_EXTENSION(clay::transfer::TransferExtension)
