#include "m1/M1ToolsRegistration.h"
#include "m1/M1Common.h"
#include "m1/M1InternalTools.h"
#include "m1/M1OverlayPreview.h"

#include <memory>

namespace clay::mesh_modeling {

namespace {

struct M1RegistrationState {
    clay::ext::ToolsRegistry tools;
    clay::ext::OverlayRegistry overlays;
};

std::unique_ptr<M1RegistrationState>& GetM1State() {
    static std::unique_ptr<M1RegistrationState> state;
    return state;
}

} // namespace

bool RegisterM1Tools(const clay::ext::HostContext& host, std::string& outError) {
    UnregisterM1Tools();

    auto state = std::make_unique<M1RegistrationState>();

    if (!m1::RegisterM1OverlayChannels(host, state->overlays, outError))
        return false;

    if (!m1::RegisterExtrudeToolAndShiftDrag(host, state->tools, outError))
        return false;
    if (!m1::RegisterBridgeTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterCircularizeTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterRedistributeTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterStraightenTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterRelaxTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterBevelTool(host, state->tools, outError))
        return false;
    if (!m1::RegisterMirrorTool(host, state->tools, outError))
        return false;

    GetM1State() = std::move(state);
    return true;
}

void UnregisterM1Tools() {
    if (auto& state = GetM1State()) {
        state->tools.Clear();
        state->overlays.Clear();
        state.reset();
    }
}

} // namespace clay::mesh_modeling
