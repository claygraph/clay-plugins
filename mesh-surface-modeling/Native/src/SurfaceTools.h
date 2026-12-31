#pragma once

#include "SurfaceTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <string>

namespace clay::surface_modeling {

struct SurfaceToolsHotState {
    bool hasRevolve = false;
    bool restoreRevolve = false;
    RevolveRequest revolve{};

    bool hasLoft = false;
    bool restoreLoft = false;
    LoftRequest loft{};

    bool hasSweep = false;
    bool restoreSweep = false;
    SweepRequest sweep{};
    float sweepProfileRotationDegrees = 0.0f;

    bool hasExtrude = false;
    bool restoreExtrude = false;
    ExtrudeCurveRequest extrude{};
};

bool RegisterSurfaceModelingTools(const clay::ext::HostContext& host,
                                  clay::ext::OverlayRegistry& overlays,
                                  clay::ext::ToolsRegistry& tools,
                                  const std::shared_ptr<SurfaceToolsHotState>& hotState,
                                  std::string& error);

} // namespace clay::surface_modeling
