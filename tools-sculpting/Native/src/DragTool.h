#pragma once

#include "DragStrokeModes.h"
#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <string>

namespace clay::sculpting {

struct DragHotState {
    DragBrushMode mode = DragBrushMode::Grab;
    DragFalloffType falloffType = DragFalloffType::Surface;
    float relaxStrength = 0.5f;
    float hardness = 0.5f;
    DragSlideSolverSettings slideSolverSettings;
};

bool RegisterDragTool(const clay::ext::HostContext& host,
                      clay::ext::ToolsRegistry& tools,
                      std::shared_ptr<DragHotState> hotState,
                      int32_t order,
                      std::string& error);

} // namespace clay::sculpting
