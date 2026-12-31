#pragma once

#include "TransferTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <string>

namespace clay::transfer {

struct TransferHotState {
    std::string lastDefinitionId;
    bool hasSavedSettings = false;
    bool alignmentEnabled = false;
    bool previewDeformation = true;
    bool previewError = false;
    bool allowUniformScale = true;
    TransferSolveSpace solveSpace = TransferSolveSpace::Local;
    bool editLandmarks = false;
};

bool RegisterTransferTool(
    const clay::ext::HostContext& host,
    clay::ext::ToolsRegistry& toolsRegistry,
    std::shared_ptr<TransferHotState> hotState,
    std::string& outError);

} // namespace clay::transfer
