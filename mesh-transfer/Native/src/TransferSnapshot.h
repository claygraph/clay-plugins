#pragma once

#include "TransferTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::transfer {

TransferMeshSnapshot CaptureMeshSnapshot(
    const clay::ext::Scene& scene,
    const clay::ext::MeshEdit& meshEdit,
    ClayCommandContext* ctx,
    const std::string& meshPrimPath,
    bool evaluated = false,
    std::string* outError = nullptr);

} // namespace clay::transfer
