#pragma once

#include "TransferCorrespondenceMap.h"
#include "TransferJson.h"
#include "TransferStaging.h"
#include "TransferTextureStaging.h"

#include <clay_ext/clay_ext.hpp>

#include <memory>
#include <span>
#include <string>
#include <vector>

namespace clay::transfer {

struct TransferPreparedStageCache {
    std::string sourceMeshId;
    std::string targetMeshId;
    TransferRevisionFingerprint fingerprint;
    uint64_t solutionFingerprint = 0u;
    bool transferPositions = false;
    bool transferNormals = false;
    std::vector<TransferPrimvarSelection> primvars;
    std::vector<TransferTextureSelection> textures;
    std::shared_ptr<const TransferPositionStage> positions;
    std::shared_ptr<const TransferPrimvarStage> primvarsStage;
    std::vector<std::shared_ptr<const TransferTextureStage>> textureStages;
};

void PublishPreparedTransferStageForApply(TransferPreparedStageCache cache);
void ClearPreparedTransferStageForApply();

Json BuildTransferApplyRequestJson(
    const TransferCorrespondenceMap& map,
    bool transferPositions,
    bool transferNormals,
    std::span<const TransferPrimvarSelection> primvars,
    std::span<const TransferTextureSelection> textures);

bool RegisterTransferApplyCommand(
    const clay::ext::HostContext& host,
    clay::ext::CommandRegistry& registry,
    std::string& outError);

} // namespace clay::transfer
