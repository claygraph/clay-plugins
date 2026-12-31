#pragma once

#include "TransferCorrespondenceMap.h"
#include "TransferTextureCompatibility.h"
#include "TransferTypes.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace clay::transfer {

struct TransferTextureSourceSelection {
    std::string materialId;
    std::string authoredPath;
    std::string resolvedPath;
    TransferTextureComponent component = TransferTextureComponent::Red;
    float normalScale = 1.0f;
    std::string nativeKey;
};

struct TransferTextureSelection {
    TransferTextureChannel channel = TransferTextureChannel::Albedo;
    int sourceUvSetIndex = 0;
    int targetUvSetIndex = 0;
    int width = 1024;
    int height = 1024;
    int paddingPixels = 8;
    std::string targetMaterialId;
    std::string expectedTargetAuthoredPath;
    std::string expectedTargetKey;
    float expectedTargetNormalScale = 1.0f;
    std::string fallbackResolvedPath;
    TransferTextureDestinationMode destinationMode = TransferTextureDestinationMode::CreateNew;
    std::string outputPath;
    std::string authoredOutputPath;
    std::vector<TransferTextureSourceSelection> sources;
};

struct TransferTextureSource {
    std::string materialId;
    std::string authoredPath;
    std::string resolvedPath;
    TransferTextureComponent component = TransferTextureComponent::Red;
    float normalScale = 1.0f;
    TransferTextureImageData image;
    std::optional<TransferMaterialTextureUse> nativeUse;
};

struct TransferTextureRequest {
    TransferTextureChannel channel = TransferTextureChannel::Albedo;
    int sourceUvSetIndex = 0;
    int targetUvSetIndex = 0;
    int width = 1024;
    int height = 1024;
    int paddingPixels = 8;
    std::string targetMaterialId;
    std::string expectedTargetAuthoredPath;
    std::string expectedTargetKey;
    float expectedTargetNormalScale = 1.0f;
    std::string fallbackResolvedPath;
    TransferTextureDestinationMode destinationMode = TransferTextureDestinationMode::CreateNew;
    std::string outputPath;
    std::string authoredOutputPath;
    std::vector<TransferTextureSource> sources;
    TransferTextureImageData fallback;
    std::optional<TransferMaterialTextureUse> targetUse;
};

struct TransferTextureStage {
    TransferTextureChannel channel = TransferTextureChannel::Albedo;
    int sourceUvSetIndex = 0;
    int targetUvSetIndex = 0;
    int paddingPixels = 8;
    std::string targetMaterialId;
    std::string expectedTargetAuthoredPath;
    std::string expectedTargetKey;
    float expectedTargetNormalScale = 1.0f;
    std::string fallbackResolvedPath;
    TransferTextureDestinationMode destinationMode = TransferTextureDestinationMode::CreateNew;
    std::string outputPath;
    std::string authoredOutputPath;
    std::vector<TransferTextureSourceSelection> sources;
    TransferTextureImageData image;
    uint64_t destinationFingerprint = 0u;
    size_t occupiedTexelCount = 0u;
    size_t transferredTexelCount = 0u;
    float coverage = 0.0f;
    std::vector<std::string> warnings;
};

struct TransferTextureCorrespondenceAtlas {
    struct Storage;
    std::shared_ptr<const Storage> storage;
};

struct TransferTextureStageResult {
    TransferTextureStage stage;
    std::shared_ptr<const TransferTextureCorrespondenceAtlas> correspondenceAtlas;
    bool cancelled = false;
    std::string error;

    bool Succeeded() const noexcept {
        return !cancelled && error.empty() && stage.image.IsValid();
    }
};

TransferTextureRequest BuildTextureTransferRequest(
    const TransferTextureSelection& selection,
    std::vector<TransferTextureImageData> sourceImages,
    TransferTextureImageData fallback,
    std::span<const TransferMaterialTextureUse> nativeSources = {},
    std::optional<TransferMaterialTextureUse> targetUse = std::nullopt);

TransferTextureStageResult StageTextureTransfer(
    const TransferCorrespondenceMap& map,
    const TransferTextureRequest& request,
    const TransferCancellation& isCancelled = {},
    const TransferProgress& reportProgress = {},
    std::shared_ptr<const TransferTextureCorrespondenceAtlas> reusableAtlas = {});

} // namespace clay::transfer
