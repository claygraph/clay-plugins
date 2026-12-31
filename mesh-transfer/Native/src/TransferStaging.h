#pragma once

#include "TransferCorrespondenceMap.h"
#include "TransferTypes.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace clay::transfer {

enum class TransferPrimvarConflict {
    Replace = 0,
    Skip = 1,
    Rename = 2
};

struct TransferPrimvarSelection {
    std::string sourceName;
    PrimvarDomain sourceDomain = PrimvarDomain::Vertex;
    TransferPrimvarConflict conflict = TransferPrimvarConflict::Replace;
    std::string targetName;
};

struct TransferPositionStage {
    size_t targetVertexCount = 0u;
    size_t transferredVertexCount = 0u;
    size_t transferredNormalCount = 0u;
    float coverage = 0.0f;
    std::vector<Vec3> targetLocalPositions;
    std::vector<uint8_t> assigned;
    std::optional<CornerFloatSet> normals;
    std::vector<std::string> warnings;
};

struct TransferPrimvarProduct {
    std::string sourceName;
    std::string targetName;
    bool skipped = false;
    size_t transferredSlotCount = 0u;
    size_t targetSlotCount = 0u;
    IndexedPrimvar primvar;
    std::string warning;
};

struct TransferPrimvarStage {
    std::vector<TransferPrimvarProduct> products;
    size_t transferredSlotCount = 0u;
    size_t targetSlotCount = 0u;
    std::vector<std::string> warnings;
};

struct TransferStageResult {
    std::optional<TransferPositionStage> positions;
    std::optional<TransferPrimvarStage> primvars;
    bool cancelled = false;
    std::string error;

    bool Succeeded() const noexcept {
        return !cancelled && error.empty() && (positions.has_value() || primvars.has_value());
    }
};

bool IsGenericTransferablePrimvar(
    const PrimvarDescriptor& descriptor,
    std::string* unavailableReason = nullptr);

TransferStageResult StageTransferProducts(
    const TransferCorrespondenceMap& map,
    bool transferPositions,
    bool transferNormals,
    std::span<const TransferPrimvarSelection> primvars,
    const TransferCancellation& isCancelled = {});

std::vector<float> BuildTransferErrorColors(
    const TransferCorrespondenceMap& map,
    const TransferCancellation& isCancelled = {});

IndexedMeshData BuildStagedTargetPreview(
    const TransferMeshSnapshot& target,
    const TransferPositionStage* positions,
    const TransferPrimvarStage* primvars,
    std::span<const Vec3> solvedTargetPositions = {},
    Mat4 solveToTargetLocal = Mat4::Identity(),
    bool previewPositions = true);

} // namespace clay::transfer
