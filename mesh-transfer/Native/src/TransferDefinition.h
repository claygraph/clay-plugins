#pragma once

#include "TransferJson.h"
#include "TransferStaging.h"

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace clay::transfer {

// Durable surface identity uses USD polygon/vertex indices, never runtime IDs or revision tokens.
struct TransferDefinitionPoint {
    int face = -1;
    std::array<int, 3> triangle{-1, -1, -1};
    Vec3 barycentric{1.0f, 0.0f, 0.0f};
};

struct TransferDefinitionLandmark {
    uint64_t id = 0u;
    TransferDefinitionPoint source;
    TransferDefinitionPoint target;
    float weight = 1.0f;
};

struct TransferDefinitionTexture {
    std::string targetKey;
    std::string outputPath;
    std::string authoredOutputPath;
    int resolutionIndex = 2;
    int paddingPixels = 8;
    bool selected = false;
};

struct TransferDefinition {
    std::string sourceMeshId;
    std::string targetMeshId;
    std::string sourceTopology;
    std::string targetTopology;
    std::vector<TransferDefinitionLandmark> landmarks;
    TransferSolverOptions options;
    bool alignMeshes = false;
    bool previewDeformation = true;
    bool previewError = false;
    bool transferPositions = false;
    bool transferNormals = false;
    bool transferPrimvars = false;
    TransferPrimvarConflict primvarConflict = TransferPrimvarConflict::Replace;
    std::vector<TransferPrimvarSelection> primvars;
    std::array<TransferDefinitionTexture, 4> textures;
};

std::string TransferTopologySignature(const TransferMeshSnapshot& mesh);

std::vector<TransferDefinitionLandmark> CaptureDefinitionLandmarks(
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target,
    std::span<const TransferLandmarkPair> landmarks);

bool ResolveDefinitionLandmarks(
    const TransferDefinition& definition,
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target,
    std::vector<TransferLandmarkPair>& landmarks,
    std::string& error);

Json TransferDefinitionValue(const TransferDefinition& definition);
TransferDefinition DecodeTransferDefinition(const Json& value);
Json TransferDefinitionSchema();

bool IsTransferDefinitionPrim(const clay::ext::Scene& scene,
                              ClayCommandContext* ctx,
                              const char* primPath);

TransferDefinition ReadTransferDefinition(const clay::ext::Scene& scene,
                                          ClayCommandContext* ctx,
                                          const char* primPath);

void WriteTransferDefinition(const clay::ext::Scene& scene,
                             ClayCommandContext* ctx,
                             const char* primPath,
                             const TransferDefinition& definition);

} // namespace clay::transfer
