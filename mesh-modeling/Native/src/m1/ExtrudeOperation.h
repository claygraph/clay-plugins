#pragma once

#include "m1/M1Common.h"
#include "m1/M1ToolsRegistration.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace clay::mesh_modeling::m1 {

constexpr int32_t kMaxExtrudeDivisions = 64;

enum class ExtrudeGroupingMode {
    Connected = 0,
    Separate = 1
};

struct ExtrudeEditFrame {
    Vec3 pivotWorld{};
    Quat planeWorld = Quat::Identity();
    Quat normalWorld = Quat::Identity();
};

struct FaceExtrudeSourceData {
    std::vector<uint32_t> faceIds;                // Sorted ascending (matches mesh.extrudeFaces)
    std::vector<std::vector<uint32_t>> faceLoops; // Stable VertexIds per face (parallel to faceIds)
    std::vector<uint32_t> frontFaceOrder;         // Original selection order (preserves LastSelected)
    std::unordered_map<uint32_t, Vec3> sourceVertexPositions;
    Vec3 averageNormalLocal{0.0f, 1.0f, 0.0f};
    Vec3 centerLocal{};
};

struct EdgeExtrudeStripData {
    uint32_t edgeId = CLAY_INVALID_INDEX;
    uint32_t a = CLAY_INVALID_INDEX; // Oriented along adjacent face loop
    uint32_t b = CLAY_INVALID_INDEX;
};

struct EdgeExtrudeSourceData {
    std::vector<uint32_t> edgeIds; // In selection order
    std::vector<EdgeExtrudeStripData> strips;
    std::vector<uint32_t> sortedSourceVertices;
    std::vector<Vec3> sourceVertexPositions;
    Vec3 averageFaceNormalLocal{0.0f, 1.0f, 0.0f};
    Vec3 averageOutwardLocal{0.0f, 1.0f, 0.0f};
    Vec3 centerLocal{};
};

struct ExtrudeSourceData {
    bool isEdge = false;
    FaceExtrudeSourceData face;
    EdgeExtrudeSourceData edge;
};

bool CaptureExtrudeSource(const clay::ext::HostContext& host,
                          const std::string& meshPath,
                          ClaySelectionMode mode,
                          ExtrudeSourceData& outSource,
                          ExtrudeEditFrame& outFrame,
                          std::string& outError);

bool StartExtrudeEditOperation(const clay::ext::HostContext& host,
                               const clay::ext::ToolHost& toolHost,
                               const std::string& meshPath,
                               ExtrudeSourceData source,
                               const ExtrudeEditFrame& frame,
                               std::string& outError);

} // namespace clay::mesh_modeling::m1
