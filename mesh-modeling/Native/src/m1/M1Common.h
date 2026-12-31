#pragma once

#include <clay_ext/clay_ext.hpp>
#include "commands/ModelingCommandHelpers.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m1 {

using clay::ext::BBox3;
using clay::ext::Color4;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::Quat;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::Vec4;

constexpr double kPiD = 3.14159265358979323846;
constexpr double kTwoPiD = 6.28318530717958647692;
constexpr float kPiF = clay::ext::kPi;

inline Color4 ColorRgba8(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255u) noexcept {
    return Color4{r / 255.0f, g / 255.0f, b / 255.0f, a / 255.0f};
}

inline bool IsFiniteVec3(Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline Vec3 NormalizeOr(Vec3 v, Vec3 fallback) noexcept {
    const float lenSq = v.LengthSq();
    if (!std::isfinite(lenSq) || lenSq <= 1e-12f)
        return fallback;
    return v / std::sqrt(lenSq);
}

// ---------------------------------------------------------------------------
// Double-Precision Geometry Helpers (circle/line fitting, arc-length sampling)
// ---------------------------------------------------------------------------

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3d() = default;
    Vec3d(double x_, double y_, double z_) noexcept : x(x_), y(y_), z(z_) {}
    explicit Vec3d(Vec3 v) noexcept : x(v.x), y(v.y), z(v.z) {}
    explicit Vec3d(ClayVec3 v) noexcept : x(v.x), y(v.y), z(v.z) {}

    Vec3 ToFloat() const noexcept {
        return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
    }

    Vec3d operator+(Vec3d r) const noexcept { return {x + r.x, y + r.y, z + r.z}; }
    Vec3d operator-(Vec3d r) const noexcept { return {x - r.x, y - r.y, z - r.z}; }
    Vec3d operator-() const noexcept { return {-x, -y, -z}; }
    Vec3d operator*(double s) const noexcept { return {x * s, y * s, z * s}; }
    Vec3d operator/(double s) const noexcept { return {x / s, y / s, z / s}; }
    Vec3d& operator+=(Vec3d r) noexcept { x += r.x; y += r.y; z += r.z; return *this; }
    Vec3d& operator-=(Vec3d r) noexcept { x -= r.x; y -= r.y; z -= r.z; return *this; }
    Vec3d& operator*=(double s) noexcept { x *= s; y *= s; z *= s; return *this; }
    Vec3d& operator/=(double s) noexcept { x /= s; y /= s; z /= s; return *this; }

    double Dot(Vec3d r) const noexcept { return x * r.x + y * r.y + z * r.z; }
    Vec3d Cross(Vec3d r) const noexcept {
        return {y * r.z - z * r.y, z * r.x - x * r.z, x * r.y - y * r.x};
    }
    double LengthSq() const noexcept { return x * x + y * y + z * z; }
    double Length() const noexcept { return std::sqrt(LengthSq()); }

    Vec3d Normalized() const noexcept {
        const double len = Length();
        return len > 1e-15 ? (*this / len) : Vec3d{0.0, 0.0, 0.0};
    }
};

inline Vec3d operator*(double s, Vec3d v) noexcept { return v * s; }

inline Vec3d TransformPointD(const Mat4& m, Vec3d p) noexcept {
    const double w = m.m[3] * p.x + m.m[7] * p.y + m.m[11] * p.z + m.m[15];
    const double x = m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12];
    const double y = m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z + m.m[13];
    const double z = m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14];
    if (std::fabs(w) > 1e-12 && std::fabs(w - 1.0) > 1e-10)
        return {x / w, y / w, z / w};
    return {x, y, z};
}

struct Mat3d {
    double m[3][3] = {
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}
    };

    double& operator()(int r, int c) noexcept { return m[r][c]; }
    double operator()(int r, int c) const noexcept { return m[r][c]; }
};

bool Solve3x3(const Mat3d& A, Vec3d b, Vec3d& outX) noexcept;

bool JacobiSymmetricEigen3x3(const Mat3d& A,
                             std::array<double, 3>& outEvals,
                             std::array<Vec3d, 3>& outEvecs) noexcept;

// Computes a deterministic right-handed world-space frame with +Y aligned to `worldNormal`.
Quat BuildOrientationFromYNormal(Vec3 worldNormal, Vec3 hintX = {1.0f, 0.0f, 0.0f}) noexcept;

// ---------------------------------------------------------------------------
// JSON Read Helpers over clay::ext::Json
// ---------------------------------------------------------------------------

bool ReadJsonUInt32Array(const Json& obj, std::string_view key, std::vector<uint32_t>& out);
bool ReadJsonFloatArray(const Json& obj, std::string_view key, std::vector<float>& out);
bool ReadJsonVec3Array(const Json& obj, std::string_view key, std::vector<Vec3>& out);
bool ReadJsonVec3(const Json& obj, std::string_view key, Vec3& out);

// Extracts user-facing message from either plain text or structured JSON error.
std::string ExtractReadableError(const std::string& rawError);

// ---------------------------------------------------------------------------
// ToolOption Helpers (clay::ext::ToolOptionValue)
// ---------------------------------------------------------------------------

clay::ext::ToolOptionValue MakeLabelOption(std::string id, std::string label);
clay::ext::ToolOptionValue MakeTextOption(std::string id, std::string text);
clay::ext::ToolOptionValue MakeButtonOption(std::string id, std::string label, bool enabled = true, std::string tooltip = {});
clay::ext::ToolOptionValue MakeToggleOption(std::string id, std::string label, bool value, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeFloatSliderOption(std::string id, std::string label, float value, float minV, float maxV, float defaultV, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeFloatDragOption(std::string id, std::string label, float value, float minV, float maxV, float defaultV, float dragSpeed = 0.0f, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeFloatDragMinOption(std::string id, std::string label, float value, float minV, float defaultV, float dragSpeed = 0.0f, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeFloatFieldOption(std::string id, std::string label, float value, float defaultV, float dragSpeed = 0.01f, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeIntDragOption(std::string id, std::string label, int32_t value, int32_t minV, int32_t maxV, int32_t defaultV, std::string tooltip = {}, uint32_t flags = 0u);
clay::ext::ToolOptionValue MakeEnumOption(std::string id, std::string label, std::string current, std::vector<std::string> choices, bool segmented = false, std::string tooltip = {}, uint32_t flags = 0u);

// ---------------------------------------------------------------------------
// Indexed Mesh Topology & Selection Helpers
// ---------------------------------------------------------------------------

inline uint64_t PackDenseEdgeKey(int32_t a, int32_t b) noexcept {
    const uint32_t lo = static_cast<uint32_t>((std::min)(a, b));
    const uint32_t hi = static_cast<uint32_t>((std::max)(a, b));
    return (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
}

inline std::pair<int32_t, int32_t> UnpackDenseEdgeKey(uint64_t key) noexcept {
    return {static_cast<int32_t>(key >> 32), static_cast<int32_t>(key & 0xFFFFFFFFu)};
}

struct IndexedTopology {
    std::vector<Vec3> positions;
    std::vector<uint32_t> denseVertexIds;
    std::vector<uint32_t> denseFaceIds;
    std::unordered_map<uint32_t, int32_t> denseVertexById;
    std::unordered_map<uint32_t, int32_t> denseFaceById;
    std::vector<uint32_t> faceVertexCounts;
    std::vector<uint32_t> faceVertexIndices;
    std::vector<uint32_t> faceOffsets;
    std::vector<std::vector<int32_t>> vertexNeighbors;
    std::vector<std::vector<int32_t>> vertexFaces;
    std::unordered_map<uint64_t, std::vector<int32_t>> edgeFaces;
    std::vector<uint8_t> isBorderVertex;

    bool IsBoundaryEdge(uint64_t denseEdgeKey) const noexcept {
        const auto it = edgeFaces.find(denseEdgeKey);
        return it != edgeFaces.end() && it->second.size() == 1u;
    }

    int32_t FindDenseVertex(uint32_t stableVertexId) const noexcept {
        const auto it = denseVertexById.find(stableVertexId);
        return it != denseVertexById.end() ? it->second : -1;
    }

    int32_t FindDenseFace(uint32_t stableFaceId) const noexcept {
        const auto it = denseFaceById.find(stableFaceId);
        return it != denseFaceById.end() ? it->second : -1;
    }
};

IndexedTopology BuildIndexedTopology(const clay::ext::MeshIndexedSnapshot& snap);

std::vector<int32_t> CollectSelectedDenseVertices(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const IndexedTopology& topo,
    ClaySelectionMode mode);

std::vector<uint64_t> CollectSelectedDenseEdgeKeys(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const IndexedTopology& topo,
    ClaySelectionMode mode,
    std::vector<uint32_t>* outSelectedEdgeIds = nullptr);

std::vector<uint8_t> ReadVertexVisibility(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const std::vector<uint32_t>& vertexIds);

bool ExecuteHostCommandJson(const clay::ext::HostContext& host,
                            const char* commandId,
                            const std::string& argsJson,
                            std::string* outResultJson = nullptr,
                            std::string* outError = nullptr);

// Accepts any active host EditOperation safely (for use inside canDeactivate).
bool AcceptActiveEditOperationIfNeeded(const clay::ext::HostContext& host) noexcept;

// ---------------------------------------------------------------------------
// Reusable Click + Marquee Component Selection Helper over clay::ext::Selection
// ---------------------------------------------------------------------------

class SelectionGestureHelper {
public:
    void Reset(const clay::ext::HostContext& host);
    bool IsBoxSelecting() const noexcept { return boxSelecting_; }
    bool IsDragging() const noexcept { return dragging_; }

    bool OnPointerDown(const clay::ext::HostContext& host, const ClayToolPointerEvent& ev);
    bool OnPointerMove(const clay::ext::HostContext& host, const ClayToolPointerEvent& ev);
    bool OnPointerUp(const clay::ext::HostContext& host, const ClayToolPointerEvent& ev);

    void DrawOverlay(const ClayViewportCamera& camera,
                     const clay::ext::OverlayDrawer& drawer) const;

private:
    bool dragging_ = false;
    bool boxSelecting_ = false;
    Vec2 startScreen_{};
    Vec2 curScreen_{};
    Vec2 startViewport_{};
    Vec2 curViewport_{};
    uint64_t viewportId_ = 0u;
};

} // namespace clay::mesh_modeling::m1
