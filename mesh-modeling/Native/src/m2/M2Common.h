#pragma once

#include <clay_ext/clay_ext.hpp>
#include "commands/ModelingCommandHelpers.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {

using clay::ext::Color4;
using clay::ext::Distance;
using clay::ext::DistanceSq;
using clay::ext::Json;
using clay::ext::Lerp;
using clay::ext::Mat4;
using clay::ext::Ray;
using clay::ext::Vec2;
using clay::ext::Vec3;
using clay::ext::Vec4;

constexpr uint32_t kInvalidId = CLAY_INVALID_INDEX;
constexpr uint64_t kNoEdgeKey = ~uint64_t(0);
constexpr float kPi = clay::ext::kPi;

inline uint64_t PackEdgeKey(uint32_t a, uint32_t b) noexcept {
    const uint32_t lo = (a < b) ? a : b;
    const uint32_t hi = (a < b) ? b : a;
    return (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
}

inline std::pair<uint32_t, uint32_t> UnpackEdgeKey(uint64_t key) noexcept {
    return {static_cast<uint32_t>(key >> 32), static_cast<uint32_t>(key & 0xFFFFFFFFu)};
}

inline bool HasShift(uint32_t mods) noexcept { return (mods & CLAY_MOD_SHIFT) != 0u; }
inline bool HasCtrl(uint32_t mods) noexcept { return (mods & CLAY_MOD_CTRL) != 0u; }
inline bool HasAlt(uint32_t mods) noexcept { return (mods & CLAY_MOD_ALT) != 0u; }
inline bool IsShiftKey(ClayKeyCode key) noexcept { return clay_key_is_shift(key) != CLAY_FALSE; }
inline bool IsCtrlKey(ClayKeyCode key) noexcept { return clay_key_is_ctrl(key) != CLAY_FALSE; }
inline bool IsEnterKey(ClayKeyCode key) noexcept { return key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER; }

inline constexpr Color4 Rgba8(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255u) noexcept {
    return {r / 255.0f, g / 255.0f, b / 255.0f, a / 255.0f};
}

inline ClayColorRgba8 ToRgba8(Color4 c) noexcept {
    auto ch = [](float v) -> uint8_t {
        return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0f, 1.0f) * 255.0f));
    };
    return ClayColorRgba8{ch(c.r), ch(c.g), ch(c.b), ch(c.a)};
}

// =============================================================================
// Geometry & Viewport Camera Helpers
// =============================================================================

Vec3 NormalizeOr(Vec3 v, Vec3 fallback = {0.0f, 1.0f, 0.0f}) noexcept;
float PointToSegmentDistSq2D(Vec2 p, Vec2 a, Vec2 b, float* outT = nullptr) noexcept;
float PointToSegmentDistSq3D(Vec3 p, Vec3 a, Vec3 b, float* outT = nullptr) noexcept;
float RayToSegmentClosest(const Ray& ray, Vec3 a, Vec3 b, float& outSegT, float& outRayT) noexcept;
bool RayIntersectTriangle(const Ray& ray, Vec3 v0, Vec3 v1, Vec3 v2,
                          float& outT, float& outU, float& outV, bool cullBackface = false) noexcept;
bool RayIntersectPlane(const Ray& ray, Vec3 planePoint, Vec3 planeNormal, Vec3& outPoint) noexcept;
Vec3 ComputePolygonNormal(std::span<const Vec3> points) noexcept;
bool TriangulatePolygon3D(std::span<const Vec3> points,
                          std::vector<std::array<uint32_t, 3>>& outTriangles);
Vec3 ClosestPointOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c) noexcept;

inline bool HasValidCamera(const ClayViewportCamera& cam) noexcept {
    return cam.viewport_width > 0.0f && cam.viewport_height > 0.0f;
}

bool ProjectWorldToScreen(const ClayViewportCamera& cam, Vec3 worldPos,
                          Vec2& outScreen, float* outNdcZ = nullptr) noexcept;
bool ScreenToRay(const ClayViewportCamera& cam, float screenX, float screenY, Ray& outRay) noexcept;
float WorldUnitsPerPixel(const ClayViewportCamera& cam, Vec3 worldPos) noexcept;
Vec3 CameraForward(const ClayViewportCamera& cam) noexcept;

bool JsonReadVec3(const Json& val, Vec3& out) noexcept;
std::vector<uint32_t> JsonReadUint32Array(const Json* val);
Json Vec3ToJson(Vec3 v);

// =============================================================================
// Global M2 Host Runtime Access (valid while extension is loaded)
// =============================================================================

struct M2Runtime {
    clay::ext::HostContext host;
    clay::ext::OverlayRegistry overlays;
    clay::ext::ToolsRegistry tools;
    clay::ext::CommandRegistry commands;
    clay::ext::UiRegistry ui;
    bool initialized = false;
};

M2Runtime& GetM2Runtime() noexcept;
const clay::ext::HostContext& GetM2Host() noexcept;

// =============================================================================
// Indexed Mesh Topology & Spatial Snapshot (Host ABI 1.0)
// =============================================================================

struct M2MeshSnapshot {
    std::string primPath;
    Mat4 worldTransform = Mat4::Identity();
    Mat4 invWorldTransform = Mat4::Identity();

    uint64_t topologyRevision = 0u;
    uint64_t positionRevision = 0u;
    uint64_t attributeRevision = 0u;

    std::vector<Vec3> localPositions;
    std::vector<Vec3> worldPositions;
    std::vector<uint32_t> denseVertexIds;
    std::vector<uint32_t> denseFaceIds;
    std::vector<std::vector<uint32_t>> faces;

    std::unordered_map<uint32_t, uint32_t> denseVertexById;
    std::unordered_map<uint32_t, uint32_t> denseFaceById;

    std::vector<std::vector<uint32_t>> vertexFaces;
    std::vector<std::vector<uint32_t>> vertexNeighbors;
    std::unordered_map<uint64_t, std::vector<uint32_t>> edgeFaces;

    std::vector<uint8_t> vertexVisible;
    std::unordered_set<uint64_t> lockedDenseEdges;

    bool Valid() const noexcept { return !primPath.empty() && !localPositions.empty(); }
    uint32_t VertexCount() const noexcept { return static_cast<uint32_t>(localPositions.size()); }
    uint32_t FaceCount() const noexcept { return static_cast<uint32_t>(faces.size()); }

    std::optional<uint32_t> FindDenseVertex(uint32_t stableVertexId) const noexcept;
    std::optional<uint32_t> FindDenseFace(uint32_t stableFaceId) const noexcept;
    uint32_t StableVertexId(uint32_t denseVertex) const noexcept;
    uint32_t StableFaceId(uint32_t denseFace) const noexcept;
    bool IsVertexVisibleDense(uint32_t denseVertex) const noexcept;
    bool IsFaceVisibleDense(uint32_t denseFace) const noexcept;
    bool IsEdgeLockedDense(uint32_t denseA, uint32_t denseB) const noexcept;
    bool HasEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept;
    bool IsBoundaryEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept;
    bool IsBoundaryVertexDense(uint32_t denseV) const noexcept;
    std::span<const uint32_t> FacesOfEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept;
    Vec3 FaceNormalLocal(uint32_t denseFace) const noexcept;
    Vec3 FaceNormalWorld(uint32_t denseFace) const noexcept;
    Vec3 FaceCenterWorld(uint32_t denseFace) const noexcept;

    struct RayHit {
        bool hit = false;
        float distance = std::numeric_limits<float>::max();
        uint32_t denseFace = kInvalidId;
        Vec3 worldPoint{};
        Vec3 localPoint{};
        Vec3 worldNormal{0.0f, 1.0f, 0.0f};
    };

    RayHit Raycast(const Ray& worldRay, bool cullBackface = false, bool respectVisibility = true) const;
};

bool LoadMeshSnapshot(const clay::ext::HostContext& host,
                      const std::string& primPath,
                      M2MeshSnapshot& outSnapshot,
                      bool loadVisibility = false,
                      bool loadLockedEdges = false,
                      bool evaluated = false);

std::string ResolveActiveMeshPrimPath(const clay::ext::HostContext& host);
std::vector<std::string> CollectSelectedMeshPrimPaths(const clay::ext::HostContext& host);
std::vector<std::string> CollectAllVisibleMeshPrimPaths(const clay::ext::HostContext& host,
                                                        const std::string& excludePath = {});
bool IsMeshPrim(const clay::ext::HostContext& host, const std::string& primPath);
std::string LeafNameOfPath(std::string_view path);

std::vector<std::pair<uint32_t, uint32_t>> ResolveSelectedEdgeVertexPairs(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const std::vector<uint32_t>& stableEdgeIds);

bool IntersectConstructionPlane(const clay::ext::HostContext& host,
                                const ClayViewportCamera& cam,
                                const Ray& ray,
                                Vec3& outWorldPoint,
                                Vec3* outPlaneNormal = nullptr);

// =============================================================================
// Overlay Helpers (2D Screen Space, 3D Translucent Surfaces, Retained Lines)
// =============================================================================

void DrawScreenLine(const clay::ext::OverlayDrawer& drawer,
                    const char* channel,
                    Vec2 a,
                    Vec2 b,
                    Color4 color,
                    float thickness = 1.5f);

void DrawScreenCircle(const clay::ext::OverlayDrawer& drawer,
                      const char* channel,
                      Vec2 center,
                      float radiusPx,
                      Color4 color,
                      float thickness = 1.5f,
                      int segments = 24);

void DrawScreenRect(const clay::ext::OverlayDrawer& drawer,
                    const char* channel,
                    Vec2 center,
                    float halfSizePx,
                    Color4 color,
                    float thickness = 1.5f);

void DrawScreenDot(const clay::ext::OverlayDrawer& drawer,
                   const char* channel,
                   Vec2 center,
                   float sizePx,
                   Color4 color,
                   bool circle = true);

enum class PreviewPointState {
    Free,
    Welded,
    Active,
    Hovered,
    WeldTarget,
    Invalid,
};

struct ScreenPreviewBatch2D {
    std::vector<ClayOverlayTriangleVertex> fillTriangles;
    std::vector<std::tuple<Vec2, Vec2, Color4>> lines;

    void AppendFilledCircle(Vec2 center, float radiusPx, Color4 color, int segments = 24);
    void AppendCircleOutline(Vec2 center, float radiusPx, Color4 color, int segments = 24);
    void AppendLine(Vec2 a, Vec2 b, Color4 color);
    void AppendTriangle(Vec2 a, Vec2 b, Vec2 c, Color4 color);
    void AppendPreviewPoint(Vec2 center, PreviewPointState state, float timeSeconds = -1.0f);
    void Submit(const clay::ext::OverlayDrawer& drawer,
                const char* channel,
                float lineThickness = 1.5f) const;
};

void DrawTwoSidedPolygonPreview(const clay::ext::OverlayDrawer& drawer,
                                const char* channel,
                                std::span<const Vec3> worldCorners,
                                Color4 fillColor,
                                Color4 wireColor,
                                float wireThickness = 2.0f,
                                bool drawWire = true);

void DrawTwoSidedTriangles(const clay::ext::OverlayDrawer& drawer,
                           const char* channel,
                           std::span<const Vec3> triVertices,
                           Color4 fillColor,
                           float depthBias = 0.0f);

class RetainedLineBatch {
public:
    ~RetainedLineBatch() { Release(); }

    void Draw(const clay::ext::OverlayDrawer& drawer,
              const ClayViewportCamera& cam,
              const char* channel,
              const char* resourceName,
              std::span<const std::pair<Vec3, Vec3>> segments,
              Color4 color,
              float lineWidthPx = 2.0f);

    void Release() noexcept;

private:
    ClayOverlayResourceHandle handle_ = CLAY_INVALID_HANDLE;
    uint64_t revision_ = 0u;
};

double MonotonicSeconds() noexcept;

// Standard option builders matching clay.tools (Host ABI 1.0)
clay::ext::ToolOptionValue MakeLabelOption(std::string id, std::string label, std::string value = {}, std::string tooltip = {});
clay::ext::ToolOptionValue MakeButtonOption(std::string id, std::string label, bool enabled = true, std::string value = {}, std::string tooltip = {});
clay::ext::ToolOptionValue MakeToggleOption(std::string id, std::string label, bool val, bool persist = true, std::string tooltip = {});
clay::ext::ToolOptionValue MakeIntOption(std::string id, std::string label, int32_t val, int32_t minV, int32_t maxV, int32_t defaultVal, bool persist = true, std::string tooltip = {});
clay::ext::ToolOptionValue MakeFloatOption(std::string id, std::string label, float val, float minV, float maxV, float defaultVal, float dragSpeed = 0.01f, bool clampMin = true, bool clampMax = true, bool persist = true, std::string tooltip = {});
clay::ext::ToolOptionValue MakeEnumOption(std::string id, std::string label, std::string current, std::vector<std::string> choices, bool segmented = false, bool persist = true, std::string tooltip = {});
clay::ext::ToolOptionValue MakeTextOption(std::string id, std::string label, std::string value, bool persist = false, std::string tooltip = {});
clay::ext::ToolOptionValue MakePrimReferenceOption(std::string id, std::string label, std::string value, std::vector<std::string> candidates = {}, bool enabled = true, std::string tooltip = {});

} // namespace clay::mesh_modeling::m2
