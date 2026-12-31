#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::selection_tools {

struct ScreenRect {
    float x = 0.0f;
    float y = 0.0f;
    float width = 0.0f;
    float height = 0.0f;

    bool Contains(float px, float py) const noexcept {
        return px >= x && px <= (x + width) && py >= y && py <= (y + height);
    }
};

inline bool PointInPolygon2D(clay::ext::Vec2 p, const std::vector<clay::ext::Vec2>& poly) noexcept {
    const size_t n = poly.size();
    if (n < 3u) return false;
    bool inside = false;
    for (size_t i = 0, j = n - 1u; i < n; j = i++) {
        const bool intersect = ((poly[i].y > p.y) != (poly[j].y > p.y)) &&
            (p.x < (poly[j].x - poly[i].x) * (p.y - poly[i].y) /
                       ((poly[j].y - poly[i].y) + 1e-12f) + poly[i].x);
        if (intersect) inside = !inside;
    }
    return inside;
}

inline bool ProjectWorldToLocalScreen(const ClayViewportCamera& camera,
                                      clay::ext::Vec3 worldPos,
                                      clay::ext::Vec2& outLocal) noexcept {
    if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
        return false;
    const clay::ext::Mat4 vp(camera.view_projection_matrix);
    const float cx = vp.m[0] * worldPos.x + vp.m[4] * worldPos.y + vp.m[8] * worldPos.z + vp.m[12];
    const float cy = vp.m[1] * worldPos.x + vp.m[5] * worldPos.y + vp.m[9] * worldPos.z + vp.m[13];
    const float cw = vp.m[3] * worldPos.x + vp.m[7] * worldPos.y + vp.m[11] * worldPos.z + vp.m[15];
    if (cw <= 1e-6f)
        return false;
    const float ndcX = cx / cw;
    const float ndcY = cy / cw;
    outLocal.x = (ndcX * 0.5f + 0.5f) * camera.viewport_width;
    outLocal.y = (0.5f - ndcY * 0.5f) * camera.viewport_height;
    return std::isfinite(outLocal.x) && std::isfinite(outLocal.y);
}

inline float MaxAxisScale(const clay::ext::Mat4& m) noexcept {
    const float sx = m.Col0().Length();
    const float sy = m.Col1().Length();
    const float sz = m.Col2().Length();
    return std::max({sx, sy, sz, 1e-6f});
}

struct SelectionBehavior {
    bool add = false;
    bool subtract = false;
    bool invert = false;

    bool IsReplace() const noexcept { return !add && !subtract && !invert; }

    static SelectionBehavior FromModifiers(uint32_t modifiers) noexcept {
        const bool shift = (modifiers & CLAY_MOD_SHIFT) != 0u;
        const bool ctrl = (modifiers & CLAY_MOD_CTRL) != 0u;
        SelectionBehavior b;
        if (shift && ctrl) {
            b.invert = true;
        } else if (shift) {
            b.add = true;
        } else if (ctrl) {
            b.subtract = true;
        }
        return b;
    }
};

struct SelectionSnapshotData {
    ClaySelectionMode mode = CLAY_SELECT_OBJECT;
    std::string activeObject;
    std::vector<std::string> selectedObjects;      // Sorted unique
    std::vector<std::string> selectedObjectOrder;  // Chronological order
    std::vector<uint32_t> selectedFaces;           // Sorted unique
    std::vector<uint32_t> selectedEdges;           // Sorted unique
    std::vector<uint32_t> selectedVertices;        // Sorted unique
    std::vector<uint32_t> selectedUvVertices;      // Sorted unique
};

struct SelectionToolsHotState {
    int32_t brushMode = 0; // 0 = Surface, 1 = Screen
    float brushScreenSize = 50.0f;
    float brushSurfaceRadius = 0.1f;
};

SelectionToolsHotState GetSelectionToolsHotState() noexcept;
void SetSelectionToolsHotState(const SelectionToolsHotState& state) noexcept;
void ResetSelectionToolsHotState() noexcept;

ClaySelectionMode NormalizePrimarySelectionMode(ClaySelectionMode mode) noexcept;
const char* SelectionModeName(ClaySelectionMode mode) noexcept;
const char* ComponentTypeToken(ClaySelectionMode mode) noexcept;
bool ParseSelectionModeName(std::string_view name, ClaySelectionMode& outMode) noexcept;
bool ParseComponentTypeToken(std::string_view token, ClaySelectionMode& outMode) noexcept;

uint32_t PickMaskForMode(ClaySelectionMode mode) noexcept;

SelectionSnapshotData CaptureSelectionSnapshot(const clay::ext::Selection& selection,
                                               ClayCommandContext* ctx = nullptr);

bool ApplySelectionSnapshot(const clay::ext::Selection& selection,
                            ClayCommandContext* ctx,
                            const SelectionSnapshotData& state);

bool SelectionSnapshotsDiffer(const SelectionSnapshotData& a,
                              const SelectionSnapshotData& b) noexcept;

clay::ext::Json SnapshotToJson(const SelectionSnapshotData& state);
bool SnapshotFromJson(const clay::ext::Json& json, SelectionSnapshotData& out);

std::vector<uint8_t> EncodeUndoPair(const SelectionSnapshotData& before,
                                    const SelectionSnapshotData& after,
                                    ClaySelectionSnapshotHandle beforeToken = CLAY_INVALID_HANDLE,
                                    ClaySelectionSnapshotHandle afterToken = CLAY_INVALID_HANDLE);
bool DecodeUndoPair(std::span<const uint8_t> bytes,
                    SelectionSnapshotData& outBefore,
                    SelectionSnapshotData& outAfter,
                    ClaySelectionSnapshotHandle* outBeforeToken = nullptr,
                    ClaySelectionSnapshotHandle* outAfterToken = nullptr);

void TrackSnapshotToken(ClaySelectionSnapshotHandle token);
void ReleaseAllTrackedSnapshotTokens(const clay::ext::HostContext& host);

std::string FormatSelectionStatus(const SelectionSnapshotData& state);
std::string FormatSelectionStatusEmptyAware(const SelectionSnapshotData& state);
std::string FormatSelectionStatusForScene(const SelectionSnapshotData& state,
                                          const clay::ext::HostContext& host,
                                          ClayCommandContext* ctx);

clay::ext::Json UInt32ArrayToJson(const std::vector<uint32_t>& ids);
clay::ext::Json StringArrayToJson(const std::vector<std::string>& items);

bool ParseStrictUInt32Array(const clay::ext::Json& arr,
                            const std::string& pathRoot,
                            std::vector<uint32_t>& out,
                            std::string& outErrCode,
                            std::string& outErrPath,
                            std::string& outErrMessage);

bool ParseStringArray(const clay::ext::Json& arr,
                      const std::string& pathRoot,
                      std::vector<std::string>& out,
                      std::string& outErrCode,
                      std::string& outErrPath,
                      std::string& outErrMessage);

std::vector<uint32_t> ApplyComponentOperation(const std::vector<uint32_t>& baseIds,
                                              const std::vector<uint32_t>& pickedIds,
                                              const SelectionBehavior& behavior);

clay::ext::Json BuildSetComponentsArgsJson(const std::vector<uint32_t>& currentSelected,
                                           const std::vector<uint32_t>& pickedIds,
                                           const std::string& meshId,
                                           ClaySelectionMode mode,
                                           const SelectionBehavior& behavior);

clay::ext::Json BuildSelectionSummaryJson(const SelectionSnapshotData& state, bool changed);

bool ParseCompactIdArray(const clay::ext::Json& arr, std::vector<uint32_t>& outIds);

// Curve control-point picking helpers via canonical clay::ext::Curves + clay::ext::Scene.
bool IsCurvePrim(const clay::ext::Curves& curves,
                 const std::string& primPath,
                 ClayCommandContext* ctx = nullptr);

bool PickCurveControlPointAt(const clay::ext::Scene& scene,
                             const clay::ext::Curves& curves,
                             const std::string& primPath,
                             const ClayViewportCamera& camera,
                             clay::ext::Vec2 localPos,
                             float maxRadiusPx,
                             uint32_t& outVertexId,
                             ClayCommandContext* ctx = nullptr);

std::vector<uint32_t> PickCurveControlPointsInRect(const clay::ext::Scene& scene,
                                                   const clay::ext::Curves& curves,
                                                   const std::string& primPath,
                                                   const ClayViewportCamera& camera,
                                                   const ScreenRect& localRect,
                                                   ClayCommandContext* ctx = nullptr);

std::vector<uint32_t> PickCurveControlPointsInPolygon(const clay::ext::Scene& scene,
                                                      const clay::ext::Curves& curves,
                                                      const std::string& primPath,
                                                      const ClayViewportCamera& camera,
                                                      const std::vector<clay::ext::Vec2>& localPolygon,
                                                      ClayCommandContext* ctx = nullptr);

std::vector<uint32_t> PickCurveControlPointsInCircle(const clay::ext::Scene& scene,
                                                     const clay::ext::Curves& curves,
                                                     const std::string& primPath,
                                                     const ClayViewportCamera& camera,
                                                     clay::ext::Vec2 localCenter,
                                                     float radiusPx,
                                                     ClayCommandContext* ctx = nullptr);

} // namespace clay::selection_tools
