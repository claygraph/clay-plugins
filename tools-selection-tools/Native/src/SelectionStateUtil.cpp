#include "SelectionStateUtil.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>
#include <unordered_set>

namespace clay::selection_tools {

using clay::ext::BasisCurvesData;
using clay::ext::Curves;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::Mat4;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::Vec2;
using clay::ext::Vec3;

namespace {

std::mutex gHotStateMutex;
SelectionToolsHotState gHotState{};

std::mutex gTokenMutex;
std::vector<ClaySelectionSnapshotHandle> gTrackedSnapshotTokens;

void SortUniqueStrings(std::vector<std::string>& v) {
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
}

void SortUniqueU32(std::vector<uint32_t>& v) {
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
}

bool ParseU32Token(std::string_view token, uint32_t& out) noexcept {
    if (token.empty()) return false;
    uint64_t val = 0;
    for (char c : token) {
        if (c < '0' || c > '9') return false;
        val = val * 10u + static_cast<uint64_t>(c - '0');
        if (val > 0xFFFFFFFFull) return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

std::string PrimDisplayLabel(const Scene&,
                             const std::string& primPath,
                             ClayCommandContext*) {
    const size_t slash = primPath.find_last_of('/');
    if (slash != std::string::npos && slash + 1u < primPath.size())
        return primPath.substr(slash + 1u);
    return primPath;
}

bool LoadCurveWorldPoints(const Scene& scene,
                          const Curves& curves,
                          const std::string& primPath,
                          std::vector<Vec3>& outWorldPoints,
                          ClayCommandContext* ctx) {
    outWorldPoints.clear();
    if (!curves || primPath.empty())
        return false;
    auto data = curves.ReadBasisCurves(ctx, primPath.c_str());
    if (!data || data->points.empty())
        return false;

    Mat4 world = Mat4::Identity();
    if (scene) {
        if (auto mat = scene.GetWorldMatrix(ctx, primPath.c_str()))
            world = *mat;
    }

    outWorldPoints.reserve(data->points.size());
    for (const Vec3& p : data->points) {
        outWorldPoints.push_back(world.TransformPoint(p));
    }
    return true;
}

} // namespace

SelectionToolsHotState GetSelectionToolsHotState() noexcept {
    std::lock_guard<std::mutex> lock(gHotStateMutex);
    return gHotState;
}

void SetSelectionToolsHotState(const SelectionToolsHotState& state) noexcept {
    std::lock_guard<std::mutex> lock(gHotStateMutex);
    gHotState = state;
    gHotState.brushMode = (gHotState.brushMode == 1) ? 1 : 0;
    gHotState.brushScreenSize =
        std::isfinite(gHotState.brushScreenSize)
            ? std::clamp(gHotState.brushScreenSize, 5.0f, 600.0f)
            : 50.0f;
    gHotState.brushSurfaceRadius =
        (std::isfinite(gHotState.brushSurfaceRadius) && gHotState.brushSurfaceRadius > 0.0f)
            ? gHotState.brushSurfaceRadius
            : 0.1f;
}

void ResetSelectionToolsHotState() noexcept {
    std::lock_guard<std::mutex> lock(gHotStateMutex);
    gHotState = SelectionToolsHotState{};
}

ClaySelectionMode NormalizePrimarySelectionMode(ClaySelectionMode mode) noexcept {
    switch (mode) {
        case CLAY_SELECT_FACE: return CLAY_SELECT_FACE;
        case CLAY_SELECT_EDGE: return CLAY_SELECT_EDGE;
        case CLAY_SELECT_VERTEX:
        case CLAY_SELECT_CURVE_CV: return CLAY_SELECT_VERTEX;
        case CLAY_SELECT_OBJECT:
        default: return CLAY_SELECT_OBJECT;
    }
}

const char* SelectionModeName(ClaySelectionMode mode) noexcept {
    switch (NormalizePrimarySelectionMode(mode)) {
        case CLAY_SELECT_FACE: return "Face";
        case CLAY_SELECT_EDGE: return "Edge";
        case CLAY_SELECT_VERTEX: return "Vertex";
        case CLAY_SELECT_OBJECT:
        default: return "Object";
    }
}

const char* ComponentTypeToken(ClaySelectionMode mode) noexcept {
    switch (NormalizePrimarySelectionMode(mode)) {
        case CLAY_SELECT_FACE: return "face";
        case CLAY_SELECT_EDGE: return "edge";
        case CLAY_SELECT_VERTEX: return "vertex";
        default: return "object";
    }
}

bool ParseSelectionModeName(std::string_view name, ClaySelectionMode& outMode) noexcept {
    if (name == "Object") { outMode = CLAY_SELECT_OBJECT; return true; }
    if (name == "Face") { outMode = CLAY_SELECT_FACE; return true; }
    if (name == "Edge") { outMode = CLAY_SELECT_EDGE; return true; }
    if (name == "Vertex") { outMode = CLAY_SELECT_VERTEX; return true; }
    return false;
}

bool ParseComponentTypeToken(std::string_view token, ClaySelectionMode& outMode) noexcept {
    if (token == "face") { outMode = CLAY_SELECT_FACE; return true; }
    if (token == "edge") { outMode = CLAY_SELECT_EDGE; return true; }
    if (token == "vertex") { outMode = CLAY_SELECT_VERTEX; return true; }
    return false;
}

uint32_t PickMaskForMode(ClaySelectionMode mode) noexcept {
    switch (NormalizePrimarySelectionMode(mode)) {
        case CLAY_SELECT_FACE: return CLAY_PICK_MASK_FACES;
        case CLAY_SELECT_EDGE: return CLAY_PICK_MASK_EDGES;
        case CLAY_SELECT_VERTEX: return CLAY_PICK_MASK_VERTICES;
        case CLAY_SELECT_OBJECT:
        default: return CLAY_PICK_MASK_OBJECTS;
    }
}

SelectionSnapshotData CaptureSelectionSnapshot(const Selection& selection,
                                               ClayCommandContext* ctx) {
    SelectionSnapshotData snap;
    if (!selection)
        return snap;

    snap.mode = NormalizePrimarySelectionMode(selection.Mode(ctx));
    snap.activeObject = selection.ActiveObject(ctx);
    snap.selectedObjectOrder = selection.SelectedObjects(ctx);
    snap.selectedObjects = snap.selectedObjectOrder;
    SortUniqueStrings(snap.selectedObjects);

    const char* prim = snap.activeObject.empty() ? nullptr : snap.activeObject.c_str();
    snap.selectedFaces = selection.SelectedComponents(CLAY_SELECT_FACE, prim, ctx);
    snap.selectedEdges = selection.SelectedComponents(CLAY_SELECT_EDGE, prim, ctx);
    snap.selectedVertices = selection.SelectedComponents(CLAY_SELECT_VERTEX, prim, ctx);
    snap.selectedUvVertices = selection.SelectedComponents(CLAY_SELECT_UV, prim, ctx);
    SortUniqueU32(snap.selectedFaces);
    SortUniqueU32(snap.selectedEdges);
    SortUniqueU32(snap.selectedVertices);
    SortUniqueU32(snap.selectedUvVertices);
    return snap;
}

bool ApplySelectionSnapshot(const Selection& selection,
                            ClayCommandContext* ctx,
                            const SelectionSnapshotData& state) {
    if (!selection)
        return false;

    const ClaySelectionMode targetMode = NormalizePrimarySelectionMode(state.mode);
    const std::string& active = state.activeObject;

    std::vector<std::string> orderedObjects =
        !state.selectedObjectOrder.empty() ? state.selectedObjectOrder : state.selectedObjects;
    if (orderedObjects.empty() && !active.empty() && targetMode != CLAY_SELECT_OBJECT) {
        orderedObjects.push_back(active);
    }

    std::vector<const char*> ptrs;
    ptrs.reserve(orderedObjects.size());
    std::unordered_set<std::string> seen;
    for (const std::string& id : orderedObjects) {
        if (!id.empty() && seen.insert(id).second) {
            ptrs.push_back(id.c_str());
        }
    }
    if (!active.empty() && seen.insert(active).second) {
        ptrs.push_back(active.c_str());
    }

    const char* activePtr = active.empty() ? nullptr : active.c_str();
    if (!selection.SetMode(CLAY_SELECT_OBJECT, nullptr, ctx)) {
        return false;
    }
    if (!selection.SetSelectedObjects(
            std::span<const char* const>(ptrs.data(), ptrs.size()),
            CLAY_SEL_OP_REPLACE, activePtr, ctx)) {
        return false;
    }

    if (targetMode != CLAY_SELECT_OBJECT && !active.empty()) {
        if (!selection.SetMode(targetMode, activePtr, ctx)) {
            return false;
        }
    }

    selection.SetSelectedComponents(CLAY_SELECT_FACE, state.selectedFaces, CLAY_SEL_OP_REPLACE, activePtr, ctx);
    selection.SetSelectedComponents(CLAY_SELECT_EDGE, state.selectedEdges, CLAY_SEL_OP_REPLACE, activePtr, ctx);
    selection.SetSelectedComponents(CLAY_SELECT_VERTEX, state.selectedVertices, CLAY_SEL_OP_REPLACE, activePtr, ctx);
    selection.SetSelectedComponents(CLAY_SELECT_UV, state.selectedUvVertices, CLAY_SEL_OP_REPLACE, activePtr, ctx);
    return true;
}

bool SelectionSnapshotsDiffer(const SelectionSnapshotData& a,
                              const SelectionSnapshotData& b) noexcept {
    return NormalizePrimarySelectionMode(a.mode) != NormalizePrimarySelectionMode(b.mode) ||
           a.activeObject != b.activeObject ||
           a.selectedObjects != b.selectedObjects ||
           a.selectedObjectOrder != b.selectedObjectOrder ||
           a.selectedFaces != b.selectedFaces ||
           a.selectedEdges != b.selectedEdges ||
           a.selectedVertices != b.selectedVertices ||
           a.selectedUvVertices != b.selectedUvVertices;
}

Json UInt32ArrayToJson(const std::vector<uint32_t>& ids) {
    Json arr = Json::Array();
    for (uint32_t id : ids)
        arr.Push(static_cast<int64_t>(id));
    return arr;
}

Json StringArrayToJson(const std::vector<std::string>& items) {
    Json arr = Json::Array();
    for (const std::string& s : items)
        arr.Push(s);
    return arr;
}

bool ParseStrictUInt32Array(const Json& arr,
                            const std::string& pathRoot,
                            std::vector<uint32_t>& out,
                            std::string& outErrCode,
                            std::string& outErrPath,
                            std::string& outErrMessage) {
    out.clear();
    if (!arr.IsArray()) {
        outErrCode = "invalid_type";
        outErrPath = pathRoot;
        outErrMessage = "Expected an array of component IDs.";
        return false;
    }
    const auto& items = arr.AsArray();
    out.reserve(items.size());
    for (size_t i = 0; i < items.size(); ++i) {
        const Json& item = items[i];
        if (!item.IsNumber()) {
            outErrCode = "invalid_type";
            outErrPath = pathRoot + "/" + std::to_string(i);
            outErrMessage = "Component ID must be an unsigned 32-bit integer.";
            return false;
        }
        const double d = item.AsDouble();
        if (!std::isfinite(d) || std::floor(d) != d || d < 0.0 || d > 4294967295.0) {
            outErrCode = "out_of_range";
            outErrPath = pathRoot + "/" + std::to_string(i);
            outErrMessage = "Component ID must be in [0, 4294967295].";
            return false;
        }
        out.push_back(static_cast<uint32_t>(d));
    }
    return true;
}

bool ParseStringArray(const Json& arr,
                      const std::string& pathRoot,
                      std::vector<std::string>& out,
                      std::string& outErrCode,
                      std::string& outErrPath,
                      std::string& outErrMessage) {
    out.clear();
    if (!arr.IsArray()) {
        outErrCode = "invalid_type";
        outErrPath = pathRoot;
        outErrMessage = "Expected an array of strings.";
        return false;
    }
    const auto& items = arr.AsArray();
    out.reserve(items.size());
    for (size_t i = 0; i < items.size(); ++i) {
        if (!items[i].IsString()) {
            outErrCode = "invalid_type";
            outErrPath = pathRoot + "/" + std::to_string(i);
            outErrMessage = "Array item must be a string.";
            return false;
        }
        out.push_back(items[i].AsString());
    }
    return true;
}

Json SnapshotToJson(const SelectionSnapshotData& state) {
    return Json::Object({
        {"mode", SelectionModeName(state.mode)},
        {"activeObject", state.activeObject},
        {"selectedObjects", StringArrayToJson(state.selectedObjects)},
        {"selectedObjectOrder", StringArrayToJson(state.selectedObjectOrder)},
        {"selectedFaces", UInt32ArrayToJson(state.selectedFaces)},
        {"selectedEdges", UInt32ArrayToJson(state.selectedEdges)},
        {"selectedVertices", UInt32ArrayToJson(state.selectedVertices)},
        {"selectedUvVertices", UInt32ArrayToJson(state.selectedUvVertices)},
    });
}

bool SnapshotFromJson(const Json& json, SelectionSnapshotData& out) {
    out = SelectionSnapshotData{};
    if (!json.IsObject()) return false;

    if (const Json* v = json.Get("mode"); v && v->IsString()) {
        ParseSelectionModeName(v->AsString(), out.mode);
    }
    if (const Json* v = json.Get("activeObject"); v && v->IsString()) {
        out.activeObject = v->AsString();
    }
    auto readStrings = [&](const char* key, std::vector<std::string>& dst) {
        if (const Json* v = json.Get(key); v && v->IsArray()) {
            for (const Json& item : v->AsArray()) {
                if (item.IsString()) dst.push_back(item.AsString());
            }
        }
    };
    auto readU32 = [&](const char* key, std::vector<uint32_t>& dst) {
        if (const Json* v = json.Get(key); v && v->IsArray()) {
            for (const Json& item : v->AsArray()) {
                if (item.IsNumber() && item.AsDouble() >= 0.0 && item.AsDouble() <= 4294967295.0)
                    dst.push_back(static_cast<uint32_t>(item.AsDouble()));
            }
            SortUniqueU32(dst);
        }
    };
    readStrings("selectedObjects", out.selectedObjects);
    SortUniqueStrings(out.selectedObjects);
    readStrings("selectedObjectOrder", out.selectedObjectOrder);
    readU32("selectedFaces", out.selectedFaces);
    readU32("selectedEdges", out.selectedEdges);
    readU32("selectedVertices", out.selectedVertices);
    readU32("selectedUvVertices", out.selectedUvVertices);
    return true;
}

std::vector<uint8_t> EncodeUndoPair(const SelectionSnapshotData& before,
                                    const SelectionSnapshotData& after,
                                    ClaySelectionSnapshotHandle beforeToken,
                                    ClaySelectionSnapshotHandle afterToken) {
    Json root = Json::Object({
        {"before", SnapshotToJson(before)},
        {"after", SnapshotToJson(after)},
    });
    if (beforeToken != CLAY_INVALID_HANDLE)
        root.Set("beforeToken", std::to_string(beforeToken));
    if (afterToken != CLAY_INVALID_HANDLE)
        root.Set("afterToken", std::to_string(afterToken));
    const std::string s = root.Dump();
    return std::vector<uint8_t>(s.begin(), s.end());
}

bool DecodeUndoPair(std::span<const uint8_t> bytes,
                    SelectionSnapshotData& outBefore,
                    SelectionSnapshotData& outAfter,
                    ClaySelectionSnapshotHandle* outBeforeToken,
                    ClaySelectionSnapshotHandle* outAfterToken) {
    if (outBeforeToken) *outBeforeToken = CLAY_INVALID_HANDLE;
    if (outAfterToken) *outAfterToken = CLAY_INVALID_HANDLE;
    if (bytes.empty()) return false;

    const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    Json root;
    if (!Json::Parse(text, root) || !root.IsObject())
        return false;
    const Json* b = root.Get("before");
    const Json* a = root.Get("after");
    if (!b || !a) return false;
    if (!SnapshotFromJson(*b, outBefore) || !SnapshotFromJson(*a, outAfter))
        return false;

    auto parseToken = [](const Json* v) -> ClaySelectionSnapshotHandle {
        if (!v || !v->IsString() || v->AsString().empty())
            return CLAY_INVALID_HANDLE;
        uint64_t val = 0;
        for (char c : v->AsString()) {
            if (c < '0' || c > '9') return CLAY_INVALID_HANDLE;
            val = val * 10u + static_cast<uint64_t>(c - '0');
        }
        return val;
    };
    if (outBeforeToken) *outBeforeToken = parseToken(root.Get("beforeToken"));
    if (outAfterToken) *outAfterToken = parseToken(root.Get("afterToken"));
    return true;
}

void TrackSnapshotToken(ClaySelectionSnapshotHandle token) {
    if (token == CLAY_INVALID_HANDLE) return;
    std::lock_guard<std::mutex> lock(gTokenMutex);
    gTrackedSnapshotTokens.push_back(token);
}

void ReleaseAllTrackedSnapshotTokens(const HostContext& host) {
    std::vector<ClaySelectionSnapshotHandle> tokens;
    {
        std::lock_guard<std::mutex> lock(gTokenMutex);
        tokens.swap(gTrackedSnapshotTokens);
    }
    if (tokens.empty()) return;
    const Selection selection(host);
    if (!selection || !selection.Raw()->release_snapshot) return;
    for (ClaySelectionSnapshotHandle token : tokens) {
        selection.Raw()->release_snapshot(token);
    }
}

std::string FormatSelectionStatus(const SelectionSnapshotData& state) {
    const ClaySelectionMode mode = NormalizePrimarySelectionMode(state.mode);
    if (mode == CLAY_SELECT_FACE) {
        const size_t n = state.selectedFaces.size();
        if (n == 0) return "Selection cleared";
        return std::to_string(n) + (n == 1 ? " face selected" : " faces selected");
    }
    if (mode == CLAY_SELECT_EDGE) {
        const size_t n = state.selectedEdges.size();
        if (n == 0) return "Selection cleared";
        return std::to_string(n) + (n == 1 ? " edge selected" : " edges selected");
    }
    if (mode == CLAY_SELECT_VERTEX) {
        const size_t n = state.selectedVertices.size();
        if (n == 0) return "Selection cleared";
        return std::to_string(n) + (n == 1 ? " vertex selected" : " vertices selected");
    }
    const size_t n = state.selectedObjects.size();
    if (n == 0) return "Selection cleared";
    if (n == 1) {
        const std::string& p = state.selectedObjects.front();
        const size_t slash = p.find_last_of('/');
        const std::string label = (slash != std::string::npos && slash + 1u < p.size())
            ? p.substr(slash + 1u) : p;
        return "Selected " + label;
    }
    return std::to_string(n) + " objects selected";
}

std::string FormatSelectionStatusEmptyAware(const SelectionSnapshotData& state) {
    const ClaySelectionMode mode = NormalizePrimarySelectionMode(state.mode);
    if (mode == CLAY_SELECT_FACE) {
        const size_t n = state.selectedFaces.size();
        if (n == 0) return "No faces selected";
        return std::to_string(n) + (n == 1 ? " face selected" : " faces selected");
    }
    if (mode == CLAY_SELECT_EDGE) {
        const size_t n = state.selectedEdges.size();
        if (n == 0) return "No edges selected";
        return std::to_string(n) + (n == 1 ? " edge selected" : " edges selected");
    }
    if (mode == CLAY_SELECT_VERTEX) {
        const size_t n = state.selectedVertices.size();
        if (n == 0) return "No vertices selected";
        return std::to_string(n) + (n == 1 ? " vertex selected" : " vertices selected");
    }
    if (state.selectedObjects.empty()) return "No selection";
    return FormatSelectionStatus(state);
}

std::string FormatSelectionStatusForScene(const SelectionSnapshotData& state,
                                          const HostContext& host,
                                          ClayCommandContext* ctx) {
    const ClaySelectionMode mode = NormalizePrimarySelectionMode(state.mode);
    if (mode == CLAY_SELECT_OBJECT) {
        const Scene scene(host);
        if (state.selectedObjects.size() == 1u) {
            return "Selected " + PrimDisplayLabel(scene, state.selectedObjects.front(), ctx);
        }
        if (state.selectedObjects.size() > 1u && scene) {
            bool allMeshes = true;
            for (const std::string& p : state.selectedObjects) {
                auto rev = scene.GetPrimRevision(ctx, p.c_str());
                if (!rev || !rev->isMesh) {
                    allMeshes = false;
                    break;
                }
            }
            if (allMeshes)
                return std::to_string(state.selectedObjects.size()) + " meshes selected";
        }
    }
    return FormatSelectionStatus(state);
}

std::vector<uint32_t> ApplyComponentOperation(const std::vector<uint32_t>& baseIds,
                                              const std::vector<uint32_t>& pickedIds,
                                              const SelectionBehavior& behavior) {
    if (behavior.IsReplace()) {
        std::vector<uint32_t> out = pickedIds;
        SortUniqueU32(out);
        return out;
    }
    std::set<uint32_t> result(baseIds.begin(), baseIds.end());
    if (behavior.add) {
        result.insert(pickedIds.begin(), pickedIds.end());
    } else if (behavior.subtract) {
        for (uint32_t id : pickedIds) result.erase(id);
    } else if (behavior.invert) {
        for (uint32_t id : pickedIds) {
            if (!result.erase(id)) result.insert(id);
        }
    }
    return std::vector<uint32_t>(result.begin(), result.end());
}

Json BuildSetComponentsArgsJson(const std::vector<uint32_t>& currentSelected,
                                const std::vector<uint32_t>& pickedIds,
                                const std::string& meshId,
                                ClaySelectionMode mode,
                                const SelectionBehavior& behavior) {
    std::string op = "replace";
    std::vector<uint32_t> ids;
    if (behavior.invert) {
        op = "replace";
        ids = ApplyComponentOperation(currentSelected, pickedIds, behavior);
    } else if (behavior.add) {
        op = "add";
        ids = pickedIds;
        SortUniqueU32(ids);
    } else if (behavior.subtract) {
        op = "subtract";
        ids = pickedIds;
        SortUniqueU32(ids);
    } else {
        op = "replace";
        ids = pickedIds;
        SortUniqueU32(ids);
    }

    return Json::Object({
        {"meshId", meshId},
        {"componentType", ComponentTypeToken(mode)},
        {"consumerIds", UInt32ArrayToJson(ids)},
        {"operation", op},
    });
}

Json BuildSelectionSummaryJson(const SelectionSnapshotData& state, bool changed) {
    return Json::Object({
        {"mode", SelectionModeName(state.mode)},
        {"activeObjectId", state.activeObject.empty() ? Json::Null() : Json(state.activeObject)},
        {"objectIds", StringArrayToJson(state.selectedObjects)},
        {"faceCount", static_cast<int64_t>(state.selectedFaces.size())},
        {"edgeCount", static_cast<int64_t>(state.selectedEdges.size())},
        {"vertexCount", static_cast<int64_t>(state.selectedVertices.size())},
        {"changed", changed},
    });
}

bool ParseCompactIdArray(const Json& arr, std::vector<uint32_t>& outIds) {
    outIds.clear();
    if (!arr.IsArray()) return false;
    std::set<uint32_t> unique;
    for (const Json& entry : arr.AsArray()) {
        if (entry.IsNumber()) {
            const double d = entry.AsDouble();
            if (!std::isfinite(d) || std::floor(d) != d || d < 0.0 || d > 4294967295.0)
                return false;
            unique.insert(static_cast<uint32_t>(d));
        } else if (entry.IsString()) {
            const std::string& s = entry.AsString();
            const size_t dash = s.find('-');
            if (dash == std::string::npos || dash == 0 || dash + 1u >= s.size())
                return false;
            uint32_t lo = 0, hi = 0;
            if (!ParseU32Token(std::string_view(s).substr(0, dash), lo) ||
                !ParseU32Token(std::string_view(s).substr(dash + 1u), hi) ||
                hi < lo || (hi - lo) > 1000000u) {
                return false;
            }
            for (uint32_t id = lo; id <= hi; ++id) {
                unique.insert(id);
                if (id == hi) break;
            }
        } else {
            return false;
        }
    }
    outIds.assign(unique.begin(), unique.end());
    return true;
}

bool IsCurvePrim(const Curves& curves,
                 const std::string& primPath,
                 ClayCommandContext* ctx) {
    if (!curves || primPath.empty()) return false;
    auto data = curves.ReadBasisCurves(ctx, primPath.c_str());
    return data.Ok() && !data->points.empty();
}

bool PickCurveControlPointAt(const Scene& scene,
                             const Curves& curves,
                             const std::string& primPath,
                             const ClayViewportCamera& camera,
                             Vec2 localPos,
                             float maxRadiusPx,
                             uint32_t& outVertexId,
                             ClayCommandContext* ctx) {
    std::vector<Vec3> worldPts;
    if (!LoadCurveWorldPoints(scene, curves, primPath, worldPts, ctx))
        return false;

    const float maxDistSq = maxRadiusPx * maxRadiusPx;
    float bestDistSq = maxDistSq;
    bool found = false;
    uint32_t bestId = 0;

    for (size_t i = 0; i < worldPts.size(); ++i) {
        Vec2 sp;
        if (!ProjectWorldToLocalScreen(camera, worldPts[i], sp))
            continue;
        const float distSq = (sp - localPos).LengthSq();
        if (distSq <= bestDistSq) {
            bestDistSq = distSq;
            bestId = static_cast<uint32_t>(i);
            found = true;
        }
    }
    if (found) outVertexId = bestId;
    return found;
}

std::vector<uint32_t> PickCurveControlPointsInRect(const Scene& scene,
                                                   const Curves& curves,
                                                   const std::string& primPath,
                                                   const ClayViewportCamera& camera,
                                                   const ScreenRect& localRect,
                                                   ClayCommandContext* ctx) {
    std::vector<uint32_t> hits;
    std::vector<Vec3> worldPts;
    if (!LoadCurveWorldPoints(scene, curves, primPath, worldPts, ctx))
        return hits;

    for (size_t i = 0; i < worldPts.size(); ++i) {
        Vec2 sp;
        if (ProjectWorldToLocalScreen(camera, worldPts[i], sp) && localRect.Contains(sp.x, sp.y))
            hits.push_back(static_cast<uint32_t>(i));
    }
    return hits;
}

std::vector<uint32_t> PickCurveControlPointsInPolygon(const Scene& scene,
                                                      const Curves& curves,
                                                      const std::string& primPath,
                                                      const ClayViewportCamera& camera,
                                                      const std::vector<Vec2>& localPolygon,
                                                      ClayCommandContext* ctx) {
    std::vector<uint32_t> hits;
    if (localPolygon.size() < 3u) return hits;
    std::vector<Vec3> worldPts;
    if (!LoadCurveWorldPoints(scene, curves, primPath, worldPts, ctx))
        return hits;

    for (size_t i = 0; i < worldPts.size(); ++i) {
        Vec2 sp;
        if (ProjectWorldToLocalScreen(camera, worldPts[i], sp) && PointInPolygon2D(sp, localPolygon))
            hits.push_back(static_cast<uint32_t>(i));
    }
    return hits;
}

std::vector<uint32_t> PickCurveControlPointsInCircle(const Scene& scene,
                                                     const Curves& curves,
                                                     const std::string& primPath,
                                                     const ClayViewportCamera& camera,
                                                     Vec2 localCenter,
                                                     float radiusPx,
                                                     ClayCommandContext* ctx) {
    std::vector<uint32_t> hits;
    std::vector<Vec3> worldPts;
    if (!LoadCurveWorldPoints(scene, curves, primPath, worldPts, ctx))
        return hits;

    const float rSq = radiusPx * radiusPx;
    for (size_t i = 0; i < worldPts.size(); ++i) {
        Vec2 sp;
        if (ProjectWorldToLocalScreen(camera, worldPts[i], sp) &&
            (sp - localCenter).LengthSq() <= rSq) {
            hits.push_back(static_cast<uint32_t>(i));
        }
    }
    return hits;
}

} // namespace clay::selection_tools
