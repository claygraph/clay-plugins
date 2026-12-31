#include "m1/M1Common.h"
#include "m1/M1OverlayPreview.h"
#include "m1/M1ToolsRegistration.h"

#include <cmath>
#include <mutex>
#include <unordered_set>

namespace clay::mesh_modeling {

namespace {

struct ExtrudePlacementStore {
    std::mutex mutex;
    uint64_t nextId = 1u;
    std::unordered_map<std::string, ExtrudeFrontPlacementData> entries;
};

ExtrudePlacementStore& GetExtrudePlacementStore() {
    static ExtrudePlacementStore store;
    return store;
}

} // namespace

std::string StoreExtrudeFrontPlacement(ExtrudeFrontPlacementData data) {
    auto& store = GetExtrudePlacementStore();
    std::lock_guard<std::mutex> lock(store.mutex);
    const uint64_t id = store.nextId++;
    std::string ref = "clay.mesh_modeling.extrude_front." + std::to_string(id);
    store.entries[ref] = std::move(data);
    return ref;
}

bool ResolveExtrudeFrontPlacement(const std::string& ref, ExtrudeFrontPlacementData& outData) {
    if (ref.empty())
        return false;
    auto& store = GetExtrudePlacementStore();
    std::lock_guard<std::mutex> lock(store.mutex);
    const auto it = store.entries.find(ref);
    if (it == store.entries.end())
        return false;
    outData = it->second;
    return true;
}

namespace m1 {

// ---------------------------------------------------------------------------
// 3x3 Linear Solver & Jacobi Symmetric Eigensolver
// ---------------------------------------------------------------------------

bool Solve3x3(const Mat3d& A, Vec3d b, Vec3d& outX) noexcept {
    double aug[3][4] = {
        {A.m[0][0], A.m[0][1], A.m[0][2], b.x},
        {A.m[1][0], A.m[1][1], A.m[1][2], b.y},
        {A.m[2][0], A.m[2][1], A.m[2][2], b.z}
    };

    for (int col = 0; col < 3; ++col) {
        int pivot = col;
        double maxAbs = std::fabs(aug[col][col]);
        for (int row = col + 1; row < 3; ++row) {
            const double val = std::fabs(aug[row][col]);
            if (val > maxAbs) {
                maxAbs = val;
                pivot = row;
            }
        }
        if (maxAbs < 1e-14 || !std::isfinite(maxAbs))
            return false;
        if (pivot != col) {
            for (int k = col; k < 4; ++k)
                std::swap(aug[col][k], aug[pivot][k]);
        }
        const double diag = aug[col][col];
        for (int row = col + 1; row < 3; ++row) {
            const double factor = aug[row][col] / diag;
            aug[row][col] = 0.0;
            for (int k = col + 1; k < 4; ++k)
                aug[row][k] -= factor * aug[col][k];
        }
    }

    double x[3] = {0.0, 0.0, 0.0};
    for (int row = 2; row >= 0; --row) {
        double sum = aug[row][3];
        for (int col = row + 1; col < 3; ++col)
            sum -= aug[row][col] * x[col];
        if (std::fabs(aug[row][row]) < 1e-14)
            return false;
        x[row] = sum / aug[row][row];
        if (!std::isfinite(x[row]))
            return false;
    }
    outX = {x[0], x[1], x[2]};
    return true;
}

bool JacobiSymmetricEigen3x3(const Mat3d& A,
                             std::array<double, 3>& outEvals,
                             std::array<Vec3d, 3>& outEvecs) noexcept {
    double a[3][3] = {
        {A.m[0][0], 0.5 * (A.m[0][1] + A.m[1][0]), 0.5 * (A.m[0][2] + A.m[2][0])},
        {0.5 * (A.m[0][1] + A.m[1][0]), A.m[1][1], 0.5 * (A.m[1][2] + A.m[2][1])},
        {0.5 * (A.m[0][2] + A.m[2][0]), 0.5 * (A.m[1][2] + A.m[2][1]), A.m[2][2]}
    };
    double v[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        double maxOff = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > maxOff) { maxOff = std::fabs(a[0][2]); p = 0; q = 2; }
        if (std::fabs(a[1][2]) > maxOff) { maxOff = std::fabs(a[1][2]); p = 1; q = 2; }
        if (maxOff <= 1e-15)
            break;

        const double app = a[p][p];
        const double aqq = a[q][q];
        const double apq = a[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0)
            ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
            : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = a[q][p] = 0.0;

        for (int r = 0; r < 3; ++r) {
            if (r == p || r == q) continue;
            const double arp = a[r][p];
            const double arq = a[r][q];
            a[r][p] = a[p][r] = c * arp - s * arq;
            a[r][q] = a[q][r] = s * arp + c * arq;
        }
        for (int r = 0; r < 3; ++r) {
            const double vrp = v[r][p];
            const double vrq = v[r][q];
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }

    std::array<int, 3> order = {0, 1, 2};
    std::sort(order.begin(), order.end(), [&](int i, int j) {
        return a[i][i] < a[j][j];
    });
    for (int k = 0; k < 3; ++k) {
        const int idx = order[k];
        outEvals[k] = a[idx][idx];
        outEvecs[k] = Vec3d{v[0][idx], v[1][idx], v[2][idx]}.Normalized();
        if (!std::isfinite(outEvals[k]) || outEvecs[k].LengthSq() < 0.5)
            return false;
    }
    return true;
}

Quat BuildOrientationFromYNormal(Vec3 worldNormal, Vec3 hintX) noexcept {
    const Vec3 y = NormalizeOr(worldNormal, {0.0f, 1.0f, 0.0f});
    Vec3 x = hintX - y * hintX.Dot(y);
    if (x.LengthSq() < 1e-6f) {
        const Vec3 alt = (std::fabs(y.x) < 0.9f) ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 0.0f, 1.0f};
        x = alt - y * alt.Dot(y);
    }
    x = NormalizeOr(x, {1.0f, 0.0f, 0.0f});
    const Vec3 z = NormalizeOr(x.Cross(y), {0.0f, 0.0f, 1.0f});
    x = NormalizeOr(y.Cross(z), x);

    Mat4 basis = Mat4::Identity();
    basis.m[0] = x.x; basis.m[1] = x.y; basis.m[2] = x.z;
    basis.m[4] = y.x; basis.m[5] = y.y; basis.m[6] = y.z;
    basis.m[8] = z.x; basis.m[9] = z.y; basis.m[10] = z.z;
    return Quat::FromMat4(basis).Normalized();
}

// ---------------------------------------------------------------------------
// JSON Read Helpers over clay::ext::Json
// ---------------------------------------------------------------------------

bool ReadJsonUInt32Array(const Json& obj, std::string_view key, std::vector<uint32_t>& out) {
    out.clear();
    const Json* arr = obj.Get(key);
    if (!arr || !arr->IsArray()) return false;
    const auto& items = arr->AsArray();
    out.reserve(items.size());
    for (const auto& item : items) {
        if (!item.IsNumber()) return false;
        const double v = item.AsDouble();
        if (v < 0.0 || !std::isfinite(v)) return false;
        out.push_back(static_cast<uint32_t>(v));
    }
    return true;
}

bool ReadJsonFloatArray(const Json& obj, std::string_view key, std::vector<float>& out) {
    out.clear();
    const Json* arr = obj.Get(key);
    if (!arr || !arr->IsArray()) return false;
    const auto& items = arr->AsArray();
    out.reserve(items.size());
    for (const auto& item : items) {
        if (!item.IsNumber()) return false;
        out.push_back(static_cast<float>(item.AsDouble()));
    }
    return true;
}

bool ReadJsonVec3Array(const Json& obj, std::string_view key, std::vector<Vec3>& out) {
    out.clear();
    const Json* arr = obj.Get(key);
    if (!arr || !arr->IsArray()) return false;
    const auto& items = arr->AsArray();
    out.reserve(items.size());
    for (const auto& item : items) {
        if (!item.IsArray() || item.AsArray().size() < 3u)
            return false;
        const auto& c = item.AsArray();
        if (!c[0].IsNumber() || !c[1].IsNumber() || !c[2].IsNumber())
            return false;
        out.emplace_back(static_cast<float>(c[0].AsDouble()),
                         static_cast<float>(c[1].AsDouble()),
                         static_cast<float>(c[2].AsDouble()));
    }
    return true;
}

bool ReadJsonVec3(const Json& obj, std::string_view key, Vec3& out) {
    const Json* arr = obj.Get(key);
    if (!arr || !arr->IsArray() || arr->AsArray().size() < 3u)
        return false;
    const auto& c = arr->AsArray();
    if (!c[0].IsNumber() || !c[1].IsNumber() || !c[2].IsNumber())
        return false;
    out = {static_cast<float>(c[0].AsDouble()),
           static_cast<float>(c[1].AsDouble()),
           static_cast<float>(c[2].AsDouble())};
    return true;
}

std::string ExtractReadableError(const std::string& rawError) {
    if (!rawError.empty() && rawError.front() == '{') {
        Json parsed;
        if (Json::Parse(rawError, parsed) && parsed.IsObject()) {
            const std::string msg = parsed.String("message", {});
            if (!msg.empty())
                return msg;
        }
    }
    return rawError;
}

// ---------------------------------------------------------------------------
// ToolOption Helpers
// ---------------------------------------------------------------------------

clay::ext::ToolOptionValue MakeLabelOption(std::string id, std::string label) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeTextOption(std::string id, std::string text) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(text);
    o.kind = CLAY_TOOL_OPT_TEXT;
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeButtonOption(std::string id, std::string label, bool enabled, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.enabled = enabled;
    o.tooltip = std::move(tooltip);
    return o;
}

clay::ext::ToolOptionValue MakeToggleOption(std::string id, std::string label, bool value, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = value;
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags;
    return o;
}

clay::ext::ToolOptionValue MakeFloatSliderOption(std::string id, std::string label, float value, float minV, float maxV, float defaultV, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = minV;
    o.maxValue = maxV;
    o.defaultValue = defaultV;
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_USE_SLIDER;
    return o;
}

clay::ext::ToolOptionValue MakeFloatDragOption(std::string id, std::string label, float value, float minV, float maxV, float defaultV, float dragSpeed, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = minV;
    o.maxValue = maxV;
    o.defaultValue = defaultV;
    o.dragSpeed = dragSpeed;
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    return o;
}

clay::ext::ToolOptionValue MakeFloatDragMinOption(std::string id, std::string label, float value, float minV, float defaultV, float dragSpeed, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = minV;
    o.maxValue = minV + 1.0f;
    o.defaultValue = defaultV;
    o.dragSpeed = dragSpeed;
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    return o;
}

clay::ext::ToolOptionValue MakeFloatFieldOption(std::string id, std::string label, float value, float defaultV, float dragSpeed, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = value;
    o.minValue = 0.0f;
    o.maxValue = 1.0f;
    o.defaultValue = defaultV;
    o.dragSpeed = dragSpeed;
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                    CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN | CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    return o;
}

clay::ext::ToolOptionValue MakeIntDragOption(std::string id, std::string label, int32_t value, int32_t minV, int32_t maxV, int32_t defaultV, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = value;
    o.minValue = static_cast<float>(minV);
    o.maxValue = static_cast<float>(maxV);
    o.defaultValue = static_cast<float>(defaultV);
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    return o;
}

clay::ext::ToolOptionValue MakeEnumOption(std::string id, std::string label, std::string current, std::vector<std::string> choices, bool segmented, std::string tooltip, uint32_t flags) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    o.stringValue = std::move(current);
    o.enumOptions = std::move(choices);
    o.enabled = true;
    o.tooltip = std::move(tooltip);
    o.optionFlags = flags | (segmented ? CLAY_TOOL_OPT_FLAG_SEGMENTED : 0u);
    return o;
}

// ---------------------------------------------------------------------------
// Indexed Topology & Selection Helpers
// ---------------------------------------------------------------------------

IndexedTopology BuildIndexedTopology(const clay::ext::MeshIndexedSnapshot& snap) {
    IndexedTopology topo;
    const size_t nVerts = snap.positions.size();
    topo.positions = snap.positions;
    topo.denseVertexIds = snap.denseVertexIds;
    if (topo.denseVertexIds.size() < nVerts) {
        topo.denseVertexIds.resize(nVerts);
        for (size_t i = 0; i < nVerts; ++i)
            topo.denseVertexIds[i] = static_cast<uint32_t>(i);
    }
    topo.denseVertexById.reserve(nVerts);
    for (size_t i = 0; i < nVerts; ++i)
        topo.denseVertexById[topo.denseVertexIds[i]] = static_cast<int32_t>(i);

    const size_t nFaces = snap.faceVertexCounts.size();
    topo.denseFaceIds = snap.denseFaceIds;
    if (topo.denseFaceIds.size() < nFaces) {
        topo.denseFaceIds.resize(nFaces);
        for (size_t i = 0; i < nFaces; ++i)
            topo.denseFaceIds[i] = static_cast<uint32_t>(i);
    }
    topo.denseFaceById.reserve(nFaces);
    for (size_t i = 0; i < nFaces; ++i)
        topo.denseFaceById[topo.denseFaceIds[i]] = static_cast<int32_t>(i);

    topo.faceVertexCounts = snap.faceVertexCounts;
    topo.faceVertexIndices = snap.faceVertexIndices;
    topo.faceOffsets.resize(nFaces, 0u);
    topo.vertexNeighbors.resize(nVerts);
    topo.vertexFaces.resize(nVerts);
    topo.isBorderVertex.assign(nVerts, 0u);

    uint32_t cursor = 0u;
    for (size_t f = 0; f < nFaces; ++f) {
        topo.faceOffsets[f] = cursor;
        const uint32_t cnt = topo.faceVertexCounts[f];
        if (cursor + cnt > topo.faceVertexIndices.size()) break;
        for (uint32_t k = 0; k < cnt; ++k) {
            const uint32_t va = topo.faceVertexIndices[cursor + k];
            const uint32_t vb = topo.faceVertexIndices[cursor + ((k + 1u) % cnt)];
            if (va < nVerts)
                topo.vertexFaces[va].push_back(static_cast<int32_t>(f));
            if (va < nVerts && vb < nVerts && va != vb) {
                topo.edgeFaces[PackDenseEdgeKey(static_cast<int32_t>(va), static_cast<int32_t>(vb))]
                    .push_back(static_cast<int32_t>(f));
                topo.vertexNeighbors[va].push_back(static_cast<int32_t>(vb));
                topo.vertexNeighbors[vb].push_back(static_cast<int32_t>(va));
            }
        }
        cursor += cnt;
    }

    for (size_t v = 0; v < nVerts; ++v) {
        auto& nbrs = topo.vertexNeighbors[v];
        std::sort(nbrs.begin(), nbrs.end());
        nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
    }
    for (const auto& [ek, faces] : topo.edgeFaces) {
        if (faces.size() == 1u) {
            const auto [a, b] = UnpackDenseEdgeKey(ek);
            if (a >= 0 && static_cast<size_t>(a) < nVerts) topo.isBorderVertex[static_cast<size_t>(a)] = 1u;
            if (b >= 0 && static_cast<size_t>(b) < nVerts) topo.isBorderVertex[static_cast<size_t>(b)] = 1u;
        }
    }
    return topo;
}

std::vector<int32_t> CollectSelectedDenseVertices(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const IndexedTopology& topo,
    ClaySelectionMode mode) {
    clay::ext::Selection sel(host);
    if (!sel) return {};

    std::vector<int32_t> result;
    std::vector<uint8_t> seen(topo.positions.size(), 0u);
    auto addDense = [&](int32_t dv) {
        if (dv >= 0 && static_cast<size_t>(dv) < seen.size() && !seen[static_cast<size_t>(dv)]) {
            seen[static_cast<size_t>(dv)] = 1u;
            result.push_back(dv);
        }
    };

    if (mode == CLAY_SELECT_VERTEX) {
        const auto verts = sel.SelectedComponents(CLAY_SELECT_VERTEX, primPath.c_str());
        for (uint32_t vid : verts)
            addDense(topo.FindDenseVertex(vid));
        return result;
    }

    if (mode == CLAY_SELECT_FACE) {
        const auto faces = sel.SelectedComponents(CLAY_SELECT_FACE, primPath.c_str());
        for (uint32_t fid : faces) {
            const int32_t df = topo.FindDenseFace(fid);
            if (df < 0 || static_cast<size_t>(df) >= topo.faceVertexCounts.size()) continue;
            const uint32_t off = topo.faceOffsets[static_cast<size_t>(df)];
            const uint32_t cnt = topo.faceVertexCounts[static_cast<size_t>(df)];
            for (uint32_t k = 0; k < cnt && off + k < topo.faceVertexIndices.size(); ++k)
                addDense(static_cast<int32_t>(topo.faceVertexIndices[off + k]));
        }
        return result;
    }

    if (mode == CLAY_SELECT_EDGE) {
        const auto edges = sel.SelectedComponents(CLAY_SELECT_EDGE, primPath.c_str());
        if (edges.empty()) return result;
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return result;
        auto sessionRes = meshEdit.BeginEdit(
            primPath.c_str(), "InspectEdges",
            CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
        if (!sessionRes) return result;
        auto& session = sessionRes.Value();
        for (uint32_t eid : edges) {
            auto ev = session.GetEdgeVertices(eid);
            if (ev) {
                addDense(topo.FindDenseVertex(ev->a));
                addDense(topo.FindDenseVertex(ev->b));
            }
        }
        session.Cancel();
        return result;
    }

    return result;
}

std::vector<uint64_t> CollectSelectedDenseEdgeKeys(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const IndexedTopology& topo,
    ClaySelectionMode mode,
    std::vector<uint32_t>* outSelectedEdgeIds) {
    if (outSelectedEdgeIds) outSelectedEdgeIds->clear();
    clay::ext::Selection sel(host);
    if (!sel) return {};

    std::vector<uint64_t> keys;
    std::unordered_set<uint64_t> seen;

    if (mode == CLAY_SELECT_EDGE) {
        const auto edges = sel.SelectedComponents(CLAY_SELECT_EDGE, primPath.c_str());
        if (outSelectedEdgeIds) *outSelectedEdgeIds = edges;
        if (edges.empty()) return keys;
        clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) return keys;
        auto sessionRes = meshEdit.BeginEdit(
            primPath.c_str(), "InspectEdges",
            CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
        if (!sessionRes) return keys;
        auto& session = sessionRes.Value();
        for (uint32_t eid : edges) {
            auto ev = session.GetEdgeVertices(eid);
            if (ev) {
                const int32_t a = topo.FindDenseVertex(ev->a);
                const int32_t b = topo.FindDenseVertex(ev->b);
                if (a >= 0 && b >= 0 && a != b) {
                    const uint64_t ek = PackDenseEdgeKey(a, b);
                    if (seen.insert(ek).second)
                        keys.push_back(ek);
                }
            }
        }
        session.Cancel();
        return keys;
    }

    if (mode == CLAY_SELECT_FACE) {
        const auto faces = sel.SelectedComponents(CLAY_SELECT_FACE, primPath.c_str());
        for (uint32_t fid : faces) {
            const int32_t df = topo.FindDenseFace(fid);
            if (df < 0 || static_cast<size_t>(df) >= topo.faceVertexCounts.size()) continue;
            const uint32_t off = topo.faceOffsets[static_cast<size_t>(df)];
            const uint32_t cnt = topo.faceVertexCounts[static_cast<size_t>(df)];
            for (uint32_t k = 0; k < cnt && off + k < topo.faceVertexIndices.size(); ++k) {
                const int32_t a = static_cast<int32_t>(topo.faceVertexIndices[off + k]);
                const int32_t b = static_cast<int32_t>(topo.faceVertexIndices[off + ((k + 1u) % cnt)]);
                if (a != b) {
                    const uint64_t ek = PackDenseEdgeKey(a, b);
                    if (seen.insert(ek).second)
                        keys.push_back(ek);
                }
            }
        }
        return keys;
    }

    return keys;
}

std::vector<uint8_t> ReadVertexVisibility(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const std::vector<uint32_t>& vertexIds) {
    std::vector<uint8_t> visible(vertexIds.size(), 1u);
    if (vertexIds.empty()) return visible;
    clay::ext::MeshEdit meshEdit(host);
    if (!meshEdit) return visible;
    auto sessionRes = meshEdit.BeginEdit(
        primPath.c_str(), "InspectVisibility",
        CLAY_MESH_EDIT_INTENT_GENERIC, CLAY_MESH_RENDER_NONE);
    if (!sessionRes) return visible;
    auto visRes = sessionRes.Value().GetVertexVisibility(vertexIds);
    if (visRes && visRes->size() == vertexIds.size())
        visible = std::move(*visRes);
    sessionRes.Value().Cancel();
    return visible;
}

bool ExecuteHostCommandJson(const clay::ext::HostContext& host,
                            const char* commandId,
                            const std::string& argsJson,
                            std::string* outResultJson,
                            std::string* outError) {
    clay::ext::Commands cmds(host);
    if (!cmds || !commandId || !*commandId) {
        if (outError) *outError = "Host clay.commands unavailable.";
        return false;
    }
    auto res = cmds.Execute(nullptr, commandId, argsJson);
    if (!res) {
        if (outError) *outError = res.Message();
        return false;
    }
    if (outResultJson) *outResultJson = std::move(*res);
    return true;
}

bool AcceptActiveEditOperationIfNeeded(const clay::ext::HostContext& host) noexcept {
    const auto* api = host.QueryInterface<ClayToolsApi>(CLAY_IFACE_TOOLS, CLAY_ABI_VERSION);
    if (api && api->is_edit_operation_active && api->accept_edit_operation &&
        api->is_edit_operation_active(host.Owner()) != CLAY_FALSE) {
        return api->accept_edit_operation(host.Owner()) == CLAY_OK;
    }
    return true;
}

// ---------------------------------------------------------------------------
// SelectionGestureHelper over clay::ext::Selection
// ---------------------------------------------------------------------------

namespace {

uint32_t PickMaskForMode(ClaySelectionMode mode) noexcept {
    switch (mode) {
        case CLAY_SELECT_VERTEX: return CLAY_PICK_MASK_VERTICES;
        case CLAY_SELECT_EDGE:   return CLAY_PICK_MASK_EDGES;
        case CLAY_SELECT_FACE:   return CLAY_PICK_MASK_FACES;
        default:                 return CLAY_PICK_MASK_OBJECTS;
    }
}

ClaySelectionOp SelectionOpForMods(uint32_t mods) noexcept {
    const bool shift = (mods & CLAY_MOD_SHIFT) != 0u;
    const bool ctrl = (mods & CLAY_MOD_CTRL) != 0u;
    if (shift && ctrl) return CLAY_SEL_OP_TOGGLE;
    if (shift)         return CLAY_SEL_OP_ADD;
    if (ctrl)          return CLAY_SEL_OP_REMOVE;
    return CLAY_SEL_OP_REPLACE;
}

} // namespace

void SelectionGestureHelper::Reset(const clay::ext::HostContext& host) {
    if (boxSelecting_) {
        clay::ext::Selection sel(host);
        if (sel) sel.ClearSelectionPreview();
    }
    dragging_ = false;
    boxSelecting_ = false;
    viewportId_ = 0u;
}

bool SelectionGestureHelper::OnPointerDown(const clay::ext::HostContext&,
                                           const ClayToolPointerEvent& ev) {
    if (ev.button != CLAY_MOUSE_LEFT || (ev.modifiers & CLAY_MOD_ALT) != 0u)
        return false;
    dragging_ = true;
    boxSelecting_ = false;
    startScreen_ = Vec2(ev.screen_pos);
    curScreen_ = startScreen_;
    startViewport_ = Vec2(ev.viewport_pos);
    curViewport_ = startViewport_;
    viewportId_ = ev.camera.viewport_id;
    return true;
}

bool SelectionGestureHelper::OnPointerMove(const clay::ext::HostContext& host,
                                           const ClayToolPointerEvent& ev) {
    clay::ext::Selection sel(host);
    if (!sel) return false;

    const ClaySelectionMode mode = sel.Mode();
    const uint32_t mask = PickMaskForMode(mode);

    if (dragging_) {
        curScreen_ = Vec2(ev.screen_pos);
        curViewport_ = Vec2(ev.viewport_pos);
        if (!boxSelecting_ && (curViewport_ - startViewport_).LengthSq() >= 36.0f)
            boxSelecting_ = true;

        if (boxSelecting_ && mode != CLAY_SELECT_OBJECT) {
            const std::string active = sel.ActiveObject();
            if (!active.empty()) {
                const auto hits = sel.PickMarquee(ev.camera, startScreen_, curScreen_, mask);
                std::vector<uint32_t> ids;
                ids.reserve(hits.size());
                for (const auto& h : hits) {
                    if (h.hit && h.kind == mode && h.primPath == active &&
                        h.elementId != CLAY_INVALID_INDEX) {
                        ids.push_back(h.elementId);
                    }
                }
                sel.SetSelectionPreview(mode, ids, active.c_str());
            }
        }
        return boxSelecting_;
    }

    if (mode != CLAY_SELECT_OBJECT) {
        const std::string active = sel.ActiveObject();
        clay::ext::SelectionPickHit hit;
        if (!active.empty() &&
            sel.PickPoint(ev.camera, ev.screen_pos.x, ev.screen_pos.y, mask, hit) &&
            hit.hit && hit.kind == mode && hit.primPath == active &&
            hit.elementId != CLAY_INVALID_INDEX) {
            sel.SetHoverComponent(mode, hit.elementId, active.c_str());
        } else {
            sel.ClearHover();
        }
    }
    return false;
}

bool SelectionGestureHelper::OnPointerUp(const clay::ext::HostContext& host,
                                         const ClayToolPointerEvent& ev) {
    if (!dragging_ || ev.button != CLAY_MOUSE_LEFT)
        return false;

    curScreen_ = Vec2(ev.screen_pos);
    curViewport_ = Vec2(ev.viewport_pos);
    const bool wasBox = boxSelecting_;
    dragging_ = false;
    boxSelecting_ = false;

    clay::ext::Selection sel(host);
    if (!sel) return true;

    sel.ClearSelectionPreview();
    const ClaySelectionMode mode = sel.Mode();
    const uint32_t mask = PickMaskForMode(mode);
    const ClaySelectionOp op = SelectionOpForMods(ev.modifiers);
    auto beforeSnap = sel.CaptureSnapshot();

    if (wasBox) {
        const auto hits = sel.PickMarquee(ev.camera, startScreen_, curScreen_, mask);
        if (mode == CLAY_SELECT_OBJECT) {
            std::vector<std::string> paths;
            std::vector<const char*> cpaths;
            for (const auto& h : hits) {
                if (h.hit && !h.primPath.empty())
                    paths.push_back(h.primPath);
            }
            for (const auto& p : paths) cpaths.push_back(p.c_str());
            sel.SetSelectedObjects(cpaths, op, paths.empty() ? nullptr : paths.back().c_str());
        } else {
            const std::string active = sel.ActiveObject();
            if (!active.empty()) {
                std::vector<uint32_t> ids;
                ids.reserve(hits.size());
                for (const auto& h : hits) {
                    if (h.hit && h.kind == mode && h.primPath == active &&
                        h.elementId != CLAY_INVALID_INDEX) {
                        ids.push_back(h.elementId);
                    }
                }
                sel.SetSelectedComponents(mode, ids, op, active.c_str());
            }
        }
        sel.CommitSelectionChange(beforeSnap, "Box Select");
        return true;
    }

    clay::ext::SelectionPickHit hit;
    const bool picked = sel.PickPoint(ev.camera, ev.screen_pos.x, ev.screen_pos.y, mask, hit) && hit.hit;
    if (mode == CLAY_SELECT_OBJECT) {
        if (picked && !hit.primPath.empty()) {
            const char* p = hit.primPath.c_str();
            sel.SetSelectedObjects(std::span<const char* const>(&p, 1u), op, p);
        } else if (op == CLAY_SEL_OP_REPLACE) {
            sel.SetSelectedObjects({}, CLAY_SEL_OP_REPLACE, nullptr);
        }
    } else {
        const std::string active = sel.ActiveObject();
        if (!active.empty()) {
            if (picked && hit.kind == mode && hit.primPath == active &&
                hit.elementId != CLAY_INVALID_INDEX) {
                const uint32_t id = hit.elementId;
                sel.SetSelectedComponents(mode, std::span<const uint32_t>(&id, 1u), op, active.c_str());
            } else if (op == CLAY_SEL_OP_REPLACE) {
                sel.SetSelectedComponents(mode, {}, CLAY_SEL_OP_REPLACE, active.c_str());
            }
        }
    }
    sel.CommitSelectionChange(beforeSnap, "Select");
    return true;
}

void SelectionGestureHelper::DrawOverlay(const ClayViewportCamera& camera,
                                         const clay::ext::OverlayDrawer& drawer) const {
    if (!boxSelecting_ || !drawer.Valid() || camera.viewport_id != viewportId_)
        return;

    const float x0 = (std::min)(startViewport_.x, curViewport_.x);
    const float y0 = (std::min)(startViewport_.y, curViewport_.y);
    const float x1 = (std::max)(startViewport_.x, curViewport_.x);
    const float y1 = (std::max)(startViewport_.y, curViewport_.y);

    const std::array<ClayVec2, 4> poly = {
        ClayVec2{x0, y0}, ClayVec2{x1, y0}, ClayVec2{x1, y1}, ClayVec2{x0, y1}
    };
    drawer.PolygonFilled2D(kSelectionBoxChannel, poly, ColorRgba8(100, 175, 255, 45), "selection_box");

    const Color4 border = ColorRgba8(130, 200, 255, 220);
    drawer.Line(kSelectionBoxChannel, Vec3{x0, y0, 0.0f}, Vec3{x1, y0, 0.0f}, border, 1.5f, "selection_box");
    drawer.Line(kSelectionBoxChannel, Vec3{x1, y0, 0.0f}, Vec3{x1, y1, 0.0f}, border, 1.5f, "selection_box");
    drawer.Line(kSelectionBoxChannel, Vec3{x1, y1, 0.0f}, Vec3{x0, y1, 0.0f}, border, 1.5f, "selection_box");
    drawer.Line(kSelectionBoxChannel, Vec3{x0, y1, 0.0f}, Vec3{x0, y0, 0.0f}, border, 1.5f, "selection_box");
}

} // namespace m1
} // namespace clay::mesh_modeling
