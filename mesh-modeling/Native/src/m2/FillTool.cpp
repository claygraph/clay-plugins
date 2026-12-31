#include "M2Common.h"
#include "m1/M1Common.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::mesh_modeling::m2 {
namespace {

enum class FillMode {
    Patch,
    Grid
};

int PositiveModulo(int value, int modulus) noexcept {
    if (modulus <= 0) return 0;
    const int r = value % modulus;
    return r < 0 ? r + modulus : r;
}

size_t CircularDistance(size_t begin, size_t end, size_t count) noexcept {
    return end >= begin ? (end - begin) : (count - begin + end);
}

double NormalizedDifference(double a, double b) noexcept {
    const double denom = std::max(1.0e-6, (std::abs(a) + std::abs(b)) * 0.5);
    return std::abs(a - b) / denom;
}

std::optional<std::pair<uint32_t, uint32_t>> CollapsedQuadOppositeEdgeDense(
    const M2MeshSnapshot& mesh,
    uint32_t denseFace,
    uint32_t ea,
    uint32_t eb) noexcept {
    if (denseFace >= mesh.FaceCount()) return std::nullopt;
    const auto& ring = mesh.faces[denseFace];
    if (ring.size() != 4u) return std::nullopt;
    const uint64_t targetKey = PackEdgeKey(ea, eb);
    for (size_t i = 0; i < 4u; ++i) {
        const uint32_t a = ring[i];
        const uint32_t b = ring[(i + 1u) % 4u];
        if (PackEdgeKey(a, b) != targetKey) continue;
        const uint32_t c = ring[(i + 2u) % 4u];
        const uint32_t d = ring[(i + 3u) % 4u];
        const Vec3 pa = mesh.localPositions[a];
        const Vec3 pb = mesh.localPositions[b];
        const Vec3 pc = mesh.localPositions[c];
        const Vec3 pd = mesh.localPositions[d];
        const float edgeLenSq = DistanceSq(pa, pb);
        const float tolSq = edgeLenSq * 1e-10f;
        if (edgeLenSq > 0.0f &&
            DistanceSq(pa, pd) <= tolSq &&
            DistanceSq(pb, pc) <= tolSq) {
            return std::make_pair(c, d);
        }
    }
    return std::nullopt;
}

std::optional<std::pair<uint32_t, uint32_t>> ResolveFillBoundaryEdgeDense(
    const M2MeshSnapshot& mesh,
    uint32_t a,
    uint32_t b) noexcept {
    const auto adj = mesh.FacesOfEdgeDense(a, b);
    if (adj.size() == 1u) return std::make_pair(a, b);
    if (adj.size() != 2u) return std::nullopt;
    for (uint32_t f : adj) {
        const auto opp = CollapsedQuadOppositeEdgeDense(mesh, f, a, b);
        if (opp && mesh.FacesOfEdgeDense(opp->first, opp->second).size() == 1u)
            return opp;
    }
    return std::nullopt;
}

bool TraceBoundaryLoopFromSeed(const M2MeshSnapshot& mesh,
                               uint32_t seedA,
                               uint32_t seedB,
                               std::vector<uint32_t>& outLoop,
                               std::string& outError) {
    outLoop.clear();
    const auto adj = mesh.FacesOfEdgeDense(seedA, seedB);
    if (adj.size() != 1u) {
        outError = "Selected edge is not a boundary edge.";
        return false;
    }

    const auto& faceRing = mesh.faces[adj[0]];
    uint32_t dirStart = seedA;
    uint32_t dirNext = seedB;
    for (size_t i = 0; i < faceRing.size(); ++i) {
        const uint32_t u = faceRing[i];
        const uint32_t v = faceRing[(i + 1u) % faceRing.size()];
        if (u == seedA && v == seedB) {
            dirStart = seedB;
            dirNext = seedA;
            break;
        }
        if (u == seedB && v == seedA) {
            dirStart = seedA;
            dirNext = seedB;
            break;
        }
    }

    std::unordered_map<uint32_t, std::vector<uint32_t>> nextBoundaryVerts;
    for (const auto& [eKey, faces] : mesh.edgeFaces) {
        if (faces.size() != 1u) continue;
        const auto [u, v] = UnpackEdgeKey(eKey);
        const auto& ring = mesh.faces[faces[0]];
        for (size_t i = 0; i < ring.size(); ++i) {
            const uint32_t r0 = ring[i];
            const uint32_t r1 = ring[(i + 1u) % ring.size()];
            if (r0 == u && r1 == v) {
                nextBoundaryVerts[v].push_back(u);
                break;
            }
            if (r0 == v && r1 == u) {
                nextBoundaryVerts[u].push_back(v);
                break;
            }
        }
    }

    std::unordered_set<uint32_t> visited;
    outLoop.push_back(dirStart);
    visited.insert(dirStart);

    uint32_t prev = dirStart;
    uint32_t curr = dirNext;
    constexpr size_t kMaxLoop = 100000u;
    for (size_t step = 0; step < kMaxLoop; ++step) {
        if (curr == dirStart) {
            if (outLoop.size() < 3u) {
                outError = "Boundary loop has fewer than 3 vertices.";
                outLoop.clear();
                return false;
            }
            return true;
        }
        if (!visited.insert(curr).second) {
            outError = "Boundary loop is non-manifold or self-intersecting.";
            outLoop.clear();
            return false;
        }
        outLoop.push_back(curr);

        const auto it = nextBoundaryVerts.find(curr);
        if (it == nextBoundaryVerts.end() || it->second.empty()) {
            outError = "Boundary is not a closed loop.";
            outLoop.clear();
            return false;
        }
        uint32_t chosen = kInvalidId;
        for (uint32_t cand : it->second) {
            if (cand != prev) {
                chosen = cand;
                break;
            }
        }
        if (chosen == kInvalidId) {
            outError = "Boundary is not a closed loop.";
            outLoop.clear();
            return false;
        }
        prev = curr;
        curr = chosen;
    }

    outError = "Boundary loop traversal exceeded limit.";
    outLoop.clear();
    return false;
}

bool SameLoopDense(const std::vector<uint32_t>& a, const std::vector<uint32_t>& b) noexcept {
    if (a.size() != b.size()) return false;
    if (a.empty()) return true;
    const size_t n = b.size();
    for (size_t start = 0; start < n; ++start) {
        bool fwd = true, rev = true;
        for (size_t i = 0; i < n; ++i) {
            if (a[i] != b[(start + i) % n]) fwd = false;
            if (a[i] != b[(start + n - i) % n]) rev = false;
            if (!fwd && !rev) break;
        }
        if (fwd || rev) return true;
    }
    return false;
}

struct SelectedBoundaryRun {
    size_t startEdge = 0u;
    size_t edgeCount = 0u;
    std::vector<uint32_t> vertices;
};

std::vector<SelectedBoundaryRun> BuildBoundaryRuns(
    const std::vector<uint32_t>& loop,
    const std::unordered_set<uint64_t>& selectedEdgeKeys) {
    std::vector<SelectedBoundaryRun> runs;
    const size_t n = loop.size();
    if (n < 3u || selectedEdgeKeys.empty()) return runs;

    std::vector<uint8_t> sel(n, 0u);
    bool any = false, all = true;
    for (size_t i = 0; i < n; ++i) {
        sel[i] = selectedEdgeKeys.contains(PackEdgeKey(loop[i], loop[(i + 1u) % n])) ? 1u : 0u;
        any = any || (sel[i] != 0u);
        all = all && (sel[i] != 0u);
    }
    if (!any || all) return runs;

    size_t scanStart = 0u;
    while (scanStart < n && sel[scanStart] != 0u) ++scanStart;
    scanStart = (scanStart + 1u) % n;

    for (size_t scanned = 0u; scanned < n;) {
        const size_t eIdx = (scanStart + scanned) % n;
        if (sel[eIdx] == 0u) {
            ++scanned;
            continue;
        }
        size_t cnt = 0u;
        while (cnt < n && sel[(eIdx + cnt) % n] != 0u) ++cnt;
        SelectedBoundaryRun run;
        run.startEdge = eIdx;
        run.edgeCount = cnt;
        run.vertices.reserve(cnt + 1u);
        for (size_t i = 0u; i <= cnt; ++i)
            run.vertices.push_back(loop[(eIdx + i) % n]);
        runs.push_back(std::move(run));
        scanned += cnt;
    }
    return runs;
}

struct GridLayout {
    std::vector<uint32_t> boundary;
    std::vector<uint32_t> top;
    std::vector<uint32_t> right;
    std::vector<uint32_t> bottom;
    std::vector<uint32_t> left;
    int widthQuads = 0;
    int heightQuads = 0;
};

struct GridDetection {
    bool valid = false;
    int span = 0;
    int offset = 0;
    int spanMin = 1;
    int spanMax = 1;
    int offsetMin = 0;
    int offsetMax = 0;
    int widthQuads = 0;
    int heightQuads = 0;
    bool selectedOppositeChains = false;
};

double ChainLength(const M2MeshSnapshot& mesh, const std::vector<uint32_t>& loop,
                   size_t start, size_t edgeCount) noexcept {
    double len = 0.0;
    const size_t n = loop.size();
    for (size_t i = 0; i < edgeCount; ++i) {
        const Vec3 a = mesh.localPositions[loop[(start + i) % n]];
        const Vec3 b = mesh.localPositions[loop[(start + i + 1u) % n]];
        len += Distance(a, b);
    }
    return len;
}

double ClosedGridLayoutScore(const M2MeshSnapshot& mesh,
                             const std::vector<uint32_t>& loop,
                             int widthQuads,
                             int offset) noexcept {
    const size_t n = loop.size();
    const int halfN = static_cast<int>(n / 2u);
    const int heightQuads = halfN - widthQuads;
    if (widthQuads < 1 || heightQuads < 1)
        return std::numeric_limits<double>::infinity();

    const size_t aIdx = static_cast<size_t>(PositiveModulo(offset, static_cast<int>(n)));
    const size_t bIdx = (aIdx + static_cast<size_t>(widthQuads)) % n;
    const size_t cIdx = (aIdx + static_cast<size_t>(halfN)) % n;
    const size_t dIdx = (aIdx + static_cast<size_t>(halfN + widthQuads)) % n;

    const double topLen = ChainLength(mesh, loop, aIdx, static_cast<size_t>(widthQuads));
    const double rightLen = ChainLength(mesh, loop, bIdx, static_cast<size_t>(heightQuads));
    const double bottomLen = ChainLength(mesh, loop, cIdx, static_cast<size_t>(widthQuads));
    const double leftLen = ChainLength(mesh, loop, dIdx, static_cast<size_t>(heightQuads));

    const Vec3 pa = mesh.localPositions[loop[aIdx]];
    const Vec3 pb = mesh.localPositions[loop[bIdx]];
    const Vec3 pc = mesh.localPositions[loop[cIdx]];
    const Vec3 pd = mesh.localPositions[loop[dIdx]];

    const double avgW = (topLen + bottomLen) * 0.5;
    const double avgH = (rightLen + leftLen) * 0.5;
    const double oppLenScore = NormalizedDifference(topLen, bottomLen) +
                               NormalizedDifference(rightLen, leftLen);
    const double aspectQuads = static_cast<double>(widthQuads) / static_cast<double>(heightQuads);
    const double aspectLen = avgH > 1e-6 ? (avgW / avgH) : aspectQuads;
    const double aspectScore = aspectLen > 1e-6 ? std::abs(std::log(aspectQuads / aspectLen)) : 0.0;
    const double diagScore = NormalizedDifference(Distance(pa, pc), Distance(pb, pd));

    auto normDot = [](Vec3 u, Vec3 v) noexcept -> double {
        const float lu = u.Length(), lv = v.Length();
        if (lu <= 1e-8f || lv <= 1e-8f) return 1.0;
        return static_cast<double>(std::fabs(u.Dot(v) / (lu * lv)));
    };
    const double orthoScore = (
        normDot(pb - pa, pd - pa) +
        normDot(pa - pb, pc - pb) +
        normDot(pb - pc, pd - pc) +
        normDot(pc - pd, pa - pd)) * 0.25;

    auto turnAt = [&](size_t idx) noexcept -> double {
        const Vec3 pPrev = mesh.localPositions[loop[(idx + n - 1u) % n]];
        const Vec3 pCurr = mesh.localPositions[loop[idx]];
        const Vec3 pNext = mesh.localPositions[loop[(idx + 1u) % n]];
        return normDot(pPrev - pCurr, pNext - pCurr);
    };
    const double turnScore = (turnAt(aIdx) + turnAt(bIdx) + turnAt(cIdx) + turnAt(dIdx)) * 0.25;
    const double offsetTieBreak = static_cast<double>(PositiveModulo(offset, static_cast<int>(n))) * 1e-4;
    const double spanTieBreak = -static_cast<double>(widthQuads) * 1e-3;

    return oppLenScore * 3.0 +
           aspectScore * 2.0 +
           diagScore +
           orthoScore * 2.0 +
           turnScore * 2.0 +
           offsetTieBreak +
           spanTieBreak;
}

bool DetectClosedGrid(const M2MeshSnapshot& mesh,
                      const std::vector<uint32_t>& loop,
                      int requestedSpan,
                      int requestedOffset,
                      bool hasExplicitOffset,
                      GridDetection& out,
                      std::string& outError) {
    out = {};
    const size_t n = loop.size();
    if (n < 4u) {
        outError = "Grid fill requires at least four boundary vertices.";
        return false;
    }
    if ((n % 2u) != 0u) {
        outError = "Grid fill requires an even boundary vertex count.";
        return false;
    }
    const int halfN = static_cast<int>(n / 2u);
    const int spanMin = 1;
    const int spanMax = halfN - 1;
    const int clampedSpan = requestedSpan > 0 ? std::clamp(requestedSpan, spanMin, spanMax) : 0;

    const int firstSpan = clampedSpan > 0 ? clampedSpan : spanMin;
    const int lastSpan = clampedSpan > 0 ? clampedSpan : spanMax;
    const int firstOff = hasExplicitOffset ? PositiveModulo(requestedOffset, static_cast<int>(n)) : 0;
    const int lastOff = hasExplicitOffset ? firstOff : static_cast<int>(n) - 1;

    double bestScore = std::numeric_limits<double>::infinity();
    for (int s = firstSpan; s <= lastSpan; ++s) {
        for (int off = firstOff; off <= lastOff; ++off) {
            const double score = ClosedGridLayoutScore(mesh, loop, s, off);
            if (score < bestScore) {
                bestScore = score;
                out.valid = true;
                out.span = s;
                out.offset = off;
                out.spanMin = spanMin;
                out.spanMax = spanMax;
                out.offsetMin = 0;
                out.offsetMax = static_cast<int>(n) - 1;
                out.widthQuads = s;
                out.heightQuads = halfN - s;
                out.selectedOppositeChains = false;
            }
        }
    }
    if (!out.valid) {
        outError = "Could not detect valid grid fill layout.";
        return false;
    }
    return true;
}

bool BuildClosedGridLayout(const std::vector<uint32_t>& loop,
                           int span,
                           int offset,
                           GridLayout& outLayout) {
    const size_t n = loop.size();
    const int halfN = static_cast<int>(n / 2u);
    const int w = span;
    const int h = halfN - w;
    if (w < 1 || h < 1) return false;

    outLayout = {};
    outLayout.widthQuads = w;
    outLayout.heightQuads = h;
    outLayout.boundary.resize(n);
    const int start = PositiveModulo(offset, static_cast<int>(n));
    for (size_t i = 0; i < n; ++i)
        outLayout.boundary[i] = loop[(static_cast<size_t>(start) + i) % n];

    for (int i = 0; i <= w; ++i) outLayout.top.push_back(outLayout.boundary[static_cast<size_t>(i)]);
    for (int i = 0; i <= h; ++i) outLayout.right.push_back(outLayout.boundary[static_cast<size_t>(w + i)]);
    for (int i = 0; i <= w; ++i) outLayout.bottom.push_back(outLayout.boundary[static_cast<size_t>(w + h + i)]);
    for (int i = 0; i <= h; ++i) outLayout.left.push_back(outLayout.boundary[(static_cast<size_t>(2 * w + h + i)) % n]);
    return true;
}

struct FillPreview {
    bool ready = false;
    std::string statusMessage;
    std::vector<std::pair<uint32_t, uint32_t>> denseEdges;
    size_t boundaryVertexCount = 0u;
    int gridWidthQuads = 0;
    int gridHeightQuads = 0;
    int resolvedSpan = 0;
    int resolvedOffset = 0;
    int spanMin = 0;
    int spanMax = 256;
    int offsetMin = -256;
    int offsetMax = 256;
    bool hasHoleRange = false;
    bool selectedOppositeChains = false;

    std::vector<Vec3> previewTriVertices;
    std::vector<std::pair<Vec3, Vec3>> previewWireSegments;
};

struct FillToolState {
    bool active = false;
    FillMode mode = FillMode::Patch;
    int32_t patchRelaxIterations = 0;
    int32_t gridSpan = 0;
    int32_t gridOffset = 0;
    bool gridSpanUserSet = false;
    bool gridOffsetUserSet = false;
    bool gridFollowContour = true;

    std::string activeMeshPath;
    M2MeshSnapshot mesh;
    std::vector<uint32_t> lastSelectedEdgeIds;
    uint64_t lastTopoRev = 0u;
    uint64_t lastPosRev = 0u;

    FillPreview preview;
    std::string lastCommitStatus;
    m1::SelectionGestureHelper selectionHelper;

    void ResetPreviewRanges() {
        preview = {};
        preview.spanMin = 0;
        preview.spanMax = 256;
        preview.offsetMin = -256;
        preview.offsetMax = 256;
        preview.hasHoleRange = false;
    }

    std::string DefaultPromptStatus() const {
        return mode == FillMode::Grid
            ? "Grid requires 1 selected boundary edge or 2 opposite boundary chains."
            : "Patch requires 1 selected boundary edge.";
    }

    void BuildPatchPreviewMesh(const std::vector<uint32_t>& loop) {
        std::vector<Vec3> worldPts;
        worldPts.reserve(loop.size());
        for (uint32_t v : loop) worldPts.push_back(mesh.worldPositions[v]);

        if (patchRelaxIterations > 0 && worldPts.size() >= 4u) {
            Vec3 center{};
            for (const Vec3& p : worldPts) center += p;
            center *= (1.0f / static_cast<float>(worldPts.size()));
            for (size_t i = 0; i < worldPts.size(); ++i) {
                const Vec3 a = worldPts[i];
                const Vec3 b = worldPts[(i + 1u) % worldPts.size()];
                preview.previewTriVertices.push_back(a);
                preview.previewTriVertices.push_back(b);
                preview.previewTriVertices.push_back(center);
                preview.previewWireSegments.emplace_back(a, b);
                preview.previewWireSegments.emplace_back(a, center);
            }
            return;
        }

        std::vector<std::array<uint32_t, 3>> tris;
        if (TriangulatePolygon3D(worldPts, tris)) {
            for (const auto& t : tris) {
                preview.previewTriVertices.push_back(worldPts[t[0]]);
                preview.previewTriVertices.push_back(worldPts[t[1]]);
                preview.previewTriVertices.push_back(worldPts[t[2]]);
            }
        }
        for (size_t i = 0; i < worldPts.size(); ++i) {
            preview.previewWireSegments.emplace_back(worldPts[i], worldPts[(i + 1u) % worldPts.size()]);
        }
    }

    void BuildGridPreviewMesh(const GridLayout& layout) {
        const int w = layout.widthQuads;
        const int h = layout.heightQuads;
        if (w < 1 || h < 1) return;

        auto idx = [w](int x, int y) -> size_t {
            return static_cast<size_t>(y) * static_cast<size_t>(w + 1) + static_cast<size_t>(x);
        };
        std::vector<Vec3> grid(static_cast<size_t>(w + 1) * static_cast<size_t>(h + 1));

        for (int x = 0; x <= w; ++x) {
            grid[idx(x, 0)] = mesh.worldPositions[layout.top[static_cast<size_t>(x)]];
            grid[idx(w - x, h)] = mesh.worldPositions[layout.bottom[static_cast<size_t>(x)]];
        }
        for (int y = 0; y <= h; ++y) {
            grid[idx(w, y)] = mesh.worldPositions[layout.right[static_cast<size_t>(y)]];
            grid[idx(0, h - y)] = mesh.worldPositions[layout.left[static_cast<size_t>(y)]];
        }

        const Vec3 c00 = grid[idx(0, 0)];
        const Vec3 c10 = grid[idx(w, 0)];
        const Vec3 c11 = grid[idx(w, h)];
        const Vec3 c01 = grid[idx(0, h)];

        for (int y = 1; y < h; ++y) {
            const float v = static_cast<float>(y) / static_cast<float>(h);
            for (int x = 1; x < w; ++x) {
                const float u = static_cast<float>(x) / static_cast<float>(w);
                const Vec3 bilinear = Lerp(Lerp(c00, c10, u), Lerp(c01, c11, u), v);
                if (!gridFollowContour) {
                    grid[idx(x, y)] = bilinear;
                } else {
                    const Vec3 top = grid[idx(x, 0)];
                    const Vec3 bottom = grid[idx(x, h)];
                    const Vec3 left = grid[idx(0, y)];
                    const Vec3 right = grid[idx(w, y)];
                    grid[idx(x, y)] = top * (1.0f - v) + bottom * v + left * (1.0f - u) + right * u - bilinear;
                }
            }
        }

        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const Vec3 p00 = grid[idx(x, y)];
                const Vec3 p10 = grid[idx(x + 1, y)];
                const Vec3 p11 = grid[idx(x + 1, y + 1)];
                const Vec3 p01 = grid[idx(x, y + 1)];
                preview.previewTriVertices.push_back(p00);
                preview.previewTriVertices.push_back(p10);
                preview.previewTriVertices.push_back(p11);
                preview.previewTriVertices.push_back(p00);
                preview.previewTriVertices.push_back(p11);
                preview.previewTriVertices.push_back(p01);

                preview.previewWireSegments.emplace_back(p00, p10);
                preview.previewWireSegments.emplace_back(p10, p11);
                preview.previewWireSegments.emplace_back(p11, p01);
                preview.previewWireSegments.emplace_back(p01, p00);
            }
        }
    }

    void RefreshPreview(bool forceRebuild = false) {
        const auto& host = GetM2Host();
        const std::string path = ResolveActiveMeshPrimPath(host);
        if (path.empty()) {
            activeMeshPath.clear();
            mesh = {};
            lastSelectedEdgeIds.clear();
            ResetPreviewRanges();
            preview.statusMessage = lastCommitStatus.empty() ? DefaultPromptStatus() : lastCommitStatus;
            return;
        }

        clay::ext::Selection sel(host);
        const std::vector<uint32_t> selectedEdges = sel
            ? sel.SelectedComponents(CLAY_SELECT_EDGE, path.c_str())
            : std::vector<uint32_t>{};

        M2MeshSnapshot next;
        if (!LoadMeshSnapshot(host, path, next, false, true, false)) {
            ResetPreviewRanges();
            preview.statusMessage = DefaultPromptStatus();
            return;
        }

        const bool selectionChanged = (path != activeMeshPath) || (selectedEdges != lastSelectedEdgeIds);
        const bool meshChanged = (next.topologyRevision != lastTopoRev) || (next.positionRevision != lastPosRev);
        if (!forceRebuild && !selectionChanged && !meshChanged)
            return;

        if (selectionChanged) {
            lastCommitStatus.clear();
            if (selectedEdges != lastSelectedEdgeIds) {
                if (gridSpan == 0) gridSpanUserSet = false;
                if (gridOffset == 0) gridOffsetUserSet = false;
            }
        }

        activeMeshPath = path;
        mesh = std::move(next);
        lastSelectedEdgeIds = selectedEdges;
        lastTopoRev = mesh.topologyRevision;
        lastPosRev = mesh.positionRevision;
        ResetPreviewRanges();

        if (selectedEdges.empty()) {
            preview.statusMessage = lastCommitStatus.empty() ? DefaultPromptStatus() : lastCommitStatus;
            return;
        }

        const auto stablePairs = ResolveSelectedEdgeVertexPairs(host, path, selectedEdges);
        std::vector<std::pair<uint32_t, uint32_t>> denseBoundaryEdges;
        for (const auto& [svA, svB] : stablePairs) {
            const auto da = mesh.FindDenseVertex(svA);
            const auto db = mesh.FindDenseVertex(svB);
            if (!da || !db) continue;
            if (mesh.IsEdgeLockedDense(*da, *db)) {
                if (mode == FillMode::Grid) {
                    preview.statusMessage = "Grid fill selected edge is locked.";
                    return;
                }
                continue;
            }
            if (const auto bEdge = ResolveFillBoundaryEdgeDense(mesh, *da, *db)) {
                denseBoundaryEdges.push_back(*bEdge);
            }
        }

        if (denseBoundaryEdges.empty()) {
            preview.statusMessage = lastCommitStatus.empty() ? DefaultPromptStatus() : lastCommitStatus;
            return;
        }

        if (mode == FillMode::Patch) {
            if (denseBoundaryEdges.size() != 1u) {
                preview.statusMessage = "Patch requires 1 selected boundary edge.";
                return;
            }
            std::vector<uint32_t> loop;
            std::string err;
            if (!TraceBoundaryLoopFromSeed(mesh, denseBoundaryEdges[0].first, denseBoundaryEdges[0].second, loop, err)) {
                preview.statusMessage = err.empty() ? "Patch requires 1 selected boundary edge." : err;
                return;
            }
            preview.ready = true;
            preview.denseEdges = {denseBoundaryEdges[0]};
            preview.boundaryVertexCount = loop.size();
            BuildPatchPreviewMesh(loop);
            std::ostringstream oss;
            oss << "Patch preview ready (" << loop.size() << " boundary vertices).";
            preview.statusMessage = oss.str();
            return;
        }

        std::vector<uint32_t> loop;
        std::unordered_set<uint64_t> selKeys;
        for (const auto& [da, db] : denseBoundaryEdges) {
            std::vector<uint32_t> candLoop;
            std::string err;
            if (!TraceBoundaryLoopFromSeed(mesh, da, db, candLoop, err)) {
                preview.statusMessage = err;
                return;
            }
            if (loop.empty()) {
                loop = std::move(candLoop);
            } else if (!SameLoopDense(loop, candLoop)) {
                preview.statusMessage = "Grid fill selected edges must be on one boundary loop.";
                return;
            }
            selKeys.insert(PackEdgeKey(da, db));
        }

        const auto runs = BuildBoundaryRuns(loop, selKeys);
        GridLayout layout;
        if (runs.size() == 2u) {
            auto sortedRuns = runs;
            std::sort(sortedRuns.begin(), sortedRuns.end(),
                      [](const SelectedBoundaryRun& a, const SelectedBoundaryRun& b) {
                          return a.startEdge < b.startEdge;
                      });
            const size_t n = loop.size();
            const auto& r0 = sortedRuns[0];
            const auto& r1 = sortedRuns[1];
            const size_t r0End = (r0.startEdge + r0.edgeCount) % n;
            const size_t r1End = (r1.startEdge + r1.edgeCount) % n;
            const size_t connA = CircularDistance(r0End, r1.startEdge, n);
            const size_t connB = CircularDistance(r1End, r0.startEdge, n);
            if (r0.edgeCount == 0u || r0.edgeCount != r1.edgeCount || connA == 0u || connA != connB) {
                preview.statusMessage = "Grid fill selected chains must be opposite sides of one boundary loop.";
                return;
            }
            layout.boundary = loop;
            layout.top = r0.vertices;
            layout.bottom = r1.vertices;
            layout.widthQuads = static_cast<int>(r0.edgeCount);
            layout.heightQuads = static_cast<int>(connA);
            for (size_t i = 0; i <= connA; ++i) layout.right.push_back(loop[(r0End + i) % n]);
            for (size_t i = 0; i <= connB; ++i) layout.left.push_back(loop[(r1End + i) % n]);

            preview.hasHoleRange = true;
            preview.selectedOppositeChains = true;
            preview.spanMin = layout.widthQuads;
            preview.spanMax = layout.widthQuads;
            preview.offsetMin = 0;
            preview.offsetMax = 0;
            preview.resolvedSpan = layout.widthQuads;
            preview.resolvedOffset = 0;
            preview.gridWidthQuads = layout.widthQuads;
            preview.gridHeightQuads = layout.heightQuads;
        } else {
            if (denseBoundaryEdges.size() != 1u) {
                preview.statusMessage = DefaultPromptStatus();
                return;
            }
            GridDetection det;
            std::string err;
            const int reqSpan = gridSpanUserSet ? gridSpan : 0;
            const int reqOff = gridOffsetUserSet ? gridOffset : 0;
            if (!DetectClosedGrid(mesh, loop, reqSpan, reqOff, gridOffsetUserSet, det, err)) {
                preview.statusMessage = err;
                return;
            }
            if (!BuildClosedGridLayout(loop, det.span, det.offset, layout)) {
                preview.statusMessage = "Could not construct grid fill layout.";
                return;
            }
            preview.hasHoleRange = true;
            preview.selectedOppositeChains = false;
            preview.spanMin = det.spanMin;
            preview.spanMax = det.spanMax;
            preview.offsetMin = det.offsetMin;
            preview.offsetMax = det.offsetMax;
            preview.resolvedSpan = det.span;
            preview.resolvedOffset = det.offset;
            preview.gridWidthQuads = det.widthQuads;
            preview.gridHeightQuads = det.heightQuads;
            if (gridSpanUserSet) gridSpan = std::clamp(gridSpan, det.spanMin, det.spanMax);
            if (gridOffsetUserSet) gridOffset = PositiveModulo(gridOffset, static_cast<int>(loop.size()));
        }

        preview.ready = true;
        preview.denseEdges = std::move(denseBoundaryEdges);
        preview.boundaryVertexCount = loop.size();
        BuildGridPreviewMesh(layout);
        std::ostringstream oss;
        oss << "Grid preview ready (" << preview.gridWidthQuads << " x " << preview.gridHeightQuads << " quads).";
        preview.statusMessage = oss.str();
    }

    bool Commit(const clay::ext::ToolHost& host) {
        RefreshPreview(false);
        if (!preview.ready || activeMeshPath.empty() || preview.denseEdges.empty())
            return false;

        Json args = Json::Object();
        if (mode == FillMode::Patch) {
            args = Json::Object({
                {"mode", "patch"},
                {"meshId", activeMeshPath},
                {"edge", Json::Array({
                    static_cast<uint64_t>(preview.denseEdges[0].first),
                    static_cast<uint64_t>(preview.denseEdges[0].second),
                })},
                {"relaxIterations", std::clamp(patchRelaxIterations, 0, 32)},
            });
        } else {
            Json edgeArr = Json::Array();
            for (const auto& [a, b] : preview.denseEdges) {
                edgeArr.Push(Json::Array({static_cast<uint64_t>(a), static_cast<uint64_t>(b)}));
            }
            args = Json::Object({
                {"mode", "grid"},
                {"meshId", activeMeshPath},
                {"edges", std::move(edgeArr)},
                {"span", preview.resolvedSpan},
                {"offset", preview.resolvedOffset},
                {"followContour", gridFollowContour},
            });
        }

        const int w = preview.gridWidthQuads;
        const int h = preview.gridHeightQuads;
        const size_t bCount = preview.boundaryVertexCount;
        std::string err;
        if (!host.ExecuteCommandJson("mesh.fillHole", args.Dump().c_str(), nullptr, &err)) {
            if (!err.empty()) {
                preview.statusMessage = err;
                host.SetStatus(err.c_str(), CLAY_SEVERITY_WARNING);
            }
            return false;
        }

        std::ostringstream msg;
        if (mode == FillMode::Grid) {
            msg << "Grid filled hole (" << w << " x " << h << " quads)";
        } else {
            msg << "Filled hole (" << bCount << " boundary vertices)";
        }
        lastCommitStatus = msg.str();
        host.SetStatus(lastCommitStatus.c_str(), CLAY_SEVERITY_INFO);
        RefreshPreview(true);
        return true;
    }
};

} // namespace

bool RegisterFillTool(const clay::ext::HostContext& host,
                      clay::ext::ToolsRegistry& registry,
                      std::string& outError) {
    clay::ext::ViewportToolSpec<FillToolState> spec;
    spec.toolId = "fill";
    spec.displayName = "Fill";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 130;
    spec.flags =
        CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
        CLAY_TOOL_FLAG_STAYS_ACTIVE_ON_SELECTION_MODE_CHG |
        CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.contextualHelpBody =
        "Select a boundary edge (or two opposite boundary chains in Grid mode) to preview a hole fill. "
        "Click Commit to fill and stay in Fill, or Apply to fill and return to Select.";

    spec.onActivate = [](FillToolState& s, const clay::ext::ToolHost&) {
        s.active = true;
        s.lastCommitStatus.clear();
        GetModelingHost().hotState.lastToolId = "fill";
        s.selectionHelper.Reset(GetM2Host());
        const std::string activePath = ResolveActiveMeshPrimPath(GetM2Host());
        if (!activePath.empty()) {
            clay::ext::Selection sel(GetM2Host());
            if (sel && sel.Mode() != CLAY_SELECT_EDGE) {
                sel.SetMode(CLAY_SELECT_EDGE, activePath.c_str());
            }
        }
        s.RefreshPreview(true);
    };

    spec.onDeactivate = [](FillToolState& s, const clay::ext::ToolHost&) {
        s.active = false;
        s.selectionHelper.Reset(GetM2Host());
        s.ResetPreviewRanges();
    };

    spec.onSceneWillChange = [](FillToolState& s) {
        s.activeMeshPath.clear();
        s.mesh = {};
        s.lastSelectedEdgeIds.clear();
        s.lastCommitStatus.clear();
        s.ResetPreviewRanges();
    };

    spec.onHistoryChanged = [](FillToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        s.RefreshPreview(true);
    };

    spec.onUpdate = [](FillToolState& s, const clay::ext::ToolHost&) {
        if (!s.active) return;
        s.RefreshPreview(false);
    };

    spec.onPointerDown = [](FillToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const bool handled = s.selectionHelper.OnPointerDown(GetM2Host(), ev);
        host.SetHasSelectionPreview(s.selectionHelper.IsBoxSelecting());
        if (handled) s.RefreshPreview(false);
        return handled;
    };

    spec.onPointerMove = [](FillToolState& s, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& host) -> bool {
        const bool handled = s.selectionHelper.OnPointerMove(GetM2Host(), ev);
        host.SetHasSelectionPreview(s.selectionHelper.IsBoxSelecting());
        return handled;
    };

    spec.onPointerUp = [](FillToolState& s, const ClayToolPointerEvent& ev,
                          const clay::ext::ToolHost& host) -> bool {
        const bool handled = s.selectionHelper.OnPointerUp(GetM2Host(), ev);
        host.SetHasSelectionPreview(false);
        s.RefreshPreview(false);
        return handled;
    };

    spec.onKeyDown = [](FillToolState&, ClayKeyCode key, uint32_t, const ClayViewportCamera&,
                        const clay::ext::ToolHost& host) -> bool {
        if (IsEnterKey(key)) {
            return host.InvokeStandardToolAction("apply");
        }
        if (key == CLAY_KEY_ESCAPE) {
            return host.InvokeStandardToolAction("cancel");
        }
        return false;
    };

    spec.onDrawOverlay = [](FillToolState& s, const ClayViewportCamera& cam,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        s.selectionHelper.DrawOverlay(cam, drawer);
        if (!s.preview.ready) return;

        if (!s.preview.previewTriVertices.empty()) {
            DrawTwoSidedTriangles(drawer, "mesh.fill.preview",
                                  s.preview.previewTriVertices,
                                  Rgba8(70, 200, 255, 95), 0.0005f);
        }
        const Color4 wireCol = Rgba8(100, 225, 255, 230);
        for (const auto& [a, b] : s.preview.previewWireSegments) {
            drawer.Line("mesh.fill.preview", a, b, wireCol, 2.0f);
        }
    };

    spec.canApplyToolSession = [](const FillToolState& s) -> bool {
        return s.preview.ready;
    };

    spec.applyToolSession = [](FillToolState& s, const clay::ext::ToolHost& host) {
        if (s.preview.ready) {
            (void)s.Commit(host);
        }
        host.ActivateTool("select");
    };

    spec.cancelToolSession = [](FillToolState& s, const clay::ext::ToolHost& host) {
        s.ResetPreviewRanges();
        host.ActivateTool("select");
    };

    spec.collectOptions = [](const FillToolState& s, std::vector<clay::ext::ToolOptionValue>& options) {
        const std::string modeStr = (s.mode == FillMode::Grid) ? "Grid" : "Patch";
        options.push_back(MakeEnumOption(
            "fillMode", "Fill Mode", modeStr, {"Patch", "Grid"}, true, true,
            "Choose Patch to close any boundary loop or Grid to fill an even loop with a structured quad grid."));

        if (s.mode == FillMode::Patch) {
            options.push_back(MakeIntOption(
                "patchRelaxIterations", "Relax Iterations",
                std::clamp(s.patchRelaxIterations, 0, 32), 0, 32, 0, true,
                "Relaxation iterations applied to newly generated patch interior vertices."));
        } else {
            const int32_t spanVal = s.preview.hasHoleRange ? s.preview.resolvedSpan : s.gridSpan;
            const int32_t spanMin = s.preview.hasHoleRange ? s.preview.spanMin : 0;
            const int32_t spanMax = s.preview.hasHoleRange ? s.preview.spanMax : 256;
            const int32_t offVal = s.preview.hasHoleRange ? s.preview.resolvedOffset : s.gridOffset;
            const int32_t offMin = s.preview.hasHoleRange ? s.preview.offsetMin : -256;
            const int32_t offMax = s.preview.hasHoleRange ? s.preview.offsetMax : 256;

            options.push_back(MakeIntOption(
                "gridSpan", "Span", spanVal, spanMin, spanMax, 0, true,
                "Number of quads along the primary boundary span (0 auto-detects)."));
            options.push_back(MakeIntOption(
                "gridOffset", "Offset", offVal, offMin, offMax, 0, true,
                "Rotate the starting corner along the boundary loop."));
            options.push_back(MakeToggleOption(
                "gridFollowContour", "Follow Contour", s.gridFollowContour, true,
                "Blend interior grid vertices with boundary curvature."));
        }

        const std::string statusText = s.preview.statusMessage.empty()
            ? s.DefaultPromptStatus()
            : s.preview.statusMessage;
        options.push_back(MakeLabelOption("status", statusText));
        options.push_back(MakeButtonOption("commit", "Commit", s.preview.ready, "",
                                           "Fill the previewed hole and keep the Fill tool active."));
    };

    spec.onOptionChanged = [](FillToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& host) {
        if (id == "fillMode" && val.string_value) {
            s.mode = (std::string_view(val.string_value) == "Grid") ? FillMode::Grid : FillMode::Patch;
            s.lastCommitStatus.clear();
            s.RefreshPreview(true);
        } else if (id == "patchRelaxIterations") {
            s.patchRelaxIterations = std::clamp(val.int_value, 0, 32);
            s.RefreshPreview(true);
        } else if (id == "gridSpan") {
            s.gridSpan = std::clamp(val.int_value, 0, 256);
            s.gridSpanUserSet = (s.gridSpan > 0);
            s.lastCommitStatus.clear();
            s.RefreshPreview(true);
        } else if (id == "gridOffset") {
            s.gridOffset = std::clamp(val.int_value, -256, 256);
            s.gridOffsetUserSet = (s.gridOffset != 0);
            s.lastCommitStatus.clear();
            s.RefreshPreview(true);
        } else if (id == "gridFollowContour") {
            s.gridFollowContour = (val.bool_value != CLAY_FALSE);
            s.RefreshPreview(true);
        } else if (id == "commit") {
            (void)s.Commit(host);
        }
    };

    spec.collectHotkeyHints = [](const FillToolState&, std::vector<clay::ext::HotkeyHintSpec>& hints) {
        hints.push_back({"fill.select", "", "", "Select Boundary Edge", "Fill", "Pick boundary edges", "LMB", 10, true, ""});
        hints.push_back({"fill.apply", "", "", "Apply Fill", "Fill", "Commit fill and exit tool", "Enter", 20, true, ""});
        hints.push_back({"fill.cancel", "", "", "Cancel", "Fill", "Exit Fill tool", "Escape", 30, true, ""});
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m2
