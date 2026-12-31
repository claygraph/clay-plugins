/**
 * @file MeshFormatsCommon.hpp
 * @brief Clean-room C++20 STL utilities shared by OBJ, STL, PLY, and OFF codecs.
 *
 * Zero core or USD dependencies: uses only the public Clay Graph Extension SDK
 * (Host ABI 1.0) and the C++20 standard library.
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::ext::mesh_formats {

// ============================================================================
// UTF-8 path & string helpers
// ============================================================================

inline std::filesystem::path Utf8Path(std::string_view utf8) {
    return std::filesystem::path(
        std::u8string_view(reinterpret_cast<const char8_t*>(utf8.data()), utf8.size()));
}

inline std::string LowerAscii(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

inline std::string TrimTrailingCr(std::string value) {
    while (!value.empty() && (value.back() == '\r' || value.back() == '\n'))
        value.pop_back();
    return value;
}

inline std::string TrimAscii(std::string value) {
    const auto begin = std::find_if(value.begin(), value.end(),
                                    [](unsigned char c) { return !std::isspace(c); });
    const auto end = std::find_if(value.rbegin(), value.rend(),
                                  [](unsigned char c) { return !std::isspace(c); }).base();
    if (begin >= end)
        return {};
    return std::string(begin, end);
}

inline std::string CleanCommentToken(std::string value, std::string_view fallback) {
    if (value.empty())
        value = std::string(fallback);
    for (char& ch : value) {
        if (ch == '\r' || ch == '\n' || ch == '\t')
            ch = ' ';
        else if (ch == '"')
            ch = '\'';
    }
    return value.empty() ? std::string(fallback) : value;
}

inline uint8_t ColorFloatToByte(float value) noexcept {
    const float clamped = std::clamp(value, 0.0f, 1.0f);
    return static_cast<uint8_t>(std::lround(clamped * 255.0f));
}

inline float NormalizeColorComponent(double value) noexcept {
    return static_cast<float>(value > 1.0 ? value / 255.0 : value);
}

// ============================================================================
// JSON option reader backed by clay::ext::Json
// ============================================================================

class JsonOptions {
public:
    static JsonOptions Parse(std::string_view text) {
        JsonOptions out;
        Json parsed;
        if (!text.empty() && Json::Parse(text, parsed) && parsed.IsObject()) {
            out.root_ = std::move(parsed);
        }
        return out;
    }

    bool RootBool(std::string_view key, bool fallback) const {
        return root_.Bool(key, fallback);
    }

    bool FormatBool(std::string_view key, bool fallback) const {
        if (const Json* fmt = root_.Get("formatOptions"); fmt && fmt->IsObject()) {
            if (const Json* v = fmt->Get(key); v && v->IsBool()) {
                return v->AsBool();
            }
        }
        return root_.Bool(key, fallback);
    }

    int64_t FormatInt(std::string_view key, int64_t fallback) const {
        if (const Json* fmt = root_.Get("formatOptions"); fmt && fmt->IsObject()) {
            if (const Json* v = fmt->Get(key); v && v->IsNumber()) {
                return v->AsInt(fallback);
            }
        }
        return root_.Int(key, fallback);
    }

private:
    Json root_;
};

// ============================================================================
// Thin adapters delegating directly to clay::ext::math (Mat4 / Vec3)
// ============================================================================

inline ClayMat4 IdentityMat4() noexcept {
    return Mat4::Identity();
}

inline ClayVec3 TransformPoint(const ClayMat4& m, ClayVec3 p) noexcept {
    return Mat4(m).TransformPoint(Vec3(p));
}

inline ClayVec3 TransformVector(const ClayMat4& m, ClayVec3 v) noexcept {
    return Mat4(m).TransformVector(Vec3(v));
}

inline ClayMat4 TransposeMat4(const ClayMat4& a) noexcept {
    return Mat4(a).Transpose();
}

inline ClayMat4 InvertMat4(const ClayMat4& mat) noexcept {
    return Mat4(mat).Inverse();
}

inline ClayVec3 NormalizeOrZero(ClayVec3 v) noexcept {
    return Vec3(v).Normalized(Vec3::Zero());
}

inline ClayVec3 Cross3(ClayVec3 a, ClayVec3 b) noexcept {
    return Cross(Vec3(a), Vec3(b));
}

inline ClayVec3 Sub3(ClayVec3 a, ClayVec3 b) noexcept {
    return Vec3(a) - Vec3(b);
}

inline float Dot3(ClayVec3 a, ClayVec3 b) noexcept {
    return Dot(Vec3(a), Vec3(b));
}

// ============================================================================
// Primvar lookup helpers on ClayIoMeshView
// ============================================================================

inline const ClayIoPrimvarView* FindMeshPrimvar(const ClayIoMeshView& mesh,
                                                uint32_t domain,
                                                uint32_t role,
                                                std::string_view nameNeedle) noexcept {
    if (!mesh.primvars || mesh.primvar_count == 0u) {
        return nullptr;
    }
    for (uint64_t i = 0; i < mesh.primvar_count; ++i) {
        const auto& pv = mesh.primvars[i];
        if (pv.domain != domain || pv.value_type != CLAY_IO_PRIMVAR_FLOAT || !pv.name)
            continue;
        const std::string lowerName = LowerAscii(pv.name);
        if (!nameNeedle.empty() && lowerName.find(nameNeedle) != std::string::npos)
            return &pv;
        if (role != CLAY_IO_PRIMVAR_ROLE_GENERIC && pv.role == role)
            return &pv;
    }
    return nullptr;
}

inline bool ReadFloatPrimvar(const ClayIoPrimvarView* pv,
                             size_t index,
                             float* outValues,
                             size_t componentCount) noexcept {
    if (!pv || !outValues || !pv->float_values ||
        index >= pv->element_count || pv->component_count < componentCount) {
        return false;
    }
    if (pv->assigned && pv->assigned[index] == 0u)
        return false;
    const size_t offset = index * static_cast<size_t>(pv->component_count);
    for (size_t c = 0; c < componentCount; ++c)
        outValues[c] = pv->float_values[offset + c];
    return true;
}

// ============================================================================
// Unique mesh edge extraction (matching denseEdgeVertexIndices or face edges)
// ============================================================================

inline std::pair<int, int> OrderedEdge(int a, int b) noexcept {
    return a < b ? std::pair<int, int>{a, b} : std::pair<int, int>{b, a};
}

inline void AppendMeshEdges(const ClayIoMeshView& mesh,
                            int vertexOffset,
                            std::vector<std::pair<int, int>>& edges) {
    const int vertexCount = static_cast<int>(mesh.vertex_count);
    const auto appendEdge = [&](int a, int b) {
        if (a < 0 || b < 0 || a >= vertexCount || b >= vertexCount || a == b)
            return;
        edges.emplace_back(a + vertexOffset, b + vertexOffset);
    };

    if (mesh.edge_vertex_indices && mesh.edge_count > 0u) {
        edges.reserve(edges.size() + static_cast<size_t>(mesh.edge_count));
        for (uint64_t e = 0; e < mesh.edge_count; ++e) {
            appendEdge(static_cast<int>(mesh.edge_vertex_indices[e * 2u]),
                       static_cast<int>(mesh.edge_vertex_indices[e * 2u + 1u]));
        }
        return;
    }

    std::set<std::pair<int, int>> uniqueEdges;
    uint64_t cursor = 0;
    for (uint64_t f = 0; f < mesh.face_count && mesh.face_vertex_counts; ++f) {
        const uint32_t cnt = mesh.face_vertex_counts[f];
        if (cursor + cnt > mesh.index_count)
            break;
        if (cnt >= 2u) {
            for (uint32_t c = 0; c < cnt; ++c) {
                const int a = static_cast<int>(mesh.face_vertex_indices[cursor + c]);
                const int b = static_cast<int>(mesh.face_vertex_indices[cursor + ((c + 1u) % cnt)]);
                if (a < 0 || b < 0 || a >= vertexCount || b >= vertexCount || a == b)
                    continue;
                uniqueEdges.insert(OrderedEdge(a, b));
            }
        }
        cursor += cnt;
    }
    edges.reserve(edges.size() + uniqueEdges.size());
    for (const auto& edge : uniqueEdges)
        appendEdge(edge.first, edge.second);
}

// ============================================================================
// Clean-room polygon triangulation (convex quad diagonal, ear clipping +
// Lawson Delaunay edge flips, fan fallback)
// ============================================================================

struct TriangulationScratch {
    std::vector<ClayVec3> positions;
    std::vector<ClayVec2> projected;
    std::vector<int> remaining;
};

namespace detail {

constexpr float kTriAreaEps = 1.0e-10f;
constexpr float kTriPointEps = 1.0e-7f;

inline float Cross2(ClayVec2 a, ClayVec2 b, ClayVec2 c) noexcept {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

inline float SignedArea2(std::span<const ClayVec2> pts) noexcept {
    float area = 0.0f;
    for (size_t i = 0; i < pts.size(); ++i) {
        const ClayVec2 a = pts[i];
        const ClayVec2 b = pts[(i + 1u) % pts.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area;
}

inline ClayVec3 NewellNormal(std::span<const ClayVec3> pts) noexcept {
    ClayVec3 n{0.0f, 0.0f, 0.0f};
    for (size_t i = 0; i < pts.size(); ++i) {
        const ClayVec3 cur = pts[i];
        const ClayVec3 nxt = pts[(i + 1u) % pts.size()];
        n.x += (cur.y - nxt.y) * (cur.z + nxt.z);
        n.y += (cur.z - nxt.z) * (cur.x + nxt.x);
        n.z += (cur.x - nxt.x) * (cur.y + nxt.y);
    }
    return n;
}

inline void ProjectPolygon(std::span<const ClayVec3> pts,
                           ClayVec3 normal,
                           std::vector<ClayVec2>& out) {
    out.clear();
    out.reserve(pts.size());
    const float ax = std::fabs(normal.x);
    const float ay = std::fabs(normal.y);
    const float az = std::fabs(normal.z);
    if (ax >= ay && ax >= az) {
        for (ClayVec3 p : pts) out.push_back({p.y, p.z});
    } else if (ay >= az) {
        for (ClayVec3 p : pts) out.push_back({p.x, p.z});
    } else {
        for (ClayVec3 p : pts) out.push_back({p.x, p.y});
    }
}

inline bool PolygonIsConvex(std::span<const ClayVec2> pts, float sign) noexcept {
    bool found = false;
    for (size_t i = 0; i < pts.size(); ++i) {
        const size_t prev = (i + pts.size() - 1u) % pts.size();
        const size_t next = (i + 1u) % pts.size();
        const float c = Cross2(pts[prev], pts[i], pts[next]) * sign;
        if (c < -kTriAreaEps) return false;
        if (c > kTriAreaEps) found = true;
    }
    return found;
}

inline void AppendFan(size_t count, std::vector<std::array<int, 3>>& out) {
    for (size_t i = 1; i + 1 < count; ++i)
        out.push_back({0, static_cast<int>(i), static_cast<int>(i + 1u)});
}

inline void AppendZigZagStrip(size_t count, std::vector<std::array<int, 3>>& out) {
    size_t lo = 0;
    size_t hi = count - 1u;
    bool advanceLo = true;
    while (hi - lo >= 2u) {
        if (advanceLo) {
            out.push_back({static_cast<int>(lo), static_cast<int>(lo + 1u), static_cast<int>(hi)});
            ++lo;
        } else {
            out.push_back({static_cast<int>(lo), static_cast<int>(hi - 1u), static_cast<int>(hi)});
            --hi;
        }
        advanceLo = !advanceLo;
    }
}

inline double MaxCornerCosine(ClayVec2 a, ClayVec2 b, ClayVec2 c) noexcept {
    auto cornerCos = [](ClayVec2 p, ClayVec2 q, ClayVec2 r) -> double {
        const double ux = static_cast<double>(q.x) - static_cast<double>(p.x);
        const double uy = static_cast<double>(q.y) - static_cast<double>(p.y);
        const double vx = static_cast<double>(r.x) - static_cast<double>(p.x);
        const double vy = static_cast<double>(r.y) - static_cast<double>(p.y);
        const double ul = std::sqrt(ux * ux + uy * uy);
        const double vl = std::sqrt(vx * vx + vy * vy);
        if (ul <= 1.0e-12 || vl <= 1.0e-12) return 1.0;
        return std::clamp((ux * vx + uy * vy) / (ul * vl), -1.0, 1.0);
    };
    return std::max({cornerCos(a, b, c), cornerCos(b, c, a), cornerCos(c, a, b)});
}

inline void OptimizeDelaunayFlips(std::span<const ClayVec2> pts,
                                  float sign,
                                  std::vector<std::array<int, 3>>& tris,
                                  size_t firstTri) {
    const size_t triCount = tris.size() - firstTri;
    if (triCount < 2u || pts.size() < 4u) return;
    const size_t maxPasses = std::min<size_t>(triCount * 4u, 256u);
    for (size_t pass = 0; pass < maxPasses; ++pass) {
        bool flipped = false;
        for (size_t i = 0; i < triCount; ++i) {
            for (size_t j = i + 1u; j < triCount; ++j) {
                auto& t0 = tris[firstTri + i];
                auto& t1 = tris[firstTri + j];
                int se0 = -1, se1 = -1;
                for (int e0 = 0; e0 < 3 && se0 < 0; ++e0) {
                    const int u = t0[static_cast<size_t>(e0)];
                    const int v = t0[static_cast<size_t>((e0 + 1) % 3)];
                    for (int e1 = 0; e1 < 3; ++e1) {
                        if (t1[static_cast<size_t>(e1)] == v &&
                            t1[static_cast<size_t>((e1 + 1) % 3)] == u) {
                            se0 = e0;
                            se1 = e1;
                            break;
                        }
                    }
                }
                if (se0 < 0) continue;
                const int u = t0[static_cast<size_t>(se0)];
                const int v = t0[static_cast<size_t>((se0 + 1) % 3)];
                const int w = t0[static_cast<size_t>((se0 + 2) % 3)];
                const int z = t1[static_cast<size_t>((se1 + 2) % 3)];
                if (w == z) continue;
                const ClayVec2 pu = pts[static_cast<size_t>(u)];
                const ClayVec2 pv = pts[static_cast<size_t>(v)];
                const ClayVec2 pw = pts[static_cast<size_t>(w)];
                const ClayVec2 pz = pts[static_cast<size_t>(z)];
                if (Cross2(pw, pu, pz) * sign <= kTriAreaEps ||
                    Cross2(pz, pv, pw) * sign <= kTriAreaEps) {
                    continue;
                }
                const double oldMax = std::max(MaxCornerCosine(pu, pv, pw), MaxCornerCosine(pv, pu, pz));
                const double newMax = std::max(MaxCornerCosine(pw, pu, pz), MaxCornerCosine(pz, pv, pw));
                if (newMax + 1.0e-6 < oldMax) {
                    t0 = {w, u, z};
                    t1 = {z, v, w};
                    flipped = true;
                }
            }
        }
        if (!flipped) break;
    }
}

inline void AppendBestQuadDiagonal(std::span<const ClayVec3> pts,
                                   std::vector<std::array<int, 3>>& out) {
    const ClayVec3 p0 = pts[0], p1 = pts[1], p2 = pts[2], p3 = pts[3];
    const float scoreAC = Dot3(Cross3(Sub3(p1, p0), Sub3(p2, p0)),
                               Cross3(Sub3(p2, p0), Sub3(p3, p0)));
    const float scoreBD = Dot3(Cross3(Sub3(p1, p0), Sub3(p3, p0)),
                               Cross3(Sub3(p2, p1), Sub3(p3, p1)));
    if (scoreAC >= scoreBD) {
        out.push_back({0, 1, 2});
        out.push_back({0, 2, 3});
    } else {
        out.push_back({0, 1, 3});
        out.push_back({1, 2, 3});
    }
}

} // namespace detail

inline bool TriangulatePolygonCorners(std::span<const ClayVec3> positions,
                                      std::vector<std::array<int, 3>>& outTriangles,
                                      TriangulationScratch* scratch = nullptr) {
    const size_t n = positions.size();
    if (n < 3u) return false;
    if (n == 3u) {
        outTriangles.push_back({0, 1, 2});
        return true;
    }

    TriangulationScratch local;
    TriangulationScratch& work = scratch ? *scratch : local;

    const ClayVec3 normal = detail::NewellNormal(positions);
    if (Dot3(normal, normal) <= detail::kTriAreaEps) {
        detail::AppendFan(n, outTriangles);
        return true;
    }
    detail::ProjectPolygon(positions, normal, work.projected);
    const float area = detail::SignedArea2(work.projected);
    if (std::fabs(area) <= detail::kTriAreaEps) {
        detail::AppendFan(n, outTriangles);
        return true;
    }
    const float sign = area >= 0.0f ? 1.0f : -1.0f;

    if (detail::PolygonIsConvex(work.projected, sign)) {
        if (n == 4u) {
            detail::AppendBestQuadDiagonal(positions, outTriangles);
            return true;
        }
        const size_t first = outTriangles.size();
        detail::AppendZigZagStrip(n, outTriangles);
        detail::OptimizeDelaunayFlips(work.projected, sign, outTriangles, first);
        return true;
    }

    work.remaining.clear();
    work.remaining.reserve(n);
    for (size_t i = 0; i < n; ++i)
        work.remaining.push_back(static_cast<int>(i));

    const size_t origOut = outTriangles.size();
    const int maxIter = static_cast<int>(n * n);
    int guard = 0;
    while (work.remaining.size() > 3u && guard++ < maxIter) {
        bool clipped = false;
        const size_t rc = work.remaining.size();
        for (size_t i = 0; i < rc; ++i) {
            const int prev = work.remaining[(i + rc - 1u) % rc];
            const int cur = work.remaining[i];
            const int nxt = work.remaining[(i + 1u) % rc];
            const ClayVec2 a = work.projected[static_cast<size_t>(prev)];
            const ClayVec2 b = work.projected[static_cast<size_t>(cur)];
            const ClayVec2 c = work.projected[static_cast<size_t>(nxt)];
            if (detail::Cross2(a, b, c) * sign <= detail::kTriAreaEps)
                continue;
            bool inside = false;
            for (int cand : work.remaining) {
                if (cand == prev || cand == cur || cand == nxt) continue;
                const ClayVec2 p = work.projected[static_cast<size_t>(cand)];
                if (detail::Cross2(a, b, p) * sign >= -detail::kTriPointEps &&
                    detail::Cross2(b, c, p) * sign >= -detail::kTriPointEps &&
                    detail::Cross2(c, a, p) * sign >= -detail::kTriPointEps) {
                    inside = true;
                    break;
                }
            }
            if (inside) continue;
            outTriangles.push_back({prev, cur, nxt});
            work.remaining.erase(work.remaining.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (work.remaining.size() == 3u) {
        const int a = work.remaining[0], b = work.remaining[1], c = work.remaining[2];
        if (std::fabs(detail::Cross2(work.projected[static_cast<size_t>(a)],
                                     work.projected[static_cast<size_t>(b)],
                                     work.projected[static_cast<size_t>(c)])) > detail::kTriAreaEps) {
            outTriangles.push_back({a, b, c});
        }
    }
    if (outTriangles.size() - origOut == n - 2u) {
        detail::OptimizeDelaunayFlips(work.projected, sign, outTriangles, origOut);
        return true;
    }
    outTriangles.resize(origOut);
    detail::AppendFan(n, outTriangles);
    return true;
}

inline bool TriangulateIndexedFaceCorners(std::span<const ClayVec3> vertices,
                                          std::span<const uint32_t> face,
                                          std::vector<std::array<int, 3>>& outTriangles,
                                          TriangulationScratch* scratch = nullptr) {
    if (face.size() < 3u) return false;
    TriangulationScratch local;
    TriangulationScratch& work = scratch ? *scratch : local;
    work.positions.clear();
    work.positions.reserve(face.size());
    for (uint32_t idx : face) {
        if (idx >= vertices.size()) return false;
        work.positions.push_back(vertices[idx]);
    }
    return TriangulatePolygonCorners(work.positions, outTriangles, &work);
}

// ============================================================================
// Smooth vertex normal calculators
// ============================================================================

// Matches legacy ComputeNormals (MeshSnapshotUtils) for OBJ exports.
inline std::vector<ClayVec3> ComputeSmoothMeshNormals(
    std::span<const ClayVec3> vertices,
    const uint32_t* faceCounts,
    uint64_t faceCount,
    const uint32_t* faceIndices,
    uint64_t indexCount) {
    std::vector<ClayVec3> normals(vertices.size(), {0.0f, 0.0f, 0.0f});
    TriangulationScratch scratch;
    std::vector<std::array<int, 3>> faceTris;
    faceTris.reserve(8u);
    uint64_t cursor = 0;
    for (uint64_t f = 0; f < faceCount && faceCounts; ++f) {
        const uint32_t cnt = faceCounts[f];
        if (cursor + cnt > indexCount) break;
        if (cnt >= 3u) {
            std::span<const uint32_t> face(faceIndices + cursor, cnt);
            faceTris.clear();
            if (TriangulateIndexedFaceCorners(vertices, face, faceTris, &scratch)) {
                for (const auto& tri : faceTris) {
                    const uint32_t i0 = face[static_cast<size_t>(tri[0])];
                    const uint32_t i1 = face[static_cast<size_t>(tri[1])];
                    const uint32_t i2 = face[static_cast<size_t>(tri[2])];
                    const ClayVec3 n = Cross3(Sub3(vertices[i1], vertices[i0]),
                                              Sub3(vertices[i2], vertices[i0]));
                    for (uint32_t vi : face) {
                        normals[vi].x += n.x;
                        normals[vi].y += n.y;
                        normals[vi].z += n.z;
                    }
                }
            }
        }
        cursor += cnt;
    }
    for (ClayVec3& n : normals) {
        const float len = std::sqrt(Dot3(n, n));
        if (len > 1.0e-8f) {
            n.x /= len;
            n.y /= len;
            n.z /= len;
        }
    }
    return normals;
}

// Matches legacy ComputePlyNormals / ComputeOffNormals (defaults zero normals to +Z).
inline std::vector<ClayVec3> ComputeMergedVertexNormals(
    std::span<const ClayVec3> vertices,
    const std::vector<std::vector<int>>& faces) {
    const size_t vc = vertices.size();
    std::vector<ClayVec3> normals(vc, {0.0f, 0.0f, 0.0f});
    auto addTri = [&](int ia, int ib, int ic) {
        if (ia < 0 || ib < 0 || ic < 0 ||
            static_cast<size_t>(ia) >= vc ||
            static_cast<size_t>(ib) >= vc ||
            static_cast<size_t>(ic) >= vc) {
            return;
        }
        const ClayVec3 n = Cross3(Sub3(vertices[static_cast<size_t>(ib)], vertices[static_cast<size_t>(ia)]),
                                  Sub3(vertices[static_cast<size_t>(ic)], vertices[static_cast<size_t>(ia)]));
        for (int idx : {ia, ib, ic}) {
            normals[static_cast<size_t>(idx)].x += n.x;
            normals[static_cast<size_t>(idx)].y += n.y;
            normals[static_cast<size_t>(idx)].z += n.z;
        }
    };
    for (const auto& face : faces) {
        if (face.size() < 3u) continue;
        for (size_t c = 1u; c + 1u < face.size(); ++c)
            addTri(face[0], face[c], face[c + 1u]);
    }
    for (ClayVec3& n : normals) {
        const float lenSq = Dot3(n, n);
        if (lenSq <= 1.0e-12f) {
            n = {0.0f, 0.0f, 1.0f};
        } else {
            const float inv = 1.0f / std::sqrt(lenSq);
            n = {n.x * inv, n.y * inv, n.z * inv};
        }
    }
    return normals;
}

} // namespace clay::ext::mesh_formats
