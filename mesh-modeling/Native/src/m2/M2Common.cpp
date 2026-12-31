#include "M2Common.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace clay::mesh_modeling::m2 {

// =============================================================================
// Geometry Utilities
// =============================================================================

Vec3 NormalizeOr(Vec3 v, Vec3 fallback) noexcept {
    const float lenSq = v.LengthSq();
    if (!std::isfinite(lenSq) || lenSq <= 1e-12f)
        return fallback;
    return v * (1.0f / std::sqrt(lenSq));
}

float PointToSegmentDistSq2D(Vec2 p, Vec2 a, Vec2 b, float* outT) noexcept {
    const Vec2 ab = b - a;
    const float lenSq = ab.LengthSq();
    float t = 0.0f;
    if (lenSq > 1e-10f)
        t = std::clamp((p - a).Dot(ab) / lenSq, 0.0f, 1.0f);
    if (outT) *outT = t;
    const Vec2 proj = a + ab * t;
    return DistanceSq(p, proj);
}

float PointToSegmentDistSq3D(Vec3 p, Vec3 a, Vec3 b, float* outT) noexcept {
    const Vec3 ab = b - a;
    const float lenSq = ab.LengthSq();
    float t = 0.0f;
    if (lenSq > 1e-12f)
        t = std::clamp((p - a).Dot(ab) / lenSq, 0.0f, 1.0f);
    if (outT) *outT = t;
    const Vec3 proj = a + ab * t;
    return DistanceSq(p, proj);
}

float RayToSegmentClosest(const Ray& ray, Vec3 a, Vec3 b, float& outSegT, float& outRayT) noexcept {
    const Vec3 u = ray.direction;
    const Vec3 v = b - a;
    const Vec3 w = ray.origin - a;
    const float aa = u.Dot(u);
    const float bb = u.Dot(v);
    const float cc = v.Dot(v);
    const float dd = u.Dot(w);
    const float ee = v.Dot(w);
    const float denom = aa * cc - bb * bb;

    float sN = 0.0f, sD = denom;
    float tN = 0.0f, tD = denom;
    if (denom < 1e-8f) {
        sN = 0.0f;
        sD = 1.0f;
        tN = ee;
        tD = cc;
    } else {
        sN = (bb * ee - cc * dd);
        tN = (aa * ee - bb * dd);
        if (sN < 0.0f) {
            sN = 0.0f;
            tN = ee;
            tD = cc;
        }
    }
    if (tN < 0.0f) {
        tN = 0.0f;
        if (-dd < 0.0f) {
            sN = 0.0f;
        } else {
            sN = -dd;
            sD = aa;
        }
    } else if (tN > tD) {
        tN = tD;
        if ((-dd + bb) < 0.0f) {
            sN = 0.0f;
        } else {
            sN = (-dd + bb);
            sD = aa;
        }
    }
    outRayT = std::max(0.0f, std::fabs(sD) > 1e-10f ? sN / sD : 0.0f);
    outSegT = std::clamp(std::fabs(tD) > 1e-10f ? tN / tD : 0.0f, 0.0f, 1.0f);
    const Vec3 pRay = ray.origin + u * outRayT;
    const Vec3 pSeg = a + v * outSegT;
    return Distance(pRay, pSeg);
}

bool RayIntersectTriangle(const Ray& ray, Vec3 v0, Vec3 v1, Vec3 v2,
                          float& outT, float& outU, float& outV, bool cullBackface) noexcept {
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = ray.direction.Cross(e2);
    const float det = e1.Dot(pvec);
    if (cullBackface) {
        if (det < 1e-10f) return false;
    } else {
        if (std::fabs(det) < 1e-10f) return false;
    }
    const float invDet = 1.0f / det;
    const Vec3 tvec = ray.origin - v0;
    const float u = tvec.Dot(pvec) * invDet;
    if (u < -1e-5f || u > 1.0f + 1e-5f) return false;
    const Vec3 qvec = tvec.Cross(e1);
    const float v = ray.direction.Dot(qvec) * invDet;
    if (v < -1e-5f || u + v > 1.0f + 1e-5f) return false;
    const float t = e2.Dot(qvec) * invDet;
    if (t < 1e-6f) return false;
    outT = t;
    outU = std::clamp(u, 0.0f, 1.0f);
    outV = std::clamp(v, 0.0f, 1.0f);
    return true;
}

bool RayIntersectPlane(const Ray& ray, Vec3 planePoint, Vec3 planeNormal, Vec3& outPoint) noexcept {
    float t = 0.0f;
    if (!ray.IntersectPlane(planePoint, planeNormal, t))
        return false;
    outPoint = ray.PointAt(t);
    return true;
}

Vec3 ComputePolygonNormal(std::span<const Vec3> points) noexcept {
    if (points.size() < 3u)
        return {0.0f, 1.0f, 0.0f};
    Vec3 n{};
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec3& a = points[i];
        const Vec3& b = points[(i + 1u) % points.size()];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return NormalizeOr(n, {0.0f, 1.0f, 0.0f});
}

bool TriangulatePolygon3D(std::span<const Vec3> points,
                          std::vector<std::array<uint32_t, 3>>& outTriangles) {
    outTriangles.clear();
    const size_t n = points.size();
    if (n < 3u)
        return false;
    if (n == 3u) {
        outTriangles.push_back({0u, 1u, 2u});
        return true;
    }
    if (n == 4u) {
        const Vec3 n012 = (points[1] - points[0]).Cross(points[2] - points[0]);
        const Vec3 n023 = (points[2] - points[0]).Cross(points[3] - points[0]);
        const Vec3 n013 = (points[1] - points[0]).Cross(points[3] - points[0]);
        const Vec3 n123 = (points[2] - points[1]).Cross(points[3] - points[1]);
        if (n012.Dot(n023) >= n013.Dot(n123)) {
            outTriangles.push_back({0u, 1u, 2u});
            outTriangles.push_back({0u, 2u, 3u});
        } else {
            outTriangles.push_back({0u, 1u, 3u});
            outTriangles.push_back({1u, 2u, 3u});
        }
        return true;
    }

    const Vec3 normal = ComputePolygonNormal(points);
    Vec3 axisX = (std::fabs(normal.x) < 0.9f) ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 1.0f, 0.0f};
    axisX = NormalizeOr(axisX - normal * axisX.Dot(normal), {1.0f, 0.0f, 0.0f});
    const Vec3 axisY = normal.Cross(axisX).Normalized();

    Vec3 origin{};
    for (const Vec3& p : points) origin += p;
    origin *= (1.0f / static_cast<float>(n));

    std::vector<Vec2> poly2D(n);
    for (size_t i = 0; i < n; ++i) {
        const Vec3 d = points[i] - origin;
        poly2D[i] = {d.Dot(axisX), d.Dot(axisY)};
    }

    float area2 = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        area2 += poly2D[i].Cross(poly2D[(i + 1u) % n]);
    }
    const float orientSign = area2 >= 0.0f ? 1.0f : -1.0f;

    auto pointInTri = [](Vec2 p, Vec2 a, Vec2 b, Vec2 c, float sgn) -> bool {
        const float c1 = (b - a).Cross(p - a) * sgn;
        const float c2 = (c - b).Cross(p - b) * sgn;
        const float c3 = (a - c).Cross(p - c) * sgn;
        return c1 >= -1e-6f && c2 >= -1e-6f && c3 >= -1e-6f;
    };

    std::vector<uint32_t> rem(n);
    for (size_t i = 0; i < n; ++i) rem[i] = static_cast<uint32_t>(i);

    size_t guard = n * n + 16u;
    while (rem.size() > 3u && guard-- > 0u) {
        bool clipped = false;
        const size_t m = rem.size();
        for (size_t i = 0; i < m; ++i) {
            const uint32_t iPrev = rem[(i + m - 1u) % m];
            const uint32_t iCurr = rem[i];
            const uint32_t iNext = rem[(i + 1u) % m];
            const Vec2 a = poly2D[iPrev];
            const Vec2 b = poly2D[iCurr];
            const Vec2 c = poly2D[iNext];
            if ((b - a).Cross(c - a) * orientSign <= 1e-8f)
                continue;
            bool hasInside = false;
            for (size_t j = 0; j < m; ++j) {
                const uint32_t idx = rem[j];
                if (idx == iPrev || idx == iCurr || idx == iNext)
                    continue;
                if (pointInTri(poly2D[idx], a, b, c, orientSign)) {
                    hasInside = true;
                    break;
                }
            }
            if (!hasInside) {
                outTriangles.push_back({iPrev, iCurr, iNext});
                rem.erase(rem.begin() + static_cast<ptrdiff_t>(i));
                clipped = true;
                break;
            }
        }
        if (!clipped) {
            for (size_t i = 1u; i + 1u < rem.size(); ++i)
                outTriangles.push_back({rem[0], rem[i], rem[i + 1u]});
            rem.clear();
            break;
        }
    }
    if (rem.size() == 3u) {
        outTriangles.push_back({rem[0], rem[1], rem[2]});
    }
    return !outTriangles.empty();
}

Vec3 ClosestPointOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    const Vec3 bp = p - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        return a + ab * v;
    }

    const Vec3 cp = p - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    const float denom = 1.0f / (va + vb + vc);
    const float v = vb * denom;
    const float w = vc * denom;
    return a + ab * v + ac * w;
}

bool ProjectWorldToScreen(const ClayViewportCamera& cam, Vec3 worldPos,
                          Vec2& outScreen, float* outNdcZ) noexcept {
    if (!HasValidCamera(cam))
        return false;
    const Mat4 vpMat = Mat4(cam.projection_matrix) * Mat4(cam.view_matrix);
    const float cx = vpMat.m[0] * worldPos.x + vpMat.m[4] * worldPos.y + vpMat.m[8]  * worldPos.z + vpMat.m[12];
    const float cy = vpMat.m[1] * worldPos.x + vpMat.m[5] * worldPos.y + vpMat.m[9]  * worldPos.z + vpMat.m[13];
    const float cz = vpMat.m[2] * worldPos.x + vpMat.m[6] * worldPos.y + vpMat.m[10] * worldPos.z + vpMat.m[14];
    const float cw = vpMat.m[3] * worldPos.x + vpMat.m[7] * worldPos.y + vpMat.m[11] * worldPos.z + vpMat.m[15];
    if (cw <= 1e-6f)
        return false;

    const float invW = 1.0f / cw;
    const float ndcX = cx * invW;
    const float ndcY = cy * invW;
    const float ndcZ = cz * invW;
    if (outNdcZ) *outNdcZ = ndcZ;

    outScreen.x = cam.viewport_x + (ndcX + 1.0f) * 0.5f * cam.viewport_width;
    outScreen.y = cam.viewport_y + (1.0f - ndcY) * 0.5f * cam.viewport_height;
    return std::isfinite(outScreen.x) && std::isfinite(outScreen.y);
}

bool ScreenToRay(const ClayViewportCamera& cam, float screenX, float screenY, Ray& outRay) noexcept {
    if (!HasValidCamera(cam))
        return false;
    const float localX = screenX - cam.viewport_x;
    const float localY = screenY - cam.viewport_y;
    const float ndcX = (2.0f * localX) / cam.viewport_width - 1.0f;
    const float ndcY = 1.0f - (2.0f * localY) / cam.viewport_height;

    const Mat4 invVP = (Mat4(cam.projection_matrix) * Mat4(cam.view_matrix)).Inverse();
    const Vec3 nearPt = invVP.TransformPoint({ndcX, ndcY, -1.0f});
    const Vec3 farPt  = invVP.TransformPoint({ndcX, ndcY,  1.0f});
    const Vec3 dir = (farPt - nearPt).Normalized();
    if (dir.LengthSq() < 1e-8f)
        return false;
    outRay.origin = nearPt;
    outRay.direction = dir;
    return true;
}

float WorldUnitsPerPixel(const ClayViewportCamera& cam, Vec3 worldPos) noexcept {
    Vec2 sp;
    if (!ProjectWorldToScreen(cam, worldPos, sp))
        return 0.01f;
    Ray r0, r1;
    if (!ScreenToRay(cam, sp.x, sp.y, r0) || !ScreenToRay(cam, sp.x + 1.0f, sp.y, r1))
        return 0.01f;
    const Vec3 fwd = CameraForward(cam);
    Vec3 p0, p1;
    if (RayIntersectPlane(r0, worldPos, fwd, p0) && RayIntersectPlane(r1, worldPos, fwd, p1)) {
        const float d = Distance(p0, p1);
        if (std::isfinite(d) && d > 1e-7f) return d;
    }
    return 0.01f;
}

Vec3 CameraForward(const ClayViewportCamera& cam) noexcept {
    const Vec3 cf(cam.camera_forward);
    if (cf.LengthSq() > 1e-6f)
        return cf.Normalized();
    const Mat4 view(cam.view_matrix);
    return NormalizeOr({-view.m[2], -view.m[6], -view.m[10]}, {0.0f, 0.0f, -1.0f});
}

bool JsonReadVec3(const Json& val, Vec3& out) noexcept {
    if (!val.IsArray() || val.Size() != 3u)
        return false;
    const auto& arr = val.AsArray();
    for (size_t i = 0; i < 3u; ++i) {
        if (!arr[i].IsNumber())
            return false;
        const double d = arr[i].AsDouble();
        if (!std::isfinite(d))
            return false;
    }
    out = {
        static_cast<float>(arr[0].AsDouble()),
        static_cast<float>(arr[1].AsDouble()),
        static_cast<float>(arr[2].AsDouble()),
    };
    return true;
}

std::vector<uint32_t> JsonReadUint32Array(const Json* val) {
    std::vector<uint32_t> out;
    if (!val || !val->IsArray())
        return out;
    const auto& arr = val->AsArray();
    out.reserve(arr.size());
    for (const Json& item : arr) {
        if (item.IsNumber()) {
            const double d = item.AsDouble();
            if (std::isfinite(d) && d >= 0.0 && d <= static_cast<double>(std::numeric_limits<uint32_t>::max())) {
                out.push_back(static_cast<uint32_t>(std::llround(d)));
            }
        }
    }
    return out;
}

Json Vec3ToJson(Vec3 v) {
    return Json::Array({v.x, v.y, v.z});
}

// =============================================================================
// Global M2 Host Runtime Access
// =============================================================================

M2Runtime& GetM2Runtime() noexcept {
    static M2Runtime runtime;
    return runtime;
}

const clay::ext::HostContext& GetM2Host() noexcept {
    return GetM2Runtime().host;
}

// =============================================================================
// M2MeshSnapshot Implementation
// =============================================================================

std::optional<uint32_t> M2MeshSnapshot::FindDenseVertex(uint32_t stableVertexId) const noexcept {
    const auto it = denseVertexById.find(stableVertexId);
    if (it == denseVertexById.end()) return std::nullopt;
    return it->second;
}

std::optional<uint32_t> M2MeshSnapshot::FindDenseFace(uint32_t stableFaceId) const noexcept {
    const auto it = denseFaceById.find(stableFaceId);
    if (it == denseFaceById.end()) return std::nullopt;
    return it->second;
}

uint32_t M2MeshSnapshot::StableVertexId(uint32_t denseVertex) const noexcept {
    return denseVertex < denseVertexIds.size() ? denseVertexIds[denseVertex] : kInvalidId;
}

uint32_t M2MeshSnapshot::StableFaceId(uint32_t denseFace) const noexcept {
    return denseFace < denseFaceIds.size() ? denseFaceIds[denseFace] : kInvalidId;
}

bool M2MeshSnapshot::IsVertexVisibleDense(uint32_t denseVertex) const noexcept {
    if (denseVertex >= localPositions.size()) return false;
    if (vertexVisible.empty()) return true;
    return denseVertex < vertexVisible.size() && vertexVisible[denseVertex] != 0u;
}

bool M2MeshSnapshot::IsFaceVisibleDense(uint32_t denseFace) const noexcept {
    if (denseFace >= faces.size()) return false;
    if (vertexVisible.empty()) return true;
    for (uint32_t v : faces[denseFace]) {
        if (!IsVertexVisibleDense(v)) return false;
    }
    return true;
}

bool M2MeshSnapshot::IsEdgeLockedDense(uint32_t denseA, uint32_t denseB) const noexcept {
    return lockedDenseEdges.contains(PackEdgeKey(denseA, denseB));
}

bool M2MeshSnapshot::HasEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept {
    return edgeFaces.contains(PackEdgeKey(denseA, denseB));
}

bool M2MeshSnapshot::IsBoundaryEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept {
    const auto it = edgeFaces.find(PackEdgeKey(denseA, denseB));
    return it != edgeFaces.end() && it->second.size() == 1u;
}

bool M2MeshSnapshot::IsBoundaryVertexDense(uint32_t denseV) const noexcept {
    if (denseV >= vertexNeighbors.size()) return false;
    for (uint32_t nb : vertexNeighbors[denseV]) {
        if (IsBoundaryEdgeDense(denseV, nb)) return true;
    }
    return vertexFaces[denseV].empty();
}

std::span<const uint32_t> M2MeshSnapshot::FacesOfEdgeDense(uint32_t denseA, uint32_t denseB) const noexcept {
    const auto it = edgeFaces.find(PackEdgeKey(denseA, denseB));
    if (it == edgeFaces.end()) return {};
    return it->second;
}

Vec3 M2MeshSnapshot::FaceNormalLocal(uint32_t denseFace) const noexcept {
    if (denseFace >= faces.size() || faces[denseFace].size() < 3u)
        return {0.0f, 1.0f, 0.0f};
    const auto& ring = faces[denseFace];
    Vec3 n{};
    for (size_t i = 0; i < ring.size(); ++i) {
        const Vec3& a = localPositions[ring[i]];
        const Vec3& b = localPositions[ring[(i + 1u) % ring.size()]];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return NormalizeOr(n, {0.0f, 1.0f, 0.0f});
}

Vec3 M2MeshSnapshot::FaceNormalWorld(uint32_t denseFace) const noexcept {
    if (denseFace >= faces.size() || faces[denseFace].size() < 3u)
        return {0.0f, 1.0f, 0.0f};
    const auto& ring = faces[denseFace];
    Vec3 n{};
    for (size_t i = 0; i < ring.size(); ++i) {
        const Vec3& a = worldPositions[ring[i]];
        const Vec3& b = worldPositions[ring[(i + 1u) % ring.size()]];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return NormalizeOr(n, {0.0f, 1.0f, 0.0f});
}

Vec3 M2MeshSnapshot::FaceCenterWorld(uint32_t denseFace) const noexcept {
    if (denseFace >= faces.size() || faces[denseFace].empty())
        return {};
    Vec3 sum{};
    for (uint32_t v : faces[denseFace]) sum += worldPositions[v];
    return sum * (1.0f / static_cast<float>(faces[denseFace].size()));
}

M2MeshSnapshot::RayHit M2MeshSnapshot::Raycast(const Ray& worldRay, bool cullBackface, bool respectVisibility) const {
    RayHit best;
    if (!Valid()) return best;

    for (uint32_t f = 0; f < FaceCount(); ++f) {
        if (respectVisibility && !IsFaceVisibleDense(f))
            continue;
        const auto& ring = faces[f];
        if (ring.size() < 3u)
            continue;
        const Vec3 p0 = worldPositions[ring[0]];
        for (size_t k = 1u; k + 1u < ring.size(); ++k) {
            const Vec3 p1 = worldPositions[ring[k]];
            const Vec3 p2 = worldPositions[ring[k + 1u]];
            float t = 0.0f, u = 0.0f, v = 0.0f;
            if (RayIntersectTriangle(worldRay, p0, p1, p2, t, u, v, cullBackface) && t < best.distance) {
                best.hit = true;
                best.distance = t;
                best.denseFace = f;
                best.worldPoint = worldRay.origin + worldRay.direction * t;
                best.localPoint = invWorldTransform.TransformPoint(best.worldPoint);
                best.worldNormal = NormalizeOr((p1 - p0).Cross(p2 - p0), FaceNormalWorld(f));
            }
        }
    }
    return best;
}

bool LoadMeshSnapshot(const clay::ext::HostContext& host,
                      const std::string& primPath,
                      M2MeshSnapshot& outSnapshot,
                      bool loadVisibility,
                      bool loadLockedEdges,
                      bool evaluated) {
    outSnapshot = {};
    if (primPath.empty()) return false;

    clay::ext::MeshEdit meshEdit(host);
    if (!meshEdit) return false;

    auto indexedRes = meshEdit.ReadMeshTopology(primPath.c_str(), evaluated, nullptr);
    if (!indexedRes || indexedRes->positions.empty())
        return false;
    const auto& indexed = *indexedRes;

    outSnapshot.primPath = primPath;
    outSnapshot.topologyRevision = indexed.topologyRevision;
    outSnapshot.positionRevision = indexed.positionRevision;
    outSnapshot.attributeRevision = indexed.attributeRevision;

    clay::ext::Scene scene(host);
    if (scene) {
        if (auto wm = scene.GetWorldMatrix(nullptr, primPath.c_str(), true))
            outSnapshot.worldTransform = *wm;
    }
    outSnapshot.invWorldTransform = outSnapshot.worldTransform.Inverse();

    const size_t vCount = indexed.positions.size();
    outSnapshot.localPositions.resize(vCount);
    outSnapshot.worldPositions.resize(vCount);
    outSnapshot.denseVertexIds.resize(vCount);
    outSnapshot.denseVertexById.reserve(vCount);
    for (size_t i = 0; i < vCount; ++i) {
        const Vec3 lp = indexed.positions[i];
        outSnapshot.localPositions[i] = lp;
        outSnapshot.worldPositions[i] = outSnapshot.worldTransform.TransformPoint(lp);
        const uint32_t stableId = (i < indexed.denseVertexIds.size())
            ? indexed.denseVertexIds[i]
            : static_cast<uint32_t>(i);
        outSnapshot.denseVertexIds[i] = stableId;
        outSnapshot.denseVertexById[stableId] = static_cast<uint32_t>(i);
    }

    const size_t fCount = indexed.faceVertexCounts.size();
    outSnapshot.faces.resize(fCount);
    outSnapshot.denseFaceIds.resize(fCount);
    outSnapshot.denseFaceById.reserve(fCount);
    outSnapshot.vertexFaces.resize(vCount);
    outSnapshot.vertexNeighbors.resize(vCount);

    size_t cursor = 0u;
    for (size_t f = 0; f < fCount; ++f) {
        const uint32_t cnt = indexed.faceVertexCounts[f];
        const uint32_t stableFaceId = (f < indexed.denseFaceIds.size())
            ? indexed.denseFaceIds[f]
            : static_cast<uint32_t>(f);
        outSnapshot.denseFaceIds[f] = stableFaceId;
        outSnapshot.denseFaceById[stableFaceId] = static_cast<uint32_t>(f);

        auto& ring = outSnapshot.faces[f];
        if (cursor + cnt <= indexed.faceVertexIndices.size()) {
            ring.reserve(cnt);
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint32_t vi = indexed.faceVertexIndices[cursor + k];
                if (vi < vCount) {
                    ring.push_back(vi);
                    outSnapshot.vertexFaces[vi].push_back(static_cast<uint32_t>(f));
                }
            }
        }
        cursor += cnt;

        const size_t m = ring.size();
        for (size_t k = 0; k < m; ++k) {
            const uint32_t a = ring[k];
            const uint32_t b = ring[(k + 1u) % m];
            if (a == b) continue;
            const uint64_t eKey = PackEdgeKey(a, b);
            auto& ef = outSnapshot.edgeFaces[eKey];
            if (std::find(ef.begin(), ef.end(), static_cast<uint32_t>(f)) == ef.end())
                ef.push_back(static_cast<uint32_t>(f));
        }
    }

    for (const auto& [eKey, _] : outSnapshot.edgeFaces) {
        const auto [a, b] = UnpackEdgeKey(eKey);
        outSnapshot.vertexNeighbors[a].push_back(b);
        outSnapshot.vertexNeighbors[b].push_back(a);
    }

    if (loadVisibility || loadLockedEdges) {
        auto sessRes = meshEdit.BeginEdit(
            primPath.c_str(),
            "M2ReadQuery",
            CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
            CLAY_MESH_RENDER_NONE);
        if (sessRes) {
            auto& sess = *sessRes;
            if (loadVisibility && !outSnapshot.denseVertexIds.empty()) {
                if (auto visRes = sess.GetVertexVisibility(outSnapshot.denseVertexIds))
                    outSnapshot.vertexVisible = std::move(*visRes);
            }
            if (loadLockedEdges) {
                if (auto lockedRes = sess.GetLockedEdges()) {
                    for (const auto& p : lockedRes->denseVertexPairs) {
                        outSnapshot.lockedDenseEdges.insert(PackEdgeKey(p.a, p.b));
                    }
                }
            }
            sess.Cancel();
        }
    }

    return true;
}

// =============================================================================
// Scene / Selection Helpers
// =============================================================================

bool IsMeshPrim(const clay::ext::HostContext& host, const std::string& primPath) {
    if (primPath.empty()) return false;
    clay::ext::Scene scene(host);
    if (!scene) return false;
    if (scene.HasSourceMesh(nullptr, primPath.c_str()))
        return true;
    auto h = scene.FindPrim(nullptr, primPath.c_str());
    if (!h) return false;
    auto typeId = scene.GetPrimTypeId(nullptr, *h);
    return typeId && (*typeId == "mesh" || *typeId == "Mesh");
}

std::string ResolveActiveMeshPrimPath(const clay::ext::HostContext& host) {
    clay::ext::Selection sel(host);
    if (!sel) return {};
    const std::string active = sel.ActiveObject();
    if (!active.empty() && IsMeshPrim(host, active))
        return active;
    for (const std::string& path : sel.SelectedObjects()) {
        if (IsMeshPrim(host, path))
            return path;
    }
    return {};
}

std::vector<std::string> CollectSelectedMeshPrimPaths(const clay::ext::HostContext& host) {
    std::vector<std::string> out;
    clay::ext::Selection sel(host);
    if (!sel) return out;
    std::unordered_set<std::string> seen;
    for (const std::string& p : sel.SelectedObjects()) {
        if (seen.insert(p).second && IsMeshPrim(host, p))
            out.push_back(p);
    }
    const std::string active = sel.ActiveObject();
    if (!active.empty() && seen.insert(active).second && IsMeshPrim(host, active))
        out.push_back(active);
    return out;
}

namespace {
void CollectVisibleMeshesRec(const clay::ext::HostContext& host,
                             const clay::ext::Scene& scene,
                             const char* parentPath,
                             const std::string& excludePath,
                             std::vector<std::string>& out) {
    auto childrenRes = scene.ListChildren(nullptr, parentPath);
    if (!childrenRes)
        return;
    for (const std::string& child : *childrenRes) {
        if (child != excludePath &&
            scene.IsVisibleInHierarchy(nullptr, child.c_str()) &&
            scene.IsPrimVisibleInIsolation(nullptr, child.c_str()) &&
            IsMeshPrim(host, child)) {
            out.push_back(child);
        }
        CollectVisibleMeshesRec(host, scene, child.c_str(), excludePath, out);
    }
}
} // namespace

std::vector<std::string> CollectAllVisibleMeshPrimPaths(const clay::ext::HostContext& host,
                                                        const std::string& excludePath) {
    std::vector<std::string> out;
    clay::ext::Scene scene(host);
    if (!scene) return out;
    CollectVisibleMeshesRec(host, scene, nullptr, excludePath, out);
    return out;
}

std::string LeafNameOfPath(std::string_view path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string_view::npos ? std::string(path) : std::string(path.substr(slash + 1u));
}

std::vector<std::pair<uint32_t, uint32_t>> ResolveSelectedEdgeVertexPairs(
    const clay::ext::HostContext& host,
    const std::string& primPath,
    const std::vector<uint32_t>& stableEdgeIds) {
    std::vector<std::pair<uint32_t, uint32_t>> pairs;
    if (primPath.empty() || stableEdgeIds.empty()) return pairs;
    clay::ext::MeshEdit meshEdit(host);
    if (!meshEdit) return pairs;

    auto sessRes = meshEdit.BeginEdit(
        primPath.c_str(),
        "M2EdgeQuery",
        CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
        CLAY_MESH_RENDER_NONE);
    if (!sessRes)
        return pairs;

    auto& sess = *sessRes;
    pairs.reserve(stableEdgeIds.size());
    for (uint32_t edgeId : stableEdgeIds) {
        if (auto verts = sess.GetEdgeVertices(edgeId)) {
            if (verts->a != kInvalidId && verts->b != kInvalidId)
                pairs.emplace_back(verts->a, verts->b);
        }
    }
    sess.Cancel();
    return pairs;
}

bool IntersectConstructionPlane(const clay::ext::HostContext& host,
                                const ClayViewportCamera& cam,
                                const Ray& ray,
                                Vec3& outWorldPoint,
                                Vec3* outPlaneNormal) {
    if (HasValidCamera(cam) && cam.is_orthographic != CLAY_FALSE) {
        const Vec3 fwd = CameraForward(cam);
        const Vec3 normal = (-fwd).Normalized();
        if (outPlaneNormal) *outPlaneNormal = normal;
        if (RayIntersectPlane(ray, {0.0f, 0.0f, 0.0f}, normal, outWorldPoint))
            return true;
        const float signedDist = ray.origin.Dot(normal);
        outWorldPoint = ray.origin - normal * signedDist;
        return true;
    }

    Vec3 upAxis{0.0f, 1.0f, 0.0f};
    clay::ext::Scene scene(host);
    if (scene) {
        if (auto settings = scene.GetStageSettings(nullptr)) {
            if (settings->upAxis == CLAY_UP_AXIS_Z) upAxis = {0.0f, 0.0f, 1.0f};
        }
    }
    if (outPlaneNormal) *outPlaneNormal = upAxis;
    if (RayIntersectPlane(ray, {0.0f, 0.0f, 0.0f}, upAxis, outWorldPoint))
        return true;

    const Vec3 viewNormal = (-CameraForward(cam)).Normalized();
    if (outPlaneNormal) *outPlaneNormal = viewNormal;
    if (RayIntersectPlane(ray, {0.0f, 0.0f, 0.0f}, viewNormal, outWorldPoint))
        return true;
    outWorldPoint = ray.origin + ray.direction * 5.0f;
    return true;
}

// =============================================================================
// Overlay Drawing Helpers
// =============================================================================

void DrawScreenLine(const clay::ext::OverlayDrawer& drawer,
                    const char* channel,
                    Vec2 a,
                    Vec2 b,
                    Color4 color,
                    float thickness) {
    drawer.Line(channel, Vec3{a.x, a.y, 0.0f}, Vec3{b.x, b.y, 0.0f}, color, thickness);
}

void DrawScreenCircle(const clay::ext::OverlayDrawer& drawer,
                      const char* channel,
                      Vec2 center,
                      float radiusPx,
                      Color4 color,
                      float thickness,
                      int segments) {
    const int segs = std::max(8, segments);
    std::vector<ClayVec3> pts;
    pts.reserve(static_cast<size_t>(segs));
    for (int i = 0; i < segs; ++i) {
        const float angle = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(segs);
        pts.push_back(ClayVec3{
            center.x + std::cos(angle) * radiusPx,
            center.y + std::sin(angle) * radiusPx,
            0.0f});
    }
    drawer.Polyline(channel, pts, true, color, thickness);
}

void DrawScreenRect(const clay::ext::OverlayDrawer& drawer,
                    const char* channel,
                    Vec2 center,
                    float halfSizePx,
                    Color4 color,
                    float thickness) {
    const ClayVec3 pts[4] = {
        {center.x - halfSizePx, center.y - halfSizePx, 0.0f},
        {center.x + halfSizePx, center.y - halfSizePx, 0.0f},
        {center.x + halfSizePx, center.y + halfSizePx, 0.0f},
        {center.x - halfSizePx, center.y + halfSizePx, 0.0f},
    };
    drawer.Polyline(channel, pts, true, color, thickness);
}

void DrawScreenDot(const clay::ext::OverlayDrawer& drawer,
                   const char* channel,
                   Vec2 center,
                   float sizePx,
                   Color4 color,
                   bool circle) {
    drawer.Point(channel, Vec3{center.x, center.y, 0.0f}, color, sizePx,
                 circle ? CLAY_OVERLAY_POINT_CIRCLE : CLAY_OVERLAY_POINT_SQUARE);
}

void ScreenPreviewBatch2D::AppendFilledCircle(Vec2 center, float radiusPx, Color4 color, int segments) {
    const int segs = std::max(8, segments);
    const ClayColor4 col = color;
    const ClayVec3 zeroNormal{0.0f, 0.0f, 0.0f};
    const ClayVec3 cPos{center.x, center.y, 0.0f};
    fillTriangles.reserve(fillTriangles.size() + static_cast<size_t>(segs) * 3u);
    for (int i = 0; i < segs; ++i) {
        const float a0 = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(segs);
        const float a1 = (2.0f * kPi * static_cast<float>(i + 1)) / static_cast<float>(segs);
        const ClayVec3 p0{center.x + std::cos(a0) * radiusPx, center.y + std::sin(a0) * radiusPx, 0.0f};
        const ClayVec3 p1{center.x + std::cos(a1) * radiusPx, center.y + std::sin(a1) * radiusPx, 0.0f};
        fillTriangles.push_back({cPos, zeroNormal, col});
        fillTriangles.push_back({p0, zeroNormal, col});
        fillTriangles.push_back({p1, zeroNormal, col});
    }
}

void ScreenPreviewBatch2D::AppendCircleOutline(Vec2 center, float radiusPx, Color4 color, int segments) {
    const int segs = std::max(8, segments);
    lines.reserve(lines.size() + static_cast<size_t>(segs));
    for (int i = 0; i < segs; ++i) {
        const float a0 = (2.0f * kPi * static_cast<float>(i)) / static_cast<float>(segs);
        const float a1 = (2.0f * kPi * static_cast<float>(i + 1)) / static_cast<float>(segs);
        const Vec2 p0{center.x + std::cos(a0) * radiusPx, center.y + std::sin(a0) * radiusPx};
        const Vec2 p1{center.x + std::cos(a1) * radiusPx, center.y + std::sin(a1) * radiusPx};
        lines.emplace_back(p0, p1, color);
    }
}

void ScreenPreviewBatch2D::AppendLine(Vec2 a, Vec2 b, Color4 color) {
    lines.emplace_back(a, b, color);
}

void ScreenPreviewBatch2D::AppendTriangle(Vec2 a, Vec2 b, Vec2 c, Color4 color) {
    const ClayColor4 col = color;
    const ClayVec3 zeroNormal{0.0f, 0.0f, 0.0f};
    fillTriangles.push_back({ClayVec3{a.x, a.y, 0.0f}, zeroNormal, col});
    fillTriangles.push_back({ClayVec3{b.x, b.y, 0.0f}, zeroNormal, col});
    fillTriangles.push_back({ClayVec3{c.x, c.y, 0.0f}, zeroNormal, col});
}

void ScreenPreviewBatch2D::AppendPreviewPoint(Vec2 center, PreviewPointState state, float timeSeconds) {
    Color4 fill = Rgba8(117, 216, 240, 195);
    Color4 outline = Rgba8(145, 240, 192, 245);
    float radius = 7.0f;
    switch (state) {
        case PreviewPointState::Free:
            fill = Rgba8(117, 216, 240, 195);
            outline = Rgba8(145, 240, 192, 245);
            radius = 5.75f;
            break;
        case PreviewPointState::Welded:
            fill = Rgba8(247, 200, 95, 220);
            outline = Rgba8(240, 228, 208, 255);
            radius = 7.0f;
            break;
        case PreviewPointState::Active:
            fill = Rgba8(216, 106, 50, 215);
            outline = Rgba8(247, 200, 95, 255);
            radius = 7.0f;
            break;
        case PreviewPointState::Hovered:
            fill = Rgba8(145, 240, 192, 180);
            outline = Rgba8(240, 228, 208, 255);
            radius = 7.0f;
            break;
        case PreviewPointState::WeldTarget: {
            fill = Rgba8(145, 240, 192, 80);
            outline = Rgba8(145, 240, 192, 245);
            float pulse = 0.0f;
            if (timeSeconds >= 0.0f) {
                pulse = 1.5f * std::sin(timeSeconds * 6.0f);
            }
            radius = 10.5f + pulse;
            break;
        }
        case PreviewPointState::Invalid:
            fill = Rgba8(255, 70, 70, 205);
            outline = Rgba8(255, 190, 190, 255);
            radius = 7.0f;
            break;
    }
    AppendFilledCircle(center, radius, fill);
    AppendCircleOutline(center, radius, outline);
}

void ScreenPreviewBatch2D::Submit(const clay::ext::OverlayDrawer& drawer,
                                  const char* channel,
                                  float lineThickness) const {
    if (!fillTriangles.empty()) {
        drawer.Triangles(channel, fillTriangles, false, 0.0f);
    }
    for (const auto& [a, b, col] : lines) {
        drawer.Line(channel, Vec3{a.x, a.y, 0.0f}, Vec3{b.x, b.y, 0.0f}, col, lineThickness);
    }
}

void DrawTwoSidedTriangles(const clay::ext::OverlayDrawer& drawer,
                           const char* channel,
                           std::span<const Vec3> triVertices,
                           Color4 fillColor,
                           float depthBias) {
    if (triVertices.size() < 3u) return;
    const size_t triCount = triVertices.size() / 3u;
    std::vector<ClayOverlayTriangleVertex> verts;
    verts.reserve(triCount * 6u);
    const ClayColor4 col = fillColor;
    for (size_t i = 0; i < triCount; ++i) {
        const Vec3 a = triVertices[i * 3u + 0u];
        const Vec3 b = triVertices[i * 3u + 1u];
        const Vec3 c = triVertices[i * 3u + 2u];
        const Vec3 n = NormalizeOr((b - a).Cross(c - a), {0.0f, 1.0f, 0.0f});
        const Vec3 nBack = -n;
        verts.push_back({a, n, col});
        verts.push_back({b, n, col});
        verts.push_back({c, n, col});
        verts.push_back({a, nBack, col});
        verts.push_back({c, nBack, col});
        verts.push_back({b, nBack, col});
    }
    drawer.Triangles(channel, verts, false, depthBias);
}

void DrawTwoSidedPolygonPreview(const clay::ext::OverlayDrawer& drawer,
                                const char* channel,
                                std::span<const Vec3> worldCorners,
                                Color4 fillColor,
                                Color4 wireColor,
                                float wireThickness,
                                bool drawWire) {
    if (worldCorners.size() >= 3u) {
        std::vector<std::array<uint32_t, 3>> tris;
        if (TriangulatePolygon3D(worldCorners, tris)) {
            std::vector<Vec3> triVerts;
            triVerts.reserve(tris.size() * 3u);
            for (const auto& t : tris) {
                triVerts.push_back(worldCorners[t[0]]);
                triVerts.push_back(worldCorners[t[1]]);
                triVerts.push_back(worldCorners[t[2]]);
            }
            DrawTwoSidedTriangles(drawer, channel, triVerts, fillColor, 0.0f);
        }
    }
    if (drawWire && worldCorners.size() >= 2u) {
        const size_t n = worldCorners.size();
        const size_t edgeCount = n >= 3u ? n : (n - 1u);
        for (size_t i = 0; i < edgeCount; ++i) {
            drawer.Line(channel, worldCorners[i], worldCorners[(i + 1u) % n], wireColor, wireThickness);
        }
    }
}

void RetainedLineBatch::Draw(const clay::ext::OverlayDrawer& drawer,
                             const ClayViewportCamera& cam,
                             const char* channel,
                             const char* resourceName,
                             std::span<const std::pair<Vec3, Vec3>> segments,
                             Color4 color,
                             float lineWidthPx) {
    if (segments.empty())
        return;

    if (drawer.AllowGpuResourceUpdates()) {
        auto& rt = GetM2Runtime();
        if (rt.initialized) {
            if (handle_ == CLAY_INVALID_HANDLE) {
                std::string ignoredErr;
                handle_ = rt.overlays.CreateRetainedGeometry(
                    rt.host, resourceName, CLAY_OVERLAY_TOPO_LINES, 3u, true, ignoredErr);
            }
            if (handle_ != CLAY_INVALID_HANDLE) {
                std::vector<float> pos;
                pos.reserve(segments.size() * 6u);
                for (const auto& [a, b] : segments) {
                    pos.push_back(a.x); pos.push_back(a.y); pos.push_back(a.z);
                    pos.push_back(b.x); pos.push_back(b.y); pos.push_back(b.z);
                }
                const uint32_t vertCount = static_cast<uint32_t>(segments.size() * 2u);
                ++revision_;
                bool ok = rt.overlays.UpdateRetainedGeometry(handle_, pos, {}, vertCount, revision_);
                if (!ok) {
                    rt.overlays.DestroyRetainedGeometry(handle_);
                    handle_ = CLAY_INVALID_HANDLE;
                    std::string ignoredErr;
                    handle_ = rt.overlays.CreateRetainedGeometry(
                        rt.host, resourceName, CLAY_OVERLAY_TOPO_LINES, 3u, true, ignoredErr);
                    if (handle_ != CLAY_INVALID_HANDLE) {
                        ok = rt.overlays.UpdateRetainedGeometry(handle_, pos, {}, vertCount, revision_);
                    }
                }
                if (ok) {
                    const Mat4 mvp = Mat4(cam.projection_matrix) * Mat4(cam.view_matrix);
                    ClayOverlayStyle style{};
                    style.struct_size = sizeof(ClayOverlayStyle);
                    style.color = color;
                    style.line_width_px = lineWidthPx;
                    style.blend_mode = CLAY_OVERLAY_BLEND_ALPHA;
                    style.write_depth = CLAY_FALSE;
                    style.depth_bias = -0.0005f;
                    drawer.DrawRetained(channel, handle_, mvp, &style);
                    return;
                }
            }
        }
    }

    for (const auto& [a, b] : segments) {
        drawer.Line(channel, a, b, color, lineWidthPx);
    }
}

void RetainedLineBatch::Release() noexcept {
    if (handle_ == CLAY_INVALID_HANDLE) return;
    auto& rt = GetM2Runtime();
    if (rt.initialized) {
        rt.overlays.DestroyRetainedGeometry(handle_);
    }
    handle_ = CLAY_INVALID_HANDLE;
}

double MonotonicSeconds() noexcept {
    using clock = std::chrono::steady_clock;
    static const auto start = clock::now();
    return std::chrono::duration<double>(clock::now() - start).count();
}

// =============================================================================
// Standard Tool Option Builders
// =============================================================================

clay::ext::ToolOptionValue MakeLabelOption(std::string id, std::string label, std::string value, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_LABEL;
    o.stringValue = std::move(value);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    return o;
}

clay::ext::ToolOptionValue MakeButtonOption(std::string id, std::string label, bool enabled, std::string value, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.stringValue = std::move(value);
    o.tooltip = std::move(tooltip);
    o.enabled = enabled;
    return o;
}

clay::ext::ToolOptionValue MakeToggleOption(std::string id, std::string label, bool val, bool persist, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = val;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    if (!persist) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

clay::ext::ToolOptionValue MakeIntOption(std::string id, std::string label, int32_t val, int32_t minV, int32_t maxV,
                                         int32_t defaultVal, bool persist, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_INT;
    o.intValue = val;
    o.minValue = static_cast<float>(minV);
    o.maxValue = static_cast<float>(maxV);
    o.defaultValue = static_cast<float>(defaultVal);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    if (!persist) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

clay::ext::ToolOptionValue MakeFloatOption(std::string id, std::string label, float val, float minV, float maxV,
                                           float defaultVal, float dragSpeed, bool clampMin, bool clampMax,
                                           bool persist, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_FLOAT;
    o.floatValue = val;
    o.minValue = minV;
    o.maxValue = maxV;
    o.defaultValue = defaultVal;
    o.dragSpeed = dragSpeed;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    if (!clampMin) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN;
    if (!clampMax) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    if (!persist) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

clay::ext::ToolOptionValue MakeEnumOption(std::string id, std::string label, std::string current,
                                          std::vector<std::string> choices, bool segmented, bool persist,
                                          std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_ENUM;
    o.stringValue = std::move(current);
    o.enumOptions = std::move(choices);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    if (segmented) o.optionFlags |= CLAY_TOOL_OPT_FLAG_SEGMENTED;
    if (!persist) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

clay::ext::ToolOptionValue MakeTextOption(std::string id, std::string label, std::string value,
                                          bool persist, std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TEXT;
    o.stringValue = std::move(value);
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    if (!persist) o.optionFlags |= CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

clay::ext::ToolOptionValue MakePrimReferenceOption(std::string id, std::string label, std::string value,
                                                   std::vector<std::string> candidates, bool enabled,
                                                   std::string tooltip) {
    clay::ext::ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_PRIM_REFERENCE;
    o.stringValue = std::move(value);
    o.enumOptions = std::move(candidates);
    o.tooltip = std::move(tooltip);
    o.enabled = enabled;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

} // namespace clay::mesh_modeling::m2
