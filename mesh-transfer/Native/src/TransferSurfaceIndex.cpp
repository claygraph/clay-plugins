#include "TransferSurfaceIndex.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace clay::transfer {
namespace {

bool RayIntersectsBox(const Ray& ray,
                      const BoundingBox3& box,
                      float maxDist,
                      float& outTMin) noexcept {
    if (!box.IsValid()) return false;
    float tmin = 0.0f;
    float tmax = maxDist;
    for (int axis = 0; axis < 3; ++axis) {
        const float o = ray.origin[axis];
        const float d = ray.direction[axis];
        const float bmin = box.min[axis];
        const float bmax = box.max[axis];
        if (std::fabs(d) <= 1.0e-12f) {
            if (o < bmin || o > bmax) return false;
        } else {
            const float invD = 1.0f / d;
            float t0 = (bmin - o) * invD;
            float t1 = (bmax - o) * invD;
            if (t0 > t1) std::swap(t0, t1);
            tmin = std::max(tmin, t0);
            tmax = std::min(tmax, t1);
            if (tmax < tmin) return false;
        }
    }
    outTMin = tmin;
    return true;
}

bool RaycastTriangle(const Ray& ray,
                     const IndexedTriangle& tri,
                     float maxDist,
                     float& outDist,
                     Vec3& outBary) noexcept {
    const Vec3& a = tri.positions[0];
    const Vec3& b = tri.positions[1];
    const Vec3& c = tri.positions[2];
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 pvec = ray.direction.Cross(e2);
    const float det = e1.Dot(pvec);
    if (std::fabs(det) <= 1.0e-12f) return false;
    const float invDet = 1.0f / det;
    const Vec3 tvec = ray.origin - a;
    const float u = tvec.Dot(pvec) * invDet;
    if (u < -1.0e-6f || u > 1.0f + 1.0e-6f) return false;
    const Vec3 qvec = tvec.Cross(e1);
    const float v = ray.direction.Dot(qvec) * invDet;
    if (v < -1.0e-6f || u + v > 1.0f + 1.0e-6f) return false;
    const float t = e2.Dot(qvec) * invDet;
    if (t < 0.0f || t >= maxDist) return false;

    const float cu = std::clamp(u, 0.0f, 1.0f);
    const float cv = std::clamp(v, 0.0f, 1.0f - cu);
    const float cw = std::max(0.0f, 1.0f - cu - cv);
    outDist = t;
    outBary = {cw, cu, cv};
    return true;
}

// Christer Ericson, Real-Time Collision Detection, Section 5.1.5.
Vec3 ClosestPointOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c, Vec3& outBary) noexcept {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const float d1 = ab.Dot(ap);
    const float d2 = ac.Dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f) {
        outBary = {1.0f, 0.0f, 0.0f};
        return a;
    }

    const Vec3 bp = p - b;
    const float d3 = ab.Dot(bp);
    const float d4 = ac.Dot(bp);
    if (d3 >= 0.0f && d4 <= d3) {
        outBary = {0.0f, 1.0f, 0.0f};
        return b;
    }

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float denom = d1 - d3;
        const float v = denom > 1.0e-20f ? (d1 / denom) : 0.0f;
        outBary = {1.0f - v, v, 0.0f};
        return a + ab * v;
    }

    const Vec3 cp = p - c;
    const float d5 = ab.Dot(cp);
    const float d6 = ac.Dot(cp);
    if (d6 >= 0.0f && d5 <= d6) {
        outBary = {0.0f, 0.0f, 1.0f};
        return c;
    }

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float denom = d2 - d6;
        const float w = denom > 1.0e-20f ? (d2 / denom) : 0.0f;
        outBary = {1.0f - w, 0.0f, w};
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float denom = (d4 - d3) + (d5 - d6);
        const float w = denom > 1.0e-20f ? ((d4 - d3) / denom) : 0.0f;
        outBary = {0.0f, 1.0f - w, w};
        return b + (c - b) * w;
    }

    const float denomSum = va + vb + vc;
    if (denomSum <= 1.0e-20f) {
        outBary = {1.0f, 0.0f, 0.0f};
        return a;
    }
    const float invDenom = 1.0f / denomSum;
    const float v = vb * invDenom;
    const float w = vc * invDenom;
    outBary = {1.0f - v - w, v, w};
    return a + ab * v + ac * w;
}

} // namespace

bool TriangleSurfaceIndex::Build(std::span<const float> vertices,
                                 const std::vector<std::vector<int>>& faces) {
    triangles_.clear();
    orderedIndices_.clear();
    nodes_.clear();

    const size_t vertCount = vertices.size() / 3u;
    if (vertCount == 0u || faces.empty())
        return false;

    std::vector<MeshTriangleIndices> faceTris;
    for (size_t f = 0; f < faces.size(); ++f) {
        const auto& poly = faces[f];
        if (poly.size() < 3u) continue;
        TriangulatePolygon(poly, vertices, faceTris);
        for (const auto& t : faceTris) {
            if (t[0] < 0 || t[1] < 0 || t[2] < 0 ||
                static_cast<size_t>(t[0]) >= vertCount ||
                static_cast<size_t>(t[1]) >= vertCount ||
                static_cast<size_t>(t[2]) >= vertCount) {
                continue;
            }
            IndexedTriangle tri;
            tri.faceIndex = static_cast<int>(f);
            tri.vertices = t;
            for (size_t k = 0; k < 3u; ++k) {
                const size_t o = static_cast<size_t>(t[k]) * 3u;
                tri.positions[k] = {vertices[o], vertices[o + 1u], vertices[o + 2u]};
                tri.bounds.Expand(tri.positions[k]);
            }
            const Vec3 area = (tri.positions[1] - tri.positions[0])
                                  .Cross(tri.positions[2] - tri.positions[0]);
            tri.normal = area.LengthSq() > 1.0e-18f ? SafeNormalize(area) : Vec3{0.0f, 1.0f, 0.0f};
            tri.centroid = (tri.positions[0] + tri.positions[1] + tri.positions[2]) * (1.0f / 3.0f);
            triangles_.push_back(tri);
        }
    }
    if (triangles_.empty())
        return false;

    orderedIndices_.resize(triangles_.size());
    std::iota(orderedIndices_.begin(), orderedIndices_.end(), 0);
    nodes_.reserve(triangles_.size() * 2u);
    BuildNode(orderedIndices_, 0, static_cast<int>(orderedIndices_.size()));
    return true;
}

int TriangleSurfaceIndex::BuildNode(std::vector<int>& order, int begin, int end) {
    const int nodeIdx = static_cast<int>(nodes_.size());
    nodes_.emplace_back();

    BoundingBox3 bounds;
    BoundingBox3 centroidBounds;
    for (int i = begin; i < end; ++i) {
        const auto& tri = triangles_[static_cast<size_t>(order[static_cast<size_t>(i)])];
        bounds.Expand(tri.bounds);
        centroidBounds.Expand(tri.centroid);
    }

    const int count = end - begin;
    if (count <= 4) {
        nodes_[static_cast<size_t>(nodeIdx)].bounds = bounds;
        nodes_[static_cast<size_t>(nodeIdx)].first = begin;
        nodes_[static_cast<size_t>(nodeIdx)].count = count;
        return nodeIdx;
    }

    const Vec3 extent = centroidBounds.Extent();
    int axis = 0;
    if (extent.y > extent.x && extent.y >= extent.z) axis = 1;
    else if (extent.z > extent.x && extent.z > extent.y) axis = 2;

    const int mid = begin + count / 2;
    std::nth_element(
        order.begin() + begin,
        order.begin() + mid,
        order.begin() + end,
        [&](int a, int b) {
            return triangles_[static_cast<size_t>(a)].centroid[axis] <
                   triangles_[static_cast<size_t>(b)].centroid[axis];
        });

    const int left = BuildNode(order, begin, mid);
    const int right = BuildNode(order, mid, end);
    nodes_[static_cast<size_t>(nodeIdx)].bounds = bounds;
    nodes_[static_cast<size_t>(nodeIdx)].left = left;
    nodes_[static_cast<size_t>(nodeIdx)].right = right;
    nodes_[static_cast<size_t>(nodeIdx)].count = 0;
    return nodeIdx;
}

std::optional<TriangleSurfacePoint> TriangleSurfaceIndex::Raycast(const Ray& ray) const {
    if (!IsBuilt()) return std::nullopt;
    float bestDist = std::numeric_limits<float>::infinity();
    int bestTri = -1;
    Vec3 bestBary{};

    std::array<int, 128> stack{};
    int sp = 0;
    float rootT = 0.0f;
    if (!RayIntersectsBox(ray, nodes_[0].bounds, bestDist, rootT))
        return std::nullopt;
    stack[sp++] = 0;

    while (sp > 0) {
        const BvhNode& node = nodes_[static_cast<size_t>(stack[--sp])];
        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const int triIdx = orderedIndices_[static_cast<size_t>(node.first + i)];
                float t = 0.0f;
                Vec3 bary{};
                if (RaycastTriangle(ray, triangles_[static_cast<size_t>(triIdx)], bestDist, t, bary)) {
                    bestDist = t;
                    bestTri = triIdx;
                    bestBary = bary;
                }
            }
            continue;
        }
        float tLeft = 0.0f, tRight = 0.0f;
        const bool hitLeft = node.left >= 0 &&
            RayIntersectsBox(ray, nodes_[static_cast<size_t>(node.left)].bounds, bestDist, tLeft);
        const bool hitRight = node.right >= 0 &&
            RayIntersectsBox(ray, nodes_[static_cast<size_t>(node.right)].bounds, bestDist, tRight);
        if (hitLeft && hitRight) {
            if (tLeft < tRight) {
                if (sp + 2 <= static_cast<int>(stack.size())) {
                    stack[sp++] = node.right;
                    stack[sp++] = node.left;
                }
            } else {
                if (sp + 2 <= static_cast<int>(stack.size())) {
                    stack[sp++] = node.left;
                    stack[sp++] = node.right;
                }
            }
        } else if (hitLeft && sp < static_cast<int>(stack.size())) {
            stack[sp++] = node.left;
        } else if (hitRight && sp < static_cast<int>(stack.size())) {
            stack[sp++] = node.right;
        }
    }

    if (bestTri < 0) return std::nullopt;
    const IndexedTriangle& tri = triangles_[static_cast<size_t>(bestTri)];
    TriangleSurfacePoint hit;
    hit.point = tri.positions[0] * bestBary.x +
                tri.positions[1] * bestBary.y +
                tri.positions[2] * bestBary.z;
    hit.normal = tri.normal;
    hit.barycentric = bestBary;
    hit.distance = bestDist;
    hit.triangleIndex = bestTri;
    hit.faceIndex = tri.faceIndex;
    hit.triangle = tri.vertices;
    return hit;
}

std::optional<TriangleSurfacePoint> TriangleSurfaceIndex::FindClosestPoint(
    Vec3 query,
    float maxDistance) const {
    if (!IsBuilt()) return std::nullopt;

    float bestDistSq = (std::isfinite(maxDistance) && maxDistance < 1.0e18f)
        ? (maxDistance * maxDistance)
        : std::numeric_limits<float>::infinity();
    int bestTri = -1;
    Vec3 bestPoint{};
    Vec3 bestBary{};

    std::array<int, 128> stack{};
    int sp = 0;
    if (DistanceSqToPoint(nodes_[0].bounds, query) > bestDistSq)
        return std::nullopt;
    stack[sp++] = 0;

    while (sp > 0) {
        const BvhNode& node = nodes_[static_cast<size_t>(stack[--sp])];
        if (DistanceSqToPoint(node.bounds, query) > bestDistSq)
            continue;
        if (node.count > 0) {
            for (int i = 0; i < node.count; ++i) {
                const int triIdx = orderedIndices_[static_cast<size_t>(node.first + i)];
                const IndexedTriangle& tri = triangles_[static_cast<size_t>(triIdx)];
                Vec3 bary{};
                const Vec3 pt = ClosestPointOnTriangle(
                    query, tri.positions[0], tri.positions[1], tri.positions[2], bary);
                const float dSq = clay::ext::DistanceSq(query, pt);
                if (dSq < bestDistSq ||
                    (dSq == bestDistSq && (bestTri < 0 || triIdx < bestTri))) {
                    bestDistSq = dSq;
                    bestTri = triIdx;
                    bestPoint = pt;
                    bestBary = bary;
                }
            }
            continue;
        }
        const float dLeft = node.left >= 0
            ? DistanceSqToPoint(nodes_[static_cast<size_t>(node.left)].bounds, query)
            : std::numeric_limits<float>::infinity();
        const float dRight = node.right >= 0
            ? DistanceSqToPoint(nodes_[static_cast<size_t>(node.right)].bounds, query)
            : std::numeric_limits<float>::infinity();
        const bool okLeft = dLeft <= bestDistSq;
        const bool okRight = dRight <= bestDistSq;
        if (okLeft && okRight) {
            if (dLeft < dRight) {
                if (sp + 2 <= static_cast<int>(stack.size())) {
                    stack[sp++] = node.right;
                    stack[sp++] = node.left;
                }
            } else {
                if (sp + 2 <= static_cast<int>(stack.size())) {
                    stack[sp++] = node.left;
                    stack[sp++] = node.right;
                }
            }
        } else if (okLeft && sp < static_cast<int>(stack.size())) {
            stack[sp++] = node.left;
        } else if (okRight && sp < static_cast<int>(stack.size())) {
            stack[sp++] = node.right;
        }
    }

    if (bestTri < 0) return std::nullopt;
    const IndexedTriangle& tri = triangles_[static_cast<size_t>(bestTri)];
    TriangleSurfacePoint hit;
    hit.point = bestPoint;
    hit.normal = tri.normal;
    hit.barycentric = bestBary;
    hit.distance = std::sqrt(std::max(0.0f, bestDistSq));
    hit.triangleIndex = bestTri;
    hit.faceIndex = tri.faceIndex;
    hit.triangle = tri.vertices;
    return hit;
}

} // namespace clay::transfer
