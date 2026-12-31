#include "BVH.h"
#include <algorithm>
#include <cassert>
#include <cfloat>
#include <cstring>

namespace clay::Geometry {

static constexpr int kLeafMaxTris = 6;
static constexpr int kMaxDepth    = 64;
static constexpr int kSAHBins     = 32;

void TriangleBVH::Build(const float* verts, const int* tris, int triCount)
{
    nodes_.clear();
    winding_.clear();
    triIds_.clear();
    tA_.clear(); tB_.clear(); tC_.clear();
    bounds_ = AABB{};

    if (triCount == 0) return;

    tA_.resize(static_cast<size_t>(triCount) * 3);
    tB_.resize(static_cast<size_t>(triCount) * 3);
    tC_.resize(static_cast<size_t>(triCount) * 3);

    for (int i = 0; i < triCount; ++i) {
        int ia = tris[i*3+0], ib = tris[i*3+1], ic = tris[i*3+2];

        tA_[i*3+0] = verts[ia*3+0]; tA_[i*3+1] = verts[ia*3+1]; tA_[i*3+2] = verts[ia*3+2];
        tB_[i*3+0] = verts[ib*3+0]; tB_[i*3+1] = verts[ib*3+1]; tB_[i*3+2] = verts[ib*3+2];
        tC_[i*3+0] = verts[ic*3+0]; tC_[i*3+1] = verts[ic*3+1]; tC_[i*3+2] = verts[ic*3+2];

        bounds_.expand({tA_[i*3], tA_[i*3+1], tA_[i*3+2]});
        bounds_.expand({tB_[i*3], tB_[i*3+1], tB_[i*3+2]});
        bounds_.expand({tC_[i*3], tC_[i*3+1], tC_[i*3+2]});
    }

    triIds_.resize(static_cast<size_t>(triCount));
    for (int i = 0; i < triCount; ++i) triIds_[i] = i;

    nodes_.reserve(static_cast<size_t>(triCount) * 2);
    BuildRecursive(0, triCount, 0);
    winding_.resize(nodes_.size());
    if (!nodes_.empty()) {
        BuildWindingClusters(0);
    }
}

void TriangleBVH::BuildWindingClusters(int nodeIdx)
{
    const Node& node = nodes_[nodeIdx];
    WindingCluster& cluster = winding_[nodeIdx];

    if (node.right < 0) {
        const int first = node.left;
        const int count = -node.right;
        Vec3f weightedCenter{0.f, 0.f, 0.f};
        Vec3f areaNormal{0.f, 0.f, 0.f};
        float totalArea = 0.f;

        for (int i = first; i < first + count; ++i) {
            const int t = triIds_[i];
            const Vec3f a = {tA_[t*3], tA_[t*3+1], tA_[t*3+2]};
            const Vec3f b = {tB_[t*3], tB_[t*3+1], tB_[t*3+2]};
            const Vec3f c = {tC_[t*3], tC_[t*3+1], tC_[t*3+2]};
            const Vec3f cross = (b - a).cross(c - a);
            const Vec3f halfCross = cross * 0.5f;
            const float area = halfCross.length();
            areaNormal += halfCross;
            if (area > 1e-12f) {
                const Vec3f triCentroid = (a + b + c) * (1.f / 3.f);
                weightedCenter += triCentroid * area;
                totalArea += area;
            }
        }

        cluster.areaNormal = areaNormal;
        if (totalArea > 1e-12f) {
            cluster.center = weightedCenter * (1.f / totalArea);
        } else {
            cluster.center = {
                0.5f * (node.min[0] + node.max[0]),
                0.5f * (node.min[1] + node.max[1]),
                0.5f * (node.min[2] + node.max[2])
            };
        }
    } else {
        BuildWindingClusters(node.left);
        BuildWindingClusters(node.right);
        const WindingCluster& L = winding_[node.left];
        const WindingCluster& R = winding_[node.right];
        cluster.areaNormal = L.areaNormal + R.areaNormal;
        const float wL = L.areaNormal.length();
        const float wR = R.areaNormal.length();
        const float wSum = wL + wR;
        if (wSum > 1e-12f) {
            cluster.center = (L.center * wL + R.center * wR) * (1.f / wSum);
        } else {
            cluster.center = (L.center + R.center) * 0.5f;
        }
    }

    const float dx = std::max(std::abs(cluster.center.x - node.min[0]),
                              std::abs(node.max[0] - cluster.center.x));
    const float dy = std::max(std::abs(cluster.center.y - node.min[1]),
                              std::abs(node.max[1] - cluster.center.y));
    const float dz = std::max(std::abs(cluster.center.z - node.min[2]),
                              std::abs(node.max[2] - cluster.center.z));
    cluster.radiusSq = dx * dx + dy * dy + dz * dz;
}

float TriangleBVH::WindingNumber(Vec3f queryPos, float beta) const
{
    if (nodes_.empty()) return 0.f;

    constexpr float kInvTwoPi  = 1.f / (2.f * 3.14159265358979323846f);
    constexpr float kInvFourPi = 1.f / (4.f * 3.14159265358979323846f);
    const float betaSq = beta * beta;

    float windingSum = 0.f;
    int stack[128];
    int top = 0;
    stack[top++] = 0;

    while (top > 0) {
        const int idx = stack[--top];
        const Node& node = nodes_[idx];
        const WindingCluster& cluster = winding_[idx];

        if (node.right >= 0) {
            const Vec3f d = cluster.center - queryPos;
            const float distSq = d.length2();
            if (distSq > betaSq * cluster.radiusSq && distSq > 1e-12f) {
                const float invDist = 1.f / std::sqrt(distSq);
                const float invDist3 = invDist / distSq;
                windingSum += cluster.areaNormal.dot(d) * (invDist3 * kInvFourPi);
                continue;
            }
            if (top + 2 <= 128) {
                stack[top++] = node.right;
                stack[top++] = node.left;
            }
        } else {
            const int first = node.left;
            const int count = -node.right;
            for (int i = first; i < first + count; ++i) {
                const int t = triIds_[i];
                const Vec3f va = Vec3f{tA_[t*3], tA_[t*3+1], tA_[t*3+2]} - queryPos;
                const Vec3f vb = Vec3f{tB_[t*3], tB_[t*3+1], tB_[t*3+2]} - queryPos;
                const Vec3f vc = Vec3f{tC_[t*3], tC_[t*3+1], tC_[t*3+2]} - queryPos;
                const float la = va.length();
                const float lb = vb.length();
                const float lc = vc.length();
                if (la < 1e-12f || lb < 1e-12f || lc < 1e-12f) continue;
                const float num = va.dot(vb.cross(vc));
                const float den = la * lb * lc
                                + va.dot(vb) * lc
                                + vb.dot(vc) * la
                                + vc.dot(va) * lb;
                windingSum += std::atan2(num, den) * kInvTwoPi;
            }
        }
    }

    return windingSum;
}

AABB TriangleBVH::NodeBounds(int first, int count) const
{
    AABB b;
    for (int i = first; i < first + count; ++i) {
        int t = triIds_[i];
        b.expand({tA_[t*3], tA_[t*3+1], tA_[t*3+2]});
        b.expand({tB_[t*3], tB_[t*3+1], tB_[t*3+2]});
        b.expand({tC_[t*3], tC_[t*3+1], tC_[t*3+2]});
    }
    return b;
}

AABB TriangleBVH::CentroidBounds(int first, int count) const
{
    AABB b;
    for (int i = first; i < first + count; ++i) {
        int t = triIds_[i];
        b.expand({
            (tA_[t*3  ]+tB_[t*3  ]+tC_[t*3  ]) * (1.f/3.f),
            (tA_[t*3+1]+tB_[t*3+1]+tC_[t*3+1]) * (1.f/3.f),
            (tA_[t*3+2]+tB_[t*3+2]+tC_[t*3+2]) * (1.f/3.f)
        });
    }
    return b;
}

int TriangleBVH::BuildRecursive(int first, int count, int depth)
{
    const int nodeIdx = static_cast<int>(nodes_.size());
    nodes_.push_back({});

    const AABB bounds = NodeBounds(first, count);

    if (count <= kLeafMaxTris || depth >= kMaxDepth) {
        nodes_[nodeIdx] = {
            {bounds.mn.x, bounds.mn.y, bounds.mn.z}, first,
            {bounds.mx.x, bounds.mx.y, bounds.mx.z}, -count
        };
        return nodeIdx;
    }

    AABB centBounds = CentroidBounds(first, count);
    float bestCost  = FLT_MAX;
    int   bestAxis  = -1;
    int   bestBin   = 0;

    const float parentArea = bounds.halfArea();
    const float invParent  = (parentArea > 0.f) ? 1.f / parentArea : 0.f;

    for (int axis = 0; axis < 3; ++axis) {
        const float cmin = (&centBounds.mn.x)[axis];
        const float cmax = (&centBounds.mx.x)[axis];
        if (cmax - cmin < 1e-7f) continue;

        AABB binBounds[kSAHBins];
        int  binCount[kSAHBins];
        std::memset(binCount, 0, sizeof(binCount));

        const float scale = kSAHBins / (cmax - cmin);
        for (int i = first; i < first + count; ++i) {
            int   t  = triIds_[i];
            float cx = (tA_[t*3+axis]+tB_[t*3+axis]+tC_[t*3+axis]) * (1.f/3.f);
            int   b  = std::min(static_cast<int>((cx - cmin) * scale), kSAHBins-1);
            binBounds[b].expand({tA_[t*3], tA_[t*3+1], tA_[t*3+2]});
            binBounds[b].expand({tB_[t*3], tB_[t*3+1], tB_[t*3+2]});
            binBounds[b].expand({tC_[t*3], tC_[t*3+1], tC_[t*3+2]});
            binCount[b]++;
        }

        AABB leftB[kSAHBins]; int leftN[kSAHBins];
        leftB[0] = binBounds[0]; leftN[0] = binCount[0];
        for (int b = 1; b < kSAHBins; ++b) {
            leftB[b] = leftB[b-1]; leftB[b].expand(binBounds[b]);
            leftN[b] = leftN[b-1] + binCount[b];
        }
        AABB rightB[kSAHBins]; int rightN[kSAHBins];
        rightB[kSAHBins-1] = binBounds[kSAHBins-1];
        rightN[kSAHBins-1] = binCount[kSAHBins-1];
        for (int b = kSAHBins-2; b >= 0; --b) {
            rightB[b] = rightB[b+1]; rightB[b].expand(binBounds[b]);
            rightN[b] = rightN[b+1] + binCount[b];
        }

        for (int b = 0; b < kSAHBins-1; ++b) {
            if (leftN[b] == 0 || rightN[b+1] == 0) continue;
            float cost = 1.f + (leftB[b].halfArea() * leftN[b] +
                                rightB[b+1].halfArea() * rightN[b+1]) * invParent;
            if (cost < bestCost) {
                bestCost = cost;
                bestAxis = axis;
                bestBin  = b;
            }
        }
    }

    const float leafCost = static_cast<float>(count);
    if (bestAxis < 0 || bestCost >= leafCost) {
        nodes_[nodeIdx] = {
            {bounds.mn.x, bounds.mn.y, bounds.mn.z}, first,
            {bounds.mx.x, bounds.mx.y, bounds.mx.z}, -count
        };
        return nodeIdx;
    }

    const float cmin  = (&centBounds.mn.x)[bestAxis];
    const float cmax  = (&centBounds.mx.x)[bestAxis];
    const float scale = kSAHBins / (cmax - cmin + 1e-7f);

    auto* beg = triIds_.data() + first;
    auto* end = triIds_.data() + first + count;
    auto* mid = std::partition(beg, end, [&](int t) {
        float cx = (tA_[t*3+bestAxis]+tB_[t*3+bestAxis]+tC_[t*3+bestAxis]) * (1.f/3.f);
        int   b  = std::min(static_cast<int>((cx - cmin) * scale), kSAHBins-1);
        return b <= bestBin;
    });

    const int leftCount = static_cast<int>(mid - beg);
    if (leftCount == 0 || leftCount == count) {
        nodes_[nodeIdx] = {
            {bounds.mn.x, bounds.mn.y, bounds.mn.z}, first,
            {bounds.mx.x, bounds.mx.y, bounds.mx.z}, -count
        };
        return nodeIdx;
    }

    nodes_[nodeIdx] = {
        {bounds.mn.x, bounds.mn.y, bounds.mn.z}, 0,
        {bounds.mx.x, bounds.mx.y, bounds.mx.z}, 0
    };

    const int leftChild  = BuildRecursive(first,             leftCount,         depth+1);
    const int rightChild = BuildRecursive(first+leftCount,   count-leftCount,   depth+1);

    nodes_[nodeIdx].left  = leftChild;
    nodes_[nodeIdx].right = rightChild;
    return nodeIdx;
}

TriangleBVH::ClosestResult
TriangleBVH::ClosestPoint(Vec3f q, float maxDistSq) const
{
    ClosestResult best = {{0,0,0}, maxDistSq, {0,1,0}, -1};
    if (nodes_.empty()) return best;

    struct StackEntry { int node; float minD2; };
    StackEntry stack[128];
    int top = 0;

    {
        const Node& root = nodes_[0];
        AABB rb;
        rb.mn = {root.min[0], root.min[1], root.min[2]};
        rb.mx = {root.max[0], root.max[1], root.max[2]};
        float d2 = rb.minDistSq(q);
        if (d2 < best.distSq) stack[top++] = {0, d2};
    }

    while (top > 0) {
        const StackEntry e = stack[--top];
        if (e.minD2 >= best.distSq) continue;

        const Node& node = nodes_[e.node];

        if (node.right < 0) {
            const int first = node.left;
            const int cnt   = -node.right;
            for (int i = 0; i < cnt; ++i) {
                const int t = triIds_[static_cast<size_t>(first + i)];
                auto r = closestPointOnTriangle(q,
                    {tA_[t*3], tA_[t*3+1], tA_[t*3+2]},
                    {tB_[t*3], tB_[t*3+1], tB_[t*3+2]},
                    {tC_[t*3], tC_[t*3+1], tC_[t*3+2]});
                if (r.distSq < best.distSq) {
                    best.distSq   = r.distSq;
                    best.point    = r.point;
                    best.normal   = r.normal;
                    best.triIndex = t;
                }
            }
        } else {
            const Node& lc = nodes_[node.left];
            const Node& rc = nodes_[node.right];

            AABB lb; lb.mn={lc.min[0],lc.min[1],lc.min[2]}; lb.mx={lc.max[0],lc.max[1],lc.max[2]};
            AABB rb; rb.mn={rc.min[0],rc.min[1],rc.min[2]}; rb.mx={rc.max[0],rc.max[1],rc.max[2]};

            const float ld2 = lb.minDistSq(q);
            const float rd2 = rb.minDistSq(q);

            if (ld2 < rd2) {
                if (rd2 < best.distSq) stack[top++] = {node.right, rd2};
                if (ld2 < best.distSq) stack[top++] = {node.left,  ld2};
            } else {
                if (ld2 < best.distSq) stack[top++] = {node.left,  ld2};
                if (rd2 < best.distSq) stack[top++] = {node.right, rd2};
            }
        }
    }

    return best;
}

} // namespace clay::Geometry
