#pragma once

/**
 * Clay Graph Geometry Engine — BVH.h
 *
 * Flat, cache-coherent SAH BVH for triangle meshes.
 *
 * Construction:
 *   O(n log^2 n) binned SAH with 32 bins per axis.
 *   Triangles stored in Structure-of-Arrays layout (tA_, tB_, tC_).
 *   Nodes are 32 bytes (one cache line), allocated in a contiguous vector.
 *
 * Query — ClosestPoint():
 *   Stack-based traversal.  At each inner node, the child with the smaller
 *   min-AABB-distance is pushed last (visited first), giving near-optimal
 *   traversal order without a heap.  Subtrees are skipped as soon as their
 *   min-AABB-distance exceeds the current best squared distance.
 *   Early-out via maxDistSq avoids all work outside the narrow band.
 *
 * Node encoding (32 bytes):
 *   inner: left = left child index, right = right child index  (right >= 0)
 *   leaf:  left = first tri index,  right = -(triangle count)  (right <  0)
 */

#include "GeomMath.h"
#include <vector>

namespace clay::Geometry {

class TriangleBVH {
public:
    struct ClosestResult {
        Vec3f  point;     // Closest surface point
        float  distSq;    // Squared unsigned distance
        Vec3f  normal;    // Un-normalised face normal at closest point
        int    triIndex;  // Index into original triangle array (-1 if nothing found)
    };

    TriangleBVH() = default;

    /**
     * Build from world-space triangle soup.
     * @param verts     Flat float array [x0,y0,z0, x1,y1,z1, ...]
     * @param tris      Flat int array   [v0a,v0b,v0c, v1a,v1b,v1c, ...]
     * @param triCount  Number of triangles
     */
    void Build(const float* verts, const int* tris, int triCount);

    /**
     * Find the closest surface point to queryPos.
     * @param maxDistSq  Prune subtrees farther than sqrt(maxDistSq).
     *                   For narrow-band SDF, pass (bandwidth*voxelSize)^2.
     */
    ClosestResult ClosestPoint(Vec3f queryPos, float maxDistSq = FLT_MAX) const;

    /**
     * Evaluate the Fast Generalized Winding Number (Barill et al. 2018) at queryPos
     * using hierarchical dipole clusters and exact Van Oosterom-Strackee solid angles.
     * Returns ~1.0 (or >= 0.5) inside closed outward-oriented meshes (even with
     * self-intersections or minor pinholes) and ~0.0 outside.
     */
    float WindingNumber(Vec3f queryPos, float beta = 2.0f) const;

    /** World-space bounding box of all triangles. */
    const AABB& Bounds()  const { return bounds_; }
    bool        Empty()   const { return nodes_.empty(); }
    int         TriCount()const { return static_cast<int>(triIds_.size()); }

private:
    struct alignas(32) Node {
        float min[3];
        int   left;    // inner: left child;  leaf: first tri index
        float max[3];
        int   right;   // inner: right child; leaf: -(tri count) — negative flags leaf
    };
    static_assert(sizeof(Node) == 32, "BVH Node must be exactly 32 bytes");

    std::vector<float> tA_;
    std::vector<float> tB_;
    std::vector<float> tC_;

    struct WindingCluster {
        Vec3f center;
        Vec3f areaNormal;
        float radiusSq;
    };

    std::vector<Node>           nodes_;
    std::vector<WindingCluster> winding_;
    std::vector<int>            triIds_;
    AABB                        bounds_;

    int  BuildRecursive(int first, int count, int depth);
    void BuildWindingClusters(int nodeIdx);
    AABB NodeBounds    (int first, int count) const;
    AABB CentroidBounds(int first, int count) const;
};

} // namespace clay::Geometry
