#pragma once

#include "GeomMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <vector>

namespace clay::Geometry {

using PolygonTriangleCorners = std::array<int, 3>;
using PolygonTriangleIndices = std::array<int, 3>;

struct PolygonTriangulationScratch {
    std::vector<Vec3f> positions;
    std::vector<Vec2f> projected;
    std::vector<int> remaining;
    std::vector<PolygonTriangleCorners> cornerTriangles;
};

namespace detail {

inline constexpr float kTriAreaEpsilon = 1.0e-10f;
inline constexpr float kTriPointEpsilon = 1.0e-7f;

inline float Cross2(Vec2f a, Vec2f b, Vec2f c) noexcept {
    const Vec2f ab = b - a;
    const Vec2f ac = c - a;
    return ab.x * ac.y - ab.y * ac.x;
}

inline float SignedArea2(std::span<const Vec2f> points) noexcept {
    float area = 0.0f;
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec2f a = points[i];
        const Vec2f b = points[(i + 1u) % points.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area;
}

inline Vec3f NewellNormal(std::span<const Vec3f> points) noexcept {
    Vec3f normal{};
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec3f current = points[i];
        const Vec3f next = points[(i + 1u) % points.size()];
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }
    return normal;
}

inline void ProjectPolygon(std::span<const Vec3f> points,
                           Vec3f normal,
                           std::vector<Vec2f>& projected) {
    projected.clear();
    projected.reserve(points.size());

    const float ax = std::abs(normal.x);
    const float ay = std::abs(normal.y);
    const float az = std::abs(normal.z);
    if (ax >= ay && ax >= az) {
        for (Vec3f p : points)
            projected.push_back({p.y, p.z});
        return;
    }
    if (ay >= az) {
        for (Vec3f p : points)
            projected.push_back({p.x, p.z});
        return;
    }
    for (Vec3f p : points)
        projected.push_back({p.x, p.y});
}

inline bool IsConvexAt(std::span<const Vec2f> points,
                       int previous,
                       int current,
                       int next,
                       float windingSign) noexcept {
    const float cross = Cross2(
        points[static_cast<size_t>(previous)],
        points[static_cast<size_t>(current)],
        points[static_cast<size_t>(next)]);
    return windingSign > 0.0f ? cross > kTriAreaEpsilon
                              : cross < -kTriAreaEpsilon;
}

inline bool PointInTriangleInclusive(Vec2f point,
                                     Vec2f a,
                                     Vec2f b,
                                     Vec2f c,
                                     float windingSign) noexcept {
    const float c0 = Cross2(a, b, point) * windingSign;
    const float c1 = Cross2(b, c, point) * windingSign;
    const float c2 = Cross2(c, a, point) * windingSign;
    return c0 >= -kTriPointEpsilon &&
           c1 >= -kTriPointEpsilon &&
           c2 >= -kTriPointEpsilon;
}

inline bool HasPointInsideEar(std::span<const Vec2f> points,
                              std::span<const int> remaining,
                              int previous,
                              int current,
                              int next,
                              float windingSign) noexcept {
    const Vec2f a = points[static_cast<size_t>(previous)];
    const Vec2f b = points[static_cast<size_t>(current)];
    const Vec2f c = points[static_cast<size_t>(next)];
    for (int candidate : remaining) {
        if (candidate == previous || candidate == current || candidate == next)
            continue;
        if (PointInTriangleInclusive(
                points[static_cast<size_t>(candidate)],
                a, b, c, windingSign)) {
            return true;
        }
    }
    return false;
}

inline bool PolygonIsConvex(std::span<const Vec2f> points, float windingSign) noexcept {
    bool foundCorner = false;
    for (size_t i = 0; i < points.size(); ++i) {
        const int previous = static_cast<int>((i + points.size() - 1u) % points.size());
        const int current = static_cast<int>(i);
        const int next = static_cast<int>((i + 1u) % points.size());
        const float cross = Cross2(
            points[static_cast<size_t>(previous)],
            points[static_cast<size_t>(current)],
            points[static_cast<size_t>(next)]) * windingSign;
        if (cross < -kTriAreaEpsilon)
            return false;
        if (cross > kTriAreaEpsilon)
            foundCorner = true;
    }
    return foundCorner;
}

inline void AppendFan(size_t cornerCount, std::vector<PolygonTriangleCorners>& outTriangles) {
    for (size_t i = 1; i + 1 < cornerCount; ++i) {
        outTriangles.push_back({0, static_cast<int>(i), static_cast<int>(i + 1u)});
    }
}

inline void AppendZigZagStrip(size_t cornerCount, std::vector<PolygonTriangleCorners>& outTriangles) {
    size_t lo = 0;
    size_t hi = cornerCount - 1u;
    bool advanceLo = true;
    while (hi - lo >= 2u) {
        if (advanceLo) {
            outTriangles.push_back({static_cast<int>(lo), static_cast<int>(lo + 1u), static_cast<int>(hi)});
            ++lo;
        } else {
            outTriangles.push_back({static_cast<int>(lo), static_cast<int>(hi - 1u), static_cast<int>(hi)});
            --hi;
        }
        advanceLo = !advanceLo;
    }
}

inline double MaxCornerCosine(Vec2f a, Vec2f b, Vec2f c) noexcept {
    auto cornerCos = [](Vec2f p, Vec2f q, Vec2f r) -> double {
        const double ux = static_cast<double>(q.x) - static_cast<double>(p.x);
        const double uy = static_cast<double>(q.y) - static_cast<double>(p.y);
        const double vx = static_cast<double>(r.x) - static_cast<double>(p.x);
        const double vy = static_cast<double>(r.y) - static_cast<double>(p.y);
        const double ul = std::sqrt(ux * ux + uy * uy);
        const double vl = std::sqrt(vx * vx + vy * vy);
        if (ul <= 1.0e-12 || vl <= 1.0e-12)
            return 1.0;
        return std::clamp((ux * vx + uy * vy) / (ul * vl), -1.0, 1.0);
    };
    return std::max({cornerCos(a, b, c), cornerCos(b, c, a), cornerCos(c, a, b)});
}

inline void OptimizeDelaunayFlips(std::span<const Vec2f> points,
                                  float windingSign,
                                  std::vector<PolygonTriangleCorners>& outTriangles,
                                  size_t firstTriangle) {
    const size_t triCount = outTriangles.size() - firstTriangle;
    if (triCount < 2u || points.size() < 4u)
        return;

    const size_t maxPasses = std::min<size_t>(triCount * 4u, 256u);
    for (size_t pass = 0; pass < maxPasses; ++pass) {
        bool flippedAny = false;
        for (size_t i = 0; i < triCount; ++i) {
            for (size_t j = i + 1u; j < triCount; ++j) {
                auto& t0 = outTriangles[firstTriangle + i];
                auto& t1 = outTriangles[firstTriangle + j];

                int sharedEdge0 = -1;
                int sharedEdge1 = -1;
                for (int e0 = 0; e0 < 3 && sharedEdge0 < 0; ++e0) {
                    const int u = t0[static_cast<size_t>(e0)];
                    const int v = t0[static_cast<size_t>((e0 + 1) % 3)];
                    for (int e1 = 0; e1 < 3; ++e1) {
                        if (t1[static_cast<size_t>(e1)] == v &&
                            t1[static_cast<size_t>((e1 + 1) % 3)] == u) {
                            sharedEdge0 = e0;
                            sharedEdge1 = e1;
                            break;
                        }
                    }
                }
                if (sharedEdge0 < 0)
                    continue;

                const int u = t0[static_cast<size_t>(sharedEdge0)];
                const int v = t0[static_cast<size_t>((sharedEdge0 + 1) % 3)];
                const int w = t0[static_cast<size_t>((sharedEdge0 + 2) % 3)];
                const int z = t1[static_cast<size_t>((sharedEdge1 + 2) % 3)];
                if (w == z)
                    continue;

                const Vec2f pu = points[static_cast<size_t>(u)];
                const Vec2f pv = points[static_cast<size_t>(v)];
                const Vec2f pw = points[static_cast<size_t>(w)];
                const Vec2f pz = points[static_cast<size_t>(z)];

                if (Cross2(pw, pu, pz) * windingSign <= kTriAreaEpsilon ||
                    Cross2(pz, pv, pw) * windingSign <= kTriAreaEpsilon) {
                    continue;
                }

                const double oldMaxCos =
                    std::max(MaxCornerCosine(pu, pv, pw), MaxCornerCosine(pv, pu, pz));
                const double newMaxCos =
                    std::max(MaxCornerCosine(pw, pu, pz), MaxCornerCosine(pz, pv, pw));
                if (newMaxCos + 1.0e-6 < oldMaxCos) {
                    t0 = {w, u, z};
                    t1 = {z, v, w};
                    flippedAny = true;
                }
            }
        }
        if (!flippedAny)
            break;
    }
}

inline void AppendBestQuadDiagonal(std::span<const Vec3f> points,
                                   std::vector<PolygonTriangleCorners>& outTriangles) {
    const Vec3f p0 = points[0];
    const Vec3f p1 = points[1];
    const Vec3f p2 = points[2];
    const Vec3f p3 = points[3];

    const Vec3f nA = (p1 - p0).cross(p2 - p0);
    const Vec3f nB = (p2 - p0).cross(p3 - p0);
    const float scoreAC = nA.dot(nB);

    const Vec3f nC = (p1 - p0).cross(p3 - p0);
    const Vec3f nD = (p2 - p1).cross(p3 - p1);
    const float scoreBD = nC.dot(nD);

    if (scoreAC >= scoreBD) {
        outTriangles.push_back({0, 1, 2});
        outTriangles.push_back({0, 2, 3});
    } else {
        outTriangles.push_back({0, 1, 3});
        outTriangles.push_back({1, 2, 3});
    }
}

inline bool PositionFromFlat(std::span<const float> vertices, int vertexIndex, Vec3f& out) noexcept {
    if (vertexIndex < 0)
        return false;
    const size_t base = static_cast<size_t>(vertexIndex) * 3u;
    if (base + 2u >= vertices.size())
        return false;
    out = {vertices[base + 0u], vertices[base + 1u], vertices[base + 2u]};
    return true;
}

} // namespace detail

inline bool TriangulatePolygonCorners(
    std::span<const Vec3f> polygonPositions,
    std::vector<PolygonTriangleCorners>& outTriangles,
    PolygonTriangulationScratch* scratch = nullptr) {
    const size_t cornerCount = polygonPositions.size();
    if (cornerCount < 3u)
        return false;
    if (cornerCount == 3u) {
        outTriangles.push_back({0, 1, 2});
        return true;
    }

    PolygonTriangulationScratch localScratch;
    PolygonTriangulationScratch& work = scratch ? *scratch : localScratch;

    const Vec3f normal = detail::NewellNormal(polygonPositions);
    if (normal.lengthSq() <= detail::kTriAreaEpsilon) {
        detail::AppendFan(cornerCount, outTriangles);
        return true;
    }

    detail::ProjectPolygon(polygonPositions, normal, work.projected);
    const float area = detail::SignedArea2(work.projected);
    if (std::abs(area) <= detail::kTriAreaEpsilon) {
        detail::AppendFan(cornerCount, outTriangles);
        return true;
    }
    const float windingSign = area >= 0.0f ? 1.0f : -1.0f;

    if (detail::PolygonIsConvex(work.projected, windingSign)) {
        if (cornerCount == 4u) {
            detail::AppendBestQuadDiagonal(polygonPositions, outTriangles);
            return true;
        }
        const size_t firstTriangle = outTriangles.size();
        detail::AppendZigZagStrip(cornerCount, outTriangles);
        detail::OptimizeDelaunayFlips(work.projected, windingSign, outTriangles, firstTriangle);
        return true;
    }

    work.remaining.clear();
    work.remaining.reserve(cornerCount);
    for (size_t i = 0; i < cornerCount; ++i)
        work.remaining.push_back(static_cast<int>(i));

    const size_t originalOutputCount = outTriangles.size();
    int guard = 0;
    const int maxIterations = static_cast<int>(cornerCount * cornerCount);
    while (work.remaining.size() > 3u && guard++ < maxIterations) {
        bool clippedEar = false;
        const size_t remainingCount = work.remaining.size();
        for (size_t i = 0; i < remainingCount; ++i) {
            const int previous = work.remaining[(i + remainingCount - 1u) % remainingCount];
            const int current = work.remaining[i];
            const int next = work.remaining[(i + 1u) % remainingCount];

            if (!detail::IsConvexAt(work.projected, previous, current, next, windingSign))
                continue;
            if (detail::HasPointInsideEar(
                    work.projected, work.remaining, previous, current, next, windingSign)) {
                continue;
            }

            outTriangles.push_back({previous, current, next});
            work.remaining.erase(work.remaining.begin() + static_cast<std::ptrdiff_t>(i));
            clippedEar = true;
            break;
        }
        if (!clippedEar)
            break;
    }

    if (work.remaining.size() == 3u) {
        const int a = work.remaining[0];
        const int b = work.remaining[1];
        const int c = work.remaining[2];
        if (std::abs(detail::Cross2(
                work.projected[static_cast<size_t>(a)],
                work.projected[static_cast<size_t>(b)],
                work.projected[static_cast<size_t>(c)])) > detail::kTriAreaEpsilon) {
            outTriangles.push_back({a, b, c});
        }
    }

    const size_t expectedTriangleCount = cornerCount - 2u;
    if (outTriangles.size() - originalOutputCount == expectedTriangleCount) {
        detail::OptimizeDelaunayFlips(
            work.projected, windingSign, outTriangles, originalOutputCount);
        return true;
    }

    outTriangles.resize(originalOutputCount);
    detail::AppendFan(cornerCount, outTriangles);
    return true;
}

inline bool AppendTriangulatedPolygonIndices(
    std::span<const float> vertices,
    std::span<const uint32_t> faceVertexIndices,
    std::vector<PolygonTriangleIndices>& outTriangles,
    PolygonTriangulationScratch* scratch = nullptr) {
    if (faceVertexIndices.size() < 3u)
        return false;

    PolygonTriangulationScratch localScratch;
    PolygonTriangulationScratch& work = scratch ? *scratch : localScratch;
    work.positions.clear();
    work.positions.reserve(faceVertexIndices.size());

    for (uint32_t vertexIndex : faceVertexIndices) {
        Vec3f position;
        if (!detail::PositionFromFlat(vertices, static_cast<int>(vertexIndex), position))
            return false;
        work.positions.push_back(position);
    }

    work.cornerTriangles.clear();
    work.cornerTriangles.reserve(faceVertexIndices.size() - 2u);
    if (!TriangulatePolygonCorners(work.positions, work.cornerTriangles, &work))
        return false;

    outTriangles.reserve(outTriangles.size() + work.cornerTriangles.size());
    for (const PolygonTriangleCorners& triangle : work.cornerTriangles) {
        outTriangles.push_back({
            static_cast<int>(faceVertexIndices[static_cast<size_t>(triangle[0])]),
            static_cast<int>(faceVertexIndices[static_cast<size_t>(triangle[1])]),
            static_cast<int>(faceVertexIndices[static_cast<size_t>(triangle[2])])});
    }
    return true;
}

} // namespace clay::Geometry
