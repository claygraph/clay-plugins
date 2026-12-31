#pragma once

#include "TransferMath.h"

#include <array>
#include <cmath>
#include <span>
#include <vector>

namespace clay::transfer {

using MeshTriangleIndices = std::array<int, 3>;

inline Vec3 ComputePolygonNewellNormal(std::span<const int> face,
                                       std::span<const float> vertices) noexcept {
    Vec3 n{};
    const size_t count = face.size();
    const size_t vertCount = vertices.size() / 3u;
    if (count < 3u) return n;
    for (size_t i = 0; i < count; ++i) {
        const int ia = face[i];
        const int ib = face[(i + 1u) % count];
        if (ia < 0 || ib < 0 || static_cast<size_t>(ia) >= vertCount ||
            static_cast<size_t>(ib) >= vertCount) {
            continue;
        }
        const Vec3 a{vertices[static_cast<size_t>(ia) * 3u],
                     vertices[static_cast<size_t>(ia) * 3u + 1u],
                     vertices[static_cast<size_t>(ia) * 3u + 2u]};
        const Vec3 b{vertices[static_cast<size_t>(ib) * 3u],
                     vertices[static_cast<size_t>(ib) * 3u + 1u],
                     vertices[static_cast<size_t>(ib) * 3u + 2u]};
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return n;
}

inline void TriangulatePolygon(std::span<const int> face,
                               std::span<const float> vertices,
                               std::vector<MeshTriangleIndices>& outTriangles) {
    outTriangles.clear();
    const size_t count = face.size();
    const size_t vertCount = vertices.size() / 3u;
    if (count < 3u) return;
    if (count == 3u) {
        outTriangles.push_back({face[0], face[1], face[2]});
        return;
    }

    auto posAt = [&](int idx) -> Vec3 {
        if (idx < 0 || static_cast<size_t>(idx) >= vertCount) return {};
        const size_t o = static_cast<size_t>(idx) * 3u;
        return {vertices[o], vertices[o + 1u], vertices[o + 2u]};
    };

    if (count == 4u) {
        // Choose diagonal with better triangle quality (shorter diagonal / non-degenerate).
        const Vec3 p0 = posAt(face[0]);
        const Vec3 p1 = posAt(face[1]);
        const Vec3 p2 = posAt(face[2]);
        const Vec3 p3 = posAt(face[3]);
        const float d02 = clay::ext::DistanceSq(p0, p2);
        const float d13 = clay::ext::DistanceSq(p1, p3);
        if (d02 <= d13) {
            outTriangles.push_back({face[0], face[1], face[2]});
            outTriangles.push_back({face[0], face[2], face[3]});
        } else {
            outTriangles.push_back({face[1], face[2], face[3]});
            outTriangles.push_back({face[1], face[3], face[0]});
        }
        return;
    }

    // Ear clipping projected onto best-fit plane defined by Newell normal.
    Vec3 normal = ComputePolygonNewellNormal(face, vertices);
    if (normal.LengthSq() <= 1.0e-18f) {
        for (size_t i = 1; i + 1u < count; ++i)
            outTriangles.push_back({face[0], face[i], face[i + 1u]});
        return;
    }
    normal = SafeNormalize(normal);
    Vec3 uAxis = (std::fabs(normal.x) < 0.9f ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 1.0f, 0.0f}).Cross(normal);
    if (uAxis.LengthSq() <= 1.0e-12f) {
        for (size_t i = 1; i + 1u < count; ++i)
            outTriangles.push_back({face[0], face[i], face[i + 1u]});
        return;
    }
    uAxis = SafeNormalize(uAxis);
    const Vec3 vAxis = normal.Cross(uAxis);

    std::vector<Vec2> pts2d(count);
    for (size_t i = 0; i < count; ++i) {
        const Vec3 p = posAt(face[i]);
        pts2d[i] = {p.Dot(uAxis), p.Dot(vAxis)};
    }

    auto cross2 = [](Vec2 a, Vec2 b, Vec2 c) -> float {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    };

    float signedArea = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const Vec2 a = pts2d[i];
        const Vec2 b = pts2d[(i + 1u) % count];
        signedArea += a.x * b.y - b.x * a.y;
    }
    const float orient = signedArea >= 0.0f ? 1.0f : -1.0f;

    auto pointInTri = [&](Vec2 p, Vec2 a, Vec2 b, Vec2 c) -> bool {
        const float e0 = cross2(a, b, p) * orient;
        const float e1 = cross2(b, c, p) * orient;
        const float e2 = cross2(c, a, p) * orient;
        return e0 >= -1.0e-6f && e1 >= -1.0e-6f && e2 >= -1.0e-6f;
    };

    std::vector<size_t> poly(count);
    for (size_t i = 0; i < count; ++i) poly[i] = i;

    outTriangles.reserve(count - 2u);
    size_t guard = count * count + 4u;
    while (poly.size() > 3u && guard-- > 0u) {
        bool clipped = false;
        const size_t n = poly.size();
        for (size_t i = 0; i < n; ++i) {
            const size_t ip = poly[(i + n - 1u) % n];
            const size_t ic = poly[i];
            const size_t in = poly[(i + 1u) % n];
            const Vec2 a = pts2d[ip];
            const Vec2 b = pts2d[ic];
            const Vec2 c = pts2d[in];
            if (cross2(a, b, c) * orient <= 1.0e-10f)
                continue;

            bool containsOther = false;
            for (size_t j = 0; j < n; ++j) {
                const size_t idx = poly[j];
                if (idx == ip || idx == ic || idx == in) continue;
                if (pointInTri(pts2d[idx], a, b, c)) {
                    containsOther = true;
                    break;
                }
            }
            if (containsOther) continue;

            outTriangles.push_back({face[ip], face[ic], face[in]});
            poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) break;
    }
    if (poly.size() == 3u) {
        outTriangles.push_back({face[poly[0]], face[poly[1]], face[poly[2]]});
    } else if (poly.size() > 3u) {
        for (size_t i = 1; i + 1u < poly.size(); ++i)
            outTriangles.push_back({face[poly[0]], face[poly[i]], face[poly[i + 1u]]});
    }
}

} // namespace clay::transfer
