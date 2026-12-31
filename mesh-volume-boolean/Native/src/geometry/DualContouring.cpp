#include "DualContouring.h"
#include "Parallel.h"
#include "../VolumeBooleanProfileScopes.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace clay::Geometry {

struct SymMat3 {
    float m[6] = {};

    void addOuterProduct(Vec3f v, float w = 1.f) {
        m[0] += w*v.x*v.x;  m[1] += w*v.x*v.y;  m[2] += w*v.x*v.z;
                             m[3] += w*v.y*v.y;  m[4] += w*v.y*v.z;
                                                  m[5] += w*v.z*v.z;
    }
    float& a(int r, int c) {
        if (r > c) std::swap(r, c);
        if (r==0 && c==0) return m[0];
        if (r==0 && c==1) return m[1];
        if (r==0 && c==2) return m[2];
        if (r==1 && c==1) return m[3];
        if (r==1 && c==2) return m[4];
        return m[5];
    }
    float a(int r, int c) const {
        return const_cast<SymMat3*>(this)->a(r, c);
    }
};

static bool choleskySolve(const SymMat3& A, const Vec3f& b, Vec3f& x)
{
    float L[3][3] = {};
    const float eps = 1e-8f;

    L[0][0] = std::sqrt(std::max(0.f, A.a(0,0)));
    if (L[0][0] < eps) return false;
    L[1][0] = A.a(1,0) / L[0][0];
    L[2][0] = A.a(2,0) / L[0][0];

    float tmp11 = A.a(1,1) - L[1][0]*L[1][0];
    if (tmp11 < eps) return false;
    L[1][1] = std::sqrt(tmp11);

    L[2][1] = (A.a(2,1) - L[2][0]*L[1][0]) / L[1][1];

    float tmp22 = A.a(2,2) - L[2][0]*L[2][0] - L[2][1]*L[2][1];
    if (tmp22 < eps) return false;
    L[2][2] = std::sqrt(tmp22);

    float y[3];
    y[0] = b.x / L[0][0];
    y[1] = (b.y - L[1][0]*y[0]) / L[1][1];
    y[2] = (b.z - L[2][0]*y[0] - L[2][1]*y[1]) / L[2][2];

    x.z = y[2] / L[2][2];
    x.y = (y[1] - L[2][1]*x.z) / L[1][1];
    x.x = (y[0] - L[1][0]*x.y - L[2][0]*x.z) / L[0][0];

    return true;
}

DCMesh ExtractSurface(const SDFGrid& grid, float isovalue, float /*adaptivity*/)
{
    DCMesh result;
    if (grid.Empty()) return result;

    const int nx = grid.Nx();
    const int ny = grid.Ny();
    const int nz = grid.Nz();

    const int cx = nx - 1;
    const int cy = ny - 1;
    const int cz = nz - 1;

    if (cx <= 0 || cy <= 0 || cz <= 0) return result;

    const int cellCount = cx * cy * cz;
    std::vector<int>   cellVertex(static_cast<size_t>(cellCount), -1);
    std::vector<Vec3f> vertices;

    struct SliceResult {
        std::vector<std::pair<int, Vec3f>> cellVerts;
    };

    std::vector<SliceResult> sliceResults(static_cast<size_t>(cx));

    {
        ProfilerScope scope(VolumeBooleanProfileScopes::Cells);
        parallel_for(0, cx, [&](int ix) {
            SliceResult& sr = sliceResults[static_cast<size_t>(ix)];

            for (int iy = 0; iy < cy; ++iy) {
                for (int iz = 0; iz < cz; ++iz) {
                    const float s[8] = {
                        grid.At(ix,   iy,   iz  ) - isovalue,
                        grid.At(ix+1, iy,   iz  ) - isovalue,
                        grid.At(ix+1, iy+1, iz  ) - isovalue,
                        grid.At(ix,   iy+1, iz  ) - isovalue,
                        grid.At(ix,   iy,   iz+1) - isovalue,
                        grid.At(ix+1, iy,   iz+1) - isovalue,
                        grid.At(ix+1, iy+1, iz+1) - isovalue,
                        grid.At(ix,   iy+1, iz+1) - isovalue,
                    };

                    int code = 0;
                    for (int c = 0; c < 8; ++c) if (s[c] < 0.f) code |= (1 << c);
                    if (code == 0 || code == 0xFF) continue;

                    const Vec3f p000 = grid.PointPos(ix,   iy,   iz  );
                    const Vec3f p100 = grid.PointPos(ix+1, iy,   iz  );
                    const Vec3f p010 = grid.PointPos(ix,   iy+1, iz  );
                    const Vec3f p110 = grid.PointPos(ix+1, iy+1, iz  );
                    const Vec3f p001 = grid.PointPos(ix,   iy,   iz+1);
                    const Vec3f p101 = grid.PointPos(ix+1, iy,   iz+1);
                    const Vec3f p011 = grid.PointPos(ix,   iy+1, iz+1);
                    const Vec3f p111 = grid.PointPos(ix+1, iy+1, iz+1);

                    struct Edge { int c0, c1; Vec3f v0, v1; int ax; };
                    const Edge edges[12] = {
                        {0,1, p000,p100, 0}, {1,2, p100,p110, 1}, {2,3, p110,p010, 0}, {3,0, p010,p000, 1},
                        {4,5, p001,p101, 0}, {5,6, p101,p111, 1}, {6,7, p111,p011, 0}, {7,4, p011,p001, 1},
                        {0,4, p000,p001, 2}, {1,5, p100,p101, 2}, {2,6, p110,p111, 2}, {3,7, p010,p011, 2},
                    };

                    SymMat3 AtA;
                    Vec3f   Atb = {0,0,0};
                    Vec3f   massPoint = {0,0,0};
                    int     crossCount = 0;

                    for (const auto& e : edges) {
                        if ((s[e.c0] >= 0.f) == (s[e.c1] >= 0.f)) continue;

                        const float t  = s[e.c0] / (s[e.c0] - s[e.c1]);
                        const Vec3f cp = e.v0 + (e.v1 - e.v0) * t;

                        const int di[8] = {0,1,1,0,0,1,1,0};
                        const int dj[8] = {0,0,1,1,0,0,1,1};
                        const int dk[8] = {0,0,0,0,1,1,1,1};

                        Vec3f g0 = grid.Gradient(ix+di[e.c0], iy+dj[e.c0], iz+dk[e.c0]);
                        Vec3f g1 = grid.Gradient(ix+di[e.c1], iy+dj[e.c1], iz+dk[e.c1]);
                        Vec3f gRaw = g0 + (g1 - g0) * t;

                        massPoint += cp;
                        ++crossCount;

                        if (gRaw.length2() < 1e-4f) continue;
                        Vec3f gn = gRaw.normalized();

                        AtA.addOuterProduct(gn);
                        const float rhs = gn.dot(cp);
                        Atb.x += gn.x * rhs;
                        Atb.y += gn.y * rhs;
                        Atb.z += gn.z * rhs;
                    }

                    if (crossCount == 0) continue;

                    massPoint = massPoint * (1.f / crossCount);

                    const float reg = 1e-4f;
                    AtA.m[0] += reg; AtA.m[3] += reg; AtA.m[5] += reg;
                    Atb.x += reg * massPoint.x;
                    Atb.y += reg * massPoint.y;
                    Atb.z += reg * massPoint.z;

                    Vec3f vertex;
                    if (!choleskySolve(AtA, Atb, vertex)) {
                        vertex = massPoint;
                    } else {
                        if (vertex.x < p000.x || vertex.x > p111.x ||
                            vertex.y < p000.y || vertex.y > p111.y ||
                            vertex.z < p000.z || vertex.z > p111.z) {
                            vertex = massPoint;
                        }
                    }

                    vertex.x = std::max(p000.x, std::min(p111.x, vertex.x));
                    vertex.y = std::max(p000.y, std::min(p111.y, vertex.y));
                    vertex.z = std::max(p000.z, std::min(p111.z, vertex.z));

                    const int cellIdx = ix*(cy*cz) + iy*cz + iz;
                    sr.cellVerts.push_back({cellIdx, vertex});
                }
            }
        }, /*chunkSize=*/ 1);
    }

    {
        ProfilerScope scope(VolumeBooleanProfileScopes::Merge);
        {
            size_t totalVerts = 0;
            for (const auto& sr : sliceResults) totalVerts += sr.cellVerts.size();
            vertices.reserve(totalVerts);
            result.verts.reserve(totalVerts * 3);
        }

        for (const auto& sr : sliceResults) {
            for (const auto& [cellIdx, v] : sr.cellVerts) {
                cellVertex[static_cast<size_t>(cellIdx)] = static_cast<int>(vertices.size());
                vertices.push_back(v);
                result.verts.push_back(v.x);
                result.verts.push_back(v.y);
                result.verts.push_back(v.z);
            }
        }
    }

    ProfilerScope facesScope(VolumeBooleanProfileScopes::Faces);
    auto cellV = [&](int ci, int cj, int ck) -> int {
        if (ci < 0 || cj < 0 || ck < 0) return -1;
        if (ci >= cx || cj >= cy || ck >= cz) return -1;
        return cellVertex[static_cast<size_t>(ci*(cy*cz) + cj*cz + ck)];
    };

    auto emitQuad = [&](int v0, int v1, int v2, int v3, bool flip) {
        if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) return;
        if (flip) result.faces.push_back({v0, v1, v2, v3});
        else      result.faces.push_back({v0, v3, v2, v1});
    };

    for (int i = 0; i < cx; ++i) {
        for (int j = 1; j < ny-1; ++j) {
            for (int k = 1; k < nz-1; ++k) {
                const float sa = grid.At(i,   j, k) - isovalue;
                const float sb = grid.At(i+1, j, k) - isovalue;
                if ((sa >= 0.f) == (sb >= 0.f)) continue;
                const bool flip = (sa < 0.f);
                emitQuad(cellV(i,j-1,k-1), cellV(i,j,k-1),
                         cellV(i,j,k),     cellV(i,j-1,k),   flip);
            }
        }
    }

    for (int i = 1; i < nx-1; ++i) {
        for (int j = 0; j < cy; ++j) {
            for (int k = 1; k < nz-1; ++k) {
                const float sa = grid.At(i, j,   k) - isovalue;
                const float sb = grid.At(i, j+1, k) - isovalue;
                if ((sa >= 0.f) == (sb >= 0.f)) continue;
                const bool flip = (sa >= 0.f);
                emitQuad(cellV(i-1,j,k-1), cellV(i,j,k-1),
                         cellV(i,j,k),     cellV(i-1,j,k),   flip);
            }
        }
    }

    for (int i = 1; i < nx-1; ++i) {
        for (int j = 1; j < ny-1; ++j) {
            for (int k = 0; k < cz; ++k) {
                const float sa = grid.At(i, j, k  ) - isovalue;
                const float sb = grid.At(i, j, k+1) - isovalue;
                if ((sa >= 0.f) == (sb >= 0.f)) continue;
                const bool flip = (sa < 0.f);
                emitQuad(cellV(i-1,j-1,k), cellV(i,j-1,k),
                         cellV(i,j,k),     cellV(i-1,j,k),   flip);
            }
        }
    }

    return result;
}

void SmoothMesh(DCMesh& mesh, int iterations)
{
    ProfilerScope scope(VolumeBooleanProfileScopes::Smooth);
    if (iterations <= 0 || mesh.verts.empty() || mesh.faces.empty()) return;

    const int nVerts = static_cast<int>(mesh.verts.size() / 3);

    std::vector<std::vector<int>> adj(static_cast<size_t>(nVerts));
    for (const auto& face : mesh.faces) {
        const int n = static_cast<int>(face.size());
        for (int i = 0; i < n; ++i) {
            const int a = face[i], b = face[(i + 1) % n];
            if (a < 0 || b < 0 || a >= nVerts || b >= nVerts) continue;
            adj[static_cast<size_t>(a)].push_back(b);
            adj[static_cast<size_t>(b)].push_back(a);
        }
    }
    for (auto& nb : adj) {
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
    }

    constexpr float kLambda =  0.5f;
    constexpr float kMu     = -0.53f;

    std::vector<float> tmp(mesh.verts.size());

    auto smoothStep = [&](float factor) {
        for (int v = 0; v < nVerts; ++v) {
            const auto& nb = adj[static_cast<size_t>(v)];
            if (nb.empty()) {
                tmp[v*3+0] = mesh.verts[v*3+0];
                tmp[v*3+1] = mesh.verts[v*3+1];
                tmp[v*3+2] = mesh.verts[v*3+2];
                continue;
            }
            float cx = 0.f, cy = 0.f, cz = 0.f;
            for (int u : nb) {
                cx += mesh.verts[u*3+0];
                cy += mesh.verts[u*3+1];
                cz += mesh.verts[u*3+2];
            }
            const float inv = 1.f / static_cast<float>(nb.size());
            cx *= inv; cy *= inv; cz *= inv;
            tmp[v*3+0] = mesh.verts[v*3+0] + factor * (cx - mesh.verts[v*3+0]);
            tmp[v*3+1] = mesh.verts[v*3+1] + factor * (cy - mesh.verts[v*3+1]);
            tmp[v*3+2] = mesh.verts[v*3+2] + factor * (cz - mesh.verts[v*3+2]);
        }
        mesh.verts.swap(tmp);
    };

    for (int i = 0; i < iterations; ++i) {
        smoothStep(kLambda);
        smoothStep(kMu);
    }
}

} // namespace clay::Geometry
