#include "PrimitiveGenerator.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <utility>

namespace clay::primitives {
namespace {

using clay::ext::Vec2;
using clay::ext::Vec3;

std::string MakeVertKey(float x, float y, float z) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6) << x << "," << y << "," << z;
    return ss.str();
}

size_t CornerCount(const std::vector<std::vector<int>>& faces) {
    size_t count = 0;
    for (const auto& face : faces) count += face.size();
    return count;
}

void AppendLoopUVs(PrimitiveGenerator::PrimitiveMeshData& result,
                   const std::vector<Vec2>& uvs) {
    result.loopUVs.reserve(result.loopUVs.size() + uvs.size() * 2);
    for (const Vec2& uv : uvs) {
        result.loopUVs.push_back(uv.x);
        result.loopUVs.push_back(uv.y);
    }
}

void AddFace(PrimitiveGenerator::PrimitiveMeshData& result,
             std::vector<int> face,
             std::vector<Vec2> uvs) {
    result.faces.push_back(std::move(face));
    AppendLoopUVs(result, uvs);
}

Vec2 AtlasUV(int col, int row, float u, float v) {
    constexpr float kCell = 0.25f;
    return {
        (static_cast<float>(col) + u) * kCell,
        (static_cast<float>(row) + v) * kCell
    };
}

Vec3 SolidPoint(const PrimitiveGenerator::PrimitiveMeshData& meshData, int index) {
    const size_t offset = static_cast<size_t>(index) * 3;
    return {
        meshData.verts[offset],
        meshData.verts[offset + 1],
        meshData.verts[offset + 2]
    };
}

Vec3 FaceNormal(const PrimitiveGenerator::PrimitiveMeshData& meshData,
                const std::vector<int>& face) {
    Vec3 normal{0.0f, 0.0f, 0.0f};
    for (size_t i = 0; i < face.size(); ++i) {
        const Vec3 current = SolidPoint(meshData, face[i]);
        const Vec3 next = SolidPoint(meshData, face[(i + 1) % face.size()]);
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }
    return normal;
}

Vec3 FaceCenter(const PrimitiveGenerator::PrimitiveMeshData& meshData,
                const std::vector<int>& face) {
    Vec3 center{0.0f, 0.0f, 0.0f};
    for (int index : face) center = center + SolidPoint(meshData, index);
    return center * (1.0f / static_cast<float>(face.size()));
}

void GenerateSmoothNormalSet(PrimitiveGenerator::PrimitiveMeshData& meshData) {
    const size_t vertexCount = meshData.verts.size() / 3;
    if (vertexCount == 0 || meshData.faces.empty()) return;

    std::vector<Vec3> vertexNormals(vertexCount, {0.0f, 0.0f, 0.0f});
    std::vector<Vec3> vertexFallbackNormals(vertexCount, {0.0f, 0.0f, 0.0f});
    std::vector<Vec3> faceNormals;
    faceNormals.reserve(meshData.faces.size());

    for (const std::vector<int>& face : meshData.faces) {
        const Vec3 unitFaceNormal = FaceNormal(meshData, face).Normalized();
        faceNormals.push_back(unitFaceNormal);
        for (int vertexIndex : face) {
            if (vertexIndex < 0 || static_cast<size_t>(vertexIndex) >= vertexNormals.size())
                continue;
            const size_t idx = static_cast<size_t>(vertexIndex);
            vertexNormals[idx] = vertexNormals[idx] + unitFaceNormal;
            if (vertexFallbackNormals[idx].Length() <= 0.000001f)
                vertexFallbackNormals[idx] = unitFaceNormal;
        }
    }

    meshData.normalValues.clear();
    meshData.normalValues.reserve(vertexCount * 3);
    for (size_t i = 0; i < vertexNormals.size(); ++i) {
        Vec3 n = vertexNormals[i].Normalized();
        if (n.Length() <= 0.000001f) n = vertexFallbackNormals[i];
        if (n.Length() <= 0.000001f) n = {0.0f, 1.0f, 0.0f};
        meshData.normalValues.push_back(n.x);
        meshData.normalValues.push_back(n.y);
        meshData.normalValues.push_back(n.z);
    }

    meshData.normalLoops.clear();
    meshData.normalLoops.reserve(meshData.faces.size());
    for (size_t f = 0; f < meshData.faces.size(); ++f) {
        const std::vector<int>& face = meshData.faces[f];
        std::vector<int> loop;
        loop.reserve(face.size());
        for (int vi : face) {
            if (vi >= 0 && static_cast<size_t>(vi) < vertexCount) {
                loop.push_back(vi);
            } else {
                loop.push_back(static_cast<int>(meshData.normalValues.size() / 3));
                const Vec3 fb = faceNormals[f];
                meshData.normalValues.push_back(fb.x);
                meshData.normalValues.push_back(fb.y);
                meshData.normalValues.push_back(fb.z);
            }
        }
        meshData.normalLoops.push_back(std::move(loop));
    }
}

void GenerateOriginRadialNormalSet(PrimitiveGenerator::PrimitiveMeshData& meshData) {
    const size_t vertexCount = meshData.verts.size() / 3;
    if (vertexCount == 0 || meshData.faces.empty()) return;

    meshData.normalValues.clear();
    meshData.normalValues.reserve(vertexCount * 3);
    for (size_t i = 0; i < vertexCount; ++i) {
        Vec3 n = SolidPoint(meshData, static_cast<int>(i)).Normalized();
        if (n.Length() <= 0.000001f) n = {0.0f, 1.0f, 0.0f};
        meshData.normalValues.push_back(n.x);
        meshData.normalValues.push_back(n.y);
        meshData.normalValues.push_back(n.z);
    }
    meshData.normalLoops = meshData.faces;
}

void GenerateHardNormalSet(PrimitiveGenerator::PrimitiveMeshData& meshData) {
    if (meshData.faces.empty()) return;
    const size_t cornerCount = CornerCount(meshData.faces);
    meshData.normalValues.clear();
    meshData.normalValues.reserve(cornerCount * 3);
    meshData.normalLoops.clear();
    meshData.normalLoops.reserve(meshData.faces.size());

    for (const std::vector<int>& face : meshData.faces) {
        Vec3 n = FaceNormal(meshData, face).Normalized();
        if (n.Length() <= 0.000001f) n = {0.0f, 1.0f, 0.0f};
        std::vector<int> loop;
        loop.reserve(face.size());
        for (size_t c = 0; c < face.size(); ++c) {
            loop.push_back(static_cast<int>(meshData.normalValues.size() / 3));
            meshData.normalValues.push_back(n.x);
            meshData.normalValues.push_back(n.y);
            meshData.normalValues.push_back(n.z);
        }
        meshData.normalLoops.push_back(std::move(loop));
    }
}

void AddSolidFace(PrimitiveGenerator::PrimitiveMeshData& result, std::vector<int> face) {
    if (FaceNormal(result, face).Dot(FaceCenter(result, face)) < 0.0f)
        std::reverse(face.begin(), face.end());
    std::vector<Vec2> uvs;
    uvs.reserve(face.size());
    for (size_t i = 0; i < face.size(); ++i) {
        const float angle = (2.0f * clay::ext::kPi * static_cast<float>(i)) / static_cast<float>(face.size());
        uvs.push_back({0.5f + 0.5f * std::cos(angle), 0.5f + 0.5f * std::sin(angle)});
    }
    AddFace(result, std::move(face), std::move(uvs));
}

PrimitiveGenerator::PrimitiveMeshData MakeSolidMesh(
    std::vector<Vec3> points,
    const std::vector<std::vector<int>>& faces,
    float size) {
    float maxAbs = 0.0f;
    for (const Vec3& p : points) {
        maxAbs = std::max(maxAbs, std::abs(p.x));
        maxAbs = std::max(maxAbs, std::abs(p.y));
        maxAbs = std::max(maxAbs, std::abs(p.z));
    }
    const float scale = maxAbs > 0.0f ? (size * 0.5f) / maxAbs : 1.0f;

    PrimitiveGenerator::PrimitiveMeshData result;
    result.verts.reserve(points.size() * 3);
    for (Vec3 p : points) {
        p = p * scale;
        result.verts.push_back(p.x);
        result.verts.push_back(p.y);
        result.verts.push_back(p.z);
    }
    for (const auto& face : faces) AddSolidFace(result, face);
    result.generatedNormalMode = PrimitiveGenerator::GeneratedNormalMode::Hard;
    return result;
}

void BuildIcosahedronInputs(std::vector<Vec3>& points,
                            std::vector<std::vector<int>>& faces) {
    const float phi = (1.0f + std::sqrt(5.0f)) * 0.5f;
    points = {
        {-1.0f,  phi, 0.0f}, { 1.0f,  phi, 0.0f},
        {-1.0f, -phi, 0.0f}, { 1.0f, -phi, 0.0f},
        {0.0f, -1.0f,  phi}, {0.0f,  1.0f,  phi},
        {0.0f, -1.0f, -phi}, {0.0f,  1.0f, -phi},
        { phi, 0.0f, -1.0f}, { phi, 0.0f,  1.0f},
        {-phi, 0.0f, -1.0f}, {-phi, 0.0f,  1.0f}
    };
    faces = {
        {0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
        {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
        {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
        {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}
    };
}

Vec2 DiskUV(float angle, float centerU = 0.5f, float centerV = 0.5f, float radius = 0.5f) {
    return {centerU + radius * std::cos(angle), centerV + radius * std::sin(angle)};
}

Vec3 MeshPoint(const PrimitiveGenerator::PrimitiveMeshData& meshData, int index) {
    const int i3 = index * 3;
    if (index < 0 || i3 + 2 >= static_cast<int>(meshData.verts.size())) return {};
    return {meshData.verts[i3], meshData.verts[i3 + 1], meshData.verts[i3 + 2]};
}

float Component(Vec3 point, int axis) {
    switch (axis) {
        case 0: return point.x;
        case 1: return point.y;
        default: return point.z;
    }
}

std::vector<float> GenerateBoxProjectedLoopUVs(
    const PrimitiveGenerator::PrimitiveMeshData& meshData) {
    if (meshData.verts.size() < 3 || meshData.faces.empty()) return {};

    Vec3 minPoint{meshData.verts[0], meshData.verts[1], meshData.verts[2]};
    Vec3 maxPoint = minPoint;
    for (size_t i = 3; i + 2 < meshData.verts.size(); i += 3) {
        minPoint.x = std::min(minPoint.x, meshData.verts[i]);
        minPoint.y = std::min(minPoint.y, meshData.verts[i + 1]);
        minPoint.z = std::min(minPoint.z, meshData.verts[i + 2]);
        maxPoint.x = std::max(maxPoint.x, meshData.verts[i]);
        maxPoint.y = std::max(maxPoint.y, meshData.verts[i + 1]);
        maxPoint.z = std::max(maxPoint.z, meshData.verts[i + 2]);
    }

    std::vector<float> loopUVs;
    loopUVs.reserve(CornerCount(meshData.faces) * 2);

    auto appendProjectedUV = [&](Vec3 point, int uAxis, int vAxis, bool flipU, bool flipV) {
        const float minU = Component(minPoint, uAxis);
        const float minV = Component(minPoint, vAxis);
        const float sizeU = std::max(Component(maxPoint, uAxis) - minU, 1e-6f);
        const float sizeV = std::max(Component(maxPoint, vAxis) - minV, 1e-6f);
        float u = (Component(point, uAxis) - minU) / sizeU;
        float v = (Component(point, vAxis) - minV) / sizeV;
        if (flipU) u = 1.0f - u;
        if (flipV) v = 1.0f - v;
        loopUVs.push_back(u);
        loopUVs.push_back(v);
    };

    for (const auto& face : meshData.faces) {
        int uAxis = 0;
        int vAxis = 2;
        bool flipU = false;
        bool flipV = true;
        if (face.size() >= 3) {
            const Vec3 p0 = MeshPoint(meshData, face[0]);
            const Vec3 p1 = MeshPoint(meshData, face[1]);
            const Vec3 p2 = MeshPoint(meshData, face[2]);
            const Vec3 normal = (p1 - p0).Cross(p2 - p0);
            const float ax = std::abs(normal.x);
            const float ay = std::abs(normal.y);
            const float az = std::abs(normal.z);
            if (ax >= ay && ax >= az) {
                uAxis = 2; vAxis = 1; flipU = normal.x >= 0.0f; flipV = false;
            } else if (ay >= ax && ay >= az) {
                uAxis = 0; vAxis = 2; flipU = false; flipV = normal.y >= 0.0f;
            } else {
                uAxis = 0; vAxis = 1; flipU = normal.z < 0.0f; flipV = false;
            }
        }
        for (int vi : face) {
            appendProjectedUV(MeshPoint(meshData, vi), uAxis, vAxis, flipU, flipV);
        }
    }
    return loopUVs;
}

} // namespace

bool PrimitiveGenerator::PrimitiveMeshData::HasUVs() const {
    return !uvs.empty() && uvs.size() == (verts.size() / 3) * 2;
}

bool PrimitiveGenerator::PrimitiveMeshData::HasLoopUVs() const {
    return !loopUVs.empty() && loopUVs.size() == CornerCount(faces) * 2;
}

bool PrimitiveGenerator::PrimitiveMeshData::HasNormals() const {
    if (normalValues.empty() || normalLoops.empty()) return false;
    if (normalValues.size() % 3 != 0) return false;
    if (normalLoops.size() != faces.size()) return false;
    for (size_t i = 0; i < faces.size(); ++i) {
        if (normalLoops[i].size() != faces[i].size()) return false;
    }
    return true;
}

PrimitiveGenerator::IndexedPrimitiveMesh PrimitiveGenerator::BuildIndexedMesh(
    PrimitiveMeshData meshData,
    const std::string& uvSetName) {
    IndexedPrimitiveMesh out;
    out.uvSetName = uvSetName.empty() ? "UVMap" : uvSetName;
    out.normalSetName = meshData.normalSetName.empty() ? "normals" : meshData.normalSetName;

    const bool hasLoopUVs = meshData.HasLoopUVs();
    const bool hasUVs = meshData.HasUVs();
    if (!meshData.HasNormals()) {
        if (meshData.generatedNormalMode == GeneratedNormalMode::Hard)
            GenerateHardNormalSet(meshData);
        else
            GenerateSmoothNormalSet(meshData);
    }

    std::vector<float> loopUVs = std::move(meshData.loopUVs);
    std::vector<float> uvs = std::move(meshData.uvs);
    if (!hasLoopUVs && !hasUVs) {
        loopUVs = GenerateBoxProjectedLoopUVs(meshData);
    }

    out.vertices = std::move(meshData.verts);
    out.faces = std::move(meshData.faces);
    out.faceVertexCounts.reserve(out.faces.size());
    for (const auto& f : out.faces)
        out.faceVertexCounts.push_back(static_cast<uint32_t>(f.size()));

    if (hasLoopUVs || !loopUVs.empty()) {
        const size_t uvCount = loopUVs.size() / 2;
        out.uvValues.reserve(uvCount);
        for (size_t i = 0; i < uvCount; ++i)
            out.uvValues.push_back({loopUVs[i * 2], loopUVs[i * 2 + 1]});
        out.uvLoopIndices.reserve(uvCount);
        int32_t idx = 0;
        for (const auto& f : out.faces) {
            for (size_t c = 0; c < f.size(); ++c)
                out.uvLoopIndices.push_back(idx++);
        }
    } else if (hasUVs) {
        const size_t uvCount = uvs.size() / 2;
        out.uvValues.reserve(uvCount);
        for (size_t i = 0; i < uvCount; ++i)
            out.uvValues.push_back({uvs[i * 2], uvs[i * 2 + 1]});
        for (const auto& f : out.faces) {
            for (int vi : f)
                out.uvLoopIndices.push_back(static_cast<int32_t>(vi));
        }
    }

    out.normalValues = std::move(meshData.normalValues);
    out.normalLoops = std::move(meshData.normalLoops);
    return out;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GeneratePlane(
    int xDiv, int zDiv, float xSize, float zSize) {
    PrimitiveMeshData result;
    const float halfX = xSize / 2.0f;
    const float halfZ = zSize / 2.0f;

    for (int z = 0; z <= zDiv; ++z) {
        for (int x = 0; x <= xDiv; ++x) {
            const float vx = -halfX + (float(x) / float(xDiv)) * xSize;
            const float vz = -halfZ + (float(z) / float(zDiv)) * zSize;
            result.verts.push_back(vx);
            result.verts.push_back(0.0f);
            result.verts.push_back(vz);
        }
    }

    for (int z = 0; z < zDiv; ++z) {
        for (int x = 0; x < xDiv; ++x) {
            const int first = z * (xDiv + 1) + x;
            const int second = first + xDiv + 1;
            const float u0 = float(x) / float(xDiv);
            const float u1 = float(x + 1) / float(xDiv);
            const float v0 = 1.0f - float(z) / float(zDiv);
            const float v1 = 1.0f - float(z + 1) / float(zDiv);
            AddFace(result,
                    {first, second, second + 1, first + 1},
                    {{u0, v0}, {u0, v1}, {u1, v1}, {u1, v0}});
        }
    }
    return result;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GenerateCube(
    int xDiv, int yDiv, int zDiv, float size) {
    PrimitiveMeshData result;
    const float halfSize = size / 2.0f;
    std::map<std::string, int> vertMap;

    auto addVert = [&](float x, float y, float z) -> int {
        const std::string key = MakeVertKey(x, y, z);
        const auto it = vertMap.find(key);
        if (it != vertMap.end()) return it->second;
        const int idx = static_cast<int>(result.verts.size() / 3);
        result.verts.push_back(x);
        result.verts.push_back(y);
        result.verts.push_back(z);
        vertMap[key] = idx;
        return idx;
    };

    // Front (+Z)
    for (int i = 0; i < xDiv; ++i) {
        for (int j = 0; j < yDiv; ++j) {
            const float x0 = -halfSize + (float(i) / float(xDiv)) * size;
            const float x1 = -halfSize + (float(i + 1) / float(xDiv)) * size;
            const float y0 = -halfSize + (float(j) / float(yDiv)) * size;
            const float y1 = -halfSize + (float(j + 1) / float(yDiv)) * size;
            const float u0 = float(i) / float(xDiv);
            const float u1 = float(i + 1) / float(xDiv);
            const float t0 = float(j) / float(yDiv);
            const float t1 = float(j + 1) / float(yDiv);
            const int a = addVert(x0, y0, halfSize);
            const int b = addVert(x1, y0, halfSize);
            const int c = addVert(x1, y1, halfSize);
            const int d = addVert(x0, y1, halfSize);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(1, 1, u0, t0), AtlasUV(1, 1, u1, t0),
                     AtlasUV(1, 1, u1, t1), AtlasUV(1, 1, u0, t1)});
        }
    }

    // Back (-Z)
    for (int i = 0; i < xDiv; ++i) {
        for (int j = 0; j < yDiv; ++j) {
            const float x0 = -halfSize + (float(i) / float(xDiv)) * size;
            const float x1 = -halfSize + (float(i + 1) / float(xDiv)) * size;
            const float y0 = -halfSize + (float(j) / float(yDiv)) * size;
            const float y1 = -halfSize + (float(j + 1) / float(yDiv)) * size;
            const float u0 = 1.0f - float(i) / float(xDiv);
            const float u1 = 1.0f - float(i + 1) / float(xDiv);
            const float t0 = float(j) / float(yDiv);
            const float t1 = float(j + 1) / float(yDiv);
            const int a = addVert(x0, y0, -halfSize);
            const int b = addVert(x0, y1, -halfSize);
            const int c = addVert(x1, y1, -halfSize);
            const int d = addVert(x1, y0, -halfSize);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(3, 1, u0, t0), AtlasUV(3, 1, u0, t1),
                     AtlasUV(3, 1, u1, t1), AtlasUV(3, 1, u1, t0)});
        }
    }

    // Top (+Y)
    for (int i = 0; i < xDiv; ++i) {
        for (int k = 0; k < zDiv; ++k) {
            const float x0 = -halfSize + (float(i) / float(xDiv)) * size;
            const float x1 = -halfSize + (float(i + 1) / float(xDiv)) * size;
            const float z0 = -halfSize + (float(k) / float(zDiv)) * size;
            const float z1 = -halfSize + (float(k + 1) / float(zDiv)) * size;
            const float u0 = float(i) / float(xDiv);
            const float u1 = float(i + 1) / float(xDiv);
            const float t0 = 1.0f - float(k) / float(zDiv);
            const float t1 = 1.0f - float(k + 1) / float(zDiv);
            const int a = addVert(x0, halfSize, z0);
            const int b = addVert(x0, halfSize, z1);
            const int c = addVert(x1, halfSize, z1);
            const int d = addVert(x1, halfSize, z0);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(1, 2, u0, t0), AtlasUV(1, 2, u0, t1),
                     AtlasUV(1, 2, u1, t1), AtlasUV(1, 2, u1, t0)});
        }
    }

    // Bottom (-Y)
    for (int i = 0; i < xDiv; ++i) {
        for (int k = 0; k < zDiv; ++k) {
            const float x0 = -halfSize + (float(i) / float(xDiv)) * size;
            const float x1 = -halfSize + (float(i + 1) / float(xDiv)) * size;
            const float z0 = -halfSize + (float(k) / float(zDiv)) * size;
            const float z1 = -halfSize + (float(k + 1) / float(zDiv)) * size;
            const float u0 = float(i) / float(xDiv);
            const float u1 = float(i + 1) / float(xDiv);
            const float t0 = float(k) / float(zDiv);
            const float t1 = float(k + 1) / float(zDiv);
            const int a = addVert(x0, -halfSize, z0);
            const int b = addVert(x1, -halfSize, z0);
            const int c = addVert(x1, -halfSize, z1);
            const int d = addVert(x0, -halfSize, z1);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(1, 0, u0, t0), AtlasUV(1, 0, u1, t0),
                     AtlasUV(1, 0, u1, t1), AtlasUV(1, 0, u0, t1)});
        }
    }

    // Right (+X)
    for (int k = 0; k < zDiv; ++k) {
        for (int j = 0; j < yDiv; ++j) {
            const float z0 = -halfSize + (float(k) / float(zDiv)) * size;
            const float z1 = -halfSize + (float(k + 1) / float(zDiv)) * size;
            const float y0 = -halfSize + (float(j) / float(yDiv)) * size;
            const float y1 = -halfSize + (float(j + 1) / float(yDiv)) * size;
            const float u0 = 1.0f - float(k) / float(zDiv);
            const float u1 = 1.0f - float(k + 1) / float(zDiv);
            const float t0 = float(j) / float(yDiv);
            const float t1 = float(j + 1) / float(yDiv);
            const int a = addVert(halfSize, y0, z0);
            const int b = addVert(halfSize, y1, z0);
            const int c = addVert(halfSize, y1, z1);
            const int d = addVert(halfSize, y0, z1);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(2, 1, u0, t0), AtlasUV(2, 1, u0, t1),
                     AtlasUV(2, 1, u1, t1), AtlasUV(2, 1, u1, t0)});
        }
    }

    // Left (-X)
    for (int k = 0; k < zDiv; ++k) {
        for (int j = 0; j < yDiv; ++j) {
            const float z0 = -halfSize + (float(k) / float(zDiv)) * size;
            const float z1 = -halfSize + (float(k + 1) / float(zDiv)) * size;
            const float y0 = -halfSize + (float(j) / float(yDiv)) * size;
            const float y1 = -halfSize + (float(j + 1) / float(yDiv)) * size;
            const float u0 = float(k) / float(zDiv);
            const float u1 = float(k + 1) / float(zDiv);
            const float t0 = float(j) / float(yDiv);
            const float t1 = float(j + 1) / float(yDiv);
            const int a = addVert(-halfSize, y0, z0);
            const int b = addVert(-halfSize, y0, z1);
            const int c = addVert(-halfSize, y1, z1);
            const int d = addVert(-halfSize, y1, z0);
            AddFace(result, {a, b, c, d},
                    {AtlasUV(0, 1, u0, t0), AtlasUV(0, 1, u1, t0),
                     AtlasUV(0, 1, u1, t1), AtlasUV(0, 1, u0, t1)});
        }
    }

    result.generatedNormalMode = GeneratedNormalMode::Hard;
    return result;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GeneratePlatonicSolid(
    PlatonicSolidType type, float size) {
    switch (type) {
        case PlatonicSolidType::Tetrahedron:
            return MakeSolidMesh(
                {{ 1.0f,  1.0f,  1.0f}, {-1.0f, -1.0f,  1.0f},
                 {-1.0f,  1.0f, -1.0f}, { 1.0f, -1.0f, -1.0f}},
                {{0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2}},
                size);
        case PlatonicSolidType::Cube:
            return GenerateCube(1, 1, 1, size);
        case PlatonicSolidType::Octahedron:
            return MakeSolidMesh(
                {{ 1.0f,  0.0f,  0.0f}, {-1.0f,  0.0f,  0.0f},
                 { 0.0f,  1.0f,  0.0f}, { 0.0f, -1.0f,  0.0f},
                 { 0.0f,  0.0f,  1.0f}, { 0.0f,  0.0f, -1.0f}},
                {{0, 2, 4}, {4, 2, 1}, {1, 2, 5}, {5, 2, 0},
                 {0, 4, 3}, {4, 1, 3}, {1, 5, 3}, {5, 0, 3}},
                size);
        case PlatonicSolidType::Dodecahedron: {
            std::vector<Vec3> icosaPoints;
            std::vector<std::vector<int>> icosaFaces;
            BuildIcosahedronInputs(icosaPoints, icosaFaces);

            const PrimitiveMeshData icosaMesh = MakeSolidMesh(icosaPoints, icosaFaces, 1.0f);
            std::vector<Vec3> dodecaPoints;
            dodecaPoints.reserve(icosaMesh.faces.size());
            for (const auto& face : icosaMesh.faces)
                dodecaPoints.push_back(FaceCenter(icosaMesh, face).Normalized());

            std::vector<std::vector<int>> dodecaFaces;
            dodecaFaces.reserve(icosaPoints.size());
            for (int vi = 0; vi < static_cast<int>(icosaPoints.size()); ++vi) {
                std::vector<int> adj;
                for (int fi = 0; fi < static_cast<int>(icosaMesh.faces.size()); ++fi) {
                    const auto& face = icosaMesh.faces[fi];
                    if (std::find(face.begin(), face.end(), vi) != face.end())
                        adj.push_back(fi);
                }
                const Vec3 normal = SolidPoint(icosaMesh, vi).Normalized();
                const Vec3 ref = (dodecaPoints[adj.front()] - normal * dodecaPoints[adj.front()].Dot(normal)).Normalized();
                const Vec3 tangent = normal.Cross(ref);
                std::sort(adj.begin(), adj.end(), [&](int a, int b) {
                    const Vec3 pa = dodecaPoints[a];
                    const Vec3 pb = dodecaPoints[b];
                    return std::atan2(pa.Dot(tangent), pa.Dot(ref)) <
                           std::atan2(pb.Dot(tangent), pb.Dot(ref));
                });
                dodecaFaces.push_back(std::move(adj));
            }
            return MakeSolidMesh(std::move(dodecaPoints), dodecaFaces, size);
        }
        case PlatonicSolidType::Icosahedron: {
            std::vector<Vec3> points;
            std::vector<std::vector<int>> faces;
            BuildIcosahedronInputs(points, faces);
            return MakeSolidMesh(std::move(points), faces, size);
        }
    }
    return GenerateCube(1, 1, 1, size);
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GenerateSphere(
    int vertDiv, int horizDiv, float radius) {
    PrimitiveMeshData result;
    const float kPi = 3.14159265358979f;

    const int northIdx = 0;
    result.verts.push_back(0.0f);
    result.verts.push_back(radius);
    result.verts.push_back(0.0f);

    for (int lat = 1; lat < vertDiv; ++lat) {
        const float theta = (float(lat) / float(vertDiv)) * kPi;
        const float sinTheta = std::sin(theta);
        const float cosTheta = std::cos(theta);
        for (int lon = 0; lon < horizDiv; ++lon) {
            const float phi = (float(lon) / float(horizDiv)) * kPi * 2.0f;
            result.verts.push_back(radius * sinTheta * std::cos(phi));
            result.verts.push_back(radius * cosTheta);
            result.verts.push_back(radius * sinTheta * std::sin(phi));
        }
    }

    const int southIdx = 1 + (vertDiv - 1) * horizDiv;
    result.verts.push_back(0.0f);
    result.verts.push_back(-radius);
    result.verts.push_back(0.0f);

    auto ringIdx = [&](int ring, int lon) {
        return 1 + ring * horizDiv + (lon % horizDiv);
    };

    for (int lon = 0; lon < horizDiv; ++lon) {
        const float u0 = 1.0f - float(lon) / float(horizDiv);
        const float u1 = 1.0f - float(lon + 1) / float(horizDiv);
        const float uMid = (u0 + u1) * 0.5f;
        const float vRing = 1.0f - (1.0f / float(vertDiv));
        AddFace(result,
                {northIdx, ringIdx(0, lon + 1), ringIdx(0, lon)},
                {{uMid, 1.0f}, {u1, vRing}, {u0, vRing}});
    }

    for (int lat = 0; lat < vertDiv - 2; ++lat) {
        for (int lon = 0; lon < horizDiv; ++lon) {
            const float u0 = 1.0f - float(lon) / float(horizDiv);
            const float u1 = 1.0f - float(lon + 1) / float(horizDiv);
            const float v0 = 1.0f - (float(lat + 1) / float(vertDiv));
            const float v1 = 1.0f - (float(lat + 2) / float(vertDiv));
            AddFace(result,
                    {ringIdx(lat, lon), ringIdx(lat, lon + 1),
                     ringIdx(lat + 1, lon + 1), ringIdx(lat + 1, lon)},
                    {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}});
        }
    }

    const int lastRing = vertDiv - 2;
    for (int lon = 0; lon < horizDiv; ++lon) {
        const float u0 = 1.0f - float(lon) / float(horizDiv);
        const float u1 = 1.0f - float(lon + 1) / float(horizDiv);
        const float uMid = (u0 + u1) * 0.5f;
        const float vRing = 1.0f / float(vertDiv);
        AddFace(result,
                {ringIdx(lastRing, lon), ringIdx(lastRing, lon + 1), southIdx},
                {{u0, vRing}, {u1, vRing}, {uMid, 0.0f}});
    }

    GenerateOriginRadialNormalSet(result);
    return result;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GenerateCone(
    float height, int divisions, float radius) {
    PrimitiveMeshData result;
    const float kPi = 3.14159265358979f;

    result.verts.insert(result.verts.end(), {0.0f, height, 0.0f});
    const int apexIdx = 0;
    result.verts.insert(result.verts.end(), {0.0f, 0.0f, 0.0f});

    const int baseStart = 2;
    for (int i = 0; i < divisions; ++i) {
        const float angle = (float(i) / float(divisions)) * kPi * 2.0f;
        result.verts.push_back(radius * std::cos(angle));
        result.verts.push_back(0.0f);
        result.verts.push_back(radius * std::sin(angle));
    }

    for (int i = 0; i < divisions; ++i) {
        const int curr = baseStart + i;
        const int next = baseStart + ((i + 1) % divisions);
        const float u0 = 1.0f - float(i) / float(divisions);
        const float u1 = 1.0f - float(i + 1) / float(divisions);
        const float uMid = (u0 + u1) * 0.5f;
        AddFace(result, {apexIdx, next, curr}, {{uMid, 0.75f}, {u1, 0.0f}, {u0, 0.0f}});
    }

    GenerateSmoothNormalSet(result);

    std::vector<int> baseFace;
    std::vector<Vec2> baseUVs;
    baseFace.reserve(divisions);
    baseUVs.reserve(divisions);
    for (int i = 0; i < divisions; ++i) {
        const float angle = (float(i) / float(divisions)) * kPi * 2.0f;
        baseFace.push_back(baseStart + i);
        baseUVs.push_back(DiskUV(angle, 0.5f, 0.875f, 0.125f));
    }
    Vec3 baseNormal = FaceNormal(result, baseFace).Normalized();
    if (baseNormal.Length() <= 0.000001f) baseNormal = {0.0f, -1.0f, 0.0f};
    AddFace(result, std::move(baseFace), std::move(baseUVs));

    const int baseNormalIndex = static_cast<int>(result.normalValues.size() / 3);
    result.normalValues.insert(result.normalValues.end(), {baseNormal.x, baseNormal.y, baseNormal.z});
    result.normalLoops.emplace_back(result.faces.back().size(), baseNormalIndex);
    return result;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GenerateCylinder(
    float height, int lengthDivisions, int widthDivisions, float radius,
    bool fillTop, bool fillBottom) {
    PrimitiveMeshData result;
    const float kPi = 3.14159265358979f;
    lengthDivisions = std::max(1, lengthDivisions);
    widthDivisions = std::max(3, widthDivisions);

    const int bottomStart = 0;
    for (int y = 0; y <= lengthDivisions; ++y) {
        const float t = float(y) / float(lengthDivisions);
        const float ringY = height * t;
        for (int i = 0; i < widthDivisions; ++i) {
            const float angle = (float(i) / float(widthDivisions)) * kPi * 2.0f;
            result.verts.push_back(radius * std::cos(angle));
            result.verts.push_back(ringY);
            result.verts.push_back(radius * std::sin(angle));
        }
    }
    const int topStart = lengthDivisions * widthDivisions;

    for (int y = 0; y < lengthDivisions; ++y) {
        const int lowerStart = y * widthDivisions;
        const int upperStart = (y + 1) * widthDivisions;
        const float v0 = 0.75f * float(y) / float(lengthDivisions);
        const float v1 = 0.75f * float(y + 1) / float(lengthDivisions);
        for (int i = 0; i < widthDivisions; ++i) {
            const int bCurr = lowerStart + i;
            const int bNext = lowerStart + ((i + 1) % widthDivisions);
            const int tCurr = upperStart + i;
            const int tNext = upperStart + ((i + 1) % widthDivisions);
            const float u0 = 1.0f - float(i) / float(widthDivisions);
            const float u1 = 1.0f - float(i + 1) / float(widthDivisions);
            AddFace(result, {bCurr, tCurr, tNext, bNext},
                    {{u0, v0}, {u0, v1}, {u1, v1}, {u1, v0}});
        }
    }

    GenerateSmoothNormalSet(result);

    if (fillBottom) {
        const int bottomCenter = static_cast<int>(result.verts.size() / 3);
        result.verts.insert(result.verts.end(), {0.0f, 0.0f, 0.0f});
        const int bottomNormal = static_cast<int>(result.normalValues.size() / 3);
        result.normalValues.insert(result.normalValues.end(), {0.0f, -1.0f, 0.0f});
        for (int i = 0; i < widthDivisions; ++i) {
            const int next = (i + 1) % widthDivisions;
            const float angle = (float(i) / float(widthDivisions)) * kPi * 2.0f;
            const float nextAngle = (float(i + 1) / float(widthDivisions)) * kPi * 2.0f;
            AddFace(result, {bottomCenter, bottomStart + i, bottomStart + next},
                    {{0.25f, 0.875f},
                     DiskUV(angle, 0.25f, 0.875f, 0.125f),
                     DiskUV(nextAngle, 0.25f, 0.875f, 0.125f)});
            result.normalLoops.emplace_back(3, bottomNormal);
        }
    }

    if (fillTop) {
        const int topCenter = static_cast<int>(result.verts.size() / 3);
        result.verts.insert(result.verts.end(), {0.0f, height, 0.0f});
        const int topNormal = static_cast<int>(result.normalValues.size() / 3);
        result.normalValues.insert(result.normalValues.end(), {0.0f, 1.0f, 0.0f});
        for (int i = 0; i < widthDivisions; ++i) {
            const int next = (i + 1) % widthDivisions;
            const float angle = (float(i) / float(widthDivisions)) * kPi * 2.0f;
            const float nextAngle = (float(i + 1) / float(widthDivisions)) * kPi * 2.0f;
            AddFace(result, {topCenter, topStart + next, topStart + i},
                    {{0.75f, 0.875f},
                     DiskUV(-nextAngle, 0.75f, 0.875f, 0.125f),
                     DiskUV(-angle, 0.75f, 0.875f, 0.125f)});
            result.normalLoops.emplace_back(3, topNormal);
        }
    }

    return result;
}

PrimitiveGenerator::PrimitiveMeshData PrimitiveGenerator::GenerateTorus(
    float innerRadius, float outerRadius, int tubeSegments, int radialSegments) {
    PrimitiveMeshData result;
    const float kPi = 3.14159265358979f;
    const float tubeRadius = innerRadius;
    const float torusRadius = outerRadius;

    for (int i = 0; i < radialSegments; ++i) {
        const float u = (float(i) / float(radialSegments)) * kPi * 2.0f;
        const float cosU = std::cos(u);
        const float sinU = std::sin(u);
        for (int j = 0; j < tubeSegments; ++j) {
            const float v = (float(j) / float(tubeSegments)) * kPi * 2.0f;
            const float cosV = std::cos(v);
            const float sinV = std::sin(v);
            result.verts.push_back((torusRadius + tubeRadius * cosV) * cosU);
            result.verts.push_back(tubeRadius * sinV);
            result.verts.push_back((torusRadius + tubeRadius * cosV) * sinU);
            result.normalValues.push_back(cosV * cosU);
            result.normalValues.push_back(sinV);
            result.normalValues.push_back(cosV * sinU);
        }
    }

    auto vertexIndex = [tubeSegments](int radialIndex, int tubeIndex) {
        return radialIndex * tubeSegments + tubeIndex;
    };

    for (int i = 0; i < radialSegments; ++i) {
        const int nextI = (i + 1) % radialSegments;
        for (int j = 0; j < tubeSegments; ++j) {
            const int nextJ = (j + 1) % tubeSegments;
            const int a = vertexIndex(i, j);
            const int b = vertexIndex(nextI, j);
            const int c = vertexIndex(nextI, nextJ);
            const int d = vertexIndex(i, nextJ);
            const float u0 = 1.0f - float(i) / float(radialSegments);
            const float u1 = 1.0f - float(i + 1) / float(radialSegments);
            const float v0 = float(j) / float(tubeSegments);
            const float v1 = float(j + 1) / float(tubeSegments);
            AddFace(result, {a, d, c, b}, {{u0, v0}, {u0, v1}, {u1, v1}, {u1, v0}});
        }
    }

    result.normalLoops = result.faces;
    return result;
}

} // namespace clay::primitives
