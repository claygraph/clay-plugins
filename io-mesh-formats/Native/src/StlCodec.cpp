/**
 * @file StlCodec.cpp
 * @brief Clean-room Stereolithography (STL) ASCII & Binary importer/exporter for clay.io.
 */
#include "StlCodec.hpp"
#include "MeshFormatsCommon.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace clay::ext::mesh_formats {
namespace {

struct WeldKey {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    bool operator==(const WeldKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

uint32_t FloatBitsForHash(float value) noexcept {
    if (value == 0.0f)
        return 0u;
    uint32_t bits = 0u;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

struct WeldKeyHash {
    size_t operator()(const WeldKey& key) const noexcept {
        uint64_t h = 1469598103934665603ull;
        auto mix = [&](uint32_t bits) {
            h ^= bits;
            h *= 1099511628211ull;
        };
        mix(FloatBitsForHash(key.x));
        mix(FloatBitsForHash(key.y));
        mix(FloatBitsForHash(key.z));
        return static_cast<size_t>(h);
    }
};

uint32_t GetOrCreateWeldedVertex(std::vector<ClayVec3>& positions,
                                 std::unordered_map<WeldKey, uint32_t, WeldKeyHash>& welded,
                                 float x, float y, float z) {
    const WeldKey key{x, y, z};
    if (const auto it = welded.find(key); it != welded.end())
        return it->second;
    const uint32_t id = static_cast<uint32_t>(positions.size());
    positions.push_back({x, y, z});
    welded.emplace(key, id);
    return id;
}

struct StlTriangle {
    std::array<float, 9> positions{};
    std::array<float, 3> normal{};
    uint16_t attribute = 0u;
};

struct StlMeshGroup {
    std::string solidName;
    std::vector<StlTriangle> triangles;
};

std::string TrimSolidName(std::string name) {
    for (char& c : name) {
        if (c == '\r' || c == '\n' || c == '\t')
            c = ' ';
    }
    return TrimAscii(std::move(name));
}

std::string SolidNameForMesh(const ClayIoMeshView& mesh, size_t index) {
    std::string name = TrimSolidName(mesh.name ? std::string(mesh.name) : std::string{});
    if (!name.empty())
        return name;
    return "ClayGraphMesh_" + std::to_string(index + 1u);
}

uint16_t PackVisCamSolidViewColor(const float color[3]) noexcept {
    auto quantize = [](float value) -> uint16_t {
        const float clamped = std::clamp(value, 0.0f, 1.0f);
        return static_cast<uint16_t>(std::lround(clamped * 31.0f));
    };
    const uint16_t r = quantize(color[0]);
    const uint16_t g = quantize(color[1]);
    const uint16_t b = quantize(color[2]);
    return static_cast<uint16_t>(0x8000u | (r << 10u) | (g << 5u) | b);
}

uint16_t TriangleColorAttribute(const ClayIoPrimvarView* uniformColor,
                                const ClayIoPrimvarView* vertexColor,
                                size_t faceIndex,
                                const std::array<uint32_t, 3>& tri) noexcept {
    float color[3] = {1.0f, 1.0f, 1.0f};
    if (ReadFloatPrimvar(uniformColor, faceIndex, color, 3u))
        return PackVisCamSolidViewColor(color);

    if (!vertexColor)
        return 0u;

    float sum[3] = {0.0f, 0.0f, 0.0f};
    size_t count = 0u;
    for (uint32_t vi : tri) {
        float vc[3] = {1.0f, 1.0f, 1.0f};
        if (!ReadFloatPrimvar(vertexColor, static_cast<size_t>(vi), vc, 3u))
            continue;
        sum[0] += vc[0];
        sum[1] += vc[1];
        sum[2] += vc[2];
        ++count;
    }
    if (count == 0u)
        return 0u;
    color[0] = sum[0] / static_cast<float>(count);
    color[1] = sum[1] / static_cast<float>(count);
    color[2] = sum[2] / static_cast<float>(count);
    return PackVisCamSolidViewColor(color);
}

StlTriangle MakeStlTriangle(std::span<const ClayVec3> vertices,
                            const std::array<uint32_t, 3>& tri,
                            uint16_t attribute) noexcept {
    StlTriangle result;
    result.attribute = attribute;
    auto& t = result.positions;
    for (int i = 0; i < 3; ++i) {
        const ClayVec3 p = vertices[tri[static_cast<size_t>(i)]];
        t[static_cast<size_t>(i) * 3u + 0u] = p.x;
        t[static_cast<size_t>(i) * 3u + 1u] = p.y;
        t[static_cast<size_t>(i) * 3u + 2u] = p.z;
    }
    const float ax = t[3] - t[0];
    const float ay = t[4] - t[1];
    const float az = t[5] - t[2];
    const float bx = t[6] - t[0];
    const float by = t[7] - t[1];
    const float bz = t[8] - t[2];
    float nx = ay * bz - az * by;
    float ny = az * bx - ax * bz;
    float nz = ax * by - ay * bx;
    const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (len > 1.0e-8f) {
        nx /= len;
        ny /= len;
        nz /= len;
    }
    result.normal = {nx, ny, nz};
    return result;
}

} // namespace

bool ImportStlFile(const std::string& path,
                   const std::string& /*optionsJson*/,
                   const IoImportBuilder& builder,
                   std::string& error) {
    std::ifstream file(Utf8Path(path), std::ios::binary);
    if (!file.is_open()) {
        error = "Cannot open: " + path;
        return false;
    }

    file.seekg(0, std::ios::end);
    const std::streamoff fileSize = file.tellg();
    file.seekg(0, std::ios::beg);

    char header[80]{};
    file.read(header, 80);
    bool isBinary = true;

    if (std::strncmp(header, "solid", 5) == 0) {
        bool exactBinarySizeMatch = false;
        if (fileSize >= 84) {
            uint32_t candidateTris = 0u;
            file.read(reinterpret_cast<char*>(&candidateTris), 4);
            if (candidateTris > 0u) {
                const uint64_t expectedBytes = 84ull + 50ull * static_cast<uint64_t>(candidateTris);
                if (expectedBytes == static_cast<uint64_t>(fileSize))
                    exactBinarySizeMatch = true;
            }
        }
        if (!exactBinarySizeMatch) {
            file.clear();
            file.seekg(0, std::ios::beg);
            std::array<char, 256> buf{};
            file.read(buf.data(), static_cast<std::streamsize>(buf.size()));
            const size_t nRead = static_cast<size_t>(file.gcount());
            for (size_t i = 0; i < nRead; ++i) {
                if (buf[i] == '\n') {
                    isBinary = false;
                    break;
                }
            }
        }
    }

    IoMeshData mesh;
    mesh.name = "STL_Mesh";
    std::unordered_map<WeldKey, uint32_t, WeldKeyHash> welded;

    file.clear();
    if (isBinary) {
        file.seekg(80, std::ios::beg);
        uint32_t numTris = 0u;
        file.read(reinterpret_cast<char*>(&numTris), 4);
        if (file) {
            welded.reserve(static_cast<size_t>(numTris) * 3u);
            mesh.positions.reserve(static_cast<size_t>(numTris) * 3u);
            mesh.faceVertexCounts.reserve(numTris);
            mesh.faceVertexIndices.reserve(static_cast<size_t>(numTris) * 3u);
            for (uint32_t i = 0; i < numTris; ++i) {
                float n[3]{};
                float v[9]{};
                uint16_t attr = 0u;
                file.read(reinterpret_cast<char*>(n), 12);
                file.read(reinterpret_cast<char*>(v), 36);
                file.read(reinterpret_cast<char*>(&attr), 2);
                if (!file)
                    break;
                const uint32_t v0 = GetOrCreateWeldedVertex(mesh.positions, welded, v[0], v[1], v[2]);
                const uint32_t v1 = GetOrCreateWeldedVertex(mesh.positions, welded, v[3], v[4], v[5]);
                const uint32_t v2 = GetOrCreateWeldedVertex(mesh.positions, welded, v[6], v[7], v[8]);
                if (v0 != v1 && v1 != v2 && v2 != v0) {
                    mesh.faceVertexCounts.push_back(3u);
                    mesh.faceVertexIndices.push_back(v0);
                    mesh.faceVertexIndices.push_back(v1);
                    mesh.faceVertexIndices.push_back(v2);
                }
            }
        }
    } else {
        file.seekg(0, std::ios::beg);
        std::string line;
        std::vector<uint32_t> face;
        face.reserve(3u);
        while (std::getline(file, line)) {
            const size_t s = line.find_first_not_of(" \t\r\n");
            if (s == std::string::npos)
                continue;
            std::istringstream iss(line.substr(s));
            std::string tok;
            iss >> tok;
            if (tok == "vertex") {
                float x = 0.0f, y = 0.0f, z = 0.0f;
                iss >> x >> y >> z;
                face.push_back(GetOrCreateWeldedVertex(mesh.positions, welded, x, y, z));
            } else if (tok == "endfacet") {
                if (face.size() == 3u &&
                    face[0] != face[1] && face[1] != face[2] && face[2] != face[0]) {
                    mesh.faceVertexCounts.push_back(3u);
                    mesh.faceVertexIndices.push_back(face[0]);
                    mesh.faceVertexIndices.push_back(face[1]);
                    mesh.faceVertexIndices.push_back(face[2]);
                }
                face.clear();
            }
        }
    }

    if (!builder.AddMesh(mesh, error))
        return false;

    builder.ReportProgress(1.0f, "Done");
    return true;
}

bool ExportStlFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error) {
    const JsonOptions opts = JsonOptions::Parse(optionsJson);
    const bool writeBinary = opts.FormatBool("encoding.binary", true);
    const bool applyTransform = opts.FormatBool("geometry.applyTransform", true);

    if (scene.mesh_count == 0u || !scene.meshes) {
        error = "No mesh data to export.";
        return false;
    }

    const std::filesystem::path outPath = Utf8Path(path);
    if (!outPath.parent_path().empty()) {
        std::error_code ec;
        std::filesystem::create_directories(outPath.parent_path(), ec);
        if (ec) {
            error = "Cannot create export directory: " + ec.message();
            return false;
        }
    }

    std::vector<StlMeshGroup> groups;
    groups.reserve(static_cast<size_t>(scene.mesh_count));
    uint64_t totalTriangles = 0u;

    for (uint64_t mi = 0; mi < scene.mesh_count; ++mi) {
        const ClayIoMeshView& mesh = scene.meshes[mi];
        StlMeshGroup group;
        group.solidName = SolidNameForMesh(mesh, static_cast<size_t>(mi));

        const size_t vc = static_cast<size_t>(mesh.vertex_count);
        std::vector<ClayVec3> positions(vc);
        for (size_t i = 0; i < vc && mesh.positions; ++i) {
            positions[i] = applyTransform
                ? TransformPoint(mesh.world_transform, mesh.positions[i])
                : mesh.positions[i];
        }

        const ClayIoPrimvarView* uniformColor = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_UNIFORM, CLAY_IO_PRIMVAR_ROLE_COLOR, "displaycolor");
        const ClayIoPrimvarView* vertexColor = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_IO_PRIMVAR_ROLE_COLOR, "displaycolor");

        TriangulationScratch scratch;
        std::vector<std::array<int, 3>> cornerTris;
        cornerTris.reserve(8u);

        uint64_t cursor = 0u;
        for (uint64_t fi = 0; fi < mesh.face_count && mesh.face_vertex_counts; ++fi) {
            const uint32_t cnt = mesh.face_vertex_counts[fi];
            if (cursor + cnt > mesh.index_count)
                break;
            std::span<const uint32_t> face(mesh.face_vertex_indices + cursor, cnt);
            cornerTris.clear();
            if (TriangulateIndexedFaceCorners(positions, face, cornerTris, &scratch)) {
                for (const auto& c : cornerTris) {
                    const std::array<uint32_t, 3> tri = {
                        face[static_cast<size_t>(c[0])],
                        face[static_cast<size_t>(c[1])],
                        face[static_cast<size_t>(c[2])],
                    };
                    const uint16_t attr = TriangleColorAttribute(
                        uniformColor, vertexColor, static_cast<size_t>(fi), tri);
                    group.triangles.push_back(MakeStlTriangle(positions, tri, attr));
                }
            }
            cursor += cnt;
        }

        if (!group.triangles.empty()) {
            totalTriangles += group.triangles.size();
            groups.push_back(std::move(group));
        }
    }

    if (writeBinary) {
        std::ofstream out(outPath, std::ios::binary);
        if (!out.is_open()) {
            error = "Cannot write: " + path;
            return false;
        }
        char header[80]{};
        if (groups.size() == 1u) {
            std::snprintf(header, sizeof(header), "Clay Graph 3D Export: %.54s",
                          groups[0].solidName.c_str());
        } else {
            std::snprintf(header, sizeof(header), "Clay Graph 3D Export: %zu meshes",
                          groups.size());
        }
        out.write(header, 80);
        if (totalTriangles > std::numeric_limits<uint32_t>::max()) {
            error = "STL export exceeds the format triangle count limit";
            return false;
        }
        const uint32_t count = static_cast<uint32_t>(totalTriangles);
        out.write(reinterpret_cast<const char*>(&count), 4);
        for (const auto& group : groups) {
            for (const auto& tri : group.triangles) {
                out.write(reinterpret_cast<const char*>(tri.normal.data()), 12);
                out.write(reinterpret_cast<const char*>(tri.positions.data()), 36);
                out.write(reinterpret_cast<const char*>(&tri.attribute), 2);
            }
        }
        out.flush();
        if (!out) {
            error = "Failed writing binary STL file.";
            return false;
        }
    } else {
        std::ofstream out(outPath);
        if (!out.is_open()) {
            error = "Cannot write: " + path;
            return false;
        }
        for (const auto& group : groups) {
            out << "solid " << group.solidName << "\n";
            for (const auto& tri : group.triangles) {
                const auto& n = tri.normal;
                const auto& t = tri.positions;
                out << "  facet normal " << n[0] << " " << n[1] << " " << n[2] << "\n";
                out << "    outer loop\n";
                for (int v = 0; v < 3; ++v) {
                    out << "      vertex " << t[static_cast<size_t>(v) * 3u] << " "
                        << t[static_cast<size_t>(v) * 3u + 1u] << " "
                        << t[static_cast<size_t>(v) * 3u + 2u] << "\n";
                }
                out << "    endloop\n";
                out << "  endfacet\n";
            }
            out << "endsolid " << group.solidName << "\n";
        }
        out.flush();
        if (!out) {
            error = "Failed writing ASCII STL file.";
            return false;
        }
    }

    if (progress)
        progress(1.0f, "Done");
    return true;
}

} // namespace clay::ext::mesh_formats
