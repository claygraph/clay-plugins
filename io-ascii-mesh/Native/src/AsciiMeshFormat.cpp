/**
 * @file AsciiMeshFormat.cpp
 * @brief Official MIT custom ASCII mesh format (.claymesh) via clay.io.v1.
 *
 * Proves lossless multi-mesh, arbitrary N-gon import & export directly through
 * Clay Graph's IORegistry with zero core/USD linkage.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/io.hpp>

#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace {

class AsciiMeshFormatExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::IoFormatSpec fmt;
        fmt.formatId = "clay.io.ascii_mesh";
        fmt.displayName = "Clay ASCII Mesh (.claymesh)";
        fmt.importExtensions = {"claymesh"};
        fmt.exportExtensions = {"claymesh"};

        fmt.exportMeshes = [](const std::string& path,
                              std::span<const ClayIoMeshView> meshes,
                              std::string& err) {
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (!out) {
                err = "Could not open .claymesh file for writing: " + path;
                return false;
            }
            out << "# CLAYMESH 1\n";
            out << std::setprecision(9);
            for (const auto& m : meshes) {
                out << "mesh " << (m.name && *m.name ? m.name : "Mesh") << "\n";
                for (uint64_t i = 0; i < m.vertex_count; ++i) {
                    out << "v " << m.positions[i].x << " "
                        << m.positions[i].y << " " << m.positions[i].z << "\n";
                }
                uint64_t cursor = 0;
                for (uint64_t f = 0; f < m.face_count; ++f) {
                    const uint32_t cnt = m.face_vertex_counts[f];
                    out << "f";
                    for (uint32_t k = 0; k < cnt && cursor + k < m.index_count; ++k)
                        out << " " << m.face_vertex_indices[cursor + k];
                    out << "\n";
                    cursor += cnt;
                }
            }
            if (!out.good()) {
                err = "I/O write failure while exporting .claymesh.";
                return false;
            }
            return true;
        };

        fmt.importFile = [](const std::string& path,
                            const clay::ext::IoImportBuilder& builder,
                            std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in) {
                err = "Could not open .claymesh file: " + path;
                return false;
            }
            clay::ext::IoMeshData current;
            current.name = "ClayMesh";
            bool hasCurrent = false;
            std::string line;
            while (std::getline(in, line)) {
                if (line.empty() || line[0] == '#')
                    continue;
                std::istringstream iss(line);
                std::string token;
                if (!(iss >> token))
                    continue;
                if (token == "mesh") {
                    if (hasCurrent && !current.positions.empty()) {
                        if (!builder.AddMesh(current, err))
                            return false;
                        current = {};
                    }
                    std::string meshName;
                    if (iss >> meshName)
                        current.name = std::move(meshName);
                    else
                        current.name = "ClayMesh";
                    hasCurrent = true;
                } else if (token == "v") {
                    ClayVec3 p{};
                    if (iss >> p.x >> p.y >> p.z) {
                        current.positions.push_back(p);
                        hasCurrent = true;
                    }
                } else if (token == "f") {
                    uint32_t idx = 0;
                    uint32_t cnt = 0;
                    while (iss >> idx) {
                        current.faceVertexIndices.push_back(idx);
                        ++cnt;
                    }
                    if (cnt >= 3) {
                        current.faceVertexCounts.push_back(cnt);
                        hasCurrent = true;
                    }
                }
            }
            if (hasCurrent && !current.positions.empty())
                return builder.AddMesh(current, err);
            return true;
        };

        if (!io_.RegisterFormat(host, std::move(fmt), error))
            return false;
        host.LogInfo("Loaded official MIT clay.io.ascii_mesh.");
        return true;
    }

    void Shutdown() override { io_.Clear(); }

private:
    clay::ext::IoRegistryHandle io_;
};

} // namespace

CLAY_REGISTER_EXTENSION(AsciiMeshFormatExtension)
