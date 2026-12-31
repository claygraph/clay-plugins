/**
 * @file OffCodec.cpp
 * @brief Clean-room Object File Format (OFF/COFF/NOFF/CNOFF/STOFF) importer/exporter for clay.io.
 */
#include "OffCodec.hpp"
#include "MeshFormatsCommon.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace clay::ext::mesh_formats {
namespace {

bool EndsWithOff(const std::string& magic) {
    return magic.size() >= 3u && magic.substr(magic.size() - 3u) == "OFF";
}

bool HasVariantFlag(const std::string& magic, char flag) {
    if (!EndsWithOff(magic))
        return false;
    return magic.substr(0, magic.size() - 3u).find(flag) != std::string::npos;
}

bool HasTextureCoordinates(const std::string& magic) {
    if (!EndsWithOff(magic))
        return false;
    return magic.substr(0, magic.size() - 3u).find("ST") != std::string::npos;
}

bool ReadDataLine(std::istream& in, std::string& line) {
    while (std::getline(in, line)) {
        const size_t commentPos = line.find('#');
        if (commentPos != std::string::npos)
            line.erase(commentPos);
        const size_t first = line.find_first_not_of(" \t\r\n");
        if (first != std::string::npos)
            return true;
    }
    return false;
}

struct OffObjectRange {
    std::string name;
    size_t vertexStart = 0;
    size_t vertexCount = 0;
    size_t faceStart = 0;
    size_t faceCount = 0;
    size_t edgeStart = 0;
    size_t edgeCount = 0;
};

} // namespace

bool ImportOffFile(const std::string& path,
                   const std::string& /*optionsJson*/,
                   const IoImportBuilder& builder,
                   std::string& error) {
    std::ifstream file(Utf8Path(path));
    if (!file.is_open()) {
        error = "Cannot open: " + path;
        return false;
    }

    std::string magicLine;
    if (!ReadDataLine(file, magicLine)) {
        error = "Not a valid OFF file";
        return false;
    }
    std::istringstream magicStream(magicLine);
    std::string magic;
    magicStream >> magic;
    if (!EndsWithOff(magic)) {
        error = "Not a valid OFF file";
        return false;
    }

    const bool hasColors = HasVariantFlag(magic, 'C');
    const bool hasNormals = HasVariantFlag(magic, 'N');
    const bool hasTexcoords = HasTextureCoordinates(magic);

    // Some OFF files put "nv nf ne" on the same line after "OFF".
    int nv = 0, nf = 0, ne = 0;
    if (!(magicStream >> nv >> nf >> ne)) {
        std::string countsLine;
        if (!ReadDataLine(file, countsLine)) {
            error = "OFF file is missing counts";
            return false;
        }
        std::istringstream counts(countsLine);
        if (!(counts >> nv >> nf)) {
            error = "OFF file is missing counts";
            return false;
        }
        counts >> ne;
    }
    if (nv < 0 || nf < 0) {
        error = "OFF file has invalid counts";
        return false;
    }

    IoMeshData mesh;
    mesh.name = "OFF_Mesh";
    mesh.positions.assign(static_cast<size_t>(nv), {0.0f, 0.0f, 0.0f});
    std::vector<ClayVec3> normals(static_cast<size_t>(nv), {0.0f, 0.0f, 0.0f});
    std::vector<float> colors(static_cast<size_t>(nv) * 3u, 1.0f);
    std::vector<float> opacity(static_cast<size_t>(nv), 1.0f);
    std::vector<ClayVec2> texcoords(static_cast<size_t>(nv), {0.0f, 0.0f});

    std::vector<float> faceColors;
    faceColors.reserve(static_cast<size_t>(nf) * 3u);
    std::vector<float> faceOpacity;
    faceOpacity.reserve(static_cast<size_t>(nf));
    bool hasFaceColors = false;

    std::string line;
    for (int i = 0; i < nv; ++i) {
        if (!ReadDataLine(file, line))
            break;
        std::istringstream iss(line);
        const size_t ui = static_cast<size_t>(i);
        iss >> mesh.positions[ui].x >> mesh.positions[ui].y >> mesh.positions[ui].z;
        if (hasNormals)
            iss >> normals[ui].x >> normals[ui].y >> normals[ui].z;
        std::vector<double> remaining;
        double value = 0.0;
        while (iss >> value)
            remaining.push_back(value);
        if (hasColors) {
            const size_t colorCount =
                (hasTexcoords && remaining.size() >= 5u) ? (remaining.size() - 2u) : remaining.size();
            const double r = colorCount > 0u ? remaining[0] : 1.0;
            const double g = colorCount > 1u ? remaining[1] : 1.0;
            const double b = colorCount > 2u ? remaining[2] : 1.0;
            const double a = colorCount > 3u ? remaining[3] : 1.0;
            colors[ui * 3u + 0u] = NormalizeColorComponent(r);
            colors[ui * 3u + 1u] = NormalizeColorComponent(g);
            colors[ui * 3u + 2u] = NormalizeColorComponent(b);
            opacity[ui] = NormalizeColorComponent(a);
        }
        if (hasTexcoords && remaining.size() >= 2u) {
            const size_t uvOff = remaining.size() - 2u;
            texcoords[ui].x = static_cast<float>(remaining[uvOff]);
            texcoords[ui].y = static_cast<float>(remaining[uvOff + 1u]);
        }
    }

    for (int i = 0; i < nf; ++i) {
        if (!ReadDataLine(file, line))
            break;
        std::istringstream iss(line);
        int count = 0;
        iss >> count;
        count = std::max(0, count);
        std::vector<uint32_t> face(static_cast<size_t>(count));
        for (int j = 0; j < count; ++j) {
            int vi = 0;
            iss >> vi;
            face[static_cast<size_t>(j)] = static_cast<uint32_t>(std::max(0, vi));
        }
        std::vector<double> remaining;
        double value = 0.0;
        while (iss >> value)
            remaining.push_back(value);
        if (face.size() >= 3u) {
            mesh.faceVertexCounts.push_back(static_cast<uint32_t>(face.size()));
            mesh.faceVertexIndices.insert(mesh.faceVertexIndices.end(), face.begin(), face.end());
            if (remaining.size() >= 3u) {
                hasFaceColors = true;
                faceColors.push_back(NormalizeColorComponent(remaining[0]));
                faceColors.push_back(NormalizeColorComponent(remaining[1]));
                faceColors.push_back(NormalizeColorComponent(remaining[2]));
                faceOpacity.push_back(NormalizeColorComponent(remaining.size() > 3u ? remaining[3] : 1.0));
            } else {
                faceColors.push_back(1.0f);
                faceColors.push_back(1.0f);
                faceColors.push_back(1.0f);
                faceOpacity.push_back(1.0f);
            }
        }
    }

    if (hasNormals && nv > 0) {
        mesh.vertexNormals = std::move(normals);
    }
    if (hasColors && nv > 0) {
        IoPrimvarData colorPv;
        colorPv.name = "displayColor";
        colorPv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
        colorPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        colorPv.role = CLAY_IO_PRIMVAR_ROLE_COLOR;
        colorPv.componentCount = 3u;
        colorPv.elementCount = static_cast<uint64_t>(nv);
        colorPv.assigned.assign(static_cast<size_t>(nv), 1u);
        colorPv.floatValues = std::move(colors);
        mesh.primvars.push_back(std::move(colorPv));

        IoPrimvarData opPv;
        opPv.name = "displayOpacity";
        opPv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
        opPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        opPv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
        opPv.componentCount = 1u;
        opPv.elementCount = static_cast<uint64_t>(nv);
        opPv.assigned.assign(static_cast<size_t>(nv), 1u);
        opPv.floatValues = std::move(opacity);
        mesh.primvars.push_back(std::move(opPv));
    }
    const size_t emittedFaces = mesh.faceVertexCounts.size();
    if (hasFaceColors && faceColors.size() == emittedFaces * 3u && emittedFaces > 0u) {
        IoPrimvarData fcPv;
        fcPv.name = "displayColor";
        fcPv.domain = CLAY_PRIMVAR_DOMAIN_UNIFORM;
        fcPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        fcPv.role = CLAY_IO_PRIMVAR_ROLE_COLOR;
        fcPv.componentCount = 3u;
        fcPv.elementCount = static_cast<uint64_t>(emittedFaces);
        fcPv.assigned.assign(emittedFaces, 1u);
        fcPv.floatValues = std::move(faceColors);
        mesh.primvars.push_back(std::move(fcPv));

        IoPrimvarData foPv;
        foPv.name = "displayOpacity";
        foPv.domain = CLAY_PRIMVAR_DOMAIN_UNIFORM;
        foPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        foPv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
        foPv.componentCount = 1u;
        foPv.elementCount = static_cast<uint64_t>(emittedFaces);
        foPv.assigned.assign(emittedFaces, 1u);
        foPv.floatValues = std::move(faceOpacity);
        mesh.primvars.push_back(std::move(foPv));
    }
    if (hasTexcoords && nv > 0) {
        IoUvSetData uvSet;
        uvSet.name = "UVMap";
        uvSet.values = std::move(texcoords);
        uvSet.loopIndices.reserve(mesh.faceVertexIndices.size());
        for (uint32_t idx : mesh.faceVertexIndices)
            uvSet.loopIndices.push_back(static_cast<int32_t>(idx));
        mesh.uvSets.push_back(std::move(uvSet));
    }

    if (!builder.AddMesh(mesh, error))
        return false;

    builder.ReportProgress(1.0f, "Done");
    return true;
}

bool ExportOffFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error) {
    const JsonOptions opts = JsonOptions::Parse(optionsJson);
    const bool writeNormals = opts.FormatBool("geometry.writeNormals", true);
    const bool applyTransform = opts.FormatBool("geometry.applyTransform", true);

    if (scene.mesh_count == 0u && scene.curve_count == 0u) {
        error = "No mesh or curve data to export.";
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

    std::ofstream out(outPath);
    if (!out.is_open()) {
        error = "Cannot write: " + path;
        return false;
    }

    std::vector<ClayVec3> allVerts;
    std::vector<std::array<int, 4>> allColors;
    std::vector<std::array<int, 4>> allFaceColors;
    std::vector<ClayVec2> allTexcoords;
    std::vector<std::vector<int>> allFaces;
    std::vector<std::pair<int, int>> allEdges;
    std::vector<OffObjectRange> objectRanges;

    int offset = 0;
    bool hasColors = false;
    bool hasFaceColors = false;
    bool hasTexcoords = false;

    for (uint64_t mi = 0; mi < scene.mesh_count && scene.meshes; ++mi) {
        const ClayIoMeshView& mesh = scene.meshes[mi];
        const size_t vc = static_cast<size_t>(mesh.vertex_count);
        const size_t fc = static_cast<size_t>(mesh.face_count);

        OffObjectRange range;
        range.name = CleanCommentToken(mesh.name ? std::string(mesh.name) : std::string{},
                                       "Mesh_" + std::to_string(mi));
        range.vertexStart = allVerts.size();
        range.vertexCount = vc;
        range.faceStart = allFaces.size();
        range.faceCount = fc;
        range.edgeStart = allEdges.size();
        objectRanges.push_back(std::move(range));

        const ClayIoPrimvarView* colorPv = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_IO_PRIMVAR_ROLE_COLOR, "displaycolor");
        const ClayIoPrimvarView* opacityPv = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_VERTEX, CLAY_IO_PRIMVAR_ROLE_GENERIC, "displayopacity");
        const ClayIoPrimvarView* faceColorPv = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_UNIFORM, CLAY_IO_PRIMVAR_ROLE_COLOR, "displaycolor");
        const ClayIoPrimvarView* faceOpacityPv = FindMeshPrimvar(
            mesh, CLAY_PRIMVAR_DOMAIN_UNIFORM, CLAY_IO_PRIMVAR_ROLE_GENERIC, "displayopacity");
        const ClayIoUvSetView* uvSet =
            (mesh.uv_sets && mesh.uv_set_count > 0u && mesh.uv_sets[0].values &&
             mesh.uv_sets[0].value_count > 0u)
                ? &mesh.uv_sets[0]
                : nullptr;

        allVerts.reserve(allVerts.size() + vc);
        for (size_t i = 0; i < vc && mesh.positions; ++i) {
            allVerts.push_back(applyTransform
                ? TransformPoint(mesh.world_transform, mesh.positions[i])
                : mesh.positions[i]);
        }

        std::vector<uint8_t> vertUvAssigned(vc, 0u);
        std::vector<ClayVec2> vertUvs(vc, {0.0f, 0.0f});
        if (uvSet) {
            uint64_t cornerCursor = 0u;
            for (uint64_t fi = 0; fi < mesh.face_count && mesh.face_vertex_counts; ++fi) {
                const uint32_t cnt = mesh.face_vertex_counts[fi];
                if (cornerCursor + cnt > mesh.index_count) break;
                for (uint32_t k = 0; k < cnt; ++k) {
                    const uint64_t cIdx = cornerCursor + k;
                    const uint32_t vi = mesh.face_vertex_indices[cIdx];
                    if (vi >= vc || vertUvAssigned[vi] != 0u) continue;
                    int localUv = -1;
                    if (uvSet->loop_indices && cIdx < uvSet->loop_index_count)
                        localUv = uvSet->loop_indices[cIdx];
                    else if (cIdx < uvSet->value_count)
                        localUv = static_cast<int>(cIdx);
                    if (localUv >= 0 && static_cast<uint64_t>(localUv) < uvSet->value_count) {
                        vertUvs[vi] = uvSet->values[static_cast<size_t>(localUv)];
                        vertUvAssigned[vi] = 1u;
                        hasTexcoords = true;
                    }
                }
                cornerCursor += cnt;
            }
        }
        allTexcoords.insert(allTexcoords.end(), vertUvs.begin(), vertUvs.end());

        allColors.reserve(allColors.size() + vc);
        for (size_t v = 0; v < vc; ++v) {
            float rgb[3] = {1.0f, 1.0f, 1.0f};
            float alpha = 1.0f;
            const bool rc = ReadFloatPrimvar(colorPv, v, rgb, 3u);
            const bool ro = ReadFloatPrimvar(opacityPv, v, &alpha, 1u);
            hasColors = hasColors || rc || ro;
            allColors.push_back({
                static_cast<int>(ColorFloatToByte(rgb[0])),
                static_cast<int>(ColorFloatToByte(rgb[1])),
                static_cast<int>(ColorFloatToByte(rgb[2])),
                static_cast<int>(ColorFloatToByte(alpha)),
            });
        }

        allFaceColors.reserve(allFaceColors.size() + fc);
        for (size_t fi = 0; fi < fc; ++fi) {
            float rgb[3] = {1.0f, 1.0f, 1.0f};
            float alpha = 1.0f;
            const bool rc = ReadFloatPrimvar(faceColorPv, fi, rgb, 3u);
            const bool ro = ReadFloatPrimvar(faceOpacityPv, fi, &alpha, 1u);
            hasFaceColors = hasFaceColors || rc || ro;
            allFaceColors.push_back({
                static_cast<int>(ColorFloatToByte(rgb[0])),
                static_cast<int>(ColorFloatToByte(rgb[1])),
                static_cast<int>(ColorFloatToByte(rgb[2])),
                static_cast<int>(ColorFloatToByte(alpha)),
            });
        }

        uint64_t cursor = 0u;
        for (uint64_t fi = 0; fi < mesh.face_count && mesh.face_vertex_counts; ++fi) {
            const uint32_t cnt = mesh.face_vertex_counts[fi];
            if (cursor + cnt > mesh.index_count) break;
            std::vector<int> shifted(cnt);
            for (uint32_t k = 0; k < cnt; ++k)
                shifted[k] = static_cast<int>(mesh.face_vertex_indices[cursor + k]) + offset;
            allFaces.push_back(std::move(shifted));
            cursor += cnt;
        }

        AppendMeshEdges(mesh, offset, allEdges);
        objectRanges.back().edgeCount = allEdges.size() - objectRanges.back().edgeStart;
        offset += static_cast<int>(vc);
    }

    for (uint64_t ci = 0; ci < scene.curve_count && scene.curves; ++ci) {
        const ClayIoCurveView& curve = scene.curves[ci];
        const size_t vc = static_cast<size_t>(curve.point_count);
        if (vc == 0u || !curve.points)
            continue;

        OffObjectRange range;
        range.name = CleanCommentToken(curve.name ? std::string(curve.name) : std::string{},
                                       "Line_" + std::to_string(ci));
        range.vertexStart = allVerts.size();
        range.vertexCount = vc;
        range.faceStart = allFaces.size();
        range.faceCount = 0u;
        range.edgeStart = allEdges.size();

        allVerts.reserve(allVerts.size() + vc);
        allTexcoords.reserve(allTexcoords.size() + vc);
        allColors.reserve(allColors.size() + vc);

        const bool curveHasColor = curve.has_display_color != 0u;
        const std::array<int, 4> cBytes = {
            static_cast<int>(ColorFloatToByte(curveHasColor ? curve.display_color.x : 1.0f)),
            static_cast<int>(ColorFloatToByte(curveHasColor ? curve.display_color.y : 1.0f)),
            static_cast<int>(ColorFloatToByte(curveHasColor ? curve.display_color.z : 1.0f)),
            static_cast<int>(ColorFloatToByte(curveHasColor ? curve.display_color.w : 1.0f)),
        };
        for (size_t p = 0; p < vc; ++p) {
            allVerts.push_back(applyTransform
                ? TransformPoint(curve.world_transform, curve.points[p])
                : curve.points[p]);
            allTexcoords.push_back({0.0f, 0.0f});
            allColors.push_back(cBytes);
        }
        hasColors = hasColors || curveHasColor;

        auto appendStrokeEdges = [&](size_t start, size_t count) {
            if (count < 2u || start >= vc) return;
            const size_t end = std::min(vc, start + count);
            for (size_t p = start; p + 1u < end; ++p) {
                allEdges.emplace_back(static_cast<int>(range.vertexStart + p),
                                      static_cast<int>(range.vertexStart + p + 1u));
            }
        };

        if (!curve.curve_vertex_counts || curve.curve_count == 0u) {
            appendStrokeEdges(0u, vc);
        } else {
            size_t lineOff = 0u;
            for (uint64_t s = 0; s < curve.curve_count; ++s) {
                const uint32_t cnt = curve.curve_vertex_counts[s];
                if (cnt == 0u || lineOff >= vc) break;
                const size_t clamped = std::min<size_t>(cnt, vc - lineOff);
                appendStrokeEdges(lineOff, clamped);
                lineOff += clamped;
            }
        }

        range.edgeCount = allEdges.size() - range.edgeStart;
        objectRanges.push_back(std::move(range));
    }

    std::vector<ClayVec3> normals;
    if (writeNormals)
        normals = ComputeMergedVertexNormals(allVerts, allFaces);

    if (hasTexcoords) out << "ST";
    if (hasColors) out << "C";
    if (writeNormals) out << "N";
    out << "OFF\n";
    out << "# Exported by Clay Graph 3D\n";
    for (const auto& range : objectRanges) {
        out << "# clay_object name=\"" << range.name
            << "\" vertex_start=" << range.vertexStart
            << " vertex_count=" << range.vertexCount
            << " face_start=" << range.faceStart
            << " face_count=" << range.faceCount
            << " edge_start=" << range.edgeStart
            << " edge_count=" << range.edgeCount << "\n";
    }
    out << allVerts.size() << " " << allFaces.size() << " " << allEdges.size() << "\n";

    for (size_t i = 0; i < allVerts.size(); ++i) {
        out << allVerts[i].x << " " << allVerts[i].y << " " << allVerts[i].z;
        if (writeNormals)
            out << " " << normals[i].x << " " << normals[i].y << " " << normals[i].z;
        if (hasColors) {
            const auto& color = allColors[i];
            out << " " << color[0] << " " << color[1] << " " << color[2] << " " << color[3];
        }
        if (hasTexcoords)
            out << " " << allTexcoords[i].x << " " << allTexcoords[i].y;
        out << "\n";
    }

    for (size_t fi = 0; fi < allFaces.size(); ++fi) {
        const auto& face = allFaces[fi];
        out << face.size();
        for (int vi : face)
            out << " " << vi;
        if (hasFaceColors) {
            const std::array<int, 4> color =
                fi < allFaceColors.size() ? allFaceColors[fi] : std::array<int, 4>{255, 255, 255, 255};
            out << " " << color[0] << " " << color[1] << " " << color[2] << " " << color[3];
        }
        out << "\n";
    }

    for (const auto& edge : allEdges)
        out << edge.first << " " << edge.second << "\n";

    out.flush();
    if (!out) {
        error = "Failed writing OFF file.";
        return false;
    }

    if (progress)
        progress(1.0f, "Done");
    return true;
}

} // namespace clay::ext::mesh_formats
