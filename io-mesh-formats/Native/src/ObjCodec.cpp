/**
 * @file ObjCodec.cpp
 * @brief Clean-room Wavefront OBJ (+MTL) importer and exporter for clay.io.
 */
#include "ObjCodec.hpp"
#include "MeshFormatsCommon.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace clay::ext::mesh_formats {
namespace {

std::string CleanObjToken(std::string value, const std::string& fallback) {
    if (value.empty())
        value = fallback;
    for (char& ch : value) {
        if (ch == '\r' || ch == '\n' || ch == '\t')
            ch = '_';
    }
    return value.empty() ? fallback : value;
}

std::string MaterialNameForIndex(const ClayIoSceneView& scene, int32_t materialIndex) {
    if (materialIndex < 0 || static_cast<uint64_t>(materialIndex) >= scene.material_count ||
        !scene.materials) {
        return {};
    }
    const auto& mat = scene.materials[static_cast<size_t>(materialIndex)];
    return CleanObjToken(mat.name ? std::string(mat.name) : std::string{},
                         "Material_" + std::to_string(materialIndex));
}

bool WriteMtlFile(const std::filesystem::path& mtlPath,
                  const ClayIoSceneView& scene,
                  bool writeDefaultMaterial,
                  std::string& error) {
    std::ofstream out(mtlPath);
    if (!out.is_open()) {
        error = "Cannot write material library: " + mtlPath.string();
        return false;
    }

    out << "# Exported by Clay Graph 3D\n";
    if (writeDefaultMaterial) {
        out << "\nnewmtl Clay_Default\n";
        out << "Kd 0.8 0.8 0.8\n";
        out << "Ka 0 0 0\n";
        out << "Ks 0 0 0\n";
        out << "Ns 1\n";
        out << "d 1\n";
        out << "illum 2\n";
    }

    for (uint64_t mi = 0; mi < scene.material_count && scene.materials; ++mi) {
        const ClayIoMaterialView& mat = scene.materials[mi];
        const std::string name = MaterialNameForIndex(scene, static_cast<int32_t>(mi));
        const float alpha = mat.base_color_rgba.w;
        const float emissionStrength = mat.emissive_strength;
        const ClayVec3 emissive = mat.emissive_rgb;
        const float specular = std::clamp(1.0f - mat.roughness, 0.0f, 1.0f);
        const float shininess = std::max(1.0f, specular * 1000.0f);
        const bool hasSpecColor = mat.has_specular_color != 0u;
        const ClayVec3 specRgb = hasSpecColor
            ? mat.specular_rgb : ClayVec3{specular, specular, specular};
        const float ior = mat.ior;

        out << "\nnewmtl " << name << "\n";
        out << "Kd " << mat.base_color_rgba.x << " "
            << mat.base_color_rgba.y << " "
            << mat.base_color_rgba.z << "\n";
        out << "Ka 0 0 0\n";
        out << "Ks " << specRgb.x << " " << specRgb.y << " " << specRgb.z << "\n";
        out << "Ns " << shininess << "\n";
        out << "Ke " << (emissive.x * emissionStrength) << " "
            << (emissive.y * emissionStrength) << " "
            << (emissive.z * emissionStrength) << "\n";
        out << "Pr " << mat.roughness << "\n";
        out << "Pm " << mat.metallic << "\n";
        out << "Ni " << ior << "\n";
        out << "d " << alpha << "\n";
        out << "illum " << (alpha < 1.0f ? 4 : 2) << "\n";
        if (mat.albedo_texture_path && *mat.albedo_texture_path) {
            out << "map_Kd " << mat.albedo_texture_path << "\n";
        }
        if (mat.normal_texture_path && *mat.normal_texture_path) {
            out << "map_Bump " << mat.normal_texture_path << "\n";
            out << "norm " << mat.normal_texture_path << "\n";
        }
        if (mat.emissive_texture_path && *mat.emissive_texture_path) {
            out << "map_Ke " << mat.emissive_texture_path << "\n";
        }
    }

    out.flush();
    if (!out) {
        error = "Failed writing material library.";
        return false;
    }
    return true;
}

} // namespace

bool ImportObjFile(const std::string& path,
                   const std::string& /*optionsJson*/,
                   const IoImportBuilder& builder,
                   std::string& error) {
    std::ifstream file(Utf8Path(path));
    if (!file.is_open()) {
        error = "Cannot open: " + path;
        return false;
    }

    std::string dir;
    {
        const size_t sl = path.rfind('/');
        const size_t bs = path.rfind('\\');
        size_t sep = std::string::npos;
        if (sl != std::string::npos) sep = sl;
        if (bs != std::string::npos && (sep == std::string::npos || bs > sep)) sep = bs;
        if (sep != std::string::npos) dir = path.substr(0, sep + 1);
    }

    std::map<std::string, int32_t> matNameToIdx;
    std::map<std::string, int32_t> texUriToIdx;
    std::set<std::string> parsedMtls;

    auto resolveTexture = [&](const std::string& rawRelPath) -> int32_t {
        const std::string relPath = TrimAscii(rawRelPath);
        if (relPath.empty())
            return -1;
        const std::string fullPath =
            (relPath.find("://") != std::string::npos || Utf8Path(relPath).is_absolute())
                ? relPath
                : dir + relPath;
        if (const auto it = texUriToIdx.find(fullPath); it != texUriToIdx.end())
            return it->second;

        IoTextureData tex;
        tex.name = relPath;
        tex.sourceUri = fullPath;
        int32_t idx = -1;
        std::string texErr;
        if (builder.AddTexture(tex, idx, texErr) && idx >= 0) {
            texUriToIdx[fullPath] = idx;
            return idx;
        }
        return -1;
    };

    auto parseMTL = [&](const std::string& mtlPath) {
        if (!parsedMtls.insert(mtlPath).second)
            return;
        std::ifstream mf(Utf8Path(mtlPath));
        if (!mf.is_open())
            return;

        IoMaterialData curMat;
        curMat.model = CLAY_IO_MATERIAL_MODEL_PHONG;
        bool inMat = false;

        auto flushMat = [&]() {
            if (!inMat || curMat.name.empty())
                return;
            int32_t matIdx = -1;
            std::string matErr;
            if (builder.AddMaterial(curMat, matIdx, matErr) && matIdx >= 0) {
                matNameToIdx[curMat.name] = matIdx;
            }
            curMat = IoMaterialData{};
            curMat.model = CLAY_IO_MATERIAL_MODEL_PHONG;
        };

        std::string mline;
        while (std::getline(mf, mline)) {
            mline = TrimTrailingCr(std::move(mline));
            const size_t s = mline.find_first_not_of(" \t\r\n");
            if (s == std::string::npos || mline[s] == '#')
                continue;
            mline = mline.substr(s);
            std::istringstream iss(mline);
            std::string tok;
            iss >> tok;

            if (tok == "newmtl") {
                flushMat();
                inMat = true;
                std::getline(iss >> std::ws, curMat.name);
                curMat.name = TrimAscii(std::move(curMat.name));
            } else if (tok == "Kd") {
                float r = 0.0f, g = 0.0f, b = 0.0f;
                iss >> r >> g >> b;
                curMat.baseColorRgba.x = r;
                curMat.baseColorRgba.y = g;
                curMat.baseColorRgba.z = b;
            } else if (tok == "Ks") {
                iss >> curMat.specularRgb.x >> curMat.specularRgb.y >> curMat.specularRgb.z;
                curMat.hasSpecularColor = true;
            } else if (tok == "Ns") {
                iss >> curMat.shininess;
            } else if (tok == "Pr") {
                iss >> curMat.roughness;
            } else if (tok == "Pm") {
                iss >> curMat.metallic;
            } else if (tok == "Ni") {
                iss >> curMat.ior;
            } else if (tok == "d") {
                float alpha = 1.0f;
                iss >> alpha;
                curMat.baseColorRgba.w = alpha;
            } else if (tok == "Tr") {
                float tr = 0.0f;
                iss >> tr;
                curMat.baseColorRgba.w = 1.0f - tr;
            } else if (tok == "map_Kd") {
                std::string texPath;
                std::getline(iss >> std::ws, texPath);
                curMat.albedoTexIndex = resolveTexture(texPath);
            } else if (tok == "map_Pr") {
                std::string texPath;
                std::getline(iss >> std::ws, texPath);
                curMat.roughnessTexIndex = resolveTexture(texPath);
            } else if (tok == "map_Pm") {
                std::string texPath;
                std::getline(iss >> std::ws, texPath);
                curMat.metallicTexIndex = resolveTexture(texPath);
            } else if (tok == "norm" || tok == "map_Bump" || tok == "bump") {
                std::string texPath;
                while (iss >> texPath) {
                    if (!texPath.empty() && texPath[0] == '-') {
                        std::string skip;
                        iss >> skip;
                        continue;
                    }
                    std::string rest;
                    std::getline(iss, rest);
                    texPath += rest;
                    break;
                }
                curMat.normalTexIndex = resolveTexture(texPath);
            } else if (tok == "map_Ke") {
                std::string texPath;
                std::getline(iss >> std::ws, texPath);
                curMat.emissiveTexIndex = resolveTexture(texPath);
            } else if (tok == "Ke") {
                iss >> curMat.emissiveRgb.x >> curMat.emissiveRgb.y >> curMat.emissiveRgb.z;
            }
        }
        flushMat();
    };

    std::vector<ClayVec3> allVerts;
    std::vector<ClayVec3> allVertColors;
    bool hasAnyVertColors = false;
    std::vector<ClayVec2> allUVs;
    std::vector<ClayVec3> allNormals;

    std::vector<std::vector<int>> curFaces;
    std::vector<std::vector<int>> curFaceUvIdx;
    std::vector<std::vector<int>> curFaceNormIdx;
    std::vector<int32_t> curFaceMatIds;
    std::string curName = "Default";
    int32_t curMatIdx = -1;

    auto finalize = [&]() -> bool {
        if (curFaces.empty())
            return true;

        std::set<int> used;
        for (const auto& f : curFaces)
            for (int v : f) used.insert(v);
        std::vector<int> sorted(used.begin(), used.end());
        std::map<int, uint32_t> remap;

        IoMeshData mesh;
        mesh.name = curName;
        mesh.positions.reserve(sorted.size());
        for (size_t i = 0; i < sorted.size(); ++i) {
            remap[sorted[i]] = static_cast<uint32_t>(i);
            mesh.positions.push_back(allVerts[static_cast<size_t>(sorted[i])]);
        }

        if (hasAnyVertColors && allVertColors.size() == allVerts.size()) {
            IoPrimvarData colorPv;
            colorPv.name = "displayColor";
            colorPv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
            colorPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
            colorPv.role = CLAY_IO_PRIMVAR_ROLE_COLOR;
            colorPv.componentCount = 3u;
            colorPv.elementCount = static_cast<uint64_t>(sorted.size());
            colorPv.assigned.assign(sorted.size(), 1u);
            colorPv.floatValues.reserve(sorted.size() * 3u);
            for (int g : sorted) {
                const ClayVec3 c = allVertColors[static_cast<size_t>(g)];
                colorPv.floatValues.push_back(c.x);
                colorPv.floatValues.push_back(c.y);
                colorPv.floatValues.push_back(c.z);
            }
            mesh.primvars.push_back(std::move(colorPv));
        }

        bool hasObjNormals = !allNormals.empty();
        if (hasObjNormals) {
            for (const auto& fn : curFaceNormIdx) {
                for (int ni : fn) {
                    if (ni < 0) { hasObjNormals = false; break; }
                }
                if (!hasObjNormals) break;
            }
        }
        bool hasObjUVs = !allUVs.empty();
        if (hasObjUVs) {
            for (const auto& fu : curFaceUvIdx) {
                for (int ui : fu) {
                    if (ui < 0) { hasObjUVs = false; break; }
                }
                if (!hasObjUVs) break;
            }
        }

        mesh.faceVertexCounts.reserve(curFaces.size());
        for (const auto& f : curFaces) {
            mesh.faceVertexCounts.push_back(static_cast<uint32_t>(f.size()));
            for (int v : f)
                mesh.faceVertexIndices.push_back(remap[v]);
        }

        if (hasObjUVs) {
            IoUvSetData uvSet;
            uvSet.name = "UVMap";
            uvSet.values = allUVs;
            uvSet.loopIndices.reserve(mesh.faceVertexIndices.size());
            for (const auto& fu : curFaceUvIdx)
                for (int ui : fu) uvSet.loopIndices.push_back(ui);
            mesh.uvSets.push_back(std::move(uvSet));
        }

        if (hasObjNormals) {
            mesh.cornerNormalValues = allNormals;
            mesh.cornerNormalLoopIndices.reserve(mesh.faceVertexIndices.size());
            for (const auto& fn : curFaceNormIdx)
                for (int ni : fn) mesh.cornerNormalLoopIndices.push_back(ni);
        }

        std::set<int32_t> distinctMats(curFaceMatIds.begin(), curFaceMatIds.end());
        if (distinctMats.size() == 1u) {
            mesh.defaultMaterialIndex = *distinctMats.begin();
        } else if (distinctMats.size() > 1u) {
            mesh.faceMaterialIndices = curFaceMatIds;
        }

        const bool ok = builder.AddMesh(mesh, error);
        curFaces.clear();
        curFaceUvIdx.clear();
        curFaceNormIdx.clear();
        curFaceMatIds.clear();
        curMatIdx = -1;
        return ok;
    };

    std::string line;
    size_t lineNum = 0;
    while (std::getline(file, line)) {
        ++lineNum;
        line = TrimTrailingCr(std::move(line));
        const size_t start = line.find_first_not_of(" \t\r\n");
        if (start == std::string::npos || line[start] == '#')
            continue;
        line = line.substr(start);

        std::istringstream iss(line);
        std::string prefix;
        iss >> prefix;

        if (prefix == "v") {
            float x = 0.0f, y = 0.0f, z = 0.0f;
            iss >> x >> y >> z;
            allVerts.push_back({x, y, z});
            double cr = 0.0, cg = 0.0, cb = 0.0;
            if (iss >> cr >> cg >> cb) {
                hasAnyVertColors = true;
                allVertColors.push_back({
                    NormalizeColorComponent(cr),
                    NormalizeColorComponent(cg),
                    NormalizeColorComponent(cb),
                });
            } else {
                allVertColors.push_back({1.0f, 1.0f, 1.0f});
            }
        } else if (prefix == "vt") {
            float u = 0.0f, v = 0.0f;
            iss >> u >> v;
            allUVs.push_back({u, v});
        } else if (prefix == "vn") {
            float nx = 0.0f, ny = 0.0f, nz = 0.0f;
            iss >> nx >> ny >> nz;
            allNormals.push_back({nx, ny, nz});
        } else if (prefix == "f") {
            std::vector<int> face;
            std::vector<int> uvIdxs;
            std::vector<int> normIdxs;
            std::string tok;
            const int vc = static_cast<int>(allVerts.size());
            const int tc = static_cast<int>(allUVs.size());
            const int nc = static_cast<int>(allNormals.size());
            while (iss >> tok) {
                int vi = 0, tiRaw = 0, niRaw = 0;
                const size_t s1 = tok.find('/');
                vi = std::atoi(tok.substr(0, s1).c_str());
                if (s1 != std::string::npos) {
                    const size_t s2 = tok.find('/', s1 + 1);
                    if (s2 == std::string::npos) {
                        if (s1 + 1 < tok.size())
                            tiRaw = std::atoi(tok.substr(s1 + 1).c_str());
                    } else {
                        if (s2 > s1 + 1)
                            tiRaw = std::atoi(tok.substr(s1 + 1, s2 - s1 - 1).c_str());
                        if (s2 + 1 < tok.size())
                            niRaw = std::atoi(tok.substr(s2 + 1).c_str());
                    }
                }
                if (vi == 0) continue;
                vi = vi < 0 ? vc + vi : vi - 1;
                if (vi >= 0 && vi < vc) {
                    face.push_back(vi);
                    int tiAbs = -1;
                    if (tiRaw != 0) {
                        tiAbs = tiRaw < 0 ? tc + tiRaw : tiRaw - 1;
                        if (tiAbs < 0 || tiAbs >= tc) tiAbs = -1;
                    }
                    uvIdxs.push_back(tiAbs);
                    int niAbs = -1;
                    if (niRaw != 0) {
                        niAbs = niRaw < 0 ? nc + niRaw : niRaw - 1;
                        if (niAbs < 0 || niAbs >= nc) niAbs = -1;
                    }
                    normIdxs.push_back(niAbs);
                }
            }
            if (face.size() >= 3u) {
                curFaces.push_back(std::move(face));
                curFaceUvIdx.push_back(std::move(uvIdxs));
                curFaceNormIdx.push_back(std::move(normIdxs));
                curFaceMatIds.push_back(curMatIdx);
            }
        } else if (prefix == "o") {
            if (!finalize())
                return false;
            std::string name;
            std::getline(iss >> std::ws, name);
            name = TrimAscii(std::move(name));
            curName = name.empty() ? "Object" : name;
        } else if (prefix == "g") {
            // Group directive tracked; objects split on 'o' matching legacy behavior.
        } else if (prefix == "mtllib") {
            std::string mtlFile;
            std::getline(iss >> std::ws, mtlFile);
            mtlFile = TrimAscii(std::move(mtlFile));
            if (!mtlFile.empty()) {
                const std::string mtlPath = Utf8Path(mtlFile).is_absolute()
                    ? mtlFile
                    : dir + mtlFile;
                parseMTL(mtlPath);
            }
        } else if (prefix == "usemtl") {
            std::string matName;
            std::getline(iss >> std::ws, matName);
            matName = TrimAscii(std::move(matName));
            const auto it = matNameToIdx.find(matName);
            curMatIdx = (it != matNameToIdx.end()) ? it->second : -1;
        }

        if (lineNum % 10000 == 0)
            builder.ReportProgress(0.5f, "Parsing OBJ...");
    }

    if (!finalize())
        return false;

    builder.ReportProgress(1.0f, "Done");
    return true;
}

bool ExportObjFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error) {
    const JsonOptions opts = JsonOptions::Parse(optionsJson);
    const bool writeNormals = opts.FormatBool("geometry.writeNormals", true);
    const bool applyTransform = opts.FormatBool("geometry.applyTransform", true);
    const bool includeMaterials = opts.RootBool("includeMaterials", true);

    if (scene.mesh_count == 0u && scene.curve_count == 0u) {
        error = "No mesh or curve data to export.";
        return false;
    }

    const std::filesystem::path objPath = Utf8Path(path);
    if (!objPath.parent_path().empty()) {
        std::error_code ec;
        std::filesystem::create_directories(objPath.parent_path(), ec);
        if (ec) {
            error = "Cannot create export directory: " + ec.message();
            return false;
        }
    }

    std::vector<std::vector<int32_t>> faceMaterialsByMesh(static_cast<size_t>(scene.mesh_count));
    bool hasAnyMaterialUse = false;
    bool needsDefaultMaterial = false;
    for (uint64_t mi = 0; mi < scene.mesh_count && scene.meshes; ++mi) {
        const ClayIoMeshView& m = scene.meshes[mi];
        auto& fm = faceMaterialsByMesh[static_cast<size_t>(mi)];
        fm.assign(static_cast<size_t>(m.face_count), m.default_material_index);
        if (m.face_material_indices && m.face_material_index_count == m.face_count) {
            for (uint64_t fi = 0; fi < m.face_count; ++fi)
                fm[static_cast<size_t>(fi)] = m.face_material_indices[fi];
        }
        for (int32_t matIdx : fm) {
            if (matIdx >= 0)
                hasAnyMaterialUse = true;
            else
                needsDefaultMaterial = true;
        }
    }

    const bool writeMaterials = includeMaterials && (hasAnyMaterialUse || needsDefaultMaterial);
    std::filesystem::path mtlPath = objPath;
    mtlPath.replace_extension(".mtl");
    if (writeMaterials && !WriteMtlFile(mtlPath, scene, needsDefaultMaterial, error))
        return false;

    std::ofstream out(objPath);
    if (!out.is_open()) {
        error = "Cannot write: " + path;
        return false;
    }

    out << "# Exported by Clay Graph 3D\n";
    if (writeMaterials)
        out << "mtllib " << mtlPath.filename().generic_string() << "\n";

    int vertexOffset = 0;
    int uvOffset = 0;
    int normalOffset = 0;
    int32_t activeMaterial = std::numeric_limits<int32_t>::min();

    for (uint64_t mi = 0; mi < scene.mesh_count && scene.meshes; ++mi) {
        const ClayIoMeshView& mesh = scene.meshes[mi];
        const size_t vc = static_cast<size_t>(mesh.vertex_count);
        std::vector<ClayVec3> positions(vc);
        for (size_t i = 0; i < vc && mesh.positions; ++i) {
            positions[i] = applyTransform
                ? TransformPoint(mesh.world_transform, mesh.positions[i])
                : mesh.positions[i];
        }
        const ClayMat4 normalTransform = applyTransform
            ? TransposeMat4(InvertMat4(mesh.world_transform))
            : IdentityMat4();

        out << "o " << CleanObjToken(mesh.name ? std::string(mesh.name) : std::string{},
                                     "Mesh_" + std::to_string(mi))
            << "\n";

        const ClayIoUvSetView* uvSet =
            (mesh.uv_sets && mesh.uv_set_count > 0u && mesh.uv_sets[0].values &&
             mesh.uv_sets[0].value_count > 0u)
                ? &mesh.uv_sets[0]
                : nullptr;

        const bool hasIndexedNormals =
            writeNormals &&
            mesh.corner_normal_values && mesh.corner_normal_value_count > 0u &&
            mesh.corner_normal_loop_indices && mesh.corner_normal_loop_index_count == mesh.index_count;
        const bool hasFlatCornerNormals =
            writeNormals && !hasIndexedNormals &&
            mesh.corner_normals && mesh.corner_normal_count == mesh.index_count &&
            mesh.corner_normal_count > 0u;

        std::vector<ClayVec3> computedNormals;
        if (writeNormals && !hasIndexedNormals && !hasFlatCornerNormals) {
            computedNormals = ComputeSmoothMeshNormals(
                positions, mesh.face_vertex_counts, mesh.face_count,
                mesh.face_vertex_indices, mesh.index_count);
        }

        for (size_t i = 0; i < vc; ++i)
            out << "v " << positions[i].x << " " << positions[i].y << " " << positions[i].z << "\n";

        if (uvSet) {
            for (uint64_t i = 0; i < uvSet->value_count; ++i)
                out << "vt " << uvSet->values[i].x << " " << uvSet->values[i].y << "\n";
        }

        int emittedNormals = 0;
        if (hasIndexedNormals) {
            for (uint64_t i = 0; i < mesh.corner_normal_value_count; ++i) {
                ClayVec3 n = mesh.corner_normal_values[i];
                if (applyTransform)
                    n = NormalizeOrZero(TransformVector(normalTransform, n));
                out << "vn " << n.x << " " << n.y << " " << n.z << "\n";
            }
            emittedNormals = static_cast<int>(mesh.corner_normal_value_count);
        } else if (hasFlatCornerNormals) {
            for (uint64_t i = 0; i < mesh.corner_normal_count; ++i) {
                ClayVec3 n = mesh.corner_normals[i];
                if (applyTransform)
                    n = NormalizeOrZero(TransformVector(normalTransform, n));
                out << "vn " << n.x << " " << n.y << " " << n.z << "\n";
            }
            emittedNormals = static_cast<int>(mesh.corner_normal_count);
        } else if (writeNormals) {
            for (size_t i = 0; i < vc; ++i) {
                out << "vn " << computedNormals[i].x << " "
                    << computedNormals[i].y << " "
                    << computedNormals[i].z << "\n";
            }
            emittedNormals = static_cast<int>(vc);
        }

        const auto& faceMats = faceMaterialsByMesh[static_cast<size_t>(mi)];
        uint64_t cornerCursor = 0;
        for (uint64_t fi = 0; fi < mesh.face_count && mesh.face_vertex_counts; ++fi) {
            const int32_t matIdx = fi < faceMats.size() ? faceMats[static_cast<size_t>(fi)] : -1;
            if (writeMaterials && matIdx != activeMaterial) {
                const std::string matName = matIdx >= 0
                    ? MaterialNameForIndex(scene, matIdx)
                    : std::string("Clay_Default");
                out << "usemtl " << matName << "\n";
                activeMaterial = matIdx;
            }

            const uint32_t cnt = mesh.face_vertex_counts[fi];
            if (cornerCursor + cnt > mesh.index_count)
                break;
            out << "f";
            for (uint32_t k = 0; k < cnt; ++k) {
                const uint64_t cIdx = cornerCursor + k;
                const int vi = static_cast<int>(mesh.face_vertex_indices[cIdx]);
                const int vIdx = vi + 1 + vertexOffset;

                int vtIdx = -1;
                if (uvSet) {
                    int localUv = -1;
                    if (uvSet->loop_indices && cIdx < uvSet->loop_index_count)
                        localUv = uvSet->loop_indices[cIdx];
                    else if (cIdx < uvSet->value_count)
                        localUv = static_cast<int>(cIdx);
                    if (localUv >= 0 && static_cast<uint64_t>(localUv) < uvSet->value_count)
                        vtIdx = localUv + 1 + uvOffset;
                }

                int vnIdx = -1;
                if (hasIndexedNormals) {
                    const int localN = mesh.corner_normal_loop_indices[cIdx];
                    if (localN >= 0 && static_cast<uint64_t>(localN) < mesh.corner_normal_value_count)
                        vnIdx = localN + 1 + normalOffset;
                } else if (hasFlatCornerNormals) {
                    vnIdx = static_cast<int>(cIdx) + 1 + normalOffset;
                } else if (writeNormals) {
                    vnIdx = vi + 1 + normalOffset;
                }

                if (vnIdx >= 0 && vtIdx >= 0)
                    out << " " << vIdx << "/" << vtIdx << "/" << vnIdx;
                else if (vnIdx >= 0)
                    out << " " << vIdx << "//" << vnIdx;
                else if (vtIdx >= 0)
                    out << " " << vIdx << "/" << vtIdx;
                else
                    out << " " << vIdx;
            }
            out << "\n";
            cornerCursor += cnt;
        }

        vertexOffset += static_cast<int>(vc);
        if (uvSet)
            uvOffset += static_cast<int>(uvSet->value_count);
        normalOffset += emittedNormals;
    }

    for (uint64_t ci = 0; ci < scene.curve_count && scene.curves; ++ci) {
        const ClayIoCurveView& curve = scene.curves[ci];
        if (!curve.points || curve.point_count < 2u)
            continue;
        out << "o " << CleanObjToken(curve.name ? std::string(curve.name) : std::string{},
                                     "Curve_" + std::to_string(ci))
            << "\n";
        for (uint64_t p = 0; p < curve.point_count; ++p) {
            const ClayVec3 pt = applyTransform
                ? TransformPoint(curve.world_transform, curve.points[p])
                : curve.points[p];
            out << "v " << pt.x << " " << pt.y << " " << pt.z << "\n";
        }

        uint64_t pointOffset = 0;
        const uint32_t fallbackCount = static_cast<uint32_t>(curve.point_count);
        const uint32_t* counts = (curve.curve_vertex_counts && curve.curve_count > 0u)
            ? curve.curve_vertex_counts : &fallbackCount;
        const uint64_t strokeCount = (curve.curve_vertex_counts && curve.curve_count > 0u)
            ? curve.curve_count : 1u;

        for (uint64_t s = 0; s < strokeCount; ++s) {
            const uint32_t count = counts[s];
            if (count < 2u)
                continue;
            const uint64_t avail = curve.point_count - std::min(pointOffset, curve.point_count);
            const uint64_t clamped = std::min<uint64_t>(count, avail);
            if (clamped < 2u)
                break;
            out << "l";
            for (uint64_t k = 0; k < clamped; ++k)
                out << " " << (vertexOffset + static_cast<int>(pointOffset + k) + 1);
            out << "\n";
            pointOffset += clamped;
            if (pointOffset >= curve.point_count)
                break;
        }
        vertexOffset += static_cast<int>(curve.point_count);
    }

    out.flush();
    if (!out) {
        error = "Failed writing OBJ geometry.";
        return false;
    }
    if (progress)
        progress(1.0f, "Done");
    return true;
}

} // namespace clay::ext::mesh_formats
