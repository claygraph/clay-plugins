/**
 * @file PlyCodec.cpp
 * @brief Clean-room Stanford PLY (ASCII, Binary LE/BE) importer and exporter for clay.io.
 */
#include "PlyCodec.hpp"
#include "MeshFormatsCommon.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace clay::ext::mesh_formats {
namespace {

struct PlyPropertyDesc {
    bool isList = false;
    std::string countType;
    std::string itemType;
    std::string type;
    std::string name;
    int customIndex = -1;
};

struct PlyElementDesc {
    std::string name;
    int count = 0;
    std::vector<PlyPropertyDesc> properties;
};

struct PlyCustomProperty {
    std::string name;
    uint32_t valueType = CLAY_IO_PRIMVAR_FLOAT;
    std::vector<float> floatValues;
    std::vector<int32_t> intValues;
};

struct PlyCustomBinding {
    const ClayIoPrimvarView* primvar = nullptr;
    std::vector<size_t> propertyIndices;
};

struct PlyObjectRange {
    std::string name;
    size_t vertexStart = 0;
    size_t vertexCount = 0;
    size_t faceStart = 0;
    size_t faceCount = 0;
    size_t edgeStart = 0;
    size_t edgeCount = 0;
};

bool IsColorProperty(std::string_view name, std::string_view channel) {
    const std::string ns(name);
    const std::string cs(channel);
    return ns == cs || ns == "diffuse_" + cs || ns == "vertex_" + cs;
}

bool IsTexcoordUProperty(std::string_view name) {
    return name == "texture_u" || name == "texcoord_u" || name == "u" || name == "s";
}

bool IsTexcoordVProperty(std::string_view name) {
    return name == "texture_v" || name == "texcoord_v" || name == "v" || name == "t";
}

bool IsColorScalarProperty(std::string_view name) {
    return IsColorProperty(name, "red") || name == "r" ||
           IsColorProperty(name, "green") || name == "g" ||
           IsColorProperty(name, "blue") || name == "b" ||
           IsColorProperty(name, "alpha") || name == "a";
}

bool IsBuiltinVertexProperty(std::string_view name) {
    return name == "x" || name == "y" || name == "z" ||
           name == "nx" || name == "ny" || name == "nz" ||
           IsTexcoordUProperty(name) || IsTexcoordVProperty(name) ||
           IsColorScalarProperty(name);
}

bool IsFaceVertexIndexListProperty(std::string_view name) {
    return name == "vertex_indices" || name == "vertex_index";
}

bool IsIntegralScalarType(std::string_view type) {
    return type == "char" || type == "int8" ||
           type == "uchar" || type == "uint8" ||
           type == "short" || type == "int16" ||
           type == "ushort" || type == "uint16" ||
           type == "int" || type == "int32" ||
           type == "uint" || type == "uint32";
}

bool IsFloatScalarType(std::string_view type) {
    return type == "float" || type == "float32" ||
           type == "double" || type == "float64";
}

template <typename T>
T ReadTypedBinary(std::istream& in, bool sourceLittleEndian) {
    uint8_t bytes[sizeof(T)]{};
    in.read(reinterpret_cast<char*>(bytes), static_cast<std::streamsize>(sizeof(T)));
    const bool hostLittle = (std::endian::native == std::endian::little);
    if (sizeof(T) > 1u && hostLittle != sourceLittleEndian)
        std::reverse(bytes, bytes + sizeof(T));
    T val{};
    std::memcpy(&val, bytes, sizeof(T));
    return val;
}

double ReadBinaryScalar(std::istream& in, const std::string& type, bool littleEndian) {
    if (type == "char" || type == "int8")
        return static_cast<double>(ReadTypedBinary<int8_t>(in, littleEndian));
    if (type == "uchar" || type == "uint8")
        return static_cast<double>(ReadTypedBinary<uint8_t>(in, littleEndian));
    if (type == "short" || type == "int16")
        return static_cast<double>(ReadTypedBinary<int16_t>(in, littleEndian));
    if (type == "ushort" || type == "uint16")
        return static_cast<double>(ReadTypedBinary<uint16_t>(in, littleEndian));
    if (type == "uint" || type == "uint32")
        return static_cast<double>(ReadTypedBinary<uint32_t>(in, littleEndian));
    if (type == "double" || type == "float64")
        return ReadTypedBinary<double>(in, littleEndian);
    if (type == "float" || type == "float32")
        return static_cast<double>(ReadTypedBinary<float>(in, littleEndian));
    return static_cast<double>(ReadTypedBinary<int32_t>(in, littleEndian));
}

bool IsPlyCustomPrimvar(const ClayIoPrimvarView& pv,
                        uint32_t expectedDomain,
                        size_t expectedElements) {
    if (!pv.name || !*pv.name || pv.domain != expectedDomain ||
        pv.role != CLAY_IO_PRIMVAR_ROLE_GENERIC || pv.component_count == 0u ||
        pv.element_count != expectedElements) {
        return false;
    }
    if (pv.value_type != CLAY_IO_PRIMVAR_FLOAT && pv.value_type != CLAY_IO_PRIMVAR_INT)
        return false;
    const std::string lowerName = LowerAscii(pv.name);
    if (lowerName == "displaycolor" || lowerName == "displayopacity")
        return false;
    if (expectedDomain == CLAY_PRIMVAR_DOMAIN_VERTEX && IsBuiltinVertexProperty(lowerName))
        return false;
    return true;
}

std::string SanitizePlyPropertyName(std::string_view name) {
    std::string result;
    result.reserve(name.size());
    for (unsigned char c : name) {
        if (std::isalnum(c))
            result.push_back(static_cast<char>(std::tolower(c)));
        else
            result.push_back('_');
    }
    while (!result.empty() && result.front() == '_')
        result.erase(result.begin());
    while (!result.empty() && result.back() == '_')
        result.pop_back();
    if (result.empty())
        result = "primvar";
    if (std::isdigit(static_cast<unsigned char>(result.front())))
        result = "primvar_" + result;
    return result;
}

std::string UniquePlyPropertyName(std::string base, std::set<std::string>& used) {
    if (used.insert(base).second)
        return base;
    const std::string stem = std::move(base);
    for (int suffix = 1;; ++suffix) {
        std::string candidate = stem + "_" + std::to_string(suffix);
        if (used.insert(candidate).second)
            return candidate;
    }
}

std::vector<std::string> PlyBasePropertyNames(const ClayIoPrimvarView& pv) {
    const size_t compCount = static_cast<size_t>(pv.component_count);
    const std::string baseName = SanitizePlyPropertyName(pv.name ? pv.name : "primvar");
    std::vector<std::string> names;
    names.reserve(compCount);
    static constexpr std::array<std::string_view, 4> kCompNames = {"x", "y", "z", "w"};
    for (size_t c = 0; c < compCount; ++c) {
        std::string propName = baseName;
        if (compCount > 1u) {
            propName += "_";
            propName += (c < kCompNames.size()) ? std::string(kCompNames[c]) : std::to_string(c);
        }
        names.push_back(std::move(propName));
    }
    return names;
}

std::vector<PlyCustomBinding> BuildCustomBindings(
    const ClayIoMeshView& mesh,
    uint32_t domain,
    size_t elementCount,
    size_t existingGlobalCount,
    std::vector<PlyCustomProperty>& properties,
    std::set<std::string>& usedNames,
    std::map<std::string, size_t>& indexBySourceKey) {
    std::vector<PlyCustomBinding> bindings;
    if (!mesh.primvars || mesh.primvar_count == 0u) {
        return bindings;
    }
    for (uint64_t pi = 0; pi < mesh.primvar_count; ++pi) {
        const ClayIoPrimvarView& pv = mesh.primvars[pi];
        if (!IsPlyCustomPrimvar(pv, domain, elementCount))
            continue;
        PlyCustomBinding binding;
        binding.primvar = &pv;
        const std::vector<std::string> names = PlyBasePropertyNames(pv);
        binding.propertyIndices.reserve(names.size());
        for (const std::string& name : names) {
            const std::string key =
                std::string(pv.value_type == CLAY_IO_PRIMVAR_FLOAT ? "f:" : "i:") + name;
            if (const auto it = indexBySourceKey.find(key); it != indexBySourceKey.end()) {
                binding.propertyIndices.push_back(it->second);
                continue;
            }
            PlyCustomProperty prop;
            prop.name = UniquePlyPropertyName(name, usedNames);
            prop.valueType = pv.value_type;
            if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT)
                prop.floatValues.resize(existingGlobalCount, 0.0f);
            else
                prop.intValues.resize(existingGlobalCount, 0);
            binding.propertyIndices.push_back(properties.size());
            indexBySourceKey[key] = properties.size();
            properties.push_back(std::move(prop));
        }
        bindings.push_back(std::move(binding));
    }
    return bindings;
}

void AppendDefaultCustomValues(std::vector<PlyCustomProperty>& properties, size_t count) {
    for (auto& prop : properties) {
        if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT)
            prop.floatValues.resize(prop.floatValues.size() + count, 0.0f);
        else
            prop.intValues.resize(prop.intValues.size() + count, 0);
    }
}

void CopyCustomBindingValues(const std::vector<PlyCustomBinding>& bindings,
                             size_t elementCount,
                             size_t globalOffset,
                             std::vector<PlyCustomProperty>& properties) {
    for (const auto& binding : bindings) {
        if (!binding.primvar) continue;
        const ClayIoPrimvarView& pv = *binding.primvar;
        const size_t width = static_cast<size_t>(pv.component_count);
        if (width < binding.propertyIndices.size()) continue;
        for (size_t idx = 0; idx < elementCount; ++idx) {
            if (pv.assigned && pv.assigned[idx] == 0u) continue;
            const size_t srcOff = idx * width;
            const size_t dstIdx = globalOffset + idx;
            for (size_t c = 0; c < binding.propertyIndices.size(); ++c) {
                const size_t propIdx = binding.propertyIndices[c];
                if (propIdx >= properties.size()) continue;
                PlyCustomProperty& prop = properties[propIdx];
                if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT) {
                    if (pv.float_values && dstIdx < prop.floatValues.size())
                        prop.floatValues[dstIdx] = pv.float_values[srcOff + c];
                } else {
                    if (pv.int_values && dstIdx < prop.intValues.size())
                        prop.intValues[dstIdx] = pv.int_values[srcOff + c];
                }
            }
        }
    }
}

} // namespace

bool ImportPlyFile(const std::string& path,
                   const std::string& /*optionsJson*/,
                   const IoImportBuilder& builder,
                   std::string& error) {
    std::ifstream file(Utf8Path(path), std::ios::binary);
    if (!file.is_open()) {
        error = "Cannot open: " + path;
        return false;
    }

    std::string line;
    bool isBinary = false;
    bool isLittleEndian = true;
    std::vector<PlyElementDesc> elements;

    while (std::getline(file, line)) {
        line = TrimTrailingCr(std::move(line));
        std::istringstream iss(line);
        std::string token;
        iss >> token;

        if (token == "format") {
            std::string fmt;
            iss >> fmt;
            if (fmt == "binary_little_endian") { isBinary = true; isLittleEndian = true; }
            else if (fmt == "binary_big_endian") { isBinary = true; isLittleEndian = false; }
            else { isBinary = false; }
        } else if (token == "element") {
            PlyElementDesc elem;
            iss >> elem.name >> elem.count;
            elem.name = LowerAscii(elem.name);
            elem.count = std::max(0, elem.count);
            elements.push_back(std::move(elem));
        } else if (token == "property") {
            if (elements.empty()) continue;
            std::string type;
            iss >> type;
            PlyPropertyDesc prop;
            if (type == "list") {
                prop.isList = true;
                iss >> prop.countType >> prop.itemType >> prop.name;
                prop.countType = LowerAscii(prop.countType);
                prop.itemType = LowerAscii(prop.itemType);
            } else {
                prop.type = LowerAscii(type);
                iss >> prop.name;
            }
            prop.name = LowerAscii(prop.name);
            elements.back().properties.push_back(std::move(prop));
        } else if (token == "end_header") {
            break;
        }
    }

    int vertCount = 0;
    int faceCount = 0;
    std::vector<IoPrimvarData> customVertPrimvars;
    std::vector<IoPrimvarData> customFacePrimvars;

    for (auto& elem : elements) {
        if (elem.name == "vertex") {
            vertCount = elem.count;
            for (auto& prop : elem.properties) {
                if (prop.isList || IsBuiltinVertexProperty(prop.name) ||
                    (!IsIntegralScalarType(prop.type) && !IsFloatScalarType(prop.type))) {
                    continue;
                }
                IoPrimvarData pv;
                pv.name = prop.name;
                pv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
                pv.valueType = IsIntegralScalarType(prop.type)
                    ? CLAY_IO_PRIMVAR_INT : CLAY_IO_PRIMVAR_FLOAT;
                pv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
                pv.componentCount = 1u;
                pv.elementCount = static_cast<uint64_t>(vertCount);
                pv.assigned.assign(static_cast<size_t>(vertCount), 1u);
                if (pv.valueType == CLAY_IO_PRIMVAR_FLOAT)
                    pv.floatValues.assign(static_cast<size_t>(vertCount), 0.0f);
                else
                    pv.intValues.assign(static_cast<size_t>(vertCount), 0);
                prop.customIndex = static_cast<int>(customVertPrimvars.size());
                customVertPrimvars.push_back(std::move(pv));
            }
        } else if (elem.name == "face") {
            faceCount = elem.count;
            for (auto& prop : elem.properties) {
                if (prop.isList || IsColorScalarProperty(prop.name) ||
                    (!IsIntegralScalarType(prop.type) && !IsFloatScalarType(prop.type))) {
                    continue;
                }
                IoPrimvarData pv;
                pv.name = prop.name;
                pv.domain = CLAY_PRIMVAR_DOMAIN_UNIFORM;
                pv.valueType = IsIntegralScalarType(prop.type)
                    ? CLAY_IO_PRIMVAR_INT : CLAY_IO_PRIMVAR_FLOAT;
                pv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
                pv.componentCount = 1u;
                prop.customIndex = static_cast<int>(customFacePrimvars.size());
                customFacePrimvars.push_back(std::move(pv));
            }
        }
    }

    IoMeshData mesh;
    mesh.name = "PLY_Mesh";
    mesh.positions.assign(static_cast<size_t>(vertCount), {0.0f, 0.0f, 0.0f});
    std::vector<std::array<float, 4>> colors(static_cast<size_t>(vertCount), {1.0f, 1.0f, 1.0f, 1.0f});
    std::vector<ClayVec3> normals(static_cast<size_t>(vertCount), {0.0f, 0.0f, 0.0f});
    std::vector<ClayVec2> texcoords(static_cast<size_t>(vertCount), {0.0f, 0.0f});
    std::vector<std::array<float, 4>> faceColors;
    faceColors.reserve(static_cast<size_t>(faceCount));

    bool hasColors = false;
    bool hasAlpha = false;
    bool hasFaceColors = false;
    bool hasFaceAlpha = false;
    bool hasNormals = false;
    bool hasTexcoords = false;

    auto assignVertexProp = [&](int vi, const PlyPropertyDesc& prop, double value) {
        const size_t idx = static_cast<size_t>(vi);
        const std::string& name = prop.name;
        if (name == "x") { mesh.positions[idx].x = static_cast<float>(value); }
        else if (name == "y") { mesh.positions[idx].y = static_cast<float>(value); }
        else if (name == "z") { mesh.positions[idx].z = static_cast<float>(value); }
        else if (name == "nx") { normals[idx].x = static_cast<float>(value); hasNormals = true; }
        else if (name == "ny") { normals[idx].y = static_cast<float>(value); hasNormals = true; }
        else if (name == "nz") { normals[idx].z = static_cast<float>(value); hasNormals = true; }
        else if (IsTexcoordUProperty(name)) { texcoords[idx].x = static_cast<float>(value); hasTexcoords = true; }
        else if (IsTexcoordVProperty(name)) { texcoords[idx].y = static_cast<float>(value); hasTexcoords = true; }
        else if (IsColorProperty(name, "red") || name == "r") { colors[idx][0] = NormalizeColorComponent(value); hasColors = true; }
        else if (IsColorProperty(name, "green") || name == "g") { colors[idx][1] = NormalizeColorComponent(value); hasColors = true; }
        else if (IsColorProperty(name, "blue") || name == "b") { colors[idx][2] = NormalizeColorComponent(value); hasColors = true; }
        else if (IsColorProperty(name, "alpha") || name == "a") { colors[idx][3] = NormalizeColorComponent(value); hasAlpha = true; }
        else if (prop.customIndex >= 0 &&
                 static_cast<size_t>(prop.customIndex) < customVertPrimvars.size()) {
            auto& pv = customVertPrimvars[static_cast<size_t>(prop.customIndex)];
            if (pv.valueType == CLAY_IO_PRIMVAR_FLOAT)
                pv.floatValues[idx] = static_cast<float>(value);
            else
                pv.intValues[idx] = static_cast<int32_t>(std::lround(value));
        }
    };

    auto assignFaceColorProp = [&](std::array<float, 4>& color,
                                   const PlyPropertyDesc& prop,
                                   double value) {
        if (IsColorProperty(prop.name, "red") || prop.name == "r") {
            color[0] = NormalizeColorComponent(value); hasFaceColors = true;
        } else if (IsColorProperty(prop.name, "green") || prop.name == "g") {
            color[1] = NormalizeColorComponent(value); hasFaceColors = true;
        } else if (IsColorProperty(prop.name, "blue") || prop.name == "b") {
            color[2] = NormalizeColorComponent(value); hasFaceColors = true;
        } else if (IsColorProperty(prop.name, "alpha") || prop.name == "a") {
            color[3] = NormalizeColorComponent(value); hasFaceAlpha = true;
        }
    };

    auto appendFaceCustomValues = [&](const std::vector<double>& values) {
        for (size_t i = 0; i < customFacePrimvars.size(); ++i) {
            auto& pv = customFacePrimvars[i];
            const double val = i < values.size() ? values[i] : 0.0;
            pv.assigned.push_back(1u);
            if (pv.valueType == CLAY_IO_PRIMVAR_FLOAT)
                pv.floatValues.push_back(static_cast<float>(val));
            else
                pv.intValues.push_back(static_cast<int32_t>(std::lround(val)));
            pv.elementCount = static_cast<uint64_t>(pv.assigned.size());
        }
    };

    for (const auto& elem : elements) {
        if (elem.name == "vertex") {
            for (int i = 0; i < elem.count; ++i) {
                if (isBinary) {
                    for (const auto& prop : elem.properties) {
                        if (prop.isList) {
                            const int cnt = std::max(0, static_cast<int>(std::lround(
                                ReadBinaryScalar(file, prop.countType, isLittleEndian))));
                            for (int j = 0; j < cnt; ++j)
                                (void)ReadBinaryScalar(file, prop.itemType, isLittleEndian);
                        } else {
                            assignVertexProp(i, prop, ReadBinaryScalar(file, prop.type, isLittleEndian));
                        }
                    }
                } else {
                    std::getline(file, line);
                    std::istringstream iss(line);
                    for (const auto& prop : elem.properties) {
                        if (prop.isList) {
                            int cnt = 0;
                            iss >> cnt;
                            for (int j = 0; j < cnt; ++j) {
                                double skip = 0.0;
                                iss >> skip;
                            }
                        } else {
                            double val = 0.0;
                            iss >> val;
                            assignVertexProp(i, prop, val);
                        }
                    }
                }
            }
        } else if (elem.name == "face") {
            for (int i = 0; i < elem.count; ++i) {
                std::vector<uint32_t> face;
                std::array<float, 4> faceColor = {1.0f, 1.0f, 1.0f, 1.0f};
                std::vector<double> customValues(customFacePrimvars.size(), 0.0);

                if (isBinary) {
                    if (elem.properties.empty()) {
                        const uint8_t count = ReadTypedBinary<uint8_t>(file, isLittleEndian);
                        face.resize(count);
                        for (uint8_t j = 0; j < count; ++j)
                            face[j] = static_cast<uint32_t>(ReadTypedBinary<int32_t>(file, isLittleEndian));
                    } else {
                        for (const auto& prop : elem.properties) {
                            if (prop.isList) {
                                const int count = std::max(0, static_cast<int>(std::lround(
                                    ReadBinaryScalar(file, prop.countType, isLittleEndian))));
                                std::vector<uint32_t> values(static_cast<size_t>(count));
                                for (int j = 0; j < count; ++j) {
                                    values[static_cast<size_t>(j)] = static_cast<uint32_t>(std::max(0,
                                        static_cast<int>(std::lround(
                                            ReadBinaryScalar(file, prop.itemType, isLittleEndian)))));
                                }
                                if (IsFaceVertexIndexListProperty(prop.name))
                                    face = std::move(values);
                            } else {
                                const double val = ReadBinaryScalar(file, prop.type, isLittleEndian);
                                if (IsColorScalarProperty(prop.name))
                                    assignFaceColorProp(faceColor, prop, val);
                                else if (prop.customIndex >= 0 &&
                                         static_cast<size_t>(prop.customIndex) < customValues.size())
                                    customValues[static_cast<size_t>(prop.customIndex)] = val;
                            }
                        }
                    }
                } else {
                    std::getline(file, line);
                    std::istringstream iss(line);
                    if (elem.properties.empty()) {
                        int count = 0;
                        iss >> count;
                        count = std::max(0, count);
                        face.resize(static_cast<size_t>(count));
                        for (int j = 0; j < count; ++j) {
                            int idx = 0;
                            iss >> idx;
                            face[static_cast<size_t>(j)] = static_cast<uint32_t>(std::max(0, idx));
                        }
                    } else {
                        for (const auto& prop : elem.properties) {
                            if (prop.isList) {
                                int count = 0;
                                iss >> count;
                                count = std::max(0, count);
                                std::vector<uint32_t> values(static_cast<size_t>(count));
                                for (int j = 0; j < count; ++j) {
                                    int idx = 0;
                                    iss >> idx;
                                    values[static_cast<size_t>(j)] = static_cast<uint32_t>(std::max(0, idx));
                                }
                                if (IsFaceVertexIndexListProperty(prop.name))
                                    face = std::move(values);
                            } else {
                                double val = 0.0;
                                iss >> val;
                                if (IsColorScalarProperty(prop.name))
                                    assignFaceColorProp(faceColor, prop, val);
                                else if (prop.customIndex >= 0 &&
                                         static_cast<size_t>(prop.customIndex) < customValues.size())
                                    customValues[static_cast<size_t>(prop.customIndex)] = val;
                            }
                        }
                    }
                }

                if (face.size() >= 3u) {
                    mesh.faceVertexCounts.push_back(static_cast<uint32_t>(face.size()));
                    mesh.faceVertexIndices.insert(mesh.faceVertexIndices.end(), face.begin(), face.end());
                    faceColors.push_back(faceColor);
                    appendFaceCustomValues(customValues);
                }
            }
        } else {
            // Skip unknown elements (e.g. edge) so subsequent elements stay aligned.
            for (int i = 0; i < elem.count; ++i) {
                if (isBinary) {
                    for (const auto& prop : elem.properties) {
                        if (prop.isList) {
                            const int cnt = std::max(0, static_cast<int>(std::lround(
                                ReadBinaryScalar(file, prop.countType, isLittleEndian))));
                            for (int j = 0; j < cnt; ++j)
                                (void)ReadBinaryScalar(file, prop.itemType, isLittleEndian);
                        } else {
                            (void)ReadBinaryScalar(file, prop.type, isLittleEndian);
                        }
                    }
                } else {
                    std::getline(file, line);
                }
            }
        }
    }

    if (hasNormals && vertCount > 0) {
        mesh.vertexNormals = std::move(normals);
    }
    if (hasColors && vertCount > 0) {
        IoPrimvarData colorPv;
        colorPv.name = "displayColor";
        colorPv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
        colorPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        colorPv.role = CLAY_IO_PRIMVAR_ROLE_COLOR;
        colorPv.componentCount = 3u;
        colorPv.elementCount = static_cast<uint64_t>(vertCount);
        colorPv.assigned.assign(static_cast<size_t>(vertCount), 1u);
        colorPv.floatValues.reserve(static_cast<size_t>(vertCount) * 3u);
        for (int v = 0; v < vertCount; ++v) {
            colorPv.floatValues.push_back(colors[static_cast<size_t>(v)][0]);
            colorPv.floatValues.push_back(colors[static_cast<size_t>(v)][1]);
            colorPv.floatValues.push_back(colors[static_cast<size_t>(v)][2]);
        }
        mesh.primvars.push_back(std::move(colorPv));
    }
    if (hasAlpha && vertCount > 0) {
        IoPrimvarData opPv;
        opPv.name = "displayOpacity";
        opPv.domain = CLAY_PRIMVAR_DOMAIN_VERTEX;
        opPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        opPv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
        opPv.componentCount = 1u;
        opPv.elementCount = static_cast<uint64_t>(vertCount);
        opPv.assigned.assign(static_cast<size_t>(vertCount), 1u);
        opPv.floatValues.reserve(static_cast<size_t>(vertCount));
        for (int v = 0; v < vertCount; ++v)
            opPv.floatValues.push_back(colors[static_cast<size_t>(v)][3]);
        mesh.primvars.push_back(std::move(opPv));
    }
    if (hasTexcoords && vertCount > 0) {
        IoUvSetData uvSet;
        uvSet.name = "UVMap";
        uvSet.values = std::move(texcoords);
        uvSet.loopIndices.reserve(mesh.faceVertexIndices.size());
        for (uint32_t idx : mesh.faceVertexIndices)
            uvSet.loopIndices.push_back(static_cast<int32_t>(idx));
        mesh.uvSets.push_back(std::move(uvSet));
    }
    for (auto& pv : customVertPrimvars)
        mesh.primvars.push_back(std::move(pv));

    const size_t emittedFaces = mesh.faceVertexCounts.size();
    if (hasFaceColors && faceColors.size() == emittedFaces && emittedFaces > 0u) {
        IoPrimvarData fcPv;
        fcPv.name = "displayColor";
        fcPv.domain = CLAY_PRIMVAR_DOMAIN_UNIFORM;
        fcPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        fcPv.role = CLAY_IO_PRIMVAR_ROLE_COLOR;
        fcPv.componentCount = 3u;
        fcPv.elementCount = static_cast<uint64_t>(emittedFaces);
        fcPv.assigned.assign(emittedFaces, 1u);
        fcPv.floatValues.reserve(emittedFaces * 3u);
        for (size_t fi = 0; fi < emittedFaces; ++fi) {
            fcPv.floatValues.push_back(faceColors[fi][0]);
            fcPv.floatValues.push_back(faceColors[fi][1]);
            fcPv.floatValues.push_back(faceColors[fi][2]);
        }
        mesh.primvars.push_back(std::move(fcPv));
    }
    if (hasFaceAlpha && faceColors.size() == emittedFaces && emittedFaces > 0u) {
        IoPrimvarData foPv;
        foPv.name = "displayOpacity";
        foPv.domain = CLAY_PRIMVAR_DOMAIN_UNIFORM;
        foPv.valueType = CLAY_IO_PRIMVAR_FLOAT;
        foPv.role = CLAY_IO_PRIMVAR_ROLE_GENERIC;
        foPv.componentCount = 1u;
        foPv.elementCount = static_cast<uint64_t>(emittedFaces);
        foPv.assigned.assign(emittedFaces, 1u);
        foPv.floatValues.reserve(emittedFaces);
        for (size_t fi = 0; fi < emittedFaces; ++fi)
            foPv.floatValues.push_back(faceColors[fi][3]);
        mesh.primvars.push_back(std::move(foPv));
    }
    for (auto& pv : customFacePrimvars) {
        if (pv.elementCount > 0u)
            mesh.primvars.push_back(std::move(pv));
    }

    if (!builder.AddMesh(mesh, error))
        return false;

    builder.ReportProgress(1.0f, "Done");
    return true;
}

bool ExportPlyFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error) {
    const JsonOptions opts = JsonOptions::Parse(optionsJson);
    const bool writeNormals = opts.FormatBool("geometry.writeNormals", true);
    const bool writeBinary = opts.FormatBool("encoding.binary", true);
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

    std::vector<ClayVec3> allVerts;
    std::vector<std::array<uint8_t, 4>> allColors;
    std::vector<std::array<uint8_t, 4>> allFaceColors;
    std::vector<ClayVec2> allTexcoords;
    std::vector<PlyCustomProperty> customVertProps;
    std::vector<PlyCustomProperty> customFaceProps;

    std::set<std::string> usedVertPropNames = {
        "x", "y", "z", "nx", "ny", "nz",
        "texture_u", "texture_v", "texcoord_u", "texcoord_v", "u", "v", "s", "t",
        "red", "green", "blue", "alpha",
        "diffuse_red", "diffuse_green", "diffuse_blue", "diffuse_alpha",
        "vertex_red", "vertex_green", "vertex_blue", "vertex_alpha",
        "r", "g", "b", "a",
    };
    std::set<std::string> usedFacePropNames = {
        "vertex_indices", "vertex_index",
        "red", "green", "blue", "alpha",
        "diffuse_red", "diffuse_green", "diffuse_blue", "diffuse_alpha",
        "vertex_red", "vertex_green", "vertex_blue", "vertex_alpha",
        "r", "g", "b", "a",
    };
    std::map<std::string, size_t> vertPropIndexByKey;
    std::map<std::string, size_t> facePropIndexByKey;

    std::vector<std::vector<int>> allFaces;
    std::vector<std::pair<int, int>> allEdges;
    std::vector<PlyObjectRange> objectRanges;

    int offset = 0;
    bool hasColors = false;
    bool hasFaceColors = false;
    bool hasTexcoords = false;

    for (uint64_t mi = 0; mi < scene.mesh_count && scene.meshes; ++mi) {
        const ClayIoMeshView& mesh = scene.meshes[mi];
        const size_t vc = static_cast<size_t>(mesh.vertex_count);
        const size_t fc = static_cast<size_t>(mesh.face_count);
        const size_t globalVertOffset = allVerts.size();
        const size_t globalFaceOffset = allFaces.size();

        PlyObjectRange range;
        range.name = CleanCommentToken(mesh.name ? std::string(mesh.name) : std::string{},
                                       "Mesh_" + std::to_string(mi));
        range.vertexStart = globalVertOffset;
        range.vertexCount = vc;
        range.faceStart = globalFaceOffset;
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

        const auto customVertBindings = BuildCustomBindings(
            mesh, CLAY_PRIMVAR_DOMAIN_VERTEX, vc, globalVertOffset,
            customVertProps, usedVertPropNames, vertPropIndexByKey);
        const auto customFaceBindings = BuildCustomBindings(
            mesh, CLAY_PRIMVAR_DOMAIN_UNIFORM, fc, globalFaceOffset,
            customFaceProps, usedFacePropNames, facePropIndexByKey);

        allVerts.reserve(allVerts.size() + vc);
        for (size_t i = 0; i < vc && mesh.positions; ++i) {
            allVerts.push_back(applyTransform
                ? TransformPoint(mesh.world_transform, mesh.positions[i])
                : mesh.positions[i]);
        }

        AppendDefaultCustomValues(customVertProps, vc);
        AppendDefaultCustomValues(customFaceProps, fc);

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
                ColorFloatToByte(rgb[0]),
                ColorFloatToByte(rgb[1]),
                ColorFloatToByte(rgb[2]),
                ColorFloatToByte(alpha),
            });
        }

        CopyCustomBindingValues(customVertBindings, vc, globalVertOffset, customVertProps);

        allFaceColors.reserve(allFaceColors.size() + fc);
        for (size_t fi = 0; fi < fc; ++fi) {
            float rgb[3] = {1.0f, 1.0f, 1.0f};
            float alpha = 1.0f;
            const bool rc = ReadFloatPrimvar(faceColorPv, fi, rgb, 3u);
            const bool ro = ReadFloatPrimvar(faceOpacityPv, fi, &alpha, 1u);
            hasFaceColors = hasFaceColors || rc || ro;
            allFaceColors.push_back({
                ColorFloatToByte(rgb[0]),
                ColorFloatToByte(rgb[1]),
                ColorFloatToByte(rgb[2]),
                ColorFloatToByte(alpha),
            });
        }

        CopyCustomBindingValues(customFaceBindings, fc, globalFaceOffset, customFaceProps);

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
        const size_t globalVertOffset = allVerts.size();

        PlyObjectRange range;
        range.name = CleanCommentToken(curve.name ? std::string(curve.name) : std::string{},
                                       "Line_" + std::to_string(ci));
        range.vertexStart = globalVertOffset;
        range.vertexCount = vc;
        range.faceStart = allFaces.size();
        range.faceCount = 0u;
        range.edgeStart = allEdges.size();

        allVerts.reserve(allVerts.size() + vc);
        allTexcoords.reserve(allTexcoords.size() + vc);
        allColors.reserve(allColors.size() + vc);
        AppendDefaultCustomValues(customVertProps, vc);

        const bool curveHasColor = curve.has_display_color != 0u;
        const std::array<uint8_t, 4> cBytes = {
            ColorFloatToByte(curveHasColor ? curve.display_color.x : 1.0f),
            ColorFloatToByte(curveHasColor ? curve.display_color.y : 1.0f),
            ColorFloatToByte(curveHasColor ? curve.display_color.z : 1.0f),
            ColorFloatToByte(curveHasColor ? curve.display_color.w : 1.0f),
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
                allEdges.emplace_back(static_cast<int>(globalVertOffset + p),
                                      static_cast<int>(globalVertOffset + p + 1u));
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

    const int nv = static_cast<int>(allVerts.size());
    const int nf = static_cast<int>(allFaces.size());
    const int ne = static_cast<int>(allEdges.size());
    std::vector<ClayVec3> normals;
    if (writeNormals)
        normals = ComputeMergedVertexNormals(allVerts, allFaces);

    auto writeHeader = [&](std::ostream& hdr, bool binaryMode) {
        hdr << "ply\n";
        hdr << (binaryMode ? "format binary_little_endian 1.0\n" : "format ascii 1.0\n");
        hdr << "comment Exported by Clay Graph 3D\n";
        for (const auto& range : objectRanges) {
            hdr << "comment clay_object name=\"" << range.name
                << "\" vertex_start=" << range.vertexStart
                << " vertex_count=" << range.vertexCount
                << " face_start=" << range.faceStart
                << " face_count=" << range.faceCount
                << " edge_start=" << range.edgeStart
                << " edge_count=" << range.edgeCount << "\n";
        }
        hdr << "element vertex " << nv << "\n";
        hdr << "property float x\n";
        hdr << "property float y\n";
        hdr << "property float z\n";
        if (writeNormals) {
            hdr << "property float nx\n";
            hdr << "property float ny\n";
            hdr << "property float nz\n";
        }
        if (hasTexcoords) {
            hdr << "property float texture_u\n";
            hdr << "property float texture_v\n";
        }
        if (hasColors) {
            hdr << "property uchar red\n";
            hdr << "property uchar green\n";
            hdr << "property uchar blue\n";
            hdr << "property uchar alpha\n";
        }
        for (const auto& prop : customVertProps) {
            hdr << "property " << (prop.valueType == CLAY_IO_PRIMVAR_FLOAT ? "float " : "int ")
                << prop.name << "\n";
        }
        hdr << "element face " << nf << "\n";
        hdr << "property list uchar int vertex_indices\n";
        if (hasFaceColors) {
            hdr << "property uchar red\n";
            hdr << "property uchar green\n";
            hdr << "property uchar blue\n";
            hdr << "property uchar alpha\n";
        }
        for (const auto& prop : customFaceProps) {
            hdr << "property " << (prop.valueType == CLAY_IO_PRIMVAR_FLOAT ? "float " : "int ")
                << prop.name << "\n";
        }
        if (ne > 0) {
            hdr << "element edge " << ne << "\n";
            hdr << "property int vertex1\n";
            hdr << "property int vertex2\n";
        }
        hdr << "end_header\n";
    };

    if (writeBinary) {
        std::ofstream out(outPath, std::ios::binary);
        if (!out.is_open()) {
            error = "Cannot write: " + path;
            return false;
        }
        std::ostringstream hdr;
        writeHeader(hdr, true);
        const std::string headerStr = hdr.str();
        out.write(headerStr.data(), static_cast<std::streamsize>(headerStr.size()));

        for (int i = 0; i < nv; ++i) {
            const size_t ui = static_cast<size_t>(i);
            const float pos[3] = {allVerts[ui].x, allVerts[ui].y, allVerts[ui].z};
            out.write(reinterpret_cast<const char*>(pos), 12);
            if (writeNormals) {
                const float nrm[3] = {normals[ui].x, normals[ui].y, normals[ui].z};
                out.write(reinterpret_cast<const char*>(nrm), 12);
            }
            if (hasTexcoords) {
                const float uv[2] = {allTexcoords[ui].x, allTexcoords[ui].y};
                out.write(reinterpret_cast<const char*>(uv), 8);
            }
            if (hasColors) {
                out.write(reinterpret_cast<const char*>(allColors[ui].data()), 4);
            }
            for (const auto& prop : customVertProps) {
                if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT) {
                    const float val = ui < prop.floatValues.size() ? prop.floatValues[ui] : 0.0f;
                    out.write(reinterpret_cast<const char*>(&val), sizeof(val));
                } else {
                    const int32_t val = ui < prop.intValues.size() ? prop.intValues[ui] : 0;
                    out.write(reinterpret_cast<const char*>(&val), sizeof(val));
                }
            }
        }

        for (size_t fi = 0; fi < allFaces.size(); ++fi) {
            const auto& face = allFaces[fi];
            const uint8_t cnt = static_cast<uint8_t>(face.size());
            out.write(reinterpret_cast<const char*>(&cnt), 1);
            for (int vi : face) {
                const int32_t idx = static_cast<int32_t>(vi);
                out.write(reinterpret_cast<const char*>(&idx), 4);
            }
            if (hasFaceColors) {
                const std::array<uint8_t, 4> color =
                    fi < allFaceColors.size() ? allFaceColors[fi] : std::array<uint8_t, 4>{255, 255, 255, 255};
                out.write(reinterpret_cast<const char*>(color.data()), 4);
            }
            for (const auto& prop : customFaceProps) {
                if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT) {
                    const float val = fi < prop.floatValues.size() ? prop.floatValues[fi] : 0.0f;
                    out.write(reinterpret_cast<const char*>(&val), sizeof(val));
                } else {
                    const int32_t val = fi < prop.intValues.size() ? prop.intValues[fi] : 0;
                    out.write(reinterpret_cast<const char*>(&val), sizeof(val));
                }
            }
        }

        for (const auto& edge : allEdges) {
            const int32_t v1 = static_cast<int32_t>(edge.first);
            const int32_t v2 = static_cast<int32_t>(edge.second);
            out.write(reinterpret_cast<const char*>(&v1), 4);
            out.write(reinterpret_cast<const char*>(&v2), 4);
        }
        out.flush();
        if (!out) {
            error = "Failed writing binary PLY file.";
            return false;
        }
    } else {
        std::ofstream out(outPath);
        if (!out.is_open()) {
            error = "Cannot write: " + path;
            return false;
        }
        writeHeader(out, false);

        for (int i = 0; i < nv; ++i) {
            const size_t ui = static_cast<size_t>(i);
            out << allVerts[ui].x << " " << allVerts[ui].y << " " << allVerts[ui].z;
            if (writeNormals)
                out << " " << normals[ui].x << " " << normals[ui].y << " " << normals[ui].z;
            if (hasTexcoords)
                out << " " << allTexcoords[ui].x << " " << allTexcoords[ui].y;
            if (hasColors) {
                out << " " << static_cast<int>(allColors[ui][0])
                    << " " << static_cast<int>(allColors[ui][1])
                    << " " << static_cast<int>(allColors[ui][2])
                    << " " << static_cast<int>(allColors[ui][3]);
            }
            for (const auto& prop : customVertProps) {
                if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT) {
                    out << " " << (ui < prop.floatValues.size() ? prop.floatValues[ui] : 0.0f);
                } else {
                    out << " " << (ui < prop.intValues.size() ? prop.intValues[ui] : 0);
                }
            }
            out << "\n";
        }

        for (size_t fi = 0; fi < allFaces.size(); ++fi) {
            const auto& face = allFaces[fi];
            out << face.size();
            for (int vi : face)
                out << " " << vi;
            if (hasFaceColors) {
                const std::array<uint8_t, 4> color =
                    fi < allFaceColors.size() ? allFaceColors[fi] : std::array<uint8_t, 4>{255, 255, 255, 255};
                out << " " << static_cast<int>(color[0])
                    << " " << static_cast<int>(color[1])
                    << " " << static_cast<int>(color[2])
                    << " " << static_cast<int>(color[3]);
            }
            for (const auto& prop : customFaceProps) {
                if (prop.valueType == CLAY_IO_PRIMVAR_FLOAT) {
                    out << " " << (fi < prop.floatValues.size() ? prop.floatValues[fi] : 0.0f);
                } else {
                    out << " " << (fi < prop.intValues.size() ? prop.intValues[fi] : 0);
                }
            }
            out << "\n";
        }

        for (const auto& edge : allEdges)
            out << edge.first << " " << edge.second << "\n";

        out.flush();
        if (!out) {
            error = "Failed writing ASCII PLY file.";
            return false;
        }
    }

    if (progress)
        progress(1.0f, "Done");
    return true;
}

} // namespace clay::ext::mesh_formats
