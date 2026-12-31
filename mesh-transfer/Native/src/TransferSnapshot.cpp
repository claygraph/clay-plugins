#include "TransferSnapshot.h"

#include <algorithm>
#include <string_view>

namespace clay::transfer {
namespace {

PrimvarDomain ToPrimvarDomain(ClayPrimvarDomain d) noexcept {
    switch (d) {
        case CLAY_PRIMVAR_DOMAIN_CONSTANT:     return PrimvarDomain::Constant;
        case CLAY_PRIMVAR_DOMAIN_VERTEX:       return PrimvarDomain::Vertex;
        case CLAY_PRIMVAR_DOMAIN_UNIFORM:      return PrimvarDomain::Uniform;
        case CLAY_PRIMVAR_DOMAIN_FACE_VARYING: return PrimvarDomain::FaceVarying;
        case CLAY_PRIMVAR_DOMAIN_VARYING:      return PrimvarDomain::Varying;
        default:                               return PrimvarDomain::Constant;
    }
}

bool IsLikelyUvPrimvar(const clay::ext::PrimvarMeta& meta) {
    if (meta.valueType != CLAY_VAL_VEC2F_ARRAY && meta.valueType != CLAY_VAL_VEC2F)
        return false;
    if (meta.domain != CLAY_PRIMVAR_DOMAIN_FACE_VARYING &&
        meta.domain != CLAY_PRIMVAR_DOMAIN_VERTEX &&
        meta.domain != CLAY_PRIMVAR_DOMAIN_VARYING) {
        return false;
    }
    const std::string_view n = meta.name;
    return n == "st" || n.starts_with("st") || n.starts_with("uv") ||
           n.starts_with("UV") || n.starts_with("map") || n.starts_with("texCoord");
}

bool IsSkinPrimvarName(std::string_view name) {
    return name == "skel:jointIndices" || name == "skel:jointWeights" ||
           name == "skel:geomBindTransform" || name == "skel:skinningMethod";
}

size_t DomainSlotCount(const IndexedMeshData& mesh, PrimvarDomain domain) noexcept {
    switch (domain) {
        case PrimvarDomain::Constant:    return 1u;
        case PrimvarDomain::Vertex:
        case PrimvarDomain::Varying:     return mesh.VertexCount();
        case PrimvarDomain::Uniform:     return mesh.FaceCount();
        case PrimvarDomain::FaceVarying: return mesh.faces.TotalIndexCount();
    }
    return 0u;
}

void AppendUvCornerSet(IndexedMeshData& mesh,
                       int slotIndex,
                       const std::string& primvarName,
                       ClayPrimvarDomain domain,
                       const std::vector<clay::ext::Vec2>& uvs) {
    if (uvs.empty() || mesh.faces.empty())
        return;
    CornerFloatSet set;
    set.name = "uv:" + std::to_string(slotIndex) + ":" + primvarName;
    set.componentCount = 2u;
    set.usdTypeName = "texCoord2f[]";
    set.values.reserve(uvs.size() * 2u);
    for (const Vec2& uv : uvs) {
        set.values.push_back(uv.x);
        set.values.push_back(uv.y);
    }

    const size_t totalCorners = mesh.faces.TotalIndexCount();
    set.loops.counts = mesh.faces.counts;
    set.loops.offsets = mesh.faces.offsets;
    set.loops.indices.resize(totalCorners, -1);

    if (domain == CLAY_PRIMVAR_DOMAIN_FACE_VARYING && uvs.size() == totalCorners) {
        for (size_t i = 0; i < totalCorners; ++i)
            set.loops.indices[i] = static_cast<int>(i);
    } else if ((domain == CLAY_PRIMVAR_DOMAIN_VERTEX || domain == CLAY_PRIMVAR_DOMAIN_VARYING) &&
               uvs.size() == mesh.VertexCount()) {
        for (size_t i = 0; i < totalCorners; ++i) {
            const int vi = mesh.faces.indices[i];
            set.loops.indices[i] = (vi >= 0 && static_cast<size_t>(vi) < uvs.size()) ? vi : -1;
        }
    } else {
        return;
    }
    mesh.cornerFloatSets.push_back(std::move(set));
}

bool AppendGenericPrimvar(IndexedMeshData& mesh,
                          const clay::ext::PrimvarMeta& meta,
                          const clay::ext::VariantValue& val) {
    IndexedPrimvar pv;
    pv.descriptor.name = meta.name;
    pv.descriptor.domain = ToPrimvarDomain(meta.domain);
    pv.descriptor.elementSize = std::max<uint32_t>(1u, meta.elementSize);

    if (meta.name == "skel:jointIndices") {
        pv.descriptor.role = PrimvarRole::SkinJointIndices;
        pv.descriptor.transferPolicy = PrimvarTransferPolicy::SkinWeights;
    } else if (meta.name == "skel:jointWeights") {
        pv.descriptor.role = PrimvarRole::SkinJointWeights;
        pv.descriptor.transferPolicy = PrimvarTransferPolicy::SkinWeights;
    } else if (meta.name == "displayColor" || meta.name == "displayOpacity") {
        pv.descriptor.role = PrimvarRole::Color;
        pv.descriptor.transferPolicy = PrimvarTransferPolicy::Interpolate;
    } else {
        pv.descriptor.role = PrimvarRole::Generic;
    }

    const size_t slotCount = DomainSlotCount(mesh, pv.descriptor.domain);
    if (slotCount == 0u) return false;

    auto fillFloats = [&](uint32_t compCount, const float* src, size_t scalarCount) -> bool {
        pv.descriptor.valueType = PrimvarValueType::Float;
        pv.descriptor.componentCount = compCount;
        const size_t width = pv.descriptor.ValueWidth();
        const size_t expected = slotCount * width;
        if (scalarCount != expected) return false;
        pv.floatValues.assign(src, src + scalarCount);
        pv.assigned.assign(slotCount, 1u);
        return true;
    };

    switch (val.Type()) {
        case CLAY_VAL_FLOAT: {
            if (pv.descriptor.domain != PrimvarDomain::Constant) return false;
            const float f = val.AsFloat();
            if (!fillFloats(1u, &f, 1u)) return false;
            break;
        }
        case CLAY_VAL_VEC2F: {
            if (pv.descriptor.domain != PrimvarDomain::Constant) return false;
            const auto* v2 = val.TryAs<Vec2>();
            if (!v2) return false;
            const float v[2] = {v2->x, v2->y};
            if (!fillFloats(2u, v, 2u)) return false;
            break;
        }
        case CLAY_VAL_VEC3F: {
            if (pv.descriptor.domain != PrimvarDomain::Constant) return false;
            const auto* v3 = val.TryAs<Vec3>();
            if (!v3) return false;
            const float v[3] = {v3->x, v3->y, v3->z};
            if (!fillFloats(3u, v, 3u)) return false;
            break;
        }
        case CLAY_VAL_VEC4F: {
            if (pv.descriptor.domain != PrimvarDomain::Constant) return false;
            const auto* v4 = val.TryAs<Vec4>();
            if (!v4) return false;
            const float v[4] = {v4->x, v4->y, v4->z, v4->w};
            if (!fillFloats(4u, v, 4u)) return false;
            break;
        }
        case CLAY_VAL_INT32: {
            if (pv.descriptor.domain != PrimvarDomain::Constant) return false;
            pv.descriptor.valueType = PrimvarValueType::Int;
            pv.descriptor.componentCount = 1u;
            pv.descriptor.transferPolicy = PrimvarTransferPolicy::Copy;
            pv.intValues = {static_cast<int>(val.AsInt64())};
            pv.assigned = {1u};
            break;
        }
        case CLAY_VAL_FLOAT_ARRAY: {
            const auto* arr = val.TryAs<std::vector<float>>();
            if (!arr || !fillFloats(1u, arr->data(), arr->size())) return false;
            break;
        }
        case CLAY_VAL_DOUBLE_ARRAY: {
            const auto* arr = val.TryAs<std::vector<double>>();
            if (!arr) return false;
            std::vector<float> f(arr->size());
            for (size_t i = 0; i < arr->size(); ++i)
                f[i] = static_cast<float>((*arr)[i]);
            if (!fillFloats(1u, f.data(), f.size())) return false;
            break;
        }
        case CLAY_VAL_VEC2F_ARRAY: {
            const auto* arr = val.TryAs<std::vector<Vec2>>();
            if (!arr) return false;
            std::vector<float> f;
            f.reserve(arr->size() * 2u);
            for (const auto& v : *arr) { f.push_back(v.x); f.push_back(v.y); }
            if (!fillFloats(2u, f.data(), f.size())) return false;
            break;
        }
        case CLAY_VAL_VEC3F_ARRAY: {
            const auto* arr = val.TryAs<std::vector<Vec3>>();
            if (!arr) return false;
            std::vector<float> f;
            f.reserve(arr->size() * 3u);
            for (const auto& v : *arr) { f.push_back(v.x); f.push_back(v.y); f.push_back(v.z); }
            if (!fillFloats(3u, f.data(), f.size())) return false;
            break;
        }
        case CLAY_VAL_VEC4F_ARRAY: {
            const auto* arr = val.TryAs<std::vector<Vec4>>();
            if (!arr) return false;
            std::vector<float> f;
            f.reserve(arr->size() * 4u);
            for (const auto& v : *arr) {
                f.push_back(v.x); f.push_back(v.y); f.push_back(v.z); f.push_back(v.w);
            }
            if (!fillFloats(4u, f.data(), f.size())) return false;
            break;
        }
        case CLAY_VAL_INT32_ARRAY: {
            const auto* arr = val.TryAs<std::vector<int32_t>>();
            if (!arr) return false;
            pv.descriptor.valueType = PrimvarValueType::Int;
            pv.descriptor.componentCount = 1u;
            pv.descriptor.transferPolicy = PrimvarTransferPolicy::Copy;
            const size_t expected = slotCount * pv.descriptor.ValueWidth();
            if (arr->size() != expected) return false;
            pv.intValues.assign(arr->begin(), arr->end());
            pv.assigned.assign(slotCount, 1u);
            break;
        }
        default:
            return false;
    }

    mesh.primvars.push_back(std::move(pv));
    return true;
}

} // namespace

TransferMeshSnapshot CaptureMeshSnapshot(
    const clay::ext::Scene& scene,
    const clay::ext::MeshEdit& meshEdit,
    ClayCommandContext* ctx,
    const std::string& meshPrimPath,
    bool evaluated,
    std::string* outError) {
    TransferMeshSnapshot snapshot;
    if (meshPrimPath.empty() || !scene.Available() || !meshEdit) {
        if (outError) *outError = "Scene or MeshEdit host interface is unavailable.";
        return snapshot;
    }

    auto indexedRes = meshEdit.ReadMeshTopology(meshPrimPath.c_str(), evaluated, ctx);
    if (!indexedRes) {
        if (outError) *outError = indexedRes.Message();
        return snapshot;
    }
    const clay::ext::MeshIndexedSnapshot& indexed = indexedRes.Value();

    auto revRes = scene.GetPrimRevision(ctx, meshPrimPath.c_str());
    if (!revRes || !revRes.Value().isMesh) {
        if (outError) *outError = "Prim is not a valid mesh: " + meshPrimPath;
        return snapshot;
    }
    const clay::ext::PrimRevisionSnapshot& rev = revRes.Value();

    auto data = std::make_shared<IndexedMeshData>();
    data->vertices.reserve(indexed.positions.size() * 3u);
    for (const Vec3& p : indexed.positions) {
        data->vertices.push_back(p.x);
        data->vertices.push_back(p.y);
        data->vertices.push_back(p.z);
    }

    data->faces.counts.reserve(indexed.faceVertexCounts.size());
    for (uint32_t c : indexed.faceVertexCounts)
        data->faces.counts.push_back(static_cast<int>(c));
    data->faces.indices.reserve(indexed.faceVertexIndices.size());
    for (uint32_t idx : indexed.faceVertexIndices)
        data->faces.indices.push_back(static_cast<int>(idx));
    data->faces.RebuildOffsets();

    if (indexed.denseVertexIds.size() == indexed.positions.size()) {
        data->denseVertexIds.reserve(indexed.denseVertexIds.size());
        for (uint32_t vid : indexed.denseVertexIds)
            data->denseVertexIds.push_back(VertexId{vid});
    } else {
        data->denseVertexIds.reserve(indexed.positions.size());
        for (size_t i = 0; i < indexed.positions.size(); ++i)
            data->denseVertexIds.push_back(VertexId{static_cast<uint32_t>(i)});
    }

    if (indexed.denseFaceIds.size() == indexed.faceVertexCounts.size()) {
        data->denseFaceIds.reserve(indexed.denseFaceIds.size());
        for (uint32_t fid : indexed.denseFaceIds)
            data->denseFaceIds.push_back(FaceId{fid});
    } else {
        data->denseFaceIds.reserve(indexed.faceVertexCounts.size());
        for (size_t i = 0; i < indexed.faceVertexCounts.size(); ++i)
            data->denseFaceIds.push_back(FaceId{static_cast<uint32_t>(i)});
    }

    if (indexed.cornerNormals.size() == data->faces.TotalIndexCount() &&
        !indexed.cornerNormals.empty()) {
        CornerFloatSet normSet;
        normSet.name = "normal:0:normals";
        normSet.componentCount = 3u;
        normSet.usdTypeName = "normal3f[]";
        normSet.values.reserve(indexed.cornerNormals.size() * 3u);
        for (const Vec3& n : indexed.cornerNormals) {
            normSet.values.push_back(n.x);
            normSet.values.push_back(n.y);
            normSet.values.push_back(n.z);
        }
        normSet.loops.counts = data->faces.counts;
        normSet.loops.offsets = data->faces.offsets;
        normSet.loops.indices.resize(indexed.cornerNormals.size());
        for (size_t i = 0; i < indexed.cornerNormals.size(); ++i)
            normSet.loops.indices[i] = static_cast<int>(i);
        data->cornerFloatSets.push_back(std::move(normSet));
    }

    if (auto matRes = scene.GetBoundMaterial(ctx, meshPrimPath.c_str());
        matRes && !matRes.Value().empty()) {
        snapshot.materialId = matRes.Value();
        data->faceMaterialIds.assign(data->FaceCount(), matRes.Value());
    }

    if (auto metasRes = scene.ListPrimvars(ctx, meshPrimPath.c_str()); metasRes) {
        auto metas = std::move(metasRes.Value());
        // Put "st" first so UV slot 0 is always primary "st" when present.
        std::stable_sort(metas.begin(), metas.end(),
                         [](const clay::ext::PrimvarMeta& a, const clay::ext::PrimvarMeta& b) {
                             const bool aSt = (a.name == "st");
                             const bool bSt = (b.name == "st");
                             return aSt != bSt ? aSt : false;
                         });
        int uvSlot = 0;
        for (const auto& meta : metas) {
            if (meta.name == "normals" || meta.name.starts_with("clay:normalSets:"))
                continue;
            auto valRes = scene.ReadPrimvar(ctx, meshPrimPath.c_str(), meta.name.c_str());
            if (!valRes)
                continue;
            const clay::ext::VariantValue& val = valRes.Value();
            if (IsLikelyUvPrimvar(meta) && val.Type() == CLAY_VAL_VEC2F_ARRAY) {
                if (const auto* uvs = val.TryAs<std::vector<Vec2>>()) {
                    AppendUvCornerSet(*data, uvSlot++, meta.name, meta.domain, *uvs);
                }
                continue;
            }
            if (IsSkinPrimvarName(meta.name)) {
                (void)AppendGenericPrimvar(*data, meta, val);
                continue;
            }
            (void)AppendGenericPrimvar(*data, meta, val);
        }
    }

    if (auto worldRes = scene.GetWorldMatrix(ctx, meshPrimPath.c_str(), true); worldRes)
        snapshot.worldTransform = worldRes.Value();

    snapshot.meshId = meshPrimPath;
    snapshot.instanceSerial = rev.identity;
    snapshot.topologyRevision = RevisionToken{indexed.topologyRevision};
    snapshot.positionRevision = RevisionToken{indexed.positionRevision};
    snapshot.attributeRevision = RevisionToken{indexed.attributeRevision};
    snapshot.transformRevision = RevisionToken{rev.worldTransform};
    snapshot.mesh = std::move(data);
    return snapshot;
}

} // namespace clay::transfer
