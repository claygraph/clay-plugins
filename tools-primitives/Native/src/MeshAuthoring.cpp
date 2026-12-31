#include "MeshAuthoring.h"

#include <clay_ext/clay_ext.hpp>

#include <unordered_map>
#include <vector>

namespace clay::primitives {

bool ApplyIndexedMeshToPrim(const clay::ext::HostContext& host,
                            ClayCommandContext* ctx,
                            const char* primPath,
                            const PrimitiveGenerator::IndexedPrimitiveMesh& mesh,
                            const char* editName,
                            std::string* outError) {
    if (!primPath || !*primPath || mesh.Empty()) {
        if (outError) *outError = "Invalid mesh authoring input.";
        return false;
    }

    clay::ext::MeshEdit meshEdit(host);
    if (!meshEdit) {
        if (outError) *outError = "Host does not provide clay.mesh_edit.";
        return false;
    }

    auto sessionRes = meshEdit.BeginEdit(
        primPath,
        editName ? editName : "AuthorPrimitiveMesh",
        CLAY_MESH_EDIT_INTENT_REPLACEMENT,
        CLAY_MESH_RENDER_FULL_REBUILD,
        ctx);
    if (!sessionRes) {
        if (outError) *outError = sessionRes.Message();
        return false;
    }
    clay::ext::MeshEditSession session = std::move(sessionRes).Value();

    clay::ext::MeshPatchBuilder patch = meshEdit.CreatePatch();
    if (!patch) {
        if (outError) *outError = "Failed to allocate ClayMeshPatchBuilder.";
        return false;
    }

    for (uint32_t faceId : session.GetAliveElements(CLAY_MESH_ELEM_FACE))
        (void)patch.DeleteFace(faceId);
    for (uint32_t vertId : session.GetAliveElements(CLAY_MESH_ELEM_VERTEX))
        (void)patch.DeleteVertex(vertId);

    const size_t vertCount = mesh.vertices.size() / 3;
    std::vector<uint32_t> createdIds;
    createdIds.reserve(vertCount);
    for (size_t i = 0; i < vertCount; ++i) {
        const uint32_t id = patch.AddVertex(clay::ext::Vec3{
            mesh.vertices[i * 3 + 0],
            mesh.vertices[i * 3 + 1],
            mesh.vertices[i * 3 + 2]
        });
        if (id == CLAY_INVALID_INDEX) {
            if (outError) *outError = "patch_add_vertex failed.";
            return false;
        }
        createdIds.push_back(id);
    }

    std::vector<ClayMeshVertexRef> refs;
    for (const std::vector<int>& face : mesh.faces) {
        refs.clear();
        refs.reserve(face.size());
        for (int idx : face) {
            if (idx < 0 || static_cast<size_t>(idx) >= createdIds.size()) {
                if (outError) *outError = "Primitive face vertex index out of range.";
                return false;
            }
            ClayMeshVertexRef ref{};
            ref.is_created = CLAY_TRUE;
            ref.id = createdIds[static_cast<size_t>(idx)];
            refs.push_back(ref);
        }
        if (auto faceRes = patch.CreateFace(refs); !faceRes) {
            if (outError) *outError = faceRes.Message();
            return false;
        }
    }

    if (auto patchRes = session.ApplyPatch(patch); !patchRes) {
        if (outError) *outError = patchRes.Message();
        return false;
    }

    if (!mesh.uvValues.empty() && !mesh.faceVertexCounts.empty() && !mesh.uvLoopIndices.empty()) {
        clay::ext::MeshUvSetData uvSet;
        uvSet.name = mesh.uvSetName.empty() ? "UVMap" : mesh.uvSetName;
        uvSet.uvValues = mesh.uvValues;
        uvSet.faceVertexCounts = mesh.faceVertexCounts;
        uvSet.loopUvIndices = mesh.uvLoopIndices;
        if (auto uvRes = session.ReplaceUvSet(0, uvSet); !uvRes) {
            if (outError) *outError = uvRes.Message();
            return false;
        }
    }

    clay::ext::MeshKernels kernels(host);
    if (kernels) {
        ClayMeshNormalsParams np{};
        np.struct_size = sizeof(ClayMeshNormalsParams);
        np.op = CLAY_MESH_NORMALS_RECALCULATE;
        (void)kernels.RecalculateNormals(session, np);
    }

    auto commitRes = session.Commit();
    if (!commitRes) {
        if (outError) *outError = commitRes.Message();
        return false;
    }
    return true;
}

bool CaptureIndexedMeshFromPrim(const clay::ext::HostContext& host,
                                ClayCommandContext* ctx,
                                const char* primPath,
                                PrimitiveGenerator::IndexedPrimitiveMesh& outMesh,
                                std::string* outError) {
    outMesh = {};
    if (!primPath || !*primPath) {
        if (outError) *outError = "Invalid prim path.";
        return false;
    }

    clay::ext::MeshEdit meshEdit(host);
    if (!meshEdit) {
        if (outError) *outError = "Host does not provide clay.mesh_edit.";
        return false;
    }

    auto sessionRes = meshEdit.BeginEdit(
        primPath,
        "CapturePrimitiveSnapshot",
        CLAY_MESH_EDIT_INTENT_GENERIC,
        CLAY_MESH_RENDER_NONE,
        ctx);
    if (!sessionRes) {
        if (outError) *outError = sessionRes.Message();
        return false;
    }
    clay::ext::MeshEditSession session = std::move(sessionRes).Value();

    auto posRes = session.GetPositions();
    if (!posRes) {
        if (outError) *outError = posRes.Message();
        return false;
    }
    const clay::ext::MeshPositionsData& posData = posRes.Value();
    std::unordered_map<uint32_t, int> idToDense;
    idToDense.reserve(posData.vertexIds.size());
    outMesh.vertices.reserve(posData.positions.size() * 3);
    for (size_t i = 0; i < posData.vertexIds.size() && i < posData.positions.size(); ++i) {
        idToDense[posData.vertexIds[i]] = static_cast<int>(i);
        outMesh.vertices.push_back(posData.positions[i].x);
        outMesh.vertices.push_back(posData.positions[i].y);
        outMesh.vertices.push_back(posData.positions[i].z);
    }

    const std::vector<uint32_t> faceIds = session.GetAliveElements(CLAY_MESH_ELEM_FACE);
    outMesh.faces.reserve(faceIds.size());
    outMesh.faceVertexCounts.reserve(faceIds.size());
    for (uint32_t fId : faceIds) {
        const std::vector<uint32_t> fVerts = session.GetFaceVertices(fId);
        std::vector<int> denseFace;
        denseFace.reserve(fVerts.size());
        bool ok = true;
        for (uint32_t vId : fVerts) {
            const auto it = idToDense.find(vId);
            if (it == idToDense.end()) {
                ok = false;
                break;
            }
            denseFace.push_back(it->second);
        }
        if (ok && denseFace.size() >= 3) {
            outMesh.faceVertexCounts.push_back(static_cast<uint32_t>(denseFace.size()));
            outMesh.faces.push_back(std::move(denseFace));
        }
    }

    outMesh.uvSetName = "UVMap";
    if (auto setsRes = session.ListUvSets(); setsRes && !setsRes->empty() && !setsRes->front().name.empty()) {
        outMesh.uvSetName = setsRes->front().name;
    }
    if (auto uvRes = session.ReadUvSet(0); uvRes) {
        outMesh.uvValues = std::move(uvRes->uvValues);
        outMesh.uvLoopIndices = std::move(uvRes->loopUvIndices);
    }

    session.Cancel();
    return true;
}

} // namespace clay::primitives
