#include "StrokeCommit.h"

#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace clay::sculpting {

namespace {

void AppendSymmetricStrokeUpdates(const clay::ext::HostContext& hostCtx,
                                  const std::string& primPath,
                                  std::vector<uint32_t>& ids,
                                  std::vector<Vec3>& afterPositions,
                                  std::vector<Vec3>* beforePositions = nullptr) {
    if (primPath.empty() || ids.empty() || ids.size() != afterPositions.size())
        return;
    if (beforePositions && beforePositions->size() != ids.size())
        return;

    clay::ext::Spatial spatial(hostCtx);
    if (!spatial.Available())
        return;

    const auto symRes = spatial.GetSymmetrySettings(nullptr);
    if (!symRes.Ok() || !symRes.Value().enabled)
        return;
    const clay::ext::SymmetrySettings& sym = symRes.Value();

    Mat4 worldTransform = Mat4::Identity();
    if (!TryGetMeshWorldTransform(hostCtx, primPath, worldTransform))
        return;
    const Mat4 invWorld = worldTransform.Inverse();

    const auto matesRes = spatial.FindSymmetricVertices(
        nullptr, primPath.c_str(), ids, sym);
    if (!matesRes.Ok() || matesRes.Value().size() != ids.size())
        return;
    const std::vector<uint32_t>& mates = matesRes.Value();

    std::unordered_set<uint32_t> seen(ids.begin(), ids.end());
    const size_t baseCount = ids.size();
    ids.reserve(baseCount * 2u);
    afterPositions.reserve(baseCount * 2u);
    if (beforePositions)
        beforePositions->reserve(baseCount * 2u);

    for (size_t i = 0; i < baseCount; ++i) {
        const uint32_t mateId = mates[i];
        if (mateId == CLAY_INVALID_INDEX || !seen.insert(mateId).second)
            continue;

        const auto mirroredAfterWorld =
            spatial.MirrorPosition(sym, worldTransform.TransformPoint(afterPositions[i]));
        if (!mirroredAfterWorld.Ok())
            continue;

        if (beforePositions) {
            const auto mirroredBeforeWorld =
                spatial.MirrorPosition(sym, worldTransform.TransformPoint((*beforePositions)[i]));
            if (!mirroredBeforeWorld.Ok())
                continue;
            beforePositions->push_back(invWorld.TransformPoint(mirroredBeforeWorld.Value()));
        }

        ids.push_back(mateId);
        afterPositions.push_back(invWorld.TransformPoint(mirroredAfterWorld.Value()));
    }
}

} // namespace

std::string ResolveActiveMeshPath(const clay::ext::HostContext& hostCtx) {
    clay::ext::Selection selection(hostCtx);
    clay::ext::Scene scene(hostCtx);
    if (!selection.Valid() || !scene.Available())
        return {};

    const std::string active = selection.ActiveObject();
    if (!active.empty() && scene.HasSourceMesh(nullptr, active.c_str()))
        return active;

    for (const std::string& path : selection.SelectedObjects()) {
        if (!path.empty() && scene.HasSourceMesh(nullptr, path.c_str()))
            return path;
    }
    return {};
}

bool EnsureMeshEditable(const clay::ext::HostContext& hostCtx,
                        const clay::ext::ToolHost& toolHost,
                        const std::string& primPath) {
    if (primPath.empty())
        return false;

    clay::ext::Scene scene(hostCtx);
    if (!scene.Available() || !scene.HasSourceMesh(nullptr, primPath.c_str()))
        return false;

    std::string reason;
    if (!scene.IsEditTargetWritable(nullptr, &reason)) {
        toolHost.SetStatus(
            reason.empty() ? "Active edit target is not writable." : reason.c_str(),
            CLAY_SEVERITY_WARNING);
        return false;
    }
    return true;
}

bool TryGetMeshWorldTransform(const clay::ext::HostContext& hostCtx,
                              const std::string& primPath,
                              Mat4& outWorld) {
    outWorld = Mat4::Identity();
    if (primPath.empty())
        return false;

    clay::ext::Scene scene(hostCtx);
    if (!scene.Available())
        return false;

    const auto worldRes = scene.GetWorldMatrix(nullptr, primPath.c_str(), /*evaluated=*/true);
    if (!worldRes.Ok())
        return false;
    outWorld = worldRes.Value();
    return true;
}

bool ApplyInteractivePositions(const clay::ext::HostContext& hostCtx,
                               const std::string& primPath,
                               const char* editName,
                               std::span<const uint32_t> stableVertexIds,
                               std::span<const Vec3> localPositions) {
    if (stableVertexIds.empty())
        return true;
    if (primPath.empty() || stableVertexIds.size() != localPositions.size())
        return false;

    clay::ext::MeshEdit meshEdit(hostCtx);
    if (!meshEdit.Available())
        return false;

    std::vector<uint32_t> applyIds(stableVertexIds.begin(), stableVertexIds.end());
    std::vector<Vec3> applyPositions(localPositions.begin(), localPositions.end());
    AppendSymmetricStrokeUpdates(hostCtx, primPath, applyIds, applyPositions, nullptr);

    auto sessionRes = meshEdit.BeginEdit(
        primPath.c_str(),
        editName ? editName : "Sculpt Preview",
        CLAY_MESH_EDIT_INTENT_INTERACTIVE_DEFORM,
        CLAY_MESH_RENDER_INTERACTIVE_POSITIONS);
    if (!sessionRes.Ok())
        return false;

    clay::ext::MeshEditSession& session = sessionRes.Value();
    (void)session.DeferNormalUpdates(true);

    if (!session.SetVertexPositionsSparse(applyIds, applyPositions).Ok())
        return false;

    return session.Commit().Ok();
}

bool RestorePositionsFinal(const clay::ext::HostContext& hostCtx,
                           const std::string& primPath,
                           const char* editName,
                           std::span<const uint32_t> stableVertexIds,
                           std::span<const Vec3> localPositions) {
    if (primPath.empty() || stableVertexIds.empty() ||
        stableVertexIds.size() != localPositions.size()) {
        return false;
    }

    clay::ext::MeshEdit meshEdit(hostCtx);
    if (!meshEdit.Available())
        return false;

    std::vector<uint32_t> restoreIds(stableVertexIds.begin(), stableVertexIds.end());
    std::vector<Vec3> restorePositions(localPositions.begin(), localPositions.end());
    AppendSymmetricStrokeUpdates(hostCtx, primPath, restoreIds, restorePositions, nullptr);

    auto sessionRes = meshEdit.BeginEdit(
        primPath.c_str(),
        editName ? editName : "Restore Stroke",
        CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
        CLAY_MESH_RENDER_FINAL_POSITIONS);
    if (!sessionRes.Ok())
        return false;

    clay::ext::MeshEditSession& session = sessionRes.Value();
    if (!session.SetVertexPositionsSparse(restoreIds, restorePositions).Ok())
        return false;

    return session.Commit().Ok();
}

bool CommitStrokePositions(const clay::ext::HostContext& hostCtx,
                           const clay::ext::ToolHost& toolHost,
                           const std::string& primPath,
                           const std::string& strokeName,
                           std::span<const uint32_t> stableVertexIds,
                           std::span<const Vec3> beforePositions,
                           std::span<const Vec3> afterPositions) {
    if (primPath.empty() || stableVertexIds.empty() ||
        stableVertexIds.size() != beforePositions.size() ||
        stableVertexIds.size() != afterPositions.size()) {
        return false;
    }

    // Deduplicate by stable vertex ID, keeping the earliest before position
    // and latest after position.
    std::vector<uint32_t> uniqueIds;
    std::vector<Vec3> uniqueBefore;
    std::vector<Vec3> uniqueAfter;
    std::unordered_map<uint32_t, size_t> slotById;
    uniqueIds.reserve(stableVertexIds.size());
    uniqueBefore.reserve(stableVertexIds.size());
    uniqueAfter.reserve(stableVertexIds.size());
    slotById.reserve(stableVertexIds.size());

    for (size_t i = 0; i < stableVertexIds.size(); ++i) {
        const uint32_t id = stableVertexIds[i];
        if (id == CLAY_INVALID_INDEX)
            continue;
        const auto [it, inserted] = slotById.emplace(id, uniqueIds.size());
        if (inserted) {
            uniqueIds.push_back(id);
            uniqueBefore.push_back(beforePositions[i]);
            uniqueAfter.push_back(afterPositions[i]);
        } else {
            uniqueAfter[it->second] = afterPositions[i];
        }
    }

    std::vector<uint32_t> changedIds;
    std::vector<Vec3> changedBefore;
    std::vector<Vec3> changedAfter;
    changedIds.reserve(uniqueIds.size());
    changedBefore.reserve(uniqueIds.size());
    changedAfter.reserve(uniqueIds.size());

    for (size_t i = 0; i < uniqueIds.size(); ++i) {
        if (DistanceSq(uniqueAfter[i], uniqueBefore[i]) > 1.0e-14f) {
            changedIds.push_back(uniqueIds[i]);
            changedBefore.push_back(uniqueBefore[i]);
            changedAfter.push_back(uniqueAfter[i]);
        }
    }

    if (changedIds.empty()) {
        (void)RestorePositionsFinal(
            hostCtx, primPath, "Finalize Unchanged Stroke", uniqueIds, uniqueBefore);
        return true;
    }

    AppendSymmetricStrokeUpdates(
        hostCtx, primPath, changedIds, changedAfter, &changedBefore);

    clay::ext::MeshEdit meshEdit(hostCtx);
    const auto commitRes = meshEdit.CommitVertexDeformStroke(
        primPath.c_str(),
        strokeName.empty() ? "Deform" : strokeName.c_str(),
        changedIds,
        changedBefore,
        changedAfter,
        nullptr);
    if (!commitRes.Ok()) {
        (void)RestorePositionsFinal(
            hostCtx, primPath, "Restore Failed Stroke", changedIds, changedBefore);
        toolHost.SetStatus(
            commitRes.Message().empty() ? "Deform stroke commit failed." : commitRes.Message().c_str(),
            CLAY_SEVERITY_ERROR);
        return false;
    }

    return true;
}

} // namespace clay::sculpting
