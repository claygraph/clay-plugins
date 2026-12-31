#include "TransferTool.h"

#include "TransferApplyCommand.h"
#include "TransferCorrespondenceMap.h"
#include "TransferDefinition.h"
#include "TransferJson.h"
#include "TransferMath.h"
#include "TransferSnapshot.h"
#include "TransferSolver.h"
#include "TransferStaging.h"
#include "TransferSurfaceIndex.h"
#include "TransferTextureCompatibility.h"
#include "TransferTextureImage.h"
#include "TransferTextureStaging.h"
#include "TransferTriangulation.h"
#include "TransferTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace clay::transfer {
namespace {

using clay::ext::Assets;
using clay::ext::Color4;
using clay::ext::HostContext;
using clay::ext::HotkeyHintSpec;
using clay::ext::MeshEdit;
using clay::ext::MeshPreviewTextureChannel;
using clay::ext::MeshRenderPreviewDesc;
using clay::ext::OverlayDrawer;
using clay::ext::PrimRevisionSnapshot;
using clay::ext::Scene;
using clay::ext::Selection;
using clay::ext::TexturingClient;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;
using clay::ext::ToolsRegistry;
using clay::ext::UiBuilder;
using clay::ext::UiRegistry;
using clay::ext::ViewportDomainRegistry;
using clay::ext::ViewportToolSpec;

constexpr const char* kTransferPreviewOwnerId = "mesh.transfer.preview";
constexpr const char* kTransferOverlayChannel = "mesh.transfer";
constexpr const char* kTransferLandmarkOverlayChannel = "mesh.transfer.landmarks";
constexpr const char* kTransferOverlayOwner = "transfer-tool";
constexpr std::array<int, 4> kTextureResolutions = {512, 1024, 2048, 4096};

constexpr Color4 kSourceActiveColor{24.0f / 255.0f, 82.0f / 255.0f, 140.0f / 255.0f, 1.0f};
constexpr Color4 kTargetActiveColor{20.0f / 255.0f, 112.0f / 255.0f, 68.0f / 255.0f, 1.0f};
constexpr Color4 kSourcePlacedColor{111.0f / 255.0f, 135.0f / 255.0f, 150.0f / 255.0f, 1.0f};
constexpr Color4 kTargetPlacedColor{112.0f / 255.0f, 143.0f / 255.0f, 122.0f / 255.0f, 1.0f};
constexpr Color4 kSourceLandmarkNeon{20.0f / 255.0f, 235.0f / 255.0f, 1.0f, 1.0f};
constexpr Color4 kTargetLandmarkNeon{105.0f / 255.0f, 1.0f, 95.0f / 255.0f, 1.0f};
constexpr Color4 kSelectedPairColor{1.0f, 248.0f / 255.0f, 70.0f / 255.0f, 1.0f};
constexpr Color4 kHoveredLandmarkColor{1.0f, 65.0f / 255.0f, 205.0f / 255.0f, 1.0f};

bool SameTransform(const Mat4& a, const Mat4& b) noexcept {
    for (size_t i = 0; i < 16u; ++i) {
        if (!std::isfinite(a.m[i]) || !std::isfinite(b.m[i]) ||
            std::fabs(a.m[i] - b.m[i]) > 1.0e-5f) {
            return false;
        }
    }
    return true;
}

bool IsPngPath(std::string_view path) {
    std::string ext = std::filesystem::path(std::string(path)).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".png";
}

bool HasUvSet(const IndexedMeshData& mesh, int index) {
    const std::string exact = "uv:" + std::to_string(index);
    const std::string prefix = exact + ":";
    return std::any_of(mesh.cornerFloatSets.begin(), mesh.cornerFloatSets.end(),
                       [&](const CornerFloatSet& set) {
                           return set.name == exact || set.name.starts_with(prefix);
                       });
}

bool TargetTextureAliasesSource(const TransferMaterialTextureUse& target,
                                std::span<const TransferMaterialTextureUse> sources) {
    if (!target.hasExistingTexture || target.resolvedPath.empty())
        return false;
    return std::any_of(sources.begin(), sources.end(),
                       [&](const TransferMaterialTextureUse& src) {
                           return src.materialId == target.materialId ||
                                  TextureFilesAlias(target.resolvedPath, src.resolvedPath);
                       });
}

bool CanUpdateTargetTexture(const TransferMaterialTextureUse& target,
                            std::span<const TransferMaterialTextureUse> sources) {
    return target.hasExistingTexture && !target.authoredPath.empty() &&
           !target.resolvedPath.empty() && IsPngPath(target.resolvedPath) &&
           TextureFileFingerprint(target.resolvedPath) != 0u &&
           !TargetTextureAliasesSource(target, sources);
}

const TransferMaterialTextureUse* FindTargetByKey(
    const std::vector<TransferMaterialTextureUse>& targets,
    std::string_view key) {
    if (key.empty())
        return nullptr;
    for (const auto& t : targets) {
        if (t.key == key)
            return &t;
    }
    return nullptr;
}

std::string TargetSlotDisplayLabel(const TransferMaterialTextureUse& use) {
    const std::string matName = PrimPathName(use.materialId);
    std::string label = matName.empty() ? use.materialId : matName;
    if (!use.input.empty())
        label += " / " + use.input;
    if (use.hasExistingTexture && !use.authoredPath.empty())
        label += " (" + std::filesystem::path(use.authoredPath).filename().string() + ")";
    return label;
}

const char* QualityClassLabel(TransferQualityClass q) noexcept {
    switch (q) {
        case TransferQualityClass::Good: return "Good";
        case TransferQualityClass::Review: return "Review";
        case TransferQualityClass::Poor: return "Poor";
    }
    return "Poor";
}

const char* PrimvarDomainLabel(PrimvarDomain d) noexcept {
    switch (d) {
        case PrimvarDomain::Constant: return "Constant";
        case PrimvarDomain::Vertex: return "Vertex";
        case PrimvarDomain::Uniform: return "Uniform";
        case PrimvarDomain::FaceVarying: return "FaceVarying";
        case PrimvarDomain::Varying: return "Varying";
    }
    return "Vertex";
}

const char* PrimvarRoleLabel(PrimvarRole r) noexcept {
    switch (r) {
        case PrimvarRole::Generic: return "Generic";
        case PrimvarRole::Color: return "Color";
        case PrimvarRole::TexCoord: return "TexCoord";
        case PrimvarRole::Normal: return "Normal";
        case PrimvarRole::SkinJointIndices: return "Skin Joints";
        case PrimvarRole::SkinJointWeights: return "Skin Weights";
    }
    return "Generic";
}

std::string JoinMessages(std::string_view summary, const std::vector<std::string>& lines) {
    std::string out(summary);
    for (const std::string& line : lines) {
        if (line.empty()) continue;
        if (!out.empty()) out.push_back('\n');
        out += line;
    }
    return out;
}

Vec3 DensePosition(const IndexedMeshData& mesh, int vertex) noexcept {
    if (vertex < 0 || static_cast<size_t>(vertex) >= mesh.VertexCount())
        return {};
    const size_t o = static_cast<size_t>(vertex) * 3u;
    return {mesh.vertices[o], mesh.vertices[o + 1u], mesh.vertices[o + 2u]};
}

Vec3 LocatorWorldPosition(const TransferSurfaceLocator& locator,
                          const TransferMeshSnapshot& owner,
                          const Mat4& displayWorldTransform,
                          const TransferCorrespondenceMap* deformedMap,
                          bool isSource) noexcept {
    if (!isSource && deformedMap) {
        const auto solved = deformedMap->SolvedTargetPositions();
        const auto& tri = locator.triangleDenseVertices;
        if (tri[0] >= 0 && tri[1] >= 0 && tri[2] >= 0 &&
            static_cast<size_t>(tri[0]) < solved.size() &&
            static_cast<size_t>(tri[1]) < solved.size() &&
            static_cast<size_t>(tri[2]) < solved.size()) {
            const Vec3 p =
                solved[static_cast<size_t>(tri[0])] * locator.barycentric.x +
                solved[static_cast<size_t>(tri[1])] * locator.barycentric.y +
                solved[static_cast<size_t>(tri[2])] * locator.barycentric.z;
            return deformedMap->TargetSolveToWorld().TransformPoint(p);
        }
    }
    (void)owner;
    return displayWorldTransform.TransformPoint(locator.localPosition);
}

std::optional<TransferSurfaceLocator> RaycastSnapshotLocalIndex(
    const TransferMeshSnapshot& snapshot,
    const TriangleSurfaceIndex& index,
    const Mat4& displayWorldTransform,
    const Ray& worldRay) {
    if (!snapshot.IsValid() || !index.IsBuilt())
        return std::nullopt;
    const Mat4 worldToLocal = displayWorldTransform.Inverse();
    const Vec3 localOrigin = worldToLocal.TransformPoint(worldRay.origin);
    const Vec3 localEnd = worldToLocal.TransformPoint(worldRay.origin + worldRay.direction);
    Vec3 localDir = localEnd - localOrigin;
    const float dirLenSq = localDir.LengthSq();
    if (dirLenSq <= 1.0e-18f)
        return std::nullopt;
    localDir /= std::sqrt(dirLenSq);
    const auto hit = index.Raycast(Ray{localOrigin, localDir});
    if (!hit || hit->faceIndex < 0 ||
        static_cast<size_t>(hit->faceIndex) >= snapshot.mesh->FaceCount()) {
        return std::nullopt;
    }
    const auto& tri = hit->triangle;
    const Vec3 a = DensePosition(*snapshot.mesh, tri[0]);
    const Vec3 b = DensePosition(*snapshot.mesh, tri[1]);
    const Vec3 c = DensePosition(*snapshot.mesh, tri[2]);
    const Vec3 normal = SafeNormalize((b - a).Cross(c - a), Vec3{0.0f, 1.0f, 0.0f});
    const FaceId stableFace =
        static_cast<size_t>(hit->faceIndex) < snapshot.mesh->denseFaceIds.size()
            ? snapshot.mesh->denseFaceIds[static_cast<size_t>(hit->faceIndex)]
            : FaceId{static_cast<uint32_t>(hit->faceIndex)};
    return TransferSurfaceLocator{
        snapshot.meshId,
        stableFace,
        tri,
        hit->barycentric,
        a * hit->barycentric.x + b * hit->barycentric.y + c * hit->barycentric.z,
        normal,
        snapshot.topologyRevision,
        snapshot.positionRevision,
    };
}

ToolOptionValue MakeToggleOption(std::string id, std::string label, bool val, std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_TOGGLE;
    o.boolValue = val;
    o.tooltip = std::move(tooltip);
    o.enabled = true;
    o.optionFlags = CLAY_TOOL_OPT_FLAG_NO_PERSIST;
    return o;
}

ToolOptionValue MakeButtonOption(std::string id, std::string label, bool enabled, std::string tooltip) {
    ToolOptionValue o;
    o.id = std::move(id);
    o.label = std::move(label);
    o.kind = CLAY_TOOL_OPT_BUTTON;
    o.enabled = enabled;
    o.tooltip = std::move(tooltip);
    return o;
}

bool ShowSavePngDialog(const HostContext& host,
                       const std::string& defaultPath,
                       std::string& outChosenPath) {
    outChosenPath.clear();
    const char* filters[] = {"*.png"};
    ClayFileDialogRequest req{};
    req.struct_size = sizeof(ClayFileDialogRequest);
    req.mode = static_cast<uint32_t>(CLAY_FILE_DIALOG_SAVE_FILE);
    req.title = "Save Transfer Texture";
    req.filter_description = "PNG Image";
    req.filters = filters;
    req.filter_count = 1u;
    req.default_path = defaultPath.empty() ? "TransferredTexture.png" : defaultPath.c_str();
    if (UiRegistry().ShowFileDialog(host, req, outChosenPath) != CLAY_OK ||
        outChosenPath.empty()) {
        return false;
    }
    std::filesystem::path p(outChosenPath);
    if (p.extension().empty())
        p += ".png";
    outChosenPath = p.string();
    return true;
}

struct TransferToolState {
    enum class SessionState : uint8_t {
        AwaitSourcePoint,
        AwaitTargetPoint,
        ReadyToSolve,
        Solving,
        Solved,
        Failed,
    };

    enum class Endpoint : uint8_t { Source, Target };

    enum class ProductState : uint8_t {
        Unavailable,
        Ready,
        Working,
        Staged,
        Warning,
        Failed,
    };

    struct EndpointHit {
        size_t pairIndex = 0u;
        Endpoint endpoint = Endpoint::Source;
    };

    struct DragState {
        std::optional<size_t> pairIndex;
        Endpoint endpoint = Endpoint::Source;
        TransferSurfaceLocator start;
        Vec2 startScreen{};
        bool newlyPlaced = false;
        bool changed = false;
    };

    struct PrimvarUiEntry {
        std::string name;
        PrimvarDomain domain = PrimvarDomain::Vertex;
        PrimvarRole role = PrimvarRole::Generic;
        bool selected = true;
        std::string unavailableReason;
        std::string rename;
    };

    struct TextureUiEntry {
        bool selected = false;
        TransferTextureChannel channel = TransferTextureChannel::Albedo;
        ProductState state = ProductState::Unavailable;
        std::vector<TransferMaterialTextureUse> sourceTargets;
        std::vector<TransferMaterialTextureUse> targetTargets;
        std::string targetKey;
        std::string createdOutputPath;
        std::string createdAuthoredOutputPath;
        int resolutionIndex = 2;
        int paddingPixels = 8;
        std::string unavailableReason;
        std::string status;
        std::shared_ptr<const TransferTextureStage> staged;
    };

    struct AsyncJobBase {
        std::shared_ptr<std::atomic<bool>> cancel = std::make_shared<std::atomic<bool>>(false);
        std::atomic<bool> done{false};
        std::thread worker;

        virtual ~AsyncJobBase() {
            cancel->store(true, std::memory_order_relaxed);
            if (worker.joinable())
                worker.join();
        }
    };

    struct AsyncSolveJob final : AsyncJobBase {
        uint64_t generation = 0u;
        std::mutex mutex;
        TransferSolveResult result;
    };

    struct AsyncVertexStageJob final : AsyncJobBase {
        uint64_t generation = 0u;
        std::vector<TransferPrimvarSelection> primvarSelections;
        std::mutex mutex;
        TransferStageResult result;
    };

    struct AsyncTextureStageJob final : AsyncJobBase {
        uint64_t generation = 0u;
        size_t textureIndex = 0u;
        TransferTextureDestinationMode destinationMode = TransferTextureDestinationMode::CreateNew;
        std::string outputPath;
        uint64_t destinationFingerprint = 0u;
        std::mutex mutex;
        TransferTextureStageResult result;
    };

    HostContext host{nullptr, nullptr};
    std::shared_ptr<TransferHotState> hotState;
    bool active = false;
    bool closing = false;
    bool editLandmarks = false;
    bool alignmentEnabled = false;
    bool previewDeformation = true;
    bool previewError = false;
    bool transferPositions = false;
    bool transferNormals = false;
    bool transferPrimvars = false;
    TransferPrimvarConflict primvarConflict = TransferPrimvarConflict::Replace;

    std::string definitionId;
    TransferDefinition definition;
    std::string definitionCanonicalJson;
    uint64_t definitionIdentityRevision = 0u;
    bool definitionLandmarksValid = true;
    std::string sourceTopologySignature;
    std::string targetTopologySignature;

    SessionState state = SessionState::AwaitSourcePoint;
    std::string sourceMeshId;
    std::string targetMeshId;
    TransferMeshSnapshot sourceSnapshot;
    TransferMeshSnapshot targetSnapshot;
    TriangleSurfaceIndex sourceSurfaceIndex;
    TriangleSurfaceIndex targetSurfaceIndex;

    std::vector<TransferLandmarkPair> landmarks;
    std::optional<TransferSurfaceLocator> pendingSource;
    std::optional<DragState> drag;
    std::optional<EndpointHit> hoveredEndpoint;
    std::optional<Vec2> lastCursorViewport;
    uint64_t lastCursorViewportId = 0u;
    std::optional<uint64_t> activeLandmarkId;
    std::optional<uint64_t> selectedLandmarkId;
    uint64_t nextLandmarkId = 1u;
    uint64_t solveGeneration = 0u;
    uint64_t stageGeneration = 0u;

    TransferSolverOptions solverOptions;
    std::shared_ptr<const TransferCorrespondenceMap> map;
    std::shared_ptr<const TransferCorrespondenceMap> previewMap;

    std::shared_ptr<AsyncSolveJob> activeSolveJob;
    std::shared_ptr<AsyncVertexStageJob> activeVertexStageJob;
    std::shared_ptr<AsyncTextureStageJob> activeTextureStageJob;
    std::vector<std::shared_ptr<AsyncJobBase>> retiringJobs;

    bool transfersRunning = false;
    size_t nextTransferTexture = 0u;
    bool applying = false;
    bool previewPublishPending = false;
    bool targetPreviewPublished = false;
    bool sourcePreviewPublished = false;

    ProductState positionState = ProductState::Unavailable;
    ProductState primvarState = ProductState::Unavailable;
    std::shared_ptr<const TransferPositionStage> stagedPositions;
    std::shared_ptr<const TransferPrimvarStage> stagedPrimvars;
    std::vector<TransferPrimvarSelection> stagedPrimvarSelections;
    std::vector<PrimvarUiEntry> primvarEntries;
    std::array<TextureUiEntry, 4> textureEntries{};
    std::shared_ptr<const TransferTextureCorrespondenceAtlas> textureCorrespondenceAtlas;
    std::string previewTextureMaterialId;
    std::string positionStatus;
    std::string primvarStatus;
    std::string status;

    ~TransferToolState() {
        CancelSolve();
        CancelStage();
        JoinAllRetiringJobs();
        ClearTransientPresentation();
    }

    void PruneFinishedRetiringJobs() {
        retiringJobs.erase(
            std::remove_if(retiringJobs.begin(), retiringJobs.end(),
                           [](const std::shared_ptr<AsyncJobBase>& job) {
                               return !job || job->done.load(std::memory_order_acquire);
                           }),
            retiringJobs.end());
    }

    void JoinAllRetiringJobs() {
        activeSolveJob.reset();
        activeVertexStageJob.reset();
        activeTextureStageJob.reset();
        retiringJobs.clear();
    }

    void RetireJob(std::shared_ptr<AsyncJobBase> job) {
        if (!job) return;
        job->cancel->store(true, std::memory_order_relaxed);
        if (job->done.load(std::memory_order_acquire)) {
            job.reset();
            return;
        }
        retiringJobs.push_back(std::move(job));
    }

    Mat4 SourceDisplayWorldTransform() const noexcept {
        return alignmentEnabled ? targetSnapshot.worldTransform : sourceSnapshot.worldTransform;
    }

    bool IsStaging() const noexcept {
        return transfersRunning || activeVertexStageJob != nullptr || activeTextureStageJob != nullptr;
    }

    bool CanCancelToolSession() const noexcept {
        return !applying;
    }

    bool CanApplyToolSession() const {
        if (!active || !map || applying || IsStaging() || !InputsStillCurrent())
            return false;
        if ((transferPositions || transferNormals) && !stagedPositions)
            return false;
        if (transferPrimvars && !stagedPrimvars)
            return false;
        bool any = transferPositions || transferNormals || transferPrimvars;
        for (const auto& entry : textureEntries) {
            if (!entry.selected) continue;
            any = true;
            if (!entry.staged) return false;
        }
        return any;
    }

    void SyncHotState() const {
        if (!hotState) return;
        hotState->lastDefinitionId = definitionId;
        hotState->hasSavedSettings = true;
        hotState->alignmentEnabled = alignmentEnabled;
        hotState->previewDeformation = previewDeformation;
        hotState->previewError = previewError;
        hotState->allowUniformScale = solverOptions.allowUniformScale;
        hotState->solveSpace = solverOptions.solveSpace;
        hotState->editLandmarks = editLandmarks;
    }

    bool InputsStillCurrent() const {
        if (!host.RawHost() || sourceMeshId.empty() || targetMeshId.empty())
            return false;
        Scene scene(host);
        if (!scene.Available())
            return false;
        const auto srcRev = scene.GetPrimRevision(nullptr, sourceMeshId.c_str());
        const auto tgtRev = scene.GetPrimRevision(nullptr, targetMeshId.c_str());
        if (!srcRev || !tgtRev) {
            return false;
        }
        if (!srcRev->isMesh || !tgtRev->isMesh || !tgtRev->isEditable)
            return false;
        if (srcRev->identity != sourceSnapshot.instanceSerial ||
            tgtRev->identity != targetSnapshot.instanceSerial ||
            srcRev->meshTopology != sourceSnapshot.topologyRevision.value ||
            srcRev->meshPositions != sourceSnapshot.positionRevision.value ||
            srcRev->meshAttributes != sourceSnapshot.attributeRevision.value ||
            tgtRev->meshTopology != targetSnapshot.topologyRevision.value ||
            tgtRev->meshPositions != targetSnapshot.positionRevision.value ||
            tgtRev->meshAttributes != targetSnapshot.attributeRevision.value) {
            return false;
        }
        const auto srcWorld = scene.GetWorldMatrix(nullptr, sourceMeshId.c_str(), true);
        const auto tgtWorld = scene.GetWorldMatrix(nullptr, targetMeshId.c_str(), true);
        if (!srcWorld || !tgtWorld) {
            return false;
        }
        const Mat4 expectedSourceWorld =
            sourcePreviewPublished ? targetSnapshot.worldTransform : sourceSnapshot.worldTransform;
        if (!SameTransform(*srcWorld, expectedSourceWorld) ||
            !SameTransform(*tgtWorld, targetSnapshot.worldTransform)) {
            return false;
        }
        return true;
    }

    bool DefinitionChangedExternally() const {
        if (!host.RawHost() || definitionId.empty())
            return false;
        Scene scene(host);
        if (!scene.Available())
            return true;
        const auto rev = scene.GetPrimRevision(nullptr, definitionId.c_str());
        if (!rev)
            return true;
        if (rev->identity != definitionIdentityRevision)
            return true;
        try {
            const TransferDefinition live = ReadTransferDefinition(scene, nullptr, definitionId.c_str());
            const std::string liveJson = TransferDefinitionValue(live).Dump();
            return liveJson != definitionCanonicalJson;
        } catch (...) {
            return true;
        }
    }

    bool OpenDefinition(const std::string& id) {
        definitionId = id;
        Scene scene(host);
        MeshEdit meshEdit(host);
        if (!scene.Available() || !meshEdit) {
            status = "Required scene or mesh edit services are unavailable.";
            return false;
        }
        try {
            if (!IsTransferDefinitionPrim(scene, nullptr, id.c_str()))
                throw std::runtime_error("Selected prim is not a Transfer Definition.");
            definition = ReadTransferDefinition(scene, nullptr, id.c_str());
            sourceMeshId = definition.sourceMeshId;
            targetMeshId = definition.targetMeshId;

            std::string err;
            if (const auto editableRes = meshEdit.EnsureMeshEditable(targetMeshId.c_str(), nullptr); !editableRes)
                throw std::runtime_error(editableRes.Message().empty() ? "Target mesh is not editable." : editableRes.Message());

            sourceSnapshot = CaptureMeshSnapshot(scene, meshEdit, nullptr, sourceMeshId, false, &err);
            if (!sourceSnapshot.IsValid())
                throw std::runtime_error(err.empty() ? "Source mesh could not be captured." : err);

            targetSnapshot = CaptureMeshSnapshot(scene, meshEdit, nullptr, targetMeshId, false, &err);
            if (!targetSnapshot.IsValid())
                throw std::runtime_error(err.empty() ? "Target mesh could not be captured." : err);

            sourceTopologySignature = TransferTopologySignature(sourceSnapshot);
            targetTopologySignature = TransferTopologySignature(targetSnapshot);
            sourceSurfaceIndex.Build(sourceSnapshot.mesh->vertices, sourceSnapshot.mesh->faces.ToNested());
            targetSurfaceIndex.Build(targetSnapshot.mesh->vertices, targetSnapshot.mesh->faces.ToNested());

            if (const auto defRev = scene.GetPrimRevision(nullptr, id.c_str()))
                definitionIdentityRevision = defRev->identity;
            else
                definitionIdentityRevision = 0u;
            definitionCanonicalJson = TransferDefinitionValue(definition).Dump();
            return true;
        } catch (const std::exception& ex) {
            status = ex.what();
            return false;
        }
    }

    bool CaptureSelection(const ToolHost& toolHost) {
        Scene scene(host);
        Selection selection(host);
        MeshEdit meshEdit(host);
        if (!scene.Available() || !selection || !meshEdit) {
            status = "Required scene or selection services are unavailable.";
            return false;
        }
        if (selection.Mode(nullptr) != CLAY_SELECT_OBJECT) {
            status = "Transfer requires Object selection mode.";
            return false;
        }
        const std::vector<std::string> selected = selection.SelectedObjects(nullptr);
        const std::string activeId = selection.ActiveObject(nullptr);

        if (!activeId.empty() &&
            std::find(selected.begin(), selected.end(), activeId) != selected.end() &&
            IsTransferDefinitionPrim(scene, nullptr, activeId.c_str())) {
            return OpenDefinition(activeId);
        }
        for (const std::string& id : selected) {
            if (IsTransferDefinitionPrim(scene, nullptr, id.c_str()))
                return OpenDefinition(id);
        }

        if (selected.size() != 2u || activeId.empty() ||
            std::find(selected.begin(), selected.end(), activeId) == selected.end()) {
            status = "Select a Transfer Definition or two meshes; the active mesh becomes To.";
            return false;
        }
        const std::string targetId = activeId;
        std::string sourceId;
        for (const std::string& id : selected) {
            if (id != targetId) {
                sourceId = id;
                break;
            }
        }
        if (sourceId.empty() || sourceId == targetId) {
            status = "Transfer requires two distinct polygon meshes.";
            return false;
        }
        const auto srcRev = scene.GetPrimRevision(nullptr, sourceId.c_str());
        const auto tgtRev = scene.GetPrimRevision(nullptr, targetId.c_str());
        if (!srcRev || !srcRev->isMesh || !tgtRev || !tgtRev->isMesh) {
            status = "Both selected objects must be loaded polygon meshes.";
            return false;
        }
        const auto editableRes = meshEdit.EnsureMeshEditable(targetId.c_str(), nullptr);
        if (!tgtRev->isEditable || !editableRes) {
            status = editableRes.Message().empty()
                ? "The active Target mesh is not currently editable."
                : editableRes.Message();
            return false;
        }

        TransferDefinition def;
        def.sourceMeshId = sourceId;
        def.targetMeshId = targetId;

        const std::string parent = PrimPathParent(targetId);
        const std::string prefix = (parent.empty() || parent == "/") ? "" : parent;
        std::string candidate = prefix + "/TransferDefinition";
        for (int suffix = 2; scene.FindPrim(nullptr, candidate.c_str()).Ok(); ++suffix) {
            candidate = prefix + "/TransferDefinition_" + std::to_string(suffix);
        }

        const Json args = Json::Object({
            {"definitionId", candidate},
            {"definition", TransferDefinitionValue(def)},
        });
        std::string cmdErr;
        if (!toolHost.ExecuteCommandJson("mesh.createTransferDefinition",
                                         args.Dump().c_str(),
                                         nullptr, &cmdErr)) {
            status = cmdErr.empty() ? "Failed to create Transfer Definition." : cmdErr;
            return false;
        }
        return OpenDefinition(candidate);
    }

    void RefreshPrimvarEntries() {
        primvarEntries.clear();
        if (!sourceSnapshot.mesh)
            return;
        primvarEntries.reserve(sourceSnapshot.mesh->primvars.size());
        for (const IndexedPrimvar& pv : sourceSnapshot.mesh->primvars) {
            if (pv.descriptor.domain != PrimvarDomain::Vertex)
                continue;
            if (pv.descriptor.role == PrimvarRole::SkinJointIndices ||
                pv.descriptor.role == PrimvarRole::SkinJointWeights ||
                pv.descriptor.transferPolicy == PrimvarTransferPolicy::SkinWeights) {
                continue;
            }
            PrimvarUiEntry entry;
            entry.name = pv.descriptor.name;
            entry.domain = pv.descriptor.domain;
            entry.role = pv.descriptor.role;
            entry.selected = IsGenericTransferablePrimvar(pv.descriptor, &entry.unavailableReason);
            entry.rename = entry.name + "_transferred";
            primvarEntries.push_back(std::move(entry));
        }
    }

    void RefreshTextureEntries() {
        TexturingClient texturing(host);
        const std::vector<TransferMaterialTextureUse> allSourceUses =
            texturing.Available()
                ? CollectMaterialTextureUsesForMesh(texturing, nullptr, sourceMeshId.c_str())
                : std::vector<TransferMaterialTextureUse>{};
        const std::vector<TransferMaterialTextureUse> allTargetUses =
            texturing.Available()
                ? CollectMaterialTextureUsesForMesh(texturing, nullptr, targetMeshId.c_str())
                : std::vector<TransferMaterialTextureUse>{};

        for (TextureUiEntry& entry : textureEntries) {
            const std::string slot = MaterialInputNameForTransferChannel(entry.channel);
            entry.sourceTargets.clear();
            entry.targetTargets.clear();

            for (const auto& use : allSourceUses) {
                if (use.input != slot)
                    continue;
                if (entry.channel == TransferTextureChannel::Normal || use.hasExistingTexture)
                    entry.sourceTargets.push_back(use);
            }
            for (const auto& use : allTargetUses) {
                if (use.input == slot)
                    entry.targetTargets.push_back(use);
            }

            if (!FindTargetByKey(entry.targetTargets, entry.targetKey)) {
                entry.targetKey = entry.targetTargets.empty()
                    ? std::string{}
                    : entry.targetTargets.front().key;
            }
            entry.createdOutputPath.clear();
            entry.createdAuthoredOutputPath.clear();
            entry.unavailableReason.clear();

            const bool sourceUvRequired =
                entry.channel != TransferTextureChannel::Normal ||
                std::any_of(entry.sourceTargets.begin(), entry.sourceTargets.end(),
                            [](const TransferMaterialTextureUse& u) {
                                return u.hasExistingTexture &&
                                       (!u.authoredPath.empty() || !u.resolvedPath.empty());
                            });

            if (!sourceSnapshot.mesh || (sourceUvRequired && !HasUvSet(*sourceSnapshot.mesh, 0))) {
                entry.unavailableReason = "Source mesh has no UV set 0.";
            } else if (!targetSnapshot.mesh || !HasUvSet(*targetSnapshot.mesh, 0)) {
                entry.unavailableReason = "Target mesh has no UV set 0.";
            } else if (entry.sourceTargets.empty()) {
                entry.unavailableReason =
                    std::string("Source has no ") + TransferTextureChannelName(entry.channel) + " texture.";
            } else if (std::any_of(entry.sourceTargets.begin(), entry.sourceTargets.end(),
                                   [&](const TransferMaterialTextureUse& candidate) {
                                       return std::count_if(entry.sourceTargets.begin(),
                                                            entry.sourceTargets.end(),
                                                            [&](const TransferMaterialTextureUse& other) {
                                                                return other.materialId == candidate.materialId;
                                                            }) > 1;
                                   })) {
                entry.unavailableReason =
                    std::string("A source material has multiple ") +
                    TransferTextureChannelName(entry.channel) +
                    " texture inputs. Keep one active input before transfer.";
            } else if (entry.targetTargets.empty()) {
                entry.unavailableReason =
                    std::string("Target has no material for ") +
                    TransferTextureChannelName(entry.channel) + ".";
            }

            entry.staged.reset();
            entry.status.clear();
            entry.state = (entry.unavailableReason.empty() && map)
                ? ProductState::Ready
                : ProductState::Unavailable;
        }
    }

    void LoadDefinitionConfiguration() {
        solverOptions = definition.options;
        alignmentEnabled = definition.alignMeshes;
        previewDeformation = definition.previewDeformation;
        previewError = definition.previewError;
        transferPositions = definition.transferPositions;
        transferNormals = definition.transferNormals;
        transferPrimvars = definition.transferPrimvars;
        primvarConflict = definition.primvarConflict;

        std::string lmErr;
        definitionLandmarksValid = ResolveDefinitionLandmarks(
            definition, sourceSnapshot, targetSnapshot, landmarks, lmErr);
        if (!definitionLandmarksValid) {
            landmarks.clear();
            status = lmErr;
            state = SessionState::Failed;
        } else {
            state = landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve;
        }
        nextLandmarkId = 1u;
        for (const auto& lm : definition.landmarks)
            nextLandmarkId = std::max(nextLandmarkId, lm.id + 1u);

        for (auto& entry : primvarEntries) {
            entry.selected = false;
            for (const auto& saved : definition.primvars) {
                if (saved.sourceName == entry.name && saved.sourceDomain == entry.domain) {
                    entry.selected = true;
                    entry.rename = saved.targetName;
                    break;
                }
            }
        }
        for (size_t i = 0; i < textureEntries.size(); ++i) {
            auto& entry = textureEntries[i];
            const auto& saved = definition.textures[i];
            if (!saved.targetKey.empty())
                entry.targetKey = saved.targetKey;
            entry.createdOutputPath = saved.outputPath;
            entry.createdAuthoredOutputPath = saved.authoredOutputPath;
            entry.resolutionIndex = std::clamp(saved.resolutionIndex, 0,
                                               static_cast<int>(kTextureResolutions.size()) - 1);
            entry.paddingPixels = std::clamp(saved.paddingPixels, 0, 256);
            entry.selected = saved.selected;
        }
    }

    std::vector<TransferPrimvarSelection> SelectedPrimvarTransfers() const {
        std::vector<TransferPrimvarSelection> selections;
        for (const auto& entry : primvarEntries) {
            if (!entry.selected || !entry.unavailableReason.empty())
                continue;
            TransferPrimvarSelection sel;
            sel.sourceName = entry.name;
            sel.sourceDomain = entry.domain;
            sel.conflict = primvarConflict;
            if (primvarConflict == definition.primvarConflict) {
                const auto saved = std::find_if(
                    definition.primvars.begin(), definition.primvars.end(),
                    [&](const TransferPrimvarSelection& p) {
                        return p.sourceName == entry.name && p.sourceDomain == entry.domain;
                    });
                if (saved != definition.primvars.end())
                    sel.conflict = saved->conflict;
            }
            sel.targetName = (sel.conflict == TransferPrimvarConflict::Rename)
                ? entry.rename
                : entry.name;
            selections.push_back(std::move(sel));
        }
        return selections;
    }

    bool PersistDefinition(const ToolHost& toolHost) {
        if (definitionId.empty() || applying)
            return false;
        if (DefinitionChangedExternally()) {
            status = "Transfer definition changed outside this edit. Reloading its authored values.";
            OnHistoryChanged(toolHost);
            return false;
        }
        TransferDefinition next = definition;
        next.sourceMeshId = sourceMeshId;
        next.targetMeshId = targetMeshId;
        next.options = solverOptions;
        next.alignMeshes = alignmentEnabled;
        next.previewDeformation = previewDeformation;
        next.previewError = previewError;
        next.transferPositions = transferPositions;
        next.transferNormals = transferNormals;
        next.transferPrimvars = transferPrimvars;
        next.primvarConflict = primvarConflict;
        if (definitionLandmarksValid) {
            next.sourceTopology = sourceTopologySignature;
            next.targetTopology = targetTopologySignature;
            next.landmarks = CaptureDefinitionLandmarks(sourceSnapshot, targetSnapshot, landmarks);
        }
        next.primvars = SelectedPrimvarTransfers();
        for (size_t i = 0; i < textureEntries.size(); ++i) {
            const auto& e = textureEntries[i];
            next.textures[i] = {
                e.targetKey,
                e.createdOutputPath,
                e.createdAuthoredOutputPath,
                e.resolutionIndex,
                e.paddingPixels,
                e.selected,
            };
        }

        const Json value = TransferDefinitionValue(next);
        const std::string nextJson = value.Dump();
        if (nextJson == definitionCanonicalJson) {
            SyncHotState();
            return true;
        }

        const Json expected = TransferDefinitionValue(definition);
        const Json args = Json::Object({
            {"definitionId", definitionId},
            {"definition", value},
            {"expectedDefinition", expected},
        });
        std::string err;
        if (!toolHost.ExecuteCommandJson("mesh.setTransferDefinition",
                                         args.Dump().c_str(),
                                         nullptr, &err)) {
            status = err.empty() ? "Failed to persist Transfer Definition." : err;
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            OnHistoryChanged(toolHost);
            return false;
        }
        definition = std::move(next);
        definitionCanonicalJson = nextJson;
        Scene scene(host);
        if (scene.Available()) {
            if (const auto defRev = scene.GetPrimRevision(nullptr, definitionId.c_str()))
                definitionIdentityRevision = defRev->identity;
        }
        SyncHotState();
        return true;
    }

    bool PublishTransientPresentation(bool solvedTarget) {
        if (!host.RawHost())
            return false;

        // 1) Optional visual alignment preview on Source when alignMeshes is enabled
        //    (uses Core's ToolPreview pose layer — never mutates authored USD local transform
        //    and avoids publishing duplicate geometry render sources).
        if (alignmentEnabled && sourceSnapshot.IsValid() && targetSnapshot.IsValid()) {
            if (ViewportDomainRegistry::SetTransientPrimTransform(
                    host, sourceMeshId.c_str(), targetSnapshot.worldTransform)) {
                sourcePreviewPublished = true;
            }
        } else if (sourcePreviewPublished && !sourceMeshId.empty()) {
            (void)ViewportDomainRegistry::ClearTransientPrimTransform(host, sourceMeshId.c_str());
            sourcePreviewPublished = false;
        }

        // 2) Target geometry / error heatmap / GPU texture preview.
        const bool showDeform = solvedTarget && previewDeformation && previewMap != nullptr;
        const bool showError = solvedTarget && previewError && previewMap != nullptr;

        std::vector<MeshPreviewTextureChannel> previewTextures;
        for (const auto& entry : textureEntries) {
            if (!entry.staged || !entry.staged->image.IsValid())
                continue;
            MeshPreviewTextureChannel ch;
            ch.channelName = TransferTextureChannelName(entry.channel);
            ch.expectedTargetKey = entry.staged->expectedTargetKey;
            ch.targetUvSetIndex = entry.staged->targetUvSetIndex;
            ch.isSrgb = (entry.channel == TransferTextureChannel::Albedo);
            ch.width = static_cast<uint32_t>(entry.staged->image.width);
            ch.height = static_cast<uint32_t>(entry.staged->image.height);
            ch.rgba8Pixels = entry.staged->image.rgba8;
            previewTextures.push_back(std::move(ch));
        }

        auto canonicalTargetPositions = [&]() -> std::vector<Vec3> {
            std::vector<Vec3> out;
            if (!targetSnapshot.IsValid())
                return out;
            const size_t n = targetSnapshot.VertexCount();
            out.resize(n);
            for (size_t i = 0; i < n; ++i)
                out[i] = DensePosition(*targetSnapshot.mesh, static_cast<int>(i));
            return out;
        };

        if (!showDeform && !showError && previewTextures.empty()) {
            if (targetPreviewPublished && !targetMeshId.empty()) {
                // Restore canonical undeformed target positions before clearing the
                // transient render source so procedural meshes do not retain stale
                // solved deformation in their evaluated renderable DynamicMesh.
                if (targetSnapshot.IsValid()) {
                    MeshRenderPreviewDesc restoreDesc;
                    restoreDesc.primPath = targetMeshId;
                    restoreDesc.previewOwnerId = kTransferPreviewOwnerId;
                    restoreDesc.positions = canonicalTargetPositions();
                    std::string restoreErr;
                    (void)ViewportDomainRegistry::PublishMeshRenderPreview(
                        host, restoreDesc, &restoreErr);
                }
                (void)ViewportDomainRegistry::ClearMeshRenderPreview(
                    host, targetMeshId.c_str(), kTransferPreviewOwnerId);
                targetPreviewPublished = false;
            }
            previewPublishPending = false;
            return true;
        }

        if (!targetSnapshot.IsValid())
            return false;

        std::vector<Vec3> positionsBuf;
        if (showDeform) {
            const auto solved = previewMap->SolvedTargetPositions();
            if (solved.size() != targetSnapshot.VertexCount())
                return false;
            const Mat4 solveToTargetLocal =
                targetSnapshot.worldTransform.Inverse() * previewMap->TargetSolveToWorld();
            positionsBuf.resize(solved.size());
            for (size_t i = 0; i < solved.size(); ++i)
                positionsBuf[i] = solveToTargetLocal.TransformPoint(solved[i]);
        } else if (showError || targetPreviewPublished) {
            // Explicitly pass canonical target positions so toggling Deformation OFF
            // while Error Heatmap or texture preview stays ON restores undeformed
            // vertices immediately.
            positionsBuf = canonicalTargetPositions();
        }

        std::vector<Vec4> errorColorsBuf;
        if (showError) {
            const auto flat = previewMap->ErrorColors();
            const size_t n = flat.size() / 4u;
            errorColorsBuf.resize(n);
            for (size_t i = 0; i < n; ++i) {
                errorColorsBuf[i] = Vec4{
                    flat[i * 4u + 0u],
                    flat[i * 4u + 1u],
                    flat[i * 4u + 2u],
                    flat[i * 4u + 3u],
                };
            }
        }

        MeshRenderPreviewDesc tgtDesc;
        tgtDesc.primPath = targetMeshId;
        tgtDesc.previewOwnerId = kTransferPreviewOwnerId;
        tgtDesc.positions = std::move(positionsBuf);
        tgtDesc.vertexColors = std::move(errorColorsBuf);
        tgtDesc.materialPrimPath = previewTextureMaterialId;
        tgtDesc.previewTextures = std::move(previewTextures);

        std::string err;
        ClayStatus st = ViewportDomainRegistry::PublishMeshRenderPreview(host, tgtDesc, &err);
        if (st == CLAY_ERR_BUSY) {
            previewPublishPending = true;
            return true;
        }
        // In headless environments without Vulkan GPU resources, retry without GPU texture
        // overrides so geometry and error previews still publish cleanly.
        if (st == CLAY_ERR_UNSUPPORTED && !tgtDesc.previewTextures.empty()) {
            tgtDesc.previewTextures.clear();
            tgtDesc.materialPrimPath.clear();
            if (tgtDesc.positions.empty() && tgtDesc.vertexColors.empty()) {
                previewPublishPending = false;
                return true;
            }
            st = ViewportDomainRegistry::PublishMeshRenderPreview(host, tgtDesc, &err);
            if (st == CLAY_ERR_BUSY) {
                previewPublishPending = true;
                return true;
            }
        }
        if (st != CLAY_OK) {
            return false;
        }
        previewPublishPending = false;
        targetPreviewPublished = true;
        return true;
    }

    void ClearTransientPresentation(bool restoreTargetGeometry = false) {
        previewPublishPending = false;
        if (!host.RawHost()) {
            sourcePreviewPublished = false;
            targetPreviewPublished = false;
            return;
        }
        (void)ViewportDomainRegistry::ClearTransientPrimTransform(
            host, sourceMeshId.empty() ? nullptr : sourceMeshId.c_str());
        if (!sourceMeshId.empty()) {
            (void)ViewportDomainRegistry::ClearMeshRenderPreview(
                host, sourceMeshId.c_str(), kTransferPreviewOwnerId);
        }
        if (!targetMeshId.empty()) {
            if (restoreTargetGeometry && targetPreviewPublished && targetSnapshot.IsValid()) {
                MeshRenderPreviewDesc restoreDesc;
                restoreDesc.primPath = targetMeshId;
                restoreDesc.previewOwnerId = kTransferPreviewOwnerId;
                const size_t n = targetSnapshot.VertexCount();
                restoreDesc.positions.resize(n);
                for (size_t i = 0; i < n; ++i)
                    restoreDesc.positions[i] = DensePosition(*targetSnapshot.mesh, static_cast<int>(i));
                std::string restoreErr;
                (void)ViewportDomainRegistry::PublishMeshRenderPreview(
                    host, restoreDesc, &restoreErr);
            }
            (void)ViewportDomainRegistry::ClearMeshRenderPreview(
                host, targetMeshId.c_str(), kTransferPreviewOwnerId);
        }
        sourcePreviewPublished = false;
        targetPreviewPublished = false;
    }

    void ClearStagedProducts() {
        textureCorrespondenceAtlas.reset();
        stagedPositions.reset();
        stagedPrimvars.reset();
        stagedPrimvarSelections.clear();
        previewTextureMaterialId.clear();
        positionStatus.clear();
        primvarStatus.clear();
        positionState = map ? ProductState::Ready : ProductState::Unavailable;
        primvarState = (map && std::any_of(primvarEntries.begin(), primvarEntries.end(),
                                           [](const PrimvarUiEntry& e) {
                                               return e.unavailableReason.empty();
                                           }))
            ? ProductState::Ready
            : ProductState::Unavailable;
        for (auto& entry : textureEntries) {
            entry.staged.reset();
            entry.status.clear();
            entry.state = (map && entry.unavailableReason.empty())
                ? ProductState::Ready
                : ProductState::Unavailable;
        }
    }

    void CancelSolve() {
        ++solveGeneration;
        if (activeSolveJob) {
            RetireJob(std::move(activeSolveJob));
        }
        if (state == SessionState::Solving) {
            state = pendingSource
                ? SessionState::AwaitTargetPoint
                : (landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve);
        }
    }

    void CancelStage() {
        ++stageGeneration;
        transfersRunning = false;
        if (activeVertexStageJob)
            RetireJob(std::move(activeVertexStageJob));
        if (activeTextureStageJob) {
            const size_t idx = activeTextureStageJob->textureIndex;
            RetireJob(std::move(activeTextureStageJob));
            if (idx < textureEntries.size()) {
                auto& entry = textureEntries[idx];
                entry.state = entry.staged
                    ? ProductState::Staged
                    : (map && entry.unavailableReason.empty()
                           ? ProductState::Ready
                           : ProductState::Unavailable);
            }
        }
        if (positionState == ProductState::Working) {
            positionState = stagedPositions
                ? ProductState::Staged
                : (map ? ProductState::Ready : ProductState::Unavailable);
        }
        if (primvarState == ProductState::Working) {
            primvarState = stagedPrimvars
                ? ProductState::Staged
                : (map ? ProductState::Ready : ProductState::Unavailable);
        }
    }

    void InvalidateSolve() {
        CancelSolve();
        CancelStage();
        ClearStagedProducts();
        map.reset();
        (void)PublishTransientPresentation(previewMap != nullptr);
    }

    void ClearSolveAlignment(const ToolHost& toolHost) {
        if (!previewMap && state != SessionState::Solving)
            return;
        CancelSolve();
        CancelStage();
        ClearStagedProducts();
        map.reset();
        previewMap.reset();
        (void)PublishTransientPresentation(false);
        state = pendingSource
            ? SessionState::AwaitTargetPoint
            : (landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve);
        status = "Solve alignment cleared. Landmarks were preserved.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    void StartSolve(const ToolHost& toolHost) {
        if (!active || !definitionLandmarksValid || landmarks.empty() ||
            state == SessionState::Solving || applying || !InputsStillCurrent()) {
            return;
        }
        if (editLandmarks) {
            editLandmarks = false;
            SyncHotState();
        }
        CancelSolve();
        CancelStage();
        ClearStagedProducts();
        map.reset();
        (void)PublishTransientPresentation(previewMap != nullptr);

        state = SessionState::Solving;
        status = "Solving Transfer correspondence...";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);

        auto job = std::make_shared<AsyncSolveJob>();
        job->generation = ++solveGeneration;

        TransferSolveRequest req;
        req.source = sourceSnapshot;
        req.target = targetSnapshot;
        req.landmarks = landmarks;
        req.options = solverOptions;
        auto cancelFlag = job->cancel;
        req.isCancelled = [cancelFlag]() { return cancelFlag->load(std::memory_order_relaxed); };

        activeSolveJob = job;
        job->worker = std::thread([job, req = std::move(req)]() mutable {
            TransferSolveResult res = SolveTransferCorrespondence(req);
            {
                std::lock_guard<std::mutex> lock(job->mutex);
                job->result = std::move(res);
            }
            job->done.store(true, std::memory_order_release);
        });
    }

    void CompleteSolveJob(const ToolHost& toolHost) {
        if (!activeSolveJob || !activeSolveJob->done.load(std::memory_order_acquire))
            return;
        auto job = std::move(activeSolveJob);
        if (job->worker.joinable())
            job->worker.join();
        if (job->generation != solveGeneration || !active || !InputsStillCurrent())
            return;

        TransferSolveResult res;
        {
            std::lock_guard<std::mutex> lock(job->mutex);
            res = std::move(job->result);
        }
        if (!res.Succeeded()) {
            state = res.cancelled ? SessionState::ReadyToSolve : SessionState::Failed;
            status = res.cancelled
                ? "Transfer solve canceled."
                : (res.error.empty() ? "Transfer solve failed." : res.error);
            toolHost.SetStatus(status.c_str(),
                               res.cancelled ? CLAY_SEVERITY_INFO : CLAY_SEVERITY_WARNING);
            return;
        }
        map = std::move(res.map);
        previewMap = map;
        positionState = ProductState::Ready;
        primvarState = std::any_of(primvarEntries.begin(), primvarEntries.end(),
                                   [](const PrimvarUiEntry& e) {
                                       return e.unavailableReason.empty();
                                   })
            ? ProductState::Ready
            : ProductState::Unavailable;
        for (auto& entry : textureEntries) {
            if (entry.unavailableReason.empty())
                entry.state = ProductState::Ready;
        }
        if (!PublishTransientPresentation(true)) {
            map.reset();
            previewMap.reset();
            state = SessionState::Failed;
            status = "Transfer solve succeeded, but the target preview could not be published.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        state = SessionState::Solved;
        status = std::string("Transfer alignment solved: ") +
                 QualityClassLabel(map->Diagnostics().classification) + ".";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_SUCCESS);
    }

    void StartTransfers(const ToolHost& toolHost) {
        if (!active || !map || IsStaging() || applying || !InputsStillCurrent())
            return;
        const bool anyTexture = std::any_of(textureEntries.begin(), textureEntries.end(),
                                            [](const TextureUiEntry& e) { return e.selected; });
        if (!transferPositions && !transferNormals && !transferPrimvars && !anyTexture)
            return;
        if (transferPrimvars && SelectedPrimvarTransfers().empty()) {
            status = "Select at least one vertex primvar.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        for (const auto& entry : textureEntries) {
            if (entry.selected && !entry.unavailableReason.empty()) {
                status = entry.unavailableReason;
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
                return;
            }
        }
        ClearStagedProducts();
        (void)PublishTransientPresentation(previewMap != nullptr);
        transfersRunning = true;
        nextTransferTexture = 0u;
        if (transferPositions || transferNormals || transferPrimvars)
            StartVertexStage(toolHost);
        else
            ContinueTransfers(toolHost);
    }

    void ContinueTransfers(const ToolHost& toolHost) {
        if (!transfersRunning || activeVertexStageJob || activeTextureStageJob)
            return;
        while (nextTransferTexture < textureEntries.size()) {
            const size_t idx = nextTransferTexture++;
            if (!textureEntries[idx].selected)
                continue;
            StartTextureStage(idx, toolHost);
            if (!activeTextureStageJob)
                transfersRunning = false;
            return;
        }
        transfersRunning = false;
        status = "Selected transfers staged. Apply to commit.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_SUCCESS);
    }

    void StartVertexStage(const ToolHost& toolHost) {
        const bool wantPositions = transferPositions;
        const bool wantNormals = transferNormals;
        auto primvars = transferPrimvars
            ? SelectedPrimvarTransfers()
            : std::vector<TransferPrimvarSelection>{};

        auto job = std::make_shared<AsyncVertexStageJob>();
        job->generation = ++stageGeneration;
        job->primvarSelections = primvars;

        if (wantPositions || wantNormals)
            positionState = ProductState::Working;
        if (!primvars.empty())
            primvarState = ProductState::Working;
        status = "Staging selected vertex transfers...";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);

        const auto mapCopy = map;
        auto cancelFlag = job->cancel;
        activeVertexStageJob = job;
        job->worker = std::thread([job, mapCopy, wantPositions, wantNormals,
                                   primvars = std::move(primvars), cancelFlag]() {
            TransferStageResult res = StageTransferProducts(
                *mapCopy, wantPositions, wantNormals, primvars,
                [cancelFlag]() { return cancelFlag->load(std::memory_order_relaxed); });
            {
                std::lock_guard<std::mutex> lock(job->mutex);
                job->result = std::move(res);
            }
            job->done.store(true, std::memory_order_release);
        });
    }

    void CompleteVertexStageJob(const ToolHost& toolHost) {
        if (!activeVertexStageJob || !activeVertexStageJob->done.load(std::memory_order_acquire))
            return;
        auto job = std::move(activeVertexStageJob);
        if (job->worker.joinable())
            job->worker.join();
        if (job->generation != stageGeneration || !active || !map || !InputsStillCurrent())
            return;

        TransferStageResult res;
        {
            std::lock_guard<std::mutex> lock(job->mutex);
            res = std::move(job->result);
        }
        if (!res.Succeeded()) {
            const std::string msg = res.cancelled
                ? "Transfer staging canceled."
                : (res.error.empty() ? "Transfer staging failed." : res.error);
            transfersRunning = false;
            if (transferPositions || transferNormals) {
                positionState = res.cancelled
                    ? (stagedPositions ? ProductState::Staged : ProductState::Ready)
                    : ProductState::Failed;
                positionStatus = msg;
            }
            if (!job->primvarSelections.empty()) {
                primvarState = res.cancelled
                    ? (stagedPrimvars ? ProductState::Staged : ProductState::Ready)
                    : ProductState::Failed;
                primvarStatus = msg;
            }
            status = msg;
            toolHost.SetStatus(status.c_str(),
                               res.cancelled ? CLAY_SEVERITY_INFO : CLAY_SEVERITY_WARNING);
            return;
        }

        if (res.positions) {
            stagedPositions = std::make_shared<const TransferPositionStage>(std::move(*res.positions));
            positionState = stagedPositions->warnings.empty()
                ? ProductState::Staged
                : ProductState::Warning;
            positionStatus = std::to_string(stagedPositions->transferredVertexCount) + " / " +
                             std::to_string(stagedPositions->targetVertexCount) + " vertices";
        }
        if (res.primvars) {
            stagedPrimvars = std::make_shared<const TransferPrimvarStage>(std::move(*res.primvars));
            stagedPrimvarSelections = std::move(job->primvarSelections);
            primvarState = stagedPrimvars->warnings.empty()
                ? ProductState::Staged
                : ProductState::Warning;
            primvarStatus = std::to_string(stagedPrimvars->products.size()) + " products, " +
                            std::to_string(stagedPrimvars->transferredSlotCount) + " slots";
        }
        (void)PublishTransientPresentation(true);
        status = "Vertex transfers staged for Apply.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
        ContinueTransfers(toolHost);
    }

    void StartTextureStage(size_t textureIndex, const ToolHost& toolHost) {
        if (!active || !map || textureIndex >= textureEntries.size() ||
            activeVertexStageJob || activeTextureStageJob || applying || !InputsStillCurrent()) {
            return;
        }
        TextureUiEntry& entry = textureEntries[textureIndex];
        const TransferMaterialTextureUse* target = FindTargetByKey(entry.targetTargets, entry.targetKey);
        if (!entry.unavailableReason.empty() || !target) {
            entry.state = ProductState::Failed;
            entry.status = entry.unavailableReason.empty()
                ? "Choose a target material slot."
                : entry.unavailableReason;
            status = entry.status;
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        TransferTextureSelection selection;
        selection.channel = entry.channel;
        selection.sourceUvSetIndex = 0;
        selection.targetUvSetIndex = target->uvSetIndex >= 0 ? target->uvSetIndex : 0;
        selection.width = kTextureResolutions[static_cast<size_t>(
            std::clamp(entry.resolutionIndex, 0, static_cast<int>(kTextureResolutions.size()) - 1))];
        selection.height = selection.width;
        selection.paddingPixels = std::clamp(entry.paddingPixels, 0, 256);
        selection.targetMaterialId = target->materialId;
        selection.expectedTargetAuthoredPath = target->authoredPath;
        selection.expectedTargetKey = target->hasExistingTexture ? target->key : std::string{};
        selection.expectedTargetNormalScale = target->normalScale;
        selection.fallbackResolvedPath = target->resolvedPath;

        uint64_t destinationFingerprint = 0u;
        if (CanUpdateTargetTexture(*target, entry.sourceTargets)) {
            selection.destinationMode = TransferTextureDestinationMode::UpdateExisting;
            selection.outputPath = target->resolvedPath;
            selection.authoredOutputPath = target->authoredPath;
            destinationFingerprint = TextureFileFingerprint(selection.outputPath);
            if (destinationFingerprint == 0u) {
                entry.state = ProductState::Failed;
                entry.status = "The target texture is unavailable for update.";
                status = entry.status;
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
                return;
            }
        } else {
            if (entry.createdOutputPath.empty()) {
                entry.state = ProductState::Failed;
                entry.status = "Choose an output PNG path for " +
                               std::string(TransferTextureChannelName(entry.channel)) + " before staging.";
                status = entry.status;
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
                return;
            }
            std::error_code ec;
            if (std::filesystem::exists(entry.createdOutputPath, ec) || ec) {
                entry.state = ProductState::Failed;
                entry.status = ec
                    ? "The new target texture path could not be inspected."
                    : "The new target texture path already exists. Choose a new filename.";
                status = entry.status;
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
                return;
            }
            selection.destinationMode = TransferTextureDestinationMode::CreateNew;
            selection.outputPath = entry.createdOutputPath;
            selection.authoredOutputPath = entry.createdAuthoredOutputPath.empty()
                ? entry.createdOutputPath
                : entry.createdAuthoredOutputPath;
        }

        for (const auto& src : entry.sourceTargets) {
            selection.sources.push_back({
                src.materialId,
                src.authoredPath,
                src.resolvedPath,
                src.component,
                src.normalScale,
                src.key,
            });
        }

        // Decode source and fallback images on the main thread via clay.texturing so the
        // background worker thread never touches host/USD APIs.
        TexturingClient texturing(host);
        std::vector<TransferTextureImageData> sourceImages;
        sourceImages.reserve(entry.sourceTargets.size());
        for (const auto& src : entry.sourceTargets) {
            const std::string& decodePath = !src.resolvedPath.empty() ? src.resolvedPath : src.authoredPath;
            if (decodePath.empty()) {
                sourceImages.emplace_back();
            } else {
                sourceImages.push_back(DecodeTextureTransferImage(texturing, nullptr, decodePath));
            }
        }
        TransferTextureImageData fallback;
        if (!selection.fallbackResolvedPath.empty()) {
            fallback = DecodeTextureTransferImage(texturing, nullptr, selection.fallbackResolvedPath);
        }
        if (selection.destinationMode == TransferTextureDestinationMode::UpdateExisting &&
            fallback.IsValid()) {
            selection.width = fallback.width;
            selection.height = fallback.height;
        }

        const std::optional<TransferMaterialTextureUse> targetUseOpt =
            target->hasExistingTexture ? std::optional<TransferMaterialTextureUse>(*target) : std::nullopt;
        TransferTextureRequest req = BuildTextureTransferRequest(
            selection, std::move(sourceImages), std::move(fallback),
            entry.sourceTargets, targetUseOpt);

        auto job = std::make_shared<AsyncTextureStageJob>();
        job->generation = ++stageGeneration;
        job->textureIndex = textureIndex;
        job->destinationMode = selection.destinationMode;
        job->outputPath = selection.outputPath;
        job->destinationFingerprint = destinationFingerprint;

        entry.state = ProductState::Working;
        entry.status = "Rasterizing target UV texture...";
        status = entry.status;
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);

        const auto mapCopy = map;
        const auto atlasCopy = textureCorrespondenceAtlas;
        auto cancelFlag = job->cancel;
        activeTextureStageJob = job;
        job->worker = std::thread([job, mapCopy, req = std::move(req), atlasCopy, cancelFlag]() {
            TransferTextureStageResult res = StageTextureTransfer(
                *mapCopy, req,
                [cancelFlag]() { return cancelFlag->load(std::memory_order_relaxed); },
                {}, atlasCopy);
            if (res.Succeeded()) {
                if (job->destinationMode == TransferTextureDestinationMode::UpdateExisting &&
                    TextureFileFingerprint(job->outputPath) != job->destinationFingerprint) {
                    res.error = "The target texture changed while transfer was staging.";
                } else {
                    res.stage.destinationFingerprint = job->destinationFingerprint;
                }
            }
            {
                std::lock_guard<std::mutex> lock(job->mutex);
                job->result = std::move(res);
            }
            job->done.store(true, std::memory_order_release);
        });
    }

    void CompleteTextureStageJob(const ToolHost& toolHost) {
        if (!activeTextureStageJob || !activeTextureStageJob->done.load(std::memory_order_acquire))
            return;
        auto job = std::move(activeTextureStageJob);
        if (job->worker.joinable())
            job->worker.join();
        if (job->generation != stageGeneration || job->textureIndex >= textureEntries.size() ||
            !active || !map || !InputsStillCurrent()) {
            return;
        }

        TransferTextureStageResult res;
        {
            std::lock_guard<std::mutex> lock(job->mutex);
            res = std::move(job->result);
        }
        TextureUiEntry& entry = textureEntries[job->textureIndex];
        if (res.correspondenceAtlas)
            textureCorrespondenceAtlas = std::move(res.correspondenceAtlas);
        if (!res.Succeeded()) {
            transfersRunning = false;
            entry.state = res.cancelled
                ? (entry.staged ? ProductState::Staged : ProductState::Ready)
                : ProductState::Failed;
            entry.status = res.cancelled
                ? "Texture transfer canceled."
                : (res.error.empty() ? "Texture transfer failed." : res.error);
            status = entry.status;
            toolHost.SetStatus(status.c_str(),
                               res.cancelled ? CLAY_SEVERITY_INFO : CLAY_SEVERITY_WARNING);
            return;
        }

        entry.staged = std::make_shared<const TransferTextureStage>(std::move(res.stage));
        entry.state = entry.staged->warnings.empty() ? ProductState::Staged : ProductState::Warning;
        entry.status = std::to_string(entry.staged->transferredTexelCount) + " / " +
                       std::to_string(entry.staged->occupiedTexelCount) + " texels";
        previewTextureMaterialId = entry.staged->targetMaterialId;
        (void)PublishTransientPresentation(previewMap != nullptr);
        status = std::string(TransferTextureChannelName(entry.channel)) +
                 " texture staged and previewing on Target; Apply to commit.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
        ContinueTransfers(toolHost);
    }

    void StartApply(const ToolHost& toolHost) {
        if (!CanApplyToolSession())
            return;
        std::vector<std::shared_ptr<const TransferTextureStage>> stagedTextures;
        std::vector<TransferTextureSelection> textureSelections;
        for (const auto& entry : textureEntries) {
            if (!entry.selected || !entry.staged)
                continue;
            stagedTextures.push_back(entry.staged);
            TransferTextureSelection sel;
            sel.channel = entry.staged->channel;
            sel.sourceUvSetIndex = entry.staged->sourceUvSetIndex;
            sel.targetUvSetIndex = entry.staged->targetUvSetIndex;
            sel.width = entry.staged->image.width;
            sel.height = entry.staged->image.height;
            sel.paddingPixels = entry.staged->paddingPixels;
            sel.targetMaterialId = entry.staged->targetMaterialId;
            sel.expectedTargetAuthoredPath = entry.staged->expectedTargetAuthoredPath;
            sel.expectedTargetKey = entry.staged->expectedTargetKey;
            sel.expectedTargetNormalScale = entry.staged->expectedTargetNormalScale;
            sel.fallbackResolvedPath = entry.staged->fallbackResolvedPath;
            sel.destinationMode = entry.staged->destinationMode;
            sel.outputPath = entry.staged->outputPath;
            sel.authoredOutputPath = entry.staged->authoredOutputPath;
            sel.sources = entry.staged->sources;
            textureSelections.push_back(std::move(sel));
        }

        const bool wantPositions = stagedPositions && !stagedPositions->targetLocalPositions.empty();
        const bool wantNormals = stagedPositions && stagedPositions->normals.has_value();

        applying = true;
        editLandmarks = false;
        ClearTransientPresentation();

        // Clearing the alignment ToolPreview pose override advances source/target
        // WorldTransform revision counters even when the underlying authored world
        // matrices are unchanged. Reconcile the post-clear transform revision tokens
        // when the world transforms match the solved snapshots.
        TransferRevisionFingerprint applyFingerprint = map->Fingerprint();
        Json args = BuildTransferApplyRequestJson(
            *map, wantPositions, wantNormals, stagedPrimvarSelections, textureSelections);
        {
            Scene scene(host);
            if (scene.Available()) {
                const auto srcRev = scene.GetPrimRevision(nullptr, sourceMeshId.c_str());
                const auto tgtRev = scene.GetPrimRevision(nullptr, targetMeshId.c_str());
                const auto srcWorld = scene.GetWorldMatrix(nullptr, sourceMeshId.c_str(), true);
                const auto tgtWorld = scene.GetWorldMatrix(nullptr, targetMeshId.c_str(), true);
                if (srcRev && tgtRev && srcWorld && tgtWorld) {
                    if (SameTransform(*srcWorld, sourceSnapshot.worldTransform)) {
                        applyFingerprint.sourceTransformRevision = RevisionToken{srcRev->worldTransform};
                        if (args["expectedSource"].IsObject()) {
                            args["expectedSource"]["transform"] =
                                EncodeCanonicalUint64String(srcRev->worldTransform);
                        }
                    }
                    if (SameTransform(*tgtWorld, targetSnapshot.worldTransform)) {
                        applyFingerprint.targetTransformRevision = RevisionToken{tgtRev->worldTransform};
                        if (args["expectedTarget"].IsObject()) {
                            args["expectedTarget"]["transform"] =
                                EncodeCanonicalUint64String(tgtRev->worldTransform);
                        }
                    }
                }
            }
        }

        TransferPreparedStageCache cache;
        cache.sourceMeshId = sourceMeshId;
        cache.targetMeshId = targetMeshId;
        cache.fingerprint = applyFingerprint;
        cache.solutionFingerprint = map->SolutionFingerprint();
        cache.transferPositions = wantPositions;
        cache.transferNormals = wantNormals;
        cache.primvars = stagedPrimvarSelections;
        cache.textures = textureSelections;
        cache.positions = stagedPositions;
        cache.primvarsStage = stagedPrimvars;
        cache.textureStages = stagedTextures;
        PublishPreparedTransferStageForApply(std::move(cache));

        std::string resultJson;
        std::string err;
        const bool ok = toolHost.ExecuteCommandJson(
            "mesh.transfer.apply", args.Dump().c_str(), &resultJson, &err);
        applying = false;
        ClearPreparedTransferStageForApply();

        if (!ok) {
            (void)PublishTransientPresentation(previewMap != nullptr);
            status = err.empty() ? "Transfer Apply failed." : err;
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        map.reset();
        previewMap.reset();
        ClearStagedProducts();
        status = "Mesh transfer applied. Undo restores the complete target edit.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_SUCCESS);
        closing = true;
        (void)toolHost.ActivateTool("select");
    }

    void CancelAndClose(const ToolHost& toolHost) {
        if (applying)
            return;
        CancelSolve();
        CancelStage();
        ClearTransientPresentation(true);
        map.reset();
        previewMap.reset();
        ClearStagedProducts();
        pendingSource.reset();
        drag.reset();
        status = "Transfer closed; the definition was preserved and staged transfers were discarded.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
        closing = true;
        (void)toolHost.ActivateTool("select");
    }

    void SwapMeshes(const ToolHost& toolHost) {
        if (applying)
            return;
        CancelSolve();
        CancelStage();
        ClearTransientPresentation(true);
        map.reset();
        previewMap.reset();
        ClearStagedProducts();

        std::swap(sourceMeshId, targetMeshId);
        std::swap(sourceSnapshot, targetSnapshot);
        std::swap(sourceTopologySignature, targetTopologySignature);
        std::swap(sourceSurfaceIndex, targetSurfaceIndex);
        for (auto& lm : landmarks)
            std::swap(lm.source, lm.target);
        pendingSource.reset();
        activeLandmarkId.reset();
        selectedLandmarkId.reset();

        RefreshPrimvarEntries();
        RefreshTextureEntries();
        state = landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve;
        (void)PersistDefinition(toolHost);
        (void)PublishTransientPresentation(false);
        status = "Transfer direction swapped. Solve again to update alignment.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    void DeleteLandmark(size_t pairIndex, const ToolHost& toolHost) {
        if (pairIndex >= landmarks.size())
            return;
        const uint64_t deletedId = landmarks[pairIndex].id;
        landmarks.erase(landmarks.begin() + static_cast<std::ptrdiff_t>(pairIndex));
        if (activeLandmarkId == deletedId) activeLandmarkId.reset();
        if (selectedLandmarkId == deletedId) selectedLandmarkId.reset();
        InvalidateSolve();
        state = pendingSource
            ? SessionState::AwaitTargetPoint
            : (landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve);
        (void)PersistDefinition(toolHost);
        status = "Landmark pair removed from Source and Target.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    void ClearLandmarks(const ToolHost& toolHost) {
        if (landmarks.empty() && definition.landmarks.empty() && !pendingSource)
            return;
        definitionLandmarksValid = true;
        landmarks.clear();
        pendingSource.reset();
        activeLandmarkId.reset();
        selectedLandmarkId.reset();
        InvalidateSolve();
        state = SessionState::AwaitSourcePoint;
        (void)PersistDefinition(toolHost);
        status = "Landmarks cleared. Click Source to begin.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    std::optional<EndpointHit> PickEndpointScreen(const ClayToolPointerEvent& ev,
                                                  const ToolHost& toolHost) const {
        if (!editLandmarks || landmarks.empty())
            return std::nullopt;
        constexpr float kPickRadiusPx = 14.0f;
        const float kPickRadiusSq = kPickRadiusPx * kPickRadiusPx;
        std::optional<EndpointHit> best;
        float bestDistSq = kPickRadiusSq;
        const Mat4 srcWorld = SourceDisplayWorldTransform();

        for (size_t i = 0; i < landmarks.size(); ++i) {
            const auto& pair = landmarks[i];
            const Vec3 posA = LocatorWorldPosition(pair.source, sourceSnapshot, srcWorld, nullptr, true);
            const Vec3 posB = LocatorWorldPosition(
                pair.target, targetSnapshot, targetSnapshot.worldTransform,
                previewDeformation ? previewMap.get() : nullptr, false);
            const std::array<std::pair<Vec3, Endpoint>, 2> pts{{{posA, Endpoint::Source}, {posB, Endpoint::Target}}};
            for (const auto& [wp, ep] : pts) {
                Vec2 sp{};
                if (!toolHost.ProjectWorldToScreen(ev.camera, wp, sp))
                    continue;
                const float dx = sp.x - ev.viewport_pos.x;
                const float dy = sp.y - ev.viewport_pos.y;
                const float d2 = dx * dx + dy * dy;
                if (d2 < bestDistSq) {
                    bestDistSq = d2;
                    best = EndpointHit{i, ep};
                }
            }
        }
        return best;
    }

    std::optional<TransferSurfaceLocator> PickSurfaceLocator(
        const ClayToolPointerEvent& ev,
        const ToolHost& toolHost,
        Endpoint endpoint) const {
        Ray ray{};
        if (ev.has_ray != CLAY_FALSE) {
            ray = ev.ray;
        } else {
            if (!toolHost.ScreenToRay(ev.camera, ev.screen_pos.x, ev.screen_pos.y, ray))
                return std::nullopt;
        }
        if (endpoint == Endpoint::Target && previewMap && previewDeformation) {
            return previewMap->RaycastSolvedTarget(ray);
        }
        if (endpoint == Endpoint::Source) {
            return RaycastSnapshotLocalIndex(
                sourceSnapshot, sourceSurfaceIndex, SourceDisplayWorldTransform(), ray);
        }
        return RaycastSnapshotLocalIndex(
            targetSnapshot, targetSurfaceIndex, targetSnapshot.worldTransform, ray);
    }

    void OnActivate(const ToolHost& toolHost) {
        closing = false;
        applying = false;
        editLandmarks = false;
        state = SessionState::AwaitSourcePoint;
        landmarks.clear();
        pendingSource.reset();
        drag.reset();
        hoveredEndpoint.reset();
        lastCursorViewport.reset();
        lastCursorViewportId = 0u;
        activeLandmarkId.reset();
        selectedLandmarkId.reset();
        map.reset();
        previewMap.reset();
        transfersRunning = false;
        nextTransferTexture = 0u;
        stagedPositions.reset();
        stagedPrimvars.reset();
        stagedPrimvarSelections.clear();
        positionState = ProductState::Unavailable;
        primvarState = ProductState::Unavailable;
        textureEntries[0].channel = TransferTextureChannel::Albedo;
        textureEntries[1].channel = TransferTextureChannel::Normal;
        textureEntries[2].channel = TransferTextureChannel::Roughness;
        textureEntries[3].channel = TransferTextureChannel::Metallic;
        nextLandmarkId = 1u;
        status.clear();

        active = CaptureSelection(toolHost);
        if (!active) {
            if (status.empty())
                status = "Transfer requires a definition or exactly two selected meshes.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }

        LoadDefinitionConfiguration();
        RefreshPrimvarEntries();
        RefreshTextureEntries();
        LoadDefinitionConfiguration();
        if (hotState && hotState->hasSavedSettings &&
            !definitionId.empty() && hotState->lastDefinitionId == definitionId) {
            editLandmarks = hotState->editLandmarks;
        }
        SyncHotState();
        if (!PublishTransientPresentation(false)) {
            status = "Transfer opened, but its transient Source/Target presentation could not be published.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            return;
        }
        if (definitionLandmarksValid)
            status = "Transfer definition ready.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
    }

    void OnDeactivate(const ToolHost&) {
        CancelSelectionGesture();
        CancelSolve();
        CancelStage();
        JoinAllRetiringJobs();
        ClearTransientPresentation(true);
        active = false;
        editLandmarks = false;
        closing = false;
        applying = false;
        landmarks.clear();
        pendingSource.reset();
        drag.reset();
        hoveredEndpoint.reset();
        lastCursorViewport.reset();
        lastCursorViewportId = 0u;
        activeLandmarkId.reset();
        selectedLandmarkId.reset();
        map.reset();
        previewMap.reset();
        ClearStagedProducts();
    }

    void OnSceneWillChange() {
        CancelSolve();
        CancelStage();
        JoinAllRetiringJobs();
        ClearTransientPresentation();
        active = false;
        applying = false;
        map.reset();
        previewMap.reset();
        ClearStagedProducts();
    }

    void OnHistoryChanged(const ToolHost& toolHost) {
        if (!active || applying)
            return;
        CancelSelectionGesture();
        CancelSolve();
        CancelStage();
        ClearTransientPresentation();
        ClearStagedProducts();
        map.reset();
        previewMap.reset();
        if (!OpenDefinition(definitionId)) {
            closing = true;
            (void)toolHost.ActivateTool("select");
            return;
        }
        LoadDefinitionConfiguration();
        RefreshPrimvarEntries();
        RefreshTextureEntries();
        LoadDefinitionConfiguration();
        SyncHotState();
        (void)PublishTransientPresentation(false);
    }

    void OnUpdate(const ToolHost& toolHost) {
        PruneFinishedRetiringJobs();
        if (!active || applying)
            return;

        if (activeSolveJob && activeSolveJob->done.load(std::memory_order_acquire))
            CompleteSolveJob(toolHost);
        if (activeVertexStageJob && activeVertexStageJob->done.load(std::memory_order_acquire))
            CompleteVertexStageJob(toolHost);
        if (activeTextureStageJob && activeTextureStageJob->done.load(std::memory_order_acquire))
            CompleteTextureStageJob(toolHost);

        if (DefinitionChangedExternally()) {
            OnHistoryChanged(toolHost);
            return;
        }
        if (!InputsStillCurrent()) {
            status = "Transfer preview stopped because a bound mesh changed. The definition was preserved.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_WARNING);
            CancelSolve();
            CancelStage();
            ClearTransientPresentation();
            map.reset();
            previewMap.reset();
            closing = true;
            (void)toolHost.ActivateTool("select");
            return;
        }
        if (previewPublishPending) {
            (void)PublishTransientPresentation(previewMap != nullptr);
        }
    }

    void CancelSelectionGesture() {
        if (!drag)
            return;
        const bool changed = drag->changed;
        if (!drag->pairIndex && pendingSource) {
            pendingSource = drag->start;
        } else if (drag->pairIndex && *drag->pairIndex < landmarks.size()) {
            if (drag->endpoint == Endpoint::Source)
                landmarks[*drag->pairIndex].source = drag->start;
            else
                landmarks[*drag->pairIndex].target = drag->start;
        }
        const bool invalidate = changed && !drag->newlyPlaced;
        drag.reset();
        if (invalidate)
            InvalidateSolve();
        else
            (void)PublishTransientPresentation(previewMap != nullptr);
    }

    bool OnPointerDown(const ClayToolPointerEvent& ev, const ToolHost& toolHost) {
        const bool alt = (ev.modifiers & CLAY_MOD_ALT) != 0u;
        const bool ctrl = (ev.modifiers & CLAY_MOD_CTRL) != 0u;
        if (!active || !editLandmarks || ev.button != CLAY_MOUSE_LEFT || alt ||
            state == SessionState::Solving || applying) {
            return false;
        }
        lastCursorViewport = Vec2{ev.viewport_pos.x, ev.viewport_pos.y};
        lastCursorViewportId = ev.camera.viewport_id;

        if (auto ep = PickEndpointScreen(ev, toolHost)) {
            if (ctrl) {
                DeleteLandmark(ep->pairIndex, toolHost);
                return true;
            }
            selectedLandmarkId = landmarks[ep->pairIndex].id;
            DragState d;
            d.pairIndex = ep->pairIndex;
            d.endpoint = ep->endpoint;
            d.start = ep->endpoint == Endpoint::Source
                ? landmarks[ep->pairIndex].source
                : landmarks[ep->pairIndex].target;
            d.startScreen = {ev.screen_pos.x, ev.screen_pos.y};
            drag = std::move(d);
            hoveredEndpoint = ep;
            status = "Landmark pair " + std::to_string(*selectedLandmarkId) + " selected.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            return true;
        }

        if (!pendingSource) {
            auto loc = PickSurfaceLocator(ev, toolHost, Endpoint::Source);
            if (!loc) {
                status = "Click directly on Source to begin a landmark pair.";
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
                return true;
            }
            pendingSource = std::move(loc);
            DragState d;
            d.endpoint = Endpoint::Source;
            d.start = *pendingSource;
            d.startScreen = {ev.screen_pos.x, ev.screen_pos.y};
            d.newlyPlaced = true;
            drag = std::move(d);
            activeLandmarkId.reset();
            selectedLandmarkId.reset();
            state = SessionState::AwaitTargetPoint;
            status = "Now click the equivalent point directly on Target.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            return true;
        }

        auto targetLoc = PickSurfaceLocator(ev, toolHost, Endpoint::Target);
        if (!targetLoc) {
            status = "Complete the pair by clicking directly on Target.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            return true;
        }
        TransferLandmarkPair pair;
        pair.id = nextLandmarkId++;
        pair.source = std::move(*pendingSource);
        pair.target = std::move(*targetLoc);
        landmarks.push_back(std::move(pair));
        const size_t idx = landmarks.size() - 1u;
        activeLandmarkId = landmarks.back().id;
        selectedLandmarkId.reset();
        pendingSource.reset();
        DragState d;
        d.pairIndex = idx;
        d.endpoint = Endpoint::Target;
        d.start = landmarks[idx].target;
        d.startScreen = {ev.screen_pos.x, ev.screen_pos.y};
        d.newlyPlaced = true;
        drag = std::move(d);
        InvalidateSolve();
        state = SessionState::ReadyToSolve;
        status = "Landmark pair added. Add another pair or Solve.";
        toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
        return true;
    }

    bool OnPointerMove(const ClayToolPointerEvent& ev, const ToolHost& toolHost) {
        if (!active || !editLandmarks) {
            hoveredEndpoint.reset();
            return false;
        }
        lastCursorViewport = Vec2{ev.viewport_pos.x, ev.viewport_pos.y};
        lastCursorViewportId = ev.camera.viewport_id;
        if (!drag) {
            hoveredEndpoint = PickEndpointScreen(ev, toolHost);
            return hoveredEndpoint.has_value();
        }
        const Vec2 cur{ev.screen_pos.x, ev.screen_pos.y};
        if (!drag->changed && (cur - drag->startScreen).Length() < 2.0f)
            return true;
        auto loc = PickSurfaceLocator(ev, toolHost, drag->endpoint);
        if (!loc)
            return true;
        if (!drag->changed && !drag->newlyPlaced)
            InvalidateSolve();
        if (!drag->pairIndex) {
            if (drag->endpoint == Endpoint::Source && pendingSource)
                pendingSource = std::move(*loc);
        } else if (*drag->pairIndex < landmarks.size()) {
            auto& pair = landmarks[*drag->pairIndex];
            if (drag->endpoint == Endpoint::Source)
                pair.source = std::move(*loc);
            else
                pair.target = std::move(*loc);
        }
        drag->changed = true;
        return true;
    }

    bool OnPointerUp(const ClayToolPointerEvent& ev, const ToolHost& toolHost) {
        if (!drag)
            return false;
        const bool changed = drag->changed;
        if (changed && !drag->pairIndex && pendingSource) {
            if (auto loc = PickSurfaceLocator(ev, toolHost, drag->endpoint))
                pendingSource = std::move(*loc);
            else
                pendingSource = drag->start;
        } else if (changed && drag->pairIndex && *drag->pairIndex < landmarks.size()) {
            if (auto loc = PickSurfaceLocator(ev, toolHost, drag->endpoint)) {
                if (drag->endpoint == Endpoint::Source)
                    landmarks[*drag->pairIndex].source = std::move(*loc);
                else
                    landmarks[*drag->pairIndex].target = std::move(*loc);
            } else if (drag->endpoint == Endpoint::Source) {
                landmarks[*drag->pairIndex].source = drag->start;
            } else {
                landmarks[*drag->pairIndex].target = drag->start;
            }
        }
        drag.reset();
        (void)PersistDefinition(toolHost);
        (void)PublishTransientPresentation(previewMap != nullptr);
        state = pendingSource
            ? SessionState::AwaitTargetPoint
            : (map ? SessionState::Solved
                   : (landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve));
        return true;
    }

    bool OnKeyDown(ClayKeyCode keyCode, const ToolHost& toolHost) {
        if (keyCode == CLAY_KEY_ESCAPE) {
            if (drag) {
                CancelSelectionGesture();
                return true;
            }
            if (pendingSource) {
                pendingSource.reset();
                state = landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve;
                status = "Pending Source landmark canceled.";
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
                return true;
            }
            CancelAndClose(toolHost);
            return true;
        }
        if ((keyCode == CLAY_KEY_DELETE || keyCode == CLAY_KEY_BACKSPACE) && selectedLandmarkId) {
            for (size_t i = 0; i < landmarks.size(); ++i) {
                if (landmarks[i].id == *selectedLandmarkId) {
                    DeleteLandmark(i, toolHost);
                    return true;
                }
            }
        }
        return false;
    }

    void OnDrawOverlay(const ClayViewportCamera&,
                       const OverlayDrawer& drawer,
                       const ToolHost&) const {
        if (!active || !drawer.Valid())
            return;

        const Mat4 srcWorld = SourceDisplayWorldTransform();
        const Vec3 srcOrigin = srcWorld.GetTranslation();
        const Vec3 tgtOrigin = targetSnapshot.worldTransform.GetTranslation();
        drawer.Text(kTransferOverlayChannel, srcOrigin, "Source",
                    kSourceActiveColor, 15.0f, false, true, kTransferOverlayOwner);
        drawer.Text(kTransferOverlayChannel, tgtOrigin, "Target",
                    kTargetActiveColor, 15.0f, false, true, kTransferOverlayOwner);

        const double sec = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const float pulse = 0.5f + 0.5f * std::sin(static_cast<float>(sec * 7.0));

        auto drawDot = [&](Vec3 wp, Color4 color, float sizePx, bool glow) {
            if (glow) {
                Color4 halo = color;
                halo.a = (65.0f + 65.0f * pulse) / 255.0f;
                drawer.Point(kTransferLandmarkOverlayChannel, wp, halo,
                             sizePx + 10.0f, CLAY_OVERLAY_POINT_CIRCLE, kTransferOverlayOwner);
            }
            drawer.Point(kTransferLandmarkOverlayChannel, wp, color,
                         sizePx, CLAY_OVERLAY_POINT_CIRCLE, kTransferOverlayOwner);
        };

        for (size_t i = 0; i < landmarks.size(); ++i) {
            const auto& pair = landmarks[i];
            const Vec3 a = LocatorWorldPosition(pair.source, sourceSnapshot, srcWorld, nullptr, true);
            const Vec3 b = LocatorWorldPosition(
                pair.target, targetSnapshot, targetSnapshot.worldTransform,
                previewDeformation ? previewMap.get() : nullptr, false);

            const bool hi = (drag && drag->pairIndex == i) ||
                            (hoveredEndpoint && hoveredEndpoint->pairIndex == i);
            const bool srcHi = (drag && drag->pairIndex == i && drag->endpoint == Endpoint::Source) ||
                               (hoveredEndpoint && hoveredEndpoint->pairIndex == i &&
                                hoveredEndpoint->endpoint == Endpoint::Source);
            const bool tgtHi = (drag && drag->pairIndex == i && drag->endpoint == Endpoint::Target) ||
                               (hoveredEndpoint && hoveredEndpoint->pairIndex == i &&
                                hoveredEndpoint->endpoint == Endpoint::Target);
            const bool sel = selectedLandmarkId == pair.id;
            const bool act = activeLandmarkId == pair.id;

            const Color4 srcColor = srcHi
                ? kHoveredLandmarkColor
                : (sel ? kSelectedPairColor
                       : (editLandmarks ? kSourceLandmarkNeon
                                        : (act ? kSourceActiveColor : kSourcePlacedColor)));
            const Color4 tgtColor = tgtHi
                ? kHoveredLandmarkColor
                : (sel ? kSelectedPairColor
                       : (editLandmarks ? kTargetLandmarkNeon
                                        : (act ? kTargetActiveColor : kTargetPlacedColor)));

            const float srcSize = (editLandmarks && (act || sel || srcHi))
                ? (18.0f + 6.0f * pulse)
                : (editLandmarks ? 15.0f : (hi ? 13.0f : 10.0f));
            const float tgtSize = (editLandmarks && (act || sel || tgtHi))
                ? (18.0f + 6.0f * pulse)
                : (editLandmarks ? 15.0f : (hi ? 13.0f : 10.0f));

            Color4 linkColor = sel
                ? Color4{kSelectedPairColor.r, kSelectedPairColor.g, kSelectedPairColor.b, 0.85f}
                : (act && editLandmarks
                       ? Color4{0.31f, 1.0f, 0.92f, 0.75f}
                       : (hi ? Color4{1.0f, 0.59f, 0.92f, 0.85f}
                             : (editLandmarks ? Color4{0.31f, 0.92f, 0.82f, 0.50f}
                                              : Color4{0.49f, 0.61f, 0.55f, 0.32f})));
            const float linkWidth = (sel || act || hi) ? 2.5f : 1.2f;
            drawer.Line(kTransferOverlayChannel, a, b,
                        linkColor, linkWidth, kTransferOverlayOwner);
            drawDot(a, srcColor, srcSize, editLandmarks);
            drawDot(b, tgtColor, tgtSize, editLandmarks);
        }

        if (pendingSource) {
            const bool draggingPending = drag && !drag->pairIndex && drag->endpoint == Endpoint::Source;
            const Vec3 pWorld = LocatorWorldPosition(*pendingSource, sourceSnapshot, srcWorld, nullptr, true);
            drawDot(pWorld, draggingPending ? kHoveredLandmarkColor : kSourceLandmarkNeon,
                    18.0f + 6.0f * pulse, true);
        }
    }

    void CollectOptions(std::vector<ToolOptionValue>& options) const {
        options.push_back(MakeToggleOption(
            "transfer_uniform_scale", "Allow Uniform Scale",
            solverOptions.allowUniformScale,
            "Include one uniform scale in landmark initialization."));
        options.push_back(MakeToggleOption(
            "transfer_preview_deformation", "Preview Deformation",
            previewDeformation,
            "Display the solved deformation without changing the authored mesh."));
        options.push_back(MakeToggleOption(
            "transfer_preview_error", "Preview Error",
            previewError,
            "Show solved surface distance: blue at zero, red at five percent of From's bounds diagonal."));
        options.push_back(MakeButtonOption(
            "cancel", "Cancel", CanCancelToolSession(),
            applying ? "Wait for the in-flight Apply operation to finish."
                     : "Close Transfer and discard previews; preserve the definition."));
        options.push_back(MakeButtonOption(
            "apply", "Apply", CanApplyToolSession(),
            CanApplyToolSession()
                ? "Apply all staged transfer products as one undoable target edit."
                : "Run the solve and every checked transfer before applying."));
    }

    void OnOptionChanged(const std::string& optionId,
                         const ClayToolOptionDesc& val,
                         const ToolHost& toolHost) {
        if (optionId == "cancel") {
            CancelAndClose(toolHost);
            return;
        }
        if (applying)
            return;
        if (optionId == "apply") {
            StartApply(toolHost);
            return;
        }
        if (optionId == "transfer_align_meshes") {
            alignmentEnabled = (val.bool_value != CLAY_FALSE);
            hoveredEndpoint.reset();
            drag.reset();
            (void)PublishTransientPresentation(previewMap != nullptr);
            (void)PersistDefinition(toolHost);
            status = alignmentEnabled
                ? "From's transform is aligned to To for presentation."
                : "Meshes returned to their startup transforms.";
            toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            return;
        }
        if (optionId == "transfer_solve") {
            StartSolve(toolHost);
            return;
        }
        if (optionId == "transfer_run") {
            StartTransfers(toolHost);
            return;
        }

        bool* selection = nullptr;
        if (optionId == "transfer_positions") selection = &transferPositions;
        else if (optionId == "transfer_normals") selection = &transferNormals;
        else if (optionId == "transfer_primvars") selection = &transferPrimvars;
        else {
            for (auto& entry : textureEntries) {
                if (optionId == std::string("transfer_texture_") +
                                    TransferTextureChannelName(entry.channel)) {
                    selection = &entry.selected;
                    break;
                }
            }
        }
        if (selection) {
            if (IsStaging() || applying)
                return;
            const bool nextVal = (val.bool_value != CLAY_FALSE);
            if (*selection == nextVal)
                return;
            *selection = nextVal;
            if (selection == &transferPrimvars && nextVal &&
                std::none_of(primvarEntries.begin(), primvarEntries.end(),
                             [](const PrimvarUiEntry& e) { return e.selected; })) {
                for (auto& e : primvarEntries)
                    e.selected = e.unavailableReason.empty();
            }
            ClearStagedProducts();
            (void)PublishTransientPresentation(previewMap != nullptr);
            (void)PersistDefinition(toolHost);
            return;
        }

        if (optionId == "transfer_preview_deformation" || optionId == "transfer_preview_error") {
            const bool nextVal = (val.bool_value != CLAY_FALSE);
            if (optionId == "transfer_preview_deformation")
                previewDeformation = nextVal;
            else
                previewError = nextVal;
            (void)PublishTransientPresentation(previewMap != nullptr);
            (void)PersistDefinition(toolHost);
            return;
        }

        if (optionId == "transfer_uniform_scale") {
            const bool nextVal = (val.bool_value != CLAY_FALSE);
            if (solverOptions.allowUniformScale != nextVal) {
                solverOptions.allowUniformScale = nextVal;
                (void)PersistDefinition(toolHost);
                InvalidateSolve();
                state = pendingSource
                    ? SessionState::AwaitTargetPoint
                    : (landmarks.empty() ? SessionState::AwaitSourcePoint
                                         : SessionState::ReadyToSolve);
            }
        }
    }

    bool OnDrawPropertyUi(const UiBuilder& ui, const ToolHost& toolHost) {
        if (!ui.Valid())
            return false;

        if (!active) {
            if (!status.empty())
                ui.TextColored({0.95f, 0.72f, 0.30f, 1.0f}, status.c_str());
            ui.Text("Select a Transfer Definition or two meshes and reactivate Transfer.");
            return true;
        }

        const bool solving = (state == SessionState::Solving);
        const bool busy = IsStaging() || applying;

        if (ui.CollapsingHeader("Mesh Setup", true)) {
            ui.Text(("Definition: " + definitionId).c_str());
            ui.Text(("From: " + sourceMeshId).c_str());
            ui.Text(("To: " + targetMeshId).c_str());

            ui.BeginDisabled(solving || busy);
            if (ui.Button("Swap Source / Target", -1.0f, 0.0f))
                SwapMeshes(toolHost);
            bool align = alignmentEnabled;
            if (ui.Checkbox("Align Meshes", align)) {
                ClayToolOptionDesc d{};
                d.kind = CLAY_TOOL_OPT_TOGGLE;
                d.bool_value = align ? 1 : 0;
                OnOptionChanged("transfer_align_meshes", d, toolHost);
            }
            ui.EndDisabled();
        }

        if (ui.CollapsingHeader("Alignment Solve", true)) {
            ui.TextColored({0.68f, 0.88f, 0.78f, 1.0f},
                           "Enable Edit Landmarks to place paired points on From, then To. Drag to adjust; Ctrl-click deletes a pair.");

            ui.BeginDisabled(solving || applying);
            bool uniformScale = solverOptions.allowUniformScale;
            if (ui.Checkbox("Allow Uniform Scale", uniformScale)) {
                ClayToolOptionDesc d{};
                d.kind = CLAY_TOOL_OPT_TOGGLE;
                d.bool_value = uniformScale ? 1 : 0;
                OnOptionChanged("transfer_uniform_scale", d, toolHost);
            }
            ui.EndDisabled();

            bool prevDeform = previewDeformation;
            if (ui.Checkbox("Preview Deformation", prevDeform)) {
                ClayToolOptionDesc d{};
                d.kind = CLAY_TOOL_OPT_TOGGLE;
                d.bool_value = prevDeform ? 1 : 0;
                OnOptionChanged("transfer_preview_deformation", d, toolHost);
            }
            bool prevErr = previewError;
            if (ui.Checkbox("Preview Error", prevErr)) {
                ClayToolOptionDesc d{};
                d.kind = CLAY_TOOL_OPT_TOGGLE;
                d.bool_value = prevErr ? 1 : 0;
                OnOptionChanged("transfer_preview_error", d, toolHost);
            }

            constexpr std::array<const char*, 2> kSpaceLabels = {"Local", "World"};
            int32_t spaceIdx = (solverOptions.solveSpace == TransferSolveSpace::Local) ? 0 : 1;
            ui.BeginDisabled(solving || applying);
            if (ui.Combo("Solve Space", spaceIdx, kSpaceLabels)) {
                solverOptions.solveSpace = (spaceIdx == 0)
                    ? TransferSolveSpace::Local
                    : TransferSolveSpace::World;
                previewMap.reset();
                InvalidateSolve();
                state = pendingSource
                    ? SessionState::AwaitTargetPoint
                    : (landmarks.empty() ? SessionState::AwaitSourcePoint : SessionState::ReadyToSolve);
                (void)PersistDefinition(toolHost);
                status = "Solve space changed. Solve again to update alignment.";
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            }
            ui.EndDisabled();

            ui.Spacing();
            ui.Text(("Landmarks: " + std::to_string(landmarks.size())).c_str());

            ui.BeginDisabled(solving || !definitionLandmarksValid || applying);
            if (ui.Button(editLandmarks ? "Done Editing Landmarks" : "Edit Landmarks", 0.0f, 0.0f)) {
                editLandmarks = !editLandmarks;
                SyncHotState();
                hoveredEndpoint.reset();
                drag.reset();
                status = editLandmarks
                    ? (pendingSource
                           ? "Edit Landmarks: place the matching point on Target."
                           : "Edit Landmarks: place the next point on Source.")
                    : "Landmark editing off. Existing landmarks were preserved.";
                toolHost.SetStatus(status.c_str(), CLAY_SEVERITY_INFO);
            }
            ui.EndDisabled();
            ui.SameLine();
            ui.BeginDisabled((landmarks.empty() && definition.landmarks.empty() && !pendingSource) || applying);
            if (ui.Button("Clear Landmarks", 0.0f, 0.0f))
                ClearLandmarks(toolHost);
            ui.EndDisabled();

            if (!landmarks.empty() && ui.TreeNode("Landmark Pairs", false)) {
                std::optional<size_t> toDelete;
                for (size_t i = 0; i < landmarks.size(); ++i) {
                    ui.PushId(static_cast<int32_t>(i));
                    const std::string lbl = "Pair #" + std::to_string(landmarks[i].id);
                    ui.Text(lbl.c_str());
                    ui.SameLine();
                    ui.BeginDisabled(solving || applying);
                    if (ui.Button("Delete", 0.0f, 0.0f))
                        toDelete = i;
                    ui.EndDisabled();
                    ui.PopId();
                }
                ui.TreePop();
                if (toDelete)
                    DeleteLandmark(*toDelete, toolHost);
            }

            ui.Spacing();
            const bool canClearSolve = (previewMap != nullptr) || solving;
            ui.BeginDisabled(!canClearSolve || applying);
            if (ui.Button("Clear Solve", 0.0f, 0.0f))
                ClearSolveAlignment(toolHost);
            ui.EndDisabled();
            ui.SameLine();
            if (solving) {
                if (ui.Button("Cancel Solve", 0.0f, 0.0f))
                    CancelSolve();
            } else {
                ui.BeginDisabled(landmarks.empty() || !InputsStillCurrent() || applying);
                if (ui.Button("Run Solve", 0.0f, 0.0f))
                    StartSolve(toolHost);
                ui.EndDisabled();
            }

            if (map && ui.TreeNode("Solve Results", false)) {
                const auto& d = map->Diagnostics();
                char line[160]{};
                ui.Text((std::string("Quality: ") + QualityClassLabel(d.classification)).c_str());
                std::snprintf(line, sizeof(line), "Landmark RMS: %.5g  |  Max: %.5g",
                              d.landmarkRms, d.landmarkMaximum);
                ui.Text(line);
                std::snprintf(line, sizeof(line), "Coverage: %.1f%%  |  Distance P95: %.5g",
                              d.targetCoverage * 100.0f, d.distanceP95);
                ui.Text(line);
                std::snprintf(line, sizeof(line), "Max Stretch: %.3fx  |  Foldovers: %zu",
                              d.maximumLocalStretch, d.invertedTriangleCount);
                ui.Text(line);
                if (!d.reasons.empty())
                    ui.Text(JoinMessages({}, d.reasons).c_str());
                ui.TreePop();
            }
        }

        if (ui.CollapsingHeader("Available Transfers", true)) {
            auto drawAspect = [&](const char* label, const std::string& optId, bool current) {
                bool v = current;
                ui.BeginDisabled(busy);
                if (ui.Checkbox(label, v)) {
                    ClayToolOptionDesc d{};
                    d.kind = CLAY_TOOL_OPT_TOGGLE;
                    d.bool_value = v ? 1 : 0;
                    OnOptionChanged(optId, d, toolHost);
                }
                ui.EndDisabled();
            };

            drawAspect("Vertex Positions", "transfer_positions", transferPositions);
            drawAspect("Vertex Normals", "transfer_normals", transferNormals);
            drawAspect("Vertex Primvars", "transfer_primvars", transferPrimvars);
            for (const auto& entry : textureEntries) {
                const std::string ch = TransferTextureChannelName(entry.channel);
                drawAspect((ch + " Texture").c_str(), "transfer_texture_" + ch, entry.selected);
            }

            const bool anySelected = transferPositions || transferNormals || transferPrimvars ||
                std::any_of(textureEntries.begin(), textureEntries.end(),
                            [](const TextureUiEntry& e) { return e.selected; });
            ui.Spacing();
            if (IsStaging()) {
                if (ui.Button("Cancel Staging", -1.0f, 0.0f))
                    CancelStage();
            } else {
                ui.BeginDisabled(!map || !anySelected || applying || !InputsStillCurrent());
                if (ui.Button("Run Transfers", -1.0f, 0.0f))
                    StartTransfers(toolHost);
                ui.EndDisabled();
            }

            if (transferPositions || transferNormals) {
                if (positionState == ProductState::Failed && !positionStatus.empty()) {
                    ui.TextColored({0.95f, 0.35f, 0.35f, 1.0f}, positionStatus.c_str());
                } else if (stagedPositions) {
                    const std::string summary =
                        "Staged " + std::to_string(stagedPositions->transferredVertexCount) + " / " +
                        std::to_string(stagedPositions->targetVertexCount) + " vertices.";
                    ui.TextColored({0.55f, 0.90f, 0.65f, 1.0f},
                                   JoinMessages(summary, stagedPositions->warnings).c_str());
                }
            }

            ui.BeginDisabled(busy);
            if (transferPrimvars) {
                ui.Separator();
                ui.Text("Vertex Primvars");
                if (primvarEntries.empty()) {
                    ui.TextColored({0.95f, 0.72f, 0.30f, 1.0f},
                                   "From has no transferable vertex primvars.");
                } else {
                    if (primvarState == ProductState::Staged || primvarState == ProductState::Warning) {
                        ui.TextColored({0.55f, 0.90f, 0.65f, 1.0f},
                                       ("Primvars staged: " + primvarStatus).c_str());
                    } else if (primvarState == ProductState::Failed && !primvarStatus.empty()) {
                        ui.TextColored({0.95f, 0.35f, 0.35f, 1.0f}, primvarStatus.c_str());
                    }

                    bool pvChanged = false;
                    constexpr std::array<const char*, 3> kConflictLabels = {"Replace", "Skip", "Rename"};
                    int32_t conflictIdx = static_cast<int32_t>(primvarConflict);
                    if (ui.Combo("Conflicts", conflictIdx, kConflictLabels)) {
                        primvarConflict = static_cast<TransferPrimvarConflict>(
                            std::clamp(conflictIdx, 0, 2));
                        pvChanged = true;
                    }
                    for (size_t i = 0; i < primvarEntries.size(); ++i) {
                        auto& entry = primvarEntries[i];
                        ui.PushId(static_cast<int32_t>(i));
                        const std::string label =
                            entry.name + " (" + PrimvarDomainLabel(entry.domain) + " / " +
                            PrimvarRoleLabel(entry.role) + ")";
                        ui.BeginDisabled(!entry.unavailableReason.empty());
                        if (ui.Checkbox(label.c_str(), entry.selected))
                            pvChanged = true;
                        ui.EndDisabled();
                        if (!entry.unavailableReason.empty())
                            ui.Tooltip(entry.unavailableReason.c_str());
                        if (entry.selected && entry.unavailableReason.empty() &&
                            primvarConflict == TransferPrimvarConflict::Rename) {
                            if (ui.InputText("Rename", entry.rename))
                                pvChanged = true;
                        }
                        ui.PopId();
                    }
                    if (pvChanged) {
                        stagedPrimvars.reset();
                        stagedPrimvarSelections.clear();
                        primvarStatus.clear();
                        primvarState = map ? ProductState::Ready : ProductState::Unavailable;
                        (void)PersistDefinition(toolHost);
                    }
                }
            }

            for (size_t i = 0; i < textureEntries.size(); ++i) {
                auto& entry = textureEntries[i];
                if (!entry.selected)
                    continue;
                ui.PushId(static_cast<int32_t>(100 + i));
                ui.Separator();
                const std::string ch = TransferTextureChannelName(entry.channel);
                ui.Text((ch + " Texture").c_str());

                if (!entry.unavailableReason.empty()) {
                    ui.TextColored({0.95f, 0.72f, 0.30f, 1.0f}, entry.unavailableReason.c_str());
                } else if (entry.state == ProductState::Failed && !entry.status.empty()) {
                    ui.TextColored({0.95f, 0.35f, 0.35f, 1.0f}, entry.status.c_str());
                } else if ((entry.state == ProductState::Staged ||
                            entry.state == ProductState::Warning) && entry.staged) {
                    const std::string msg = JoinMessages(
                        ch + " staged: " + entry.status + ".", entry.staged->warnings);
                    ui.TextColored({0.55f, 0.90f, 0.65f, 1.0f}, msg.c_str());
                }

                if (!entry.targetTargets.empty()) {
                    std::vector<std::string> labelStorage;
                    std::vector<const char*> labels;
                    int32_t targetIdx = 0;
                    labelStorage.reserve(entry.targetTargets.size());
                    labels.reserve(entry.targetTargets.size());
                    for (size_t t = 0; t < entry.targetTargets.size(); ++t) {
                        if (entry.targetTargets[t].key == entry.targetKey)
                            targetIdx = static_cast<int32_t>(t);
                        labelStorage.push_back(TargetSlotDisplayLabel(entry.targetTargets[t]));
                    }
                    for (const auto& s : labelStorage)
                        labels.push_back(s.c_str());
                    if (ui.Combo("Target Slot", targetIdx, labels) &&
                        targetIdx >= 0 && static_cast<size_t>(targetIdx) < entry.targetTargets.size()) {
                        entry.targetKey = entry.targetTargets[static_cast<size_t>(targetIdx)].key;
                        entry.createdOutputPath.clear();
                        entry.createdAuthoredOutputPath.clear();
                        entry.staged.reset();
                        entry.status.clear();
                        entry.state = map ? ProductState::Ready : ProductState::Unavailable;
                        (void)PublishTransientPresentation(previewMap != nullptr);
                        (void)PersistDefinition(toolHost);
                    }
                }

                constexpr std::array<const char*, 4> kResLabels = {"512", "1024", "2048", "4096"};
                int32_t resIdx = entry.resolutionIndex;
                if (ui.Combo("Resolution", resIdx, kResLabels)) {
                    entry.resolutionIndex = std::clamp(resIdx, 0, 3);
                    entry.staged.reset();
                    entry.status.clear();
                    entry.state = map ? ProductState::Ready : ProductState::Unavailable;
                    (void)PublishTransientPresentation(previewMap != nullptr);
                    (void)PersistDefinition(toolHost);
                }

                int32_t pad = entry.paddingPixels;
                if (ui.InputInt("Padding (px)", pad)) {
                    entry.paddingPixels = std::clamp(pad, 0, 256);
                    entry.staged.reset();
                    entry.status.clear();
                    entry.state = map ? ProductState::Ready : ProductState::Unavailable;
                    (void)PublishTransientPresentation(previewMap != nullptr);
                    (void)PersistDefinition(toolHost);
                }

                const TransferMaterialTextureUse* selectedTarget =
                    FindTargetByKey(entry.targetTargets, entry.targetKey);
                const bool updateExisting =
                    selectedTarget && CanUpdateTargetTexture(*selectedTarget, entry.sourceTargets);
                if (updateExisting) {
                    ui.Text(("Output: " + selectedTarget->authoredPath + " (Update Existing)").c_str());
                } else {
                    std::string outPath = entry.createdOutputPath;
                    bool outChanged = ui.InputText("Output PNG", outPath);
                    ui.SameLine();
                    if (ui.Button("Browse...", 0.0f, 0.0f)) {
                        std::string chosen;
                        if (ShowSavePngDialog(host, outPath, chosen)) {
                            outPath = std::move(chosen);
                            outChanged = true;
                        }
                    }
                    if (outChanged) {
                        entry.createdOutputPath = outPath;
                        Assets assets(host);
                        if (assets.Available()) {
                            if (auto relPath = assets.ResolveAssetPath(nullptr, outPath.c_str(), true);
                                relPath && !relPath->empty()) {
                                entry.createdAuthoredOutputPath = std::move(*relPath);
                            } else {
                                entry.createdAuthoredOutputPath = outPath;
                            }
                        } else {
                            entry.createdAuthoredOutputPath = outPath;
                        }
                        entry.staged.reset();
                        entry.status.clear();
                        entry.state = map ? ProductState::Ready : ProductState::Unavailable;
                        (void)PersistDefinition(toolHost);
                    }
                }
                ui.PopId();
            }
            ui.EndDisabled();
        }

        ui.Separator();
        if (!status.empty())
            ui.Text(status.c_str());

        ui.BeginDisabled(!CanCancelToolSession());
        if (ui.Button("Cancel", 0.0f, 0.0f))
            CancelAndClose(toolHost);
        ui.EndDisabled();
        ui.SameLine();
        ui.BeginDisabled(!CanApplyToolSession());
        if (ui.Button("Apply", 0.0f, 0.0f))
            StartApply(toolHost);
        ui.EndDisabled();

        return true;
    }

    std::string QueryDebugStateJson() const {
        return Json::Object({
            {"active", active},
            {"definitionId", definitionId},
            {"sourceMeshId", sourceMeshId},
            {"targetMeshId", targetMeshId},
            {"landmarkCount", static_cast<int64_t>(landmarks.size())},
            {"solved", map != nullptr},
            {"canApply", CanApplyToolSession()},
            {"alignMeshes", alignmentEnabled},
            {"previewDeformation", previewDeformation},
            {"previewError", previewError},
            {"status", status},
        }).Dump();
    }
};

} // namespace

bool RegisterTransferTool(
    const HostContext& host,
    ToolsRegistry& toolsRegistry,
    std::shared_ptr<TransferHotState> hotState,
    std::string& outError) {
    ViewportToolSpec<TransferToolState> spec;
    spec.toolId = "transfer";
    spec.displayName = "Transfer";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 215;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT;
    spec.contextualHelpBody =
        "Toggle Edit Landmarks to place paired points on Source, then Target. "
        "Drag either endpoint to refine; Ctrl-click deletes a pair. "
        "Run Solve to compute non-rigid correspondence, Run Transfers to stage selected "
        "positions, normals, primvars, and textures, then Apply to commit as one undoable edit.";

    spec.onActivate = [host, hotState](TransferToolState& s, const ToolHost& h) {
        s.host = host;
        s.hotState = hotState;
        s.OnActivate(h);
    };
    spec.onDeactivate = [](TransferToolState& s, const ToolHost& h) {
        s.OnDeactivate(h);
    };
    spec.onUpdate = [](TransferToolState& s, const ToolHost& h) {
        s.OnUpdate(h);
    };
    spec.onSceneWillChange = [](TransferToolState& s) {
        s.OnSceneWillChange();
    };
    spec.onHistoryChanged = [](TransferToolState& s, const ToolHost& h) {
        s.OnHistoryChanged(h);
    };
    spec.applyToolSession = [](TransferToolState& s, const ToolHost& h) {
        s.StartApply(h);
    };
    spec.cancelToolSession = [](TransferToolState& s, const ToolHost& h) {
        s.CancelAndClose(h);
    };
    spec.onCancelSelectionGesture = [](TransferToolState& s, const ToolHost&) {
        s.CancelSelectionGesture();
    };
    spec.onPointerDown = [](TransferToolState& s, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return s.OnPointerDown(ev, h);
    };
    spec.onPointerMove = [](TransferToolState& s, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return s.OnPointerMove(ev, h);
    };
    spec.onPointerUp = [](TransferToolState& s, const ClayToolPointerEvent& ev, const ToolHost& h) {
        return s.OnPointerUp(ev, h);
    };
    spec.onKeyDown = [](TransferToolState& s, ClayKeyCode key, uint32_t, const ClayViewportCamera&, const ToolHost& h) {
        return s.OnKeyDown(key, h);
    };
    spec.onDrawOverlay = [](TransferToolState& s, const ClayViewportCamera& view,
                            const OverlayDrawer& drawer, const ToolHost& h) {
        s.OnDrawOverlay(view, drawer, h);
    };
    spec.collectOptions = [](const TransferToolState& s, std::vector<ToolOptionValue>& out) {
        s.CollectOptions(out);
    };
    spec.onOptionChanged = [](TransferToolState& s, const std::string& id,
                              const ClayToolOptionDesc& val, const ToolHost& h) {
        s.OnOptionChanged(id, val, h);
    };
    spec.onDrawPropertyUi = [](TransferToolState& s, const UiBuilder& ui, const ToolHost& h) {
        return s.OnDrawPropertyUi(ui, h);
    };
    spec.queryDebugStateJson = [](const TransferToolState& s) {
        return s.QueryDebugStateJson();
    };
    spec.isActive = [](const TransferToolState& s) {
        return s.active;
    };
    spec.canApplyToolSession = [](const TransferToolState& s) {
        return s.CanApplyToolSession();
    };
    spec.isAvailable = [host](const ClayUiSelectionSnapshotView& snap) -> bool {
        if (snap.selection_mode != CLAY_SELECT_OBJECT)
            return false;
        Scene scene(host);
        if (!scene.Available())
            return false;
        for (uint32_t i = 0; i < snap.selected_count && snap.selected_prim_paths; ++i) {
            const char* p = snap.selected_prim_paths[i];
            if (!p || !*p)
                continue;
            const auto h = scene.FindPrim(nullptr, p);
            if (!h)
                continue;
            const auto typeId = scene.GetPrimTypeId(nullptr, *h);
            if (typeId && *typeId == "mesh.transferDefinition") {
                return true;
            }
        }
        if (snap.selected_count != 2u || !snap.selected_prim_paths ||
            !snap.active_prim_path || !*snap.active_prim_path) {
            return false;
        }
        const std::string p0 = snap.selected_prim_paths[0] ? snap.selected_prim_paths[0] : "";
        const std::string p1 = snap.selected_prim_paths[1] ? snap.selected_prim_paths[1] : "";
        if (p0.empty() || p1.empty() || p0 == p1)
            return false;
        const std::string activePath(snap.active_prim_path);
        if (activePath != p0 && activePath != p1)
            return false;
        const auto rev0 = scene.GetPrimRevision(nullptr, p0.c_str());
        const auto rev1 = scene.GetPrimRevision(nullptr, p1.c_str());
        if (!rev0 || !rev1) {
            return false;
        }
        if (!rev0->isMesh || !rev1->isMesh)
            return false;
        const PrimRevisionSnapshot& activeRev = (activePath == p0) ? *rev0 : *rev1;
        return activeRev.isEditable;
    };
    spec.collectHotkeyHints = [](const TransferToolState&,
                                 std::vector<HotkeyHintSpec>& out) {
        out.push_back({"transfer.delete", {}, {}, "Delete landmark pair", "Transfer", {}, "Ctrl+Click", 10, true, {}});
        out.push_back({"transfer.cancel", {}, {}, "Cancel pending point or tool", "Transfer", {}, "Esc", 20, true, {}});
    };

    return toolsRegistry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::transfer
