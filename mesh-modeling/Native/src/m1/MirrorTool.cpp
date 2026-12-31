#include "m1/M1InternalTools.h"
#include "m1/M1OverlayPreview.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace clay::mesh_modeling::m1 {

namespace {

enum class MirrorSpace {
    Local = 0,
    World = 1
};

enum class MirrorAxis {
    X = 0,
    Y = 1,
    Z = 2
};

enum class MirrorDirection {
    PosToNeg = 0,
    NegToPos = 1
};

const char* MirrorAxisToken(MirrorAxis axis) noexcept {
    switch (axis) {
        case MirrorAxis::Y: return "Y";
        case MirrorAxis::Z: return "Z";
        case MirrorAxis::X:
        default: return "X";
    }
}

MirrorAxis MirrorAxisFromToken(std::string_view s) noexcept {
    if (s == "Y" || s == "y") return MirrorAxis::Y;
    if (s == "Z" || s == "z") return MirrorAxis::Z;
    return MirrorAxis::X;
}

MirrorDirection MirrorDirectionFromToken(std::string_view s) noexcept {
    if (s == "- to +" || s == "negativeToPositive")
        return MirrorDirection::NegToPos;
    return MirrorDirection::PosToNeg;
}

Color4 AxisColor(MirrorAxis axis) noexcept {
    switch (axis) {
        case MirrorAxis::Y: return OverlayColors::kAxisY;
        case MirrorAxis::Z: return OverlayColors::kAxisZ;
        case MirrorAxis::X:
        default: return OverlayColors::kAxisX;
    }
}

struct MirrorPlaneFrame {
    Vec3 center{};
    Vec3 normal{1.0f, 0.0f, 0.0f};
    Vec3 tangent1{0.0f, 1.0f, 0.0f};
    Vec3 tangent2{0.0f, 0.0f, 1.0f};
    std::array<Vec3, 4> corners{};
    MirrorAxis visualAxis = MirrorAxis::X;
};

bool InvertMat4Double(const Mat4& m, Mat4& outInv) noexcept {
    double a[16];
    for (int i = 0; i < 16; ++i) a[i] = static_cast<double>(m.m[i]);
    double inv[16];
    inv[0] = a[5]*a[10]*a[15] - a[5]*a[11]*a[14] - a[9]*a[6]*a[15] + a[9]*a[7]*a[14] + a[13]*a[6]*a[11] - a[13]*a[7]*a[10];
    inv[4] = -a[4]*a[10]*a[15] + a[4]*a[11]*a[14] + a[8]*a[6]*a[15] - a[8]*a[7]*a[14] - a[12]*a[6]*a[11] + a[12]*a[7]*a[10];
    inv[8] = a[4]*a[9]*a[15] - a[4]*a[11]*a[13] - a[8]*a[5]*a[15] + a[8]*a[7]*a[13] + a[12]*a[5]*a[11] - a[12]*a[7]*a[9];
    inv[12] = -a[4]*a[9]*a[14] + a[4]*a[10]*a[13] + a[8]*a[5]*a[14] - a[8]*a[6]*a[13] - a[12]*a[5]*a[10] + a[12]*a[6]*a[9];
    inv[1] = -a[1]*a[10]*a[15] + a[1]*a[11]*a[14] + a[9]*a[2]*a[15] - a[9]*a[3]*a[14] - a[13]*a[2]*a[11] + a[13]*a[3]*a[10];
    inv[5] = a[0]*a[10]*a[15] - a[0]*a[11]*a[14] - a[8]*a[2]*a[15] + a[8]*a[3]*a[14] + a[12]*a[2]*a[11] - a[12]*a[3]*a[10];
    inv[9] = -a[0]*a[9]*a[15] + a[0]*a[11]*a[13] + a[8]*a[1]*a[15] - a[8]*a[3]*a[13] - a[12]*a[1]*a[11] + a[12]*a[3]*a[9];
    inv[13] = a[0]*a[9]*a[14] - a[0]*a[10]*a[13] - a[8]*a[1]*a[14] + a[8]*a[2]*a[13] + a[12]*a[1]*a[10] - a[12]*a[2]*a[9];
    inv[2] = a[1]*a[6]*a[15] - a[1]*a[7]*a[14] - a[5]*a[2]*a[15] + a[5]*a[3]*a[14] + a[13]*a[2]*a[7] - a[13]*a[3]*a[6];
    inv[6] = -a[0]*a[6]*a[15] + a[0]*a[7]*a[14] + a[4]*a[2]*a[15] - a[4]*a[3]*a[14] - a[12]*a[2]*a[7] + a[12]*a[3]*a[6];
    inv[10] = a[0]*a[5]*a[15] - a[0]*a[7]*a[13] - a[4]*a[1]*a[15] + a[4]*a[3]*a[13] + a[12]*a[1]*a[7] - a[12]*a[3]*a[5];
    inv[14] = -a[0]*a[5]*a[14] + a[0]*a[6]*a[13] + a[4]*a[1]*a[14] - a[4]*a[2]*a[13] - a[12]*a[1]*a[6] + a[12]*a[2]*a[5];
    inv[3] = -a[1]*a[6]*a[11] + a[1]*a[7]*a[10] + a[5]*a[2]*a[11] - a[5]*a[3]*a[10] - a[9]*a[2]*a[7] + a[9]*a[3]*a[6];
    inv[7] = a[0]*a[6]*a[11] - a[0]*a[7]*a[10] - a[4]*a[2]*a[11] + a[4]*a[3]*a[10] + a[8]*a[2]*a[7] - a[8]*a[3]*a[6];
    inv[11] = -a[0]*a[5]*a[11] + a[0]*a[7]*a[9] + a[4]*a[1]*a[11] - a[4]*a[3]*a[9] - a[8]*a[1]*a[7] + a[8]*a[3]*a[5];
    inv[15] = a[0]*a[5]*a[10] - a[0]*a[6]*a[9] - a[4]*a[1]*a[10] + a[4]*a[2]*a[9] + a[8]*a[1]*a[6] - a[8]*a[2]*a[5];
    const double det = a[0]*inv[0] + a[1]*inv[4] + a[2]*inv[8] + a[3]*inv[12];
    if (!std::isfinite(det) || std::fabs(det) < 1e-18)
        return false;
    const double invDet = 1.0 / det;
    for (int i = 0; i < 16; ++i) {
        const float v = static_cast<float>(inv[i] * invDet);
        if (!std::isfinite(v))
            return false;
        outInv.m[i] = v;
    }
    return true;
}

struct MirrorToolState {
    clay::ext::HostContext host{nullptr, nullptr};

    MirrorSpace space = MirrorSpace::Local;
    MirrorAxis axis = MirrorAxis::X;
    MirrorDirection direction = MirrorDirection::PosToNeg;
    float mergeThreshold = 0.001f;

    bool hoverGizmo = false;
    bool cancelRequested = false;

    std::string previewMeshPath;
    bool previewPublished = false;
    bool previewAttempted = false;
    uint64_t previewTopoRev = 0u;
    uint64_t previewPosRev = 0u;
    uint64_t previewAttrRev = 0u;
    MirrorSpace previewSpace = MirrorSpace::Local;
    MirrorAxis previewAxis = MirrorAxis::X;
    MirrorDirection previewDirection = MirrorDirection::PosToNeg;
    float previewMergeThreshold = 0.0f;
    Mat4 previewTransform = Mat4::Identity();

    BBox3 cachedLocalBounds;
    bool hasCachedLocalBounds = false;

    void ClearPreview() {
        if (previewPublished && !previewMeshPath.empty()) {
            clay::ext::MeshEdit meshEdit(host);
            if (meshEdit)
                (void)meshEdit.ClearProceduralPreview(previewMeshPath.c_str());
        }
        previewPublished = false;
        previewMeshPath.clear();
        previewAttempted = false;
        previewTopoRev = 0u;
        previewPosRev = 0u;
        previewAttrRev = 0u;
        previewMergeThreshold = 0.0f;
        hasCachedLocalBounds = false;
        cachedLocalBounds = {};
    }

    Mat4 ReadMeshWorldMatrix(const std::string& meshPath) const {
        clay::ext::Scene scene(host);
        if (scene) {
            if (auto w = scene.GetWorldMatrix(nullptr, meshPath.c_str()))
                return *w;
        }
        return Mat4::Identity();
    }

    static float ComputeMirrorGizmoSize(const ClayViewportCamera& camera, Vec3 pivotWorld) noexcept {
        if (camera.viewport_width <= 0.0f || camera.viewport_height <= 0.0f)
            return 1.0f;
        const float projY = std::fabs(camera.projection_matrix.m[5]);
        if (camera.is_orthographic != CLAY_FALSE) {
            if (camera.ortho_height > 1e-6f)
                return (std::max)(0.001f, camera.ortho_height * 0.125f);
            if (projY > 1e-6f)
                return (std::max)(0.001f, (1.0f / projY) * 0.25f);
            return 1.0f;
        }
        const float dist = clay::ext::Distance(pivotWorld, Vec3(camera.camera_position));
        const float tanHalfFov = projY > 1e-5f ? (1.0f / projY) : 0.41421356f;
        return (std::max)(0.001f, dist * tanHalfFov * 0.25f);
    }

    void EnsurePreview(const clay::ext::ToolHost* toolHostOrNull) {
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        clay::ext::MeshKernels kernels(host);
        if (!sel || !meshEdit || !kernels) {
            ClearPreview();
            return;
        }
        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) {
            ClearPreview();
            return;
        }
        auto snapRes = meshEdit.ReadMeshTopology(meshPath.c_str(), false);
        if (!snapRes || snapRes->Empty()) {
            ClearPreview();
            return;
        }
        const auto& snap = *snapRes;

        if (previewMeshPath != meshPath) {
            ClearPreview();
            previewMeshPath = meshPath;
        }

        BBox3 localBounds;
        for (const Vec3& p : snap.positions)
            localBounds.Expand(p);
        cachedLocalBounds = localBounds;
        hasCachedLocalBounds = localBounds.IsValid();

        const Mat4 meshWorld = ReadMeshWorldMatrix(meshPath);
        const Mat4 transform = (space == MirrorSpace::World) ? meshWorld : Mat4::Identity();
        const bool current =
            previewAttempted &&
            previewTopoRev == snap.topologyRevision &&
            previewPosRev == snap.positionRevision &&
            previewAttrRev == snap.attributeRevision &&
            previewSpace == space &&
            previewAxis == axis &&
            previewDirection == direction &&
            previewMergeThreshold == mergeThreshold &&
            previewTransform == transform;
        if (current) return;

        previewAttempted = true;
        previewTopoRev = snap.topologyRevision;
        previewPosRev = snap.positionRevision;
        previewAttrRev = snap.attributeRevision;
        previewSpace = space;
        previewAxis = axis;
        previewDirection = direction;
        previewMergeThreshold = mergeThreshold;
        previewTransform = transform;

        Mat4 invWorld = Mat4::Identity();
        if (space == MirrorSpace::World && !InvertMat4Double(transform, invWorld)) {
            if (previewPublished) {
                (void)meshEdit.ClearProceduralPreview(meshPath.c_str());
                previewPublished = false;
            }
            if (toolHostOrNull && toolHostOrNull->Valid()) {
                toolHostOrNull->SetStatus("World mirror requires an invertible mesh transform.", CLAY_SEVERITY_WARNING);
            }
            return;
        }

        std::vector<ClayVec3> inputPos;
        inputPos.reserve(snap.positions.size());
        for (const Vec3& p : snap.positions) {
            inputPos.push_back(space == MirrorSpace::World ? transform.TransformPoint(p) : p);
        }

        ClayMeshKernelTopologyInput topoIn{};
        topoIn.struct_size = sizeof(ClayMeshKernelTopologyInput);
        topoIn.positions = inputPos.data();
        topoIn.vertex_count = static_cast<uint64_t>(inputPos.size());
        topoIn.face_vertex_counts = snap.faceVertexCounts.data();
        topoIn.face_count = static_cast<uint64_t>(snap.faceVertexCounts.size());
        topoIn.face_vertex_indices = snap.faceVertexIndices.data();
        topoIn.index_count = static_cast<uint64_t>(snap.faceVertexIndices.size());

        ClayMeshMirrorParams mirrorParams{};
        mirrorParams.struct_size = sizeof(ClayMeshMirrorParams);
        mirrorParams.axis = static_cast<int32_t>(axis);
        mirrorParams.positive_to_negative = (direction == MirrorDirection::PosToNeg) ? CLAY_TRUE : CLAY_FALSE;
        mirrorParams.world_space = CLAY_FALSE;
        mirrorParams.merge_threshold = mergeThreshold;

        auto mirrorRes = kernels.MirrorTopology(topoIn, mirrorParams);
        if (!mirrorRes || mirrorRes->Empty()) {
            if (previewPublished) {
                (void)meshEdit.ClearProceduralPreview(meshPath.c_str());
                previewPublished = false;
            }
            if (toolHostOrNull && toolHostOrNull->Valid()) {
                toolHostOrNull->SetStatus(
                    mirrorRes.Message().empty() ? "Mirror preview failed." : mirrorRes.Message().c_str(),
                    CLAY_SEVERITY_WARNING);
            }
            return;
        }

        const auto& outTopo = *mirrorRes;
        clay::ext::MeshTopologyData localTopo;
        localTopo.positions.reserve(outTopo.positions.size());
        for (const Vec3& p : outTopo.positions) {
            localTopo.positions.push_back(space == MirrorSpace::World ? invWorld.TransformPoint(p) : p);
        }
        localTopo.faceVertexCounts = outTopo.faceVertexCounts;
        localTopo.faceVertexIndices = outTopo.faceVertexIndices;

        auto pubRes = meshEdit.PublishProceduralPreview(meshPath.c_str(), localTopo);
        if (!pubRes) {
            if (previewPublished) {
                (void)meshEdit.ClearProceduralPreview(meshPath.c_str());
                previewPublished = false;
            }
            if (toolHostOrNull && toolHostOrNull->Valid()) {
                toolHostOrNull->SetStatus(
                    pubRes.Message().empty() ? "Mirror preview failed." : pubRes.Message().c_str(),
                    CLAY_SEVERITY_WARNING);
            }
            return;
        }
        previewPublished = true;
    }

    bool BuildMirrorPlaneFrame(MirrorPlaneFrame& frame) const {
        clay::ext::Selection sel(host);
        if (!sel) return false;
        const std::string meshPath = sel.ActiveObject();
        if (meshPath.empty()) return false;

        BBox3 localBounds = cachedLocalBounds;
        if (!hasCachedLocalBounds || meshPath != previewMeshPath) {
            clay::ext::MeshEdit meshEdit(host);
            auto snapRes = meshEdit ? meshEdit.ReadMeshTopology(meshPath.c_str(), false)
                                    : clay::ext::Result<clay::ext::MeshIndexedSnapshot>::Fail(CLAY_ERR_UNSUPPORTED, "");
            if (!snapRes || snapRes->Empty())
                return false;
            localBounds = {};
            for (const Vec3& p : snapRes->positions)
                localBounds.Expand(p);
        }
        if (!localBounds.IsValid()) return false;

        const Mat4 meshToWorld = ReadMeshWorldMatrix(meshPath);
        const bool isWorld = (space == MirrorSpace::World);
        const BBox3 bounds = isWorld ? localBounds.Transformed(meshToWorld) : localBounds;
        if (!bounds.IsValid()) return false;

        Vec3 localCenter = bounds.Center();
        Vec3 localNormal{1.0f, 0.0f, 0.0f};
        Vec3 localTangent1{0.0f, 1.0f, 0.0f};
        Vec3 localTangent2{0.0f, 0.0f, 1.0f};
        float size1 = 0.5f;
        float size2 = 0.5f;
        frame.visualAxis = axis;

        switch (axis) {
            case MirrorAxis::X:
                localCenter.x = 0.0f;
                localNormal = {1.0f, 0.0f, 0.0f};
                localTangent1 = {0.0f, 1.0f, 0.0f};
                localTangent2 = {0.0f, 0.0f, 1.0f};
                size1 = (bounds.max.y - bounds.min.y) * 0.5f * 1.1f;
                size2 = (bounds.max.z - bounds.min.z) * 0.5f * 1.1f;
                break;
            case MirrorAxis::Y:
                localCenter.y = 0.0f;
                localNormal = {0.0f, 1.0f, 0.0f};
                localTangent1 = {1.0f, 0.0f, 0.0f};
                localTangent2 = {0.0f, 0.0f, 1.0f};
                size1 = (bounds.max.x - bounds.min.x) * 0.5f * 1.1f;
                size2 = (bounds.max.z - bounds.min.z) * 0.5f * 1.1f;
                break;
            case MirrorAxis::Z:
                localCenter.z = 0.0f;
                localNormal = {0.0f, 0.0f, 1.0f};
                localTangent1 = {1.0f, 0.0f, 0.0f};
                localTangent2 = {0.0f, 1.0f, 0.0f};
                size1 = (bounds.max.x - bounds.min.x) * 0.5f * 1.1f;
                size2 = (bounds.max.y - bounds.min.y) * 0.5f * 1.1f;
                break;
        }

        size1 = (std::max)(size1, 0.5f);
        size2 = (std::max)(size2, 0.5f);

        const Mat4 xform = isWorld ? Mat4::Identity() : meshToWorld;
        frame.center = xform.TransformPoint(localCenter);
        frame.normal = NormalizeOr(xform.TransformVector(localNormal), localNormal);
        frame.tangent1 = NormalizeOr(xform.TransformVector(localTangent1), localTangent1);
        frame.tangent2 = NormalizeOr(xform.TransformVector(localTangent2), localTangent2);

        const Vec3 localCorners[4] = {
            localCenter + (localTangent1 * -size1) + (localTangent2 * -size2),
            localCenter + (localTangent1 *  size1) + (localTangent2 * -size2),
            localCenter + (localTangent1 *  size1) + (localTangent2 *  size2),
            localCenter + (localTangent1 * -size1) + (localTangent2 *  size2)
        };
        for (int i = 0; i < 4; ++i)
            frame.corners[static_cast<size_t>(i)] = xform.TransformPoint(localCorners[i]);
        return true;
    }

    Vec3 GetCopyToDirection(const MirrorPlaneFrame& frame) const noexcept {
        return (direction == MirrorDirection::PosToNeg) ? (frame.normal * -1.0f) : frame.normal;
    }

    bool PickArrowGizmo(const ClayToolPointerEvent& ev) const {
        MirrorPlaneFrame frame;
        if (!BuildMirrorPlaneFrame(frame)) return false;
        const float size = ComputeMirrorGizmoSize(ev.camera, frame.center);
        const Vec3 axisDir = NormalizeOr(GetCopyToDirection(frame), {1.0f, 0.0f, 0.0f});
        const float axisLen = size * 1.5f;

        if (ev.has_ray != CLAY_FALSE) {
            const Vec3 rayPos(ev.ray.origin);
            const Vec3 rayDir(ev.ray.direction);
            const float threshold = size * 0.15f;
            const Vec3 w = rayPos - frame.center;
            const float a = rayDir.Dot(rayDir);
            const float b = rayDir.Dot(axisDir);
            const float c = axisDir.Dot(axisDir);
            const float d = rayDir.Dot(w);
            const float e = axisDir.Dot(w);
            const float denom = a * c - b * b;
            if (std::fabs(denom) >= 1e-6f && a > 1e-12f) {
                const float minS = size * 0.14f;
                const float s = std::clamp((a * e - b * d) / denom, minS, axisLen);
                const Vec3 closestOnAxis = frame.center + axisDir * s;
                const float t = (closestOnAxis - rayPos).Dot(rayDir) / a;
                if (t >= 0.0f) {
                    const Vec3 closestOnRay = rayPos + rayDir * t;
                    if (clay::ext::Distance(closestOnRay, closestOnAxis) < threshold)
                        return true;
                }
            }
        }

        const Vec3 tip = frame.center + axisDir * axisLen;
        return PickWorldSegment2D(ev.camera, Vec2(ev.viewport_pos), frame.center, tip, 16.0f);
    }

    bool ExecuteMirror(const clay::ext::ToolHost* toolHostOrNull, bool closeTool) {
        clay::ext::Selection sel(host);
        const std::string meshPath = sel ? sel.ActiveObject() : previewMeshPath;
        if (meshPath.empty()) {
            if (toolHostOrNull && toolHostOrNull->Valid())
                toolHostOrNull->SetStatus("No mesh selected.", CLAY_SEVERITY_WARNING);
            return false;
        }

        ClearPreview();

        Json args = Json::Object({
            {"meshId", meshPath},
            {"space", space == MirrorSpace::World ? "world" : "local"},
            {"axis", MirrorAxisToken(axis)},
            {"direction", direction == MirrorDirection::PosToNeg ? "positiveToNegative" : "negativeToPositive"},
            {"mergeThreshold", static_cast<double>(mergeThreshold)}
        });

        std::string err;
        bool ok = false;
        const std::string dumped = args.Dump();
        if (toolHostOrNull && toolHostOrNull->Valid())
            ok = toolHostOrNull->ExecuteCommandJson("mesh.mirror", dumped.c_str(), nullptr, &err);
        else
            ok = ExecuteHostCommandJson(host, "mesh.mirror", dumped, nullptr, &err);

        if (!ok) {
            if (toolHostOrNull && toolHostOrNull->Valid())
                toolHostOrNull->SetStatus(err.empty() ? "Mirror failed." : err.c_str(), CLAY_SEVERITY_ERROR);
            EnsurePreview(toolHostOrNull);
            return false;
        }
        if (closeTool && toolHostOrNull && toolHostOrNull->Valid())
            toolHostOrNull->ActivateTool("select");
        return true;
    }
};

} // namespace

bool RegisterMirrorTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& registry,
                        std::string& outError) {
    clay::ext::ViewportToolSpec<MirrorToolState> spec;
    spec.toolId = "mirror";
    spec.displayName = "Mirror";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 213;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT |
                 CLAY_TOOL_FLAG_STANDARD_APPLY_CANCEL_FOOTER |
                 CLAY_TOOL_FLAG_SOURCE_MESH_EDITING;
    spec.activationIsolationCommandId = "mesh.mirror";
    spec.contextualHelpBody =
        "Previews symmetry across a local or world plane. Click the viewport arrow to flip mirror direction, press Enter to apply, or Escape to cancel.";

    spec.onActivate = [host](MirrorToolState& st, const clay::ext::ToolHost& toolHost) {
        st.host = host;
        GetModelingHost().hotState.lastToolId = "mirror";
        st.hoverGizmo = false;
        st.cancelRequested = false;
        st.ClearPreview();
        clay::ext::Selection sel(host);
        if (sel && sel.Mode() != CLAY_SELECT_OBJECT)
            sel.SetMode(CLAY_SELECT_OBJECT);
        st.EnsurePreview(&toolHost);
    };

    spec.onDeactivate = [](MirrorToolState& st, const clay::ext::ToolHost& toolHost) {
        if (!st.cancelRequested && !st.previewMeshPath.empty())
            (void)st.ExecuteMirror(&toolHost, false);
        st.cancelRequested = false;
        st.hoverGizmo = false;
        st.ClearPreview();
    };

    spec.onSceneWillChange = [](MirrorToolState& st) {
        st.cancelRequested = true;
        st.hoverGizmo = false;
        st.ClearPreview();
    };

    spec.onUpdate = [](MirrorToolState& st, const clay::ext::ToolHost& toolHost) {
        st.EnsurePreview(&toolHost);
    };

    spec.onPointerDown = [](MirrorToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost& toolHost) -> bool {
        if (ev.button != CLAY_MOUSE_LEFT || (ev.modifiers & CLAY_MOD_ALT) != 0u) return false;
        if (!st.PickArrowGizmo(ev))
            return false;
        st.direction = (st.direction == MirrorDirection::PosToNeg)
            ? MirrorDirection::NegToPos
            : MirrorDirection::PosToNeg;
        st.EnsurePreview(&toolHost);
        return true;
    };

    spec.onPointerMove = [](MirrorToolState& st, const ClayToolPointerEvent& ev,
                            const clay::ext::ToolHost&) -> bool {
        st.hoverGizmo = st.PickArrowGizmo(ev);
        return false;
    };

    spec.onKeyDown = [](MirrorToolState& st, ClayKeyCode key, uint32_t,
                        const ClayViewportCamera&,
                        const clay::ext::ToolHost& toolHost) -> bool {
        if (key == CLAY_KEY_ESCAPE) {
            st.hoverGizmo = false;
            st.cancelRequested = true;
            st.ClearPreview();
            toolHost.ActivateTool("select");
            return true;
        }
        if (key == CLAY_KEY_ENTER || key == CLAY_KEY_KP_ENTER) {
            (void)st.ExecuteMirror(&toolHost, true);
            return true;
        }
        return false;
    };

    spec.onDrawOverlay = [](MirrorToolState& st, const ClayViewportCamera& camera,
                            const clay::ext::OverlayDrawer& drawer,
                            const clay::ext::ToolHost&) {
        MirrorPlaneFrame frame;
        if (!st.BuildMirrorPlaneFrame(frame)) return;

        const Vec3& v0 = frame.corners[0];
        const Vec3& v1 = frame.corners[1];
        const Vec3& v2 = frame.corners[2];
        const Vec3& v3 = frame.corners[3];

        const std::vector<Vec3> planeTris = {v0, v1, v2, v0, v2, v3};
        SubmitColoredTriangles(drawer, kMirrorPreviewChannel, planeTris,
                               OverlayColors::kMirrorPlaneFill, "mirror", true);

        const std::vector<Vec3> borderLines = {v0, v1, v1, v2, v2, v3, v3, v0};
        SubmitColoredLines(drawer, kMirrorPreviewChannel, borderLines,
                           OverlayColors::kMirrorPlaneBorder, 2.0f, "mirror");

        const float gizmoLen = MirrorToolState::ComputeMirrorGizmoSize(camera, frame.center) * 1.5f;
        const Vec3 dir = st.GetCopyToDirection(frame);
        const Vec3 tip = frame.center + dir * gizmoLen;
        const Color4 arrowCol = st.hoverGizmo
            ? OverlayColors::kAxisHover
            : AxisColor(frame.visualAxis);
        drawer.Arrow(kMirrorGizmoChannel, frame.center, tip,
                     arrowCol, gizmoLen * 0.24f, gizmoLen * 0.09f,
                     st.hoverGizmo ? 3.5f : 2.5f, "mirror");
    };

    spec.applyToolSession = [](MirrorToolState& st, const clay::ext::ToolHost& toolHost) {
        (void)st.ExecuteMirror(&toolHost, true);
    };

    spec.cancelToolSession = [](MirrorToolState& st, const clay::ext::ToolHost& toolHost) {
        st.hoverGizmo = false;
        st.cancelRequested = true;
        st.ClearPreview();
        toolHost.ActivateTool("select");
    };

    spec.collectOptions = [](const MirrorToolState& st, std::vector<clay::ext::ToolOptionValue>& opts) {
        opts.push_back(MakeEnumOption(
            "space", "Space", st.space == MirrorSpace::World ? "World" : "Local",
            {"Local", "World"}, true,
            "Choose between the mesh's local origin/axes and world origin/axes."));
        opts.push_back(MakeEnumOption(
            "axis", "Axis", MirrorAxisToken(st.axis), {"X", "Y", "Z"}, false,
            "Axis perpendicular to the mirror symmetry plane."));
        opts.push_back(MakeEnumOption(
            "direction", "Direction",
            st.direction == MirrorDirection::PosToNeg ? "+ to -" : "- to +",
            {"+ to -", "- to +"}, false,
            "Side of the mirror plane to copy onto the opposite side."));
        opts.push_back(MakeFloatDragOption(
            "threshold", "Merge Threshold", st.mergeThreshold,
            0.0001f, 0.1f, 0.001f, 0.0005f,
            "Distance threshold for welding vertices along the symmetry seam."));
        opts.push_back(MakeButtonOption("cancel", "Cancel", true, "Discard mirror preview and exit."));
        opts.push_back(MakeButtonOption("apply", "Apply", true, "Apply mirror to the mesh."));
    };

    spec.onOptionChanged = [](MirrorToolState& st, const std::string& id,
                              const ClayToolOptionDesc& val,
                              const clay::ext::ToolHost& toolHost) {
        if (id == "space" && val.string_value) {
            st.space = (std::string_view(val.string_value) == "World")
                ? MirrorSpace::World : MirrorSpace::Local;
            st.EnsurePreview(&toolHost);
        } else if (id == "axis" && val.string_value) {
            st.axis = MirrorAxisFromToken(val.string_value);
            st.EnsurePreview(&toolHost);
        } else if (id == "direction" && val.string_value) {
            st.direction = MirrorDirectionFromToken(val.string_value);
            st.EnsurePreview(&toolHost);
        } else if (id == "threshold" && std::isfinite(val.float_value)) {
            st.mergeThreshold = std::clamp(val.float_value, 0.0001f, 0.1f);
            st.EnsurePreview(&toolHost);
        } else if (id == "apply") {
            (void)st.ExecuteMirror(&toolHost, true);
        } else if (id == "cancel") {
            st.hoverGizmo = false;
            st.cancelRequested = true;
            st.ClearPreview();
            toolHost.ActivateTool("select");
        }
    };

    return registry.RegisterTool(host, std::move(spec), outError);
}

} // namespace clay::mesh_modeling::m1
