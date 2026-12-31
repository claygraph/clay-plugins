#include "m1/ExtrudeOperation.h"
#include "m1/M1InternalTools.h"

#include <string>

namespace clay::mesh_modeling::m1 {

namespace {

struct ExtrudeToolState {};

} // namespace

bool RegisterExtrudeToolAndShiftDrag(const clay::ext::HostContext& host,
                                     clay::ext::ToolsRegistry& registry,
                                     std::string& outError) {
    clay::ext::ViewportToolSpec<ExtrudeToolState> spec;
    spec.toolId = "extrude";
    spec.displayName = "Extrude";
    spec.category = "MeshEditing";
    spec.domainId = "scene3d";
    spec.order = 200;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT | CLAY_TOOL_FLAG_REQUIRES_COMPONENT_SELECTION;
    spec.contextualHelpBody =
        "Extrudes selected faces or boundary edges and hands off to the Move tool "
        "for live placement, inset, and divisions editing.";

    spec.isAvailable = [](const ClayUiSelectionSnapshotView& snap) -> bool {
        if (!snap.active_prim_path || !*snap.active_prim_path)
            return false;
        const bool isFace = snap.selection_mode == CLAY_SELECT_FACE && snap.face_count > 0u;
        const bool isEdge = snap.selection_mode == CLAY_SELECT_EDGE && snap.edge_count > 0u;
        return isFace || isEdge;
    };

    spec.onActivate = [host](ExtrudeToolState&, const clay::ext::ToolHost& toolHost) {
        GetModelingHost().hotState.lastToolId = "extrude";
        if (toolHost.IsEditOperationActive() && !toolHost.AcceptEditOperation())
            return;

        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        if (!sel || !meshEdit) {
            toolHost.ActivateTool("select");
            return;
        }

        const std::string meshPath = sel.ActiveObject();
        const ClaySelectionMode mode = sel.Mode();
        if (meshPath.empty() || (mode != CLAY_SELECT_FACE && mode != CLAY_SELECT_EDGE)) {
            toolHost.SetStatus("Select mesh faces or boundary edges to extrude.", CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str());
        if (!editRes) {
            const std::string displayErr = ExtractReadableError(editRes.Message());
            toolHost.SetStatus(
                displayErr.empty() ? "Select mesh faces or boundary edges to extrude." : displayErr.c_str(),
                CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("select");
            return;
        }

        ExtrudeSourceData source;
        ExtrudeEditFrame frame;
        std::string captureErr;
        if (!CaptureExtrudeSource(host, meshPath, mode, source, frame, captureErr)) {
            if (!captureErr.empty())
                toolHost.SetStatus(captureErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("move");
            return;
        }

        Vec3 hostPivot{};
        Quat hostPlane = Quat::Identity();
        Quat hostNormal = Quat::Identity();
        if (!toolHost.PrepareEditOperationFrame("move", hostPivot, hostPlane, hostNormal)) {
            toolHost.SetStatus("The selected components do not support extrusion transforms.", CLAY_SEVERITY_WARNING);
            return;
        }
        frame.pivotWorld = hostPivot;
        frame.planeWorld = hostPlane.Normalized();
        frame.normalWorld = hostNormal.Normalized();

        std::string opErr;
        if (!StartExtrudeEditOperation(host, toolHost, meshPath, std::move(source), frame, opErr)) {
            if (!opErr.empty())
                toolHost.SetStatus(opErr.c_str(), CLAY_SEVERITY_WARNING);
            toolHost.ActivateTool("move");
            return;
        }

        toolHost.ActivateTool("move");
    };

    if (!registry.RegisterTool(host, std::move(spec), outError))
        return false;

    clay::ext::TransformShiftDragHandlerSpec shiftDrag;
    shiftDrag.handlerId = "clay.mesh_modeling.extrude_shift_drag";
    shiftDrag.order = 0;
    shiftDrag.selectionModeMask =
        CLAY_SHIFT_DRAG_MODE_MASK_FACE | CLAY_SHIFT_DRAG_MODE_MASK_EDGE;
    shiftDrag.tryStartOperation =
        [host](const ClayTransformShiftDragRequest& req,
               const clay::ext::ToolHost& toolHost) -> ClayTransformShiftDragResult {
        clay::ext::Selection sel(host);
        clay::ext::MeshEdit meshEdit(host);
        if (!sel || !meshEdit)
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        const ClaySelectionMode initialMode = sel.Mode();
        if (initialMode != CLAY_SELECT_FACE && initialMode != CLAY_SELECT_EDGE)
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        std::string meshPath = (req.active_prim_path && *req.active_prim_path)
            ? std::string(req.active_prim_path)
            : sel.ActiveObject();
        if (meshPath.empty())
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        if (sel.SelectedComponents(initialMode, meshPath.c_str()).empty())
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        if (toolHost.IsEditOperationActive() && !toolHost.AcceptEditOperation())
            return CLAY_SHIFT_DRAG_FAILED;

        const ClaySelectionMode mode = sel.Mode();
        if (mode != CLAY_SELECT_FACE && mode != CLAY_SELECT_EDGE)
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        meshPath = sel.ActiveObject();
        if (meshPath.empty() || sel.SelectedComponents(mode, meshPath.c_str()).empty())
            return CLAY_SHIFT_DRAG_NOT_APPLICABLE;

        auto editRes = meshEdit.EnsureMeshEditable(meshPath.c_str());
        if (!editRes) {
            const std::string displayErr = ExtractReadableError(editRes.Message());
            if (!displayErr.empty())
                toolHost.SetStatus(displayErr.c_str(), CLAY_SEVERITY_WARNING);
            return CLAY_SHIFT_DRAG_FAILED;
        }

        ExtrudeSourceData source;
        ExtrudeEditFrame computedFrame;
        std::string captureErr;
        if (!CaptureExtrudeSource(host, meshPath, mode, source, computedFrame, captureErr)) {
            if (!captureErr.empty())
                toolHost.SetStatus(captureErr.c_str(), CLAY_SEVERITY_WARNING);
            return CLAY_SHIFT_DRAG_FAILED;
        }

        ExtrudeEditFrame frame;
        frame.pivotWorld = Vec3(req.pivot_world);
        frame.planeWorld = Quat(req.plane_orientation_world).Normalized();
        frame.normalWorld = Quat(req.normal_orientation_world).Normalized();

        std::string opErr;
        if (!StartExtrudeEditOperation(host, toolHost, meshPath, std::move(source), frame, opErr)) {
            if (!opErr.empty())
                toolHost.SetStatus(opErr.c_str(), CLAY_SEVERITY_WARNING);
            return CLAY_SHIFT_DRAG_FAILED;
        }
        return CLAY_SHIFT_DRAG_STARTED;
    };

    return registry.RegisterTransformShiftDragHandler(host, std::move(shiftDrag), outError);
}

} // namespace clay::mesh_modeling::m1
