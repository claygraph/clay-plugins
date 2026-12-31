#pragma once

#include "RetopoMathTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace clay::retopo {

inline bool HasViewportCamera(const ClayViewportCamera& camera) noexcept {
    return camera.viewport_width > 0.0f && camera.viewport_height > 0.0f;
}

inline CameraState CameraStateFromViewportCamera(const ClayViewportCamera& view) noexcept {
    CameraState cam;
    if (!HasViewportCamera(view))
        return cam;

    const Mat4 V(view.view_matrix);
    const Mat4 P(view.projection_matrix);
    cam.hasExplicitMatrices = true;
    cam.explicitView = V;
    cam.explicitProj = P;
    cam.position = Vec3(view.camera_position);

    const Vec3 up = NormalizeOr({V.m[1], V.m[5], V.m[9]}, {0.0f, 1.0f, 0.0f});
    const Vec3 forward = NormalizeOr({-V.m[2], -V.m[6], -V.m[10]}, {0.0f, 0.0f, -1.0f});
    cam.up = up;
    cam.target = cam.position + forward * 10.0f;
    cam.projection = view.is_orthographic != CLAY_FALSE
        ? CameraProjection::Orthographic
        : CameraProjection::Perspective;

    if (cam.projection == CameraProjection::Orthographic) {
        const float p5 = std::fabs(P.m[5]);
        cam.fovy = p5 > 1.0e-6f ? (1.0f / p5) : 5.0f;
        const float p10 = P.m[10];
        if (std::fabs(p10) > 1.0e-6f) {
            cam.nearClip = (P.m[14] + 1.0f) / p10;
            cam.farClip = (P.m[14] - 1.0f) / p10;
            if (cam.nearClip > cam.farClip) std::swap(cam.nearClip, cam.farClip);
        }
    } else {
        const float p5 = std::fabs(P.m[5]);
        const float tanHalf = p5 > 1.0e-6f ? (1.0f / p5) : 0.41421356f;
        cam.fovy = 2.0f * std::atan(tanHalf) * (180.0f / kPi);
        const float a = P.m[10];
        const float b = P.m[14];
        if (std::fabs(a - 1.0f) > 1.0e-6f && std::fabs(a + 1.0f) > 1.0e-6f) {
            const float n = b / (a - 1.0f);
            const float f = b / (a + 1.0f);
            if (std::isfinite(n) && n > 0.0f) cam.nearClip = n;
            if (std::isfinite(f) && f > cam.nearClip) cam.farClip = f;
        }
    }
    return cam;
}

class RetopoTool;

struct RetopoPluginHost {
    clay::ext::HostContext host{nullptr, nullptr};
    const ClaySceneApi* sceneApi = nullptr;
    const ClayMeshEditApi* meshEditApi = nullptr;
    const ClaySpatialApi* spatialApi = nullptr;
    const ClaySelectionApi* selectionApi = nullptr;
    const ClayOverlayApi* overlayApi = nullptr;
    const ClayUiApi* uiApi = nullptr;
    const ClayToolsApi* toolsApi = nullptr;

    // Active RetopoTool instance pointer (managed by RetopoTool ctor/dtor on UI thread)
    // so Retopo action modals ("retopo.launch" / "retopo.definition") and hot reload can interact directly.
    RetopoTool* activeTool = nullptr;

    // Serialized JSON hot-reload state preserved across ext.reload().
    std::string hotStateJson;

    clay::ext::Scene Scene() const noexcept { return clay::ext::Scene(host); }
    clay::ext::MeshEdit MeshEdit() const noexcept { return clay::ext::MeshEdit(host); }
    clay::ext::Spatial Spatial() const noexcept { return clay::ext::Spatial(host); }
    clay::ext::Selection Selection() const noexcept { return clay::ext::Selection(host); }
};

inline RetopoPluginHost& GetRetopoHost() noexcept {
    static RetopoPluginHost sHost;
    return sHost;
}

} // namespace clay::retopo
