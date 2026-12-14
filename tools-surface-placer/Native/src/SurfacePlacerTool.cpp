/**
 * @file SurfacePlacerTool.cpp
 * @brief Official MIT interactive viewport surface placement tool (clay.tools.surface_placer).
 *
 * Demonstrates clean-room clay.tools.v1: raycasts scene geometry on pointer
 * move/click, draws 3D placement normal indicators via ClayOverlayDrawer, and
 * exposes live tool options (markerRadius, normalOffset, alignToNormal).
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/tools.hpp>

#include <algorithm>
#include <string>
#include <vector>

namespace {

struct PlacedMarker {
    ClayVec3 point{0.0f, 0.0f, 0.0f};
    ClayVec3 normal{0.0f, 1.0f, 0.0f};
    float radius = 0.15f;
};

struct SurfacePlacerState {
    float markerRadius = 0.15f;
    float normalOffset = 0.0f;
    bool alignToNormal = true;
    bool hasHover = false;
    ClayVec3 hoverPoint{0.0f, 0.0f, 0.0f};
    ClayVec3 hoverNormal{0.0f, 1.0f, 0.0f};
    std::string hoverPrim;
    std::vector<PlacedMarker> placed;
};

class SurfacePlacerExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::ViewportToolSpec<SurfacePlacerState> spec;
        spec.toolId = "clay.tools.surface_placer";
        spec.displayName = "Surface Placer";
        spec.category = "Extensions";
        spec.order = 220;

        spec.onPointerMove = [](SurfacePlacerState& st,
                                const ClayToolPointerEvent& ev,
                                const clay::ext::ToolHostContext& toolHost) {
            if (!ev.has_ray) {
                st.hasHover = false;
                return false;
            }
            ClayToolRaycastHit hit{};
            st.hasHover = toolHost.RaycastScene(ev.ray_origin, ev.ray_direction, hit);
            if (st.hasHover) {
                st.hoverNormal = hit.has_normal ? hit.normal : ClayVec3{0.0f, 1.0f, 0.0f};
                st.hoverPoint = clay::ext::math::Add(
                    hit.point, clay::ext::math::Mul(st.hoverNormal, st.normalOffset));
                st.hoverPrim = hit.prim_path;
            }
            return false;
        };

        spec.onPointerDown = [](SurfacePlacerState& st,
                                const ClayToolPointerEvent& ev,
                                const clay::ext::ToolHostContext& toolHost) {
            if (ev.button != 0 || !ev.has_ray)
                return false;
            ClayToolRaycastHit hit{};
            if (!toolHost.RaycastScene(ev.ray_origin, ev.ray_direction, hit))
                return false;
            const ClayVec3 n = hit.has_normal ? hit.normal : ClayVec3{0.0f, 1.0f, 0.0f};
            const ClayVec3 p = clay::ext::math::Add(
                hit.point, clay::ext::math::Mul(n, st.normalOffset));
            st.placed.push_back(PlacedMarker{p, n, st.markerRadius});
            return true;
        };

        spec.onScroll = [](SurfacePlacerState& st, float delta, const clay::ext::ToolHostContext&) {
            st.markerRadius = std::clamp(st.markerRadius * (delta > 0.0f ? 1.1f : 0.9f), 0.02f, 5.0f);
            return false;
        };

        spec.onDrawOverlay = [](SurfacePlacerState& st, const clay::ext::OverlayDrawer& draw) {
            if (st.hasHover) {
                draw.Sphere(st.hoverPoint, st.markerRadius, {0.2f, 0.9f, 1.0f, 1.0f}, 2.0f);
                const ClayVec3 tip = clay::ext::math::Add(
                    st.hoverPoint, clay::ext::math::Mul(st.hoverNormal, st.markerRadius * 2.0f));
                draw.Line(st.hoverPoint, tip, {1.0f, 0.85f, 0.2f, 1.0f}, 2.0f);
            }
            for (const auto& m : st.placed) {
                draw.Sphere(m.point, m.radius, {0.3f, 0.95f, 0.5f, 1.0f}, 1.5f);
                if (st.alignToNormal) {
                    const ClayVec3 tip = clay::ext::math::Add(
                        m.point, clay::ext::math::Mul(m.normal, m.radius * 2.0f));
                    draw.Line(m.point, tip, {0.9f, 0.95f, 0.4f, 1.0f}, 1.5f);
                }
            }
        };

        spec.collectOptions = [](const SurfacePlacerState& st, std::vector<clay::ext::ToolOptionValue>& out) {
            clay::ext::ToolOptionValue r;
            r.id = "markerRadius";
            r.label = "Marker Radius";
            r.kind = CLAY_TOOL_OPT_FLOAT;
            r.floatValue = st.markerRadius;
            r.minValue = 0.02f;
            r.maxValue = 5.0f;
            out.push_back(std::move(r));

            clay::ext::ToolOptionValue off;
            off.id = "normalOffset";
            off.label = "Normal Offset";
            off.kind = CLAY_TOOL_OPT_FLOAT;
            off.floatValue = st.normalOffset;
            off.minValue = -2.0f;
            off.maxValue = 2.0f;
            out.push_back(std::move(off));

            clay::ext::ToolOptionValue align;
            align.id = "alignToNormal";
            align.label = "Align To Surface Normal";
            align.kind = CLAY_TOOL_OPT_TOGGLE;
            align.boolValue = st.alignToNormal;
            out.push_back(std::move(align));

            clay::ext::ToolOptionValue clearBtn;
            clearBtn.id = "clearMarkers";
            clearBtn.label = "Clear Markers";
            clearBtn.kind = CLAY_TOOL_OPT_BUTTON;
            out.push_back(std::move(clearBtn));
        };

        spec.onOptionChanged = [](SurfacePlacerState& st,
                                  const std::string& id,
                                  const ClayToolOptionDesc& val,
                                  const clay::ext::ToolHostContext&) {
            if (id == "markerRadius")
                st.markerRadius = std::clamp(val.float_value, 0.02f, 5.0f);
            else if (id == "normalOffset")
                st.normalOffset = std::clamp(val.float_value, -2.0f, 2.0f);
            else if (id == "alignToNormal")
                st.alignToNormal = val.bool_value != 0;
            else if (id == "clearMarkers")
                st.placed.clear();
        };

        if (!tools_.Register(host, std::move(spec), error))
            return false;
        host.LogInfo("Loaded official MIT clay.tools.surface_placer.");
        return true;
    }

    void Shutdown() override { tools_.Clear(); }

private:
    clay::ext::ToolsRegistryHandle tools_;
};

} // namespace

CLAY_REGISTER_EXTENSION(SurfacePlacerExtension)
