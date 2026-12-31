#include "SurfaceTools.h"

#include "SurfaceJson.h"
#include "SurfaceKernelBridge.h"
#include "SurfaceTypes.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace clay::surface_modeling {
namespace {

using clay::ext::Color4;
using clay::ext::Json;
using clay::ext::OverlayDrawer;
using clay::ext::ToolHost;
using clay::ext::ToolOptionValue;

constexpr size_t kPreviewTriangleBudget = 200000u;
constexpr size_t kPreviewLineBudget = 500000u;
constexpr float kSweepCircleRadius = 100.0f;
constexpr float kSweepRectangleWidth = 200.0f;
constexpr float kSweepRectangleHeight = 150.0f;
constexpr float kSweepRibbonWidth = 200.0f;
constexpr float kSweepDistanceDragSpeed = 1.0f;
constexpr float kAngleDragSpeed = 1.0f;
constexpr float kDirectionDragSpeed = 0.01f;
constexpr float kScaleDragSpeed = 0.01f;
constexpr float kDivisionDragSpeed = 1.0f;

constexpr const char* kPreviewWireChannel = "surface_modeling.preview";
constexpr const char* kPreviewFillChannel = "surface_modeling.preview.fill";

enum class SurfaceToolKind : uint8_t {
    Revolve,
    Loft,
    Sweep,
    ExtrudeCurve,
};

CurveRailSource ObjectSource(const CurveRailSnapshot& snapshot) {
    CurveRailSource source;
    source.value = CurveObjectRailSource{snapshot.sourceId, std::nullopt};
    return source;
}

Vec3 ClosedPolygonNormal(const std::vector<Vec3>& points) {
    Vec3 normal{};
    for (size_t index = 0; index < points.size(); ++index) {
        const Vec3 current = points[index];
        const Vec3 next = points[(index + 1u) % points.size()];
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }
    return normal.Normalized();
}

Vec3 RotateAroundAxis(Vec3 value, Vec3 axis, float radians) {
    const Vec3 unitAxis = axis.Normalized();
    const float cosine = std::cos(radians);
    const float sine = std::sin(radians);
    return value * cosine + unitAxis.Cross(value) * sine +
           unitAxis * (unitAxis.Dot(value) * (1.0f - cosine));
}

Vec3 InitialSweepTangent(const CurveRailSnapshot& rail) {
    if (rail.controlPoints.size() < 2u)
        return Vec3::UnitZ();
    Vec3 tangent = rail.closed && rail.controlPoints.size() > 2u
        ? rail.controlPoints[1] - rail.controlPoints.back()
        : rail.controlPoints[1] - rail.controlPoints[0];
    if (tangent.LengthSq() < 1.0e-12f)
        tangent = Vec3::UnitZ();
    return tangent.Normalized();
}

Vec3 AutomaticSweepUp(Vec3 tangent) {
    auto project = [&](Vec3 value) {
        return (value - tangent * value.Dot(tangent)).Normalized();
    };
    Vec3 up = project(Vec3::UnitY());
    if (up.LengthSq() < 0.5f) {
        const Vec3 seed = std::abs(tangent.x) < 0.8f ? Vec3::UnitX() : Vec3::UnitY();
        up = project(seed);
    }
    return up;
}

RevolveDirectionalAxis DefaultDirectionalAxis(RevolveAxisSpace space) {
    RevolveDirectionalAxis axis;
    axis.space = space;
    axis.direction = RevolveCardinalAxis::Y;
    axis.anchor.mode = RevolveAxisAnchorMode::NearestEndpoint;
    return axis;
}

const char* CardinalAxisLabel(RevolveCardinalAxis axis) noexcept {
    switch (axis) {
        case RevolveCardinalAxis::X: return "X";
        case RevolveCardinalAxis::Y: return "Y";
        case RevolveCardinalAxis::Z: return "Z";
    }
    return "Y";
}

const char* AnchorLabel(RevolveAxisAnchorMode anchor) noexcept {
    switch (anchor) {
        case RevolveAxisAnchorMode::NearestEndpoint: return "Auto (Nearest End)";
        case RevolveAxisAnchorMode::CurveOrigin: return "Curve Origin";
        case RevolveAxisAnchorMode::BoundsCenter: return "Bounds Center";
        case RevolveAxisAnchorMode::StartPoint: return "Start Point";
        case RevolveAxisAnchorMode::EndPoint: return "End Point";
        case RevolveAxisAnchorMode::Point: return "Custom Point";
    }
    return "Auto (Nearest End)";
}

Color4 PreviewSurfaceColor(Vec3 normal) {
    const Vec3 keyLight = Vec3{0.35f, 0.75f, 0.56f}.Normalized();
    const Vec3 fillLight = Vec3{-0.65f, 0.2f, 0.73f}.Normalized();
    normal = normal.Normalized();
    const float brightness = std::clamp(
        0.42f + 0.46f * std::max(0.0f, -normal.Dot(keyLight)) +
            0.16f * std::max(0.0f, -normal.Dot(fillLight)),
        0.35f, 1.0f);
    auto channel = [&](float value) {
        const int byteVal = std::clamp(static_cast<int>(std::lround(value * brightness)), 0, 255);
        return static_cast<float>(byteVal) / 255.0f;
    };
    return {channel(130.0f), channel(220.0f), channel(255.0f), 190.0f / 255.0f};
}

Vec3 PreviewFaceNormal(const IndexedMeshData& mesh, const std::vector<uint32_t>& face) {
    Vec3 normal{};
    for (size_t corner = 0; corner < face.size(); ++corner) {
        const Vec3 current = mesh.points[face[corner]];
        const Vec3 next = mesh.points[face[(corner + 1u) % face.size()]];
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }
    return normal.Normalized();
}

std::vector<ClayOverlayTriangleVertex> BuildPreviewTriangles(
    const IndexedMeshData& mesh,
    size_t triangleBudget) {
    std::vector<ClayOverlayTriangleVertex> triangles;
    triangles.reserve(std::min<size_t>(triangleBudget * 3u, 600000u));
    size_t emitted = 0u;
    for (size_t faceIndex = 0; faceIndex < mesh.faces.size() && emitted < triangleBudget; ++faceIndex) {
        const auto& face = mesh.faces[faceIndex];
        if (face.size() < 3u)
            continue;
        const Vec3 fallbackNormal = PreviewFaceNormal(mesh, face);
        const bool hasCornerNormals =
            faceIndex < mesh.faceVaryingNormals.size() &&
            mesh.faceVaryingNormals[faceIndex].size() == face.size();
        auto appendCorner = [&](size_t corner) {
            const Vec3 normal = hasCornerNormals
                ? mesh.faceVaryingNormals[faceIndex][corner]
                : fallbackNormal;
            ClayOverlayTriangleVertex v{};
            v.position = mesh.points[face[corner]];
            // Zero normal preserves pre-shaded RGBA verbatim (alpha = 190/255).
            v.normal = {0.0f, 0.0f, 0.0f};
            v.color = PreviewSurfaceColor(normal);
            triangles.push_back(v);
        };
        for (size_t corner = 1u; corner + 1u < face.size() && emitted < triangleBudget;
             ++corner, ++emitted) {
            appendCorner(0u);
            appendCorner(corner);
            appendCorner(corner + 1u);
        }
    }
    return triangles;
}

ToolOptionValue MakeLabel(std::string id, std::string label) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_LABEL;
    return opt;
}

ToolOptionValue MakeButton(std::string id, std::string label, bool enabled = true, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_BUTTON;
    opt.enabled = enabled;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeToggle(std::string id, std::string label, bool val, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_TOGGLE;
    opt.boolValue = val;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeText(std::string id, std::string label, std::string val, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_TEXT;
    opt.stringValue = std::move(val);
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeFloatField(std::string id, std::string label, float val, float defVal,
                               float dragSpeed, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_FLOAT;
    opt.floatValue = val;
    opt.defaultValue = defVal;
    opt.dragSpeed = dragSpeed;
    opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT |
                      CLAY_TOOL_OPT_FLAG_NO_CLAMP_MIN |
                      CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeFloatDrag(std::string id, std::string label, float val, float minVal,
                              float maxVal, float defVal, float dragSpeed, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_FLOAT;
    opt.floatValue = val;
    opt.minValue = minVal;
    opt.maxValue = maxVal;
    opt.defaultValue = defVal;
    opt.dragSpeed = dragSpeed;
    opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeFloatDragMin(std::string id, std::string label, float val, float minVal,
                                 float defVal, float dragSpeed, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_FLOAT;
    opt.floatValue = val;
    opt.minValue = minVal;
    opt.maxValue = minVal + 1.0f;
    opt.defaultValue = defVal;
    opt.dragSpeed = dragSpeed;
    opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT | CLAY_TOOL_OPT_FLAG_NO_CLAMP_MAX;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeIntDrag(std::string id, std::string label, int32_t val, int32_t minVal,
                            int32_t maxVal, int32_t defVal, float dragSpeed, std::string tooltip = {}) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_INT;
    opt.intValue = val;
    opt.minValue = static_cast<float>(minVal);
    opt.maxValue = static_cast<float>(maxVal);
    opt.defaultValue = static_cast<float>(defVal);
    opt.dragSpeed = dragSpeed;
    opt.optionFlags = CLAY_TOOL_OPT_FLAG_HAS_DEFAULT;
    opt.tooltip = std::move(tooltip);
    return opt;
}

ToolOptionValue MakeEnum(std::string id, std::string label, std::string val,
                         std::vector<std::string> choices, std::string tooltip = {},
                         uint32_t flags = 0u) {
    ToolOptionValue opt;
    opt.id = std::move(id);
    opt.label = std::move(label);
    opt.kind = CLAY_TOOL_OPT_ENUM;
    opt.stringValue = std::move(val);
    opt.enumOptions = std::move(choices);
    opt.tooltip = std::move(tooltip);
    opt.optionFlags = flags;
    return opt;
}

struct SurfaceToolState {
    SurfaceToolKind kind = SurfaceToolKind::Revolve;
    std::string displayName;
    bool active = false;
    bool sourceInvalidated = false;
    std::shared_ptr<SurfaceToolsHotState> hotState;

    RevolveRequest revolve;
    LoftRequest loft;
    SweepRequest sweep;
    ExtrudeCurveRequest extrude;

    std::vector<CurveRailSnapshot> snapshots;
    std::vector<std::string> snapshotLabels;
    size_t sweepRailIndex = 0u;
    size_t sweepProfileIndex = 0u;
    float sweepProfileRotationDegrees = 0.0f;

    SurfaceGenerationResult preview;
    std::vector<ClayOverlayTriangleVertex> previewTriangles;

    void SyncHotState() const {
        if (!hotState) return;
        switch (kind) {
            case SurfaceToolKind::Revolve:
                hotState->revolve = revolve;
                hotState->hasRevolve = true;
                break;
            case SurfaceToolKind::Loft:
                hotState->loft = loft;
                hotState->hasLoft = true;
                break;
            case SurfaceToolKind::Sweep:
                hotState->sweep = sweep;
                hotState->sweepProfileRotationDegrees = sweepProfileRotationDegrees;
                hotState->hasSweep = true;
                break;
            case SurfaceToolKind::ExtrudeCurve:
                hotState->extrude = extrude;
                hotState->hasExtrude = true;
                break;
        }
    }

    size_t SweepSnapshotIndexForLabel(const std::string& label) const {
        const auto it = std::find(snapshotLabels.begin(), snapshotLabels.end(), label);
        return it == snapshotLabels.end()
            ? snapshots.size()
            : static_cast<size_t>(std::distance(snapshotLabels.begin(), it));
    }

    void RefreshSweepInitialUp() {
        if (snapshots.empty() || sweepRailIndex >= snapshots.size())
            return;
        const Vec3 tangent = InitialSweepTangent(snapshots[sweepRailIndex]);
        const Vec3 automaticUp = AutomaticSweepUp(tangent);
        sweep.initialUp = RotateAroundAxis(
            automaticUp, tangent, sweepProfileRotationDegrees * kPi / 180.0f);
    }

    void RefreshSweepSources() {
        if (snapshots.empty() || sweepRailIndex >= snapshots.size())
            return;
        sweep.path = ObjectSource(snapshots[sweepRailIndex]);
        if (auto* profile = std::get_if<SweepRailProfile>(&sweep.profile.value)) {
            if (sweepProfileIndex < snapshots.size())
                profile->rail = ObjectSource(snapshots[sweepProfileIndex]);
        }
        RefreshSweepInitialUp();
    }

    void RebuildPreview(const clay::ext::HostContext& host, const ToolHost& toolHost) {
        if (!active)
            return;
        SurfaceGenerationResult next;
        switch (kind) {
            case SurfaceToolKind::Revolve:
                if (!snapshots.empty())
                    next = GenerateRevolve(host, nullptr, revolve, snapshots[0]);
                break;
            case SurfaceToolKind::Loft:
                next = GenerateLoft(host, nullptr, loft, snapshots);
                break;
            case SurfaceToolKind::Sweep:
                if (sweepRailIndex >= snapshots.size())
                    break;
                if (std::holds_alternative<SweepRailProfile>(sweep.profile.value)) {
                    if (sweepProfileIndex >= snapshots.size())
                        break;
                    next = GenerateSweep(host, nullptr, sweep,
                                         snapshots[sweepRailIndex],
                                         snapshots[sweepProfileIndex]);
                } else {
                    next = GenerateSweep(host, nullptr, sweep,
                                         snapshots[sweepRailIndex], std::nullopt);
                }
                break;
            case SurfaceToolKind::ExtrudeCurve:
                if (!snapshots.empty())
                    next = GenerateExtrudeCurve(host, nullptr, extrude, snapshots[0]);
                break;
        }
        const auto replaceStart = std::chrono::steady_clock::now();
        preview = std::move(next);
        previewTriangles.clear();
        if (preview.success) {
            previewTriangles = BuildPreviewTriangles(preview.mesh, kPreviewTriangleBudget);
        }
        preview.evidence.performance.previewReplacementMilliseconds =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - replaceStart).count();
        if (!preview.success && !preview.evidence.diagnostics.empty()) {
            toolHost.SetStatus(
                preview.evidence.diagnostics.front().message.c_str(),
                CLAY_SEVERITY_WARNING);
        }
    }

    void Activate(const clay::ext::HostContext& host, const ToolHost& toolHost) {
        preview = {};
        previewTriangles.clear();
        snapshots.clear();
        snapshotLabels.clear();
        active = false;
        sourceInvalidated = false;

        clay::ext::Selection selection(host);
        if (!selection) {
            toolHost.SetStatus("Selection service unavailable.", CLAY_SEVERITY_WARNING);
            return;
        }
        selection.SetMode(CLAY_SELECT_OBJECT);

        std::vector<std::string> selected = selection.SelectedObjects();
        std::vector<std::string> ordered;
        if (kind == SurfaceToolKind::Loft || kind == SurfaceToolKind::Sweep) {
            ordered = std::move(selected);
        } else {
            const std::string activeId = selection.ActiveObject();
            if (!activeId.empty() &&
                std::find(selected.begin(), selected.end(), activeId) != selected.end()) {
                ordered.push_back(activeId);
            }
            for (const std::string& id : selected) {
                if (id != activeId)
                    ordered.push_back(id);
            }
        }

        for (const std::string& id : ordered) {
            CurveRailSnapshot snap;
            std::string label;
            SurfaceDiagnostic diag;
            if (!ReadCurveObjectSnapshot(host, nullptr, id, std::nullopt,
                                         "/selection", snap, label, diag)) {
                toolHost.SetStatus(
                    diag.code == "curve_not_found"
                        ? "Surface tools require CurveObject selections."
                        : diag.message.c_str(),
                    CLAY_SEVERITY_WARNING);
                return;
            }
            snapshots.push_back(std::move(snap));
            snapshotLabels.push_back(std::move(label));
        }

        const std::vector<std::string> baseLabels = snapshotLabels;
        for (size_t i = 0; i < snapshotLabels.size(); ++i) {
            if (std::count(baseLabels.begin(), baseLabels.end(), baseLabels[i]) > 1)
                snapshotLabels[i] += " (" + snapshots[i].sourceId + ")";
        }

        const bool validCount =
            (kind == SurfaceToolKind::Revolve && snapshots.size() == 1u) ||
            (kind == SurfaceToolKind::ExtrudeCurve && snapshots.size() == 1u) ||
            (kind == SurfaceToolKind::Loft && snapshots.size() >= 2u) ||
            (kind == SurfaceToolKind::Sweep && !snapshots.empty());
        if (!validCount) {
            toolHost.SetStatus("Selection no longer satisfies this surface tool.",
                               CLAY_SEVERITY_WARNING);
            return;
        }

        if (kind == SurfaceToolKind::Revolve) {
            revolve = {};
            revolve.profile = ObjectSource(snapshots[0]);
            revolve.profileSampling = {CurveRailSamplingMode::UniformCount, 24u, 0.0f, 4096u};
            revolve.radialSegments = 32u;
            const bool usableOpenEnds = !snapshots[0].closed &&
                snapshots[0].controlPoints.size() >= 2u &&
                (snapshots[0].controlPoints.back() - snapshots[0].controlPoints.front()).LengthSq() > 1.0e-12f;
            if (!usableOpenEnds) {
                RevolveDirectionalAxis axis = DefaultDirectionalAxis(RevolveAxisSpace::Local);
                axis.anchor.mode = RevolveAxisAnchorMode::CurveOrigin;
                revolve.axis.value = axis;
            }
            if (hotState && hotState->restoreRevolve && hotState->hasRevolve) {
                hotState->restoreRevolve = false;
                RevolveRequest restored = hotState->revolve;
                restored.profile = revolve.profile;
                revolve = std::move(restored);
            }
        } else if (kind == SurfaceToolKind::Loft) {
            loft = {};
            loft.sections.clear();
            for (const CurveRailSnapshot& snap : snapshots)
                loft.sections.push_back({ObjectSource(snap), false, 0u});
            loft.sectionSampling = {CurveRailSamplingMode::UniformCount, 8u, 0.0f, 4096u};
            loft.spansPerPair = 3u;
            loft.correspondence = LoftCorrespondenceMode::Automatic;
            if (hotState && hotState->restoreLoft && hotState->hasLoft) {
                hotState->restoreLoft = false;
                loft.sectionSampling = hotState->loft.sectionSampling;
                loft.spansPerPair = hotState->loft.spansPerPair;
                loft.longitudinalInterpolation = hotState->loft.longitudinalInterpolation;
                loft.correspondence = hotState->loft.correspondence;
                loft.capStart = hotState->loft.capStart;
                loft.capEnd = hotState->loft.capEnd;
                loft.output.generateUVs = hotState->loft.output.generateUVs;
            }
        } else if (kind == SurfaceToolKind::Sweep) {
            sweep = {};
            sweepRailIndex = 0u;
            sweepProfileIndex = snapshots.size() > 1u ? 1u : 0u;
            sweepProfileRotationDegrees = 0.0f;
            sweep.path = ObjectSource(snapshots[sweepRailIndex]);
            sweep.pathSampling = {CurveRailSamplingMode::UniformCount, 32u, 0.0f, 4096u};
            if (snapshots.size() > 1u) {
                SweepRailProfile profile;
                profile.rail = ObjectSource(snapshots[sweepProfileIndex]);
                profile.sampling = {CurveRailSamplingMode::UniformCount, 16u, 0.0f, 4096u};
                sweep.profile.value = std::move(profile);
            } else {
                sweep.profile.value = SweepCircleProfile{kSweepCircleRadius, 16u};
            }
            if (hotState && hotState->restoreSweep && hotState->hasSweep) {
                hotState->restoreSweep = false;
                sweep.pathSampling = hotState->sweep.pathSampling;
                sweep.twistDegrees = hotState->sweep.twistDegrees;
                sweep.startScale = hotState->sweep.startScale;
                sweep.endScale = hotState->sweep.endScale;
                sweep.capStart = hotState->sweep.capStart;
                sweep.capEnd = hotState->sweep.capEnd;
                sweep.weldClosedPath = hotState->sweep.weldClosedPath;
                sweep.output.generateUVs = hotState->sweep.output.generateUVs;
                sweepProfileRotationDegrees = hotState->sweepProfileRotationDegrees;
                if (!std::holds_alternative<SweepRailProfile>(hotState->sweep.profile.value)) {
                    sweep.profile = hotState->sweep.profile;
                }
            }
            RefreshSweepInitialUp();
        } else {
            extrude = {};
            extrude.profile = ObjectSource(snapshots[0]);
            extrude.profileSampling.mode = CurveRailSamplingMode::ControlPoints;
            Vec3 normal = ClosedPolygonNormal(snapshots[0].controlPoints);
            if (normal.LengthSq() < 0.5f)
                normal = Vec3::UnitZ();
            extrude.direction = normal;
            extrude.distance = 1.0f;
            extrude.output.name = "Extrude Curve";
            if (hotState && hotState->restoreExtrude && hotState->hasExtrude) {
                hotState->restoreExtrude = false;
                extrude.distance = hotState->extrude.distance;
                extrude.sideSubdivisions = hotState->extrude.sideSubdivisions;
                extrude.direction = hotState->extrude.direction;
                extrude.capStart = hotState->extrude.capStart;
                extrude.capEnd = hotState->extrude.capEnd;
                extrude.output = hotState->extrude.output;
            }
        }

        active = true;
        SyncHotState();
        RebuildPreview(host, toolHost);
    }

    void Deactivate() {
        preview = {};
        previewTriangles.clear();
        snapshots.clear();
        snapshotLabels.clear();
        active = false;
        sourceInvalidated = false;
    }

    void Update(const clay::ext::HostContext& host, const ToolHost& toolHost) {
        if (!active || sourceInvalidated)
            return;
        for (const CurveRailSnapshot& captured : snapshots) {
            CurveRailSnapshot current;
            std::string ignoredName;
            SurfaceDiagnostic ignoredDiag;
            if (!ReadCurveObjectSnapshot(host, nullptr, captured.sourceId,
                                         std::nullopt, "/selection",
                                         current, ignoredName, ignoredDiag) ||
                current.valueHash != captured.valueHash) {
                sourceInvalidated = true;
                break;
            }
        }
        if (sourceInvalidated) {
            preview = {};
            previewTriangles.clear();
            toolHost.SetStatus(
                "A captured curve changed. Re-open the tool to refresh its preview.",
                CLAY_SEVERITY_WARNING);
        }
    }

    void Apply(const ToolHost& toolHost) {
        if (!active || sourceInvalidated || !preview.success)
            return;
        const char* command = nullptr;
        Json args;
        switch (kind) {
            case SurfaceToolKind::Revolve:
                command = "mesh.revolve";
                args = EncodeRevolveRequest(revolve);
                break;
            case SurfaceToolKind::Loft:
                command = "mesh.loft";
                args = EncodeLoftRequest(loft);
                break;
            case SurfaceToolKind::Sweep:
                command = "mesh.sweep";
                args = EncodeSweepRequest(sweep);
                break;
            case SurfaceToolKind::ExtrudeCurve:
                command = "mesh.extrudeCurve";
                args = EncodeExtrudeCurveRequest(extrude);
                break;
        }
        const std::string argsJson = args.Dump();
        std::string resultJson;
        std::string errMsg;
        if (!toolHost.ExecuteCommandJson(command, argsJson.c_str(), &resultJson, &errMsg)) {
            toolHost.SetStatus(
                errMsg.empty() ? "Surface generation failed" : errMsg.c_str(),
                CLAY_SEVERITY_WARNING);
            return;
        }
        toolHost.ActivateTool("select");
    }

    void Cancel(const ToolHost& toolHost) {
        preview = {};
        previewTriangles.clear();
        active = false;
        toolHost.ActivateTool("select");
    }

    void CollectOptions(std::vector<ToolOptionValue>& options) const {
        const std::string& outputName = extrude.output.name;
        auto addSection = [&](std::string id, std::string label) {
            options.push_back(MakeLabel(std::move(id), std::move(label)));
        };

        if (kind == SurfaceToolKind::Revolve) {
            addSection("section.sweep", "Sweep");
            options.push_back(MakeFloatField(
                "startAngle", "Start Angle", revolve.startAngleDegrees,
                0.0f, kAngleDragSpeed,
                "Starting rotation around the revolve axis, in degrees."));
            options.push_back(MakeFloatDrag(
                "sweepAngle", "Sweep Angle", revolve.sweepAngleDegrees,
                -360.0f, 360.0f, 360.0f, kAngleDragSpeed,
                "Signed angle swept around the revolve axis; 360 degrees closes the surface."));
            options.push_back(MakeToggle(
                "weld", "Weld Full Sweep", revolve.weldFullSweep,
                "Merge the first and last radial rows when the sweep forms a full turn."));

            addSection("section.divisions", "Divisions");
            options.push_back(MakeIntDrag(
                "radialSegments", "Radial Divisions",
                static_cast<int32_t>(revolve.radialSegments), 3, 4096, 32,
                kDivisionDragSpeed,
                "Number of polygon divisions around the revolve axis."));
            options.push_back(MakeEnum(
                "profileMode", "Profile Mode",
                revolve.profileSampling.mode == CurveRailSamplingMode::ControlPoints
                    ? "Exact" : "Resampled",
                {"Resampled", "Exact"},
                "Exact uses the selected Linear curve's authored CVs; Resampled evaluates a uniform number of profile divisions."));
            if (revolve.profileSampling.mode != CurveRailSamplingMode::ControlPoints) {
                options.push_back(MakeIntDrag(
                    "profileSamples", "Profile Divisions",
                    static_cast<int32_t>(revolve.profileSampling.count),
                    2, 4096, 24, kDivisionDragSpeed,
                    "Number of uniformly evaluated divisions along the selected profile curve."));
            }

            addSection("section.axis", "Axis");
            const char* axisSource = "Open Ends";
            if (const auto* directional = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value)) {
                axisSource = directional->space == RevolveAxisSpace::Local ? "Local" : "Global";
            } else if (std::holds_alternative<RevolveExplicitAxis>(revolve.axis.value)) {
                axisSource = "Custom";
            }
            options.push_back(MakeEnum(
                "axisSource", "Axis Source", axisSource,
                {"Open Ends", "Local", "Global", "Custom"},
                "Derive the revolve axis from the open profile endpoints, a local or global direction, or an exact custom line."));

            if (const auto* directional = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value)) {
                const auto* cardinal = std::get_if<RevolveCardinalAxis>(&directional->direction);
                options.push_back(MakeEnum(
                    "axisDirection", "Direction",
                    cardinal ? CardinalAxisLabel(*cardinal) : "Custom",
                    {"X", "Y", "Z", "Custom"},
                    directional->space == RevolveAxisSpace::Local
                        ? "Direction expressed in the selected curve's local reference frame."
                        : "Direction expressed in world space."));
                if (const auto* vector = std::get_if<Vec3>(&directional->direction)) {
                    options.push_back(MakeFloatField(
                        "axisVectorX", "Vector X", vector->x, 0.0f, kDirectionDragSpeed,
                        "X component of the directional axis vector."));
                    options.push_back(MakeFloatField(
                        "axisVectorY", "Vector Y", vector->y, 1.0f, kDirectionDragSpeed,
                        "Y component of the directional axis vector."));
                    options.push_back(MakeFloatField(
                        "axisVectorZ", "Vector Z", vector->z, 0.0f, kDirectionDragSpeed,
                        "Z component of the directional axis vector."));
                }
                options.push_back(MakeEnum(
                    "axisAnchor", "Anchor",
                    AnchorLabel(directional->anchor.mode),
                    {"Auto (Nearest End)", "Curve Origin", "Bounds Center",
                     "Start Point", "End Point", "Custom Point"},
                    "Point through which the parallel axis passes. Auto chooses the endpoint nearest the reference axis."));
                if (directional->anchor.mode == RevolveAxisAnchorMode::Point) {
                    options.push_back(MakeFloatField(
                        "axisAnchorX", "Anchor X", directional->anchor.point.x,
                        0.0f, kSweepDistanceDragSpeed,
                        "World-space X coordinate of the custom anchor point."));
                    options.push_back(MakeFloatField(
                        "axisAnchorY", "Anchor Y", directional->anchor.point.y,
                        0.0f, kSweepDistanceDragSpeed,
                        "World-space Y coordinate of the custom anchor point."));
                    options.push_back(MakeFloatField(
                        "axisAnchorZ", "Anchor Z", directional->anchor.point.z,
                        0.0f, kSweepDistanceDragSpeed,
                        "World-space Z coordinate of the custom anchor point."));
                }
            } else if (const auto* explicitAxis = std::get_if<RevolveExplicitAxis>(&revolve.axis.value)) {
                options.push_back(MakeFloatField(
                    "axisOriginX", "Origin X", explicitAxis->origin.x, 0.0f,
                    kSweepDistanceDragSpeed, "World-space X coordinate of the exact axis origin."));
                options.push_back(MakeFloatField(
                    "axisOriginY", "Origin Y", explicitAxis->origin.y, 0.0f,
                    kSweepDistanceDragSpeed, "World-space Y coordinate of the exact axis origin."));
                options.push_back(MakeFloatField(
                    "axisOriginZ", "Origin Z", explicitAxis->origin.z, 0.0f,
                    kSweepDistanceDragSpeed, "World-space Z coordinate of the exact axis origin."));
                options.push_back(MakeFloatField(
                    "axisVectorX", "Direction X", explicitAxis->direction.x, 0.0f,
                    kDirectionDragSpeed, "World-space X component of the exact axis direction."));
                options.push_back(MakeFloatField(
                    "axisVectorY", "Direction Y", explicitAxis->direction.y, 1.0f,
                    kDirectionDragSpeed, "World-space Y component of the exact axis direction."));
                options.push_back(MakeFloatField(
                    "axisVectorZ", "Direction Z", explicitAxis->direction.z, 0.0f,
                    kDirectionDragSpeed, "World-space Z component of the exact axis direction."));
            }

            options.push_back(MakeToggle(
                "flipAxis", "Flip Axis", revolve.axis.flip,
                "Reverse the resolved axis direction without changing its origin."));

            addSection("section.capGeometry", "Cap Geometry");
            options.push_back(MakeToggle(
                "capStart", "Cap Profile Start", revolve.capProfileStart,
                "Create a cap from the first point of the profile to the revolve axis."));
            options.push_back(MakeToggle(
                "capEnd", "Cap Profile End", revolve.capProfileEnd,
                "Create a cap from the last point of the profile to the revolve axis."));
        } else if (kind == SurfaceToolKind::Loft) {
            addSection("section.divisions", "Divisions");
            options.push_back(MakeEnum(
                "profileMode", "Profile Mode",
                loft.sectionSampling.mode == CurveRailSamplingMode::ControlPoints ? "Exact" : "Resampled",
                {"Resampled", "Exact"},
                "Exact uses every selected Linear section's authored CVs; all sections must have matching CV counts. Resampled evaluates a shared uniform count."));
            if (loft.sectionSampling.mode != CurveRailSamplingMode::ControlPoints) {
                options.push_back(MakeIntDrag(
                    "sectionSamples", "Section Divisions",
                    static_cast<int32_t>(loft.sectionSampling.count),
                    3, 4096, 8, kDivisionDragSpeed,
                    "Number of uniformly evaluated divisions around every selected section curve."));
            }
            options.push_back(MakeIntDrag(
                "spans", "Span Divisions",
                static_cast<int32_t>(loft.spansPerPair), 1, 4096, 3, kDivisionDragSpeed,
                "Number of polygon divisions between each adjacent pair of sections."));
            options.push_back(MakeEnum(
                "longitudinalInterpolation", "Interpolation",
                loft.longitudinalInterpolation == CurveRailInterpolation::Linear ? "Linear" : "Catmull-Rom",
                {"Linear", "Catmull-Rom"},
                "Linear connects sections with straight spans. Catmull-Rom interpolates smoothly through the sections; increase Span Divisions to resolve the curvature.",
                CLAY_TOOL_OPT_FLAG_SEGMENTED));

            addSection("section.direction", "Direction");
            options.push_back(MakeEnum(
                "correspondence", "Correspondence",
                loft.correspondence == LoftCorrespondenceMode::Automatic ? "Automatic" : "Explicit",
                {"Automatic", "Explicit"},
                "Automatic finds section direction and seam alignment. Explicit uses each Reverse and Seam Offset value exactly."));
            for (size_t i = 0; i < loft.sections.size(); ++i) {
                options.push_back(MakeToggle(
                    "reverse" + std::to_string(i),
                    "Reverse Section " + std::to_string(i + 1u),
                    loft.sections[i].reverse,
                    "Reverse this section's curve direction before correspondence is resolved."));
                options.push_back(MakeIntDrag(
                    "seam" + std::to_string(i),
                    "Seam Offset " + std::to_string(i + 1u),
                    static_cast<int32_t>(loft.sections[i].seamOffset),
                    0, 4095, 0, kDivisionDragSpeed,
                    "Rotate the evaluated start point around this section. This affects closed sections only."));
            }

            addSection("section.capGeometry", "Cap Geometry");
            options.push_back(MakeToggle(
                "capStart", "Cap Start", loft.capStart,
                "Create a polygon cap on the first selected section when the sections are closed."));
            options.push_back(MakeToggle(
                "capEnd", "Cap End", loft.capEnd,
                "Create a polygon cap on the last selected section when the sections are closed."));
        } else if (kind == SurfaceToolKind::Sweep) {
            const SweepProfileKind profileKind = sweep.profile.Kind();
            const std::string profileKindName =
                profileKind == SweepProfileKind::Rail ? "Curve"
                : profileKind == SweepProfileKind::Circle ? "Circle"
                : profileKind == SweepProfileKind::Rectangle ? "Rectangle"
                                                             : "Ribbon";
            options.push_back(MakeEnum(
                "sweepRail", "Rail",
                sweepRailIndex < snapshotLabels.size() ? snapshotLabels[sweepRailIndex] : std::string{},
                snapshotLabels,
                "Curve that defines the path and transport direction for the sweep.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            if (profileKind == SweepProfileKind::Rail) {
                options.push_back(MakeEnum(
                    "sweepProfileCurve", "Profile",
                    sweepProfileIndex < snapshotLabels.size() ? snapshotLabels[sweepProfileIndex] : std::string{},
                    snapshotLabels,
                    "Curve that defines the authored sweep cross-section and exact starting interface.",
                    CLAY_TOOL_OPT_FLAG_NO_PERSIST));
            }

            addSection("section.profile", "Profile");
            std::vector<std::string> profileKinds;
            if (snapshots.size() > 1u)
                profileKinds.push_back("Curve");
            profileKinds.insert(profileKinds.end(), {"Circle", "Rectangle", "Ribbon"});
            options.push_back(MakeEnum(
                "profileKind", "Profile Type", profileKindName, std::move(profileKinds),
                "Cross-section transported along the rail; Curve uses the selected Profile curve as an exact starting interface.",
                CLAY_TOOL_OPT_FLAG_NO_PERSIST));

            if (const auto* rail = std::get_if<SweepRailProfile>(&sweep.profile.value)) {
                options.push_back(MakeEnum(
                    "profileMode", "Profile Mode",
                    rail->sampling.mode == CurveRailSamplingMode::ControlPoints ? "Exact" : "Resampled",
                    {"Resampled", "Exact"},
                    "Exact preserves the selected Linear profile's authored CVs; Resampled evaluates a uniform number of profile divisions."));
            } else if (const auto* circle = std::get_if<SweepCircleProfile>(&sweep.profile.value)) {
                options.push_back(MakeFloatDragMin(
                    "circleRadius", "Radius", circle->radius, 0.0001f,
                    kSweepCircleRadius, kSweepDistanceDragSpeed,
                    "Radius of the generated circular profile."));
            } else if (const auto* rect = std::get_if<SweepRectangleProfile>(&sweep.profile.value)) {
                options.push_back(MakeFloatDragMin(
                    "rectangleWidth", "Width", rect->width, 0.0001f,
                    kSweepRectangleWidth, kSweepDistanceDragSpeed,
                    "Width of the generated rectangular profile."));
                options.push_back(MakeFloatDragMin(
                    "rectangleHeight", "Height", rect->height, 0.0001f,
                    kSweepRectangleHeight, kSweepDistanceDragSpeed,
                    "Height of the generated rectangular profile."));
            } else if (const auto* ribbon = std::get_if<SweepRibbonProfile>(&sweep.profile.value)) {
                options.push_back(MakeFloatDragMin(
                    "ribbonWidth", "Width", ribbon->width, 0.0001f,
                    kSweepRibbonWidth, kSweepDistanceDragSpeed,
                    "Width of the generated ribbon profile."));
            }

            addSection("section.divisions", "Divisions");
            options.push_back(MakeIntDrag(
                "pathSamples", "Path Divisions",
                static_cast<int32_t>(sweep.pathSampling.count), 2, 4096, 32,
                kDivisionDragSpeed,
                "Number of evaluated divisions along the captured path curve."));
            if (const auto* rail = std::get_if<SweepRailProfile>(&sweep.profile.value)) {
                if (rail->sampling.mode != CurveRailSamplingMode::ControlPoints) {
                    options.push_back(MakeIntDrag(
                        "profileSamples", "Profile Divisions",
                        static_cast<int32_t>(rail->sampling.count), 2, 4096, 16,
                        kDivisionDragSpeed,
                        "Number of uniformly evaluated divisions around the selected profile curve."));
                }
            } else if (const auto* circle = std::get_if<SweepCircleProfile>(&sweep.profile.value)) {
                options.push_back(MakeIntDrag(
                    "circleSegments", "Circle Divisions",
                    static_cast<int32_t>(circle->segments), 3, 4096, 16,
                    kDivisionDragSpeed,
                    "Number of polygon divisions around the circular profile."));
            } else if (const auto* rect = std::get_if<SweepRectangleProfile>(&sweep.profile.value)) {
                options.push_back(MakeIntDrag(
                    "rectangleWidthSubdivisions", "Width Divisions",
                    static_cast<int32_t>(rect->widthSubdivisions), 1, 1024, 1,
                    kDivisionDragSpeed,
                    "Number of polygon divisions across each horizontal profile edge."));
                options.push_back(MakeIntDrag(
                    "rectangleHeightSubdivisions", "Height Divisions",
                    static_cast<int32_t>(rect->heightSubdivisions), 1, 1024, 1,
                    kDivisionDragSpeed,
                    "Number of polygon divisions across each vertical profile edge."));
            } else if (const auto* ribbon = std::get_if<SweepRibbonProfile>(&sweep.profile.value)) {
                options.push_back(MakeIntDrag(
                    "ribbonSubdivisions", "Ribbon Divisions",
                    static_cast<int32_t>(ribbon->subdivisions), 1, 4096, 1,
                    kDivisionDragSpeed,
                    "Number of polygon divisions across the ribbon width."));
            }

            addSection("section.shape", "Shape");
            options.push_back(MakeFloatField(
                "twist", "Twist", sweep.twistDegrees, 0.0f, kAngleDragSpeed,
                "Total twist applied from the start to the end of the path, in degrees."));
            if (profileKind != SweepProfileKind::Rail) {
                options.push_back(MakeFloatDragMin(
                    "startScale", "Start Scale", sweep.startScale, 0.0001f, 1.0f,
                    kScaleDragSpeed,
                    "Generated profile scale at the beginning of the path."));
            }
            options.push_back(MakeFloatDragMin(
                "endScale", "End Scale", sweep.endScale, 0.0001f, 1.0f,
                kScaleDragSpeed,
                profileKind == SweepProfileKind::Rail
                    ? "Scale of the transported profile shape at the path end; the profile-to-rail offset is preserved."
                    : "Profile scale at the end of the path."));

            if (profileKind != SweepProfileKind::Rail) {
                addSection("section.orientation", "Orientation");
                options.push_back(MakeFloatField(
                    "profileRotation", "Profile Rotation",
                    sweepProfileRotationDegrees, 0.0f, kAngleDragSpeed,
                    "Rotate the generated profile around the rail's starting tangent before parallel transport, in degrees."));
            }

            addSection("section.capGeometry", "Cap Geometry");
            options.push_back(MakeToggle(
                "capStart", "Cap Start", sweep.capStart,
                "Create a polygon cap at the beginning of an open sweep."));
            options.push_back(MakeToggle(
                "capEnd", "Cap End", sweep.capEnd,
                "Create a polygon cap at the end of an open sweep."));
            options.push_back(MakeToggle(
                "weld", "Weld Closed Path", sweep.weldClosedPath,
                "Merge the first and last path rows when the captured path is closed."));
        } else {
            options.push_back(MakeText("outputName", "Output Name", outputName));
            options.push_back(MakeFloatField(
                "distance", "Distance", extrude.distance, 1.0f, kSweepDistanceDragSpeed));
            options.push_back(MakeIntDrag(
                "sideSubdivisions", "Side Subdivisions",
                static_cast<int32_t>(extrude.sideSubdivisions), 1, 4096, 1, kDivisionDragSpeed));
            options.push_back(MakeFloatField(
                "directionX", "Direction X", extrude.direction.x, 0.0f, kDirectionDragSpeed));
            options.push_back(MakeFloatField(
                "directionY", "Direction Y", extrude.direction.y, 0.0f, kDirectionDragSpeed));
            options.push_back(MakeFloatField(
                "directionZ", "Direction Z", extrude.direction.z, 0.0f, kDirectionDragSpeed));
            options.push_back(MakeToggle("capStart", "Cap Start", extrude.capStart));
            options.push_back(MakeToggle("capEnd", "Cap End", extrude.capEnd));
        }

        const bool genUvs =
            kind == SurfaceToolKind::Revolve ? revolve.output.generateUVs
            : kind == SurfaceToolKind::Loft ? loft.output.generateUVs
            : kind == SurfaceToolKind::Sweep ? sweep.output.generateUVs
                                             : extrude.output.generateUVs;
        std::string uvTooltip;
        if (kind != SurfaceToolKind::ExtrudeCurve) {
            addSection("section.uvs", "UVs");
            if (kind == SurfaceToolKind::Revolve)
                uvTooltip = "Generate face-varying UV coordinates across the revolved surface.";
            else if (kind == SurfaceToolKind::Loft)
                uvTooltip = "Generate face-varying UV coordinates across the lofted surface.";
            else
                uvTooltip = "Generate face-varying UV coordinates across the swept surface.";
        }
        options.push_back(MakeToggle("generateUVs", "Generate UVs", genUvs, std::move(uvTooltip)));

        const bool applyEnabled = preview.success && !sourceInvalidated &&
            (kind != SurfaceToolKind::ExtrudeCurve || !outputName.empty());
        if (kind != SurfaceToolKind::ExtrudeCurve) {
            std::string applyTooltip;
            if (!preview.success && !sourceInvalidated && !preview.evidence.diagnostics.empty()) {
                applyTooltip = "Cannot apply: " + preview.evidence.diagnostics.front().message;
            } else {
                applyTooltip = "Create the " + displayName + " mesh and exit the tool.";
            }
            std::string cancelTooltip =
                "Discard the " + displayName + " preview without creating a mesh.";
            options.push_back(MakeButton("cancel", "Cancel (Escape)", true, std::move(cancelTooltip)));
            options.push_back(MakeButton("apply", "Apply (Enter)", applyEnabled, std::move(applyTooltip)));
        } else {
            options.push_back(MakeButton("apply", "Apply (Enter)", applyEnabled));
            options.push_back(MakeButton("cancel", "Cancel (Escape)", true));
        }
    }

    void OnOptionChanged(const clay::ext::HostContext& host,
                         const std::string& id,
                         const ClayToolOptionDesc& value,
                         const ToolHost& toolHost) {
        if (id == "apply") { Apply(toolHost); return; }
        if (id == "cancel") { Cancel(toolHost); return; }
        if (!active || sourceInvalidated)
            return;
        const std::string strVal = value.string_value ? std::string(value.string_value) : std::string{};
        const bool boolVal = value.bool_value != CLAY_FALSE;

        if (id == "outputName") {
            if (kind != SurfaceToolKind::ExtrudeCurve)
                return;
            extrude.output.name = strVal.substr(0, 128);
            SyncHotState();
            RebuildPreview(host, toolHost);
            return;
        }

        if (kind == SurfaceToolKind::Revolve) {
            if (id == "startAngle") revolve.startAngleDegrees = value.float_value;
            else if (id == "sweepAngle") revolve.sweepAngleDegrees = value.float_value;
            else if (id == "radialSegments") revolve.radialSegments = static_cast<size_t>(std::max(3, value.int_value));
            else if (id == "profileMode") {
                revolve.profileSampling.mode = strVal == "Exact"
                    ? CurveRailSamplingMode::ControlPoints
                    : CurveRailSamplingMode::UniformCount;
            } else if (id == "profileSamples") revolve.profileSampling.count = static_cast<size_t>(std::max(2, value.int_value));
            else if (id == "axisSource") {
                if (strVal == "Open Ends") {
                    revolve.axis.value = RevolveOpenEndsAxis{};
                } else if (strVal == "Custom") {
                    RevolveExplicitAxis axis;
                    if (preview.evidence.resolvedRevolveAxis) {
                        axis.origin = preview.evidence.resolvedRevolveAxis->origin;
                        axis.direction = preview.evidence.resolvedRevolveAxis->direction;
                    }
                    revolve.axis.value = axis;
                    revolve.axis.flip = false;
                } else {
                    const RevolveAxisSpace space = strVal == "Local"
                        ? RevolveAxisSpace::Local : RevolveAxisSpace::Global;
                    if (auto* axis = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value))
                        axis->space = space;
                    else
                        revolve.axis.value = DefaultDirectionalAxis(space);
                }
            } else if (id == "axisDirection") {
                if (auto* axis = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value)) {
                    if (strVal == "X") axis->direction = RevolveCardinalAxis::X;
                    else if (strVal == "Y") axis->direction = RevolveCardinalAxis::Y;
                    else if (strVal == "Z") axis->direction = RevolveCardinalAxis::Z;
                    else if (const auto* cardinal = std::get_if<RevolveCardinalAxis>(&axis->direction)) {
                        axis->direction = *cardinal == RevolveCardinalAxis::X
                            ? Vec3::UnitX()
                            : *cardinal == RevolveCardinalAxis::Y ? Vec3::UnitY() : Vec3::UnitZ();
                    }
                }
            } else if (id == "axisAnchor") {
                if (auto* axis = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value)) {
                    if (strVal == "Curve Origin") axis->anchor.mode = RevolveAxisAnchorMode::CurveOrigin;
                    else if (strVal == "Bounds Center") axis->anchor.mode = RevolveAxisAnchorMode::BoundsCenter;
                    else if (strVal == "Start Point") axis->anchor.mode = RevolveAxisAnchorMode::StartPoint;
                    else if (strVal == "End Point") axis->anchor.mode = RevolveAxisAnchorMode::EndPoint;
                    else if (strVal == "Custom Point") axis->anchor.mode = RevolveAxisAnchorMode::Point;
                    else axis->anchor.mode = RevolveAxisAnchorMode::NearestEndpoint;
                }
            } else if (id == "axisOriginX") {
                if (auto* axis = std::get_if<RevolveExplicitAxis>(&revolve.axis.value)) axis->origin.x = value.float_value;
            } else if (id == "axisOriginY") {
                if (auto* axis = std::get_if<RevolveExplicitAxis>(&revolve.axis.value)) axis->origin.y = value.float_value;
            } else if (id == "axisOriginZ") {
                if (auto* axis = std::get_if<RevolveExplicitAxis>(&revolve.axis.value)) axis->origin.z = value.float_value;
            } else if (id == "axisVectorX" || id == "axisVectorY" || id == "axisVectorZ") {
                Vec3* vector = nullptr;
                if (auto* explicitAxis = std::get_if<RevolveExplicitAxis>(&revolve.axis.value))
                    vector = &explicitAxis->direction;
                else if (auto* directionalAxis = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value))
                    vector = std::get_if<Vec3>(&directionalAxis->direction);
                if (vector) {
                    if (id == "axisVectorX") vector->x = value.float_value;
                    else if (id == "axisVectorY") vector->y = value.float_value;
                    else vector->z = value.float_value;
                }
            } else if (id == "axisAnchorX" || id == "axisAnchorY" || id == "axisAnchorZ") {
                if (auto* axis = std::get_if<RevolveDirectionalAxis>(&revolve.axis.value)) {
                    if (id == "axisAnchorX") axis->anchor.point.x = value.float_value;
                    else if (id == "axisAnchorY") axis->anchor.point.y = value.float_value;
                    else axis->anchor.point.z = value.float_value;
                }
            } else if (id == "flipAxis") revolve.axis.flip = boolVal;
            else if (id == "capStart") revolve.capProfileStart = boolVal;
            else if (id == "capEnd") revolve.capProfileEnd = boolVal;
            else if (id == "weld") revolve.weldFullSweep = boolVal;
            else if (id == "generateUVs") revolve.output.generateUVs = boolVal;
        } else if (kind == SurfaceToolKind::Loft) {
            if (id == "profileMode") {
                loft.sectionSampling.mode = strVal == "Exact"
                    ? CurveRailSamplingMode::ControlPoints
                    : CurveRailSamplingMode::UniformCount;
            } else if (id == "sectionSamples") loft.sectionSampling.count = static_cast<size_t>(std::max(3, value.int_value));
            else if (id == "spans") loft.spansPerPair = static_cast<size_t>(std::max(1, value.int_value));
            else if (id == "longitudinalInterpolation") {
                loft.longitudinalInterpolation = strVal == "Catmull-Rom"
                    ? CurveRailInterpolation::CatmullRom
                    : CurveRailInterpolation::Linear;
            } else if (id == "correspondence") {
                loft.correspondence = strVal == "Automatic"
                    ? LoftCorrespondenceMode::Automatic
                    : LoftCorrespondenceMode::Explicit;
            } else if (id == "capStart") loft.capStart = boolVal;
            else if (id == "capEnd") loft.capEnd = boolVal;
            else if (id == "generateUVs") loft.output.generateUVs = boolVal;
            else {
                for (size_t i = 0; i < loft.sections.size(); ++i) {
                    if (id == "reverse" + std::to_string(i)) { loft.sections[i].reverse = boolVal; break; }
                    if (id == "seam" + std::to_string(i)) {
                        loft.sections[i].seamOffset = static_cast<size_t>(std::max(0, value.int_value));
                        break;
                    }
                }
            }
        } else if (kind == SurfaceToolKind::Sweep) {
            if (id == "sweepRail") {
                const size_t selected = SweepSnapshotIndexForLabel(strVal);
                if (selected < snapshots.size()) {
                    if (std::holds_alternative<SweepRailProfile>(sweep.profile.value) &&
                        selected == sweepProfileIndex && sweepRailIndex != sweepProfileIndex) {
                        std::swap(sweepRailIndex, sweepProfileIndex);
                    } else {
                        sweepRailIndex = selected;
                    }
                    RefreshSweepSources();
                }
            } else if (id == "sweepProfileCurve") {
                const size_t selected = SweepSnapshotIndexForLabel(strVal);
                if (selected < snapshots.size()) {
                    if (selected == sweepRailIndex && sweepRailIndex != sweepProfileIndex)
                        std::swap(sweepRailIndex, sweepProfileIndex);
                    else
                        sweepProfileIndex = selected;
                    RefreshSweepSources();
                }
            } else if (id == "profileKind") {
                if (strVal == "Curve" && snapshots.size() > 1u) {
                    if (sweepProfileIndex == sweepRailIndex) {
                        for (size_t i = 0; i < snapshots.size(); ++i) {
                            if (i != sweepRailIndex) { sweepProfileIndex = i; break; }
                        }
                    }
                    SweepRailProfile profile;
                    profile.rail = ObjectSource(snapshots[sweepProfileIndex]);
                    profile.sampling = {CurveRailSamplingMode::UniformCount, 16u, 0.0f, 4096u};
                    sweep.profile.value = std::move(profile);
                } else if (strVal == "Rectangle") {
                    SweepRectangleProfile profile;
                    profile.width = kSweepRectangleWidth;
                    profile.height = kSweepRectangleHeight;
                    sweep.profile.value = profile;
                } else if (strVal == "Ribbon") {
                    SweepRibbonProfile profile;
                    profile.width = kSweepRibbonWidth;
                    sweep.profile.value = profile;
                } else {
                    SweepCircleProfile profile;
                    profile.radius = kSweepCircleRadius;
                    sweep.profile.value = profile;
                }
            } else if (id == "pathSamples") {
                sweep.pathSampling.count = static_cast<size_t>(std::max(2, value.int_value));
            } else if (id == "profileMode") {
                if (auto* profile = std::get_if<SweepRailProfile>(&sweep.profile.value)) {
                    profile->sampling.mode = strVal == "Exact"
                        ? CurveRailSamplingMode::ControlPoints
                        : CurveRailSamplingMode::UniformCount;
                }
            } else if (id == "profileSamples") {
                if (auto* profile = std::get_if<SweepRailProfile>(&sweep.profile.value))
                    profile->sampling.count = static_cast<size_t>(std::max(2, value.int_value));
            } else if (id == "circleRadius") {
                if (auto* profile = std::get_if<SweepCircleProfile>(&sweep.profile.value))
                    profile->radius = value.float_value;
            } else if (id == "circleSegments") {
                if (auto* profile = std::get_if<SweepCircleProfile>(&sweep.profile.value))
                    profile->segments = static_cast<size_t>(std::max(3, value.int_value));
            } else if (id == "rectangleWidth") {
                if (auto* profile = std::get_if<SweepRectangleProfile>(&sweep.profile.value))
                    profile->width = value.float_value;
            } else if (id == "rectangleHeight") {
                if (auto* profile = std::get_if<SweepRectangleProfile>(&sweep.profile.value))
                    profile->height = value.float_value;
            } else if (id == "rectangleWidthSubdivisions") {
                if (auto* profile = std::get_if<SweepRectangleProfile>(&sweep.profile.value))
                    profile->widthSubdivisions = static_cast<size_t>(std::max(1, value.int_value));
            } else if (id == "rectangleHeightSubdivisions") {
                if (auto* profile = std::get_if<SweepRectangleProfile>(&sweep.profile.value))
                    profile->heightSubdivisions = static_cast<size_t>(std::max(1, value.int_value));
            } else if (id == "ribbonWidth") {
                if (auto* profile = std::get_if<SweepRibbonProfile>(&sweep.profile.value))
                    profile->width = value.float_value;
            } else if (id == "ribbonSubdivisions") {
                if (auto* profile = std::get_if<SweepRibbonProfile>(&sweep.profile.value))
                    profile->subdivisions = static_cast<size_t>(std::max(1, value.int_value));
            } else if (id == "twist") sweep.twistDegrees = value.float_value;
            else if (id == "startScale") sweep.startScale = value.float_value;
            else if (id == "endScale") sweep.endScale = value.float_value;
            else if (id == "profileRotation") {
                sweepProfileRotationDegrees = value.float_value;
                RefreshSweepInitialUp();
            } else if (id == "capStart") sweep.capStart = boolVal;
            else if (id == "capEnd") sweep.capEnd = boolVal;
            else if (id == "weld") sweep.weldClosedPath = boolVal;
            else if (id == "generateUVs") sweep.output.generateUVs = boolVal;
        } else {
            if (id == "distance") extrude.distance = value.float_value;
            else if (id == "sideSubdivisions") extrude.sideSubdivisions = static_cast<size_t>(std::max(1, value.int_value));
            else if (id == "directionX") extrude.direction.x = value.float_value;
            else if (id == "directionY") extrude.direction.y = value.float_value;
            else if (id == "directionZ") extrude.direction.z = value.float_value;
            else if (id == "capStart") extrude.capStart = boolVal;
            else if (id == "capEnd") extrude.capEnd = boolVal;
            else if (id == "generateUVs") extrude.output.generateUVs = boolVal;
        }

        SyncHotState();
        RebuildPreview(host, toolHost);
    }

    void DrawOverlay(const OverlayDrawer& drawer) const {
        if (!active)
            return;
        const bool showSurface = preview.success && !preview.mesh.faces.empty();
        const bool showAxis = kind == SurfaceToolKind::Revolve &&
                              preview.evidence.resolvedRevolveAxis.has_value();
        if (!showSurface && !showAxis)
            return;

        if (!previewTriangles.empty()) {
            drawer.Triangles(
                kPreviewFillChannel, previewTriangles,
                /*writeDepth=*/true, /*depthBias=*/0.0f,
                "surface_modeling.tool");
        }

        size_t emittedLines = 0u;
        if (showAxis) {
            const auto& axis = *preview.evidence.resolvedRevolveAxis;
            float extent = 1.0f;
            const auto& extentPoints = preview.mesh.points.empty() && !snapshots.empty()
                ? snapshots.front().controlPoints : preview.mesh.points;
            for (const Vec3 pt : extentPoints)
                extent = std::max(extent, (pt - axis.origin).Length());
            extent *= 1.2f;

            const Color4 axisColor{1.0f, 190.0f / 255.0f, 55.0f / 255.0f, 235.0f / 255.0f};
            drawer.Line(kPreviewWireChannel,
                        axis.origin - axis.direction * extent,
                        axis.origin + axis.direction * extent,
                        axisColor, 2.5f, "surface_modeling.axis");
            drawer.Point(kPreviewWireChannel,
                         axis.origin, axisColor, 8.0f,
                         CLAY_OVERLAY_POINT_CIRCLE, "surface_modeling.axis");
            drawer.Arrow(kPreviewWireChannel,
                         axis.origin,
                         axis.origin + axis.direction * (extent * 0.65f),
                         axisColor, extent * 0.12f, extent * 0.045f,
                         2.5f, "surface_modeling.axis");
            emittedLines += 6u;
        }

        if (showSurface) {
            const Color4 wireColor{22.0f / 255.0f, 62.0f / 255.0f, 128.0f / 255.0f, 235.0f / 255.0f};
            for (const auto& face : preview.mesh.faces) {
                for (size_t corner = 0; corner < face.size(); ++corner) {
                    if (emittedLines >= kPreviewLineBudget)
                        return;
                    const uint32_t a = face[corner];
                    const uint32_t b = face[(corner + 1u) % face.size()];
                    if (a < preview.mesh.points.size() && b < preview.mesh.points.size()) {
                        drawer.Line(kPreviewWireChannel,
                                    preview.mesh.points[a],
                                    preview.mesh.points[b],
                                    wireColor, 1.5f, "surface_modeling.tool");
                        ++emittedLines;
                    }
                }
            }
        }
    }
};

bool RegisterOneSurfaceTool(const clay::ext::HostContext& host,
                            clay::ext::ToolsRegistry& tools,
                            const std::shared_ptr<SurfaceToolsHotState>& hotState,
                            SurfaceToolKind kind,
                            const char* toolId,
                            const char* displayName,
                            const char* isolationCommandId,
                            int32_t order,
                            std::string& error) {
    clay::ext::ViewportToolSpec<SurfaceToolState> spec;
    spec.toolId = toolId;
    spec.displayName = displayName;
    spec.category = "Curves";
    spec.domainId = "scene3d";
    spec.order = order;
    spec.flags = CLAY_TOOL_FLAG_REQUIRES_OBJECT;
    spec.activationIsolationCommandId = isolationCommandId;

    const std::string nameCopy = displayName;
    spec.onActivate = [host, hotState, kind, nameCopy](SurfaceToolState& st, const ToolHost& toolHost) {
        st.kind = kind;
        st.displayName = nameCopy;
        st.hotState = hotState;
        st.Activate(host, toolHost);
    };
    spec.onDeactivate = [](SurfaceToolState& st, const ToolHost&) {
        st.Deactivate();
    };
    spec.onUpdate = [host](SurfaceToolState& st, const ToolHost& toolHost) {
        st.Update(host, toolHost);
    };
    spec.applyToolSession = [](SurfaceToolState& st, const ToolHost& toolHost) {
        st.Apply(toolHost);
    };
    spec.cancelToolSession = [](SurfaceToolState& st, const ToolHost& toolHost) {
        st.Cancel(toolHost);
    };
    spec.onKeyDown = [](SurfaceToolState& st,
                        ClayKeyCode keyCode,
                        uint32_t,
                        const ClayViewportCamera&,
                        const ToolHost& toolHost) -> bool {
        if (keyCode == CLAY_KEY_ESCAPE) {
            st.Cancel(toolHost);
            return true;
        }
        if (keyCode == CLAY_KEY_ENTER || keyCode == CLAY_KEY_KP_ENTER) {
            st.Apply(toolHost);
            return true;
        }
        return false;
    };
    spec.collectOptions = [](const SurfaceToolState& st, std::vector<ToolOptionValue>& opts) {
        st.CollectOptions(opts);
    };
    spec.onOptionChanged = [host](SurfaceToolState& st,
                                  const std::string& optId,
                                  const ClayToolOptionDesc& val,
                                  const ToolHost& toolHost) {
        st.OnOptionChanged(host, optId, val, toolHost);
    };
    spec.onDrawOverlay = [](SurfaceToolState& st,
                            const ClayViewportCamera&,
                            const OverlayDrawer& drawer,
                            const ToolHost&) {
        st.DrawOverlay(drawer);
    };

    return tools.RegisterTool(host, std::move(spec), error);
}

} // namespace

bool RegisterSurfaceModelingTools(const clay::ext::HostContext& host,
                                  clay::ext::OverlayRegistry& overlays,
                                  clay::ext::ToolsRegistry& tools,
                                  const std::shared_ptr<SurfaceToolsHotState>& hotState,
                                  std::string& error) {
    {
        clay::ext::OverlayChannelSpec wireChannel;
        wireChannel.channelId = kPreviewWireChannel;
        wireChannel.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        wireChannel.depthMode = CLAY_OVERLAY_DEPTH_SCENE;
        wireChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        wireChannel.respectIsolation = false;
        wireChannel.ignoreOwnerVisibility = true;
        wireChannel.maxLines = kPreviewLineBudget + 64u;
        wireChannel.maxPoints = 64u;
        wireChannel.maxTriangles = 0u;
        wireChannel.maxInstances = kPreviewLineBudget + 128u;
        if (!overlays.RegisterChannel(host, wireChannel, error))
            return false;

        clay::ext::OverlayChannelSpec fillChannel;
        fillChannel.channelId = kPreviewFillChannel;
        fillChannel.phase = CLAY_OVERLAY_PHASE_OVERLAY;
        fillChannel.depthMode = CLAY_OVERLAY_DEPTH_SCENE;
        fillChannel.blendMode = CLAY_OVERLAY_BLEND_ALPHA;
        fillChannel.respectIsolation = false;
        fillChannel.ignoreOwnerVisibility = true;
        fillChannel.maxLines = 0u;
        fillChannel.maxPoints = 0u;
        fillChannel.maxTriangles = kPreviewTriangleBudget;
        fillChannel.maxInstances = 16u;
        if (!overlays.RegisterChannel(host, fillChannel, error)) {
            overlays.Clear();
            return false;
        }
    }

    if (!RegisterOneSurfaceTool(host, tools, hotState, SurfaceToolKind::Revolve,
                                "surfaceRevolve", "Revolve", "mesh.revolve", 601, error)) {
        overlays.Clear();
        return false;
    }
    if (!RegisterOneSurfaceTool(host, tools, hotState, SurfaceToolKind::Loft,
                                "surfaceLoft", "Loft", "mesh.loft", 602, error)) {
        tools.Clear();
        overlays.Clear();
        return false;
    }
    if (!RegisterOneSurfaceTool(host, tools, hotState, SurfaceToolKind::Sweep,
                                "surfaceSweep", "Sweep", "mesh.sweep", 603, error)) {
        tools.Clear();
        overlays.Clear();
        return false;
    }
    if (!RegisterOneSurfaceTool(host, tools, hotState, SurfaceToolKind::ExtrudeCurve,
                                "surfaceExtrudeCurve", "Extrude Curve", "mesh.extrudeCurve", 604, error)) {
        tools.Clear();
        overlays.Clear();
        return false;
    }
    return true;
}

} // namespace clay::surface_modeling
