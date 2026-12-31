#include "SurfaceKernelBridge.h"

#include "SurfaceJson.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::surface_modeling {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::Json;
using SurfaceClock = std::chrono::steady_clock;

double ElapsedMilliseconds(SurfaceClock::time_point start) {
    return std::chrono::duration<double, std::milli>(
        SurfaceClock::now() - start).count();
}

void AddError(SurfaceGenerationResult& result,
              std::string code,
              std::string path,
              std::string message) {
    result.evidence.diagnostics.push_back({
        DiagnosticSeverity::Error, std::move(code),
        std::move(path), std::move(message)});
}

std::string LowercaseName(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s)
        out.push_back(static_cast<char>(std::tolower(c)));
    return out;
}

uint32_t ToAbiInterpolation(CurveRailInterpolation interp) noexcept {
    switch (interp) {
        case CurveRailInterpolation::CatmullRom: return CLAY_CURVE_INTERP_CATMULL_ROM;
        case CurveRailInterpolation::Bezier:     return CLAY_CURVE_INTERP_BEZIER;
        case CurveRailInterpolation::Linear:
        default:                                 return CLAY_CURVE_INTERP_LINEAR;
    }
}

ClayCurveRailSampling ToAbiSampling(const CurveRailSamplingPolicy& policy) noexcept {
    ClayCurveRailSampling out{};
    out.struct_size = sizeof(ClayCurveRailSampling);
    out.max_samples = static_cast<uint32_t>(std::min<size_t>(policy.maxSamples, kMaxCurveRailSamples));
    switch (policy.mode) {
        case CurveRailSamplingMode::UniformCount:
            out.mode = CLAY_CURVE_SAMPLE_UNIFORM_COUNT;
            out.count = static_cast<uint64_t>(policy.count);
            break;
        case CurveRailSamplingMode::MaxSegmentLength:
            out.mode = CLAY_CURVE_SAMPLE_MAX_SEGMENT_LENGTH;
            out.max_segment_length = policy.maxSegmentLength;
            break;
        case CurveRailSamplingMode::ControlPoints:
        default:
            out.mode = CLAY_CURVE_SAMPLE_CONTROL_POINTS;
            break;
    }
    return out;
}

ClaySurfaceOutputOptions ToAbiOutputOptions(const SurfaceOutputOptions& opts) noexcept {
    ClaySurfaceOutputOptions out{};
    out.struct_size = sizeof(ClaySurfaceOutputOptions);
    out.winding = (opts.winding == SurfaceWinding::Clockwise)
        ? CLAY_SURFACE_WINDING_CW
        : CLAY_SURFACE_WINDING_CCW;
    out.generate_uvs = opts.generateUVs ? CLAY_TRUE : CLAY_FALSE;
    return out;
}

/** Owns inline ClayVec3 storage backing a ClayCurveRailInput during a binary kernel call. */
struct OwnedCurveRailInput {
    std::vector<ClayVec3> inlinePoints;
    std::string primPath;
    ClayCurveRailInput raw{};

    void BuildFromSnapshot(const CurveRailSnapshot& snap) {
        raw = {};
        raw.struct_size = sizeof(ClayCurveRailInput);
        raw.interpolation = ToAbiInterpolation(snap.interpolation);
        raw.closed = snap.closed ? CLAY_TRUE : CLAY_FALSE;
        if (snap.sourceKind == CurveRailSourceKind::CurveObject && !snap.sourceId.empty()) {
            primPath = snap.sourceId;
            raw.prim_path = primPath.c_str();
        } else {
            inlinePoints.clear();
            inlinePoints.reserve(snap.controlPoints.size());
            for (const Vec3& p : snap.controlPoints)
                inlinePoints.push_back(p);
            raw.inline_points = inlinePoints.empty() ? nullptr : inlinePoints.data();
            raw.inline_point_count = static_cast<uint64_t>(inlinePoints.size());
        }
        if (snap.referenceFrame) {
            raw.has_reference_frame = CLAY_TRUE;
            raw.reference_frame.origin = snap.referenceFrame->origin;
            raw.reference_frame.x_axis = snap.referenceFrame->xAxis;
            raw.reference_frame.y_axis = snap.referenceFrame->yAxis;
            raw.reference_frame.z_axis = snap.referenceFrame->zAxis;
        }
    }
};

ClaySurfaceRevolveParams ToAbiRevolveParams(const RevolveRequest& request) noexcept {
    ClaySurfaceRevolveParams params{};
    params.struct_size = sizeof(ClaySurfaceRevolveParams);
    params.flip_axis = request.axis.flip ? CLAY_TRUE : CLAY_FALSE;
    params.cardinal_axis = -1;
    if (std::holds_alternative<RevolveOpenEndsAxis>(request.axis.value)) {
        params.axis_mode = CLAY_REVOLVE_AXIS_OPEN_ENDS;
    } else if (const auto* dir = std::get_if<RevolveDirectionalAxis>(&request.axis.value)) {
        params.axis_mode = CLAY_REVOLVE_AXIS_DIRECTIONAL;
        params.axis_space = (dir->space == RevolveAxisSpace::Global)
            ? CLAY_REVOLVE_SPACE_GLOBAL
            : CLAY_REVOLVE_SPACE_LOCAL;
        if (const auto* card = std::get_if<RevolveCardinalAxis>(&dir->direction)) {
            params.cardinal_axis = static_cast<int32_t>(*card);
        } else {
            params.cardinal_axis = -1;
            params.axis_direction = std::get<Vec3>(dir->direction);
        }
        switch (dir->anchor.mode) {
            case RevolveAxisAnchorMode::CurveOrigin:  params.anchor_mode = CLAY_REVOLVE_ANCHOR_CURVE_ORIGIN; break;
            case RevolveAxisAnchorMode::BoundsCenter: params.anchor_mode = CLAY_REVOLVE_ANCHOR_BOUNDS_CENTER; break;
            case RevolveAxisAnchorMode::StartPoint:   params.anchor_mode = CLAY_REVOLVE_ANCHOR_START_POINT; break;
            case RevolveAxisAnchorMode::EndPoint:     params.anchor_mode = CLAY_REVOLVE_ANCHOR_END_POINT; break;
            case RevolveAxisAnchorMode::Point:
                params.anchor_mode = CLAY_REVOLVE_ANCHOR_POINT;
                params.axis_origin = dir->anchor.point;
                break;
            case RevolveAxisAnchorMode::NearestEndpoint:
            default:
                params.anchor_mode = CLAY_REVOLVE_ANCHOR_NEAREST_ENDPOINT;
                break;
        }
    } else {
        const auto& exp = std::get<RevolveExplicitAxis>(request.axis.value);
        params.axis_mode = CLAY_REVOLVE_AXIS_EXPLICIT;
        params.axis_origin = exp.origin;
        params.axis_direction = exp.direction;
    }
    params.start_angle_degrees = request.startAngleDegrees;
    params.sweep_angle_degrees = request.sweepAngleDegrees;
    params.radial_segments = static_cast<uint32_t>(request.radialSegments);
    params.cap_start = request.capProfileStart ? CLAY_TRUE : CLAY_FALSE;
    params.cap_end = request.capProfileEnd ? CLAY_TRUE : CLAY_FALSE;
    params.weld_full_sweep = request.weldFullSweep ? CLAY_TRUE : CLAY_FALSE;
    params.profile_sampling = ToAbiSampling(request.profileSampling);
    params.output = ToAbiOutputOptions(request.output);
    return params;
}

ClaySurfaceLoftParams ToAbiLoftParams(const LoftRequest& request) noexcept {
    ClaySurfaceLoftParams params{};
    params.struct_size = sizeof(ClaySurfaceLoftParams);
    params.correspondence = (request.correspondence == LoftCorrespondenceMode::Automatic)
        ? CLAY_LOFT_CORR_AUTOMATIC
        : CLAY_LOFT_CORR_EXPLICIT;
    params.longitudinal_interpolation = ToAbiInterpolation(request.longitudinalInterpolation);
    params.spans_per_pair = static_cast<uint32_t>(std::max<size_t>(1u, request.spansPerPair));
    params.cap_mode = CLAY_SURFACE_CAP_DELAUNAY;
    params.close_across_sections = request.closeAcrossSections ? CLAY_TRUE : CLAY_FALSE;
    params.cap_start = request.capStart ? CLAY_TRUE : CLAY_FALSE;
    params.cap_end = request.capEnd ? CLAY_TRUE : CLAY_FALSE;
    params.section_sampling = ToAbiSampling(request.sectionSampling);
    params.output = ToAbiOutputOptions(request.output);
    return params;
}

ClaySurfaceSweepParams ToAbiSweepParams(const SweepRequest& request) noexcept {
    ClaySurfaceSweepParams params{};
    params.struct_size = sizeof(ClaySurfaceSweepParams);
    params.cap_mode = CLAY_SURFACE_CAP_DELAUNAY;
    if (const auto* rail = std::get_if<SweepRailProfile>(&request.profile.value)) {
        params.profile_kind = CLAY_SWEEP_PROFILE_RAIL;
        params.profile_sampling = ToAbiSampling(rail->sampling);
    } else if (const auto* rect = std::get_if<SweepRectangleProfile>(&request.profile.value)) {
        params.profile_kind = CLAY_SWEEP_PROFILE_RECTANGLE;
        params.width = rect->width;
        params.height = rect->height;
        params.width_subdivisions = static_cast<uint32_t>(rect->widthSubdivisions);
        params.height_subdivisions = static_cast<uint32_t>(rect->heightSubdivisions);
    } else if (const auto* ribbon = std::get_if<SweepRibbonProfile>(&request.profile.value)) {
        params.profile_kind = CLAY_SWEEP_PROFILE_RIBBON;
        params.width = ribbon->width;
        params.width_subdivisions = static_cast<uint32_t>(ribbon->subdivisions);
    } else {
        const auto& circle = std::get<SweepCircleProfile>(request.profile.value);
        params.profile_kind = CLAY_SWEEP_PROFILE_CIRCLE;
        params.radius = circle.radius;
        params.circle_segments = static_cast<uint32_t>(circle.segments);
    }
    params.initial_up = request.initialUp;
    params.twist_degrees = request.twistDegrees;
    params.start_scale = request.startScale;
    params.end_scale = request.endScale;
    params.cap_start = request.capStart ? CLAY_TRUE : CLAY_FALSE;
    params.cap_end = request.capEnd ? CLAY_TRUE : CLAY_FALSE;
    params.weld_closed_path = request.weldClosedPath ? CLAY_TRUE : CLAY_FALSE;
    params.path_sampling = ToAbiSampling(request.pathSampling);
    params.output = ToAbiOutputOptions(request.output);
    return params;
}

ClaySurfaceExtrudeCurveParams ToAbiExtrudeParams(const ExtrudeCurveRequest& request) noexcept {
    ClaySurfaceExtrudeCurveParams params{};
    params.struct_size = sizeof(ClaySurfaceExtrudeCurveParams);
    params.side_subdivisions = static_cast<uint32_t>(std::max<size_t>(1u, request.sideSubdivisions));
    params.cap_mode = CLAY_SURFACE_CAP_DELAUNAY;
    params.cap_start = request.capStart ? CLAY_TRUE : CLAY_FALSE;
    params.cap_end = request.capEnd ? CLAY_TRUE : CLAY_FALSE;
    params.direction = request.direction;
    params.distance = request.distance;
    params.profile_sampling = ToAbiSampling(request.profileSampling);
    params.output = ToAbiOutputOptions(request.output);
    return params;
}

ClaySurfacePatchParams ToAbiPatchParams(
    const PatchRequest& request,
    std::vector<ClaySurfacePatchConstraint>& outConstraints) {
    ClaySurfacePatchParams params{};
    params.struct_size = sizeof(ClaySurfacePatchParams);
    params.boundary_kind = (request.boundary.Kind() == PatchBoundaryKind::FourSides)
        ? CLAY_PATCH_BOUNDARY_FOUR_SIDES
        : CLAY_PATCH_BOUNDARY_CLOSED_RAIL;
    switch (request.topology) {
        case PatchTopologyMode::Triangulated:     params.topology_mode = CLAY_PATCH_TOPO_TRIANGULATED; break;
        case PatchTopologyMode::RectangularQuads: params.topology_mode = CLAY_PATCH_TOPO_RECTANGULAR_QUADS; break;
        case PatchTopologyMode::Automatic:
        default:                                  params.topology_mode = CLAY_PATCH_TOPO_AUTOMATIC; break;
    }
    switch (request.parameterization) {
        case PatchParameterizationMode::BestFitPlane:   params.parameterization_mode = CLAY_PATCH_PARAM_BEST_FIT_PLANE; break;
        case PatchParameterizationMode::ReferencePlane: params.parameterization_mode = CLAY_PATCH_PARAM_REFERENCE_PLANE; break;
        case PatchParameterizationMode::HarmonicDisk:   params.parameterization_mode = CLAY_PATCH_PARAM_HARMONIC_DISK; break;
        case PatchParameterizationMode::Automatic:
        default:                                        params.parameterization_mode = CLAY_PATCH_PARAM_AUTOMATIC; break;
    }
    if (request.referencePlane) {
        params.has_reference_plane = CLAY_TRUE;
        params.reference_plane.origin = request.referencePlane->origin;
        params.reference_plane.normal = request.referencePlane->normal;
        params.reference_plane.x_axis = request.referencePlane->xAxis;
    }
    params.target_edge_length = request.resolution.targetEdgeLength;
    params.max_interior_points = static_cast<uint32_t>(request.resolution.maxInteriorPoints);
    params.u_segments = static_cast<uint32_t>(request.resolution.uSegments);
    params.v_segments = static_cast<uint32_t>(request.resolution.vSegments);
    switch (request.fairing.mode) {
        case PatchFairingMode::None:               params.fairing_mode = CLAY_PATCH_FAIRING_NONE; break;
        case PatchFairingMode::Membrane:           params.fairing_mode = CLAY_PATCH_FAIRING_MEMBRANE; break;
        case PatchFairingMode::MembraneAndBending: params.fairing_mode = CLAY_PATCH_FAIRING_MEMBRANE_AND_BENDING; break;
        case PatchFairingMode::ThinPlate:
        default:                                   params.fairing_mode = CLAY_PATCH_FAIRING_THIN_PLATE; break;
    }
    params.membrane_weight = request.fairing.membraneWeight;
    params.bending_weight = request.fairing.bendingWeight;

    outConstraints.clear();
    outConstraints.reserve(request.positionConstraints.size());
    for (const auto& c : request.positionConstraints) {
        ClaySurfacePatchConstraint raw{};
        raw.struct_size = sizeof(ClaySurfacePatchConstraint);
        raw.uv = c.uv;
        raw.position = c.position;
        raw.weight = c.weight;
        raw.hard = c.hard ? CLAY_TRUE : CLAY_FALSE;
        raw.radius = c.radius;
        switch (c.falloff) {
            case PatchConstraintFalloffMode::Linear:       raw.falloff = CLAY_PATCH_FALLOFF_LINEAR; break;
            case PatchConstraintFalloffMode::SmootherStep: raw.falloff = CLAY_PATCH_FALLOFF_SMOOTHER_STEP; break;
            case PatchConstraintFalloffMode::SmoothStep:
            default:                                       raw.falloff = CLAY_PATCH_FALLOFF_SMOOTH_STEP; break;
        }
        outConstraints.push_back(raw);
    }
    params.position_constraints = outConstraints.empty() ? nullptr : outConstraints.data();
    params.position_constraint_count = static_cast<uint64_t>(outConstraints.size());
    params.output = ToAbiOutputOptions(request.output);
    return params;
}

IndexedMeshData ConvertSurfaceMesh(const clay::ext::SurfaceMesh& src) {
    IndexedMeshData out;
    out.points = src.positions;

    const bool hasUvs =
        !src.cornerUvs.empty() && src.cornerUvs.size() == src.faceVertexIndices.size();
    const bool hasNormals =
        !src.cornerNormals.empty() && src.cornerNormals.size() == src.faceVertexIndices.size();

    out.faces.reserve(src.faceVertexCounts.size());
    if (hasUvs) out.faceVaryingUVs.reserve(src.faceVertexCounts.size());
    if (hasNormals) out.faceVaryingNormals.reserve(src.faceVertexCounts.size());

    size_t offset = 0u;
    for (uint32_t cnt : src.faceVertexCounts) {
        if (offset + cnt > src.faceVertexIndices.size())
            break;
        std::vector<uint32_t> face(
            src.faceVertexIndices.begin() + static_cast<ptrdiff_t>(offset),
            src.faceVertexIndices.begin() + static_cast<ptrdiff_t>(offset + cnt));
        out.faces.push_back(std::move(face));

        if (hasUvs) {
            out.faceVaryingUVs.emplace_back(
                src.cornerUvs.begin() + static_cast<ptrdiff_t>(offset),
                src.cornerUvs.begin() + static_cast<ptrdiff_t>(offset + cnt));
        }
        if (hasNormals) {
            out.faceVaryingNormals.emplace_back(
                src.cornerNormals.begin() + static_cast<ptrdiff_t>(offset),
                src.cornerNormals.begin() + static_cast<ptrdiff_t>(offset + cnt));
        }
        offset += cnt;
    }
    return out;
}

RevolveAxisMode FromAbiAxisMode(uint32_t v) noexcept {
    switch (static_cast<ClaySurfaceRevolveAxisMode>(v)) {
        case CLAY_REVOLVE_AXIS_DIRECTIONAL: return RevolveAxisMode::Directional;
        case CLAY_REVOLVE_AXIS_EXPLICIT:    return RevolveAxisMode::Explicit;
        case CLAY_REVOLVE_AXIS_OPEN_ENDS:
        default:                            return RevolveAxisMode::OpenEnds;
    }
}

RevolveResolvedAnchor FromAbiResolvedAnchor(uint32_t v) noexcept {
    switch (static_cast<ClaySurfaceRevolveAnchorMode>(v)) {
        case CLAY_REVOLVE_ANCHOR_NEAREST_ENDPOINT: return RevolveResolvedAnchor::NearestEndpoint;
        case CLAY_REVOLVE_ANCHOR_CURVE_ORIGIN:     return RevolveResolvedAnchor::CurveOrigin;
        case CLAY_REVOLVE_ANCHOR_BOUNDS_CENTER:    return RevolveResolvedAnchor::BoundsCenter;
        case CLAY_REVOLVE_ANCHOR_START_POINT:      return RevolveResolvedAnchor::StartPoint;
        case CLAY_REVOLVE_ANCHOR_END_POINT:        return RevolveResolvedAnchor::EndPoint;
        case CLAY_REVOLVE_ANCHOR_POINT:            return RevolveResolvedAnchor::Point;
        case CLAY_REVOLVE_ANCHOR_EXPLICIT:         return RevolveResolvedAnchor::Explicit;
        case CLAY_REVOLVE_ANCHOR_OPEN_ENDS:
        default:                                   return RevolveResolvedAnchor::OpenEnds;
    }
}

PatchTopologyMode FromAbiPatchTopo(uint32_t v) noexcept {
    switch (static_cast<ClaySurfacePatchTopologyMode>(v)) {
        case CLAY_PATCH_TOPO_RECTANGULAR_QUADS: return PatchTopologyMode::RectangularQuads;
        case CLAY_PATCH_TOPO_TRIANGULATED:      return PatchTopologyMode::Triangulated;
        case CLAY_PATCH_TOPO_AUTOMATIC:
        default:                                return PatchTopologyMode::Automatic;
    }
}

PatchParameterizationMode FromAbiPatchParam(uint32_t v) noexcept {
    switch (static_cast<ClaySurfacePatchParamMode>(v)) {
        case CLAY_PATCH_PARAM_REFERENCE_PLANE: return PatchParameterizationMode::ReferencePlane;
        case CLAY_PATCH_PARAM_HARMONIC_DISK:   return PatchParameterizationMode::HarmonicDisk;
        case CLAY_PATCH_PARAM_BEST_FIT_PLANE:  return PatchParameterizationMode::BestFitPlane;
        case CLAY_PATCH_PARAM_AUTOMATIC:
        default:                               return PatchParameterizationMode::Automatic;
    }
}

SurfaceGenerationResult ConvertBinaryOutput(const clay::ext::SurfaceOutput& binOut) {
    SurfaceGenerationResult result;
    result.mesh = ConvertSurfaceMesh(binOut.mesh);
    result.success = !result.mesh.faces.empty();

    const auto& srcEv = binOut.evidence;
    auto& dstEv = result.evidence;
    dstEv.topology.vertexCount = static_cast<size_t>(srcEv.vertexCount);
    dstEv.topology.edgeCount = static_cast<size_t>(srcEv.edgeCount);
    dstEv.topology.faceCount = static_cast<size_t>(srcEv.faceCount);
    dstEv.topology.quadCount = static_cast<size_t>(srcEv.quadCount);
    dstEv.topology.triangleCount = static_cast<size_t>(srcEv.triangleCount);
    dstEv.topology.boundaryLoopCount = static_cast<size_t>(srcEv.boundaryLoopCount);
    dstEv.topology.connectedShellCount = static_cast<size_t>(srcEv.connectedShellCount);
    dstEv.topology.manifold = srcEv.manifold;
    dstEv.topology.consistentlyWound = srcEv.consistentlyWound;
    dstEv.poleCount = static_cast<size_t>(srcEv.poleCount);
    dstEv.geometricSeamWelded = srcEv.geometricSeamWelded;
    dstEv.uvSeamAuthored = srcEv.uvSeamAuthored;
    dstEv.performance.resolveMilliseconds = srcEv.resolveMs;
    dstEv.performance.sampleMilliseconds = srcEv.sampleMs;
    dstEv.performance.emitMilliseconds = srcEv.emitMs;
    dstEv.performance.validateMilliseconds = srcEv.validateMs;

    dstEv.regions.reserve(srcEv.regions.size());
    for (const auto& r : srcEv.regions)
        dstEv.regions.push_back({r.name, r.faceIndices});

    dstEv.resolvedSections.reserve(srcEv.resolvedSections.size());
    for (const auto& s : srcEv.resolvedSections)
        dstEv.resolvedSections.push_back({s.reverse != CLAY_FALSE, static_cast<size_t>(s.seam_offset)});

    dstEv.diagnostics.reserve(srcEv.diagnostics.size());
    for (const auto& d : srcEv.diagnostics) {
        dstEv.diagnostics.push_back({
            d.severity == CLAY_SEVERITY_WARNING ? DiagnosticSeverity::Warning : DiagnosticSeverity::Error,
            d.code, d.path, d.message});
    }

    if (srcEv.resolvedRevolveAxis) {
        const auto& ax = *srcEv.resolvedRevolveAxis;
        ResolvedRevolveAxis resolved;
        resolved.requestedMode = FromAbiAxisMode(ax.requested_mode);
        resolved.anchor = FromAbiResolvedAnchor(ax.anchor);
        resolved.origin = Vec3(ax.origin);
        resolved.direction = Vec3(ax.direction);
        if (ax.has_anchor_point_index != CLAY_FALSE)
            resolved.anchorPointIndex = static_cast<size_t>(ax.anchor_point_index);
        dstEv.resolvedRevolveAxis = resolved;
    }

    if (srcEv.resolvedSweepAttachment) {
        const auto& att = *srcEv.resolvedSweepAttachment;
        dstEv.resolvedSweepAttachment = ResolvedSweepAttachment{
            att.path_reversed != CLAY_FALSE,
            att.lead_in_trimmed != CLAY_FALSE,
            att.profile_winding_reversed != CLAY_FALSE,
            Vec3(att.path_attachment),
            Vec3(att.profile_center),
            Vec3(att.transported_offset),
        };
    }

    if (srcEv.patchEvidence) {
        const auto& p = *srcEv.patchEvidence;
        dstEv.patch = PatchEvidence{
            FromAbiPatchTopo(p.resolved_topology),
            FromAbiPatchParam(p.resolved_parameterization),
            static_cast<size_t>(p.boundary_sample_count),
            static_cast<size_t>(p.interior_vertex_count),
            static_cast<size_t>(p.resolved_constraint_count),
            static_cast<size_t>(p.solve_iterations),
            p.converged != CLAY_FALSE,
            p.energy_before,
            p.energy_after,
            p.maximum_boundary_deviation,
            p.maximum_constraint_deviation,
            p.minimum_triangle_angle_degrees,
            p.maximum_triangle_aspect_ratio,
            static_cast<size_t>(p.parameter_foldover_count),
        };
    }

    return result;
}

bool ResolveSource(const clay::ext::HostContext& host,
                   ClayCommandContext* ctx,
                   const CurveRailSource& source,
                   std::string_view path,
                   CurveRailSnapshot& outSnap,
                   std::string& outSourceName,
                   SurfaceDiagnostic& outError) {
    if (const auto* obj = std::get_if<CurveObjectRailSource>(&source.value)) {
        return ReadCurveObjectSnapshot(host, ctx, obj->curveId, obj->expectedRevision,
                                       path, outSnap, outSourceName, outError);
    }
    if (const auto* inl = std::get_if<InlineCurveRailSource>(&source.value)) {
        outSnap = BuildValueRailSnapshot(inl->value, CurveRailSourceKind::Inline);
        outSourceName.clear();
        return true;
    }
    if (const auto* payload = std::get_if<PayloadCurveRailSource>(&source.value)) {
        clay::ext::Curves curves(host);
        if (!curves) {
            outError = {DiagnosticSeverity::Error, "host_service_unavailable",
                        std::string(path) + "/payloadRef",
                        "Host clay.curves is unavailable."};
            return false;
        }
        auto railRes = curves.ReadPayloadRail(ctx, payload->payloadRef.c_str());
        if (!railRes) {
            outError = {DiagnosticSeverity::Error, "payload_not_found",
                        std::string(path) + "/payloadRef",
                        railRes.Message().empty() ? "Curve rail payload not found." : railRes.Message()};
            return false;
        }
        CurveRailValue val;
        val.points = std::move(railRes->controlPoints);
        val.closed = railRes->closed;
        switch (railRes->interpolation) {
            case CLAY_CURVE_INTERP_CATMULL_ROM: val.interpolation = CurveRailInterpolation::CatmullRom; break;
            case CLAY_CURVE_INTERP_BEZIER:      val.interpolation = CurveRailInterpolation::Bezier; break;
            case CLAY_CURVE_INTERP_LINEAR:
            default:                            val.interpolation = CurveRailInterpolation::Linear; break;
        }
        if (railRes->hasReferenceFrame) {
            val.referenceFrame = CurveRailReferenceFrame{
                Vec3(railRes->referenceFrame.origin),
                Vec3(railRes->referenceFrame.x_axis),
                Vec3(railRes->referenceFrame.y_axis),
                Vec3(railRes->referenceFrame.z_axis),
            };
        }
        outSnap = BuildValueRailSnapshot(val, CurveRailSourceKind::Payload, payload->payloadRef);
        if (!railRes->valueHash.empty())
            outSnap.valueHash = railRes->valueHash;
        if (payload->expectedHash && *payload->expectedHash != outSnap.valueHash) {
            outError = {DiagnosticSeverity::Error, "payload_hash_mismatch",
                        std::string(path) + "/expectedHash",
                        "Curve rail payload hash did not match expectedHash."};
            return false;
        }
        outSourceName.clear();
        return true;
    }
    outError = {DiagnosticSeverity::Error, "payload_not_found",
                std::string(path) + "/payloadRef",
                "Unknown curve rail source."};
    return false;
}

void ParseStructuredKernelError(const std::string& raw,
                                const char* fallbackCode,
                                const char* fallbackPath,
                                const char* fallbackMessage,
                                std::string& outCode,
                                std::string& outPath,
                                std::string& outMessage) {
    outCode = fallbackCode ? fallbackCode : "surface_generation_failed";
    outPath = fallbackPath ? fallbackPath : "";
    outMessage = raw.empty() ? (fallbackMessage ? fallbackMessage : "Surface generation failed.") : raw;
    constexpr std::string_view kCodePrefix = "@code:";
    constexpr std::string_view kPathMarker = "@path:";
    if (raw.starts_with(kCodePrefix)) {
        const size_t pathPos = raw.find(kPathMarker, kCodePrefix.size());
        if (pathPos != std::string::npos) {
            const size_t msgPos = raw.find('@', pathPos + kPathMarker.size());
            if (msgPos != std::string::npos) {
                const std::string parsedCode = raw.substr(kCodePrefix.size(), pathPos - kCodePrefix.size());
                const std::string parsedPath = raw.substr(pathPos + kPathMarker.size(),
                                                          msgPos - (pathPos + kPathMarker.size()));
                const std::string parsedMsg = raw.substr(msgPos + 1u);
                if (!parsedCode.empty()) outCode = parsedCode;
                if (!parsedPath.empty()) outPath = parsedPath;
                if (!parsedMsg.empty()) outMessage = parsedMsg;
            }
        }
    }
}

size_t EstimateResolvedSampleCount(const clay::ext::HostContext& host,
                                   ClayCommandContext* ctx,
                                   const CurveRailSnapshot& snap,
                                   const OwnedCurveRailInput& railInput,
                                   const CurveRailSamplingPolicy& policy) {
    if (policy.mode == CurveRailSamplingMode::UniformCount)
        return std::max<size_t>(2u, policy.count);
    if (policy.mode == CurveRailSamplingMode::MaxSegmentLength) {
        clay::ext::Curves curves(host);
        if (curves) {
            const ClayCurveRailSampling abiSampling = ToAbiSampling(policy);
            if (auto sampled = curves.SampleCurveRail(ctx, railInput.raw, abiSampling);
                sampled && sampled->points.size() >= 2u) {
                return sampled->points.size();
            }
        }
    }
    return std::max<size_t>(2u, snap.controlPoints.size());
}

Json EncodeVec3Json(Vec3 v) {
    return Json::Array({static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)});
}

const char* SourceKindName(CurveRailSourceKind kind) noexcept {
    switch (kind) {
        case CurveRailSourceKind::CurveObject: return "curveObject";
        case CurveRailSourceKind::Payload:     return "payload";
        case CurveRailSourceKind::Inline:
        default:                               return "inline";
    }
}

const char* AxisModeName(RevolveAxisMode mode) noexcept {
    switch (mode) {
        case RevolveAxisMode::Directional: return "directional";
        case RevolveAxisMode::Explicit:    return "explicit";
        case RevolveAxisMode::OpenEnds:
        default:                           return "openEnds";
    }
}

const char* ResolvedAnchorName(RevolveResolvedAnchor anchor) noexcept {
    switch (anchor) {
        case RevolveResolvedAnchor::NearestEndpoint: return "nearestEndpoint";
        case RevolveResolvedAnchor::CurveOrigin:     return "curveOrigin";
        case RevolveResolvedAnchor::BoundsCenter:    return "boundsCenter";
        case RevolveResolvedAnchor::StartPoint:      return "startPoint";
        case RevolveResolvedAnchor::EndPoint:        return "endPoint";
        case RevolveResolvedAnchor::Point:           return "point";
        case RevolveResolvedAnchor::Explicit:        return "explicit";
        case RevolveResolvedAnchor::OpenEnds:
        default:                                     return "openEnds";
    }
}

const char* PatchTopoName(PatchTopologyMode mode) noexcept {
    switch (mode) {
        case PatchTopologyMode::RectangularQuads: return "rectangularQuads";
        case PatchTopologyMode::Triangulated:
        default:                                  return "triangulated";
    }
}

const char* PatchParamName(PatchParameterizationMode mode) noexcept {
    switch (mode) {
        case PatchParameterizationMode::ReferencePlane: return "referencePlane";
        case PatchParameterizationMode::HarmonicDisk:   return "harmonicDisk";
        case PatchParameterizationMode::BestFitPlane:
        default:                                        return "bestFitPlane";
    }
}

Json BuildEvidenceJson(const std::string& createdPath,
                       const std::string& finalName,
                       const std::string& revision,
                       const SurfaceGenerationResult& gen,
                       const std::vector<SurfaceSourceEvidence>& sources,
                       const std::vector<uint32_t>& stableFaces,
                       double resolveMs,
                       double publicationMs) {
    Json sourcesArr = Json::Array();
    for (const auto& s : sources) {
        sourcesArr.Push(Json::Object({
            {"kind", SourceKindName(s.kind)},
            {"sourceId", s.sourceId},
            {"sourceRevision", s.sourceRevision},
            {"valueHash", s.valueHash},
            {"resolvedSampleCount", static_cast<int64_t>(s.resolvedSampleCount)},
        }));
    }

    const auto& topo = gen.evidence.topology;
    Json topoObj = Json::Object({
        {"vertexCount", static_cast<int64_t>(topo.vertexCount)},
        {"edgeCount", static_cast<int64_t>(topo.edgeCount)},
        {"faceCount", static_cast<int64_t>(topo.faceCount)},
        {"quadCount", static_cast<int64_t>(topo.quadCount)},
        {"triangleCount", static_cast<int64_t>(topo.triangleCount)},
        {"boundaryLoopCount", static_cast<int64_t>(topo.boundaryLoopCount)},
        {"connectedShellCount", static_cast<int64_t>(topo.connectedShellCount)},
        {"manifold", topo.manifold},
        {"consistentlyWound", topo.consistentlyWound},
    });

    Json regionsArr = Json::Array();
    for (const auto& r : gen.evidence.regions) {
        std::vector<uint32_t> mapped;
        mapped.reserve(r.faceIndices.size());
        for (uint32_t idx : r.faceIndices) {
            mapped.push_back(idx < stableFaces.size() ? stableFaces[idx] : idx);
        }
        const bool inlineIds = mapped.size() <= kMaxInlineIndexedMeshFaces;
        Json faceIds = Json::Array();
        if (inlineIds) {
            for (uint32_t fid : mapped)
                faceIds.Push(static_cast<int64_t>(fid));
        }
        const int64_t firstId = mapped.empty() ? 0 : static_cast<int64_t>(mapped.front());
        regionsArr.Push(Json::Object({
            {"name", r.name},
            {"identityMode", inlineIds ? "inline" : "range"},
            {"faceIds", std::move(faceIds)},
            {"faceIdRange", Json::Object({
                {"first", firstId},
                {"count", static_cast<int64_t>(mapped.size())},
            })},
        }));
    }

    Json resolvedSectionsArr = Json::Array();
    for (const auto& sec : gen.evidence.resolvedSections) {
        resolvedSectionsArr.Push(Json::Object({
            {"reverse", sec.reverse},
            {"seamOffset", static_cast<int64_t>(sec.seamOffset)},
        }));
    }

    Json warningsArr = Json::Array();
    for (const auto& d : gen.evidence.diagnostics) {
        if (d.severity == DiagnosticSeverity::Warning) {
            warningsArr.Push(Json::Object({
                {"code", d.code},
                {"path", d.path},
                {"message", d.message},
            }));
        }
    }

    Json out = Json::Object({
        {"id", createdPath},
        {"name", finalName},
        {"revision", revision},
        {"valueHash", ComputeIndexedMeshValueHash(gen.mesh)},
        {"sources", std::move(sourcesArr)},
        {"topology", std::move(topoObj)},
        {"regions", std::move(regionsArr)},
        {"resolvedSections", std::move(resolvedSectionsArr)},
        {"poleCount", static_cast<int64_t>(gen.evidence.poleCount)},
        {"geometricSeamWelded", gen.evidence.geometricSeamWelded},
        {"uvSeamAuthored", gen.evidence.uvSeamAuthored},
        {"performanceMilliseconds", Json::Object({
            {"resolve", std::max(resolveMs, gen.evidence.performance.resolveMilliseconds)},
            {"sample", gen.evidence.performance.sampleMilliseconds},
            {"emit", gen.evidence.performance.emitMilliseconds},
            {"validate", gen.evidence.performance.validateMilliseconds},
            {"previewReplacement", 0.0},
            {"publication", publicationMs},
        })},
        {"warnings", std::move(warningsArr)},
    });

    if (gen.evidence.resolvedRevolveAxis) {
        const auto& ax = *gen.evidence.resolvedRevolveAxis;
        Json anchorIdx = ax.anchorPointIndex
            ? Json(static_cast<int64_t>(*ax.anchorPointIndex))
            : Json(nullptr);
        out.Set("resolvedAxis", Json::Object({
            {"requestedMode", AxisModeName(ax.requestedMode)},
            {"origin", EncodeVec3Json(ax.origin)},
            {"direction", EncodeVec3Json(ax.direction)},
            {"anchor", ResolvedAnchorName(ax.anchor)},
            {"anchorPointIndex", std::move(anchorIdx)},
        }));
    }

    if (gen.evidence.resolvedSweepAttachment) {
        const auto& att = *gen.evidence.resolvedSweepAttachment;
        out.Set("resolvedSweepAttachment", Json::Object({
            {"pathReversed", att.pathReversed},
            {"leadInTrimmed", att.leadInTrimmed},
            {"profileWindingReversed", att.profileWindingReversed},
            {"pathAttachment", EncodeVec3Json(att.pathAttachment)},
            {"profileCenter", EncodeVec3Json(att.profileCenter)},
            {"transportedOffset", EncodeVec3Json(att.transportedOffset)},
        }));
    }

    if (gen.evidence.patch) {
        const auto& p = *gen.evidence.patch;
        out.Set("patch", Json::Object({
            {"resolvedTopology", PatchTopoName(p.resolvedTopology)},
            {"resolvedParameterization", PatchParamName(p.resolvedParameterization)},
            {"boundarySampleCount", static_cast<int64_t>(p.boundarySampleCount)},
            {"interiorVertexCount", static_cast<int64_t>(p.interiorVertexCount)},
            {"resolvedConstraintCount", static_cast<int64_t>(p.resolvedConstraintCount)},
            {"solveIterations", static_cast<int64_t>(p.solveIterations)},
            {"converged", p.converged},
            {"energyBefore", p.energyBefore},
            {"energyAfter", p.energyAfter},
            {"maximumBoundaryDeviation", p.maximumBoundaryDeviation},
            {"maximumConstraintDeviation", p.maximumConstraintDeviation},
            {"minimumTriangleAngleDegrees", p.minimumTriangleAngleDegrees},
            {"maximumTriangleAspectRatio", p.maximumTriangleAspectRatio},
            {"parameterFoldoverCount", static_cast<int64_t>(p.parameterFoldoverCount)},
        }));
    }

    return out;
}

CurveRailSource CanonicalSource(const CurveRailSource& original,
                                const CurveRailSnapshot& snapshot) {
    if (std::holds_alternative<CurveObjectRailSource>(original.value)) {
        CurveRailSource result;
        result.value = CurveObjectRailSource{
            snapshot.sourceId, snapshot.sourceRevision};
        return result;
    }
    if (std::holds_alternative<PayloadCurveRailSource>(original.value)) {
        CurveRailValue value;
        value.points = snapshot.controlPoints;
        value.interpolation = snapshot.interpolation;
        value.closed = snapshot.closed;
        value.referenceFrame = snapshot.referenceFrame;
        CurveRailSource result;
        result.value = InlineCurveRailSource{std::move(value)};
        return result;
    }
    return original;
}

void FinalizeCanonicalParams(std::string_view operation,
                             const SurfaceModelingEvidence& ev,
                             Json& canonical) {
    if (!canonical.IsObject())
        return;

    if (operation == "loft") {
        const Json* corr = canonical.Get("correspondence");
        const Json* sections = canonical.Get("sections");
        if (corr && corr->IsString() && corr->AsString() == "auto" &&
            sections && sections->IsArray() &&
            ev.resolvedSections.size() == sections->Size()) {
            canonical.Set("correspondence", "explicit");
            Json updated = Json::Array();
            const auto& arr = sections->AsArray();
            for (size_t i = 0; i < arr.size(); ++i) {
                Json sec = arr[i];
                if (sec.IsObject()) {
                    sec.Set("reverse", ev.resolvedSections[i].reverse);
                    sec.Set("seamOffset", static_cast<int64_t>(ev.resolvedSections[i].seamOffset));
                }
                updated.Push(std::move(sec));
            }
            canonical.Set("sections", std::move(updated));
        }
    } else if (operation == "patch" && ev.patch) {
        if (const Json* topo = canonical.Get("topology");
            topo && topo->IsString() && topo->AsString() == "automatic") {
            canonical.Set("topology", PatchTopoName(ev.patch->resolvedTopology));
        }
        if (const Json* param = canonical.Get("parameterization");
            param && param->IsString() && param->AsString() == "automatic") {
            canonical.Set("parameterization", PatchParamName(ev.patch->resolvedParameterization));
        }
    }
}

CommandOutcome PublishSurfaceMesh(const clay::ext::HostContext& host,
                                  ClayCommandContext* ctx,
                                  std::string_view operation,
                                  const SurfaceOutputOptions& outOpts,
                                  const std::string& derivedDefaultName,
                                  const clay::ext::SurfaceOutput& binaryOut,
                                  const SurfaceGenerationResult& gen,
                                  const std::vector<SurfaceSourceEvidence>& sources,
                                  double resolveMs,
                                  Json canonical) {
    clay::ext::Scene scene(host);
    clay::ext::MeshEdit meshEdit(host);
    clay::ext::Selection selection(host);
    if (!scene || !meshEdit) {
        return CommandOutcome::Fail(
            "Host clay.scene or clay.mesh_edit is unavailable.",
            "host_service_unavailable", "/mesh");
    }

    const auto pubStart = SurfaceClock::now();
    const std::string defaultName = outOpts.name.empty() ? derivedDefaultName : outOpts.name;

    std::string requestedParent;
    std::string requestedLeaf = defaultName;
    if (outOpts.id && !outOpts.id->empty()) {
        const std::string& requestedId = *outOpts.id;
        if (scene.FindPrim(ctx, requestedId.c_str()).Ok()) {
            return CommandOutcome::Fail(
                "Requested output ID already exists.",
                "id_conflict", "/id");
        }
        const size_t slash = requestedId.rfind('/');
        if (slash != std::string::npos && slash > 0u) {
            requestedParent = requestedId.substr(0u, slash);
            requestedLeaf = requestedId.substr(slash + 1u);
        } else if (slash == 0u) {
            requestedParent = "/";
            requestedLeaf = requestedId.substr(1u);
        } else {
            requestedLeaf = requestedId;
        }
    }

    const std::string undoLabel =
        "Create " + (defaultName.empty() ? requestedLeaf : defaultName);
    auto undoGroup = scene.BeginUndoGroup(ctx, undoLabel.c_str());

    auto createdRes = scene.CreatePrim(
        ctx, "mesh",
        requestedParent.empty() ? nullptr : requestedParent.c_str(),
        requestedLeaf.empty() ? nullptr : requestedLeaf.c_str());
    if (!createdRes || createdRes->empty()) {
        return CommandOutcome::Fail(
            createdRes.Error().message.empty() ? "Failed to create output MeshObject." : createdRes.Error().message,
            "internal_failure", "/id");
    }
    const std::string createdPath = std::move(*createdRes);

    auto sessionRes = meshEdit.BeginEdit(
        createdPath.c_str(), undoLabel.c_str(),
        CLAY_MESH_EDIT_INTENT_REPLACEMENT, CLAY_MESH_RENDER_FULL_REBUILD, ctx);
    if (!sessionRes) {
        return CommandOutcome::Fail(
            sessionRes.Error().message.empty() ? "Failed to open mesh edit session." : sessionRes.Error().message,
            "dynamic_mesh_build_failed", "/mesh");
    }
    clay::ext::MeshEditSession session = std::move(*sessionRes);

    clay::ext::MeshTopologyData topoData;
    topoData.positions = binaryOut.mesh.positions;
    topoData.faceVertexCounts = binaryOut.mesh.faceVertexCounts;
    topoData.faceVertexIndices = binaryOut.mesh.faceVertexIndices;
    topoData.cornerUvs = binaryOut.mesh.cornerUvs;
    topoData.cornerNormals = binaryOut.mesh.cornerNormals;

    auto replaceRes = session.ReplaceTopology(topoData);
    if (!replaceRes) {
        session.Cancel();
        return CommandOutcome::Fail(
            "Validated generated mesh could not initialize DynamicMesh: " + replaceRes.Error().message,
            "dynamic_mesh_build_failed", "/mesh");
    }

    const std::vector<uint32_t> stableFaces =
        session.GetAliveElements(CLAY_MESH_ELEM_FACE);

    auto commitRes = session.Commit();
    if (!commitRes) {
        return CommandOutcome::Fail(
            commitRes.Error().message.empty() ? "Failed to commit generated mesh." : commitRes.Error().message,
            "dynamic_mesh_build_failed", "/mesh");
    }

    if (selection) {
        const char* const selPaths[] = {createdPath.c_str()};
        (void)selection.SetSelectedObjects(
            selPaths, CLAY_SEL_OP_REPLACE, createdPath.c_str(), ctx);
    }

    if (undoGroup && undoGroup->Active()) {
        auto endRes = undoGroup->Commit();
        if (!endRes) {
            return CommandOutcome::Fail(
                endRes.Error().message.empty() ? "Failed to commit undo group." : endRes.Error().message,
                "internal_failure", "/id");
        }
    }

    const double publicationMs = ElapsedMilliseconds(pubStart);
    const std::string resolvedLeaf = LeafNameFromPath(createdPath);
    const std::string finalName =
        resolvedLeaf.empty() ? (defaultName.empty() ? "GeneratedMesh" : defaultName)
                             : resolvedLeaf;

    const uint64_t topoRev = commitRes->topology_revision > 0u ? commitRes->topology_revision : 1u;
    const uint64_t posRev = commitRes->position_revision > 0u ? commitRes->position_revision : 1u;
    const std::string revision = std::to_string(topoRev) + ":" + std::to_string(posRev);

    Json resultObj = BuildEvidenceJson(
        createdPath, finalName, revision, gen, sources, stableFaces, resolveMs, publicationMs);

    FinalizeCanonicalParams(operation, gen.evidence, canonical);
    canonical.Set("name", finalName);

    CommandOutcome outcome = CommandOutcome::Ok(resultObj.Dump(), {}, CLAY_CMD_UNDO_HOST_ONLY);
    outcome.canonicalParamsJson = canonical.Dump();
    outcome.statusMessage = "Created " + finalName;
    outcome.statusSeverity = CLAY_SEVERITY_INFO;
    return outcome;
}

} // namespace

std::string LeafNameFromPath(std::string_view primPath) {
    const size_t slash = primPath.rfind('/');
    if (slash == std::string_view::npos)
        return std::string(primPath);
    return std::string(primPath.substr(slash + 1u));
}

bool ReadCurveObjectSnapshot(const clay::ext::HostContext& host,
                             ClayCommandContext* ctx,
                             const std::string& curveId,
                             const std::optional<std::string>& expectedRevision,
                             std::string_view path,
                             CurveRailSnapshot& outSnapshot,
                             std::string& outSourceName,
                             SurfaceDiagnostic& outError) {
    outSnapshot = {};
    outSourceName = "curve";

    clay::ext::Scene scene(host);
    clay::ext::Curves curvesApi(host);
    if (!scene || !curvesApi) {
        outError = {DiagnosticSeverity::Error, "scene_unavailable",
                    std::string(path) + "/curveId",
                    "Host does not provide clay.scene or clay.curves."};
        return false;
    }

    auto handleRes = scene.FindPrim(ctx, curveId.c_str());
    if (!handleRes) {
        outError = {DiagnosticSeverity::Error, "curve_not_found",
                    std::string(path) + "/curveId",
                    "Rail source does not resolve to a CurveObject."};
        return false;
    }
    auto typeRes = scene.GetPrimTypeId(ctx, *handleRes);
    if (!typeRes || *typeRes != "curve") {
        outError = {DiagnosticSeverity::Error, "curve_not_found",
                    std::string(path) + "/curveId",
                    "Rail source does not resolve to a CurveObject."};
        return false;
    }

    auto curvesRes = curvesApi.ReadBasisCurves(ctx, curveId.c_str());
    if (!curvesRes) {
        outError = {DiagnosticSeverity::Error, "curve_not_found",
                    std::string(path) + "/curveId",
                    "Rail source does not provide readable basis curves."};
        return false;
    }
    const clay::ext::BasisCurvesData& curves = *curvesRes;

    if (curves.curveType == CLAY_CURVE_TYPE_CUBIC &&
        curves.basis == CLAY_CURVE_BASIS_BSPLINE) {
        outError = {DiagnosticSeverity::Error, "native_curve_basis_unsupported",
                    std::string(path) + "/curveId",
                    "Rails require Linear, clamped Catmull-Rom, or valid Bezier interpolation."};
        return false;
    }
    if (curves.points.size() > kMaxCurveRailSamples) {
        outError = {DiagnosticSeverity::Error, "curve_point_limit_exceeded",
                    std::string(path) + "/curveId",
                    "CurveObject exceeds the supported modeling-rail point limit."};
        return false;
    }
    if (curves.curveVertexCounts.size() > 1u) {
        outError = {DiagnosticSeverity::Error, "multi_spline_curve_unsupported",
                    std::string(path) + "/curveId",
                    "Surface rails require a CurveObject containing exactly one spline."};
        return false;
    }
    if (curves.curveVertexCounts.size() == 1u &&
        curves.curveVertexCounts.front() != static_cast<int32_t>(curves.points.size())) {
        outError = {DiagnosticSeverity::Error, "invalid_curve_topology",
                    std::string(path) + "/curveId",
                    "CurveObject spline counts do not cover its control points."};
        return false;
    }

    Mat4 world = Mat4::Identity();
    if (auto worldRes = scene.GetWorldMatrix(ctx, curveId.c_str(), true))
        world = *worldRes;

    outSnapshot.controlPoints.reserve(curves.points.size());
    for (const Vec3& pt : curves.points)
        outSnapshot.controlPoints.push_back(world.TransformPoint(pt));

    if (curves.curveType == CLAY_CURVE_TYPE_LINEAR) {
        outSnapshot.interpolation = CurveRailInterpolation::Linear;
    } else if (curves.basis == CLAY_CURVE_BASIS_BEZIER) {
        outSnapshot.interpolation = CurveRailInterpolation::Bezier;
    } else {
        outSnapshot.interpolation = CurveRailInterpolation::CatmullRom;
    }
    outSnapshot.closed = (curves.wrap == CLAY_CURVE_WRAP_PERIODIC);

    outSnapshot.referenceFrame = CurveRailReferenceFrame{
        world.GetTranslation(),
        world.TransformVector(Vec3::UnitX()).Normalized(),
        world.TransformVector(Vec3::UnitY()).Normalized(),
        world.TransformVector(Vec3::UnitZ()).Normalized(),
    };
    outSnapshot.sourceKind = CurveRailSourceKind::CurveObject;
    outSnapshot.sourceId = curveId;
    outSnapshot.valueHash = ComputeCurveRailValueHash(outSnapshot);
    outSnapshot.sourceRevision = "rev:" + outSnapshot.valueHash;

    if (expectedRevision) {
        const std::string suffix = ":" + outSnapshot.valueHash;
        const bool exactMatch = (*expectedRevision == outSnapshot.sourceRevision);
        const bool suffixMatch =
            expectedRevision->size() >= suffix.size() &&
            expectedRevision->compare(expectedRevision->size() - suffix.size(),
                                      suffix.size(), suffix) == 0;
        if (!exactMatch && !suffixMatch) {
            outError = {DiagnosticSeverity::Error, "stale_revision",
                        std::string(path) + "/expectedRevision",
                        "CurveObject changed after the request was planned."};
            return false;
        }
        outSnapshot.sourceRevision = *expectedRevision;
    }

    const std::string leaf = LeafNameFromPath(curveId);
    outSourceName = leaf.empty() ? curveId : leaf;
    return true;
}

RevolveAxisResolutionResult ResolveRevolveAxis(
    const RevolveAxisSpecification& specification,
    const CurveRailSnapshot& profile) {
    RevolveAxisResolutionResult result;
    auto error = [&](std::string code, std::string path, std::string message) {
        result.diagnostics.push_back({DiagnosticSeverity::Error,
                                      std::move(code), std::move(path),
                                      std::move(message)});
    };
    if (profile.controlPoints.empty()) {
        error("empty_revolve_profile", "/profile",
              "Revolve axis resolution requires a non-empty profile.");
        return result;
    }

    clay::ext::BBox3 bounds;
    for (const Vec3 p : profile.controlPoints)
        bounds.Expand(p);
    const Vec3 boundsCenter = bounds.Center();
    result.axis.requestedMode = specification.Kind();

    if (std::holds_alternative<RevolveOpenEndsAxis>(specification.value)) {
        if (profile.closed) {
            error("open_ends_axis_requires_open_profile", "/axis/mode",
                  "Open Ends axis requires an open profile.");
            return result;
        }
        if (profile.controlPoints.size() < 2u) {
            error("open_ends_axis_requires_two_points", "/axis/mode",
                  "Open Ends axis requires at least two profile points.");
            return result;
        }
        const Vec3 start = profile.controlPoints.front();
        const Vec3 end = profile.controlPoints.back();
        result.axis.origin = (start + end) * 0.5f;
        result.axis.direction = (end - start).Normalized();
        result.axis.anchor = RevolveResolvedAnchor::OpenEnds;
    } else if (const auto* directional =
                   std::get_if<RevolveDirectionalAxis>(&specification.value)) {
        Vec3 direction;
        if (const auto* cardinal = std::get_if<RevolveCardinalAxis>(&directional->direction)) {
            Vec3 basis;
            switch (*cardinal) {
                case RevolveCardinalAxis::X: basis = Vec3::UnitX(); break;
                case RevolveCardinalAxis::Y: basis = Vec3::UnitY(); break;
                case RevolveCardinalAxis::Z: basis = Vec3::UnitZ(); break;
            }
            if (directional->space == RevolveAxisSpace::Local) {
                if (!profile.referenceFrame) {
                    error("local_axis_requires_reference_frame", "/axis/space",
                          "Local revolve axes require a CurveObject or an inline rail reference frame.");
                    return result;
                }
                const auto& frame = *profile.referenceFrame;
                direction = frame.xAxis * basis.x + frame.yAxis * basis.y + frame.zAxis * basis.z;
            } else {
                direction = basis;
            }
        } else {
            direction = std::get<Vec3>(directional->direction);
            if (directional->space == RevolveAxisSpace::Local) {
                if (!profile.referenceFrame) {
                    error("local_axis_requires_reference_frame", "/axis/space",
                          "Local revolve axes require a CurveObject or an inline rail reference frame.");
                    return result;
                }
                const auto& frame = *profile.referenceFrame;
                direction = frame.xAxis * direction.x + frame.yAxis * direction.y + frame.zAxis * direction.z;
            }
        }
        result.axis.direction = direction.Normalized();
        const Vec3 referenceOrigin = profile.referenceFrame
            ? profile.referenceFrame->origin : boundsCenter;
        switch (directional->anchor.mode) {
            case RevolveAxisAnchorMode::NearestEndpoint: {
                const Vec3 start = profile.controlPoints.front();
                const Vec3 end = profile.controlPoints.back();
                auto distSq = [&](Vec3 pt) {
                    const Vec3 offset = pt - referenceOrigin;
                    return (offset - result.axis.direction * offset.Dot(result.axis.direction)).LengthSq();
                };
                const bool useStart = distSq(start) <= distSq(end);
                result.axis.origin = useStart ? start : end;
                result.axis.anchor = RevolveResolvedAnchor::NearestEndpoint;
                result.axis.anchorPointIndex = useStart ? 0u : profile.controlPoints.size() - 1u;
                break;
            }
            case RevolveAxisAnchorMode::CurveOrigin:
                if (!profile.referenceFrame) {
                    error("curve_origin_requires_reference_frame", "/axis/anchor/mode",
                          "Curve Origin anchoring requires a CurveObject or an inline rail reference frame.");
                    return result;
                }
                result.axis.origin = profile.referenceFrame->origin;
                result.axis.anchor = RevolveResolvedAnchor::CurveOrigin;
                break;
            case RevolveAxisAnchorMode::BoundsCenter:
                result.axis.origin = boundsCenter;
                result.axis.anchor = RevolveResolvedAnchor::BoundsCenter;
                break;
            case RevolveAxisAnchorMode::StartPoint:
                result.axis.origin = profile.controlPoints.front();
                result.axis.anchor = RevolveResolvedAnchor::StartPoint;
                result.axis.anchorPointIndex = 0u;
                break;
            case RevolveAxisAnchorMode::EndPoint:
                result.axis.origin = profile.controlPoints.back();
                result.axis.anchor = RevolveResolvedAnchor::EndPoint;
                result.axis.anchorPointIndex = profile.controlPoints.size() - 1u;
                break;
            case RevolveAxisAnchorMode::Point:
                result.axis.origin = directional->anchor.point;
                result.axis.anchor = RevolveResolvedAnchor::Point;
                break;
        }
    } else {
        const auto& explicitAxis = std::get<RevolveExplicitAxis>(specification.value);
        result.axis.origin = explicitAxis.origin;
        result.axis.direction = explicitAxis.direction.Normalized();
        result.axis.anchor = RevolveResolvedAnchor::Explicit;
    }

    if (!IsFinite(result.axis.origin)) {
        error("invalid_axis_origin", "/axis/origin", "Revolve axis origin must be finite.");
        return result;
    }
    if (!IsFinite(result.axis.direction) || result.axis.direction.LengthSq() < 0.5f) {
        error("invalid_axis_direction", "/axis/direction",
              "Revolve axis direction must be finite and non-zero.");
        return result;
    }
    if (specification.flip)
        result.axis.direction = result.axis.direction * -1.0f;
    result.success = true;
    return result;
}

SurfaceGenerationResult GenerateRevolve(const clay::ext::HostContext& host,
                                        ClayCommandContext* ctx,
                                        const RevolveRequest& request,
                                        const CurveRailSnapshot& profile) {
    const RevolveAxisResolutionResult resolvedAxis =
        ResolveRevolveAxis(request.axis, profile);
    if (!resolvedAxis.success) {
        SurfaceGenerationResult failed;
        failed.evidence.diagnostics = resolvedAxis.diagnostics;
        return failed;
    }

    clay::ext::MeshKernels kernels(host);
    if (!kernels) {
        SurfaceGenerationResult failed;
        AddError(failed, "mesh_kernels_unavailable", "/profile",
                 "Host clay.mesh_kernels is unavailable.");
        failed.evidence.resolvedRevolveAxis = resolvedAxis.axis;
        return failed;
    }

    OwnedCurveRailInput railIn;
    railIn.BuildFromSnapshot(profile);
    const ClaySurfaceRevolveParams params = ToAbiRevolveParams(request);
    auto binRes = kernels.RevolveSurface(ctx, railIn.raw, params);
    if (!binRes) {
        SurfaceGenerationResult failed;
        std::string code, path, msg;
        ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/profile",
                                   "Revolve surface generation failed.", code, path, msg);
        AddError(failed, code, path, msg);
        failed.evidence.resolvedRevolveAxis = resolvedAxis.axis;
        return failed;
    }

    SurfaceGenerationResult result = ConvertBinaryOutput(*binRes);
    if (!result.evidence.resolvedRevolveAxis)
        result.evidence.resolvedRevolveAxis = resolvedAxis.axis;
    return result;
}

SurfaceGenerationResult GenerateLoft(const clay::ext::HostContext& host,
                                     ClayCommandContext* ctx,
                                     const LoftRequest& request,
                                     const std::vector<CurveRailSnapshot>& sections) {
    SurfaceGenerationResult result;
    clay::ext::MeshKernels kernels(host);
    if (!kernels) {
        AddError(result, "mesh_kernels_unavailable", "/sections",
                 "Host clay.mesh_kernels is unavailable.");
        return result;
    }
    if (sections.size() < 2u || sections.size() != request.sections.size()) {
        AddError(result, "array_size_out_of_range", "/sections",
                 "Loft requires at least two valid section curves.");
        return result;
    }

    std::vector<OwnedCurveRailInput> railInputs(sections.size());
    std::vector<ClaySurfaceLoftSectionInput> sectionInputs(sections.size());
    for (size_t i = 0; i < sections.size(); ++i) {
        railInputs[i].BuildFromSnapshot(sections[i]);
        sectionInputs[i].struct_size = sizeof(ClaySurfaceLoftSectionInput);
        sectionInputs[i].reverse = request.sections[i].reverse ? CLAY_TRUE : CLAY_FALSE;
        sectionInputs[i].seam_offset = static_cast<uint64_t>(request.sections[i].seamOffset);
        sectionInputs[i].rail = railInputs[i].raw;
    }

    const ClaySurfaceLoftParams params = ToAbiLoftParams(request);
    auto binRes = kernels.LoftSurface(ctx, sectionInputs, params);
    if (!binRes) {
        std::string code, path, msg;
        ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/sections",
                                   "Loft surface generation failed.", code, path, msg);
        AddError(result, code, path, msg);
        return result;
    }
    return ConvertBinaryOutput(*binRes);
}

SurfaceGenerationResult GenerateSweep(const clay::ext::HostContext& host,
                                      ClayCommandContext* ctx,
                                      const SweepRequest& request,
                                      const CurveRailSnapshot& path,
                                      const std::optional<CurveRailSnapshot>& profile) {
    SurfaceGenerationResult result;
    clay::ext::MeshKernels kernels(host);
    if (!kernels) {
        AddError(result, "mesh_kernels_unavailable", "/path",
                 "Host clay.mesh_kernels is unavailable.");
        return result;
    }

    OwnedCurveRailInput pathIn;
    pathIn.BuildFromSnapshot(path);
    OwnedCurveRailInput profIn;
    const ClayCurveRailInput* profPtr = nullptr;
    if (profile.has_value()) {
        profIn.BuildFromSnapshot(*profile);
        profPtr = &profIn.raw;
    }

    const ClaySurfaceSweepParams params = ToAbiSweepParams(request);
    auto binRes = kernels.SweepSurface(ctx, pathIn.raw, profPtr, params);
    if (!binRes) {
        std::string code, path, msg;
        ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/path",
                                   "Sweep surface generation failed.", code, path, msg);
        AddError(result, code, path, msg);
        return result;
    }
    return ConvertBinaryOutput(*binRes);
}

SurfaceGenerationResult GenerateExtrudeCurve(const clay::ext::HostContext& host,
                                             ClayCommandContext* ctx,
                                             const ExtrudeCurveRequest& request,
                                             const CurveRailSnapshot& profile) {
    SurfaceGenerationResult result;
    clay::ext::MeshKernels kernels(host);
    if (!kernels) {
        AddError(result, "mesh_kernels_unavailable", "/profile",
                 "Host clay.mesh_kernels is unavailable.");
        return result;
    }

    OwnedCurveRailInput railIn;
    railIn.BuildFromSnapshot(profile);
    const ClaySurfaceExtrudeCurveParams params = ToAbiExtrudeParams(request);
    auto binRes = kernels.ExtrudeCurveSurface(ctx, railIn.raw, params);
    if (!binRes) {
        std::string code, path, msg;
        ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/profile",
                                   "Extrude curve surface generation failed.", code, path, msg);
        AddError(result, code, path, msg);
        return result;
    }
    return ConvertBinaryOutput(*binRes);
}

CommandOutcome ExecuteSurfaceCommand(const clay::ext::HostContext& host,
                                     ClayCommandContext* ctx,
                                     const char* operation,
                                     std::string_view requestJson) {
    clay::ext::MeshKernels kernels(host);
    if (!kernels) {
        return CommandOutcome::Fail(
            "Host clay.mesh_kernels is unavailable.",
            "host_service_unavailable", "/mesh");
    }

    Json argsObj;
    std::string parseErr;
    const std::string_view effectiveArgs = requestJson.empty() ? "{}" : requestJson;
    if (!Json::Parse(effectiveArgs, argsObj, &parseErr) || !argsObj.IsObject()) {
        return CommandOutcome::Fail(
            parseErr.empty() ? "Expected JSON object arguments." : parseErr,
            "invalid_json", "");
    }

    const std::string_view op = operation ? std::string_view(operation) : std::string_view{};
    const auto resolveStart = SurfaceClock::now();

    if (op == "revolve") {
        auto dec = DecodeRevolveRequest(argsObj);
        if (!dec.Ok())
            return CommandOutcome::Fail(dec.error.message, dec.error.code, dec.error.path);
        const RevolveRequest& req = *dec.value;

        CurveRailSnapshot profileSnap;
        std::string sourceName;
        SurfaceDiagnostic diag;
        if (!ResolveSource(host, ctx, req.profile, "/profile", profileSnap, sourceName, diag))
            return CommandOutcome::Fail(diag.message, diag.code, diag.path);

        const auto resolvedAxis = ResolveRevolveAxis(req.axis, profileSnap);
        if (!resolvedAxis.success && !resolvedAxis.diagnostics.empty()) {
            const auto& d = resolvedAxis.diagnostics.front();
            return CommandOutcome::Fail(d.message, d.code, d.path);
        }

        OwnedCurveRailInput railIn;
        railIn.BuildFromSnapshot(profileSnap);
        const double resolveMs = ElapsedMilliseconds(resolveStart);

        const ClaySurfaceRevolveParams params = ToAbiRevolveParams(req);
        auto binRes = kernels.RevolveSurface(ctx, railIn.raw, params);
        if (!binRes) {
            std::string code, path, msg;
            ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/profile",
                                       "Revolve surface generation failed.", code, path, msg);
            return CommandOutcome::Fail(msg, code, path);
        }

        SurfaceGenerationResult gen = ConvertBinaryOutput(*binRes);
        if (!gen.evidence.resolvedRevolveAxis)
            gen.evidence.resolvedRevolveAxis = resolvedAxis.axis;

        std::vector<SurfaceSourceEvidence> sources{{
            profileSnap.sourceKind, profileSnap.sourceId, profileSnap.sourceRevision,
            profileSnap.valueHash,
            EstimateResolvedSampleCount(host, ctx, profileSnap, railIn, req.profileSampling),
        }};
        const std::string derivedName = !sourceName.empty()
            ? (LowercaseName(sourceName) + "_revolve") : std::string("Revolve");
        RevolveRequest canonicalReq = req;
        canonicalReq.profile = CanonicalSource(req.profile, profileSnap);
        return PublishSurfaceMesh(host, ctx, op, req.output, derivedName,
                                  *binRes, gen, sources, resolveMs, EncodeRevolveRequest(canonicalReq));
    }

    if (op == "loft") {
        auto dec = DecodeLoftRequest(argsObj);
        if (!dec.Ok())
            return CommandOutcome::Fail(dec.error.message, dec.error.code, dec.error.path);
        const LoftRequest& req = *dec.value;

        std::vector<CurveRailSnapshot> snaps(req.sections.size());
        std::vector<OwnedCurveRailInput> railInputs(req.sections.size());
        std::vector<ClaySurfaceLoftSectionInput> sectionInputs(req.sections.size());
        std::string firstSourceName;
        for (size_t i = 0; i < req.sections.size(); ++i) {
            std::string srcName;
            SurfaceDiagnostic diag;
            if (!ResolveSource(host, ctx, req.sections[i].rail,
                               "/sections/" + std::to_string(i) + "/rail",
                               snaps[i], srcName, diag)) {
                return CommandOutcome::Fail(diag.message, diag.code, diag.path);
            }
            if (i == 0u) firstSourceName = std::move(srcName);
            railInputs[i].BuildFromSnapshot(snaps[i]);
            sectionInputs[i].struct_size = sizeof(ClaySurfaceLoftSectionInput);
            sectionInputs[i].reverse = req.sections[i].reverse ? CLAY_TRUE : CLAY_FALSE;
            sectionInputs[i].seam_offset = static_cast<uint64_t>(req.sections[i].seamOffset);
            sectionInputs[i].rail = railInputs[i].raw;
        }
        const double resolveMs = ElapsedMilliseconds(resolveStart);

        const ClaySurfaceLoftParams params = ToAbiLoftParams(req);
        auto binRes = kernels.LoftSurface(ctx, sectionInputs, params);
        if (!binRes) {
            std::string code, path, msg;
            ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/sections",
                                       "Loft surface generation failed.", code, path, msg);
            return CommandOutcome::Fail(msg, code, path);
        }

        SurfaceGenerationResult gen = ConvertBinaryOutput(*binRes);
        std::vector<SurfaceSourceEvidence> sources;
        sources.reserve(snaps.size());
        for (size_t i = 0; i < snaps.size(); ++i) {
            sources.push_back({
                snaps[i].sourceKind, snaps[i].sourceId, snaps[i].sourceRevision,
                snaps[i].valueHash,
                EstimateResolvedSampleCount(host, ctx, snaps[i], railInputs[i], req.sectionSampling),
            });
        }
        const std::string derivedName = !firstSourceName.empty()
            ? (LowercaseName(firstSourceName) + "_loft") : std::string("Loft");
        LoftRequest canonicalReq = req;
        for (size_t i = 0; i < canonicalReq.sections.size() && i < snaps.size(); ++i)
            canonicalReq.sections[i].rail = CanonicalSource(req.sections[i].rail, snaps[i]);
        return PublishSurfaceMesh(host, ctx, op, req.output, derivedName,
                                  *binRes, gen, sources, resolveMs, EncodeLoftRequest(canonicalReq));
    }

    if (op == "sweep") {
        auto dec = DecodeSweepRequest(argsObj);
        if (!dec.Ok())
            return CommandOutcome::Fail(dec.error.message, dec.error.code, dec.error.path);
        const SweepRequest& req = *dec.value;

        CurveRailSnapshot pathSnap;
        std::string pathSourceName;
        SurfaceDiagnostic diag;
        if (!ResolveSource(host, ctx, req.path, "/path", pathSnap, pathSourceName, diag))
            return CommandOutcome::Fail(diag.message, diag.code, diag.path);

        OwnedCurveRailInput pathIn;
        pathIn.BuildFromSnapshot(pathSnap);

        std::optional<CurveRailSnapshot> profSnap;
        OwnedCurveRailInput profIn;
        const ClayCurveRailInput* profPtr = nullptr;
        const CurveRailSamplingPolicy* profSampling = nullptr;
        if (const auto* railProf = std::get_if<SweepRailProfile>(&req.profile.value)) {
            CurveRailSnapshot ps;
            std::string ignoredName;
            if (!ResolveSource(host, ctx, railProf->rail, "/profile/rail", ps, ignoredName, diag))
                return CommandOutcome::Fail(diag.message, diag.code, diag.path);
            profIn.BuildFromSnapshot(ps);
            profPtr = &profIn.raw;
            profSampling = &railProf->sampling;
            profSnap = std::move(ps);
        }
        const double resolveMs = ElapsedMilliseconds(resolveStart);

        const ClaySurfaceSweepParams params = ToAbiSweepParams(req);
        auto binRes = kernels.SweepSurface(ctx, pathIn.raw, profPtr, params);
        if (!binRes) {
            std::string code, path, msg;
            ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/path",
                                       "Sweep surface generation failed.", code, path, msg);
            return CommandOutcome::Fail(msg, code, path);
        }

        SurfaceGenerationResult gen = ConvertBinaryOutput(*binRes);
        std::vector<SurfaceSourceEvidence> sources;
        sources.push_back({
            pathSnap.sourceKind, pathSnap.sourceId, pathSnap.sourceRevision,
            pathSnap.valueHash,
            EstimateResolvedSampleCount(host, ctx, pathSnap, pathIn, req.pathSampling),
        });
        if (profSnap && profSampling) {
            sources.push_back({
                profSnap->sourceKind, profSnap->sourceId, profSnap->sourceRevision,
                profSnap->valueHash,
                EstimateResolvedSampleCount(host, ctx, *profSnap, profIn, *profSampling),
            });
        }
        const std::string derivedName = !pathSourceName.empty()
            ? (LowercaseName(pathSourceName) + "_sweep") : std::string("Sweep");
        SweepRequest canonicalReq = req;
        canonicalReq.path = CanonicalSource(req.path, pathSnap);
        if (profSnap) {
            if (auto* railProf = std::get_if<SweepRailProfile>(&canonicalReq.profile.value))
                railProf->rail = CanonicalSource(railProf->rail, *profSnap);
        }
        return PublishSurfaceMesh(host, ctx, op, req.output, derivedName,
                                  *binRes, gen, sources, resolveMs, EncodeSweepRequest(canonicalReq));
    }

    if (op == "extrudeCurve") {
        auto dec = DecodeExtrudeCurveRequest(argsObj);
        if (!dec.Ok())
            return CommandOutcome::Fail(dec.error.message, dec.error.code, dec.error.path);
        const ExtrudeCurveRequest& req = *dec.value;

        CurveRailSnapshot profileSnap;
        std::string sourceName;
        SurfaceDiagnostic diag;
        if (!ResolveSource(host, ctx, req.profile, "/profile", profileSnap, sourceName, diag))
            return CommandOutcome::Fail(diag.message, diag.code, diag.path);

        OwnedCurveRailInput railIn;
        railIn.BuildFromSnapshot(profileSnap);
        const double resolveMs = ElapsedMilliseconds(resolveStart);

        const ClaySurfaceExtrudeCurveParams params = ToAbiExtrudeParams(req);
        auto binRes = kernels.ExtrudeCurveSurface(ctx, railIn.raw, params);
        if (!binRes) {
            std::string code, path, msg;
            ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/profile",
                                       "Extrude curve surface generation failed.", code, path, msg);
            return CommandOutcome::Fail(msg, code, path);
        }

        SurfaceGenerationResult gen = ConvertBinaryOutput(*binRes);
        std::vector<SurfaceSourceEvidence> sources{{
            profileSnap.sourceKind, profileSnap.sourceId, profileSnap.sourceRevision,
            profileSnap.valueHash,
            EstimateResolvedSampleCount(host, ctx, profileSnap, railIn, req.profileSampling),
        }};
        ExtrudeCurveRequest canonicalReq = req;
        canonicalReq.profile = CanonicalSource(req.profile, profileSnap);
        return PublishSurfaceMesh(host, ctx, op, req.output, "Extrude Curve",
                                  *binRes, gen, sources, resolveMs, EncodeExtrudeCurveRequest(canonicalReq));
    }

    if (op == "patch") {
        auto dec = DecodePatchRequest(argsObj);
        if (!dec.Ok())
            return CommandOutcome::Fail(dec.error.message, dec.error.code, dec.error.path);
        const PatchRequest& req = *dec.value;

        std::vector<CurveRailSnapshot> snaps;
        std::vector<OwnedCurveRailInput> railInputs;
        std::vector<ClaySurfacePatchBoundaryInput> boundaries;
        std::vector<CurveRailSamplingPolicy> policies;

        if (const auto* closed = std::get_if<PatchClosedBoundaryRequest>(&req.boundary.value)) {
            snaps.resize(1u);
            railInputs.resize(1u);
            boundaries.resize(1u);
            std::string ignoredName;
            SurfaceDiagnostic diag;
            if (!ResolveSource(host, ctx, closed->rail, "/boundary/rail", snaps[0], ignoredName, diag))
                return CommandOutcome::Fail(diag.message, diag.code, diag.path);
            railInputs[0].BuildFromSnapshot(snaps[0]);
            boundaries[0].struct_size = sizeof(ClaySurfacePatchBoundaryInput);
            boundaries[0].rail = railInputs[0].raw;
            boundaries[0].sampling = ToAbiSampling(closed->sampling);
            if (closed->corners) {
                boundaries[0].has_corners = CLAY_TRUE;
                for (size_t c = 0; c < 4u; ++c)
                    boundaries[0].corners[c] = (*closed->corners)[c];
            }
            policies.push_back(closed->sampling);
        } else {
            const auto& four = std::get<PatchFourSideBoundaryRequest>(req.boundary.value);
            snaps.resize(4u);
            railInputs.resize(4u);
            boundaries.resize(4u);
            for (size_t i = 0; i < 4u; ++i) {
                std::string ignoredName;
                SurfaceDiagnostic diag;
                if (!ResolveSource(host, ctx, four.sides[i].rail,
                                   "/boundary/sides/" + std::to_string(i) + "/rail",
                                   snaps[i], ignoredName, diag)) {
                    return CommandOutcome::Fail(diag.message, diag.code, diag.path);
                }
                railInputs[i].BuildFromSnapshot(snaps[i]);
                boundaries[i].struct_size = sizeof(ClaySurfacePatchBoundaryInput);
                boundaries[i].reverse = four.sides[i].reverse ? CLAY_TRUE : CLAY_FALSE;
                boundaries[i].rail = railInputs[i].raw;
                policies.push_back({});
            }
        }
        const double resolveMs = ElapsedMilliseconds(resolveStart);

        std::vector<ClaySurfacePatchConstraint> rawConstraints;
        const ClaySurfacePatchParams params = ToAbiPatchParams(req, rawConstraints);
        auto binRes = kernels.PatchSurface(ctx, boundaries, params);
        if (!binRes) {
            std::string code, path, msg;
            ParseStructuredKernelError(binRes.Error().message, "surface_generation_failed", "/boundary",
                                       "Patch surface generation failed.", code, path, msg);
            return CommandOutcome::Fail(msg, code, path);
        }

        SurfaceGenerationResult gen = ConvertBinaryOutput(*binRes);
        std::vector<SurfaceSourceEvidence> sources;
        sources.reserve(snaps.size());
        for (size_t i = 0; i < snaps.size(); ++i) {
            sources.push_back({
                snaps[i].sourceKind, snaps[i].sourceId, snaps[i].sourceRevision,
                snaps[i].valueHash,
                EstimateResolvedSampleCount(host, ctx, snaps[i], railInputs[i], policies[i]),
            });
        }
        PatchRequest canonicalReq = req;
        if (auto* closed = std::get_if<PatchClosedBoundaryRequest>(&canonicalReq.boundary.value)) {
            if (!snaps.empty())
                closed->rail = CanonicalSource(closed->rail, snaps[0]);
        } else if (auto* four = std::get_if<PatchFourSideBoundaryRequest>(&canonicalReq.boundary.value)) {
            for (size_t i = 0; i < 4u && i < snaps.size(); ++i)
                four->sides[i].rail = CanonicalSource(four->sides[i].rail, snaps[i]);
        }
        return PublishSurfaceMesh(host, ctx, op, req.output, "Patch",
                                  *binRes, gen, sources, resolveMs, EncodePatchRequest(canonicalReq));
    }

    return CommandOutcome::Fail("Unknown surface modeling operation.", "unknown_operation", "");
}

} // namespace clay::surface_modeling
