#include "SurfaceCommands.h"

#include "SurfaceKernelBridge.h"
#include "SurfaceTypes.h"

#include <functional>
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::surface_modeling {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandSpec;
using clay::ext::Json;
namespace s = clay::ext::schema;

constexpr int64_t kInt32Max = std::numeric_limits<int32_t>::max();

Json SchemaConst(std::string_view value, std::string_view desc = {}) {
    Json out = Json::Object({{"type", "string"}, {"const", std::string(value)}});
    if (!desc.empty()) out.Set("description", std::string(desc));
    return out;
}

Json SchemaNull(std::string_view desc = {}) {
    Json out = Json::Object({{"type", "null"}});
    if (!desc.empty()) out.Set("description", std::string(desc));
    return out;
}

Json SchemaOneOf(std::initializer_list<Json> variants, std::string_view desc = {}) {
    Json arr = Json::Array();
    for (const Json& v : variants) arr.Push(v);
    Json out = Json::Object({{"oneOf", std::move(arr)}});
    if (!desc.empty()) out.Set("description", std::string(desc));
    return out;
}

Json SchemaVec2(std::string_view desc = {}) {
    return s::Array(s::Number(), desc, 2, 2);
}

Json SchemaPrimId() {
    return s::String("Scene prim path.", 1, 256);
}

Json SchemaObj(Json props,
               std::initializer_list<std::string> required = {},
               std::string_view desc = {}) {
    Json req = Json::Array();
    for (const std::string& r : required) req.Push(r);
    Json out = Json::Object({
        {"type", "object"},
        {"properties", std::move(props)},
        {"required", std::move(req)},
        {"additionalProperties", false},
    });
    if (!desc.empty()) out.Set("description", std::string(desc));
    return out;
}

Json SchemaObjVec(Json props,
                  const std::vector<std::string>& required,
                  std::string_view desc = {}) {
    Json req = Json::Array();
    for (const std::string& r : required) req.Push(r);
    Json out = Json::Object({
        {"type", "object"},
        {"properties", std::move(props)},
        {"required", std::move(req)},
        {"additionalProperties", false},
    });
    if (!desc.empty()) out.Set("description", std::string(desc));
    return out;
}

Json RailSchema() {
    const Json frame = s::Object({
        {"origin", s::Vec3("World-space frame origin.")},
        {"xAxis", s::Vec3("World-space local X direction.")},
        {"yAxis", s::Vec3("World-space local Y direction.")},
        {"zAxis", s::Vec3("World-space local Z direction.")},
    }, {"origin", "xAxis", "yAxis", "zAxis"},
       "Optional reference frame used by Local semantic modeling inputs.");
    const Json objectSource = s::Object({
        {"kind", SchemaConst("curveObject")},
        {"curveId", SchemaPrimId()},
        {"expectedRevision", s::String({}, 1, 256)},
    }, {"kind", "curveId"});
    const Json inlineSource = s::Object({
        {"kind", SchemaConst("inline")},
        {"interpolation", SchemaConst("Linear")},
        {"closed", s::Bool()},
        {"space", SchemaConst("world")},
        {"points", s::Array(s::Vec3(), {}, 2, static_cast<int64_t>(kMaxInlineCurveRailPoints))},
        {"frame", frame},
    }, {"kind", "points"});
    const Json payloadSource = s::Object({
        {"kind", SchemaConst("payload")},
        {"payloadRef", s::String({}, 1, 256)},
        {"payloadType", SchemaConst(kCurveRailPayloadType)},
        {"expectedHash", s::String({}, 16, 16)},
    }, {"kind", "payloadRef", "payloadType"});
    return SchemaOneOf({objectSource, inlineSource, payloadSource});
}

Json SamplingSchema() {
    const int64_t maxSamples = static_cast<int64_t>(kMaxCurveRailSamples);
    return SchemaOneOf({
        s::Object({
            {"mode", SchemaConst("controlPoints")},
            {"maxSamples", s::Int(2, maxSamples)},
        }, {"mode"},
           "Exact rail/profile mode for Linear curves: preserve the authored control vertices without resampling."),
        s::Object({
            {"mode", SchemaConst("uniformCount")},
            {"count", s::Int(2, maxSamples)},
            {"maxSamples", s::Int(2, maxSamples)},
        }, {"mode", "count"},
           "Resampled rail/profile mode: evaluate a uniform requested number of divisions."),
        s::Object({
            {"mode", SchemaConst("maxSegmentLength")},
            {"maxSegmentLength", s::Number(1.0e-12)},
            {"maxSamples", s::Int(2, maxSamples)},
        }, {"mode", "maxSegmentLength"}),
    });
}

void AddOutputSchema(Json& props) {
    props.Set("name", s::String(
        "Optional requested mesh name. Rail generators derive a name from the primary curve when omitted.",
        1, 128));
    props.Set("id", SchemaPrimId());
    props.Set("winding", s::Enum({"counterClockwise", "clockwise"}));
    props.Set("generateUVs", s::Bool());
}

Json RevolveInputSchema() {
    const Json openEndsAxis = s::Object({
        {"mode", SchemaConst("openEnds")},
        {"flip", s::Bool("Reverse the resolved endpoint direction.")},
    }, {"mode"}, "Axis through an open profile's endpoints, originating at their midpoint.");
    const Json cardinalDirection = s::Object({
        {"kind", SchemaConst("cardinal")},
        {"axis", s::Enum({"x", "y", "z"}, "Cardinal direction in the requested space.")},
    }, {"kind", "axis"}, "Cardinal axis direction.");
    const Json vectorDirection = s::Object({
        {"kind", SchemaConst("vector")},
        {"vector", s::Vec3("Finite non-zero direction in the requested space.")},
    }, {"kind", "vector"}, "Custom axis direction.");
    const auto namedAnchor = [](const char* mode) {
        return s::Object({{"mode", SchemaConst(mode)}}, {"mode"}, "Deterministic axis anchor policy.");
    };
    const Json pointAnchor = s::Object({
        {"mode", SchemaConst("point")},
        {"point", s::Vec3("Exact world-space anchor point.")},
    }, {"mode", "point"}, "Exact point anchor.");
    const Json directionalAxis = s::Object({
        {"mode", SchemaConst("directional")},
        {"space", s::Enum({"local", "global"},
            "Interpret the direction in the rail reference frame or world space.")},
        {"direction", SchemaOneOf({cardinalDirection, vectorDirection})},
        {"anchor", SchemaOneOf({
            namedAnchor("nearestEndpoint"), namedAnchor("curveOrigin"),
            namedAnchor("boundsCenter"), namedAnchor("startPoint"),
            namedAnchor("endPoint"), pointAnchor})},
        {"flip", s::Bool("Reverse the resolved direction.")},
    }, {"mode", "space", "direction", "anchor"},
       "Parallel Local or Global axis placed by a deterministic anchor policy.");
    const Json explicitAxis = s::Object({
        {"mode", SchemaConst("explicit")},
        {"origin", s::Vec3("Exact world-space axis origin.")},
        {"direction", s::Vec3("Finite non-zero world-space direction.")},
        {"flip", s::Bool("Reverse the exact direction.")},
    }, {"mode", "origin", "direction"}, "Exact world-space axis line.");

    Json props = Json::Object({
        {"profile", RailSchema()},
        {"axis", SchemaOneOf({openEndsAxis, directionalAxis, explicitAxis},
                             "Semantic or exact revolve axis request.")},
        {"startAngleDegrees", s::Number()},
        {"sweepAngleDegrees", s::Number(-360.0, 360.0)},
        {"radialSegments", s::Int(3, 4096)},
        {"profileSampling", SamplingSchema()},
        {"capProfileStart", s::Bool()},
        {"capProfileEnd", s::Bool()},
        {"weldFullSweep", s::Bool()},
    });
    AddOutputSchema(props);
    return SchemaObj(std::move(props), {"profile", "axis"});
}

Json LoftInputSchema() {
    const Json section = s::Object({
        {"rail", RailSchema()},
        {"reverse", s::Bool()},
        {"seamOffset", s::Int(0, static_cast<int64_t>(kMaxCurveRailSamples - 1u))},
    }, {"rail"});
    Json props = Json::Object({
        {"sections", s::Array(section, {}, 2, 256)},
        {"sectionSampling", SamplingSchema()},
        {"correspondence", s::Enum({"explicit", "auto"})},
        {"longitudinalInterpolation", s::Enum(
            {"linear", "catmullRom"},
            "Interpolation through corresponding section vertices.")},
        {"spansPerPair", s::Int(1, 4096)},
        {"closeAcrossSections", s::Bool()},
        {"capStart", s::Bool()},
        {"capEnd", s::Bool()},
    });
    AddOutputSchema(props);
    return SchemaObj(std::move(props), {"sections"});
}

Json SweepProfileSchema() {
    return SchemaOneOf({
        s::Object({
            {"kind", SchemaConst("rail")},
            {"rail", RailSchema()},
            {"sampling", SamplingSchema()},
        }, {"kind", "rail", "sampling"}),
        s::Object({
            {"kind", SchemaConst("circle")},
            {"radius", s::Number(1.0e-12)},
            {"segments", s::Int(3, 1024)},
        }, {"kind", "radius"}),
        s::Object({
            {"kind", SchemaConst("rectangle")},
            {"width", s::Number(1.0e-12)},
            {"height", s::Number(1.0e-12)},
            {"widthSubdivisions", s::Int(1, 1024)},
            {"heightSubdivisions", s::Int(1, 1024)},
        }, {"kind", "width", "height"}),
        s::Object({
            {"kind", SchemaConst("ribbon")},
            {"width", s::Number(1.0e-12)},
            {"subdivisions", s::Int(1, 1024)},
        }, {"kind", "width"}),
    });
}

Json SweepInputSchema() {
    Json props = Json::Object({
        {"path", RailSchema()},
        {"pathSampling", SamplingSchema()},
        {"profile", SweepProfileSchema()},
        {"initialUp", s::Vec3(
            "Generated-profile reference direction. Projected perpendicular to the starting path tangent and normalized.")},
        {"frameMode", SchemaConst("parallelTransport")},
        {"twistDegrees", s::Number()},
        {"startScale", s::Number(1.0e-12, std::nullopt,
            "Profile scale at the path start. Selected Rail profiles require 1 so the authored attachment ring remains exact.")},
        {"endScale", s::Number(1.0e-12, std::nullopt,
            "Profile shape scale at the path end; Rail profile transport offsets are not scaled.")},
        {"capStart", s::Bool()},
        {"capEnd", s::Bool()},
        {"weldClosedPath", s::Bool()},
    });
    AddOutputSchema(props);
    return SchemaObj(std::move(props), {"path", "profile"});
}

Json ExtrudeInputSchema() {
    Json props = Json::Object({
        {"profile", RailSchema()},
        {"profileSampling", SamplingSchema()},
        {"direction", s::Vec3()},
        {"distance", s::Number()},
        {"sideSubdivisions", s::Int(1, 4096)},
        {"capStart", s::Bool()},
        {"capEnd", s::Bool()},
    });
    AddOutputSchema(props);
    return SchemaObj(std::move(props), {"profile", "direction", "distance"});
}

Json PatchInputSchema() {
    const Json closedBoundary = s::Object({
        {"kind", SchemaConst("closedRail")},
        {"rail", RailSchema()},
        {"sampling", SamplingSchema()},
        {"corners", s::Array(
            s::Number(0.0, 1.0, "Normalized boundary parameter."),
            "Four strictly increasing corner parameters for rectangular topology.", 4, 4)},
    }, {"kind", "rail"},
       "One simple closed boundary. Corners opt into structured quad topology.");
    const Json side = s::Object({
        {"rail", RailSchema()},
        {"reverse", s::Bool("Reverse this side before ordered boundary assembly.")},
    }, {"rail"});
    const Json fourSides = s::Object({
        {"kind", SchemaConst("fourSides")},
        {"sides", s::Array(side, "Four ordered open sides around the boundary.", 4, 4)},
    }, {"kind", "sides"}, "Four ordered sides for a rectangular all-quad parameter grid.");
    const Json referencePlane = s::Object({
        {"origin", s::Vec3("World-space plane origin.")},
        {"normal", s::Vec3("Finite non-zero plane normal.")},
        {"xAxis", s::Vec3("Finite direction projected into the plane for parameter X.")},
    }, {"origin", "normal", "xAxis"});
    const Json resolution = s::Object({
        {"targetEdgeLength", s::Number(0.0, std::nullopt,
            "Triangle sampling spacing; zero derives it from boundary samples.")},
        {"maxInteriorPoints", s::Int(1, static_cast<int64_t>(kMaxIndexedMeshPoints))},
        {"uSegments", s::Int(2, 4096)},
        {"vSegments", s::Int(2, 4096)},
    });
    const Json fairing = s::Object({
        {"mode", s::Enum({"none", "membrane", "thinPlate", "membraneAndBending"})},
        {"membraneWeight", s::Number(0.0)},
        {"bendingWeight", s::Number(0.0)},
    });
    const Json constraint = s::Object({
        {"kind", SchemaConst("position")},
        {"uv", SchemaVec2("Normalized output-domain location strictly inside the boundary.")},
        {"position", s::Vec3("Requested world-space surface position.")},
        {"weight", s::Number(1.0e-12, std::nullopt, "Positive soft-constraint weight.")},
        {"hard", s::Bool("Pin the center topology vertex exactly.")},
        {"radius", s::Number(0.0, std::nullopt,
            "Geodesic influence radius over the initialized surface in stage units; zero constrains only the center vertex.")},
        {"falloff", s::Enum({"linear", "smoothStep", "smootherStep"},
            "Attenuation from the constraint center to its radius.")},
    }, {"kind", "uv", "position"});

    Json props = Json::Object({
        {"boundary", SchemaOneOf({closedBoundary, fourSides})},
        {"topology", s::Enum({"automatic", "triangulated", "rectangularQuads"})},
        {"parameterization", s::Enum({"automatic", "bestFitPlane", "referencePlane", "harmonicDisk"})},
        {"referencePlane", referencePlane},
        {"resolution", resolution},
        {"fairing", fairing},
        {"positionConstraints", s::Array(constraint, {}, 0, 1024)},
    });
    AddOutputSchema(props);
    return SchemaObj(std::move(props), {"boundary"});
}

Json ResultSchema(bool includeResolvedAxis = false,
                  bool includeResolvedSweepAttachment = false,
                  bool includePatch = false) {
    const int64_t maxSamples = static_cast<int64_t>(kMaxCurveRailSamples);
    const int64_t maxPts = static_cast<int64_t>(kMaxIndexedMeshPoints);
    const int64_t maxFaces = static_cast<int64_t>(kMaxIndexedMeshFaces);

    const Json source = s::Object({
        {"kind", s::Enum({"curveObject", "inline", "payload"})},
        {"sourceId", s::String({}, 0, 256)},
        {"sourceRevision", s::String({}, 0, 256)},
        {"valueHash", s::String({}, 16, 16)},
        {"resolvedSampleCount", s::Int(2, maxSamples)},
    }, {"kind", "sourceId", "sourceRevision", "valueHash", "resolvedSampleCount"});
    const Json topology = s::Object({
        {"vertexCount", s::Int(1, maxPts)},
        {"edgeCount", s::Int(1, kInt32Max)},
        {"faceCount", s::Int(1, maxFaces)},
        {"quadCount", s::Int(0, maxFaces)},
        {"triangleCount", s::Int(0, maxFaces)},
        {"boundaryLoopCount", s::Int(0, kInt32Max)},
        {"connectedShellCount", s::Int(1, kInt32Max)},
        {"manifold", s::Bool()},
        {"consistentlyWound", s::Bool()},
    }, {"vertexCount", "edgeCount", "faceCount", "quadCount",
        "triangleCount", "boundaryLoopCount", "connectedShellCount",
        "manifold", "consistentlyWound"});
    const Json region = s::Object({
        {"name", s::String({}, 1, 64)},
        {"identityMode", s::Enum({"inline", "range"})},
        {"faceIds", s::Array(s::Int(0, kInt32Max), {}, 0, static_cast<int64_t>(kMaxInlineIndexedMeshFaces))},
        {"faceIdRange", s::Object({
            {"first", s::Int(0, kInt32Max)},
            {"count", s::Int(0, maxFaces)},
        }, {"first", "count"})},
    }, {"name", "identityMode", "faceIds", "faceIdRange"});
    const Json section = s::Object({
        {"reverse", s::Bool()},
        {"seamOffset", s::Int(0, maxSamples - 1)},
    }, {"reverse", "seamOffset"});
    const Json warning = s::Object({
        {"code", s::String({}, 1, 128)},
        {"path", s::String({}, 0, 256)},
        {"message", s::String({}, 1, 512)},
    }, {"code", "path", "message"});
    const Json performance = s::Object({
        {"resolve", s::Number(0.0)},
        {"sample", s::Number(0.0)},
        {"emit", s::Number(0.0)},
        {"validate", s::Number(0.0)},
        {"previewReplacement", s::Number(0.0)},
        {"publication", s::Number(0.0)},
    }, {"resolve", "sample", "emit", "validate", "previewReplacement", "publication"});

    Json props = Json::Object({
        {"id", SchemaPrimId()},
        {"name", s::String({}, 1, 128)},
        {"revision", s::String({}, 1, 128)},
        {"valueHash", s::String({}, 16, 16)},
        {"sources", s::Array(source, {}, 1, 258)},
        {"topology", topology},
        {"regions", s::Array(region, {}, 1, 16)},
        {"resolvedSections", s::Array(section, {}, 0, 256)},
        {"poleCount", s::Int(0, maxPts)},
        {"geometricSeamWelded", s::Bool()},
        {"uvSeamAuthored", s::Bool()},
        {"performanceMilliseconds", performance},
        {"warnings", s::Array(warning, {}, 0, 64)},
    });
    std::vector<std::string> required{
        "id", "name", "revision", "valueHash", "sources", "topology",
        "regions", "resolvedSections", "poleCount", "geometricSeamWelded",
        "uvSeamAuthored", "performanceMilliseconds", "warnings"};

    if (includeResolvedAxis) {
        props.Set("resolvedAxis", s::Object({
            {"requestedMode", s::Enum({"openEnds", "directional", "explicit"},
                "Axis mode authored by the caller.")},
            {"origin", s::Vec3("Resolved world-space axis origin.")},
            {"direction", s::Vec3("Resolved normalized world-space direction.")},
            {"anchor", s::Enum({
                "openEnds", "nearestEndpoint", "curveOrigin",
                "boundsCenter", "startPoint", "endPoint", "point", "explicit"},
                "Resolved origin-selection policy.")},
            {"anchorPointIndex", SchemaOneOf({
                s::Int(0, maxSamples - 1, "Chosen start or end control-point index."),
                SchemaNull("No profile point was selected as the anchor.")},
                "Chosen endpoint index when the anchor selects one.")},
        }, {"requestedMode", "origin", "direction", "anchor", "anchorPointIndex"},
           "Exact axis line and anchor decision used by the geometry kernel."));
        required.push_back("resolvedAxis");
    }

    if (includeResolvedSweepAttachment) {
        props.Set("resolvedSweepAttachment", s::Object({
            {"pathReversed", s::Bool("Whether the open path was reversed so its nearest endpoint became the attachment side.")},
            {"leadInTrimmed", s::Bool("Whether a leading path portion behind the profile plane was removed.")},
            {"profileWindingReversed", s::Bool("Whether face winding was normalized against the resolved starting rail direction while preserving profile CV positions.")},
            {"pathAttachment", s::Vec3("Resolved world-space path point used to transport the profile offset.")},
            {"profileCenter", s::Vec3("World-space center of the preserved starting profile.")},
            {"transportedOffset", s::Vec3("World-space profile-center offset from the resolved path attachment.")},
        }, {"pathReversed", "leadInTrimmed", "profileWindingReversed",
            "pathAttachment", "profileCenter", "transportedOffset"},
           "Resolved automatic attachment decisions for a selected Rail profile. Omitted for generated profiles."));
    }

    if (includePatch) {
        props.Set("patch", s::Object({
            {"resolvedTopology", s::Enum({"triangulated", "rectangularQuads"})},
            {"resolvedParameterization", s::Enum({"bestFitPlane", "referencePlane", "harmonicDisk"})},
            {"boundarySampleCount", s::Int(3, maxSamples)},
            {"interiorVertexCount", s::Int(0, maxPts)},
            {"resolvedConstraintCount", s::Int(0, 1024)},
            {"solveIterations", s::Int(0, kInt32Max)},
            {"converged", s::Bool()},
            {"energyBefore", s::Number(0.0)},
            {"energyAfter", s::Number(0.0)},
            {"maximumBoundaryDeviation", s::Number(0.0)},
            {"maximumConstraintDeviation", s::Number(0.0)},
            {"minimumTriangleAngleDegrees", s::Number(0.0, 180.0)},
            {"maximumTriangleAspectRatio", s::Number(0.0)},
            {"parameterFoldoverCount", s::Int(0, maxFaces)},
        }, {"resolvedTopology", "resolvedParameterization",
            "boundarySampleCount", "interiorVertexCount",
            "resolvedConstraintCount", "solveIterations", "converged",
            "energyBefore", "energyAfter", "maximumBoundaryDeviation",
            "maximumConstraintDeviation", "minimumTriangleAngleDegrees",
            "maximumTriangleAspectRatio", "parameterFoldoverCount"},
           "Resolved Patch topology, parameterization, solver, and quality evidence."));
        required.push_back("patch");
    }

    return SchemaObjVec(std::move(props), required);
}

Json InlineRailExample(bool closed = false) {
    return Json::Object({
        {"kind", "inline"},
        {"points", Json::Array({
            Json::Array({1, 0, 0}),
            Json::Array({1, 1, 0}),
            Json::Array({0.5, 2, 0}),
        })},
        {"closed", closed},
    });
}

Json ExampleResult(std::string name,
                   std::string_view resolvedAxisMode = {},
                   bool includePatch = false) {
    Json result = Json::Object({
        {"id", "/World/GeneratedMesh"},
        {"name", std::move(name)},
        {"revision", "1:1"},
        {"valueHash", "0000000000000000"},
        {"sources", Json::Array({Json::Object({
            {"kind", "inline"},
            {"sourceId", ""},
            {"sourceRevision", ""},
            {"valueHash", "0000000000000000"},
            {"resolvedSampleCount", 3},
        })})},
        {"topology", Json::Object({
            {"vertexCount", 3},
            {"edgeCount", 3},
            {"faceCount", 1},
            {"quadCount", 0},
            {"triangleCount", 1},
            {"boundaryLoopCount", 1},
            {"connectedShellCount", 1},
            {"manifold", true},
            {"consistentlyWound", true},
        })},
        {"regions", Json::Array({Json::Object({
            {"name", includePatch ? "patch" : "body"},
            {"identityMode", "inline"},
            {"faceIds", Json::Array({0})},
            {"faceIdRange", Json::Object({{"first", 0}, {"count", 1}})},
        })})},
        {"resolvedSections", Json::Array()},
        {"poleCount", 0},
        {"geometricSeamWelded", false},
        {"uvSeamAuthored", false},
        {"performanceMilliseconds", Json::Object({
            {"resolve", 0.0},
            {"sample", 0.0},
            {"emit", 0.0},
            {"validate", 0.0},
            {"previewReplacement", 0.0},
            {"publication", 0.0},
        })},
        {"warnings", Json::Array()},
    });
    if (!resolvedAxisMode.empty()) {
        result.Set("resolvedAxis", Json::Object({
            {"requestedMode", std::string(resolvedAxisMode)},
            {"origin", Json::Array({0.75, 1.0, 0.0})},
            {"direction", Json::Array({-0.242535625, 0.9701425, 0.0})},
            {"anchor", "openEnds"},
            {"anchorPointIndex", nullptr},
        }));
    }
    if (includePatch) {
        result.Set("patch", Json::Object({
            {"resolvedTopology", "triangulated"},
            {"resolvedParameterization", "bestFitPlane"},
            {"boundarySampleCount", 6},
            {"interiorVertexCount", 1},
            {"resolvedConstraintCount", 0},
            {"solveIterations", 1},
            {"converged", true},
            {"energyBefore", 1.0},
            {"energyAfter", 0.5},
            {"maximumBoundaryDeviation", 0.0},
            {"maximumConstraintDeviation", 0.0},
            {"minimumTriangleAngleDegrees", 30.0},
            {"maximumTriangleAspectRatio", 2.0},
            {"parameterFoldoverCount", 0},
        }));
    }
    return result;
}

CommandSpec MakeSurfaceCommandSpec(
    std::string id,
    std::string name,
    std::string description,
    const Json& inputSchema,
    const Json& resultSchema,
    const Json& exampleArgs,
    const Json& exampleResult,
    std::function<CommandOutcome(ClayCommandContext*, std::string_view)> exec) {
    CommandSpec spec;
    spec.id = std::move(id);
    spec.displayName = std::move(name);
    spec.description = std::move(description);
    spec.category = "Mesh/Generate";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.isUndoable = true;
    spec.isRepeatable = true;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_REQUIRES_EXIT_ISOLATION;
    spec.inputSchemaJson = inputSchema.Dump();
    spec.resultSchemaJson = resultSchema.Dump();
    spec.sampleInputJson = exampleArgs.Dump();
    spec.sampleResultJson = exampleResult.Dump();
    spec.execute = std::move(exec);
    return spec;
}

} // namespace

bool RegisterSurfaceModelingCommands(const clay::ext::HostContext& host,
                                     clay::ext::CommandRegistry& registry,
                                     std::string& error) {
    {
        const Json exampleArgs = Json::Object({
            {"profile", InlineRailExample()},
            {"axis", Json::Object({{"mode", "openEnds"}})},
        });
        auto spec = MakeSurfaceCommandSpec(
            "mesh.revolve", "Revolve",
            "Projects one virtual, payload, or CurveObject profile onto its least-squares average plane containing the resolved axis, then revolves it into a baked polygon mesh.",
            RevolveInputSchema(),
            ResultSchema(true, false, false),
            exampleArgs,
            ExampleResult("curve_revolve", "openEnds", false),
            [host](ClayCommandContext* ctx, std::string_view args) {
                return ExecuteSurfaceCommand(host, ctx, "revolve", args);
            });
        if (auto r = registry.Register(host, std::move(spec)); !r) {
            error = r.Error().message;
            return false;
        }
    }

    {
        const Json exampleArgs = Json::Object({
            {"sections", Json::Array({
                Json::Object({{"rail", InlineRailExample(true)}}),
                Json::Object({{"rail", InlineRailExample(true)}}),
            })},
        });
        auto spec = MakeSurfaceCommandSpec(
            "mesh.loft", "Loft",
            "Lofts an explicitly ordered list of virtual, payload, or CurveObject sections into a baked polygon mesh.",
            LoftInputSchema(),
            ResultSchema(false, false, false),
            exampleArgs,
            ExampleResult("Loft", {}, false),
            [host](ClayCommandContext* ctx, std::string_view args) {
                return ExecuteSurfaceCommand(host, ctx, "loft", args);
            });
        if (auto r = registry.Register(host, std::move(spec)); !r) {
            error = r.Error().message;
            return false;
        }
    }

    {
        const Json exampleArgs = Json::Object({
            {"path", InlineRailExample()},
            {"profile", Json::Object({{"kind", "circle"}, {"radius", 0.25}})},
        });
        auto spec = MakeSurfaceCommandSpec(
            "mesh.sweep", "Sweep",
            "Sweeps a rail or generated profile along a path using deterministic parallel transport; rail profiles preserve their authored starting placement and transported path offset.",
            SweepInputSchema(),
            ResultSchema(false, true, false),
            exampleArgs,
            ExampleResult("Sweep", {}, false),
            [host](ClayCommandContext* ctx, std::string_view args) {
                return ExecuteSurfaceCommand(host, ctx, "sweep", args);
            });
        if (auto r = registry.Register(host, std::move(spec)); !r) {
            error = r.Error().message;
            return false;
        }
    }

    {
        const Json exampleArgs = Json::Object({
            {"profile", InlineRailExample(true)},
            {"direction", Json::Array({0, 0, 1})},
            {"distance", 1},
        });
        auto spec = MakeSurfaceCommandSpec(
            "mesh.extrudeCurve", "Extrude Curve",
            "Extrudes one simple closed planar rail into a capped or open baked polygon mesh.",
            ExtrudeInputSchema(),
            ResultSchema(false, false, false),
            exampleArgs,
            ExampleResult("Extrude Curve", {}, false),
            [host](ClayCommandContext* ctx, std::string_view args) {
                return ExecuteSurfaceCommand(host, ctx, "extrudeCurve", args);
            });
        if (auto r = registry.Register(host, std::move(spec)); !r) {
            error = r.Error().message;
            return false;
        }
    }

    {
        const Json boundary = Json::Object({
            {"kind", "closedRail"},
            {"rail", Json::Object({
                {"kind", "inline"},
                {"closed", true},
                {"points", Json::Array({
                    Json::Array({0, 0, 0}), Json::Array({3, 0, 0}),
                    Json::Array({3, 1, 0}), Json::Array({1, 1, 0}),
                    Json::Array({1, 3, 0}), Json::Array({0, 3, 0}),
                })},
            })},
            {"sampling", Json::Object({{"mode", "uniformCount"}, {"count", 32}})},
        });
        const Json exampleArgs = Json::Object({
            {"boundary", boundary},
            {"topology", "triangulated"},
            {"parameterization", "automatic"},
            {"resolution", Json::Object({{"targetEdgeLength", 0.35}})},
            {"fairing", Json::Object({{"mode", "thinPlate"}})},
        });
        auto spec = MakeSurfaceCommandSpec(
            "mesh.patch", "Patch",
            "Spans one simple closed boundary or four ordered sides with a constrained-Delaunay triangle patch or structured all-quad grid, then applies explicit membrane or thin-plate fairing.",
            PatchInputSchema(),
            ResultSchema(false, false, true),
            exampleArgs,
            ExampleResult("Patch", {}, true),
            [host](ClayCommandContext* ctx, std::string_view args) {
                return ExecuteSurfaceCommand(host, ctx, "patch", args);
            });
        if (auto r = registry.Register(host, std::move(spec)); !r) {
            error = r.Error().message;
            return false;
        }
    }

    return true;
}

} // namespace clay::surface_modeling
