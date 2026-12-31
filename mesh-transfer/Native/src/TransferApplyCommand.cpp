#include "TransferApplyCommand.h"

#include "TransferSnapshot.h"
#include "TransferSolver.h"
#include "TransferTextureImage.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string_view>

namespace clay::transfer {
namespace {

struct ExpectedMeshRevision {
    uint64_t instanceSerial = 0u;
    uint64_t topology = 0u;
    uint64_t positions = 0u;
    uint64_t attributes = 0u;
    uint64_t transform = 0u;
};

struct SurfaceLocatorArg {
    uint32_t faceId = 0u;
    std::array<int, 3> triangle{-1, -1, -1};
    Vec3 barycentric{1.0f, 0.0f, 0.0f};
    Vec3 localPosition{};
    Vec3 localNormal{0.0f, 1.0f, 0.0f};
};

struct LandmarkArg {
    uint64_t id = 0u;
    float weight = 1.0f;
    SurfaceLocatorArg source;
    SurfaceLocatorArg target;
};

struct TransferApplyArgs {
    std::string sourceMeshId;
    std::string targetMeshId;
    ExpectedMeshRevision sourceRevision;
    ExpectedMeshRevision targetRevision;
    std::vector<LandmarkArg> landmarks;
    TransferSolverOptions options;
    bool transferPositions = false;
    bool transferNormals = false;
    std::vector<TransferPrimvarSelection> primvars;
    std::vector<TransferTextureSelection> textures;
};

struct PreparedTextureFile {
    std::string finalPath;
    std::string temporaryPath;
    TransferTextureDestinationMode mode = TransferTextureDestinationMode::CreateNew;
    uint64_t expectedFingerprint = 0u;
    std::vector<uint8_t> beforeBytes;
    std::vector<uint8_t> afterBytes;
    std::string materialId;
    std::string filePropertyPath;
    bool promoted = false;
};

struct TextureRuntimeInput {
    std::optional<TransferMaterialTextureUse> targetUse;
    std::vector<TransferMaterialTextureUse> sources;
    uint64_t destinationFingerprint = 0u;
};

std::mutex& PreparedCacheMutex() {
    static std::mutex m;
    return m;
}

std::optional<TransferPreparedStageCache>& PreparedCacheSlot() {
    static std::optional<TransferPreparedStageCache> slot;
    return slot;
}

std::string LowercaseExtension(std::string_view filePath) {
    std::string ext = std::filesystem::path(std::string(filePath)).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

const char* PrimvarDomainName(PrimvarDomain domain) noexcept {
    switch (domain) {
        case PrimvarDomain::Constant:    return "Constant";
        case PrimvarDomain::Vertex:      return "Vertex";
        case PrimvarDomain::Uniform:     return "Uniform";
        case PrimvarDomain::FaceVarying: return "FaceVarying";
        case PrimvarDomain::Varying:     return "Varying";
    }
    return "Vertex";
}

ClayPrimvarDomain ToClayPrimvarDomain(PrimvarDomain domain) noexcept {
    switch (domain) {
        case PrimvarDomain::Constant:    return CLAY_PRIMVAR_DOMAIN_CONSTANT;
        case PrimvarDomain::Vertex:      return CLAY_PRIMVAR_DOMAIN_VERTEX;
        case PrimvarDomain::Uniform:     return CLAY_PRIMVAR_DOMAIN_UNIFORM;
        case PrimvarDomain::FaceVarying: return CLAY_PRIMVAR_DOMAIN_FACE_VARYING;
        case PrimvarDomain::Varying:     return CLAY_PRIMVAR_DOMAIN_VARYING;
    }
    return CLAY_PRIMVAR_DOMAIN_VERTEX;
}

const char* PrimvarConflictName(TransferPrimvarConflict c) noexcept {
    switch (c) {
        case TransferPrimvarConflict::Replace: return "Replace";
        case TransferPrimvarConflict::Skip:    return "Skip";
        case TransferPrimvarConflict::Rename:  return "Rename";
    }
    return "Replace";
}

Json ExpectedRevisionValue(const ExpectedMeshRevision& rev) {
    return Json::Object({
        {"instanceSerial", EncodeCanonicalUint64String(rev.instanceSerial)},
        {"topology", EncodeCanonicalUint64String(rev.topology)},
        {"positions", EncodeCanonicalUint64String(rev.positions)},
        {"attributes", EncodeCanonicalUint64String(rev.attributes)},
        {"transform", EncodeCanonicalUint64String(rev.transform)},
    });
}

ExpectedMeshRevision RevisionOfSnapshot(const TransferMeshSnapshot& s) {
    return {
        s.instanceSerial,
        s.topologyRevision.value,
        s.positionRevision.value,
        s.attributeRevision.value,
        s.transformRevision.value,
    };
}

bool MatchesRevision(const TransferMeshSnapshot& s, const ExpectedMeshRevision& e) noexcept {
    return s.instanceSerial == e.instanceSerial &&
           s.topologyRevision.value == e.topology &&
           s.positionRevision.value == e.positions &&
           s.attributeRevision.value == e.attributes &&
           s.transformRevision.value == e.transform;
}

Json SolverOptionsValue(const TransferSolverOptions& o) {
    return Json::Object({
        {"solveSpace", o.solveSpace == TransferSolveSpace::Local ? "Local" : "World"},
        {"allowUniformScale", o.allowUniformScale},
        {"maximumGraphNodes", static_cast<int64_t>(o.maximumGraphNodes)},
        {"graphNeighborCount", static_cast<int64_t>(o.graphNeighborCount)},
        {"vertexInfluenceCount", static_cast<int64_t>(o.vertexInfluenceCount)},
        {"nonRigidIterations", o.nonRigidIterations},
        {"icpLevels", o.icpLevels},
        {"landmarkWeight", static_cast<double>(o.landmarkWeight)},
        {"rigidityWeight", static_cast<double>(o.rigidityWeight)},
        {"surfaceWeight", static_cast<double>(o.surfaceWeight)},
        {"maximumDistanceFraction", static_cast<double>(o.maximumDistanceFraction)},
        {"minimumNormalAgreement", static_cast<double>(o.minimumNormalAgreement)},
        {"maximumStretch", static_cast<double>(o.maximumStretch)},
    });
}

Json PrimvarSelectionValue(const TransferPrimvarSelection& p) {
    return Json::Object({
        {"sourceName", p.sourceName},
        {"sourceDomain", PrimvarDomainName(p.sourceDomain)},
        {"conflict", PrimvarConflictName(p.conflict)},
        {"targetName", p.targetName},
    });
}

Json TextureSelectionValue(const TransferTextureSelection& t) {
    Json sources = Json::Array();
    sources.MutableArray().reserve(t.sources.size());
    for (const auto& s : t.sources) {
        Json item = Json::Object({
            {"materialId", s.materialId},
            {"authoredPath", s.authoredPath},
            {"resolvedPath", s.resolvedPath},
            {"component", TransferTextureComponentName(s.component)},
            {"normalScale", static_cast<double>(s.normalScale)},
        });
        if (!s.nativeKey.empty())
            item.Set("nativeKey", s.nativeKey);
        sources.Push(std::move(item));
    }
    Json obj = Json::Object({
        {"channel", TransferTextureChannelName(t.channel)},
        {"sourceUvSet", t.sourceUvSetIndex},
        {"targetUvSet", t.targetUvSetIndex},
        {"width", t.width},
        {"height", t.height},
        {"paddingPixels", t.paddingPixels},
        {"targetMaterialId", t.targetMaterialId},
        {"expectedTargetAuthoredPath", t.expectedTargetAuthoredPath},
        {"expectedTargetNormalScale", static_cast<double>(t.expectedTargetNormalScale)},
        {"fallbackResolvedPath", t.fallbackResolvedPath},
        {"destinationMode", TextureDestinationModeName(t.destinationMode)},
        {"outputPath", t.outputPath},
        {"authoredOutputPath", t.authoredOutputPath},
        {"sources", std::move(sources)},
    });
    if (!t.expectedTargetKey.empty())
        obj.Set("expectedTargetKey", t.expectedTargetKey);
    return obj;
}

Json BuildCanonicalArguments(const TransferApplyArgs& args) {
    Json landmarks = Json::Array();
    landmarks.MutableArray().reserve(args.landmarks.size());
    const auto encLoc = [](const SurfaceLocatorArg& loc) {
        return Json::Object({
            {"faceId", static_cast<int64_t>(loc.faceId)},
            {"triangle", Json::Array({loc.triangle[0], loc.triangle[1], loc.triangle[2]})},
            {"barycentric", EncodeVec3(loc.barycentric)},
            {"localPosition", EncodeVec3(loc.localPosition)},
            {"localNormal", EncodeVec3(loc.localNormal)},
        });
    };
    for (const auto& lm : args.landmarks) {
        landmarks.Push(Json::Object({
            {"id", EncodeCanonicalUint64String(lm.id)},
            {"weight", static_cast<double>(lm.weight)},
            {"source", encLoc(lm.source)},
            {"target", encLoc(lm.target)},
        }));
    }
    Json primvars = Json::Array();
    for (const auto& p : args.primvars) primvars.Push(PrimvarSelectionValue(p));
    Json textures = Json::Array();
    for (const auto& t : args.textures) textures.Push(TextureSelectionValue(t));

    return Json::Object({
        {"sourceMeshId", args.sourceMeshId},
        {"targetMeshId", args.targetMeshId},
        {"expectedSource", ExpectedRevisionValue(args.sourceRevision)},
        {"expectedTarget", ExpectedRevisionValue(args.targetRevision)},
        {"landmarks", std::move(landmarks)},
        {"solverOptions", SolverOptionsValue(args.options)},
        {"vertexPositions", args.transferPositions},
        {"transferNormals", args.transferNormals},
        {"primvars", std::move(primvars)},
        {"textures", std::move(textures)},
    });
}

bool FailArg(std::string& outErr, std::string_view code, std::string_view path, std::string_view msg) {
    outErr = StructuredErrorJson(code, path, msg);
    return false;
}

bool DecodeRevisionArg(const Json& v, std::string_view path, ExpectedMeshRevision& out, std::string& err) {
    if (!v.IsObject()) return FailArg(err, "invalid_type", path, "Expected revision object.");
    auto reqU64 = [&](const char* key, uint64_t& dst) {
        const Json* fv = v.Get(key);
        std::string uErr;
        if (!fv || !DecodeCanonicalUint64String(*fv, dst, &uErr)) {
            FailArg(err, "invalid_value", std::string(path) + "/" + key,
                    uErr.empty() ? "Expected canonical uint64 string." : uErr);
            return false;
        }
        return true;
    };
    return reqU64("instanceSerial", out.instanceSerial) &&
           reqU64("topology", out.topology) &&
           reqU64("positions", out.positions) &&
           reqU64("attributes", out.attributes) &&
           reqU64("transform", out.transform);
}

bool DecodeLocatorArg(const Json& v, std::string_view path, SurfaceLocatorArg& out, std::string& err) {
    if (!v.IsObject()) return FailArg(err, "invalid_type", path, "Expected locator object.");
    int fid = -1;
    const Json* fv = v.Get("faceId");
    if (!fv || !DecodeStrictInt(*fv, fid) || fid < 0)
        return FailArg(err, "invalid_value", std::string(path) + "/faceId", "Expected non-negative faceId.");
    out.faceId = static_cast<uint32_t>(fid);

    const Json* tv = v.Get("triangle");
    if (!tv || !tv->IsArray() || tv->AsArray().size() != 3u)
        return FailArg(err, "invalid_value", std::string(path) + "/triangle", "Expected 3 triangle indices.");
    for (size_t i = 0; i < 3u; ++i) {
        int c = -1;
        if (!DecodeStrictInt(tv->AsArray()[i], c) || c < 0)
            return FailArg(err, "invalid_value", std::string(path) + "/triangle", "Expected non-negative vertex index.");
        out.triangle[i] = c;
    }

    const Json* bv = v.Get("barycentric");
    const Json* pv = v.Get("localPosition");
    const Json* nv = v.Get("localNormal");
    if (!bv || !DecodeVec3(*bv, out.barycentric) ||
        !pv || !DecodeVec3(*pv, out.localPosition) ||
        !nv || !DecodeVec3(*nv, out.localNormal)) {
        return FailArg(err, "invalid_value", path, "Expected finite Vec3 barycentric, localPosition, localNormal.");
    }
    return true;
}

bool DecodeApplyArgs(std::string_view argsJson, TransferApplyArgs& out, std::string& err) {
    Json root;
    std::string parseErr;
    if (!Json::Parse(argsJson.empty() ? "{}" : argsJson, root, &parseErr) || !root.IsObject())
        return FailArg(err, "invalid_json", "/", parseErr.empty() ? "Expected JSON object." : parseErr);

    const auto reqStr = [&](const Json& obj, const char* key, std::string& dst, std::string_view p) {
        const Json* v = obj.Get(key);
        if (!v || !v->IsString())
            return FailArg(err, "invalid_type", std::string(p) + "/" + key, "Expected string.");
        dst = v->AsString();
        return true;
    };
    const auto reqBool = [&](const Json& obj, const char* key, bool& dst, std::string_view p) {
        const Json* v = obj.Get(key);
        if (!v || !v->IsBool())
            return FailArg(err, "invalid_type", std::string(p) + "/" + key, "Expected boolean.");
        dst = v->AsBool();
        return true;
    };
    const auto reqInt = [&](const Json& obj, const char* key, int& dst, std::string_view p) {
        const Json* v = obj.Get(key);
        if (!v || !DecodeStrictInt(*v, dst))
            return FailArg(err, "invalid_type", std::string(p) + "/" + key, "Expected integer.");
        return true;
    };
    const auto reqFloat = [&](const Json& obj, const char* key, float& dst, std::string_view p) {
        const Json* v = obj.Get(key);
        if (!v || !DecodeFiniteFloat(*v, dst))
            return FailArg(err, "invalid_type", std::string(p) + "/" + key, "Expected finite number.");
        return true;
    };

    if (!reqStr(root, "sourceMeshId", out.sourceMeshId, "") ||
        !reqStr(root, "targetMeshId", out.targetMeshId, "")) {
        return false;
    }

    const Json* es = root.Get("expectedSource");
    const Json* et = root.Get("expectedTarget");
    if (!es || !DecodeRevisionArg(*es, "/expectedSource", out.sourceRevision, err)) return false;
    if (!et || !DecodeRevisionArg(*et, "/expectedTarget", out.targetRevision, err)) return false;

    const Json* lms = root.Get("landmarks");
    if (!lms || !lms->IsArray())
        return FailArg(err, "invalid_type", "/landmarks", "Expected landmarks array.");
    for (size_t i = 0; i < lms->AsArray().size(); ++i) {
        const std::string lp = "/landmarks/" + std::to_string(i);
        const Json& item = lms->AsArray()[i];
        if (!item.IsObject()) return FailArg(err, "invalid_type", lp, "Expected landmark object.");
        LandmarkArg lm;
        const Json* idv = item.Get("id");
        if (!idv || !DecodeCanonicalUint64String(*idv, lm.id))
            return FailArg(err, "invalid_value", lp + "/id", "Expected canonical uint64 string.");
        if (!reqFloat(item, "weight", lm.weight, lp) || lm.weight <= 0.0f)
            return FailArg(err, "invalid_value", lp + "/weight", "Weight must be positive.");
        const Json* sv = item.Get("source");
        const Json* tv = item.Get("target");
        if (!sv || !DecodeLocatorArg(*sv, lp + "/source", lm.source, err)) return false;
        if (!tv || !DecodeLocatorArg(*tv, lp + "/target", lm.target, err)) return false;
        out.landmarks.push_back(std::move(lm));
    }

    const Json* ov = root.Get("solverOptions");
    if (!ov || !ov->IsObject())
        return FailArg(err, "invalid_type", "/solverOptions", "Expected solverOptions object.");
    std::string spaceStr;
    int maxNodes = 0, neigh = 0, infl = 0;
    if (!reqStr(*ov, "solveSpace", spaceStr, "/solverOptions") ||
        !reqBool(*ov, "allowUniformScale", out.options.allowUniformScale, "/solverOptions") ||
        !reqInt(*ov, "maximumGraphNodes", maxNodes, "/solverOptions") ||
        !reqInt(*ov, "graphNeighborCount", neigh, "/solverOptions") ||
        !reqInt(*ov, "vertexInfluenceCount", infl, "/solverOptions") ||
        !reqInt(*ov, "nonRigidIterations", out.options.nonRigidIterations, "/solverOptions") ||
        !reqInt(*ov, "icpLevels", out.options.icpLevels, "/solverOptions") ||
        !reqFloat(*ov, "landmarkWeight", out.options.landmarkWeight, "/solverOptions") ||
        !reqFloat(*ov, "rigidityWeight", out.options.rigidityWeight, "/solverOptions") ||
        !reqFloat(*ov, "surfaceWeight", out.options.surfaceWeight, "/solverOptions") ||
        !reqFloat(*ov, "maximumDistanceFraction", out.options.maximumDistanceFraction, "/solverOptions") ||
        !reqFloat(*ov, "minimumNormalAgreement", out.options.minimumNormalAgreement, "/solverOptions") ||
        !reqFloat(*ov, "maximumStretch", out.options.maximumStretch, "/solverOptions")) {
        return false;
    }
    if (spaceStr == "Local") out.options.solveSpace = TransferSolveSpace::Local;
    else if (spaceStr == "World") out.options.solveSpace = TransferSolveSpace::World;
    else return FailArg(err, "invalid_value", "/solverOptions/solveSpace", "Expected Local or World.");
    if (maxNodes <= 0 || neigh <= 0 || infl <= 0)
        return FailArg(err, "invalid_value", "/solverOptions", "Graph counts must be positive.");
    out.options.maximumGraphNodes = static_cast<size_t>(maxNodes);
    out.options.graphNeighborCount = static_cast<size_t>(neigh);
    out.options.vertexInfluenceCount = static_cast<size_t>(infl);

    if (!reqBool(root, "vertexPositions", out.transferPositions, "") ||
        !reqBool(root, "transferNormals", out.transferNormals, "")) {
        return false;
    }

    const Json* pvs = root.Get("primvars");
    if (!pvs || !pvs->IsArray())
        return FailArg(err, "invalid_type", "/primvars", "Expected primvars array.");
    for (size_t i = 0; i < pvs->AsArray().size(); ++i) {
        const std::string pp = "/primvars/" + std::to_string(i);
        const Json& item = pvs->AsArray()[i];
        if (!item.IsObject()) return FailArg(err, "invalid_type", pp, "Expected primvar object.");
        TransferPrimvarSelection sel;
        std::string domStr, confStr;
        if (!reqStr(item, "sourceName", sel.sourceName, pp) ||
            !reqStr(item, "sourceDomain", domStr, pp) ||
            !reqStr(item, "conflict", confStr, pp) ||
            !reqStr(item, "targetName", sel.targetName, pp)) {
            return false;
        }
        if (domStr == "Constant") sel.sourceDomain = PrimvarDomain::Constant;
        else if (domStr == "Vertex") sel.sourceDomain = PrimvarDomain::Vertex;
        else if (domStr == "Uniform") sel.sourceDomain = PrimvarDomain::Uniform;
        else if (domStr == "FaceVarying") sel.sourceDomain = PrimvarDomain::FaceVarying;
        else if (domStr == "Varying") sel.sourceDomain = PrimvarDomain::Varying;
        else return FailArg(err, "invalid_value", pp + "/sourceDomain", "Invalid primvar domain.");

        if (confStr == "Replace") sel.conflict = TransferPrimvarConflict::Replace;
        else if (confStr == "Skip") sel.conflict = TransferPrimvarConflict::Skip;
        else if (confStr == "Rename") sel.conflict = TransferPrimvarConflict::Rename;
        else return FailArg(err, "invalid_value", pp + "/conflict", "Invalid primvar conflict policy.");

        out.primvars.push_back(std::move(sel));
    }

    const Json* texs = root.Get("textures");
    if (!texs || !texs->IsArray())
        return FailArg(err, "invalid_type", "/textures", "Expected textures array.");
    for (size_t i = 0; i < texs->AsArray().size(); ++i) {
        const std::string tp = "/textures/" + std::to_string(i);
        const Json& item = texs->AsArray()[i];
        if (!item.IsObject()) return FailArg(err, "invalid_type", tp, "Expected texture object.");
        TransferTextureSelection sel;
        std::string chStr, modeStr;
        if (!reqStr(item, "channel", chStr, tp) ||
            !reqInt(item, "sourceUvSet", sel.sourceUvSetIndex, tp) ||
            !reqInt(item, "targetUvSet", sel.targetUvSetIndex, tp) ||
            !reqInt(item, "width", sel.width, tp) ||
            !reqInt(item, "height", sel.height, tp) ||
            !reqInt(item, "paddingPixels", sel.paddingPixels, tp) ||
            !reqStr(item, "targetMaterialId", sel.targetMaterialId, tp) ||
            !reqStr(item, "expectedTargetAuthoredPath", sel.expectedTargetAuthoredPath, tp) ||
            !reqFloat(item, "expectedTargetNormalScale", sel.expectedTargetNormalScale, tp) ||
            !reqStr(item, "fallbackResolvedPath", sel.fallbackResolvedPath, tp) ||
            !reqStr(item, "destinationMode", modeStr, tp) ||
            !reqStr(item, "outputPath", sel.outputPath, tp) ||
            !reqStr(item, "authoredOutputPath", sel.authoredOutputPath, tp)) {
            return false;
        }
        if (const Json* tk = item.Get("expectedTargetKey"); tk && tk->IsString())
            sel.expectedTargetKey = tk->AsString();
        const auto chOpt = TransferChannelForMaterialInput(chStr);
        if (!chOpt) return FailArg(err, "invalid_value", tp + "/channel", "Invalid texture channel.");
        sel.channel = *chOpt;
        if (modeStr == "UpdateExisting") sel.destinationMode = TransferTextureDestinationMode::UpdateExisting;
        else if (modeStr == "CreateNew") sel.destinationMode = TransferTextureDestinationMode::CreateNew;
        else return FailArg(err, "invalid_value", tp + "/destinationMode", "Invalid destinationMode.");

        const Json* srcs = item.Get("sources");
        if (!srcs || !srcs->IsArray() || srcs->AsArray().empty())
            return FailArg(err, "invalid_value", tp + "/sources", "Expected non-empty sources array.");
        for (size_t j = 0; j < srcs->AsArray().size(); ++j) {
            const std::string sp = tp + "/sources/" + std::to_string(j);
            const Json& s = srcs->AsArray()[j];
            if (!s.IsObject()) return FailArg(err, "invalid_type", sp, "Expected source object.");
            TransferTextureSourceSelection srcSel;
            std::string compStr;
            if (!reqStr(s, "materialId", srcSel.materialId, sp) ||
                !reqStr(s, "authoredPath", srcSel.authoredPath, sp) ||
                !reqStr(s, "resolvedPath", srcSel.resolvedPath, sp) ||
                !reqStr(s, "component", compStr, sp) ||
                !reqFloat(s, "normalScale", srcSel.normalScale, sp)) {
                return false;
            }
            if (const Json* nk = s.Get("nativeKey"); nk && nk->IsString())
                srcSel.nativeKey = nk->AsString();
            if (compStr == "Red") srcSel.component = TransferTextureComponent::Red;
            else if (compStr == "Green") srcSel.component = TransferTextureComponent::Green;
            else if (compStr == "Blue") srcSel.component = TransferTextureComponent::Blue;
            else if (compStr == "Alpha") srcSel.component = TransferTextureComponent::Alpha;
            else return FailArg(err, "invalid_value", sp + "/component", "Invalid component.");
            sel.sources.push_back(std::move(srcSel));
        }

        if (sel.width <= 0 || sel.height <= 0 || sel.width > 4096 || sel.height > 4096 ||
            sel.paddingPixels < 0 || sel.paddingPixels > 256) {
            return FailArg(err, "invalid_value", tp, "Texture dimensions or padding out of range.");
        }
        out.textures.push_back(std::move(sel));
    }
    return true;
}

std::vector<TransferLandmarkPair> MakeSolveLandmarks(
    const TransferApplyArgs& args,
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target) {
    std::vector<TransferLandmarkPair> result;
    result.reserve(args.landmarks.size());
    for (const auto& lm : args.landmarks) {
        result.push_back({
            lm.id,
            TransferSurfaceLocator{
                args.sourceMeshId, FaceId{lm.source.faceId}, lm.source.triangle,
                lm.source.barycentric, lm.source.localPosition, lm.source.localNormal,
                source.topologyRevision, source.positionRevision
            },
            TransferSurfaceLocator{
                args.targetMeshId, FaceId{lm.target.faceId}, lm.target.triangle,
                lm.target.barycentric, lm.target.localPosition, lm.target.localNormal,
                target.topologyRevision, target.positionRevision
            },
            lm.weight
        });
    }
    return result;
}

// Matches either the slot key ("<material>|<input>") returned by clay.texturing
// or the host MaterialTextureTarget identity key (length-prefixed tokens starting
// with "<len(material)>:<material><len(input)>:<input><len(fileProp)>:<fileProp>").
bool TextureTargetKeyMatches(const TransferMaterialTextureUse& live,
                             std::string_view expectedKey) {
    if (expectedKey.empty() || live.key == expectedKey)
        return true;
    const auto keyPart = [](std::string_view value) {
        return std::to_string(value.size()) + ":" + std::string(value);
    };
    std::string nativePrefix = keyPart(live.materialId) + keyPart(live.input);
    if (!live.filePropertyPath.empty())
        nativePrefix += keyPart(live.filePropertyPath);
    return expectedKey.starts_with(nativePrefix);
}

bool ValidateTextureSelections(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    const TransferApplyArgs& args,
    std::vector<TextureRuntimeInput>& outInputs,
    std::string& outError) {
    outInputs.clear();
    if (args.textures.empty()) return true;
    if (!texturing.Available()) {
        outError = "Host texturing interface is unavailable.";
        return false;
    }

    const auto liveSources = CollectMaterialTextureUsesForMesh(texturing, ctx, args.sourceMeshId.c_str());
    const auto liveTargets = CollectMaterialTextureUsesForMesh(texturing, ctx, args.targetMeshId.c_str());

    std::set<TransferTextureChannel> seenChannels;
    std::set<std::string> seenOutputs;
    std::set<std::string> seenTargetSlots;

    for (const auto& tex : args.textures) {
        if (!seenChannels.insert(tex.channel).second) {
            outError = "A texture channel was selected more than once.";
            return false;
        }
        const auto outputId = TextureFileIdentity(tex.outputPath);
        if (!outputId || !seenOutputs.insert(*outputId).second) {
            outError = "Texture outputs must use distinct file paths.";
            return false;
        }
        const std::string logical = MaterialInputNameForTransferChannel(tex.channel);
        if (!seenTargetSlots.insert(tex.targetMaterialId + "|" + logical).second) {
            outError = "A target material slot was selected more than once.";
            return false;
        }

        const auto targetIt = std::find_if(
            liveTargets.begin(), liveTargets.end(),
            [&](const TransferMaterialTextureUse& u) {
                return u.materialId == tex.targetMaterialId && u.input == logical;
            });
        if (targetIt == liveTargets.end()) {
            outError = "Transfer target material is not assigned to the target mesh: " + tex.targetMaterialId;
            return false;
        }
        if (!TextureTargetKeyMatches(*targetIt, tex.expectedTargetKey) ||
            targetIt->authoredPath != tex.expectedTargetAuthoredPath ||
            targetIt->resolvedPath != tex.fallbackResolvedPath) {
            outError = "Target material texture changed after staging.";
            return false;
        }

        TextureRuntimeInput runtime;
        if (targetIt->hasExistingTexture)
            runtime.targetUse = *targetIt;

        std::set<std::string> srcMats;
        for (const auto& expected : tex.sources) {
            if (!srcMats.insert(expected.materialId).second) {
                outError = "A source material has multiple candidate textures for one transfer channel.";
                return false;
            }
            const bool geometryOnlyNormal =
                tex.channel == TransferTextureChannel::Normal &&
                expected.authoredPath.empty() && expected.resolvedPath.empty();
            const auto srcIt = std::find_if(
                liveSources.begin(), liveSources.end(),
                [&](const TransferMaterialTextureUse& u) {
                    if (u.materialId != expected.materialId || u.input != logical)
                        return false;
                    if (geometryOnlyNormal)
                        return !u.hasExistingTexture;
                    return u.hasExistingTexture &&
                           TextureTargetKeyMatches(u, expected.nativeKey) &&
                           u.authoredPath == expected.authoredPath &&
                           u.resolvedPath == expected.resolvedPath &&
                           u.component == expected.component;
                });
            if (srcIt == liveSources.end()) {
                outError = "Transfer source material textures changed after staging.";
                return false;
            }
            runtime.sources.push_back(*srcIt);
        }

        const bool aliasesSource = std::any_of(
            tex.sources.begin(), tex.sources.end(),
            [&](const TransferTextureSourceSelection& s) {
                return s.materialId == tex.targetMaterialId ||
                       TextureFilesAlias(tex.outputPath, s.resolvedPath);
            });

        if (tex.destinationMode == TransferTextureDestinationMode::UpdateExisting) {
            if (!targetIt->hasExistingTexture || targetIt->resolvedPath.empty() ||
                !TextureFilesAlias(tex.outputPath, targetIt->resolvedPath) ||
                tex.authoredOutputPath != targetIt->authoredPath) {
                outError = "UpdateExisting must name the texture currently assigned to the target slot.";
                return false;
            }
            if (aliasesSource) {
                outError = "The target texture aliases a source texture; create a separate target texture.";
                return false;
            }
            runtime.destinationFingerprint = TextureFileFingerprint(tex.outputPath);
            if (runtime.destinationFingerprint == 0u) {
                outError = "The target texture is unavailable for update.";
                return false;
            }
            if (LowercaseExtension(tex.outputPath) != ".png") {
                outError = "Existing transfer targets must be writable PNG textures.";
                return false;
            }
            const auto fallback = DecodeTextureTransferImage(texturing, ctx, tex.outputPath);
            if (!fallback.IsValid() || fallback.width != tex.width || fallback.height != tex.height) {
                outError = "The existing target texture resolution must remain unchanged.";
                return false;
            }
        } else {
            if (LowercaseExtension(tex.outputPath) != ".png") {
                outError = "New transfer textures must be PNG files.";
                return false;
            }
            std::error_code ec;
            if (std::filesystem::exists(std::filesystem::path(tex.outputPath), ec) || ec) {
                outError = ec
                    ? "The new target texture path could not be inspected."
                    : "The new target texture path already exists.";
                return false;
            }
        }
        outInputs.push_back(std::move(runtime));
    }
    return true;
}

bool PrimvarProductToVariant(const IndexedPrimvar& pv, clay::ext::VariantValue& outVal) {
    const auto& desc = pv.descriptor;
    if (desc.valueType == PrimvarValueType::Int) {
        if (desc.domain == PrimvarDomain::Constant && desc.ValueWidth() == 1u && !pv.intValues.empty()) {
            outVal = clay::ext::VariantValue::Int32(pv.intValues[0]);
            return true;
        }
        std::vector<int32_t> ints(pv.intValues.begin(), pv.intValues.end());
        outVal = clay::ext::VariantValue::Int32Array(std::move(ints));
        return true;
    }

    if (desc.componentCount == 1u) {
        if (desc.domain == PrimvarDomain::Constant && desc.elementSize == 1u && !pv.floatValues.empty()) {
            outVal = clay::ext::VariantValue::Float(pv.floatValues[0]);
            return true;
        }
        outVal = clay::ext::VariantValue::FloatArray(pv.floatValues);
        return true;
    }
    if (desc.componentCount == 2u) {
        std::vector<Vec2> arr;
        arr.reserve(pv.floatValues.size() / 2u);
        for (size_t i = 0; i + 1u < pv.floatValues.size(); i += 2u)
            arr.emplace_back(pv.floatValues[i], pv.floatValues[i + 1u]);
        if (desc.domain == PrimvarDomain::Constant && arr.size() == 1u) {
            outVal = clay::ext::VariantValue::Vec2(arr[0]);
            return true;
        }
        outVal = clay::ext::VariantValue::Vec2Array(std::move(arr));
        return true;
    }
    if (desc.componentCount == 3u) {
        std::vector<Vec3> arr;
        arr.reserve(pv.floatValues.size() / 3u);
        for (size_t i = 0; i + 2u < pv.floatValues.size(); i += 3u)
            arr.emplace_back(pv.floatValues[i], pv.floatValues[i + 1u], pv.floatValues[i + 2u]);
        if (desc.domain == PrimvarDomain::Constant && arr.size() == 1u) {
            outVal = clay::ext::VariantValue::Vec3(arr[0]);
            return true;
        }
        outVal = clay::ext::VariantValue::Vec3Array(std::move(arr));
        return true;
    }
    if (desc.componentCount == 4u) {
        std::vector<Vec4> arr;
        arr.reserve(pv.floatValues.size() / 4u);
        for (size_t i = 0; i + 3u < pv.floatValues.size(); i += 4u)
            arr.emplace_back(pv.floatValues[i], pv.floatValues[i + 1u], pv.floatValues[i + 2u], pv.floatValues[i + 3u]);
        if (desc.domain == PrimvarDomain::Constant && arr.size() == 1u) {
            outVal = clay::ext::VariantValue::Vec4(arr[0]);
            return true;
        }
        outVal = clay::ext::VariantValue::Vec4Array(std::move(arr));
        return true;
    }
    return false;
}

void CleanupTemporaryFiles(std::vector<PreparedTextureFile>& files) {
    for (auto& f : files) {
        if (!f.temporaryPath.empty()) {
            std::error_code ec;
            std::filesystem::remove(std::filesystem::path(f.temporaryPath), ec);
            f.temporaryPath.clear();
        }
    }
}

void RollbackPromotedFiles(std::vector<PreparedTextureFile>& files) {
    for (auto it = files.rbegin(); it != files.rend(); ++it) {
        if (!it->promoted) continue;
        if (it->mode == TransferTextureDestinationMode::UpdateExisting) {
            (void)WriteFileBytesAtomic(it->finalPath, it->beforeBytes);
        } else {
            std::error_code ec;
            std::filesystem::remove(std::filesystem::path(it->finalPath), ec);
        }
        it->promoted = false;
    }
}

void AppendU32(std::vector<uint8_t>& buf, uint32_t v) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&v);
    buf.insert(buf.end(), p, p + sizeof(v));
}

void AppendStr(std::vector<uint8_t>& buf, std::string_view s) {
    AppendU32(buf, static_cast<uint32_t>(s.size()));
    buf.insert(buf.end(), s.begin(), s.end());
}

void AppendBytes(std::vector<uint8_t>& buf, std::span<const uint8_t> b) {
    AppendU32(buf, static_cast<uint32_t>(b.size()));
    buf.insert(buf.end(), b.begin(), b.end());
}

bool ReadU32(std::span<const uint8_t> data, size_t& off, uint32_t& out) {
    if (off + sizeof(uint32_t) > data.size()) return false;
    std::memcpy(&out, data.data() + off, sizeof(uint32_t));
    off += sizeof(uint32_t);
    return true;
}

bool ReadStr(std::span<const uint8_t> data, size_t& off, std::string& out) {
    uint32_t len = 0u;
    if (!ReadU32(data, off, len) || off + len > data.size()) return false;
    out.assign(reinterpret_cast<const char*>(data.data() + off), len);
    off += len;
    return true;
}

bool ReadBytes(std::span<const uint8_t> data, size_t& off, std::vector<uint8_t>& out) {
    uint32_t len = 0u;
    if (!ReadU32(data, off, len) || off + len > data.size()) return false;
    out.assign(data.data() + off, data.data() + off + len);
    off += len;
    return true;
}

std::vector<uint8_t> SerializeTextureFileUndoPayload(const std::vector<PreparedTextureFile>& files) {
    std::vector<const PreparedTextureFile*> updated;
    for (const auto& f : files) {
        if (f.mode == TransferTextureDestinationMode::UpdateExisting)
            updated.push_back(&f);
    }
    if (updated.empty()) return {};
    std::vector<uint8_t> payload;
    AppendU32(payload, static_cast<uint32_t>(updated.size()));
    for (const auto* f : updated) {
        AppendStr(payload, f->finalPath);
        AppendStr(payload, f->materialId);
        AppendStr(payload, f->filePropertyPath);
        AppendBytes(payload, f->beforeBytes);
        AppendBytes(payload, f->afterBytes);
    }
    return payload;
}

clay::ext::Result<void> ReplayTextureFileUndoPayload(const clay::ext::HostContext& host,
                                                     ClayCommandContext* ctx,
                                                     std::span<const uint8_t> payload,
                                                     bool isUndo) {
    if (payload.empty()) {
        return clay::ext::Result<void>::Success();
    }
    size_t off = 0u;
    uint32_t count = 0u;
    if (!ReadU32(payload, off, count)) {
        return clay::ext::Result<void>::Fail(
            CLAY_ERR_INVALID_ARGUMENT, "Corrupt texture transfer undo payload.");
    }
    struct FileEntry {
        std::string finalPath;
        std::string materialId;
        std::string fileProp;
        std::vector<uint8_t> beforeBytes;
        std::vector<uint8_t> afterBytes;
    };
    std::vector<FileEntry> entries;
    entries.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        FileEntry entry;
        if (!ReadStr(payload, off, entry.finalPath) ||
            !ReadStr(payload, off, entry.materialId) ||
            !ReadStr(payload, off, entry.fileProp) ||
            !ReadBytes(payload, off, entry.beforeBytes) ||
            !ReadBytes(payload, off, entry.afterBytes)) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT, "Truncated texture transfer undo payload.");
        }
        entries.push_back(std::move(entry));
    }
    // Pre-validate every file before mutating disk on Redo so an externally
    // modified target PNG rejects Redo atomically without partial writes.
    if (!isUndo) {
        for (const auto& entry : entries) {
            std::vector<uint8_t> currentBytes;
            if (!ReadFileBytes(entry.finalPath, currentBytes) ||
                currentBytes != entry.beforeBytes) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_UNKNOWN,
                    "Cannot redo texture transfer because the target PNG was modified externally.");
            }
        }
    }
    const clay::ext::Commands commands(host);
    for (const auto& entry : entries) {
        std::vector<uint8_t> currentBytes;
        const bool haveCurrent = ReadFileBytes(entry.finalPath, currentBytes);
        const auto& expectedCurrent = isUndo ? entry.afterBytes : entry.beforeBytes;
        const auto& targetBytes = isUndo ? entry.beforeBytes : entry.afterBytes;
        if (!haveCurrent || currentBytes != expectedCurrent) {
            // Undo must not clobber external texture edits made after Apply;
            // allow scene history to unwind while preserving the newer file on disk.
            continue;
        }
        std::string writeErr;
        if (!WriteFileBytesAtomic(entry.finalPath, targetBytes, &writeErr)) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_IO, writeErr.empty() ? "Failed restoring texture file." : writeErr);
        }
        if (!entry.materialId.empty() && !entry.fileProp.empty()) {
            const Json reloadArgs = Json::Object({
                {"materialId", entry.materialId},
                {"fileProperty", entry.fileProp},
            });
            (void)commands.ExecuteJson(ctx, "material.reloadTextureAsset", reloadArgs);
        }
    }
    return clay::ext::Result<void>::Success();
}

bool TryConsumePreparedCache(const TransferApplyArgs& args,
                             const TransferMeshSnapshot& source,
                             const TransferMeshSnapshot& target,
                             TransferPreparedStageCache& outCache) {
    std::lock_guard<std::mutex> lock(PreparedCacheMutex());
    auto& slot = PreparedCacheSlot();
    if (!slot) return false;
    const TransferRevisionFingerprint fp = BuildTransferFingerprint(source, target);
    if (slot->sourceMeshId != args.sourceMeshId ||
        slot->targetMeshId != args.targetMeshId ||
        !(slot->fingerprint == fp) ||
        slot->transferPositions != args.transferPositions ||
        slot->transferNormals != args.transferNormals ||
        slot->primvars.size() != args.primvars.size() ||
        slot->textures.size() != args.textures.size()) {
        return false;
    }
    for (size_t i = 0; i < args.primvars.size(); ++i) {
        if (slot->primvars[i].sourceName != args.primvars[i].sourceName ||
            slot->primvars[i].sourceDomain != args.primvars[i].sourceDomain ||
            slot->primvars[i].conflict != args.primvars[i].conflict ||
            slot->primvars[i].targetName != args.primvars[i].targetName) {
            return false;
        }
    }
    for (size_t i = 0; i < args.textures.size(); ++i) {
        if (slot->textures[i].channel != args.textures[i].channel ||
            slot->textures[i].outputPath != args.textures[i].outputPath ||
            slot->textures[i].width != args.textures[i].width ||
            slot->textures[i].height != args.textures[i].height) {
            return false;
        }
    }
    outCache = std::move(*slot);
    slot.reset();
    return true;
}

struct TransferApplyAsyncState {
    clay::ext::HostContext host;
    TransferApplyArgs args;
    TransferMeshSnapshot sourceBefore;
    TransferMeshSnapshot targetBefore;
    std::vector<TextureRuntimeInput> textureInputs;
    bool usesPreparedStage = false;
    bool fullResult = false;
    std::string canonicalParamsJson;

    std::shared_ptr<const TransferPositionStage> posStage;
    std::shared_ptr<const TransferPrimvarStage> pvStage;
    std::vector<std::shared_ptr<const TransferTextureStage>> texStages;
    uint64_t solutionFingerprint = 0u;
    std::vector<PreparedTextureFile> preparedFiles;

    ~TransferApplyAsyncState() {
        CleanupTemporaryFiles(preparedFiles);
    }
};

clay::ext::Result<void> RunTransferApplyWorker(
    const std::shared_ptr<TransferApplyAsyncState>& state,
    const clay::ext::AsyncTaskContext& task) {
    if (!state)
        return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, "Missing transfer state.");
    if (task.IsCancelled())
        return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");

    const clay::ext::TexturingClient texturing(state->host);
    const TransferApplyArgs& args = state->args;
    const TransferCancellation isCancelled = [&task]() { return task.IsCancelled(); };
    const TransferProgress reportProgress = [&task](float p, const char* msg) {
        task.ReportProgress(p, msg);
    };

    if (!state->usesPreparedStage) {
        TransferSolveRequest solveReq;
        solveReq.source = state->sourceBefore;
        solveReq.target = state->targetBefore;
        solveReq.landmarks = MakeSolveLandmarks(args, state->sourceBefore, state->targetBefore);
        solveReq.options = args.options;
        solveReq.isCancelled = isCancelled;
        solveReq.reportProgress = reportProgress;

        TransferSolveResult solved = SolveTransferCorrespondence(solveReq);
        if (solved.cancelled || task.IsCancelled())
            return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");
        if (!solved.Succeeded()) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_UNKNOWN,
                solved.error.empty() ? "Transfer correspondence solve failed." : solved.error);
        }
        state->solutionFingerprint = solved.map->SolutionFingerprint();

        if (args.transferPositions || args.transferNormals || !args.primvars.empty()) {
            TransferStageResult staged = StageTransferProducts(
                *solved.map, args.transferPositions, args.transferNormals, args.primvars, isCancelled);
            if (staged.cancelled || task.IsCancelled())
                return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");
            if (!staged.Succeeded()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_UNKNOWN,
                    staged.error.empty() ? "Transfer product staging failed." : staged.error);
            }
            if (staged.positions)
                state->posStage = std::make_shared<const TransferPositionStage>(std::move(*staged.positions));
            if (staged.primvars)
                state->pvStage = std::make_shared<const TransferPrimvarStage>(std::move(*staged.primvars));
        }

        std::shared_ptr<const TransferTextureCorrespondenceAtlas> reusableAtlas;
        for (size_t i = 0; i < args.textures.size(); ++i) {
            if (task.IsCancelled())
                return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");
            const auto& sel = args.textures[i];
            const auto& rt = state->textureInputs[i];
            std::vector<TransferTextureImageData> sourceImages;
            sourceImages.reserve(sel.sources.size());
            for (const auto& s : sel.sources) {
                const std::string decodePath = !s.resolvedPath.empty() ? s.resolvedPath : s.authoredPath;
                if (decodePath.empty()) {
                    sourceImages.emplace_back();
                } else {
                    sourceImages.push_back(DecodeTextureTransferImage(texturing, nullptr, decodePath));
                }
            }
            TransferTextureImageData fallbackImg;
            if (!sel.fallbackResolvedPath.empty())
                fallbackImg = DecodeTextureTransferImage(texturing, nullptr, sel.fallbackResolvedPath);
            TransferTextureRequest texReq = BuildTextureTransferRequest(
                sel, std::move(sourceImages), std::move(fallbackImg), rt.sources, rt.targetUse);
            TransferTextureStageResult texRes = StageTextureTransfer(
                *solved.map, texReq, isCancelled, reportProgress, reusableAtlas);
            if (texRes.cancelled || task.IsCancelled())
                return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");
            if (!texRes.Succeeded()) {
                return clay::ext::Result<void>::Fail(
                    CLAY_ERR_UNKNOWN,
                    texRes.error.empty() ? "Texture transfer staging failed." : texRes.error);
            }
            reusableAtlas = texRes.correspondenceAtlas;
            texRes.stage.destinationFingerprint = rt.destinationFingerprint;
            state->texStages.push_back(std::make_shared<const TransferTextureStage>(std::move(texRes.stage)));
        }
    }

    // Prepare temporary PNG files off the main thread for any selected textures.
    state->preparedFiles.clear();
    state->preparedFiles.reserve(state->texStages.size());
    for (size_t i = 0; i < state->texStages.size(); ++i) {
        if (task.IsCancelled()) {
            CleanupTemporaryFiles(state->preparedFiles);
            return clay::ext::Result<void>::Fail(CLAY_ERR_CANCELLED, "Transfer Apply cancelled.");
        }
        const auto& ts = state->texStages[i];
        if (!ts || !ts->image.IsValid()) {
            CleanupTemporaryFiles(state->preparedFiles);
            return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, "Prepared texture transfer is invalid.");
        }
        PreparedTextureFile pf;
        pf.finalPath = ts->outputPath;
        pf.mode = ts->destinationMode;
        pf.expectedFingerprint = ts->destinationFingerprint != 0u
            ? ts->destinationFingerprint
            : state->textureInputs[i].destinationFingerprint;
        pf.materialId = ts->targetMaterialId;
        if (state->textureInputs[i].targetUse)
            pf.filePropertyPath = state->textureInputs[i].targetUse->filePropertyPath;

        if (pf.mode == TransferTextureDestinationMode::UpdateExisting) {
            if (TextureFileFingerprint(pf.finalPath) != pf.expectedFingerprint) {
                CleanupTemporaryFiles(state->preparedFiles);
                return clay::ext::Result<void>::Fail(CLAY_ERR_UNKNOWN, "Target texture changed after staging.");
            }
            std::string readErr;
            if (!ReadFileBytes(pf.finalPath, pf.beforeBytes, &readErr)) {
                CleanupTemporaryFiles(state->preparedFiles);
                return clay::ext::Result<void>::Fail(CLAY_ERR_IO, readErr);
            }
        } else {
            std::error_code ec;
            const std::filesystem::path parentDir = std::filesystem::path(pf.finalPath).parent_path();
            if (!parentDir.empty())
                std::filesystem::create_directories(parentDir, ec);
            if (ec) {
                CleanupTemporaryFiles(state->preparedFiles);
                return clay::ext::Result<void>::Fail(CLAY_ERR_IO, "Could not create texture output directory.");
            }
        }
        pf.temporaryPath = MakeTextureTemporaryPath(pf.finalPath);
        std::string writeErr;
        if (!WriteTextureTransferPng(texturing, nullptr, pf.temporaryPath, ts->image, &writeErr) ||
            !ReadFileBytes(pf.temporaryPath, pf.afterBytes, &writeErr)) {
            if (!pf.temporaryPath.empty()) {
                std::error_code rmEc;
                std::filesystem::remove(std::filesystem::path(pf.temporaryPath), rmEc);
            }
            CleanupTemporaryFiles(state->preparedFiles);
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_IO,
                writeErr.empty() ? "Could not write transferred texture PNG." : writeErr);
        }
        state->preparedFiles.push_back(std::move(pf));
    }
    return clay::ext::Result<void>::Success();
}

clay::ext::CommandOutcome CommitTransferApplyOnMainThread(
    const std::shared_ptr<TransferApplyAsyncState>& state,
    ClayCommandContext* ctx) {
    if (!state)
        return clay::ext::CommandOutcome::Fail("Missing transfer apply state.");

    const clay::ext::HostContext& host = state->host;
    const TransferApplyArgs& args = state->args;
    const clay::ext::Scene scene(host);
    const clay::ext::MeshEdit meshEdit(host);
    const clay::ext::TexturingClient texturing(host);
    const clay::ext::Commands commands(host);
    auto& preparedFiles = state->preparedFiles;
    const auto& posStage = state->posStage;
    const auto& pvStage = state->pvStage;
    const auto& texStages = state->texStages;

    const bool modifiesGeometry =
        args.transferPositions || args.transferNormals || !args.primvars.empty();
    const clay::ext::CommandIsolationTarget isoTarget{args.targetMeshId, "/targetMeshId"};
    if (auto isoRes = commands.CheckIsolation(
            ctx,
            modifiesGeometry
                ? CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH
                : CLAY_COMMAND_ISOLATION_ALLOWED,
            std::span<const clay::ext::CommandIsolationTarget>(&isoTarget, 1u));
        !isoRes) {
        CleanupTemporaryFiles(preparedFiles);
        return clay::ext::CommandOutcome::Fail(
            isoRes.Message().empty()
                ? "Transfer Apply is blocked while isolation is active."
                : isoRes.Message());
    }

    if (!scene.Available() || !meshEdit) {
        CleanupTemporaryFiles(preparedFiles);
        return clay::ext::CommandOutcome::Fail("Host scene or mesh_edit interface unavailable.");
    }

    if (auto editCheck = meshEdit.EnsureMeshEditable(args.targetMeshId.c_str(), ctx); !editCheck) {
        CleanupTemporaryFiles(preparedFiles);
        return clay::ext::CommandOutcome::Fail(
            editCheck.Message().empty() ? "Transfer target is no longer editable." : editCheck.Message());
    }

    std::string snapErr;
    const TransferMeshSnapshot liveSourceBefore =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.sourceMeshId, false, &snapErr);
    const TransferMeshSnapshot liveTargetBefore =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.targetMeshId, false, &snapErr);
    if (!liveSourceBefore.IsValid() || !liveTargetBefore.IsValid() ||
        !MatchesRevision(liveSourceBefore, args.sourceRevision) ||
        !MatchesRevision(liveTargetBefore, args.targetRevision)) {
        CleanupTemporaryFiles(preparedFiles);
        return clay::ext::CommandOutcome::Fail(
            "Transfer Apply inputs changed before commit; solve and stage again.");
    }

    std::vector<TextureRuntimeInput> liveTextureInputs;
    std::string texErr;
    if (!ValidateTextureSelections(texturing, ctx, args, liveTextureInputs, texErr)) {
        CleanupTemporaryFiles(preparedFiles);
        return clay::ext::CommandOutcome::Fail(
            texErr.empty() ? "Transfer texture selections changed before commit." : texErr);
    }
    for (const auto& pf : preparedFiles) {
        if (pf.mode == TransferTextureDestinationMode::UpdateExisting &&
            TextureFileFingerprint(pf.finalPath) != pf.expectedFingerprint) {
            CleanupTemporaryFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail("Target texture changed before commit.");
        }
    }

    // Promote PNG files atomically before scene commit (rolled back if scene commit fails).
    for (auto& pf : preparedFiles) {
        std::string promoteErr;
        if (!WriteFileBytesAtomic(pf.finalPath, pf.afterBytes, &promoteErr)) {
            RollbackPromotedFiles(preparedFiles);
            CleanupTemporaryFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(promoteErr);
        }
        pf.promoted = true;
    }
    CleanupTemporaryFiles(preparedFiles);

    // Commit mesh positions, normals, and primvars directly via one MeshEditSession
    // so DynamicMesh attributes (including cornerFloatSets ordering and primvars)
    // round-trip bit-for-bit across Undo/Redo without USD rehydration reordering.
    std::vector<std::string> committedAspects;
    std::vector<std::string> committedPrimvarNames;
    std::vector<std::string> warnings;
    bool positionsChanged = false;

    const bool applyPositions = posStage && !posStage->targetLocalPositions.empty();
    const bool applyNormals = posStage && posStage->normals.has_value();
    std::vector<const TransferPrimvarProduct*> sessionPrimvars;
    std::vector<const TransferPrimvarProduct*> fallbackUsdPrimvars;
    if (pvStage) {
        for (const auto& product : pvStage->products) {
            if (product.skipped) continue;
            const auto& desc = product.primvar.descriptor;
            if (desc.domain == PrimvarDomain::Varying && desc.valueType == PrimvarValueType::Float)
                fallbackUsdPrimvars.push_back(&product);
            else
                sessionPrimvars.push_back(&product);
        }
    }

    if (applyPositions || applyNormals || !sessionPrimvars.empty()) {
        const bool modifiesAttributes = applyNormals || !sessionPrimvars.empty();
        auto editRes = meshEdit.BeginEdit(
            args.targetMeshId.c_str(), "Apply Mesh Transfer",
            CLAY_MESH_EDIT_INTENT_FINALIZE_DEFORM,
            modifiesAttributes ? CLAY_MESH_RENDER_FULL_REBUILD : CLAY_MESH_RENDER_FINAL_POSITIONS,
            ctx);
        if (!editRes) {
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(
                editRes.Message().empty() ? "Could not start mesh edit session." : editRes.Message());
        }

        clay::ext::MeshEditSession editHandle = std::move(editRes.Value());
        bool meshOk = true;
        std::string meshErr;

        // Author normals and primvars before sparse vertex positions so the host
        // MeshGeometryRecorder captures the exact pre-edit DynamicMesh snapshot once
        // before any vertex coordinates are mutated.
        if (applyNormals) {
            const auto& nSet = *posStage->normals;
            const size_t totalCorners = nSet.loops.TotalIndexCount();
            std::vector<Vec3> flatNormals;
            flatNormals.reserve(totalCorners);
            for (int idx : nSet.loops.indices) {
                if (idx >= 0 && static_cast<size_t>(idx) * 3u + 2u < nSet.values.size()) {
                    const size_t o = static_cast<size_t>(idx) * 3u;
                    flatNormals.emplace_back(nSet.values[o], nSet.values[o + 1u], nSet.values[o + 2u]);
                } else {
                    flatNormals.emplace_back(0.0f, 1.0f, 0.0f);
                }
            }
            if (auto r = editHandle.SetCornerNormals(flatNormals); !r) {
                meshOk = false;
                meshErr = r.Message();
            }
        }

        if (meshOk && !sessionPrimvars.empty()) {
            std::vector<uint32_t> faceVaryingCorners;
            auto ensureFaceVaryingCorners = [&]() -> bool {
                if (!faceVaryingCorners.empty())
                    return true;
                faceVaryingCorners.reserve(liveTargetBefore.mesh->faces.TotalIndexCount());
                for (const FaceId fid : liveTargetBefore.mesh->denseFaceIds) {
                    const auto corners = editHandle.GetFaceCorners(fid.value);
                    faceVaryingCorners.insert(faceVaryingCorners.end(), corners.begin(), corners.end());
                }
                return faceVaryingCorners.size() == liveTargetBefore.mesh->faces.TotalIndexCount();
            };

            for (const TransferPrimvarProduct* product : sessionPrimvars) {
                const auto& pv = product->primvar;
                const auto& desc = pv.descriptor;
                const ClayPrimvarDomain clayDomain = ToClayPrimvarDomain(desc.domain);
                const ClayMeshPrimvarValueType clayValType =
                    desc.valueType == PrimvarValueType::Int
                        ? CLAY_MESH_PRIMVAR_INT
                        : CLAY_MESH_PRIMVAR_FLOAT;
                if (auto existing = editHandle.FindPrimvar(product->targetName.c_str(), clayDomain);
                    existing) {
                    (void)editHandle.DeletePrimvar(*existing);
                }
                auto created = editHandle.CreatePrimvar(
                    product->targetName.c_str(), clayDomain, clayValType,
                    std::max<uint32_t>(1u, desc.componentCount),
                    std::max<uint32_t>(1u, desc.elementSize));
                if (!created) {
                    meshOk = false;
                    meshErr = created.Message();
                    break;
                }
                const ClayMeshPrimvarHandle pvHandle = *created;
                const uint32_t width = static_cast<uint32_t>(desc.ValueWidth());

                std::vector<uint32_t> elemIds;
                std::vector<float> floatVals;
                std::vector<int32_t> intVals;

                auto appendSlot = [&](uint32_t elemId, size_t slotIdx) {
                    if (slotIdx >= pv.assigned.size() || pv.assigned[slotIdx] == 0u)
                        return;
                    const size_t base = slotIdx * width;
                    if (desc.valueType == PrimvarValueType::Int) {
                        if (base + width > pv.intValues.size()) return;
                        elemIds.push_back(elemId);
                        for (uint32_t k = 0; k < width; ++k)
                            intVals.push_back(static_cast<int32_t>(pv.intValues[base + k]));
                    } else {
                        if (base + width > pv.floatValues.size()) return;
                        elemIds.push_back(elemId);
                        for (uint32_t k = 0; k < width; ++k)
                            floatVals.push_back(pv.floatValues[base + k]);
                    }
                };

                switch (desc.domain) {
                    case PrimvarDomain::Constant:
                        appendSlot(0u, 0u);
                        break;
                    case PrimvarDomain::Vertex:
                    case PrimvarDomain::Varying: {
                        const auto& vids = liveTargetBefore.mesh->denseVertexIds;
                        elemIds.reserve(vids.size());
                        for (size_t i = 0; i < vids.size(); ++i)
                            appendSlot(vids[i].value, i);
                        break;
                    }
                    case PrimvarDomain::Uniform: {
                        const auto& fids = liveTargetBefore.mesh->denseFaceIds;
                        elemIds.reserve(fids.size());
                        for (size_t i = 0; i < fids.size(); ++i)
                            appendSlot(fids[i].value, i);
                        break;
                    }
                    case PrimvarDomain::FaceVarying: {
                        if (!ensureFaceVaryingCorners()) {
                            meshOk = false;
                            meshErr = "Could not resolve face-varying corner IDs for primvar transfer.";
                            break;
                        }
                        elemIds.reserve(faceVaryingCorners.size());
                        for (size_t i = 0; i < faceVaryingCorners.size(); ++i)
                            appendSlot(faceVaryingCorners[i], i);
                        break;
                    }
                }
                if (!meshOk)
                    break;

                if (!elemIds.empty()) {
                    const auto writeRes = (desc.valueType == PrimvarValueType::Int)
                        ? editHandle.WritePrimvarIntSparse(pvHandle, elemIds, intVals, width)
                        : editHandle.WritePrimvarFloatSparse(pvHandle, elemIds, floatVals, width);
                    if (!writeRes) {
                        meshOk = false;
                        meshErr = writeRes.Message();
                        break;
                    }
                }
                committedPrimvarNames.push_back(product->targetName);
            }
        }

        if (meshOk && applyPositions) {
            const auto& ids = liveTargetBefore.mesh->denseVertexIds;
            std::vector<uint32_t> vidList;
            std::vector<Vec3> posList;
            vidList.reserve(ids.size());
            posList.reserve(ids.size());
            for (size_t i = 0; i < ids.size() && i < posStage->targetLocalPositions.size(); ++i) {
                vidList.push_back(ids[i].value);
                posList.push_back(posStage->targetLocalPositions[i]);
            }
            if (auto r = editHandle.SetVertexPositionsSparse(vidList, posList); !r) {
                meshOk = false;
                meshErr = r.Message();
            }
        }

        if (!meshOk) {
            editHandle.Cancel();
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(
                meshErr.empty() ? "Transfer Apply mesh commit failed." : meshErr);
        }
        if (auto commitRes = editHandle.Commit(); !commitRes) {
            editHandle.Cancel();
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(
                commitRes.Message().empty() ? "Transfer Apply mesh commit failed." : commitRes.Message());
        }

        if (applyPositions) {
            positionsChanged = true;
            committedAspects.push_back("Positions");
        }
        if (applyNormals) {
            committedAspects.push_back("Normals");
        }
        if (!committedPrimvarNames.empty()) {
            committedAspects.push_back("Primvars");
        }
    }

    if (!fallbackUsdPrimvars.empty()) {
        auto undoRes = scene.BeginUndoGroup(ctx, "Apply Mesh Transfer");
        if (!undoRes) {
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(
                undoRes.Message().empty() ? "Could not start Transfer Apply undo batch." : undoRes.Message());
        }
        clay::ext::UndoGroupScope undoBatch = std::move(undoRes.Value());
        bool pvOk = true;
        std::string pvErr;
        for (const TransferPrimvarProduct* product : fallbackUsdPrimvars) {
            clay::ext::VariantValue val;
            if (!PrimvarProductToVariant(product->primvar, val)) {
                pvErr = "Unsupported primvar value type for: " + product->targetName;
                pvOk = false;
                break;
            }
            if (auto r = scene.WritePrimvar(
                    ctx, args.targetMeshId.c_str(),
                    product->targetName.c_str(),
                    ToClayPrimvarDomain(product->primvar.descriptor.domain),
                    val, product->primvar.descriptor.elementSize); !r) {
                pvOk = false;
                pvErr = r.Message();
                break;
            }
            committedPrimvarNames.push_back(product->targetName);
        }
        if (!pvOk) {
            undoBatch.Cancel();
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(pvErr);
        }
        if (auto commitRes = undoBatch.Commit(); !commitRes) {
            RollbackPromotedFiles(preparedFiles);
            return clay::ext::CommandOutcome::Fail(
                commitRes.Message().empty()
                    ? "Failed to commit Transfer Apply undo batch."
                    : commitRes.Message());
        }
        if (std::find(committedAspects.begin(), committedAspects.end(), "Primvars") == committedAspects.end())
            committedAspects.push_back("Primvars");
    }

    // Commit material texture reloads / new texture input bindings.
    Json textureOutputs = Json::Array();
    if (!texStages.empty()) {
        for (size_t i = 0; i < texStages.size(); ++i) {
            const auto& ts = *texStages[i];
            const std::string logicalInput = MaterialInputNameForTransferChannel(ts.channel);
            if (ts.destinationMode == TransferTextureDestinationMode::UpdateExisting) {
                if (!preparedFiles[i].filePropertyPath.empty()) {
                    const Json reloadArgs = Json::Object({
                        {"materialId", ts.targetMaterialId},
                        {"fileProperty", preparedFiles[i].filePropertyPath},
                    });
                    (void)commands.ExecuteJson(ctx, "material.reloadTextureAsset", reloadArgs);
                }
            } else {
                Json assign = Json::Object({
                    {"materialId", ts.targetMaterialId},
                    {"input", logicalInput},
                    {"source", "texture"},
                    {"path", ts.authoredOutputPath},
                });
                if (liveTextureInputs[i].targetUse && !liveTextureInputs[i].targetUse->output.empty())
                    assign.Set("output", liveTextureInputs[i].targetUse->output);
                const Json setArgs = Json::Object({
                    {"assignments", Json::Array({std::move(assign)})},
                });
                if (auto matRes = commands.ExecuteJson(ctx, "material.setInputSources", setArgs); !matRes) {
                    RollbackPromotedFiles(preparedFiles);
                    return clay::ext::CommandOutcome::Fail(
                        matRes.Message().empty() ? "Transfer material assignment failed." : matRes.Message());
                }
            }
            textureOutputs.Push(Json::Object({
                {"channel", TransferTextureChannelName(ts.channel)},
                {"targetMaterialId", ts.targetMaterialId},
                {"input", logicalInput},
                {"destinationMode", TextureDestinationModeName(ts.destinationMode)},
                {"authoredPath", ts.authoredOutputPath},
            }));
            for (const auto& w : ts.warnings) warnings.push_back(w);
        }
        committedAspects.push_back("Textures");
    }

    if (posStage) {
        for (const auto& w : posStage->warnings) warnings.push_back(w);
    }
    if (pvStage) {
        for (const auto& w : pvStage->warnings) warnings.push_back(w);
    }

    const TransferMeshSnapshot sourceAfter =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.sourceMeshId, false);
    const TransferMeshSnapshot targetAfter =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.targetMeshId, false);

    const size_t transferredVerts = posStage ? posStage->transferredVertexCount : 0u;
    const size_t rejectedVerts = (posStage && args.transferPositions)
        ? (posStage->targetVertexCount - posStage->transferredVertexCount) : 0u;
    const size_t transferredNormals = posStage ? posStage->transferredNormalCount : 0u;
    const size_t rejectedNormals = (posStage && args.transferNormals)
        ? (posStage->targetVertexCount - posStage->transferredNormalCount) : 0u;
    const double vertexCoverage = posStage ? static_cast<double>(posStage->coverage) : 0.0;
    const size_t transferredPrimvarSlots = pvStage ? pvStage->transferredSlotCount : 0u;

    Json pvNamesJson = Json::Array();
    Json warningsJson = Json::Array();
    Json aspectsJson = Json::Array();
    for (const auto& s : committedPrimvarNames) pvNamesJson.Push(s);
    for (const auto& s : warnings) warningsJson.Push(s);
    for (const auto& s : committedAspects) aspectsJson.Push(s);

    Json resultObj = Json::Object({
        {"resultStatus", "applied"},
        {"targetRevisionAfter", ExpectedRevisionValue(RevisionOfSnapshot(targetAfter))},
        {"solutionFingerprint", EncodeCanonicalUint64String(state->solutionFingerprint)},
        {"changed", !committedAspects.empty()},
        {"positionsChanged", positionsChanged},
        {"transferredVertexCount", static_cast<int64_t>(transferredVerts)},
        {"rejectedVertexCount", static_cast<int64_t>(rejectedVerts)},
        {"transferredNormalCount", static_cast<int64_t>(transferredNormals)},
        {"rejectedNormalCount", static_cast<int64_t>(rejectedNormals)},
        {"vertexCoverage", vertexCoverage},
        {"primvarNames", std::move(pvNamesJson)},
        {"transferredPrimvarSlotCount", static_cast<int64_t>(transferredPrimvarSlots)},
        {"textureOutputs", std::move(textureOutputs)},
        {"warnings", std::move(warningsJson)},
        {"committedAspects", std::move(aspectsJson)},
    });

    if (state->fullResult || commands.GetResultView(ctx) == "full") {
        resultObj.Set("sourceMeshId", args.sourceMeshId);
        resultObj.Set("targetMeshId", args.targetMeshId);
        resultObj.Set("sourceRevisionBefore", ExpectedRevisionValue(RevisionOfSnapshot(liveSourceBefore)));
        resultObj.Set("sourceRevisionAfter", ExpectedRevisionValue(RevisionOfSnapshot(sourceAfter)));
        resultObj.Set("targetRevisionBefore", ExpectedRevisionValue(RevisionOfSnapshot(liveTargetBefore)));
    }

    std::vector<uint8_t> undoPayload = SerializeTextureFileUndoPayload(preparedFiles);
    const ClayCommandUndoMode undoMode = undoPayload.empty()
        ? CLAY_CMD_UNDO_HOST_ONLY
        : CLAY_CMD_UNDO_HOST_THEN_PLUGIN;
    clay::ext::CommandOutcome outcome =
        clay::ext::CommandOutcome::OkJson(resultObj, std::move(undoPayload), undoMode);
    outcome.canonicalParamsJson = state->canonicalParamsJson;
    outcome.statusMessage = "Applied mesh transfer.";
    outcome.undoLabel = "Apply Mesh Transfer";
    return outcome;
}

clay::ext::CommandOutcome ExecuteTransferApply(
    const clay::ext::HostContext& host,
    ClayCommandContext* ctx,
    std::string_view argsJson) {
    TransferApplyArgs args;
    std::string decodeErr;
    if (!DecodeApplyArgs(argsJson, args, decodeErr))
        return clay::ext::CommandOutcome::Fail(std::move(decodeErr));

    if (args.sourceMeshId.empty() || args.targetMeshId.empty() ||
        args.sourceMeshId == args.targetMeshId || args.landmarks.empty()) {
        return clay::ext::CommandOutcome::Fail(
            "Transfer Apply requires different source/target meshes and at least one landmark.");
    }
    if (!args.transferPositions && !args.transferNormals &&
        args.primvars.empty() && args.textures.empty()) {
        return clay::ext::CommandOutcome::Fail("Transfer Apply has no selected products.");
    }

    const clay::ext::Scene scene(host);
    const clay::ext::MeshEdit meshEdit(host);
    const clay::ext::TexturingClient texturing(host);
    const clay::ext::Commands commands(host);
    if (!scene.Available() || !meshEdit)
        return clay::ext::CommandOutcome::Fail("Host scene or mesh_edit interface unavailable.");

    if (auto editCheck = meshEdit.EnsureMeshEditable(args.targetMeshId.c_str(), ctx); !editCheck) {
        return clay::ext::CommandOutcome::Fail(
            editCheck.Message().empty() ? "Transfer target is not editable." : editCheck.Message());
    }

    std::string snapErr;
    const TransferMeshSnapshot sourceBefore =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.sourceMeshId, false, &snapErr);
    if (!sourceBefore.IsValid()) {
        return clay::ext::CommandOutcome::Fail(
            snapErr.empty() ? "Transfer source mesh is unavailable." : snapErr);
    }
    const TransferMeshSnapshot targetBefore =
        CaptureMeshSnapshot(scene, meshEdit, ctx, args.targetMeshId, false, &snapErr);
    if (!targetBefore.IsValid()) {
        return clay::ext::CommandOutcome::Fail(
            snapErr.empty() ? "Transfer target mesh is unavailable." : snapErr);
    }

    if (!MatchesRevision(sourceBefore, args.sourceRevision) ||
        !MatchesRevision(targetBefore, args.targetRevision)) {
        return clay::ext::CommandOutcome::Fail(
            "Transfer Apply revisions are stale; solve and stage again.");
    }

    std::vector<TextureRuntimeInput> textureInputs;
    std::string texErr;
    if (!ValidateTextureSelections(texturing, ctx, args, textureInputs, texErr))
        return clay::ext::CommandOutcome::Fail(texErr);

    auto state = std::make_shared<TransferApplyAsyncState>();
    state->host = host;
    state->args = std::move(args);
    state->sourceBefore = sourceBefore;
    state->targetBefore = targetBefore;
    state->textureInputs = std::move(textureInputs);
    state->fullResult = (commands.GetResultView(ctx) == "full");
    state->canonicalParamsJson = BuildCanonicalArguments(state->args).Dump();

    TransferPreparedStageCache cached;
    if (TryConsumePreparedCache(state->args, state->sourceBefore, state->targetBefore, cached)) {
        state->posStage = std::move(cached.positions);
        state->pvStage = std::move(cached.primvarsStage);
        state->texStages = std::move(cached.textureStages);
        state->solutionFingerprint = cached.solutionFingerprint;
        state->usesPreparedStage = true;
    }

    clay::ext::AsyncCommandSpec asyncSpec;
    asyncSpec.taskLabel = "Applying mesh transfer";
    asyncSpec.displayName = "Apply Mesh Transfer";
    asyncSpec.canonicalParamsJson = state->canonicalParamsJson;
    asyncSpec.showCancelButton = !state->usesPreparedStage;
    asyncSpec.visibleDelayMs = 100u;
    asyncSpec.work = [state](const clay::ext::AsyncTaskContext& task) {
        return RunTransferApplyWorker(state, task);
    };
    asyncSpec.commit = [state](ClayCommandContext* commitCtx) {
        return CommitTransferApplyOnMainThread(state, commitCtx);
    };
    // Temporary PNG cleanup runs race-free in ~TransferApplyAsyncState() once
    // both the worker thread and host callbacks have released `state`.

    if (auto submitted = commands.SubmitAsync(ctx, std::move(asyncSpec)); !submitted) {
        return clay::ext::CommandOutcome::Fail(
            submitted.Message().empty()
                ? "Could not submit Transfer Apply work."
                : submitted.Message());
    }

    Json pendingObj = Json::Object({
        {"resultStatus", "pending"},
    });
    if (state->fullResult) {
        pendingObj.Set("sourceMeshId", state->args.sourceMeshId);
        pendingObj.Set("targetMeshId", state->args.targetMeshId);
    }
    clay::ext::CommandOutcome pending = clay::ext::CommandOutcome::OkJson(pendingObj);
    pending.canonicalParamsJson = state->canonicalParamsJson;
    pending.statusMessage = "Transfer Apply queued.";
    return pending;
}

Json RevisionSchema() {
    return schema::Object({
        {"instanceSerial", schema::CanonicalUint64String()},
        {"topology", schema::CanonicalUint64String()},
        {"positions", schema::CanonicalUint64String()},
        {"attributes", schema::CanonicalUint64String()},
        {"transform", schema::CanonicalUint64String()},
    }, {"instanceSerial", "topology", "positions", "attributes", "transform"},
       "Exact captured mesh identity and typed revision values.", false);
}

Json LocatorSchema() {
    return schema::Object({
        {"faceId", schema::Integer("Stable face ID.", 0)},
        {"triangle", schema::Array(schema::Integer("Dense vertex index.", 0), {}, 3, 3)},
        {"barycentric", schema::Vec3("Triangle barycentric weights.")},
        {"localPosition", schema::Vec3("Captured object-local point.")},
        {"localNormal", schema::Vec3("Captured object-local normal.")},
    }, {"faceId", "triangle", "barycentric", "localPosition", "localNormal"},
       "One canonical surface locator.", false);
}

Json TextureOutputResultSchema() {
    return schema::Object({
        {"channel", schema::Enum({"Albedo", "Normal", "Roughness", "Metallic"})},
        {"targetMaterialId", schema::PrimObjectId()},
        {"input", schema::Enum({"base_color", "geometry_normal", "specular_roughness", "base_metalness"})},
        {"destinationMode", schema::Enum({"UpdateExisting", "CreateNew"})},
        {"authoredPath", schema::String({}, 1, 4096)},
    }, {"channel", "targetMaterialId", "input", "destinationMode", "authoredPath"},
       "One committed target material texture assignment.", false);
}

Json PendingResultSchema(bool includeIds) {
    std::map<std::string, Json> props{{"resultStatus", schema::ConstString("pending")}};
    std::vector<std::string> req{"resultStatus"};
    if (includeIds) {
        props["sourceMeshId"] = schema::PrimObjectId();
        props["targetMeshId"] = schema::PrimObjectId();
        req.push_back("sourceMeshId");
        req.push_back("targetMeshId");
    }
    return schema::Object(std::move(props), std::move(req), "Queued transfer evidence.", false);
}

Json TerminalReceiptSchema() {
    return schema::Object({
        {"resultStatus", schema::ConstString("applied")},
        {"targetRevisionAfter", RevisionSchema()},
        {"solutionFingerprint", schema::CanonicalUint64String()},
        {"changed", schema::Boolean()},
        {"positionsChanged", schema::Boolean()},
        {"transferredVertexCount", schema::Integer({}, 0)},
        {"rejectedVertexCount", schema::Integer({}, 0)},
        {"transferredNormalCount", schema::Integer({}, 0)},
        {"rejectedNormalCount", schema::Integer({}, 0)},
        {"vertexCoverage", schema::Number({}, 0.0, 1.0)},
        {"primvarNames", schema::Array(schema::String({}, 1, 256), {}, 0, 10000)},
        {"transferredPrimvarSlotCount", schema::Integer({}, 0)},
        {"textureOutputs", schema::Array(TextureOutputResultSchema(), {}, 0, 4)},
        {"warnings", schema::Array(schema::String({}, 1, 4096), {}, 0, 10000)},
        {"committedAspects", schema::Array(schema::Enum({"Positions", "Normals", "Primvars", "Textures"}), {}, 1, 4)},
    }, {"resultStatus", "targetRevisionAfter", "solutionFingerprint", "changed", "positionsChanged",
        "transferredVertexCount", "rejectedVertexCount", "transferredNormalCount", "rejectedNormalCount",
        "vertexCoverage", "primvarNames", "transferredPrimvarSlotCount", "textureOutputs", "warnings",
        "committedAspects"},
       "Compact authoritative transfer receipt.", false);
}

Json FullResultSchema() {
    Json obj = TerminalReceiptSchema();
    Json& props = obj["properties"];
    props.Set("sourceMeshId", schema::PrimObjectId());
    props.Set("targetMeshId", schema::PrimObjectId());
    props.Set("sourceRevisionBefore", RevisionSchema());
    props.Set("sourceRevisionAfter", RevisionSchema());
    props.Set("targetRevisionBefore", RevisionSchema());
    Json& req = obj["required"];
    for (const char* k : {"sourceMeshId", "targetMeshId", "sourceRevisionBefore", "sourceRevisionAfter", "targetRevisionBefore"})
        req.Push(k);
    obj.Set("description", "Exact committed transfer evidence.");
    return obj;
}

Json ApplyInputSchema() {
    return schema::Object({
        {"sourceMeshId", schema::PrimObjectId()},
        {"targetMeshId", schema::PrimObjectId()},
        {"expectedSource", RevisionSchema()},
        {"expectedTarget", RevisionSchema()},
        {"landmarks", schema::Array(schema::Object({
            {"id", schema::CanonicalUint64String()},
            {"weight", schema::Number("Positive landmark weight.", 0.000001)},
            {"source", LocatorSchema()},
            {"target", LocatorSchema()},
        }, {"id", "weight", "source", "target"}, {}, false), {}, 1, 10000)},
        {"solverOptions", schema::Object({
            {"solveSpace", schema::Enum({"Local", "World"})},
            {"allowUniformScale", schema::Boolean()},
            {"maximumGraphNodes", schema::Integer({}, 1, 100000)},
            {"graphNeighborCount", schema::Integer({}, 1, 64)},
            {"vertexInfluenceCount", schema::Integer({}, 1, 64)},
            {"nonRigidIterations", schema::Integer({}, 0, 10000)},
            {"icpLevels", schema::Integer({}, 0, 64)},
            {"landmarkWeight", schema::Number({}, 0.0)},
            {"rigidityWeight", schema::Number({}, 0.0)},
            {"surfaceWeight", schema::Number({}, 0.0)},
            {"maximumDistanceFraction", schema::Number({}, 0.0)},
            {"minimumNormalAgreement", schema::Number({}, -1.0, 1.0)},
            {"maximumStretch", schema::Number({}, 1.0)},
        }, {"solveSpace", "allowUniformScale", "maximumGraphNodes", "graphNeighborCount",
            "vertexInfluenceCount", "nonRigidIterations", "icpLevels",
            "landmarkWeight", "rigidityWeight", "surfaceWeight",
            "maximumDistanceFraction", "minimumNormalAgreement", "maximumStretch"}, {}, false)},
        {"vertexPositions", schema::Boolean()},
        {"transferNormals", schema::Boolean()},
        {"primvars", schema::Array(schema::Object({
            {"sourceName", schema::String({}, 1, 256)},
            {"sourceDomain", schema::Enum({"Constant", "Vertex", "Uniform", "FaceVarying", "Varying"})},
            {"conflict", schema::Enum({"Replace", "Skip", "Rename"})},
            {"targetName", schema::String({}, 1, 256)},
        }, {"sourceName", "sourceDomain", "conflict", "targetName"}, {}, false), {}, 0, 10000)},
        {"textures", schema::Array(schema::Object({
            {"channel", schema::Enum({"Albedo", "Normal", "Roughness", "Metallic"})},
            {"sourceUvSet", schema::Integer({}, 0, 255)},
            {"targetUvSet", schema::Integer({}, 0, 255)},
            {"width", schema::Integer({}, 1, 4096)},
            {"height", schema::Integer({}, 1, 4096)},
            {"paddingPixels", schema::Integer({}, 0, 256)},
            {"targetMaterialId", schema::PrimObjectId()},
            {"expectedTargetAuthoredPath", schema::String({}, 0, 4096)},
            {"expectedTargetKey", schema::String()},
            {"expectedTargetNormalScale", schema::Number({}, 0.0)},
            {"fallbackResolvedPath", schema::String({}, 0, 4096)},
            {"destinationMode", schema::Enum({"UpdateExisting", "CreateNew"})},
            {"outputPath", schema::String({}, 1, 4096)},
            {"authoredOutputPath", schema::String({}, 1, 4096)},
            {"sources", schema::Array(schema::Object({
                {"materialId", schema::PrimObjectId()},
                {"authoredPath", schema::String({}, 0, 4096)},
                {"resolvedPath", schema::String({}, 0, 4096)},
                {"component", schema::Enum({"Red", "Green", "Blue", "Alpha"})},
                {"normalScale", schema::Number({}, 0.0)},
                {"nativeKey", schema::String()},
            }, {"materialId", "authoredPath", "resolvedPath", "component", "normalScale"}, {}, false), {}, 1, 10000)},
        }, {"channel", "sourceUvSet", "targetUvSet", "width", "height", "paddingPixels",
            "targetMaterialId", "expectedTargetAuthoredPath", "expectedTargetNormalScale",
            "fallbackResolvedPath", "destinationMode", "outputPath", "authoredOutputPath", "sources"},
           {}, false), {}, 0, 4)},
    }, {"sourceMeshId", "targetMeshId", "expectedSource", "expectedTarget", "landmarks",
        "solverOptions", "vertexPositions", "transferNormals", "primvars", "textures"},
       "Complete replayable mesh transfer request.", false);
}

} // namespace

void PublishPreparedTransferStageForApply(TransferPreparedStageCache cache) {
    std::lock_guard<std::mutex> lock(PreparedCacheMutex());
    PreparedCacheSlot() = std::move(cache);
}

void ClearPreparedTransferStageForApply() {
    std::lock_guard<std::mutex> lock(PreparedCacheMutex());
    PreparedCacheSlot().reset();
}

Json BuildTransferApplyRequestJson(
    const TransferCorrespondenceMap& map,
    bool transferPositions,
    bool transferNormals,
    std::span<const TransferPrimvarSelection> primvars,
    std::span<const TransferTextureSelection> textures) {
    TransferApplyArgs args;
    args.sourceMeshId = map.Source().meshId;
    args.targetMeshId = map.Target().meshId;
    args.sourceRevision = RevisionOfSnapshot(map.Source());
    args.targetRevision = RevisionOfSnapshot(map.Target());
    args.options = map.Options();
    args.transferPositions = transferPositions;
    args.transferNormals = transferNormals;
    args.primvars.assign(primvars.begin(), primvars.end());
    args.textures.assign(textures.begin(), textures.end());
    args.landmarks.reserve(map.Landmarks().size());
    for (const auto& lm : map.Landmarks()) {
        args.landmarks.push_back({
            lm.id,
            lm.weight,
            {lm.source.faceId.value, lm.source.triangleDenseVertices, lm.source.barycentric,
             lm.source.localPosition, lm.source.localNormal},
            {lm.target.faceId.value, lm.target.triangleDenseVertices, lm.target.barycentric,
             lm.target.localPosition, lm.target.localNormal},
        });
    }
    return BuildCanonicalArguments(args);
}

bool RegisterTransferApplyCommand(
    const clay::ext::HostContext& host,
    clay::ext::CommandRegistry& registry,
    std::string& outError) {
    clay::ext::CommandSpec spec;
    spec.id = "mesh.transfer.apply";
    spec.displayName = "Apply Mesh Transfer";
    spec.description =
        "Fits the target to a fixed source using explicit landmarks and atomically applies selected positions, optional interpolated surface normals, generic primvars, and staged material textures to the target mesh.";
    spec.category = "Mesh Editing";
    spec.mutationKind = CLAY_COMMAND_MUTATION;
    spec.executionMode = CLAY_COMMAND_EXECUTION_ASYNCHRONOUS;
    spec.isQuery = false;
    spec.isUndoable = true;
    spec.isRepeatable = false;
    spec.isolationPolicy = CLAY_COMMAND_ISOLATION_ARGUMENT_DEPENDENT;
    spec.audienceFlags = CLAY_CMD_AUDIENCE_PUBLIC | CLAY_CMD_AUDIENCE_AGENT;
    spec.inputSchemaJson = ApplyInputSchema().Dump();
    spec.resultSchemaJson = schema::OneOf({
        PendingResultSchema(false),
        TerminalReceiptSchema(),
    }, "Pending or terminal mesh transfer evidence.").Dump();

    const Json exampleArgs = Json::Object({
        {"sourceMeshId", "/World/Source"},
        {"targetMeshId", "/World/Target"},
        {"expectedSource", Json::Object({
            {"instanceSerial", EncodeCanonicalUint64String(1)},
            {"topology", EncodeCanonicalUint64String(1)},
            {"positions", EncodeCanonicalUint64String(1)},
            {"attributes", EncodeCanonicalUint64String(1)},
            {"transform", EncodeCanonicalUint64String(1)},
        })},
        {"expectedTarget", Json::Object({
            {"instanceSerial", EncodeCanonicalUint64String(2)},
            {"topology", EncodeCanonicalUint64String(1)},
            {"positions", EncodeCanonicalUint64String(1)},
            {"attributes", EncodeCanonicalUint64String(1)},
            {"transform", EncodeCanonicalUint64String(1)},
        })},
        {"landmarks", Json::Array({
            Json::Object({
                {"id", EncodeCanonicalUint64String(1)},
                {"weight", 1.0},
                {"source", Json::Object({
                    {"faceId", 0},
                    {"triangle", Json::Array({0, 1, 2})},
                    {"barycentric", EncodeVec3({1.0f, 0.0f, 0.0f})},
                    {"localPosition", EncodeVec3({0.0f, 0.0f, 0.0f})},
                    {"localNormal", EncodeVec3({0.0f, 1.0f, 0.0f})},
                })},
                {"target", Json::Object({
                    {"faceId", 0},
                    {"triangle", Json::Array({0, 1, 2})},
                    {"barycentric", EncodeVec3({1.0f, 0.0f, 0.0f})},
                    {"localPosition", EncodeVec3({0.0f, 0.0f, 0.0f})},
                    {"localNormal", EncodeVec3({0.0f, 1.0f, 0.0f})},
                })},
            }),
        })},
        {"solverOptions", SolverOptionsValue(TransferSolverOptions{})},
        {"vertexPositions", true},
        {"transferNormals", false},
        {"primvars", Json::Array()},
        {"textures", Json::Array()},
    });
    const Json examplePendingResult = Json::Object({
        {"resultStatus", "pending"},
    });
    const Json exampleFullPendingResult = Json::Object({
        {"resultStatus", "pending"},
        {"sourceMeshId", "/World/Source"},
        {"targetMeshId", "/World/Target"},
    });
    spec.sampleInputJson = exampleArgs.Dump();
    spec.sampleResultJson = examplePendingResult.Dump();

    spec.additionalResultViewsJson = Json::Array({
        Json::Object({
            {"name", "full"},
            {"description",
             "Returns source/target identities and complete before/after revision evidence in addition to the transfer receipt."},
            {"resultSchema", schema::OneOf({PendingResultSchema(true), FullResultSchema()},
                                           "Pending or complete mesh transfer evidence.")},
            {"exampleArgs", exampleArgs},
            {"exampleResult", exampleFullPendingResult},
        }),
    }).Dump();

    spec.execute = [host](ClayCommandContext* ctx, std::string_view argsJson) {
        return ExecuteTransferApply(host, ctx, argsJson);
    };
    spec.resolveIsolation = [](ClayCommandContext*,
                               std::string_view argsJson,
                               ClayCommandIsolationSink& sink) -> clay::ext::Result<void> {
        TransferApplyArgs args;
        std::string decodeErr;
        if (!DecodeApplyArgs(argsJson, args, decodeErr)) {
            return clay::ext::Result<void>::Fail(CLAY_ERR_INVALID_ARGUMENT, std::move(decodeErr));
        }
        const bool modifiesGeometry =
            args.transferPositions || args.transferNormals || !args.primvars.empty();
        if (sink.set_policy) {
            sink.set_policy(
                sink.handle,
                modifiesGeometry
                    ? CLAY_COMMAND_ISOLATION_REQUIRES_WHOLE_MESH
                    : CLAY_COMMAND_ISOLATION_ALLOWED);
        }
        if (sink.add_target && !args.targetMeshId.empty())
            sink.add_target(sink.handle, args.targetMeshId.c_str(), "/targetMeshId");
        return clay::ext::Result<void>::Success();
    };
    spec.undo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
        return ReplayTextureFileUndoPayload(host, ctx, payload, /*isUndo=*/true);
    };
    spec.redo = [host](ClayCommandContext* ctx, std::span<const uint8_t> payload) {
        return ReplayTextureFileUndoPayload(host, ctx, payload, /*isUndo=*/false);
    };
    auto res = registry.Register(host, std::move(spec));
    if (!res) {
        outError = res.Message();
        return false;
    }
    return true;
}

} // namespace clay::transfer
