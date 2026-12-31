#include "TextMeshGenerator.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay_text_ext {
namespace {

using clay::ext::CommandOutcome;
using clay::ext::CommandRegistry;
using clay::ext::CommandSpec;
using clay::ext::HostContext;
using clay::ext::Json;
using clay::ext::MeshOpBuffer;
using clay::ext::MeshOpBuildView;
using clay::ext::MeshOpParams;
using clay::ext::MeshOpRegistry;
using clay::ext::MeshOpSpec;
using clay::ext::MeshOpTaskIo;
using clay::ext::Result;
using clay::ext::SchemaPropertySpec;
using clay::ext::SchemaRegistry;

constexpr const char* kSchemaId = "ClayTextGeneratorAPI";
constexpr const char* kMeshOpTypeId = "clay.textGenerator";
constexpr const char* kDisplayName = "Text Generator";
constexpr const char* kCategory = "Mesh";
constexpr const char* kEnabledProperty = "clay:text:__INSTANCE_NAME__:enabled";
constexpr const char* kListFontsCommandId = "text.listFonts";
constexpr const char* kGenerateMeshCommandId = "text.generateMesh";

struct TextHotState {
    std::string lastResolvedFontPath;
    uint64_t generatedMeshCount = 0u;
};

struct TextGeneratorTask {
    TextMeshRequest request;
};

class TextExtension final : public clay::ext::Extension {
public:
    bool Initialize(const HostContext& host, std::string& error) override {
        if (!clay::ext::MeshOp(host).Available()) {
            error = "Host does not provide clay.mesh_op.";
            return false;
        }
        if (!clay::ext::Schema(host).Available()) {
            error = "Host does not provide clay.schema.";
            return false;
        }
        if (!clay::ext::Commands(host).Available()) {
            error = "Host does not provide clay.commands.";
            return false;
        }

        if (!RegisterSchemaProperties(host, error)) {
            return false;
        }
        if (!RegisterMeshOp(host, error)) {
            return false;
        }
        if (!RegisterCommands(host, error)) {
            return false;
        }
        if (!RegisterBinaryTextProvider(host, error)) {
            return false;
        }

        host.LogInfo("Loaded clay.text extension.");
        return true;
    }

    void Shutdown() override {
        if (binaryProviderRegistered_ &&
            meshKernelsApi_ &&
            meshKernelsApi_->unregister_text_mesh_provider &&
            ownerToken_) {
            (void)meshKernelsApi_->unregister_text_mesh_provider(ownerToken_);
        }
        binaryProviderRegistered_ = false;
        meshKernelsApi_ = nullptr;
        ownerToken_ = nullptr;

        commands_.Clear();
        meshOps_.Clear();
        schemas_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        Json state = Json::Object();
        {
            std::lock_guard<std::mutex> lock(hotStateMutex_);
            state.Set("lastResolvedFontPath", hotState_.lastResolvedFontPath);
            state.Set("generatedMeshCount", hotState_.generatedMeshCount);
        }
        const std::string dumped = state.Dump();
        outBytes.assign(dumped.begin(), dumped.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) {
            return true;
        }
        const std::string_view text(
            reinterpret_cast<const char*>(bytes.data()), bytes.size());
        Json parsed;
        if (!Json::Parse(text, parsed) || !parsed.IsObject()) {
            return true;
        }
        std::lock_guard<std::mutex> lock(hotStateMutex_);
        hotState_.lastResolvedFontPath = parsed.String("lastResolvedFontPath");
        hotState_.generatedMeshCount =
            static_cast<uint64_t>(std::max<int64_t>(0, parsed.Int("generatedMeshCount", 0)));
        return true;
    }

private:
    void RecordGeneratedFont(const std::string& resolvedFontPath) {
        std::lock_guard<std::mutex> lock(hotStateMutex_);
        if (!resolvedFontPath.empty()) {
            hotState_.lastResolvedFontPath = resolvedFontPath;
        }
        ++hotState_.generatedMeshCount;
    }

    std::string LastResolvedFontPath() const {
        std::lock_guard<std::mutex> lock(hotStateMutex_);
        return hotState_.lastResolvedFontPath;
    }

    bool RegisterSchemaProperties(const HostContext& host, std::string& error) {
        auto addProp = [&](SchemaPropertySpec prop) -> bool {
            prop.schemaIdentifier = kSchemaId;
            prop.keyable = true;
            prop.editable = true;
            prop.visible = true;
            auto res = schemas_.RegisterProperty(host, prop);
            if (!res) {
                error = res.Message();
                return false;
            }
            return true;
        };

        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:text";
            p.displayOrder = 0;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:fontPath";
            p.displayOrder = 1;
            p.widgetHint = CLAY_WIDGET_FONT;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:align";
            p.displayOrder = 2;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:size";
            p.displayOrder = 3;
            p.minValue = 0.0;
            p.valueRole = CLAY_VALUE_ROLE_DISTANCE;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:depth";
            p.displayOrder = 4;
            p.minValue = 0.0;
            p.valueRole = CLAY_VALUE_ROLE_DISTANCE;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:depthDivisions";
            p.displayOrder = 5;
            p.minValue = 1.0;
            p.maxValue = 256.0;
            p.stepped = true;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:lineSpacing";
            p.displayOrder = 6;
            p.minValue = 0.1;
            p.maxValue = 5.0;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:tracking";
            p.displayOrder = 7;
            p.valueRole = CLAY_VALUE_ROLE_DISTANCE;
            if (!addProp(std::move(p))) return false;
        }
        {
            SchemaPropertySpec p;
            p.propertyId = "clay:text:__INSTANCE_NAME__:curveTolerance";
            p.displayOrder = 8;
            p.minValue = 0.00001;
            if (!addProp(std::move(p))) return false;
        }

        return true;
    }

    bool RegisterMeshOp(const HostContext& host, std::string& error) {
        MeshOpSpec<TextGeneratorTask> spec;
        spec.typeId = kMeshOpTypeId;
        spec.schemaIdentifier = kSchemaId;
        spec.displayName = kDisplayName;
        spec.category = kCategory;
        spec.enabledProperty = kEnabledProperty;

        spec.prepare = [](const MeshOpBuildView& build, TextGeneratorTask& task) -> Result<void> {
            const MeshOpParams params = build.Params();
            task.request.text = params.String("text", "text");
            task.request.fontPath = params.String("fontPath", "");

            const TextMeshStageDefaults stageDefaults =
                MakeTextMeshStageDefaults(build.MetersPerUnit());
            const float authoredSize = static_cast<float>(params.Number("size", 0.0));
            const float authoredDepth = static_cast<float>(params.Number("depth", 0.0));
            task.request.size = authoredSize > 0.0f ? authoredSize : stageDefaults.size;
            task.request.depth = authoredDepth > 0.0f ? authoredDepth : stageDefaults.depth;
            task.request.depthDivisions = std::clamp(
                static_cast<int>(params.Int("depthDivisions", 1)), 1, 256);
            task.request.tracking = static_cast<float>(params.Number("tracking", 0.0));
            task.request.lineSpacing = std::max(
                0.1f, static_cast<float>(params.Number("lineSpacing", 1.0)));
            const float authoredTolerance =
                static_cast<float>(params.Number("curveTolerance", 0.0));
            task.request.curveTolerance = authoredTolerance > 0.0f
                ? authoredTolerance
                : stageDefaults.curveTolerance;

            TextHorizontalAlign align = TextHorizontalAlign::Center;
            ParseTextHorizontalAlign(params.String("align", "Center"), align);
            task.request.align = align;
            return Result<void>::Success();
        };

        spec.execute = [this](const TextGeneratorTask& task, const MeshOpTaskIo& io) -> Result<void> {
            if (task.request.text.empty()) {
                io.ClearOutput();
                return Result<void>::Success();
            }

            std::string buildError;
            const std::optional<TextMeshData> meshData =
                TextMeshGenerator::Build(task.request, &buildError);
            if (!meshData) {
                return Result<void>::Fail(
                    CLAY_ERR_UNKNOWN,
                    buildError.empty() ? "Text generation failed." : buildError);
            }

            RecordGeneratedFont(meshData->resolvedFontPath);

            MeshOpBuffer out;
            const size_t vertexCount = meshData->verts.size() / 3u;
            out.positions.reserve(vertexCount);
            for (size_t i = 0; i < vertexCount; ++i) {
                out.positions.emplace_back(
                    meshData->verts[i * 3u + 0u],
                    meshData->verts[i * 3u + 1u],
                    meshData->verts[i * 3u + 2u]);
            }

            size_t totalIndexCount = 0u;
            for (const auto& face : meshData->faces) {
                totalIndexCount += face.size();
            }
            out.faceVertexCounts.reserve(meshData->faces.size());
            out.faceVertexIndices.reserve(totalIndexCount);

            for (const auto& face : meshData->faces) {
                out.faceVertexCounts.push_back(static_cast<uint32_t>(face.size()));
                for (int index : face) {
                    if (index < 0 || static_cast<size_t>(index) >= vertexCount) {
                        return Result<void>::Fail(
                            CLAY_ERR_OUT_OF_RANGE,
                            "Generated text mesh contains out-of-range vertex index.");
                    }
                    out.faceVertexIndices.push_back(static_cast<uint32_t>(index));
                }
            }

            return io.SetOutput(out);
        };

        auto res = meshOps_.Register(host, std::move(spec));
        if (!res) {
            error = res.Message();
            return false;
        }
        return true;
    }

    CommandOutcome HandleListFonts(ClayCommandContext* /*ctx*/,
                                   std::string_view /*argsJson*/) {
        const std::vector<AvailableTextFont>& fonts = TextMeshGenerator::GetAvailableFonts();
        Json list = Json::Array();
        list.MutableArray().reserve(fonts.size());
        for (const auto& font : fonts) {
            list.Push(Json::Object({
                {"displayName", font.displayName},
                {"fontPath", font.fontPath},
            }));
        }
        return CommandOutcome::OkJson(Json::Object({{"fonts", std::move(list)}}));
    }

    CommandOutcome HandleGenerateMesh(ClayCommandContext* /*ctx*/,
                                      std::string_view argsJson) {
        Json args;
        std::string parseError;
        if (!Json::Parse(argsJson, args, &parseError) || !args.IsObject()) {
            return CommandOutcome::Fail(
                parseError.empty() ? "Arguments must be a JSON object." : parseError);
        }

        const Json* textVal = args.Get("text");
        if (!textVal || !textVal->IsString()) {
            return CommandOutcome::Fail("Missing required string argument 'text'.");
        }

        TextMeshRequest request;
        request.text = textVal->AsString();

        if (const Json* fontPathVal = args.Get("fontPath")) {
            if (!fontPathVal->IsString()) {
                return CommandOutcome::Fail("Argument 'fontPath' must be a string.");
            }
            request.fontPath = fontPathVal->AsString();
        }
        if (const Json* sizeVal = args.Get("size")) {
            if (!sizeVal->IsNumber()) {
                return CommandOutcome::Fail("Argument 'size' must be a number.");
            }
            request.size = static_cast<float>(sizeVal->AsDouble());
        }
        if (const Json* depthVal = args.Get("depth")) {
            if (!depthVal->IsNumber()) {
                return CommandOutcome::Fail("Argument 'depth' must be a number.");
            }
            request.depth = static_cast<float>(depthVal->AsDouble());
        }
        if (const Json* divVal = args.Get("depthDivisions")) {
            const double num = divVal->AsDouble();
            if (!divVal->IsNumber() ||
                std::floor(num) != num ||
                num < static_cast<double>(std::numeric_limits<int>::min()) ||
                num > static_cast<double>(std::numeric_limits<int>::max())) {
                return CommandOutcome::Fail("Argument 'depthDivisions' must be an integer.");
            }
            request.depthDivisions = static_cast<int>(divVal->AsInt());
        }
        if (const Json* trackingVal = args.Get("tracking")) {
            if (!trackingVal->IsNumber()) {
                return CommandOutcome::Fail("Argument 'tracking' must be a number.");
            }
            request.tracking = static_cast<float>(trackingVal->AsDouble());
        }
        if (const Json* lineSpacingVal = args.Get("lineSpacing")) {
            if (!lineSpacingVal->IsNumber()) {
                return CommandOutcome::Fail("Argument 'lineSpacing' must be a number.");
            }
            request.lineSpacing = static_cast<float>(lineSpacingVal->AsDouble());
        }
        if (const Json* tolVal = args.Get("curveTolerance")) {
            if (!tolVal->IsNumber()) {
                return CommandOutcome::Fail("Argument 'curveTolerance' must be a number.");
            }
            request.curveTolerance = static_cast<float>(tolVal->AsDouble());
        }
        if (const Json* alignVal = args.Get("align")) {
            if (!alignVal->IsString()) {
                return CommandOutcome::Fail("Argument 'align' must be a string.");
            }
            TextHorizontalAlign parsedAlign = TextHorizontalAlign::Center;
            const std::string alignStr = alignVal->AsString();
            if (!ParseTextHorizontalAlign(alignStr, parsedAlign)) {
                return CommandOutcome::Fail("Invalid alignment value: " + alignStr);
            }
            request.align = parsedAlign;
        }

        std::string buildError;
        const std::optional<TextMeshData> meshData =
            TextMeshGenerator::Build(request, &buildError);
        if (!meshData) {
            return CommandOutcome::Fail(
                buildError.empty() ? "Text geometry generation failed." : buildError);
        }

        RecordGeneratedFont(meshData->resolvedFontPath);

        Json verts = Json::Array();
        verts.MutableArray().reserve(meshData->verts.size());
        for (float v : meshData->verts) {
            verts.Push(std::isfinite(v) ? static_cast<double>(v) : 0.0);
        }

        Json faceCounts = Json::Array();
        faceCounts.MutableArray().reserve(meshData->faces.size());
        Json faceIndices = Json::Array();
        for (const auto& face : meshData->faces) {
            faceCounts.Push(static_cast<int>(face.size()));
            for (int idx : face) {
                faceIndices.Push(idx);
            }
        }

        const Vec3 boundsMin = meshData->bounds.IsValid() ? meshData->bounds.min : Vec3::Zero();
        const Vec3 boundsMax = meshData->bounds.IsValid() ? meshData->bounds.max : Vec3::Zero();

        Json out = Json::Object({
            {"verts", std::move(verts)},
            {"faceCounts", std::move(faceCounts)},
            {"faceIndices", std::move(faceIndices)},
            {"boundsMin", Json::FromVec3(boundsMin)},
            {"boundsMax", Json::FromVec3(boundsMax)},
            {"resolvedFontPath", meshData->resolvedFontPath},
        });
        return CommandOutcome::OkJson(out);
    }

    bool RegisterCommands(const HostContext& host, std::string& error) {
        namespace schema = clay::ext::schema;
        {
            CommandSpec spec;
            spec.id = kListFontsCommandId;
            spec.displayName = "List Text Fonts";
            spec.description = "List installed system fonts available to the 3D text generator.";
            spec.category = "Text";
            spec.mutationKind = CLAY_COMMAND_QUERY;
            spec.isQuery = true;
            spec.isUndoable = false;
            spec.isRepeatable = false;
            spec.inputSchemaJson = schema::Object().Dump();
            spec.resultSchemaJson = schema::Object(
                {{"fonts", schema::Array(schema::Object(
                     {{"displayName", schema::String()}, {"fontPath", schema::String()}},
                     {"displayName", "fontPath"}))}},
                {"fonts"}).Dump();
            spec.sampleInputJson = Json::Object().Dump();
            spec.sampleResultJson = Json::Object({
                {"fonts", Json::Array({Json::Object({
                    {"displayName", "Arial"},
                    {"fontPath", "C:/Windows/Fonts/arial.ttf"},
                })})},
            }).Dump();
            spec.execute = [this](ClayCommandContext* ctx, std::string_view argsJson) {
                return HandleListFonts(ctx, argsJson);
            };
            auto res = commands_.Register(host, std::move(spec));
            if (!res) {
                error = res.Message();
                return false;
            }
        }

        {
            CommandSpec spec;
            spec.id = kGenerateMeshCommandId;
            spec.displayName = "Generate Text Mesh";
            spec.description =
                "Generate an extruded 3D indexed polygon mesh from a UTF-8 text string.";
            spec.category = "Text";
            spec.mutationKind = CLAY_COMMAND_QUERY;
            spec.isQuery = true;
            spec.isUndoable = false;
            spec.isRepeatable = false;
            spec.inputSchemaJson = schema::Object(
                {
                    {"text", schema::String()},
                    {"fontPath", schema::String()},
                    {"size", schema::Number()},
                    {"depth", schema::Number()},
                    {"depthDivisions", schema::Int(1, 256)},
                    {"tracking", schema::Number()},
                    {"lineSpacing", schema::Number()},
                    {"curveTolerance", schema::Number()},
                    {"align", schema::Enum({"Left", "Center", "Right"})},
                },
                {"text"}).Dump();
            spec.resultSchemaJson = schema::Object(
                {
                    {"verts", schema::Array(schema::Number())},
                    {"faceCounts", schema::Array(schema::Int(0, 2147483647))},
                    {"faceIndices", schema::Array(schema::Int(0, 2147483647))},
                    {"boundsMin", schema::Vec3()},
                    {"boundsMax", schema::Vec3()},
                    {"resolvedFontPath", schema::String()},
                },
                {"verts", "faceCounts", "faceIndices", "boundsMin", "boundsMax", "resolvedFontPath"})
                .Dump();
            spec.sampleInputJson = Json::Object({
                {"text", "Hi"},
                {"size", 1},
                {"depth", 0.15},
                {"depthDivisions", 1},
                {"align", "Center"},
            }).Dump();
            spec.sampleResultJson = Json::Object({
                {"verts", Json::Array({0, 0, 0, 1, 0, 0, 0, 1, 0})},
                {"faceCounts", Json::Array({3})},
                {"faceIndices", Json::Array({0, 1, 2})},
                {"boundsMin", Json::Array({0, 0, 0})},
                {"boundsMax", Json::Array({1, 1, 0})},
                {"resolvedFontPath", "C:/Windows/Fonts/arial.ttf"},
            }).Dump();
            spec.execute = [this](ClayCommandContext* ctx, std::string_view argsJson) {
                return HandleGenerateMesh(ctx, argsJson);
            };
            auto res = commands_.Register(host, std::move(spec));
            if (!res) {
                error = res.Message();
                return false;
            }
        }

        return true;
    }

    static ClayStatus CLAY_EXT_CALL HandleBinaryListFonts(
        void* /*userData*/,
        void* visitorCtx,
        ClayTextFontVisitorFn visitor,
        ClayErrorBuffer* outError) {
        if (!visitor) {
            clay_write_error(outError, "Null ClayTextFontVisitorFn.");
            return CLAY_ERR_INVALID_ARGUMENT;
        }
        try {
            const std::vector<AvailableTextFont>& fonts =
                TextMeshGenerator::GetAvailableFonts();
            std::vector<ClayTextFontEntry> entries;
            entries.reserve(fonts.size());
            for (const auto& font : fonts) {
                entries.push_back(ClayTextFontEntry{
                    font.displayName.c_str(),
                    font.fontPath.c_str(),
                });
            }
            return visitor(
                visitorCtx,
                entries.empty() ? nullptr : entries.data(),
                static_cast<uint64_t>(entries.size()));
        } catch (const std::exception& ex) {
            clay_write_error(outError, ex.what());
            return CLAY_ERR_UNKNOWN;
        } catch (...) {
            clay_write_error(outError, "Unknown exception listing text fonts.");
            return CLAY_ERR_UNKNOWN;
        }
    }

    static ClayStatus CLAY_EXT_CALL HandleBinaryBuildMesh(
        void* userData,
        const ClayTextMeshRequest* cRequest,
        void* visitorCtx,
        ClayTextMeshVisitorFn visitor,
        ClayErrorBuffer* outError) {
        if (!cRequest || cRequest->struct_size < sizeof(ClayTextMeshRequest) || !visitor) {
            clay_write_error(outError, "Invalid binary text mesh request arguments.");
            return CLAY_ERR_INVALID_ARGUMENT;
        }
        try {
            TextMeshRequest request;
            request.text = cRequest->text ? std::string(cRequest->text) : std::string{};
            request.fontPath =
                cRequest->font_path ? std::string(cRequest->font_path) : std::string{};
            request.size = cRequest->size;
            request.depth = cRequest->depth;
            request.depthDivisions = static_cast<int>(cRequest->depth_divisions);
            request.tracking = cRequest->tracking;
            request.lineSpacing = cRequest->line_spacing;
            request.curveTolerance = cRequest->curve_tolerance;
            switch (static_cast<ClayTextHorizontalAlign>(cRequest->align)) {
                case CLAY_TEXT_ALIGN_LEFT:
                    request.align = TextHorizontalAlign::Left;
                    break;
                case CLAY_TEXT_ALIGN_RIGHT:
                    request.align = TextHorizontalAlign::Right;
                    break;
                case CLAY_TEXT_ALIGN_CENTER:
                default:
                    request.align = TextHorizontalAlign::Center;
                    break;
            }

            std::string buildError;
            const std::optional<TextMeshData> meshData =
                TextMeshGenerator::Build(request, &buildError);
            if (!meshData) {
                clay_write_error(
                    outError,
                    buildError.empty() ? "Text geometry generation failed." : buildError.c_str());
                return CLAY_ERR_UNKNOWN;
            }

            if (auto* self = static_cast<TextExtension*>(userData)) {
                self->RecordGeneratedFont(meshData->resolvedFontPath);
            }

            size_t totalIndices = 0u;
            for (const auto& face : meshData->faces) {
                totalIndices += face.size();
            }

            std::vector<uint32_t> faceCounts;
            faceCounts.reserve(meshData->faces.size());
            std::vector<int32_t> faceIndices;
            faceIndices.reserve(totalIndices);
            for (const auto& face : meshData->faces) {
                faceCounts.push_back(static_cast<uint32_t>(face.size()));
                for (int idx : face) {
                    faceIndices.push_back(static_cast<int32_t>(idx));
                }
            }

            ClayTextMeshView view{};
            view.struct_size = sizeof(ClayTextMeshView);
            view.vertices_xyz = meshData->verts.empty() ? nullptr : meshData->verts.data();
            view.vertex_float_count = static_cast<uint64_t>(meshData->verts.size());
            view.face_counts = faceCounts.empty() ? nullptr : faceCounts.data();
            view.face_count = static_cast<uint64_t>(faceCounts.size());
            view.face_indices = faceIndices.empty() ? nullptr : faceIndices.data();
            view.face_index_count = static_cast<uint64_t>(faceIndices.size());
            if (meshData->bounds.IsValid()) {
                view.bounds_min = ClayVec3{
                    meshData->bounds.min.x,
                    meshData->bounds.min.y,
                    meshData->bounds.min.z,
                };
                view.bounds_max = ClayVec3{
                    meshData->bounds.max.x,
                    meshData->bounds.max.y,
                    meshData->bounds.max.z,
                };
                view.has_bounds = CLAY_TRUE;
            } else {
                view.has_bounds = CLAY_FALSE;
            }
            view.resolved_font_path = meshData->resolvedFontPath.c_str();

            return visitor(visitorCtx, &view);
        } catch (const std::exception& ex) {
            clay_write_error(outError, ex.what());
            return CLAY_ERR_UNKNOWN;
        } catch (...) {
            clay_write_error(outError, "Unknown exception building text mesh.");
            return CLAY_ERR_UNKNOWN;
        }
    }

    bool RegisterBinaryTextProvider(const HostContext& host, std::string& error) {
        const auto* meshKernels =
            host.QueryInterface<ClayMeshKernelsApi>(CLAY_IFACE_MESH_KERNELS);
        if (!meshKernels ||
            meshKernels->struct_size < sizeof(ClayMeshKernelsApi) ||
            !meshKernels->register_text_mesh_provider) {
            return true;
        }

        ClayTextMeshProviderDesc desc{};
        desc.struct_size = sizeof(ClayTextMeshProviderDesc);
        desc.user_data = this;
        desc.list_fonts = &TextExtension::HandleBinaryListFonts;
        desc.build_mesh = &TextExtension::HandleBinaryBuildMesh;

        char errBuf[512]{};
        ClayErrorBuffer err{errBuf, sizeof(errBuf)};
        const ClayStatus status =
            meshKernels->register_text_mesh_provider(host.Owner(), &desc, &err);
        if (status != CLAY_OK) {
            error = errBuf[0]
                ? std::string(errBuf)
                : "Failed to register binary text mesh provider.";
            return false;
        }

        meshKernelsApi_ = meshKernels;
        ownerToken_ = host.Owner();
        binaryProviderRegistered_ = true;
        return true;
    }

    mutable std::mutex hotStateMutex_;
    TextHotState hotState_;
    const ClayMeshKernelsApi* meshKernelsApi_ = nullptr;
    ClayOwnerToken ownerToken_ = nullptr;
    bool binaryProviderRegistered_ = false;
    SchemaRegistry schemas_;
    MeshOpRegistry meshOps_;
    CommandRegistry commands_;
};

} // namespace
} // namespace clay_text_ext

CLAY_REGISTER_EXTENSION(clay_text_ext::TextExtension)
