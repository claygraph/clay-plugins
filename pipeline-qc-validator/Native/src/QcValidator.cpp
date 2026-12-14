/**
 * @file QcValidator.cpp
 * @brief Official MIT studio QC pipeline hook & studio:// URI resolver (clay.pipeline.qc_validator).
 *
 * Demonstrates clean-room clay.io.v1:
 *  1. Registers a `studio://` custom asset URI resolver mapping
 *     `studio://<relative-path>` against `CLAY_STUDIO_ASSET_ROOT` (or anchor dir).
 *  2. Registers a `PreExport` QC hook that enforces non-empty exports and blocks
 *     paths containing forbidden staging markers (`__qc_reject__`) with structured
 *     QC diagnostics.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/io.hpp>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>

namespace {

class QcValidatorExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        clay::ext::IoUriResolverSpec resolver;
        resolver.resolverId = "clay.pipeline.qc_validator.studio_uri";
        resolver.scheme = "studio";
        resolver.priority = 100;
        resolver.resolve = [](std::string_view uri,
                              std::string_view anchor,
                              std::string& outPath,
                              std::string& outErr) -> bool {
            constexpr std::string_view kPrefix = "studio://";
            if (uri.size() <= kPrefix.size() || uri.substr(0, kPrefix.size()) != kPrefix) {
                outErr = "Expected studio://<relative-asset-path> URI.";
                return false;
            }
            const std::string_view rel = uri.substr(kPrefix.size());
            if (rel.find("..") != std::string_view::npos) {
                outErr = "studio:// URI must not traverse parent directories ('..').";
                return false;
            }

            std::filesystem::path root;
            if (const char* envRoot = std::getenv("CLAY_STUDIO_ASSET_ROOT"); envRoot && *envRoot) {
                root = std::filesystem::path(envRoot);
            } else if (!anchor.empty()) {
                root = std::filesystem::path(anchor).parent_path();
            } else {
                root = std::filesystem::current_path();
            }
            const std::filesystem::path resolved = (root / std::filesystem::path(rel)).lexically_normal();
            outPath = resolved.generic_string();
            return true;
        };
        if (!io_.RegisterUriResolver(host, std::move(resolver), error))
            return false;

        clay::ext::PipelineHookSpec hook;
        hook.hookId = "clay.pipeline.qc_validator.pre_export";
        hook.displayName = "Studio Pre-Export QC Gate";
        hook.eventMask = clay::ext::PipelineEventBit(CLAY_PIPELINE_PRE_EXPORT);
        hook.priority = 50;
        hook.onEvent = [](const ClayPipelineEventView& ev, const clay::ext::PipelineHookReply& reply) {
            const std::string_view path = ev.file_path_utf8 ? std::string_view(ev.file_path_utf8) : std::string_view{};
            if (path.empty()) {
                reply.AddDiagnostic(CLAY_QC_ERROR, "QC001", "", "Export path must not be empty.");
                reply.Veto("QC001: Export path must not be empty.");
                return false;
            }
            if (path.find("__qc_reject__") != std::string_view::npos) {
                reply.AddDiagnostic(CLAY_QC_ERROR, "QC002", "", "Export target matched forbidden __qc_reject__ rule.");
                reply.Veto("QC002: Export rejected by Studio Pre-Export QC Gate.");
                return false;
            }
            reply.AddDiagnostic(CLAY_QC_INFO, "QC000", "", "Studio Pre-Export QC checks passed.");
            return true;
        };
        if (!io_.RegisterPipelineHook(host, std::move(hook), error))
            return false;

        host.LogInfo("Loaded official MIT clay.pipeline.qc_validator.");
        return true;
    }

    void Shutdown() override { io_.Clear(); }

private:
    clay::ext::IoRegistryHandle io_;
};

} // namespace

CLAY_REGISTER_EXTENSION(QcValidatorExtension)
