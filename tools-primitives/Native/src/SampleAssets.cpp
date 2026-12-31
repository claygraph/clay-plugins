#include "SampleAssets.h"
#include "PrimitiveGenerator.h"

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <filesystem>

namespace clay::primitives {
namespace {

constexpr std::array<SampleAsset, 4> kAssets{{
    {"humanoid", "Humanoid", "Clay", "Clay.usdc", true},
    {"canine", "Canine", "Copper", "Copper.usdc", true},
    {"arachnid", "Arachnid", "Spike", "Spike.usdc", true},
    {"scorpion", "Scorpion", "Sting", "Sting.usdc", true},
}};

} // namespace

std::span<const SampleAsset> GetSampleAssets() noexcept {
    return kAssets;
}

const SampleAsset* FindSampleAsset(std::string_view id) noexcept {
    for (const auto& asset : kAssets) {
        if (id == asset.id)
            return &asset;
    }
    return nullptr;
}

bool ResolveSampleAssetPath(const clay::ext::HostContext& host,
                            const SampleAsset& asset,
                            std::string& outPath,
                            std::string& outError) {
    outPath.clear();
    const std::string rel = std::string("Assets/samples/") + asset.file;
    if (!host.ResolvePackagePath(rel, outPath) || outPath.empty()) {
        outError = "Could not resolve sample asset path: " + rel;
        return false;
    }
    std::error_code ec;
    const std::u8string u8Path(
        reinterpret_cast<const char8_t*>(outPath.data()), outPath.size());
    if (!std::filesystem::is_regular_file(std::filesystem::path(u8Path), ec)) {
        outError = "Sample asset is missing or invalid: " + outPath;
        return false;
    }
    return true;
}

bool ImportSampleAsset(const clay::ext::HostContext& host,
                       ClayCommandContext* ctx,
                       const SampleAsset& asset,
                       bool rigged,
                       const std::string& parentPath,
                       const std::string& rootName,
                       const clay::ext::EulerTRS& localTransform,
                       bool hasExplicitTransform,
                       std::string& outRootPath,
                       std::string& outError) {
    outRootPath.clear();
    if (rigged && !asset.hasSkeleton) {
        outError = std::string(asset.label) +
            " is mesh-only; its skeleton asset has not been supplied yet.";
        return false;
    }

    std::string filePath;
    if (!ResolveSampleAssetPath(host, asset, filePath, outError))
        return false;

    clay::ext::Assets assets(host);
    if (!assets) {
        outError = "Host does not provide clay.assets.";
        return false;
    }

    clay::ext::UsdSubstageImportOptions opts;
    opts.parentPath = parentPath;
    opts.rootName = rootName.empty() ? std::string(asset.label) : rootName;
    opts.sourceSubtreePath = std::string("/World/") + asset.character;
    opts.autoMatchStageSpace = true;
    opts.hoistSingleSourceRoot = true;
    opts.stripRigAndSkin = !rigged;

    auto importRes = assets.ImportUsdSubstage(ctx, filePath.c_str(), opts);
    if (!importRes) {
        outError = importRes.Message().empty() ? "Sample import failed." : importRes.Message();
        return false;
    }
    outRootPath = std::move(importRes).Value();

    if (hasExplicitTransform) {
        clay::ext::Scene scene(host);
        if (scene) {
            clay::ext::EulerTRS combined = localTransform;
            if (auto importedTrs = scene.GetLocalTRS(ctx, outRootPath.c_str()); importedTrs) {
                const clay::ext::Mat4 finalMat = localTransform.ToMat4() * importedTrs->ToMat4();
                combined = DecomposeMatrixToEulerTRS(finalMat);
            }
            if (auto setRes = scene.SetLocalTRS(ctx, outRootPath.c_str(), combined); !setRes) {
                outError = setRes.Message();
            }
        }
    }

    return true;
}

} // namespace clay::primitives
