#pragma once

#include <clay_ext/clay_ext.hpp>

#include <span>
#include <string>
#include <string_view>

namespace clay::primitives {

struct SampleAsset {
    const char* id;
    const char* label;
    const char* character;
    const char* file;
    bool hasSkeleton;
};

std::span<const SampleAsset> GetSampleAssets() noexcept;
const SampleAsset* FindSampleAsset(std::string_view id) noexcept;

bool ResolveSampleAssetPath(const clay::ext::HostContext& host,
                            const SampleAsset& asset,
                            std::string& outPath,
                            std::string& outError);

bool ImportSampleAsset(const clay::ext::HostContext& host,
                       ClayCommandContext* ctx,
                       const SampleAsset& asset,
                       bool rigged,
                       const std::string& parentPath,
                       const std::string& rootName,
                       const clay::ext::EulerTRS& localTransform,
                       bool hasExplicitTransform,
                       std::string& outRootPath,
                       std::string& outError);

} // namespace clay::primitives
