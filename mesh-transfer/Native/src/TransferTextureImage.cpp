#include "TransferTextureImage.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <system_error>

namespace clay::transfer {
namespace {

std::filesystem::path PathFromUtf8(std::string_view utf8) {
#if defined(_WIN32)
    return std::filesystem::path(std::u8string(
        reinterpret_cast<const char8_t*>(utf8.data()),
        reinterpret_cast<const char8_t*>(utf8.data() + utf8.size())));
#else
    return std::filesystem::path(std::string(utf8));
#endif
}

std::string PathToUtf8(const std::filesystem::path& path, bool genericSlashes = false) {
#if defined(_WIN32)
    const std::u8string u8 = genericSlashes ? path.generic_u8string() : path.u8string();
    return std::string(reinterpret_cast<const char*>(u8.data()), u8.size());
#else
    return genericSlashes ? path.generic_string() : path.string();
#endif
}

TransferTextureComponent ToComponent(ClayTextureComponentKind kind) noexcept {
    switch (kind) {
        case CLAY_TEX_COMPONENT_G: return TransferTextureComponent::Green;
        case CLAY_TEX_COMPONENT_B: return TransferTextureComponent::Blue;
        case CLAY_TEX_COMPONENT_A: return TransferTextureComponent::Alpha;
        case CLAY_TEX_COMPONENT_R:
        case CLAY_TEX_COMPONENT_RGB:
        default: return TransferTextureComponent::Red;
    }
}

std::string OutputTokenForComponent(ClayTextureComponentKind kind) {
    switch (kind) {
        case CLAY_TEX_COMPONENT_R: return "r";
        case CLAY_TEX_COMPONENT_G: return "g";
        case CLAY_TEX_COMPONENT_B: return "b";
        case CLAY_TEX_COMPONENT_A: return "a";
        case CLAY_TEX_COMPONENT_RGB:
        default: return "rgb";
    }
}

} // namespace

std::optional<std::string> TextureFileIdentity(std::string_view filePath) {
    if (filePath.empty()) return std::nullopt;
    const std::filesystem::path raw = PathFromUtf8(filePath);
    std::error_code ec;
    std::filesystem::path normalized = std::filesystem::weakly_canonical(raw, ec);
    if (ec || normalized.empty()) {
        ec.clear();
        normalized = std::filesystem::absolute(raw, ec).lexically_normal();
        if (ec || normalized.empty())
            normalized = raw.lexically_normal();
    }
    std::string id = PathToUtf8(normalized, /*genericSlashes=*/true);
#if defined(_WIN32)
    std::transform(id.begin(), id.end(), id.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
#endif
    return id;
}

bool TextureFilesAlias(std::string_view lhs, std::string_view rhs) {
    if (lhs.empty() || rhs.empty()) return false;
    std::error_code ec;
    const std::filesystem::path lp = PathFromUtf8(lhs);
    const std::filesystem::path rp = PathFromUtf8(rhs);
    if (std::filesystem::exists(lp, ec) && !ec && std::filesystem::exists(rp, ec) && !ec) {
        const bool eq = std::filesystem::equivalent(lp, rp, ec);
        if (!ec) return eq;
    }
    const auto li = TextureFileIdentity(lhs);
    const auto ri = TextureFileIdentity(rhs);
    return li.has_value() && ri.has_value() && *li == *ri;
}

uint64_t TextureFileFingerprint(std::string_view filePath) {
    if (filePath.empty()) return 0u;
    std::vector<uint8_t> bytes;
    if (!ReadFileBytes(filePath, bytes) || bytes.empty())
        return 0u;
    uint64_t hash = 14695981039346656037ULL;
    for (uint8_t b : bytes) {
        hash ^= static_cast<uint64_t>(b);
        hash *= 1099511628211ULL;
    }
    return hash == 0u ? 1u : hash;
}

bool ReadFileBytes(std::string_view filePath,
                   std::vector<uint8_t>& outBytes,
                   std::string* outError) {
    outBytes.clear();
    if (filePath.empty()) {
        if (outError) *outError = "File path is empty.";
        return false;
    }
    std::ifstream in(PathFromUtf8(filePath), std::ios::binary | std::ios::ate);
    if (!in) {
        if (outError) *outError = "Could not open file for reading: " + std::string(filePath);
        return false;
    }
    const std::streamoff size = in.tellg();
    if (size < 0) {
        if (outError) *outError = "Could not determine file size: " + std::string(filePath);
        return false;
    }
    outBytes.resize(static_cast<size_t>(size));
    in.seekg(0, std::ios::beg);
    if (size > 0 && !in.read(reinterpret_cast<char*>(outBytes.data()), size)) {
        outBytes.clear();
        if (outError) *outError = "Failed to read file bytes: " + std::string(filePath);
        return false;
    }
    return true;
}

bool WriteFileBytesAtomic(std::string_view filePath,
                          std::span<const uint8_t> bytes,
                          std::string* outError) {
    if (filePath.empty()) {
        if (outError) *outError = "Output file path is empty.";
        return false;
    }
    const std::filesystem::path finalPath = PathFromUtf8(filePath);
    std::error_code ec;
    if (!finalPath.parent_path().empty()) {
        std::filesystem::create_directories(finalPath.parent_path(), ec);
        if (ec) {
            if (outError) *outError = "Failed to create output directory.";
            return false;
        }
    }
    const std::filesystem::path tempPath = PathFromUtf8(MakeTextureTemporaryPath(filePath));
    {
        std::ofstream out(tempPath, std::ios::binary | std::ios::trunc);
        if (!out) {
            if (outError) *outError = "Could not create temporary file for atomic write.";
            return false;
        }
        if (!bytes.empty() &&
            !out.write(reinterpret_cast<const char*>(bytes.data()),
                       static_cast<std::streamsize>(bytes.size()))) {
            out.close();
            std::filesystem::remove(tempPath, ec);
            if (outError) *outError = "Failed writing temporary file bytes.";
            return false;
        }
        out.flush();
        if (!out) {
            out.close();
            std::filesystem::remove(tempPath, ec);
            if (outError) *outError = "Failed flushing temporary file bytes.";
            return false;
        }
    }
    std::filesystem::rename(tempPath, finalPath, ec);
    if (ec) {
        std::error_code rmEc;
        std::filesystem::remove(finalPath, rmEc);
        ec.clear();
        std::filesystem::rename(tempPath, finalPath, ec);
        if (ec) {
            std::filesystem::remove(tempPath, rmEc);
            if (outError) *outError = "Failed replacing output file: " + std::string(filePath);
            return false;
        }
    }
    return true;
}

std::string MakeTextureTemporaryPath(std::string_view finalPath) {
    static std::atomic<uint64_t> counter{1u};
    const uint64_t seq = counter.fetch_add(1u, std::memory_order_relaxed);
    const auto now = static_cast<uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count());
    const std::filesystem::path p = PathFromUtf8(finalPath);
    const std::string ext = p.extension().string();
    const std::string stem = p.stem().string();
    const std::filesystem::path tmp =
        p.parent_path() / (stem + ".clay_transfer_tmp_" + std::to_string(now) + "_" + std::to_string(seq) + ext);
    return PathToUtf8(tmp);
}

TransferTextureImageData DecodeTextureTransferImage(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    std::string_view assetOrFilePath,
    std::string* outDiagnostic) {
    TransferTextureImageData image;
    if (assetOrFilePath.empty() || !texturing.Available())
        return image;

    clay::ext::DecodedTextureData decoded;
    std::string err;
    const std::string pathStr(assetOrFilePath);
    if (!texturing.DecodeTextureAsset(ctx, pathStr.c_str(), decoded, 0u, &err)) {
        if (outDiagnostic) *outDiagnostic = err;
        return image;
    }
    if (decoded.isFloatingPoint || decoded.bitsPerComponent > 8u) {
        if (outDiagnostic) {
            *outDiagnostic =
                "Texture transfer requires lossless 8-bit images; floating-point or high-bit-depth sources are not supported.";
        }
        return image;
    }
    if (decoded.width == 0u || decoded.height == 0u ||
        decoded.rgba8.size() != static_cast<size_t>(decoded.width) * static_cast<size_t>(decoded.height) * 4u) {
        if (outDiagnostic) *outDiagnostic = "Decoded texture did not provide valid RGBA8 pixels.";
        return image;
    }
    image.width = static_cast<int>(decoded.width);
    image.height = static_cast<int>(decoded.height);
    image.rgba8 = std::move(decoded.rgba8);
    return image;
}

bool WriteTextureTransferPng(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    std::string_view filePath,
    const TransferTextureImageData& image,
    std::string* outError) {
    if (!texturing.Available()) {
        if (outError) *outError = "Host texturing interface is unavailable.";
        return false;
    }
    if (!image.IsValid()) {
        if (outError) *outError = "Cannot write invalid transfer texture image.";
        return false;
    }
    const std::string pathStr(filePath);
    return texturing.WriteTextureFile(
        ctx,
        pathStr.c_str(),
        static_cast<uint32_t>(image.width),
        static_cast<uint32_t>(image.height),
        CLAY_PIXEL_FMT_RGBA8_UNORM,
        image.rgba8.data(),
        static_cast<uint64_t>(image.rgba8.size()),
        outError);
}

std::vector<TransferMaterialTextureUse> CollectMaterialTextureUsesForMesh(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    const char* meshPrimPath) {
    std::vector<TransferMaterialTextureUse> result;
    if (!texturing.Available() || !meshPrimPath || !*meshPrimPath)
        return result;

    std::vector<clay::ext::MaterialTextureTargetInfo> targets;
    if (!texturing.ListMaterialTextureTargets(ctx, meshPrimPath, targets))
        return result;

    result.reserve(targets.size());
    for (const auto& t : targets) {
        TransferMaterialTextureUse use;
        use.materialId = t.materialPrimPath;
        use.input = t.channelName;
        use.key = t.key;
        use.filePropertyPath = t.filePropertyPath;
        use.authoredPath = t.authoredAssetPath;
        use.resolvedPath = t.resolvedFilePath;
        use.coordinatePrimvar = t.uvPrimvarName;
        use.hasCoordinatePrimvar = !t.uvPrimvarName.empty();
        use.uvSetIndex = std::max(0, t.uvSetIndex);
        use.hasExistingTexture = t.hasExistingTexture;
        use.colorPolicy = t.isSrgb
            ? TransferTextureColorPolicy::SrgbColor
            : TransferTextureColorPolicy::RawLinear;
        use.component = ToComponent(t.componentKind);
        use.output = OutputTokenForComponent(t.componentKind);
        use.normalScale = 1.0f;
        result.push_back(std::move(use));
    }
    return result;
}

} // namespace clay::transfer
