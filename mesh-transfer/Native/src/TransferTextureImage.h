#pragma once

#include "TransferTextureCompatibility.h"

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::transfer {

std::optional<std::string> TextureFileIdentity(std::string_view filePath);
bool TextureFilesAlias(std::string_view lhs, std::string_view rhs);
uint64_t TextureFileFingerprint(std::string_view filePath);

bool ReadFileBytes(std::string_view filePath,
                   std::vector<uint8_t>& outBytes,
                   std::string* outError = nullptr);

bool WriteFileBytesAtomic(std::string_view filePath,
                          std::span<const uint8_t> bytes,
                          std::string* outError = nullptr);

std::string MakeTextureTemporaryPath(std::string_view finalPath);

TransferTextureImageData DecodeTextureTransferImage(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    std::string_view assetOrFilePath,
    std::string* outDiagnostic = nullptr);

bool WriteTextureTransferPng(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    std::string_view filePath,
    const TransferTextureImageData& image,
    std::string* outError = nullptr);

std::vector<TransferMaterialTextureUse> CollectMaterialTextureUsesForMesh(
    const clay::ext::TexturingClient& texturing,
    ClayCommandContext* ctx,
    const char* meshPrimPath);

} // namespace clay::transfer
