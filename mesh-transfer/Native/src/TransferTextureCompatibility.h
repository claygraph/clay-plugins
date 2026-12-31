#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace clay::transfer {

enum class TransferTextureChannel {
    Albedo = 0,
    Normal = 1,
    Roughness = 2,
    Metallic = 3
};

enum class TransferTextureComponent {
    Red = 0,
    Green = 1,
    Blue = 2,
    Alpha = 3
};

enum class TransferTextureDestinationMode {
    UpdateExisting = 0,
    CreateNew = 1
};

enum class TransferTextureColorPolicy {
    RawLinear = 0,
    SrgbColor = 1
};

struct TransferTextureImageData {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgba8;

    bool IsValid() const noexcept {
        return width > 0 && height > 0 &&
               rgba8.size() == static_cast<size_t>(width) * static_cast<size_t>(height) * 4u;
    }
};

struct TransferMaterialTextureUse {
    std::string materialId;
    std::string input; // OpenPBR logical input: base_color, geometry_normal, specular_roughness, base_metalness
    std::string key;
    std::string filePropertyPath;
    std::string authoredPath;
    std::string resolvedPath;
    std::string coordinatePrimvar;
    int uvSetIndex = 0;
    bool hasCoordinatePrimvar = false;
    bool hasExistingTexture = false;
    std::array<float, 2> coordinateFallback{0.0f, 0.0f};
    std::array<float, 6> coordinateTransform{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    std::string wrapS = "repeat";
    std::string wrapT = "repeat";
    std::array<float, 4> imageScale{1.0f, 1.0f, 1.0f, 1.0f};
    std::array<float, 4> imageBias{0.0f, 0.0f, 0.0f, 0.0f};
    TransferTextureColorPolicy colorPolicy = TransferTextureColorPolicy::RawLinear;
    TransferTextureComponent component = TransferTextureComponent::Red;
    std::string output = "rgb"; // "rgb", "r", "g", "b", "a"
    float normalScale = 1.0f;
    std::string authoringDiagnostic;
};

inline const char* MaterialInputNameForTransferChannel(TransferTextureChannel channel) noexcept {
    switch (channel) {
        case TransferTextureChannel::Albedo: return "base_color";
        case TransferTextureChannel::Normal: return "geometry_normal";
        case TransferTextureChannel::Roughness: return "specular_roughness";
        case TransferTextureChannel::Metallic: return "base_metalness";
    }
    return "base_color";
}

inline const char* TransferTextureChannelName(TransferTextureChannel channel) noexcept {
    switch (channel) {
        case TransferTextureChannel::Albedo: return "Albedo";
        case TransferTextureChannel::Normal: return "Normal";
        case TransferTextureChannel::Roughness: return "Roughness";
        case TransferTextureChannel::Metallic: return "Metallic";
    }
    return "Albedo";
}

inline std::optional<TransferTextureChannel> TransferChannelForMaterialInput(
    std::string_view input) noexcept {
    if (input == "base_color" || input == "Albedo") return TransferTextureChannel::Albedo;
    if (input == "geometry_normal" || input == "Normal") return TransferTextureChannel::Normal;
    if (input == "specular_roughness" || input == "Roughness") return TransferTextureChannel::Roughness;
    if (input == "base_metalness" || input == "Metallic") return TransferTextureChannel::Metallic;
    return std::nullopt;
}

inline const char* TransferTextureComponentName(TransferTextureComponent component) noexcept {
    switch (component) {
        case TransferTextureComponent::Red: return "Red";
        case TransferTextureComponent::Green: return "Green";
        case TransferTextureComponent::Blue: return "Blue";
        case TransferTextureComponent::Alpha: return "Alpha";
    }
    return "Red";
}

inline const char* TextureDestinationModeName(TransferTextureDestinationMode mode) noexcept {
    return mode == TransferTextureDestinationMode::UpdateExisting
        ? "UpdateExisting"
        : "CreateNew";
}

inline std::array<bool, 4> MaterialTextureTargetStorageChannels(
    const TransferMaterialTextureUse& use) noexcept {
    if (use.output == "rgb" || use.output.empty())
        return {true, true, true, false};
    if (use.output == "r") return {true, false, false, false};
    if (use.output == "g") return {false, true, false, false};
    if (use.output == "b") return {false, false, true, false};
    if (use.output == "a") return {false, false, false, true};
    return {true, true, true, false};
}

} // namespace clay::transfer
