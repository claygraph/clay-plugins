#pragma once

#include <clay_ext/clay_ext.hpp>

#include <optional>
#include <string>
#include <vector>

namespace clay_text_ext {

using Vec3 = clay::ext::Vec3;
using BoundingBox3 = clay::ext::BBox3;

enum class TextHorizontalAlign {
    Left,
    Center,
    Right,
};

struct TextMeshRequest {
    std::string text;
    std::string fontPath;
    float size = 1.0f;
    float depth = 0.15f;
    int depthDivisions = 1;
    float tracking = 0.0f;
    float lineSpacing = 1.0f;
    float curveTolerance = 0.01f;
    TextHorizontalAlign align = TextHorizontalAlign::Center;
};

struct TextMeshStageDefaults {
    float size = 1.0f;
    float depth = 0.15f;
    float curveTolerance = 0.01f;
    float scaleMin = 0.1f;
    float scaleMax = 10.0f;
};

struct AvailableTextFont {
    std::string displayName;
    std::string fontPath;
};

struct TextMeshData {
    std::vector<float> verts;
    std::vector<std::vector<int>> faces;
    BoundingBox3 bounds;
    std::string resolvedFontPath;
};

class TextMeshGenerator {
public:
    static std::optional<TextMeshData> Build(const TextMeshRequest& request,
                                             std::string* error = nullptr);

    static std::string SuggestedFontPath();
    static const std::vector<AvailableTextFont>& GetAvailableFonts();
    static std::string DisplayNameForFontPath(const std::string& requested);
    static bool ResolveFontPath(const std::string& requested,
                                std::string& resolvedPath,
                                std::string* error = nullptr);
};

TextMeshStageDefaults MakeTextMeshStageDefaults(double metersPerUnit);
std::string ToString(TextHorizontalAlign align);
bool ParseTextHorizontalAlign(const std::string& value, TextHorizontalAlign& align);

} // namespace clay_text_ext
