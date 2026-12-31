#include "TextMeshGenerator.h"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H

#include <hb.h>
#include <hb-ot.h>

#include <CDT.h>
#include <clipper2/clipper.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace fs = std::filesystem;

namespace {

using Clipper2Lib::BooleanOp;
using Clipper2Lib::ClipType;
using Clipper2Lib::FillRule;
using Clipper2Lib::PathD;
using Clipper2Lib::PathsD;
using Clipper2Lib::PointD;
using Clipper2Lib::PolyPathD;
using Clipper2Lib::PolyTreeD;

constexpr double kEpsilon = 1e-6;
constexpr int kClipperPrecision = 6;
constexpr int kMaxDepthDivisions = 256;

struct DVec2 {
    double x = 0.0;
    double y = 0.0;

    DVec2 operator+(const DVec2& other) const { return {x + other.x, y + other.y}; }
    DVec2 operator-(const DVec2& other) const { return {x - other.x, y - other.y}; }
    DVec2 operator*(double scalar) const { return {x * scalar, y * scalar}; }
};

struct ShapedGlyph {
    uint32_t glyphIndex = 0;
    double x = 0.0;
    double y = 0.0;
};

struct LineLayout {
    std::vector<ShapedGlyph> glyphs;
    double width = 0.0;
};

struct BoundaryLoop {
    std::vector<DVec2> points;
    bool isHole = false;
};

struct AvailableFontRecord {
    clay_text_ext::AvailableTextFont font;
    std::string normalizedDisplayName;
    std::string normalizedStem;
    std::string normalizedFile;
    int priority = 0;
};

double ConvertMetersToStageUnits(double meters, double metersPerUnit) noexcept {
    const double unitsPerMeter =
        (std::isfinite(metersPerUnit) && metersPerUnit > 0.0)
            ? (1.0 / metersPerUnit)
            : 100.0;
    return meters * unitsPerMeter;
}

#if defined(_WIN32)
std::string WideToUtf8(std::wstring_view wide) {
    if (wide.empty())
        return {};
    if (wide.size() > static_cast<size_t>((std::numeric_limits<int>::max)()))
        return {};
    const int length = WideCharToMultiByte(
        CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()),
        nullptr, 0, nullptr, nullptr);
    if (length <= 0)
        return {};
    std::string utf8(static_cast<size_t>(length), '\0');
    const int converted = WideCharToMultiByte(
        CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()),
        utf8.data(), length, nullptr, nullptr);
    if (converted <= 0)
        return {};
    utf8.resize(static_cast<size_t>(converted));
    return utf8;
}

bool TryUtf8ToWide(std::string_view text, std::wstring& outWide) {
    outWide.clear();
    if (text.empty())
        return true;
    if (text.size() > static_cast<size_t>((std::numeric_limits<int>::max)()))
        return false;
    const int length = MultiByteToWideChar(
        CP_UTF8, MB_ERR_INVALID_CHARS, text.data(),
        static_cast<int>(text.size()), nullptr, 0);
    if (length <= 0)
        return false;
    std::wstring wide(static_cast<size_t>(length), L'\0');
    const int converted = MultiByteToWideChar(
        CP_UTF8, MB_ERR_INVALID_CHARS, text.data(),
        static_cast<int>(text.size()), wide.data(), length);
    if (converted != length)
        return false;
    outWide = std::move(wide);
    return true;
}

std::wstring FallbackAnsiToWide(std::string_view text) {
    if (text.empty())
        return {};
    if (text.size() > static_cast<size_t>((std::numeric_limits<int>::max)()))
        return {};
    const int length = MultiByteToWideChar(
        CP_ACP, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
    if (length <= 0)
        return {};
    std::wstring wide(static_cast<size_t>(length), L'\0');
    const int converted = MultiByteToWideChar(
        CP_ACP, 0, text.data(), static_cast<int>(text.size()),
        wide.data(), length);
    if (converted <= 0)
        return {};
    wide.resize(static_cast<size_t>(converted));
    return wide;
}

std::wstring ReadEnvWide(const char* name) {
    if (!name || name[0] == '\0')
        return {};
    std::wstring wideName;
    if (!TryUtf8ToWide(name, wideName) || wideName.empty())
        return {};

    DWORD required = GetEnvironmentVariableW(wideName.c_str(), nullptr, 0);
    while (required > 0) {
        std::wstring value(static_cast<size_t>(required), L'\0');
        const DWORD written = GetEnvironmentVariableW(
            wideName.c_str(), value.data(), required);
        if (written == 0)
            return {};
        if (written < required) {
            value.resize(static_cast<size_t>(written));
            return value;
        }
        required = written;
    }
    return {};
}
#endif

std::string PathToUtf8(const fs::path& path) {
#if defined(_WIN32)
    return WideToUtf8(path.native());
#else
    return path.string();
#endif
}

std::string GenericPathToUtf8(const fs::path& path) {
#if defined(_WIN32)
    return WideToUtf8(path.generic_wstring());
#else
    return path.generic_string();
#endif
}

fs::path PathFromUtf8(std::string_view text) {
    if (text.empty())
        return {};
#if defined(_WIN32)
    std::wstring wide;
    if (TryUtf8ToWide(text, wide))
        return fs::path(std::move(wide));
    return fs::path(FallbackAnsiToWide(text));
#else
    return fs::path(std::string(text));
#endif
}

fs::path ReadEnvPath(const char* name) {
    if (!name || name[0] == '\0')
        return {};
#if defined(_WIN32)
    std::wstring wide = ReadEnvWide(name);
    if (wide.empty())
        return {};
    return fs::path(std::move(wide));
#else
    const char* value = std::getenv(name);
    if (!value || value[0] == '\0')
        return {};
    return fs::path(value);
#endif
}

double Cross(const DVec2& a, const DVec2& b) {
    return a.x * b.y - a.y * b.x;
}

double Cross(const DVec2& a, const DVec2& b, const DVec2& c) {
    return Cross(b - a, c - a);
}

double LengthSq(const DVec2& value) {
    return value.x * value.x + value.y * value.y;
}

bool NearlyEqual(const DVec2& a, const DVec2& b, double epsilon = kEpsilon) {
    return LengthSq(a - b) <= epsilon * epsilon;
}

double PolygonArea(const std::vector<DVec2>& points) {
    if (points.size() < 3) return 0.0;

    double area = 0.0;
    for (size_t i = 0; i < points.size(); ++i) {
        const DVec2& a = points[i];
        const DVec2& b = points[(i + 1) % points.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5;
}

bool IsCollinear(const DVec2& a, const DVec2& b, const DVec2& c) {
    return std::abs(Cross(a, b, c)) <= 1e-8;
}

void CleanRing(std::vector<DVec2>& ring) {
    if (ring.empty()) return;

    std::vector<DVec2> deduped;
    deduped.reserve(ring.size());
    for (const DVec2& point : ring) {
        if (!deduped.empty() && NearlyEqual(deduped.back(), point)) continue;
        deduped.push_back(point);
    }

    if (deduped.size() > 1 && NearlyEqual(deduped.front(), deduped.back())) {
        deduped.pop_back();
    }

    bool removed = true;
    while (removed && deduped.size() >= 3) {
        removed = false;
        for (size_t i = 0; i < deduped.size(); ++i) {
            const DVec2& prev = deduped[(i + deduped.size() - 1) % deduped.size()];
            const DVec2& curr = deduped[i];
            const DVec2& next = deduped[(i + 1) % deduped.size()];
            if (NearlyEqual(prev, curr) || NearlyEqual(curr, next) || IsCollinear(prev, curr, next)) {
                deduped.erase(deduped.begin() + static_cast<std::ptrdiff_t>(i));
                removed = true;
                break;
            }
        }
    }

    ring = std::move(deduped);
}

void EnsureOrientation(std::vector<DVec2>& ring, bool wantCcw) {
    const double area = PolygonArea(ring);
    if ((wantCcw && area < 0.0) || (!wantCcw && area > 0.0)) {
        std::reverse(ring.begin(), ring.end());
    }
}

std::string NormalizeFontToken(std::string_view value) {
    std::string normalized;
    normalized.reserve(value.size());
    for (char ch : value) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch) != 0) {
            normalized.push_back(static_cast<char>(std::tolower(uch)));
        }
    }
    return normalized;
}

std::string TrimCopy(std::string_view value) {
    size_t start = 0;
    size_t end = value.size();
    while (start < end && std::isspace(static_cast<unsigned char>(value[start])) != 0) ++start;
    while (end > start && std::isspace(static_cast<unsigned char>(value[end - 1])) != 0) --end;
    return std::string(value.substr(start, end - start));
}

bool HasFontExtension(const fs::path& path) {
    const std::string ext = NormalizeFontToken(PathToUtf8(path.extension()));
    return ext == "ttf" || ext == "otf" || ext == "ttc";
}

std::optional<std::string> CanonicalExistingPath(const fs::path& path) {
    std::error_code ec;
    if (!fs::exists(path, ec)) return std::nullopt;
    const fs::path canonical = fs::weakly_canonical(path, ec);
    return ec ? std::optional<std::string>(GenericPathToUtf8(path))
              : std::optional<std::string>(GenericPathToUtf8(canonical));
}

std::optional<std::string> FindRelativeToAncestors(const fs::path& relative) {
    std::error_code ec;
    fs::path probe = fs::current_path(ec);
    if (ec) return std::nullopt;

    for (int depth = 0; depth < 6; ++depth) {
        if (auto resolved = CanonicalExistingPath(probe / relative)) {
            return resolved;
        }
        if (!probe.has_parent_path()) break;
        probe = probe.parent_path();
    }
    return std::nullopt;
}

std::vector<fs::path> FontSearchRoots() {
    std::vector<fs::path> roots;

#if defined(_WIN32)
    roots.emplace_back("C:/Windows/Fonts");
    if (const fs::path localAppData = ReadEnvPath("LOCALAPPDATA"); !localAppData.empty()) {
        roots.emplace_back(localAppData / "Microsoft/Windows/Fonts");
    }
#elif defined(__APPLE__)
    roots.emplace_back("/System/Library/Fonts");
    roots.emplace_back("/System/Library/Fonts/Supplemental");
    roots.emplace_back("/Library/Fonts");
    if (const fs::path home = ReadEnvPath("HOME"); !home.empty()) {
        roots.emplace_back(home / "Library/Fonts");
    }
#else
    roots.emplace_back("/usr/share/fonts");
    roots.emplace_back("/usr/local/share/fonts");
    roots.emplace_back("/usr/share/fonts/truetype");
    roots.emplace_back("/usr/share/fonts/opentype");
    if (const fs::path home = ReadEnvPath("HOME"); !home.empty()) {
        roots.emplace_back(home / ".fonts");
        roots.emplace_back(home / ".local/share/fonts");
    }
#endif

    return roots;
}

int FontPriority(const fs::path& path, std::string_view styleName) {
    int priority = 0;
    const std::string normalizedStyle = NormalizeFontToken(styleName);

    if (normalizedStyle == "regular" || normalizedStyle == "normal" || normalizedStyle.empty()) priority += 30;
    else if (normalizedStyle == "medium") priority += 20;

    const std::string ext = NormalizeFontToken(PathToUtf8(path.extension()));
    if (ext == "ttf") priority += 8;
    else if (ext == "otf") priority += 6;
    else if (ext == "ttc") priority += 2;

    priority -= static_cast<int>(GenericPathToUtf8(path).size() / 16);
    return priority;
}

std::string MakeFontDisplayName(const FT_Face face, const fs::path& path) {
    const std::string family = TrimCopy(face && face->family_name ? face->family_name : PathToUtf8(path.stem()));
    const std::string style = TrimCopy(face && face->style_name ? face->style_name : "");
    const std::string normalizedStyle = NormalizeFontToken(style);
    if (style.empty() || normalizedStyle == "regular" || normalizedStyle == "normal") {
        return family;
    }
    return family + " " + style;
}

bool BetterFontCandidate(const AvailableFontRecord& candidate,
                         const AvailableFontRecord& existing) {
    if (candidate.priority != existing.priority) return candidate.priority > existing.priority;
    return candidate.font.fontPath < existing.font.fontPath;
}

std::vector<AvailableFontRecord> DiscoverAvailableFontRecords() {
    FT_Library library = nullptr;
    if (FT_Init_FreeType(&library) != 0) return {};

    auto libraryGuard = std::unique_ptr<std::remove_pointer_t<FT_Library>, decltype(&FT_Done_FreeType)>(
        library, &FT_Done_FreeType);

    std::unordered_map<std::string, AvailableFontRecord> bestByName;
    std::unordered_map<std::string, bool> visitedPaths;

    for (const fs::path& root : FontSearchRoots()) {
        std::error_code ec;
        if (!fs::exists(root, ec) || ec) continue;

        fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, ec);
        fs::recursive_directory_iterator end;
        for (; it != end; it.increment(ec)) {
            if (ec) {
                ec.clear();
                continue;
            }
            std::error_code fileEc;
            if (!it->is_regular_file(fileEc) || fileEc) continue;

            const fs::path candidate = it->path();
            if (!HasFontExtension(candidate)) continue;

            const auto canonicalPath = CanonicalExistingPath(candidate);
            if (!canonicalPath) continue;
            if (!visitedPaths.emplace(*canonicalPath, true).second) continue;

            std::vector<char> fallbackBytes;
            FT_Face face = nullptr;
            if (FT_New_Face(library, canonicalPath->c_str(), 0, &face) != 0 || face == nullptr) {
                std::ifstream fontStream(candidate, std::ios::binary);
                if (!fontStream)
                    continue;
                fallbackBytes.assign(
                    (std::istreambuf_iterator<char>(fontStream)),
                    std::istreambuf_iterator<char>());
                if (fallbackBytes.empty())
                    continue;
                if (FT_New_Memory_Face(
                        library,
                        reinterpret_cast<const FT_Byte*>(fallbackBytes.data()),
                        static_cast<FT_Long>(fallbackBytes.size()),
                        0,
                        &face) != 0 || face == nullptr) {
                    continue;
                }
            }

            const auto faceGuard = std::unique_ptr<std::remove_pointer_t<FT_Face>, decltype(&FT_Done_Face)>(
                face, &FT_Done_Face);

            AvailableFontRecord record;
            record.font.fontPath = *canonicalPath;
            record.font.displayName = MakeFontDisplayName(face, candidate);
            record.normalizedDisplayName = NormalizeFontToken(record.font.displayName);
            record.normalizedStem = NormalizeFontToken(PathToUtf8(candidate.stem()));
            record.normalizedFile = NormalizeFontToken(PathToUtf8(candidate.filename()));
            record.priority = FontPriority(candidate, face->style_name ? face->style_name : "");

            if (record.normalizedDisplayName.empty()) continue;

            auto existing = bestByName.find(record.normalizedDisplayName);
            if (existing == bestByName.end() || BetterFontCandidate(record, existing->second)) {
                bestByName[record.normalizedDisplayName] = std::move(record);
            }
        }
    }

    std::vector<AvailableFontRecord> records;
    records.reserve(bestByName.size());
    for (auto& [_, record] : bestByName) {
        records.push_back(std::move(record));
    }

    std::sort(records.begin(), records.end(), [](const AvailableFontRecord& a, const AvailableFontRecord& b) {
        if (a.font.displayName != b.font.displayName) return a.font.displayName < b.font.displayName;
        return a.font.fontPath < b.font.fontPath;
    });

    return records;
}

const std::vector<AvailableFontRecord>& AvailableFontRecords() {
    static const std::vector<AvailableFontRecord> records = DiscoverAvailableFontRecords();
    return records;
}

std::optional<std::string> SearchFontByName(std::string_view requested) {
    const std::string normalizedQuery = NormalizeFontToken(requested);
    if (normalizedQuery.empty()) return std::nullopt;

    for (const AvailableFontRecord& record : AvailableFontRecords()) {
        if (record.normalizedDisplayName == normalizedQuery
            || record.normalizedStem == normalizedQuery
            || record.normalizedFile == normalizedQuery) {
            return record.font.fontPath;
        }
    }

    return std::nullopt;
}

std::vector<std::string> SplitLines(const std::string& text) {
    std::vector<std::string> lines;
    std::string current;

    for (char ch : text) {
        if (ch == '\r') continue;
        if (ch == '\n') {
            lines.push_back(current);
            current.clear();
            continue;
        }
        current.push_back(ch);
    }

    lines.push_back(current);
    return lines;
}

void AppendQuadratic(std::vector<DVec2>& points,
                     const DVec2& p0,
                     const DVec2& p1,
                     const DVec2& p2,
                     double toleranceSq,
                     int depth = 0) {
    const DVec2 curveMid = (p0 + p1 * 2.0 + p2) * 0.25;
    const DVec2 lineMid = (p0 + p2) * 0.5;
    if (LengthSq(curveMid - lineMid) <= toleranceSq || depth >= 12) {
        points.push_back(p2);
        return;
    }

    const DVec2 p01 = (p0 + p1) * 0.5;
    const DVec2 p12 = (p1 + p2) * 0.5;
    const DVec2 mid = (p01 + p12) * 0.5;

    AppendQuadratic(points, p0, p01, mid, toleranceSq, depth + 1);
    AppendQuadratic(points, mid, p12, p2, toleranceSq, depth + 1);
}

double DistancePointToLineSq(const DVec2& p, const DVec2& a, const DVec2& b) {
    const DVec2 ab = b - a;
    const double denom = LengthSq(ab);
    if (denom <= kEpsilon) return LengthSq(p - a);
    const double t = std::clamp(((p - a).x * ab.x + (p - a).y * ab.y) / denom, 0.0, 1.0);
    const DVec2 projected = a + ab * t;
    return LengthSq(p - projected);
}

void AppendCubic(std::vector<DVec2>& points,
                 const DVec2& p0,
                 const DVec2& p1,
                 const DVec2& p2,
                 const DVec2& p3,
                 double toleranceSq,
                 int depth = 0) {
    const double d1 = DistancePointToLineSq(p1, p0, p3);
    const double d2 = DistancePointToLineSq(p2, p0, p3);
    if ((d1 <= toleranceSq && d2 <= toleranceSq) || depth >= 12) {
        points.push_back(p3);
        return;
    }

    const DVec2 p01 = (p0 + p1) * 0.5;
    const DVec2 p12 = (p1 + p2) * 0.5;
    const DVec2 p23 = (p2 + p3) * 0.5;
    const DVec2 p012 = (p01 + p12) * 0.5;
    const DVec2 p123 = (p12 + p23) * 0.5;
    const DVec2 mid = (p012 + p123) * 0.5;

    AppendCubic(points, p0, p01, p012, mid, toleranceSq, depth + 1);
    AppendCubic(points, mid, p123, p23, p3, toleranceSq, depth + 1);
}

class OutlineBuilder {
public:
    explicit OutlineBuilder(double tolerance)
        : toleranceSq_(std::max(1e-8, tolerance * tolerance)) {}

    std::vector<std::vector<DVec2>> Finalize() {
        FinishContour();
        return std::move(contours_);
    }

    static int MoveTo(const FT_Vector* to, void* user) {
        auto& builder = *static_cast<OutlineBuilder*>(user);
        builder.FinishContour();
        builder.current_.push_back(builder.ToPoint(*to));
        return 0;
    }

    static int LineTo(const FT_Vector* to, void* user) {
        auto& builder = *static_cast<OutlineBuilder*>(user);
        if (builder.current_.empty()) {
            builder.current_.push_back(builder.ToPoint(*to));
        } else {
            builder.current_.push_back(builder.ToPoint(*to));
        }
        return 0;
    }

    static int ConicTo(const FT_Vector* control, const FT_Vector* to, void* user) {
        auto& builder = *static_cast<OutlineBuilder*>(user);
        if (builder.current_.empty()) return 0;

        const DVec2 p0 = builder.current_.back();
        const DVec2 p1 = builder.ToPoint(*control);
        const DVec2 p2 = builder.ToPoint(*to);
        AppendQuadratic(builder.current_, p0, p1, p2, builder.toleranceSq_);
        return 0;
    }

    static int CubicTo(const FT_Vector* control1,
                       const FT_Vector* control2,
                       const FT_Vector* to,
                       void* user) {
        auto& builder = *static_cast<OutlineBuilder*>(user);
        if (builder.current_.empty()) return 0;

        const DVec2 p0 = builder.current_.back();
        const DVec2 p1 = builder.ToPoint(*control1);
        const DVec2 p2 = builder.ToPoint(*control2);
        const DVec2 p3 = builder.ToPoint(*to);
        AppendCubic(builder.current_, p0, p1, p2, p3, builder.toleranceSq_);
        return 0;
    }

private:
    DVec2 ToPoint(const FT_Vector& point) const {
        return {static_cast<double>(point.x), static_cast<double>(point.y)};
    }

    void FinishContour() {
        if (current_.empty()) return;
        CleanRing(current_);
        if (current_.size() >= 3) {
            contours_.push_back(current_);
        }
        current_.clear();
    }

    double toleranceSq_ = 0.0;
    std::vector<DVec2> current_;
    std::vector<std::vector<DVec2>> contours_;
};

bool ExtractGlyphContours(FT_Face face,
                          uint32_t glyphIndex,
                          double curveToleranceUnits,
                          std::vector<std::vector<DVec2>>& contours,
                          std::string* error) {
    const FT_Int32 loadFlags = FT_LOAD_NO_BITMAP | FT_LOAD_NO_HINTING | FT_LOAD_NO_SCALE;
    if (FT_Load_Glyph(face, glyphIndex, loadFlags) != 0) {
        if (error) *error = "Failed to load glyph outline from font.";
        return false;
    }

    if (face->glyph->format != FT_GLYPH_FORMAT_OUTLINE) {
        contours.clear();
        return true;
    }

    OutlineBuilder builder(curveToleranceUnits);
    FT_Outline_Funcs callbacks{};
    callbacks.move_to = &OutlineBuilder::MoveTo;
    callbacks.line_to = &OutlineBuilder::LineTo;
    callbacks.conic_to = &OutlineBuilder::ConicTo;
    callbacks.cubic_to = &OutlineBuilder::CubicTo;
    callbacks.shift = 0;
    callbacks.delta = 0;

    if (FT_Outline_Decompose(&face->glyph->outline, &callbacks, &builder) != 0) {
        if (error) *error = "Failed to decompose glyph outline.";
        return false;
    }

    contours = builder.Finalize();
    return true;
}

LineLayout ShapeLine(hb_font_t* font, const std::string& text, double trackingUnits) {
    LineLayout layout;

    hb_buffer_t* buffer = hb_buffer_create();
    hb_buffer_add_utf8(buffer, text.c_str(), static_cast<int>(text.size()), 0, static_cast<int>(text.size()));
    hb_buffer_guess_segment_properties(buffer);
    hb_shape(font, buffer, nullptr, 0);

    unsigned int glyphCount = 0;
    hb_glyph_info_t* infos = hb_buffer_get_glyph_infos(buffer, &glyphCount);
    hb_glyph_position_t* positions = hb_buffer_get_glyph_positions(buffer, &glyphCount);

    double penX = 0.0;
    double penY = 0.0;
    layout.glyphs.reserve(glyphCount);

    for (unsigned int i = 0; i < glyphCount; ++i) {
        layout.glyphs.push_back({
            infos[i].codepoint,
            penX + static_cast<double>(positions[i].x_offset),
            penY + static_cast<double>(positions[i].y_offset),
        });

        penX += static_cast<double>(positions[i].x_advance);
        penY += static_cast<double>(positions[i].y_advance);
        if (trackingUnits != 0.0 && i + 1 < glyphCount) {
            penX += trackingUnits;
        }
    }

    layout.width = penX;
    hb_buffer_destroy(buffer);
    return layout;
}

std::vector<DVec2> FromPathD(const PathD& path) {
    std::vector<DVec2> contour;
    contour.reserve(path.size());
    for (const PointD& point : path) {
        contour.push_back({point.x, point.y});
    }
    return contour;
}

void CollectBoundaryLoops(const PolyPathD& node, std::vector<BoundaryLoop>& loops) {
    for (size_t i = 0; i < node.Count(); ++i) {
        const PolyPathD* child = node.Child(i);
        std::vector<DVec2> ring = FromPathD(child->Polygon());
        CleanRing(ring);
        if (ring.size() >= 3) {
            EnsureOrientation(ring, !child->IsHole());
            loops.push_back({std::move(ring), child->IsHole()});
        }
        CollectBoundaryLoops(*child, loops);
    }
}

void CleanLoopIndices(std::vector<std::size_t>& indices) {
    if (indices.empty()) return;

    std::vector<std::size_t> cleaned;
    cleaned.reserve(indices.size());
    for (const std::size_t index : indices) {
        if (!cleaned.empty() && cleaned.back() == index) continue;
        cleaned.push_back(index);
    }

    if (cleaned.size() > 1 && cleaned.front() == cleaned.back()) {
        cleaned.pop_back();
    }

    bool removed = true;
    while (removed && cleaned.size() >= 3) {
        removed = false;
        for (size_t i = 0; i < cleaned.size(); ++i) {
            const std::size_t prev = cleaned[(i + cleaned.size() - 1) % cleaned.size()];
            const std::size_t curr = cleaned[i];
            const std::size_t next = cleaned[(i + 1) % cleaned.size()];
            if (prev == curr || curr == next || prev == next) {
                cleaned.erase(cleaned.begin() + static_cast<std::ptrdiff_t>(i));
                removed = true;
                break;
            }
        }
    }

    indices = std::move(cleaned);
}

bool BuildTriangulationInputs(const std::vector<BoundaryLoop>& loops,
                              std::vector<CDT::V2d<double>>& vertices,
                              std::vector<CDT::Edge>& edges,
                              std::vector<std::vector<std::size_t>>& loopIndices,
                              std::string* error) {
    vertices.clear();
    edges.clear();
    loopIndices.clear();

    std::vector<std::vector<std::size_t>> rawLoops;
    for (const BoundaryLoop& loop : loops) {
        std::vector<std::size_t> indices;
        indices.reserve(loop.points.size());
        for (const DVec2& point : loop.points) {
            indices.push_back(vertices.size());
            vertices.emplace_back(point.x, point.y);
        }
        rawLoops.push_back(std::move(indices));
    }

    auto duplicates = CDT::RemoveDuplicates(vertices);
    loopIndices.reserve(rawLoops.size());
    for (const auto& rawLoop : rawLoops) {
        std::vector<std::size_t> remapped;
        remapped.reserve(rawLoop.size());
        for (const std::size_t index : rawLoop) {
            remapped.push_back(duplicates.mapping[index]);
        }
        CleanLoopIndices(remapped);
        if (remapped.size() >= 3) {
            loopIndices.push_back(std::move(remapped));
        }
    }

    for (const auto& loop : loopIndices) {
        for (size_t i = 0; i < loop.size(); ++i) {
            const std::size_t next = (i + 1) % loop.size();
            if (loop[i] == loop[next]) continue;
            edges.emplace_back(static_cast<CDT::VertInd>(loop[i]),
                               static_cast<CDT::VertInd>(loop[next]));
        }
    }

    if (vertices.empty() || edges.empty()) {
        if (error) *error = "Text produced no triangulatable outline.";
        return false;
    }

    return true;
}

void AppendVertex(std::vector<float>& verts,
                  const DVec2& point,
                  float z,
                  clay_text_ext::BoundingBox3& bounds) {
    verts.push_back(static_cast<float>(point.x));
    verts.push_back(static_cast<float>(point.y));
    verts.push_back(z);
    bounds.Expand(clay_text_ext::Vec3{
        static_cast<float>(point.x),
        static_cast<float>(point.y),
        z,
    });
}

} // namespace

namespace clay_text_ext {

TextMeshStageDefaults MakeTextMeshStageDefaults(double metersPerUnit) {
    TextMeshStageDefaults defaults;
    defaults.size = static_cast<float>(ConvertMetersToStageUnits(0.5, metersPerUnit));
    defaults.depth = static_cast<float>(ConvertMetersToStageUnits(0.075, metersPerUnit));
    defaults.curveTolerance = static_cast<float>(ConvertMetersToStageUnits(0.005, metersPerUnit));
    defaults.scaleMin = static_cast<float>(ConvertMetersToStageUnits(0.05, metersPerUnit));
    defaults.scaleMax = static_cast<float>(ConvertMetersToStageUnits(5.0, metersPerUnit));
    return defaults;
}

std::string TextMeshGenerator::SuggestedFontPath() {
    constexpr std::array<std::string_view, 8> candidates = {
        "Segoe UI",
        "DejaVu Sans",
        "Noto Sans",
        "Liberation Sans",
        "Arial",
        "Helvetica",
        "Cantarell",
        "Ubuntu",
    };

    for (const std::string_view candidate : candidates) {
        if (auto resolved = SearchFontByName(candidate)) {
            return *resolved;
        }
    }

    return {};
}

const std::vector<AvailableTextFont>& TextMeshGenerator::GetAvailableFonts() {
    static const std::vector<AvailableTextFont> fonts = [] {
        std::vector<AvailableTextFont> result;
        result.reserve(AvailableFontRecords().size());
        for (const AvailableFontRecord& record : AvailableFontRecords()) {
            result.push_back(record.font);
        }
        return result;
    }();
    return fonts;
}

std::string TextMeshGenerator::DisplayNameForFontPath(const std::string& requested) {
    const fs::path requestedPath = PathFromUtf8(requested);
    std::string canonical;
    if (auto direct = CanonicalExistingPath(requestedPath)) {
        canonical = *direct;
    } else if (auto relative = FindRelativeToAncestors(requestedPath)) {
        canonical = *relative;
    }

    const std::string normalizedQuery = NormalizeFontToken(requested);
    for (const AvailableFontRecord& record : AvailableFontRecords()) {
        if ((!canonical.empty() && record.font.fontPath == canonical)
            || record.normalizedDisplayName == normalizedQuery
            || record.normalizedStem == normalizedQuery
            || record.normalizedFile == normalizedQuery) {
            return record.font.displayName;
        }
    }

    if (!requested.empty()) {
        if (!requestedPath.stem().empty()) return PathToUtf8(requestedPath.stem());
    }
    return {};
}

bool TextMeshGenerator::ResolveFontPath(const std::string& requested,
                                        std::string& resolvedPath,
                                        std::string* error) {
    auto fail = [&](const std::string& message) {
        if (error) *error = message;
        return false;
    };

    if (requested.empty()) {
        resolvedPath = SuggestedFontPath();
        if (resolvedPath.empty()) {
            return fail("No font specified and no default font could be found.");
        }
        return true;
    }

    const fs::path requestedPath = PathFromUtf8(requested);
    if (auto direct = CanonicalExistingPath(requestedPath)) {
        resolvedPath = *direct;
        return true;
    }

    if (auto relative = FindRelativeToAncestors(requestedPath)) {
        resolvedPath = *relative;
        return true;
    }

    if (auto byName = SearchFontByName(requested)) {
        resolvedPath = *byName;
        return true;
    }

    return fail("Unable to resolve font path or system font name: " + requested);
}

std::optional<TextMeshData> TextMeshGenerator::Build(const TextMeshRequest& request,
                                                     std::string* error) {
    if (request.text.empty()) {
        if (error) *error = "Text cannot be empty.";
        return std::nullopt;
    }
    if (request.size <= 0.0f) {
        if (error) *error = "Size must be greater than zero.";
        return std::nullopt;
    }
    if (request.depth <= 0.0f) {
        if (error) *error = "Depth must be greater than zero.";
        return std::nullopt;
    }
    if (request.depthDivisions < 1) {
        if (error) *error = "Depth divisions must be at least one.";
        return std::nullopt;
    }
    if (request.lineSpacing <= 0.0f) {
        if (error) *error = "Line spacing must be greater than zero.";
        return std::nullopt;
    }
    if (request.curveTolerance <= 0.0f) {
        if (error) *error = "Curve tolerance must be greater than zero.";
        return std::nullopt;
    }

    TextMeshData meshData;
    if (!ResolveFontPath(request.fontPath, meshData.resolvedFontPath, error)) {
        return std::nullopt;
    }

    std::ifstream input(PathFromUtf8(meshData.resolvedFontPath), std::ios::binary);
    if (!input) {
        if (error) *error = "Failed to open font file: " + meshData.resolvedFontPath;
        return std::nullopt;
    }

    std::vector<char> fontBytes((std::istreambuf_iterator<char>(input)),
                                std::istreambuf_iterator<char>());
    if (fontBytes.empty()) {
        if (error) *error = "Font file is empty: " + meshData.resolvedFontPath;
        return std::nullopt;
    }

    FT_Library ftLibrary = nullptr;
    if (FT_Init_FreeType(&ftLibrary) != 0) {
        if (error) *error = "Failed to initialize FreeType.";
        return std::nullopt;
    }

    auto freeTypeGuard = std::unique_ptr<std::remove_pointer_t<FT_Library>, decltype(&FT_Done_FreeType)>(
        ftLibrary, &FT_Done_FreeType);

    FT_Face face = nullptr;
    if (FT_New_Memory_Face(
            ftLibrary,
            reinterpret_cast<const FT_Byte*>(fontBytes.data()),
            static_cast<FT_Long>(fontBytes.size()),
            0,
            &face) != 0 || face == nullptr) {
        if (error) *error = "Failed to load font face: " + meshData.resolvedFontPath;
        return std::nullopt;
    }

    auto faceGuard = std::unique_ptr<std::remove_pointer_t<FT_Face>, decltype(&FT_Done_Face)>(
        face, &FT_Done_Face);

    hb_blob_t* blob = hb_blob_create(fontBytes.data(),
                                     static_cast<unsigned int>(fontBytes.size()),
                                     HB_MEMORY_MODE_READONLY,
                                     nullptr,
                                     nullptr);
    auto blobGuard = std::unique_ptr<std::remove_pointer_t<hb_blob_t>, decltype(&hb_blob_destroy)>(
        blob, &hb_blob_destroy);
    if (!blob || hb_blob_get_length(blob) == 0) {
        if (error) *error = "Failed to create HarfBuzz blob for font.";
        return std::nullopt;
    }

    hb_face_t* hbFace = hb_face_create(blob, 0);
    auto hbFaceGuard = std::unique_ptr<std::remove_pointer_t<hb_face_t>, decltype(&hb_face_destroy)>(
        hbFace, &hb_face_destroy);
    if (!hbFace || hb_face_get_empty() == hbFace) {
        if (error) *error = "Failed to create HarfBuzz face.";
        return std::nullopt;
    }

    hb_font_t* hbFont = hb_font_create(hbFace);
    auto hbFontGuard = std::unique_ptr<std::remove_pointer_t<hb_font_t>, decltype(&hb_font_destroy)>(
        hbFont, &hb_font_destroy);
    if (!hbFont || hb_font_get_empty() == hbFont) {
        if (error) *error = "Failed to create HarfBuzz font.";
        return std::nullopt;
    }

    hb_ot_font_set_funcs(hbFont);

    const unsigned int unitsPerEm = hb_face_get_upem(hbFace) != 0
        ? hb_face_get_upem(hbFace)
        : static_cast<unsigned int>(std::max<FT_UShort>(face->units_per_EM, 1000));
    hb_font_set_scale(hbFont, static_cast<int>(unitsPerEm), static_cast<int>(unitsPerEm));
    hb_font_set_ppem(hbFont, unitsPerEm, unitsPerEm);

    const double ascenderUnits = face->ascender != 0
        ? static_cast<double>(face->ascender)
        : static_cast<double>(unitsPerEm) * 0.8;
    const double descenderUnits = face->descender != 0
        ? static_cast<double>(face->descender)
        : -static_cast<double>(unitsPerEm) * 0.2;
    const double emHeightUnits = std::max(1.0, ascenderUnits - descenderUnits);
    const double fontSizeUnits = std::max(1.0, static_cast<double>(unitsPerEm));
    const double sceneScale = static_cast<double>(request.size) / fontSizeUnits;
    const double curveToleranceUnits = std::max(1e-4, static_cast<double>(request.curveTolerance) / sceneScale);
    const double trackingUnits = static_cast<double>(request.tracking) / sceneScale;
    const double lineAdvanceUnits = face->height > 0
        ? static_cast<double>(face->height) * static_cast<double>(request.lineSpacing)
        : emHeightUnits * static_cast<double>(request.lineSpacing);
    const double lineAdvanceScene = lineAdvanceUnits * sceneScale;

    std::unordered_map<uint32_t, std::vector<std::vector<DVec2>>> glyphCache;
    PathsD rawPaths;

    const std::vector<std::string> lines = SplitLines(request.text);
    for (size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
        const LineLayout line = ShapeLine(hbFont, lines[lineIndex], trackingUnits);

        double alignOffsetUnits = 0.0;
        switch (request.align) {
        case TextHorizontalAlign::Left: alignOffsetUnits = 0.0; break;
        case TextHorizontalAlign::Center: alignOffsetUnits = -line.width * 0.5; break;
        case TextHorizontalAlign::Right: alignOffsetUnits = -line.width; break;
        }

        const double baselineSceneY = -static_cast<double>(lineIndex) * lineAdvanceScene;
        for (const ShapedGlyph& placed : line.glyphs) {
            auto [it, inserted] = glyphCache.try_emplace(placed.glyphIndex);
            if (inserted) {
                if (!ExtractGlyphContours(face,
                                          placed.glyphIndex,
                                          curveToleranceUnits,
                                          it->second,
                                          error)) {
                    return std::nullopt;
                }
            }

            if (it->second.empty()) continue;

            const double glyphOffsetSceneX = (placed.x + alignOffsetUnits) * sceneScale;
            const double glyphOffsetSceneY = placed.y * sceneScale + baselineSceneY;

            for (const auto& contour : it->second) {
                PathD path;
                path.reserve(contour.size());
                for (const DVec2& point : contour) {
                    path.emplace_back(point.x * sceneScale + glyphOffsetSceneX,
                                      point.y * sceneScale + glyphOffsetSceneY);
                }
                rawPaths.push_back(std::move(path));
            }
        }
    }

    if (rawPaths.empty()) {
        if (error) *error = "Text produced no drawable glyph outlines.";
        return std::nullopt;
    }

    PolyTreeD solidTree;
    try {
        BooleanOp(ClipType::Union, FillRule::NonZero, rawPaths, PathsD{}, solidTree, kClipperPrecision);
    } catch (const std::exception& ex) {
        if (error) *error = std::string("Failed to normalize text outlines: ") + ex.what();
        return std::nullopt;
    }

    std::vector<BoundaryLoop> boundaryLoops;
    CollectBoundaryLoops(solidTree, boundaryLoops);
    if (boundaryLoops.empty()) {
        if (error) *error = "Text produced no valid solid contours after cleanup.";
        return std::nullopt;
    }

    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxY = std::numeric_limits<double>::lowest();
    for (const BoundaryLoop& loop : boundaryLoops) {
        for (const DVec2& point : loop.points) {
            minX = std::min(minX, point.x);
            minY = std::min(minY, point.y);
            maxX = std::max(maxX, point.x);
            maxY = std::max(maxY, point.y);
        }
    }
    const DVec2 centerShift{-(minX + maxX) * 0.5, -(minY + maxY) * 0.5};

    std::vector<CDT::V2d<double>> triangulationVerts;
    std::vector<CDT::Edge> triangulationEdges;
    std::vector<std::vector<std::size_t>> loopIndices;
    if (!BuildTriangulationInputs(boundaryLoops,
                                  triangulationVerts,
                                  triangulationEdges,
                                  loopIndices,
                                  error)) {
        return std::nullopt;
    }

    CDT::Triangulation<double> triangulation(CDT::VertexInsertionOrder::Auto);
    try {
        triangulation.insertVertices(triangulationVerts);
        triangulation.insertEdges(triangulationEdges);
        triangulation.eraseOuterTrianglesAndHoles();
    } catch (const std::exception& ex) {
        if (error) *error = std::string("Failed to triangulate text caps: ") + ex.what();
        return std::nullopt;
    }

    if (triangulation.triangles.empty()) {
        if (error) *error = "Text cap triangulation produced no triangles.";
        return std::nullopt;
    }

    const std::size_t uniqueVertexCount = triangulation.vertices.size();
    const int depthDivisions = std::min(request.depthDivisions, kMaxDepthDivisions);
    std::vector<std::vector<int>> depthLayerIndices(
        static_cast<size_t>(depthDivisions + 1),
        std::vector<int>(uniqueVertexCount, -1));
    meshData.verts.reserve(uniqueVertexCount *
                           static_cast<std::size_t>(depthDivisions + 1) *
                           3U);

    for (int layer = 0; layer <= depthDivisions; ++layer) {
        const float z = request.depth *
            (static_cast<float>(layer) / static_cast<float>(depthDivisions));
        std::vector<int>& layerIndices = depthLayerIndices[static_cast<size_t>(layer)];
        for (std::size_t i = 0; i < uniqueVertexCount; ++i) {
            const DVec2 point{
                triangulation.vertices[i].x + centerShift.x,
                triangulation.vertices[i].y + centerShift.y,
            };
            layerIndices[i] = static_cast<int>(meshData.verts.size() / 3);
            AppendVertex(meshData.verts, point, z, meshData.bounds);
        }
    }

    const std::vector<int>& frontIndices = depthLayerIndices.front();
    const std::vector<int>& backIndices = depthLayerIndices.back();
    meshData.faces.reserve(triangulation.triangles.size() * 2 +
                           triangulationEdges.size() *
                           static_cast<std::size_t>(depthDivisions));

    for (const CDT::Triangle& triangle : triangulation.triangles) {
        meshData.faces.push_back({
            frontIndices[triangle.vertices[2]],
            frontIndices[triangle.vertices[1]],
            frontIndices[triangle.vertices[0]],
        });
        meshData.faces.push_back({
            backIndices[triangle.vertices[0]],
            backIndices[triangle.vertices[1]],
            backIndices[triangle.vertices[2]],
        });
    }

    for (const auto& loop : loopIndices) {
        if (loop.size() < 3) continue;
        for (int layer = 0; layer < depthDivisions; ++layer) {
            const std::vector<int>& nearIndices =
                depthLayerIndices[static_cast<size_t>(layer)];
            const std::vector<int>& farIndices =
                depthLayerIndices[static_cast<size_t>(layer + 1)];
            for (size_t i = 0; i < loop.size(); ++i) {
                const std::size_t next = (i + 1) % loop.size();
                const int nearA = nearIndices[loop[i]];
                const int nearB = nearIndices[loop[next]];
                const int farA = farIndices[loop[i]];
                const int farB = farIndices[loop[next]];
                if (nearA < 0 || nearB < 0 || farA < 0 || farB < 0) continue;
                meshData.faces.push_back({nearA, nearB, farB, farA});
            }
        }
    }

    return meshData;
}

std::string ToString(TextHorizontalAlign align) {
    switch (align) {
    case TextHorizontalAlign::Left: return "left";
    case TextHorizontalAlign::Center: return "center";
    case TextHorizontalAlign::Right: return "right";
    }
    return "center";
}

bool ParseTextHorizontalAlign(const std::string& value, TextHorizontalAlign& align) {
    const std::string normalized = NormalizeFontToken(value);
    if (normalized == "left") {
        align = TextHorizontalAlign::Left;
        return true;
    }
    if (normalized == "center") {
        align = TextHorizontalAlign::Center;
        return true;
    }
    if (normalized == "right") {
        align = TextHorizontalAlign::Right;
        return true;
    }
    return false;
}

} // namespace clay_text_ext
