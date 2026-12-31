#pragma once

#include <clay_ext/clay_ext.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace clay::retopo {

using clay::ext::Json;

inline bool ParseJson(std::string_view text, Json& out, std::string* error = nullptr) {
    return Json::Parse(text, out, error);
}

inline std::string StringifyJson(const Json& value, bool pretty = false) {
    return value.Dump(pretty ? 2 : -1);
}

inline std::string MakeStructuredErrorJson(const std::string& code,
                                           const std::string& path,
                                           const std::string& message) {
    return Json::Object({
               {"code", Json(code)},
               {"path", Json(path)},
               {"message", Json(message)},
           })
        .Dump();
}

inline bool DecodeFiniteFloat(const Json& v, float& out) noexcept {
    if (!v.IsNumber() || !std::isfinite(v.AsDouble()))
        return false;
    out = static_cast<float>(v.AsDouble());
    return std::isfinite(out);
}

inline bool DecodeIntValue(const Json& v, int& out) noexcept {
    if (!v.IsNumber())
        return false;
    const double d = v.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < static_cast<double>(std::numeric_limits<int>::min()) ||
        d > static_cast<double>(std::numeric_limits<int>::max())) {
        return false;
    }
    out = static_cast<int>(d);
    return true;
}

inline bool DecodeUInt32Value(const Json& v, uint32_t& out) noexcept {
    if (!v.IsNumber())
        return false;
    const double d = v.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < 0.0 || d > static_cast<double>(std::numeric_limits<uint32_t>::max())) {
        return false;
    }
    out = static_cast<uint32_t>(d);
    return true;
}

} // namespace clay::retopo
