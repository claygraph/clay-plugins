#pragma once

#include "TransferMath.h"

#include <clay_ext/clay_ext.hpp>

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::transfer {

using clay::ext::Json;

inline std::string JsonTypeName(const Json& value) {
    switch (value.GetType()) {
        case Json::Type::Null:   return "null";
        case Json::Type::Bool:   return "boolean";
        case Json::Type::Int:
        case Json::Type::Double: return "number";
        case Json::Type::String: return "string";
        case Json::Type::Array:  return "array";
        case Json::Type::Object: return "object";
    }
    return "unknown";
}

inline std::string StructuredErrorJson(std::string_view code,
                                       std::string_view path,
                                       std::string_view message) {
    return Json::Object({
        {"code", std::string(code)},
        {"path", std::string(path)},
        {"message", std::string(message)},
    }).Dump();
}

inline bool DecodeCanonicalUint64String(const Json& value,
                                        uint64_t& outValue,
                                        std::string* outError = nullptr) {
    if (!value.IsString()) {
        if (outError) *outError = "Expected canonical unsigned integer string.";
        return false;
    }
    const std::string s = value.AsString();
    if (s.empty()) {
        if (outError) *outError = "Expected canonical unsigned integer string.";
        return false;
    }
    if (s.size() > 1u && s[0] == '0') {
        if (outError) *outError = "Canonical uint64 string cannot have leading zeros.";
        return false;
    }
    for (char c : s) {
        if (c < '0' || c > '9') {
            if (outError) *outError = "Canonical uint64 string must contain only ASCII digits.";
            return false;
        }
    }
    uint64_t parsed = 0u;
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), parsed);
    if (ec != std::errc{} || ptr != s.data() + s.size()) {
        if (outError) *outError = "Uint64 value out of range.";
        return false;
    }
    outValue = parsed;
    return true;
}

inline Json EncodeCanonicalUint64String(uint64_t value) {
    return Json(std::to_string(value));
}

inline bool DecodeStrictInt(const Json& value, int& outValue) {
    if (!value.IsNumber()) return false;
    if (value.IsInt()) {
        const int64_t v = value.AsInt();
        if (v < static_cast<int64_t>(std::numeric_limits<int>::min()) ||
            v > static_cast<int64_t>(std::numeric_limits<int>::max())) {
            return false;
        }
        outValue = static_cast<int>(v);
        return true;
    }
    const double d = value.AsDouble();
    if (!std::isfinite(d) || std::floor(d) != d ||
        d < static_cast<double>(std::numeric_limits<int>::min()) ||
        d > static_cast<double>(std::numeric_limits<int>::max())) {
        return false;
    }
    outValue = static_cast<int>(d);
    return true;
}

inline bool DecodeStrictUint64(const Json& value, uint64_t& outValue) {
    if (value.IsString())
        return DecodeCanonicalUint64String(value, outValue);
    if (!value.IsNumber()) return false;
    if (value.IsInt()) {
        const int64_t v = value.AsInt();
        if (v < 0 || v > clay::ext::schema::kJsonSafeIntMax) return false;
        outValue = static_cast<uint64_t>(v);
        return true;
    }
    const double d = value.AsDouble();
    if (!std::isfinite(d) || d < 0.0 || std::floor(d) != d ||
        d > static_cast<double>(clay::ext::schema::kJsonSafeIntMax)) {
        return false;
    }
    outValue = static_cast<uint64_t>(d);
    return true;
}

inline bool DecodeFiniteDouble(const Json& value, double& outValue) {
    if (!value.IsNumber()) return false;
    const double d = value.AsDouble();
    if (!std::isfinite(d)) return false;
    outValue = d;
    return true;
}

inline bool DecodeFiniteFloat(const Json& value, float& outValue) {
    double d = 0.0;
    if (!DecodeFiniteDouble(value, d)) return false;
    const float f = static_cast<float>(d);
    if (!std::isfinite(f)) return false;
    outValue = f;
    return true;
}

inline bool DecodeVec3(const Json& value, Vec3& outValue) {
    if (!value.IsArray()) return false;
    const auto& arr = value.AsArray();
    if (arr.size() != 3u) return false;
    return DecodeFiniteFloat(arr[0], outValue.x) &&
           DecodeFiniteFloat(arr[1], outValue.y) &&
           DecodeFiniteFloat(arr[2], outValue.z);
}

inline Json EncodeVec3(Vec3 value) {
    return Json::FromVec3(value);
}

inline bool IsAbsolutePrimPath(std::string_view path) {
    if (path.size() < 2u || path.front() != '/' || path.back() == '/')
        return false;
    size_t i = 1u;
    while (i < path.size()) {
        const size_t slash = path.find('/', i);
        const std::string_view seg = (slash == std::string_view::npos)
            ? path.substr(i)
            : path.substr(i, slash - i);
        if (seg.empty()) return false;
        const unsigned char first = static_cast<unsigned char>(seg.front());
        if (!(std::isalpha(first) || first == '_')) return false;
        for (unsigned char ch : seg) {
            if (!(std::isalnum(ch) || ch == '_')) return false;
        }
        if (slash == std::string_view::npos) break;
        i = slash + 1u;
    }
    return true;
}

inline std::string PrimPathParent(std::string_view path) {
    if (path.size() < 2u || path.front() != '/')
        return {};
    const size_t pos = path.rfind('/');
    if (pos == std::string_view::npos || pos == 0u)
        return "/";
    return std::string(path.substr(0u, pos));
}

inline std::string PrimPathName(std::string_view path) {
    const size_t pos = path.rfind('/');
    if (pos == std::string_view::npos)
        return std::string(path);
    return std::string(path.substr(pos + 1u));
}

namespace schema {

inline Json Boolean(std::string_view desc = {}) {
    return clay::ext::schema::Bool(desc);
}

inline Json Integer(std::string_view desc = {},
                    std::optional<int64_t> minVal = std::nullopt,
                    std::optional<int64_t> maxVal = std::nullopt) {
    return clay::ext::schema::Int(
        minVal.value_or(clay::ext::schema::kJsonSafeIntMin),
        maxVal.value_or(clay::ext::schema::kJsonSafeIntMax),
        desc);
}

inline Json Number(std::string_view desc = {},
                   std::optional<double> minVal = std::nullopt,
                   std::optional<double> maxVal = std::nullopt) {
    return clay::ext::schema::Number(minVal, maxVal, desc);
}

inline Json String(std::string_view desc = {},
                   std::optional<int64_t> minLen = std::nullopt,
                   std::optional<int64_t> maxLen = std::nullopt) {
    return clay::ext::schema::String(desc, minLen.value_or(-1), maxLen.value_or(-1));
}

inline Json ConstString(std::string value, std::string_view desc = {}) {
    Json s = clay::ext::schema::String(desc);
    s.Set("const", std::move(value));
    return s;
}

inline Json Enum(std::initializer_list<std::string> values, std::string_view desc = {}) {
    return clay::ext::schema::Enum(values, desc);
}

inline Json PrimObjectId(std::string_view desc = {}) {
    return clay::ext::schema::String(desc, 1, 1024);
}

inline Json CanonicalUint64String(std::string_view desc = {}) {
    return clay::ext::schema::String(desc, 1, 20);
}

inline Json Vec3(std::string_view desc = {}) {
    return clay::ext::schema::Vec3(desc);
}

inline Json Array(Json items,
                  std::string_view desc = {},
                  std::optional<int64_t> minItems = std::nullopt,
                  std::optional<int64_t> maxItems = std::nullopt) {
    return clay::ext::schema::Array(
        std::move(items), desc, minItems.value_or(-1), maxItems.value_or(-1));
}

inline Json Object(std::map<std::string, Json> properties,
                   std::vector<std::string> required = {},
                   std::string_view desc = {},
                   bool additionalProperties = false) {
    Json::ObjectType props;
    for (auto& [k, v] : properties) {
        props.insert_or_assign(k, std::move(v));
    }
    Json obj = Json::Object({
        {"type", "object"},
        {"properties", Json(std::move(props))},
        {"additionalProperties", additionalProperties},
    });
    if (!required.empty()) {
        Json reqArr = Json::Array();
        for (auto& r : required) reqArr.Push(std::move(r));
        obj.Set("required", std::move(reqArr));
    }
    if (!desc.empty()) {
        obj.Set("description", std::string(desc));
    }
    return obj;
}

inline Json OneOf(std::vector<Json> options, std::string_view desc = {}) {
    Json arr = Json::Array();
    for (auto& o : options) arr.Push(std::move(o));
    Json obj = Json::Object({{"oneOf", std::move(arr)}});
    if (!desc.empty()) obj.Set("description", std::string(desc));
    return obj;
}

} // namespace schema

} // namespace clay::transfer
