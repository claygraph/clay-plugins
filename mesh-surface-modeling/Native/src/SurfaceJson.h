#pragma once

#include "SurfaceTypes.h"

#include <optional>
#include <string>
#include <string_view>

namespace clay::surface_modeling {

struct DecodeError {
    std::string code;
    std::string path;
    std::string message;

    bool Empty() const noexcept { return code.empty() && message.empty(); }
};

template <typename T>
struct DecodeResult {
    std::optional<T> value;
    DecodeError error;

    bool Ok() const noexcept { return value.has_value(); }
};

bool DecodeCurveRailSource(const clay::ext::Json& value,
                           std::string_view path,
                           CurveRailSource& output,
                           DecodeError* error);
clay::ext::Json EncodeCurveRailSource(const CurveRailSource& source);

bool DecodeCurveRailValue(const clay::ext::Json& value,
                          std::string_view path,
                          CurveRailValue& output,
                          DecodeError* error);
clay::ext::Json EncodeCurveRailValue(const CurveRailValue& value);

bool DecodeSamplingPolicy(const clay::ext::Json& value,
                          std::string_view path,
                          CurveRailSamplingPolicy& output,
                          DecodeError* error);
clay::ext::Json EncodeSamplingPolicy(const CurveRailSamplingPolicy& policy);

DecodeResult<RevolveRequest> DecodeRevolveRequest(const clay::ext::Json& arguments);
clay::ext::Json EncodeRevolveRequest(const RevolveRequest& request);

DecodeResult<LoftRequest> DecodeLoftRequest(const clay::ext::Json& arguments);
clay::ext::Json EncodeLoftRequest(const LoftRequest& request);

DecodeResult<SweepRequest> DecodeSweepRequest(const clay::ext::Json& arguments);
clay::ext::Json EncodeSweepRequest(const SweepRequest& request);

DecodeResult<ExtrudeCurveRequest> DecodeExtrudeCurveRequest(const clay::ext::Json& arguments);
clay::ext::Json EncodeExtrudeCurveRequest(const ExtrudeCurveRequest& request);

DecodeResult<PatchRequest> DecodePatchRequest(const clay::ext::Json& arguments);
clay::ext::Json EncodePatchRequest(const PatchRequest& request);

std::string ComputeCurveRailValueHash(const CurveRailSnapshot& snapshot);
std::string ComputeCurveRailValueHash(const CurveRailValue& value);
std::string ComputeIndexedMeshValueHash(const IndexedMeshData& mesh);

CurveRailSnapshot BuildValueRailSnapshot(
    const CurveRailValue& value,
    CurveRailSourceKind sourceKind,
    std::string sourceId = {},
    std::string sourceRevision = {});

} // namespace clay::surface_modeling
