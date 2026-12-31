#pragma once

#include "SurfaceTypes.h"

#include <clay_ext/clay_ext.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace clay::surface_modeling {

struct RevolveAxisResolutionResult {
    bool success = false;
    ResolvedRevolveAxis axis;
    std::vector<SurfaceDiagnostic> diagnostics;
};

std::string LeafNameFromPath(std::string_view primPath);

bool ReadCurveObjectSnapshot(const clay::ext::HostContext& host,
                             ClayCommandContext* ctx,
                             const std::string& curveId,
                             const std::optional<std::string>& expectedRevision,
                             std::string_view path,
                             CurveRailSnapshot& outSnapshot,
                             std::string& outSourceName,
                             SurfaceDiagnostic& outError);

RevolveAxisResolutionResult ResolveRevolveAxis(
    const RevolveAxisSpecification& specification,
    const CurveRailSnapshot& profile);

SurfaceGenerationResult GenerateRevolve(const clay::ext::HostContext& host,
                                        ClayCommandContext* ctx,
                                        const RevolveRequest& request,
                                        const CurveRailSnapshot& profile);

SurfaceGenerationResult GenerateLoft(const clay::ext::HostContext& host,
                                     ClayCommandContext* ctx,
                                     const LoftRequest& request,
                                     const std::vector<CurveRailSnapshot>& sections);

SurfaceGenerationResult GenerateSweep(const clay::ext::HostContext& host,
                                      ClayCommandContext* ctx,
                                      const SweepRequest& request,
                                      const CurveRailSnapshot& path,
                                      const std::optional<CurveRailSnapshot>& profile);

SurfaceGenerationResult GenerateExtrudeCurve(const clay::ext::HostContext& host,
                                             ClayCommandContext* ctx,
                                             const ExtrudeCurveRequest& request,
                                             const CurveRailSnapshot& profile);

clay::ext::CommandOutcome ExecuteSurfaceCommand(const clay::ext::HostContext& host,
                                                ClayCommandContext* ctx,
                                                const char* operation,
                                                std::string_view requestJson);

} // namespace clay::surface_modeling
