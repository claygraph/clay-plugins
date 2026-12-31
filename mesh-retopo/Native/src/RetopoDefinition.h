#pragma once

#include "RetopoHostContext.h"
#include "RetopoJson.h"
#include "tool/RetopoGuideModel.h"
#include "tool/RetopoSymmetry.h"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace clay::retopo {

// World-space authoring data. Runtime mesh component IDs and preview buffers
// are deliberately excluded; boundary bindings are resolved when opening.
struct RetopoDefinition {
    std::string              outputMeshId;
    bool                     editMesh = false;
    std::vector<std::string> referenceMeshIds;
    Snapshot                 guides;
    RetopoSettings           settings;
    RetopoMeshSettings       meshSettings;
    RetopoSymmetrySettings   symmetry;
};

struct RetopoDefinitionCommandArguments {
    std::string                     definitionId;
    RetopoDefinition                definition;
    std::optional<RetopoDefinition> expectedDefinition;
};

bool IsValidAbsoluteUsdPrimPath(std::string_view path) noexcept;
std::string UsdParentPath(std::string_view path);
std::string UsdPrimName(std::string_view path);

Json             RetopoDefinitionSchema();
Json             RetopoDefinitionValue(const RetopoDefinition& definition);
RetopoDefinition DecodeRetopoDefinition(const Json& value);
void             ValidateRetopoDefinition(const RetopoDefinition& definition);
bool             RetopoDefinitionsExactlyEqual(const RetopoDefinition& a,
                                               const RetopoDefinition& b);

void WriteRetopoDefinition(const clay::ext::Scene& scene,
                           ClayCommandContext* ctx,
                           const std::string& primPath,
                           const RetopoDefinition& definition);
RetopoDefinition ReadRetopoDefinition(const clay::ext::Scene& scene,
                                      ClayCommandContext* ctx,
                                      const std::string& primPath);

} // namespace clay::retopo
