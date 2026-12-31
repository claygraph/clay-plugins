#pragma once

#include "RetopoHostContext.h"
#include "RetopoJson.h"
#include "RetopoMeshIndex.h"
#include "meshing/RetopoMeshing.h"

#include <string>
#include <vector>

namespace clay::retopo {

Json MakeRetopoBakeMeshArgs(const RetopoMeshBuildResult& mesh,
                            const std::string& name);

// USD face subsets are durable ownership; other topology commands remap them.
std::string RetopoBakeSubsetName(const std::string& definitionId);

std::vector<FaceId> ReadRetopoBakedFaces(const clay::ext::Scene& scene,
                                         ClayCommandContext* ctx,
                                         const std::string& meshPrimPath,
                                         const clay::ext::MeshIndexedSnapshot& snapshot,
                                         const std::string& definitionId);

std::vector<FaceId> ReadRetopoBakedFaces(const RetopoMeshIndex& mesh,
                                         const std::string& definitionId,
                                         ClayCommandContext* ctx = nullptr);

bool RegisterRetopoMeshingCommands(const clay::ext::HostContext& host,
                                   clay::ext::CommandRegistry& registry,
                                   std::string& error);

} // namespace clay::retopo
