#pragma once

#include "SculptMath.h"
#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <span>
#include <string>

namespace clay::sculpting {

std::string ResolveActiveMeshPath(const clay::ext::HostContext& hostCtx);

bool EnsureMeshEditable(const clay::ext::HostContext& hostCtx,
                        const clay::ext::ToolHost& toolHost,
                        const std::string& primPath);

bool TryGetMeshWorldTransform(const clay::ext::HostContext& hostCtx,
                              const std::string& primPath,
                              Mat4& outWorld);

bool ApplyInteractivePositions(const clay::ext::HostContext& hostCtx,
                               const std::string& primPath,
                               const char* editName,
                               std::span<const uint32_t> stableVertexIds,
                               std::span<const Vec3> localPositions);

bool RestorePositionsFinal(const clay::ext::HostContext& hostCtx,
                           const std::string& primPath,
                           const char* editName,
                           std::span<const uint32_t> stableVertexIds,
                           std::span<const Vec3> localPositions);

bool CommitStrokePositions(const clay::ext::HostContext& hostCtx,
                           const clay::ext::ToolHost& toolHost,
                           const std::string& primPath,
                           const std::string& strokeName,
                           std::span<const uint32_t> stableVertexIds,
                           std::span<const Vec3> beforePositions,
                           std::span<const Vec3> afterPositions);

} // namespace clay::sculpting
