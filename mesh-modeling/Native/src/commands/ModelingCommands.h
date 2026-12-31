#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::mesh_modeling {

inline bool RegisterCommandSpec(const clay::ext::HostContext& host,
                                clay::ext::CommandRegistry& registry,
                                clay::ext::CommandSpec spec,
                                std::string& outError) {
    auto res = registry.Register(host, std::move(spec));
    if (!res) {
        outError = res.Message();
        return false;
    }
    return true;
}

bool RegisterExtrudeInsetThicknessCommands(const clay::ext::HostContext& host,
                                           clay::ext::CommandRegistry& registry,
                                           std::string& outError);

bool RegisterBevelBridgeFillPolyCommands(const clay::ext::HostContext& host,
                                         clay::ext::CommandRegistry& registry,
                                         std::string& outError);

bool RegisterCutDeleteDuplicateMergeCommands(const clay::ext::HostContext& host,
                                             clay::ext::CommandRegistry& registry,
                                             std::string& outError);

bool RegisterShapingSoftTransformCommands(const clay::ext::HostContext& host,
                                          clay::ext::CommandRegistry& registry,
                                          std::string& outError);

bool RegisterAlgorithmCleanNormalCommands(const clay::ext::HostContext& host,
                                          clay::ext::CommandRegistry& registry,
                                          std::string& outError);

bool RegisterAllModelingCommands(const clay::ext::HostContext& host,
                                 clay::ext::CommandRegistry& registry,
                                 std::string& outError);

} // namespace clay::mesh_modeling
