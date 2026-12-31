#pragma once

#include "m1/M1Common.h"

#include <string>

namespace clay::mesh_modeling::m1 {

bool RegisterExtrudeToolAndShiftDrag(const clay::ext::HostContext& host,
                                     clay::ext::ToolsRegistry& registry,
                                     std::string& outError);

bool RegisterBridgeTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& registry,
                        std::string& outError);

bool RegisterCircularizeTool(const clay::ext::HostContext& host,
                             clay::ext::ToolsRegistry& registry,
                             std::string& outError);

bool RegisterRedistributeTool(const clay::ext::HostContext& host,
                              clay::ext::ToolsRegistry& registry,
                              std::string& outError);

bool RegisterStraightenTool(const clay::ext::HostContext& host,
                            clay::ext::ToolsRegistry& registry,
                            std::string& outError);

bool RegisterRelaxTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& registry,
                       std::string& outError);

bool RegisterBevelTool(const clay::ext::HostContext& host,
                       clay::ext::ToolsRegistry& registry,
                       std::string& outError);

bool RegisterMirrorTool(const clay::ext::HostContext& host,
                        clay::ext::ToolsRegistry& registry,
                        std::string& outError);

} // namespace clay::mesh_modeling::m1
