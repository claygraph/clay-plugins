#pragma once

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace clay::mesh_modeling {

struct ExtrudeFrontPlacementData {
    bool isEdge = false;
    std::vector<uint32_t> elementIds;
    std::vector<ClayVec3> frontPositions;
};

std::string StoreExtrudeFrontPlacement(ExtrudeFrontPlacementData data);
bool ResolveExtrudeFrontPlacement(const std::string& ref, ExtrudeFrontPlacementData& outData);

bool RegisterM1Tools(const clay::ext::HostContext& host, std::string& outError);
void UnregisterM1Tools();

} // namespace clay::mesh_modeling
