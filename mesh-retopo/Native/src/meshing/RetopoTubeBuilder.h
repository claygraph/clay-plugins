#pragma once
#include "tool/RetopoTypes.h"
#include <functional>
#include <utility>

namespace clay::retopo {

using RetopoSurfacePathBuilder     = std::function<bool(std::span<const std::pair<SurfacePoint, SurfacePoint>>,
                                                        std::vector<std::vector<SurfacePoint>>&, std::string&)>;
using RetopoSurfaceNetworkEmbedder = std::function<bool(Snapshot&, std::string&)>;
using RetopoAnnulusBandFinder      = std::function<bool(const Snapshot&, std::vector<std::pair<int, int>>&, std::string&)>;
using RetopoBranchBridgeFinder     = std::function<bool(const Snapshot&, std::vector<RetopoBranchBridge>&, std::string&)>;

struct RetopoTubeBand {
    int  loopA                                   = 0;
    int  loopB                                   = 0;
    bool operator==(const RetopoTubeBand&) const = default;
};

enum class RetopoTubeGuideMode { AuthoredOnly, AutoLoft, Generate };

// Detect connected loop pairs without tracing paths or modifying the guides.
std::vector<RetopoTubeBand> FindRetopoTubeBands(const Snapshot& source);

// Normalize the ordinary directed curve network.
Snapshot BuildRetopoGuideNetworkSnapshot(const Snapshot& source, const RetopoSurfacePathBuilder& buildPaths,
                                         std::string& error, const RetopoSurfaceNetworkEmbedder& embed = {},
                                         RetopoTubeGuideMode              mode              = RetopoTubeGuideMode::AuthoredOnly,
                                         std::span<const RetopoTubeBand>  bands             = {},
                                         const RetopoAnnulusBandFinder&   findAnnulusBands  = {},
                                         const RetopoBranchBridgeFinder&  findBranchBridges = {});
} // namespace clay::retopo
