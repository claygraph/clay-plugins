#include "TransferSolver.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>

namespace clay::transfer {
namespace {

struct SimilarityTransform {
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();
    Vec3 translation{};
    float scale = 1.0f;
};

struct LandmarkSolvePair {
    uint64_t id = 0u;
    Vec3 moving{};
    Vec3 fixed{};
    float weight = 1.0f;
};

Eigen::Vector3f ToEigen(Vec3 value) {
    return {value.x, value.y, value.z};
}

Vec3 FromEigen(const Eigen::Vector3f& value) {
    return {value.x(), value.y(), value.z()};
}

Vec3 Apply(const SimilarityTransform& transform, Vec3 point) {
    return FromEigen(transform.rotation * ToEigen(point) * transform.scale) +
           transform.translation;
}

size_t TriangleCount(const FlatIndexLists& faces) {
    size_t count = 0u;
    for (int faceSize : faces.counts) {
        if (faceSize >= 3) count += static_cast<size_t>(faceSize - 2);
    }
    return count;
}

std::vector<Vec3> SolvePositions(const TransferMeshSnapshot& snapshot,
                                 TransferSolveSpace space) {
    std::vector<Vec3> positions;
    positions.reserve(snapshot.VertexCount());
    const Mat4 localToSolve = MeshLocalToSolve(snapshot, space);
    for (size_t vertex = 0; vertex < snapshot.VertexCount(); ++vertex) {
        const size_t offset = vertex * 3u;
        positions.push_back(localToSolve.TransformPoint({
            snapshot.mesh->vertices[offset],
            snapshot.mesh->vertices[offset + 1u],
            snapshot.mesh->vertices[offset + 2u]}));
    }
    return positions;
}

float BoundsDiagonal(std::span<const Vec3> points) {
    if (points.empty()) return 0.0f;
    Vec3 minimum = points.front();
    Vec3 maximum = points.front();
    for (Vec3 point : points) {
        minimum = clay::ext::Min(minimum, point);
        maximum = clay::ext::Max(maximum, point);
    }
    return (maximum - minimum).Length();
}

bool Cancelled(const TransferSolveRequest& request,
               TransferWorkloadStats& workload) {
    ++workload.cancellationChecks;
    return request.isCancelled && request.isCancelled();
}

void Report(const TransferSolveRequest& request,
            float progress,
            const char* message) {
    if (request.reportProgress) request.reportProgress(progress, message);
}

std::vector<LandmarkSolvePair> BuildSolveLandmarks(
    const TransferSolveRequest& request,
    std::string& error) {
    std::vector<LandmarkSolvePair> pairs;
    pairs.reserve(request.landmarks.size());
    const Mat4 targetToSolve = MeshLocalToSolve(request.target, request.options.solveSpace);
    const Mat4 sourceToSolve = MeshLocalToSolve(request.source, request.options.solveSpace);
    for (const TransferLandmarkPair& pair : request.landmarks) {
        if (!pair.source.IsValid() || !pair.target.IsValid() ||
            pair.source.meshId != request.source.meshId ||
            pair.target.meshId != request.target.meshId ||
            pair.weight <= 0.0f || !std::isfinite(pair.weight)) {
            error = "Transfer solve contains an invalid landmark pair.";
            return {};
        }
        pairs.push_back({
            pair.id,
            targetToSolve.TransformPoint(pair.target.localPosition),
            sourceToSolve.TransformPoint(pair.source.localPosition),
            pair.weight
        });
    }
    std::sort(pairs.begin(), pairs.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.id < rhs.id;
    });
    return pairs;
}

SimilarityTransform FitKabsch(
    std::span<const LandmarkSolvePair> pairs,
    std::span<const float> robustWeights,
    bool allowScale) {
    SimilarityTransform transform;
    float weightSum = 0.0f;
    Eigen::Vector3f movingCenter = Eigen::Vector3f::Zero();
    Eigen::Vector3f fixedCenter = Eigen::Vector3f::Zero();
    for (size_t index = 0; index < pairs.size(); ++index) {
        const float weight = pairs[index].weight * robustWeights[index];
        weightSum += weight;
        movingCenter += ToEigen(pairs[index].moving) * weight;
        fixedCenter += ToEigen(pairs[index].fixed) * weight;
    }
    if (weightSum <= 1.0e-8f) return transform;
    movingCenter /= weightSum;
    fixedCenter /= weightSum;

    Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
    float movingVariance = 0.0f;
    for (size_t index = 0; index < pairs.size(); ++index) {
        const float weight = pairs[index].weight * robustWeights[index];
        const Eigen::Vector3f moving = ToEigen(pairs[index].moving) - movingCenter;
        const Eigen::Vector3f fixed = ToEigen(pairs[index].fixed) - fixedCenter;
        covariance += weight * moving * fixed.transpose();
        movingVariance += weight * moving.squaredNorm();
    }
    const Eigen::JacobiSVD<Eigen::Matrix3f> svd(
        covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3f correction = Eigen::Matrix3f::Identity();
    if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0f)
        correction(2, 2) = -1.0f;
    transform.rotation = svd.matrixV() * correction * svd.matrixU().transpose();
    if (allowScale && movingVariance > 1.0e-10f) {
        float numerator = 0.0f;
        for (size_t index = 0; index < pairs.size(); ++index) {
            const float weight = pairs[index].weight * robustWeights[index];
            const Eigen::Vector3f moving = ToEigen(pairs[index].moving) - movingCenter;
            const Eigen::Vector3f fixed = ToEigen(pairs[index].fixed) - fixedCenter;
            numerator += weight * fixed.dot(transform.rotation * moving);
        }
        transform.scale = std::clamp(numerator / movingVariance, 0.01f, 100.0f);
    }
    transform.translation = FromEigen(
        fixedCenter - transform.rotation * movingCenter * transform.scale);
    return transform;
}

SimilarityTransform FitLandmarks(std::span<const LandmarkSolvePair> pairs,
                                 bool allowScale) {
    SimilarityTransform transform;
    if (pairs.empty()) return transform;
    if (pairs.size() == 1u) {
        transform.translation = pairs.front().fixed - pairs.front().moving;
        return transform;
    }
    if (pairs.size() == 2u) {
        const Vec3 movingDirection = pairs[1].moving - pairs[0].moving;
        const Vec3 fixedDirection = pairs[1].fixed - pairs[0].fixed;
        const Quat rotation = FromToRotation(movingDirection, fixedDirection);
        const Mat4 rotationMatrix = Mat4::Rotation(rotation);
        transform.rotation <<
            rotationMatrix.m[0], rotationMatrix.m[4], rotationMatrix.m[8],
            rotationMatrix.m[1], rotationMatrix.m[5], rotationMatrix.m[9],
            rotationMatrix.m[2], rotationMatrix.m[6], rotationMatrix.m[10];
        if (allowScale && movingDirection.Length() > 1.0e-8f)
            transform.scale = fixedDirection.Length() / movingDirection.Length();
        const Vec3 movingCenter = (pairs[0].moving + pairs[1].moving) * 0.5f;
        const Vec3 fixedCenter = (pairs[0].fixed + pairs[1].fixed) * 0.5f;
        transform.translation = fixedCenter - FromEigen(
            transform.rotation * ToEigen(movingCenter) * transform.scale);
        return transform;
    }

    std::vector<float> robustWeights(pairs.size(), 1.0f);
    for (int iteration = 0; iteration < 4; ++iteration) {
        transform = FitKabsch(pairs, robustWeights, allowScale);
        std::vector<float> residuals;
        residuals.reserve(pairs.size());
        for (const LandmarkSolvePair& pair : pairs)
            residuals.push_back(clay::ext::Distance(Apply(transform, pair.moving), pair.fixed));
        std::vector<float> sorted = residuals;
        std::sort(sorted.begin(), sorted.end());
        const float median = sorted[sorted.size() / 2u];
        const float huber = std::max(1.0e-6f, median * 2.5f);
        for (size_t index = 0; index < residuals.size(); ++index) {
            robustWeights[index] = residuals[index] <= huber
                ? 1.0f
                : huber / residuals[index];
        }
    }
    return transform;
}

std::array<uint32_t, 4> NearestNodes(
    Vec3 point,
    std::span<const EmbeddedDeformationNode> nodes,
    size_t requestedCount,
    std::array<float, 4>& outWeights) {
    std::array<uint32_t, 4> indices{};
    std::array<float, 4> distances;
    distances.fill(std::numeric_limits<float>::infinity());
    const size_t count = std::min<size_t>({4u, requestedCount, nodes.size()});
    for (size_t node = 0; node < nodes.size(); ++node) {
        const float distance = clay::ext::DistanceSq(point, nodes[node].restSolvePosition);
        for (size_t slot = 0; slot < count; ++slot) {
            if (distance >= distances[slot]) continue;
            for (size_t shift = count - 1u; shift > slot; --shift) {
                distances[shift] = distances[shift - 1u];
                indices[shift] = indices[shift - 1u];
            }
            distances[slot] = distance;
            indices[slot] = static_cast<uint32_t>(node);
            break;
        }
    }
    float weightSum = 0.0f;
    outWeights.fill(0.0f);
    for (size_t slot = 0; slot < count; ++slot) {
        outWeights[slot] = 1.0f / std::max(1.0e-8f, distances[slot]);
        weightSum += outWeights[slot];
    }
    if (weightSum > 0.0f) {
        for (size_t slot = 0; slot < count; ++slot)
            outWeights[slot] /= weightSum;
    }
    return indices;
}

EmbeddedDeformationGraph BuildGraph(
    std::span<const Vec3> rigidPositions,
    const TransferSolverOptions& options,
    TransferWorkloadStats& workload) {
    EmbeddedDeformationGraph graph;
    if (rigidPositions.empty()) return graph;
    const size_t desired = std::min(
        options.maximumGraphNodes,
        std::max<size_t>(1u, static_cast<size_t>(
            std::ceil(std::sqrt(static_cast<double>(rigidPositions.size()))))));
    std::vector<float> nearestDistance(rigidPositions.size(),
                                       std::numeric_limits<float>::infinity());
    std::vector<size_t> selected;
    selected.reserve(desired);
    selected.push_back(0u);
    for (size_t sample = 1; sample < desired; ++sample) {
        const Vec3 last = rigidPositions[selected.back()];
        size_t farthest = 0u;
        float farthestDistance = -1.0f;
        for (size_t vertex = 0; vertex < rigidPositions.size(); ++vertex) {
            nearestDistance[vertex] = std::min(
                nearestDistance[vertex], clay::ext::DistanceSq(rigidPositions[vertex], last));
            if (nearestDistance[vertex] > farthestDistance) {
                farthestDistance = nearestDistance[vertex];
                farthest = vertex;
            }
        }
        if (farthestDistance <= 1.0e-12f) break;
        selected.push_back(farthest);
    }
    graph.nodes.reserve(selected.size());
    for (size_t vertex : selected)
        graph.nodes.push_back({vertex, rigidPositions[vertex]});

    const size_t neighborCount = std::min(
        options.graphNeighborCount,
        graph.nodes.size() > 0u ? graph.nodes.size() - 1u : 0u);
    for (size_t node = 0; node < graph.nodes.size(); ++node) {
        std::vector<std::pair<float, uint32_t>> neighbors;
        neighbors.reserve(graph.nodes.size());
        for (size_t other = 0; other < graph.nodes.size(); ++other) {
            if (node == other) continue;
            neighbors.emplace_back(
                clay::ext::DistanceSq(
                    graph.nodes[node].restSolvePosition,
                    graph.nodes[other].restSolvePosition),
                static_cast<uint32_t>(other));
        }
        std::sort(neighbors.begin(), neighbors.end(), [](const auto& lhs, const auto& rhs) {
            return lhs.first != rhs.first ? lhs.first < rhs.first
                                          : lhs.second < rhs.second;
        });
        for (size_t index = 0; index < neighborCount; ++index)
            graph.nodes[node].neighbors.push_back(neighbors[index].second);
        workload.graphEdges += neighborCount;
    }

    graph.vertexNodes.resize(rigidPositions.size());
    graph.vertexWeights.resize(rigidPositions.size());
    for (size_t vertex = 0; vertex < rigidPositions.size(); ++vertex) {
        graph.vertexNodes[vertex] = NearestNodes(
            rigidPositions[vertex], graph.nodes,
            options.vertexInfluenceCount, graph.vertexWeights[vertex]);
    }
    workload.graphNodes = graph.nodes.size();
    return graph;
}

Vec3 DeformPoint(Vec3 point,
                 const std::array<uint32_t, 4>& nodeIndices,
                 const std::array<float, 4>& weights,
                 std::span<const EmbeddedDeformationNode> nodes) {
    Vec3 result{};
    for (size_t slot = 0; slot < 4u; ++slot) {
        if (weights[slot] <= 0.0f || nodeIndices[slot] >= nodes.size()) continue;
        const EmbeddedDeformationNode& node = nodes[nodeIndices[slot]];
        result += (node.restSolvePosition +
                   Rotate(node.rotation, point - node.restSolvePosition) +
                   node.translation) * weights[slot];
    }
    return result;
}

void UpdateNodeRotations(EmbeddedDeformationGraph& graph) {
    for (size_t nodeIndex = 0; nodeIndex < graph.nodes.size(); ++nodeIndex) {
        EmbeddedDeformationNode& node = graph.nodes[nodeIndex];
        if (node.neighbors.size() < 2u) {
            node.rotation = Quat::Identity();
            continue;
        }
        Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
        for (uint32_t neighborIndex : node.neighbors) {
            const EmbeddedDeformationNode& neighbor = graph.nodes[neighborIndex];
            const Vec3 rest = neighbor.restSolvePosition - node.restSolvePosition;
            const Vec3 deformed =
                (neighbor.restSolvePosition + neighbor.translation) -
                (node.restSolvePosition + node.translation);
            covariance += ToEigen(rest) * ToEigen(deformed).transpose();
        }
        const Eigen::JacobiSVD<Eigen::Matrix3f> svd(
            covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3f correction = Eigen::Matrix3f::Identity();
        if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0f)
            correction(2, 2) = -1.0f;
        const Eigen::Matrix3f rotation =
            svd.matrixV() * correction * svd.matrixU().transpose();
        Mat4 matrix = Mat4::Identity();
        matrix.m[0] = rotation(0, 0); matrix.m[4] = rotation(0, 1); matrix.m[8] = rotation(0, 2);
        matrix.m[1] = rotation(1, 0); matrix.m[5] = rotation(1, 1); matrix.m[9] = rotation(1, 2);
        matrix.m[2] = rotation(2, 0); matrix.m[6] = rotation(2, 1); matrix.m[10] = rotation(2, 2);
        node.rotation = Quat::FromMat4(matrix).Normalized();
    }
}

std::vector<Vec3> EvaluateGraph(std::span<const Vec3> rigidPositions,
                                const EmbeddedDeformationGraph& graph) {
    std::vector<Vec3> solved;
    solved.reserve(rigidPositions.size());
    for (size_t vertex = 0; vertex < rigidPositions.size(); ++vertex) {
        solved.push_back(DeformPoint(
            rigidPositions[vertex], graph.vertexNodes[vertex],
            graph.vertexWeights[vertex], graph.nodes));
    }
    return solved;
}

std::pair<std::array<uint32_t, 4>, std::array<float, 4>>
LandmarkInfluences(Vec3 rigidPosition,
                   const EmbeddedDeformationGraph& graph,
                   const TransferSolverOptions& options) {
    std::array<float, 4> weights{};
    const auto nodes = NearestNodes(
        rigidPosition, graph.nodes, options.vertexInfluenceCount, weights);
    return {nodes, weights};
}

void RefineGraph(
    const TransferSolveRequest& request,
    const SimilarityTransform& global,
    std::span<const LandmarkSolvePair> landmarks,
    std::span<const Vec3> rigidPositions,
    std::span<const Vec3> sourcePositions,
    EmbeddedDeformationGraph& graph,
    TransferWorkloadStats& workload) {
    if (graph.nodes.empty()) return;
    std::vector<std::vector<int>> sourceFaces = request.source.mesh->faces.ToNested();
    std::vector<float> sourceVertices;
    sourceVertices.reserve(sourcePositions.size() * 3u);
    for (Vec3 position : sourcePositions) {
        sourceVertices.push_back(position.x);
        sourceVertices.push_back(position.y);
        sourceVertices.push_back(position.z);
    }
    TriangleSurfaceIndex sourceSpatial;
    sourceSpatial.Build(sourceVertices, sourceFaces);
    const float diagonal = std::max(
        BoundsDiagonal(sourcePositions), BoundsDiagonal(rigidPositions));
    const float maximumDistance = std::max(
        1.0e-5f, diagonal * request.options.maximumDistanceFraction);

    struct LandmarkConstraint {
        Vec3 rigidTarget{};
        Vec3 fixed{};
        float weight = 1.0f;
        std::array<uint32_t, 4> nodes{};
        std::array<float, 4> nodeWeights{};
    };
    std::vector<LandmarkConstraint> constraints;
    constraints.reserve(landmarks.size());
    for (const LandmarkSolvePair& pair : landmarks) {
        LandmarkConstraint constraint;
        constraint.rigidTarget = Apply(global, pair.moving);
        constraint.fixed = pair.fixed;
        constraint.weight = pair.weight;
        const auto influences = LandmarkInfluences(
            constraint.rigidTarget, graph, request.options);
        constraint.nodes = influences.first;
        constraint.nodeWeights = influences.second;
        constraints.push_back(constraint);
    }

    const int totalIterations = std::max(
        1, request.options.icpLevels * request.options.nonRigidIterations);
    for (int iteration = 0; iteration < totalIterations; ++iteration) {
        if (Cancelled(request, workload)) return;
        const int level = std::min(
            request.options.icpLevels - 1,
            iteration / std::max(1, request.options.nonRigidIterations));
        const float levelT = request.options.icpLevels <= 1
            ? 1.0f
            : static_cast<float>(level) /
                  static_cast<float>(request.options.icpLevels - 1);
        const float surfaceWeight = request.options.surfaceWeight *
                                    (0.35f + 0.65f * levelT);
        const float rigidityWeight = request.options.rigidityWeight *
                                     (1.5f - 0.75f * levelT);
        std::vector<Vec3> sums(graph.nodes.size(), Vec3{});
        std::vector<float> weights(graph.nodes.size(), 0.0f);

        for (size_t nodeIndex = 0; nodeIndex < graph.nodes.size(); ++nodeIndex) {
            EmbeddedDeformationNode& node = graph.nodes[nodeIndex];
            const Vec3 current = node.restSolvePosition + node.translation;
            const auto closest = sourceSpatial.FindClosestPoint(current, maximumDistance);
            if (closest) {
                const float robust = 1.0f /
                    (1.0f + closest->distance / std::max(1.0e-6f, maximumDistance * 0.25f));
                sums[nodeIndex] += (closest->point - node.restSolvePosition) *
                                   (surfaceWeight * robust);
                weights[nodeIndex] += surfaceWeight * robust;
                ++workload.acceptedDenseMatches;
            } else {
                ++workload.rejectedDenseMatches;
            }
            for (uint32_t neighborIndex : node.neighbors) {
                sums[nodeIndex] += graph.nodes[neighborIndex].translation * rigidityWeight;
                weights[nodeIndex] += rigidityWeight;
            }
            sums[nodeIndex] += node.translation * 0.5f;
            weights[nodeIndex] += 0.5f;
        }

        for (const LandmarkConstraint& constraint : constraints) {
            const Vec3 predicted = DeformPoint(
                constraint.rigidTarget, constraint.nodes,
                constraint.nodeWeights, graph.nodes);
            const Vec3 correction = constraint.fixed - predicted;
            for (size_t slot = 0; slot < 4u; ++slot) {
                if (constraint.nodeWeights[slot] <= 0.0f) continue;
                const uint32_t node = constraint.nodes[slot];
                const float weight = request.options.landmarkWeight *
                                     constraint.weight * constraint.nodeWeights[slot];
                sums[node] += (graph.nodes[node].translation + correction) * weight;
                weights[node] += weight;
            }
        }

        for (size_t node = 0; node < graph.nodes.size(); ++node) {
            if (weights[node] > 1.0e-8f)
                graph.nodes[node].translation = sums[node] / weights[node];
        }
        UpdateNodeRotations(graph);
        ++workload.iterations;
        Report(request, 0.28f + 0.52f *
            (static_cast<float>(iteration + 1) / static_cast<float>(totalIterations)),
            "Refining non-rigid alignment");
    }
}

void ComputeLandmarkDiagnostics(
    const SimilarityTransform& global,
    std::span<const LandmarkSolvePair> landmarks,
    const EmbeddedDeformationGraph& graph,
    const TransferSolverOptions& options,
    TransferQualityDiagnostics& diagnostics) {
    float sumSquares = 0.0f;
    diagnostics.landmarkMaximum = 0.0f;
    diagnostics.landmarkResiduals.clear();
    diagnostics.landmarkResiduals.reserve(landmarks.size());
    for (const LandmarkSolvePair& pair : landmarks) {
        const Vec3 rigidTarget = Apply(global, pair.moving);
        const auto [nodes, weights] = LandmarkInfluences(rigidTarget, graph, options);
        const float residual = clay::ext::Distance(
            DeformPoint(rigidTarget, nodes, weights, graph.nodes), pair.fixed);
        diagnostics.landmarkResiduals.push_back(residual);
        sumSquares += residual * residual;
        diagnostics.landmarkMaximum = std::max(diagnostics.landmarkMaximum, residual);
    }
    diagnostics.landmarkRms = landmarks.empty()
        ? 0.0f
        : std::sqrt(sumSquares / static_cast<float>(landmarks.size()));
    diagnostics.underconstrained = landmarks.size() < 3u;
    if (diagnostics.underconstrained) {
        diagnostics.reasons.push_back(
            landmarks.size() == 1u
                ? "One landmark constrains translation only."
                : "Fewer than three landmarks leave part of the alignment underconstrained.");
    }
}

void ComputeSurfaceDiagnostics(
    const TransferSolveRequest& request,
    std::span<const Vec3> targetRigid,
    std::span<const Vec3> solvedTarget,
    std::span<const Vec3> sourcePositions,
    TransferQualityDiagnostics& diagnostics,
    std::vector<TransferDiagnosticPoint>& diagnosticPoints) {
    std::vector<float> sourceVertices;
    sourceVertices.reserve(sourcePositions.size() * 3u);
    for (Vec3 point : sourcePositions) {
        sourceVertices.push_back(point.x);
        sourceVertices.push_back(point.y);
        sourceVertices.push_back(point.z);
    }
    const std::vector<std::vector<int>> sourceFaces = request.source.mesh->faces.ToNested();
    TriangleSurfaceIndex spatial;
    spatial.Build(sourceVertices, sourceFaces);
    const float diagonal = std::max(1.0e-5f, BoundsDiagonal(sourcePositions));
    const float maximumDistance = diagonal *
        std::max(0.001f, request.options.maximumDistanceFraction);
    const size_t stride = std::max<size_t>(1u, solvedTarget.size() / 2048u);
    std::vector<float> distances;
    size_t accepted = 0u;
    for (size_t vertex = 0; vertex < solvedTarget.size(); vertex += stride) {
        const Vec3 point = solvedTarget[vertex];
        const auto closest = spatial.FindClosestPoint(point, maximumDistance);
        if (closest) {
            ++accepted;
            distances.push_back(closest->distance);
        }
        if (diagnosticPoints.size() < 256u) {
            diagnosticPoints.push_back({
                point,
                closest ? std::clamp(closest->distance / maximumDistance, 0.0f, 1.0f)
                        : 1.0f,
                closest.has_value()
            });
        }
    }
    const size_t sampleCount = (solvedTarget.size() + stride - 1u) / stride;
    diagnostics.targetCoverage = sampleCount == 0u
        ? 0.0f
        : static_cast<float>(accepted) / static_cast<float>(sampleCount);
    if (!distances.empty()) {
        std::sort(distances.begin(), distances.end());
        diagnostics.distanceMedian = distances[distances.size() / 2u];
        diagnostics.distanceP95 = distances[std::min(
            distances.size() - 1u,
            static_cast<size_t>(std::floor(
                static_cast<double>(distances.size() - 1u) * 0.95)))];
    }

    diagnostics.maximumLocalStretch = 1.0f;
    diagnostics.invertedTriangleCount = 0u;
    for (size_t face = 0; face < request.target.mesh->faces.size(); ++face) {
        const std::span<const int> indices = request.target.mesh->faces[face];
        if (indices.size() < 3u) continue;
        const int root = indices[0];
        for (size_t corner = 1; corner + 1u < indices.size(); ++corner) {
            const int bIndex = indices[corner];
            const int cIndex = indices[corner + 1u];
            if (root < 0 || bIndex < 0 || cIndex < 0 ||
                static_cast<size_t>(root) >= solvedTarget.size() ||
                static_cast<size_t>(bIndex) >= solvedTarget.size() ||
                static_cast<size_t>(cIndex) >= solvedTarget.size()) continue;
            const Vec3 ra = targetRigid[static_cast<size_t>(root)];
            const Vec3 rb = targetRigid[static_cast<size_t>(bIndex)];
            const Vec3 rc = targetRigid[static_cast<size_t>(cIndex)];
            const Vec3 sa = solvedTarget[static_cast<size_t>(root)];
            const Vec3 sb = solvedTarget[static_cast<size_t>(bIndex)];
            const Vec3 sc = solvedTarget[static_cast<size_t>(cIndex)];
            const Vec3 restNormal = (rb - ra).Cross(rc - ra);
            const Vec3 solvedNormal = (sb - sa).Cross(sc - sa);
            if (restNormal.LengthSq() > 1.0e-12f &&
                solvedNormal.LengthSq() > 1.0e-12f &&
                restNormal.Dot(solvedNormal) < 0.0f) {
                ++diagnostics.invertedTriangleCount;
            }
            const std::array<float, 3> restLengths = {
                clay::ext::Distance(ra, rb), clay::ext::Distance(rb, rc), clay::ext::Distance(rc, ra)};
            const std::array<float, 3> solvedLengths = {
                clay::ext::Distance(sa, sb), clay::ext::Distance(sb, sc), clay::ext::Distance(sc, sa)};
            for (size_t edge = 0; edge < 3u; ++edge) {
                if (restLengths[edge] > 1.0e-8f) {
                    const float ratio = solvedLengths[edge] / restLengths[edge];
                    diagnostics.maximumLocalStretch = std::max(
                        diagnostics.maximumLocalStretch,
                        std::max(ratio, 1.0f / std::max(ratio, 1.0e-6f)));
                }
            }
        }
    }
}

uint64_t HashSolution(const TransferRevisionFingerprint& fingerprint,
                      std::span<const TransferLandmarkPair> landmarks,
                      const TransferSolverOptions& options,
                      std::span<const Vec3> solvedPositions) {
    uint64_t hash = fingerprint.Hash();
    hash = HashRevisionValue(hash, static_cast<uint64_t>(options.solveSpace));
    for (const TransferLandmarkPair& pair : landmarks) {
        hash = HashRevisionValue(hash, pair.id);
        hash = HashRevisionValue(hash, pair.source.faceId.value);
        hash = HashRevisionValue(hash, pair.target.faceId.value);
    }
    const auto hashFloat = [&hash](float value) {
        uint32_t bits = 0u;
        std::memcpy(&bits, &value, sizeof(bits));
        hash = HashRevisionValue(hash, bits);
    };
    hashFloat(options.landmarkWeight);
    hashFloat(options.rigidityWeight);
    hashFloat(options.surfaceWeight);
    hash = HashRevisionValue(hash, options.allowUniformScale ? 1u : 0u);
    for (Vec3 position : solvedPositions) {
        hashFloat(position.x);
        hashFloat(position.y);
        hashFloat(position.z);
    }
    return hash;
}

} // namespace

TransferRevisionFingerprint BuildTransferFingerprint(
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target) {
    return {
        source.meshId,
        target.meshId,
        source.instanceSerial,
        target.instanceSerial,
        source.topologyRevision,
        source.positionRevision,
        source.transformRevision,
        target.topologyRevision,
        target.positionRevision,
        target.transformRevision,
    };
}

TransferSolveResult SolveTransferCorrespondence(
    const TransferSolveRequest& request) {
    TransferSolveResult result;
    TransferQualityDiagnostics diagnostics;
    TransferWorkloadStats& workload = diagnostics.workload;
    if (!request.source.IsValid() || !request.target.IsValid()) {
        result.error = "Source and target mesh snapshots must be valid.";
        return result;
    }
    if (request.source.meshId == request.target.meshId) {
        result.error = "Source and target must be different meshes.";
        return result;
    }
    if (request.landmarks.empty()) {
        result.error = "At least one landmark pair is required.";
        return result;
    }
    if (request.options.maximumGraphNodes == 0u ||
        request.options.vertexInfluenceCount == 0u ||
        request.options.graphNeighborCount == 0u ||
        request.options.icpLevels <= 0 || request.options.nonRigidIterations <= 0) {
        result.error = "Transfer solver options must define positive graph and iteration limits.";
        return result;
    }

    workload.sourceVertices = request.source.VertexCount();
    workload.targetVertices = request.target.VertexCount();
    workload.sourceTriangles = TriangleCount(request.source.mesh->faces);
    workload.targetTriangles = TriangleCount(request.target.mesh->faces);
    workload.landmarkPairs = request.landmarks.size();

    Report(request, 0.02f, "Preparing transfer solve");
    if (Cancelled(request, workload)) {
        result.cancelled = true;
        return result;
    }

    std::string landmarkError;
    const std::vector<LandmarkSolvePair> landmarks =
        BuildSolveLandmarks(request, landmarkError);
    if (!landmarkError.empty()) {
        result.error = std::move(landmarkError);
        return result;
    }

    const SimilarityTransform global = FitLandmarks(landmarks, request.options.allowUniformScale);
    const std::vector<Vec3> sourcePositions = SolvePositions(request.source, request.options.solveSpace);
    const std::vector<Vec3> targetPositions = SolvePositions(request.target, request.options.solveSpace);
    std::vector<Vec3> rigidTarget;
    rigidTarget.reserve(targetPositions.size());
    for (Vec3 position : targetPositions) rigidTarget.push_back(Apply(global, position));

    Report(request, 0.18f, "Building embedded deformation graph");
    EmbeddedDeformationGraph graph = BuildGraph(rigidTarget, request.options, workload);
    if (graph.nodes.empty()) {
        result.error = "Could not build an embedded deformation graph.";
        return result;
    }
    if (Cancelled(request, workload)) {
        result.cancelled = true;
        return result;
    }

    RefineGraph(request, global, landmarks, rigidTarget, sourcePositions, graph, workload);
    if (Cancelled(request, workload)) {
        result.cancelled = true;
        return result;
    }

    std::vector<Vec3> solvedTarget = EvaluateGraph(rigidTarget, graph);
    Report(request, 0.84f, "Classifying alignment quality");
    ComputeLandmarkDiagnostics(global, landmarks, graph, request.options, diagnostics);
    std::vector<TransferDiagnosticPoint> diagnosticPoints;
    ComputeSurfaceDiagnostics(request, rigidTarget, solvedTarget, sourcePositions,
                              diagnostics, diagnosticPoints);

    const float diagonal = std::max(1.0e-5f, BoundsDiagonal(sourcePositions));
    if (diagnostics.invertedTriangleCount == 0u &&
        diagnostics.maximumLocalStretch <= 1.75f &&
        diagnostics.targetCoverage >= 0.9f &&
        diagnostics.landmarkRms <= diagonal * 0.01f) {
        diagnostics.classification = TransferQualityClass::Good;
    } else if (diagnostics.targetCoverage >= 0.65f &&
               diagnostics.maximumLocalStretch <= request.options.maximumStretch &&
               diagnostics.invertedTriangleCount <=
                   std::max<size_t>(1u, workload.targetTriangles / 1000u)) {
        diagnostics.classification = TransferQualityClass::Review;
        diagnostics.reasons.push_back(
            "Alignment is usable but one or more quality metrics should be reviewed.");
    } else {
        diagnostics.classification = TransferQualityClass::Poor;
        diagnostics.reasons.push_back(
            "Alignment coverage, stretch, or foldover metrics are outside the recommended range.");
    }

    const TransferRevisionFingerprint fingerprint =
        BuildTransferFingerprint(request.source, request.target);
    const uint64_t solutionFingerprint =
        HashSolution(fingerprint, request.landmarks, request.options, solvedTarget);

    Report(request, 0.92f, "Building transfer correspondence map");
    std::string mapError;
    result.diagnostics = diagnostics;
    result.map = TransferCorrespondenceMap::Build(
        fingerprint,
        request.source,
        request.target,
        request.landmarks,
        request.options,
        std::move(graph),
        std::move(solvedTarget),
        diagnostics,
        std::move(diagnosticPoints),
        solutionFingerprint,
        &mapError,
        request.isCancelled);
    if (!result.map) {
        if (Cancelled(request, workload)) {
            result.cancelled = true;
        } else {
            result.error = mapError.empty()
                ? "Could not build correspondence map."
                : std::move(mapError);
        }
        return result;
    }

    Report(request, 1.0f, "Transfer correspondence solved");
    return result;
}

} // namespace clay::transfer
