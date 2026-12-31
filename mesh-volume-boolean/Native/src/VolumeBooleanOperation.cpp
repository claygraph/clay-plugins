#include "VolumeBooleanExtension.h"
#include "VolumeBooleanInputs.h"
#include "VolumeBooleanProfileScopes.h"

#include "geometry/DualContouring.h"
#include "geometry/GeomMath.h"
#include "geometry/MeshToSDF.h"
#include "geometry/PolygonTriangulation.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace clay::volume_boolean {
namespace {

using clay::Geometry::AABB;
using clay::Geometry::AppendTriangulatedPolygonIndices;
using clay::Geometry::DCMesh;
using clay::Geometry::ExtractSurface;
using clay::Geometry::MakeSharedGrid;
using clay::Geometry::Mat4f;
using clay::Geometry::MeshToSDF;
using clay::Geometry::PolygonTriangulationScratch;
using clay::Geometry::SDFGrid;
using clay::Geometry::SmoothMesh;
using clay::Geometry::Vec3f;

constexpr const char* kTypeId = "clay.volumeBoolean";
constexpr float kDefaultVoxelSizeMeters = 0.02f;
constexpr int64_t kMaxGridPoints = 16'000'000;

enum class BoolOp {
    Base,
    Union,
    Difference,
    Intersection
};

struct InputTarget {
    std::string meshObjectId;
    BoolOp op = BoolOp::Union;
    bool enabled = true;
};

struct GridEstimate {
    int nx = 0;
    int ny = 0;
    int nz = 0;
    int64_t points = 0;
};

struct InputEntry {
    std::vector<float> worldVerts;
    std::vector<std::array<int, 3>> tris;
    BoolOp op = BoolOp::Union;
};

struct InputSnapshot {
    std::vector<InputEntry> entries;
    AABB combinedBounds;
    float voxelSize = 0.0f;
    float bandwidth = 3.0f;
    int smoothIterations = 5;
    std::string error;
};

struct ComputeResult {
    std::vector<float> verts;
    std::vector<std::vector<int>> faces;
    bool success = false;
    std::string error;
};

struct VolumeBooleanTask {
    bool isNoOp = false;
    std::vector<InputEntry> externalEntries;
    float voxelSize = 0.0f;
    float bandwidth = 3.0f;
    int smoothIterations = 5;
};

BoolOp ParseBoolOp(std::string_view value) noexcept {
    if (value == "Base") return BoolOp::Base;
    if (value == "Difference") return BoolOp::Difference;
    if (value == "Intersection") return BoolOp::Intersection;
    return BoolOp::Union;
}

bool ReadInputsFromParams(const clay::ext::MeshOpParams& params,
                          std::vector<InputTarget>& outInputs,
                          std::string* error = nullptr) {
    outInputs.clear();
    const clay::ext::VariantValue idsVal = params.ReadVariant("inputIds");
    const clay::ext::VariantValue slotsVal = params.ReadVariant("inputSlots");
    const clay::ext::VariantValue opsVal = params.ReadVariant("operations");
    const clay::ext::VariantValue enabledVal = params.ReadVariant("inputEnabled");
    const std::vector<std::string> targets = params.RelationshipTargets("meshes");

    const auto* ids = idsVal.Type() == CLAY_VAL_STRING_ARRAY
        ? idsVal.TryAs<std::vector<std::string>>() : nullptr;
    const auto* slots = slotsVal.Type() == CLAY_VAL_INT32_ARRAY
        ? slotsVal.TryAs<std::vector<int32_t>>() : nullptr;
    const auto* ops = opsVal.Type() == CLAY_VAL_STRING_ARRAY
        ? opsVal.TryAs<std::vector<std::string>>() : nullptr;
    const auto* enabled = enabledVal.Type() == CLAY_VAL_BOOL_ARRAY
        ? enabledVal.TryAs<std::vector<uint8_t>>() : nullptr;

    if (!ids || !slots || !ops || !enabled) {
        if (error) {
            *error = "Boolean inputs contain invalid or inconsistent records. "
                     "Repair the input stack before evaluating.";
        }
        return false;
    }

    std::vector<clay::VolumeBooleanInput> records;
    if (!clay::AssembleVolumeBooleanInputs(*ids, *slots, *ops, *enabled, targets, records, error))
        return false;

    outInputs.reserve(records.size());
    for (auto& record : records) {
        outInputs.push_back({
            std::move(record.meshId),
            ParseBoolOp(record.operation),
            record.enabled
        });
    }
    return true;
}

float DefaultVoxelSizeStageUnits(double metersPerUnit) noexcept {
    if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0)
        metersPerUnit = 0.01;
    return static_cast<float>(kDefaultVoxelSizeMeters / metersPerUnit);
}

float EffectiveVoxelSizeStageUnits(float authoredVoxelSize, double metersPerUnit) noexcept {
    return std::isfinite(authoredVoxelSize) && authoredVoxelSize > 0.0f
        ? authoredVoxelSize
        : DefaultVoxelSizeStageUnits(metersPerUnit);
}

GridEstimate EstimateGrid(const AABB& bounds, float voxelSize, float bandwidth) noexcept {
    if (!std::isfinite(voxelSize) || voxelSize <= 0.0f ||
        !std::isfinite(bandwidth) || bandwidth <= 0.0f ||
        bounds.isEmpty()) {
        return {};
    }
    const float pad = bandwidth * voxelSize;
    const float extX = (bounds.mx.x - bounds.mn.x) + 2.0f * pad;
    const float extY = (bounds.mx.y - bounds.mn.y) + 2.0f * pad;
    const float extZ = (bounds.mx.z - bounds.mn.z) + 2.0f * pad;
    GridEstimate estimate;
    estimate.nx = std::max(2, static_cast<int>(std::ceil(extX / voxelSize)) + 1);
    estimate.ny = std::max(2, static_cast<int>(std::ceil(extY / voxelSize)) + 1);
    estimate.nz = std::max(2, static_cast<int>(std::ceil(extZ / voxelSize)) + 1);
    estimate.points = static_cast<int64_t>(estimate.nx) *
                      static_cast<int64_t>(estimate.ny) *
                      static_cast<int64_t>(estimate.nz);
    return estimate;
}

std::string FormatGridLimitError(const GridEstimate& estimate, float voxelSize) {
    const double scale = estimate.points > 0
        ? std::cbrt(static_cast<double>(estimate.points) /
                    static_cast<double>(kMaxGridPoints))
        : 1.0;
    const float suggestedVoxelSize = static_cast<float>(
        std::max(1.0, scale) * static_cast<double>(voxelSize));
    char message[256];
    std::snprintf(
        message,
        sizeof(message),
        "SDF grid is too dense (%dx%dx%d = %.1fM samples). Increase voxel size to at least %.3f.",
        estimate.nx,
        estimate.ny,
        estimate.nz,
        static_cast<double>(estimate.points) / 1'000'000.0,
        suggestedVoxelSize);
    return message;
}

std::optional<InputEntry> BuildInputEntryFromMesh(
    const clay::ext::MeshOpBuffer& mesh,
    const Mat4f& localToBuildSpace,
    BoolOp operation) {
    if (mesh.positions.empty() || mesh.faceVertexCounts.empty() || mesh.faceVertexIndices.empty())
        return std::nullopt;

    InputEntry entry;
    entry.op = operation;
    const size_t vertexCount = mesh.positions.size();
    entry.worldVerts.resize(vertexCount * 3u);
    for (size_t i = 0; i < vertexCount; ++i) {
        const Vec3f local{mesh.positions[i].x, mesh.positions[i].y, mesh.positions[i].z};
        const Vec3f transformed = localToBuildSpace.transformPoint(local);
        const size_t offset = i * 3u;
        entry.worldVerts[offset + 0u] = transformed.x;
        entry.worldVerts[offset + 1u] = transformed.y;
        entry.worldVerts[offset + 2u] = transformed.z;
    }

    PolygonTriangulationScratch scratch;
    size_t cursor = 0;
    for (uint32_t count : mesh.faceVertexCounts) {
        if (cursor + count > mesh.faceVertexIndices.size())
            break;
        if (count >= 3u) {
            const std::span<const uint32_t> faceSpan(
                mesh.faceVertexIndices.data() + cursor,
                static_cast<size_t>(count));
            AppendTriangulatedPolygonIndices(
                entry.worldVerts,
                faceSpan,
                entry.tris,
                &scratch);
        }
        cursor += count;
    }

    return entry.tris.empty()
        ? std::nullopt
        : std::optional<InputEntry>(std::move(entry));
}

void AddEntry(InputSnapshot& snapshot, InputEntry entry) {
    const size_t vertexCount = entry.worldVerts.size() / 3u;
    for (size_t i = 0; i < vertexCount; ++i) {
        const size_t offset = i * 3u;
        snapshot.combinedBounds.expand({
            entry.worldVerts[offset + 0u],
            entry.worldVerts[offset + 1u],
            entry.worldVerts[offset + 2u]
        });
    }
    snapshot.entries.push_back(std::move(entry));
}

bool ValidateSnapshot(InputSnapshot& snapshot) {
    if (snapshot.entries.empty() || snapshot.combinedBounds.isEmpty()) {
        snapshot.error = "No valid input meshes";
        return false;
    }
    if (!std::isfinite(snapshot.voxelSize) || snapshot.voxelSize <= 0.0f) {
        snapshot.error = "Voxel size must be greater than zero.";
        return false;
    }
    if (!std::isfinite(snapshot.bandwidth) || snapshot.bandwidth <= 0.0f) {
        snapshot.error = "Bandwidth must be greater than zero.";
        return false;
    }
    const GridEstimate estimate = EstimateGrid(
        snapshot.combinedBounds, snapshot.voxelSize, snapshot.bandwidth);
    if (estimate.points <= 0) {
        snapshot.error = "SDF grid dimensions are invalid.";
        return false;
    }
    if (estimate.points > kMaxGridPoints) {
        snapshot.error = FormatGridLimitError(estimate, snapshot.voxelSize);
        return false;
    }
    return true;
}

ComputeResult DoCompute(InputSnapshot snapshot) {
    clay::ProfilerScope computeScope(clay::VolumeBooleanProfileScopes::Compute);
    ComputeResult result;
    if (!snapshot.error.empty()) {
        result.error = std::move(snapshot.error);
        return result;
    }
    try {
        SDFGrid resultGrid;
        {
            clay::ProfilerScope gridScope(clay::VolumeBooleanProfileScopes::Grids);
            resultGrid = MakeSharedGrid(
                snapshot.combinedBounds, snapshot.voxelSize, snapshot.bandwidth);
        }
        const auto flatTriangles = [](const std::vector<std::array<int, 3>>& triangles) {
            std::vector<int> flat;
            flat.reserve(triangles.size() * 3u);
            for (const std::array<int, 3>& triangle : triangles) {
                flat.push_back(triangle[0]);
                flat.push_back(triangle[1]);
                flat.push_back(triangle[2]);
            }
            return flat;
        };
        for (size_t i = 0; i < snapshot.entries.size(); ++i) {
            const InputEntry& entry = snapshot.entries[i];
            std::vector<int> triangles = flatTriangles(entry.tris);
            SDFGrid sdf;
            {
                clay::ProfilerScope gridScope(clay::VolumeBooleanProfileScopes::Grids);
                sdf = MakeSharedGrid(
                    snapshot.combinedBounds, snapshot.voxelSize, snapshot.bandwidth);
            }
            MeshToSDF(
                sdf,
                entry.worldVerts.data(),
                static_cast<int>(entry.worldVerts.size() / 3u),
                triangles.data(),
                static_cast<int>(entry.tris.size()),
                snapshot.bandwidth);
            clay::ProfilerScope combineScope(clay::VolumeBooleanProfileScopes::Combine);
            if (i == 0 || entry.op == BoolOp::Base) {
                resultGrid = std::move(sdf);
            } else if (entry.op == BoolOp::Difference) {
                resultGrid.CsgDifference(sdf);
            } else if (entry.op == BoolOp::Intersection) {
                resultGrid.CsgIntersection(sdf);
            } else {
                resultGrid.CsgUnion(sdf);
            }
        }
        DCMesh surface;
        {
            clay::ProfilerScope extractScope(clay::VolumeBooleanProfileScopes::Extract);
            surface = ExtractSurface(resultGrid, 0.0f, 0.0f);
        }
        if (surface.verts.empty()) {
            result.error = "Dual contouring produced no geometry (try smaller voxel size)";
            return result;
        }
        if (snapshot.smoothIterations > 0)
            SmoothMesh(surface, snapshot.smoothIterations);
        result.verts = std::move(surface.verts);
        result.faces = std::move(surface.faces);
        result.success = true;
    } catch (const std::exception& ex) {
        result.error = ex.what();
    } catch (...) {
        result.error = "Unknown error in geometry engine";
    }
    return result;
}

} // namespace

bool OperationRegistration::Register(const clay::ext::HostContext& host, std::string& error) {
    clay::ext::MeshOpSpec<VolumeBooleanTask> spec;
    spec.typeId = kTypeId;
    spec.schemaIdentifier = clay::kVolumeBooleanSchema;
    spec.displayName = "Volume Boolean";
    spec.category = "Mesh";
    spec.enabledProperty = "clay:boolean:__INSTANCE_NAME__:enabled";

    spec.collectDependencies = [](const clay::ext::MeshOpBuildView& build,
                                  const clay::ext::MeshOpDependencyCollector& deps) {
        const std::string hostId(build.HostPrimPath());
        if (!hostId.empty())
            deps.AddWorldTransform(hostId.c_str());

        std::vector<InputTarget> inputs;
        if (!ReadInputsFromParams(build.Params(), inputs, nullptr))
            return;
        for (const InputTarget& input : inputs) {
            if (!input.enabled || input.meshObjectId.empty() || input.meshObjectId == hostId)
                continue;
            deps.AddWorldTransform(input.meshObjectId.c_str());
            deps.AddMeshGeometry(input.meshObjectId.c_str());
        }
    };

    spec.prepare = [](const clay::ext::MeshOpBuildView& build,
                      VolumeBooleanTask& task) -> clay::ext::Result<void> {
        clay::ProfilerScope inputScope(clay::VolumeBooleanProfileScopes::Inputs);
        std::string inputError;
        std::vector<InputTarget> inputs;
        if (!ReadInputsFromParams(build.Params(), inputs, &inputError)) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_INVALID_ARGUMENT,
                inputError.empty()
                    ? "Boolean inputs contain invalid or inconsistent records. Repair the input stack before evaluating."
                    : inputError);
        }

        if (inputs.empty()) {
            task.isNoOp = true;
            return clay::ext::Result<void>::Success();
        }

        const std::string hostId(build.HostPrimPath());
        Mat4f hostWorldInverse = Mat4f::identity();
        if (!hostId.empty()) {
            if (auto hostWorld = build.GetWorldTransform(hostId.c_str())) {
                const ClayMat4 raw = *hostWorld;
                hostWorldInverse = Mat4f(raw.m).inverted();
            }
        }

        const auto params = build.Params();
        const double authoredVoxel = params.Number("voxelSize", 0.0);
        const double authoredBandwidth = params.Number("bandwidth", 3.0);
        const int64_t authoredSmooth = params.Int("smoothIterations", 5);

        task.voxelSize = EffectiveVoxelSizeStageUnits(
            static_cast<float>(authoredVoxel), build.MetersPerUnit());
        task.bandwidth = std::clamp(static_cast<float>(authoredBandwidth), 2.0f, 8.0f);
        task.smoothIterations = std::clamp(static_cast<int>(authoredSmooth), 0, 20);

        task.externalEntries.reserve(inputs.size());
        for (const InputTarget& input : inputs) {
            if (!input.enabled || input.meshObjectId.empty() || input.meshObjectId == hostId)
                continue;
            auto targetWorld = build.GetWorldTransform(input.meshObjectId.c_str());
            if (!targetWorld)
                continue;
            const ClayMat4 rawTarget = *targetWorld;
            const Mat4f targetToHost = hostWorldInverse * Mat4f(rawTarget.m);

            auto evalMesh = build.ReadEvaluatedSceneMesh(input.meshObjectId.c_str());
            if (!evalMesh)
                continue;
            if (auto entry = BuildInputEntryFromMesh(*evalMesh, targetToHost, input.op))
                task.externalEntries.push_back(std::move(*entry));
        }

        if (task.externalEntries.empty())
            task.isNoOp = true;

        return clay::ext::Result<void>::Success();
    };

    spec.execute = [this](const VolumeBooleanTask& task,
                          const clay::ext::MeshOpTaskIo& io) -> clay::ext::Result<void> {
        if (task.isNoOp)
            return clay::ext::Result<void>::Success();

        InputSnapshot snapshot;
        snapshot.voxelSize = task.voxelSize;
        snapshot.bandwidth = task.bandwidth;
        snapshot.smoothIterations = task.smoothIterations;

        bool hasBase = false;
        if (auto baseMesh = io.ReadInput()) {
            if (auto baseEntry = BuildInputEntryFromMesh(*baseMesh, Mat4f::identity(), BoolOp::Base)) {
                AddEntry(snapshot, std::move(*baseEntry));
                hasBase = true;
            }
        }

        for (const InputEntry& src : task.externalEntries) {
            InputEntry entry = src;
            if (!hasBase && snapshot.entries.empty()) {
                entry.op = BoolOp::Base;
                hasBase = true;
            } else if (entry.op == BoolOp::Base) {
                entry.op = BoolOp::Union;
            }
            AddEntry(snapshot, std::move(entry));
        }

        ValidateSnapshot(snapshot);
        ComputeResult result = DoCompute(std::move(snapshot));
        if (!result.success) {
            return clay::ext::Result<void>::Fail(
                CLAY_ERR_UNKNOWN,
                result.error.empty() ? "Volume Boolean computation failed." : result.error);
        }

        clay::ProfilerScope convertScope(clay::VolumeBooleanProfileScopes::Convert);
        const size_t vertexCount = result.verts.size() / 3u;

        clay::ext::MeshOpRichMeshBuffer rich;
        rich.positions.resize(vertexCount);
        for (size_t vi = 0; vi < vertexCount; ++vi) {
            rich.positions[vi] = clay::ext::Vec3{
                result.verts[vi * 3u + 0u],
                result.verts[vi * 3u + 1u],
                result.verts[vi * 3u + 2u]
            };
        }

        rich.faceVertexCounts.reserve(result.faces.size());
        size_t totalCorners = 0;
        for (const std::vector<int>& face : result.faces) {
            rich.faceVertexCounts.push_back(static_cast<uint32_t>(face.size()));
            totalCorners += face.size();
        }

        rich.faceVertexIndices.reserve(totalCorners);
        for (const std::vector<int>& face : result.faces) {
            for (int vi : face)
                rich.faceVertexIndices.push_back(static_cast<uint32_t>(vi));
        }

        if (vertexCount > 0u && !result.faces.empty()) {
            std::vector<clay::ext::Vec3> smoothNormals(vertexCount, clay::ext::Vec3::Zero());
            for (const std::vector<int>& face : result.faces) {
                if (face.size() < 3u)
                    continue;
                const int i0 = face[0];
                if (i0 < 0 || static_cast<size_t>(i0) >= vertexCount)
                    continue;
                const clay::ext::Vec3 p0 = rich.positions[static_cast<size_t>(i0)];
                clay::ext::Vec3 fn = clay::ext::Vec3::Zero();
                for (size_t k = 1u; k + 1u < face.size(); ++k) {
                    const int i1 = face[k];
                    const int i2 = face[k + 1u];
                    if (i1 < 0 || static_cast<size_t>(i1) >= vertexCount ||
                        i2 < 0 || static_cast<size_t>(i2) >= vertexCount) {
                        continue;
                    }
                    const clay::ext::Vec3 e1 = rich.positions[static_cast<size_t>(i1)] - p0;
                    const clay::ext::Vec3 e2 = rich.positions[static_cast<size_t>(i2)] - p0;
                    fn += e1.Cross(e2);
                }
                for (int vi : face) {
                    if (vi >= 0 && static_cast<size_t>(vi) < vertexCount)
                        smoothNormals[static_cast<size_t>(vi)] += fn;
                }
            }
            for (clay::ext::Vec3& n : smoothNormals) {
                const float lenSq = n.LengthSq();
                if (lenSq > 1.0e-12f && std::isfinite(lenSq))
                    n /= std::sqrt(lenSq);
                else
                    n = clay::ext::Vec3::UnitY();
            }

            rich.cornerNormals.reserve(totalCorners);
            for (const std::vector<int>& face : result.faces) {
                for (int vi : face) {
                    if (vi >= 0 && static_cast<size_t>(vi) < vertexCount)
                        rich.cornerNormals.push_back(smoothNormals[static_cast<size_t>(vi)]);
                    else
                        rich.cornerNormals.push_back(clay::ext::Vec3::UnitY());
                }
            }
        }

        evaluationsCount_.fetch_add(1u, std::memory_order_relaxed);
        auto res = io.SetOutputRich(rich);
        if (!res && res.Message().empty()) {
            return clay::ext::Result<void>::Fail(
                res.Status(), "Volume Boolean result could not be converted to DynamicMesh.");
        }
        return res;
    };

    if (auto res = meshOps_.Register(host, std::move(spec)); !res) {
        error = res.Message();
        return false;
    }
    return true;
}

void OperationRegistration::Unregister() noexcept {
    meshOps_.Clear();
}

} // namespace clay::volume_boolean
