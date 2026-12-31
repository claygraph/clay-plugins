#include "TransferTextureStaging.h"
#include "TransferTriangulation.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <numeric>
#include <string_view>
#include <thread>

namespace clay::transfer {
namespace {

constexpr int kMaximumTextureExtent = 4096;
constexpr int kTextureRasterTileSize = 32;

template <typename Fn>
void ParallelForRanges(int count, int grainSize, Fn&& fn) {
    if (count <= 0) return;
    const int chunkCount = (count + grainSize - 1) / grainSize;
    const unsigned hardware = std::max(1u, std::thread::hardware_concurrency());
    const int workerCount = std::min<int>({
        chunkCount, 8,
        static_cast<int>(std::max(1u, hardware > 2 ? hardware - 1 : 1u))});
    if (workerCount <= 1) {
        fn(0, count);
        return;
    }
    std::atomic<int> nextChunk{0};
    const auto worker = [&]() {
        for (;;) {
            const int chunk = nextChunk.fetch_add(1, std::memory_order_relaxed);
            if (chunk >= chunkCount) return;
            const int begin = chunk * grainSize;
            fn(begin, std::min(count, begin + grainSize));
        }
    };
    std::vector<std::thread> workers;
    workers.reserve(static_cast<size_t>(workerCount - 1));
    for (int index = 1; index < workerCount; ++index)
        workers.emplace_back(worker);
    worker();
    for (std::thread& thread : workers) thread.join();
}

void ReportTileProgress(int completed,
                        int total,
                        float begin,
                        float end,
                        const char* message,
                        std::atomic<int>& lastReportedPercent,
                        std::mutex& progressMutex,
                        const TransferProgress& reportProgress) {
    if (!reportProgress) return;
    const int percent = total > 0 ? completed * 100 / total : 100;
    int previous = lastReportedPercent.load(std::memory_order_relaxed);
    if (percent <= previous ||
        !lastReportedPercent.compare_exchange_strong(
            previous, percent, std::memory_order_relaxed)) {
        return;
    }
    std::lock_guard<std::mutex> lock(progressMutex);
    if (percent != lastReportedPercent.load(std::memory_order_relaxed)) return;
    reportProgress(
        begin + (end - begin) * static_cast<float>(percent) / 100.0f,
        message);
}

const CornerFloatSet* FindUvSet(const IndexedMeshData& mesh, int uvSetIndex) {
    const std::string prefix = "uv:" + std::to_string(uvSetIndex);
    for (const CornerFloatSet& set : mesh.cornerFloatSets) {
        if (set.componentCount != 2u || !set.IsValid(mesh.faces.size()))
            continue;
        if (set.name == prefix || set.name.starts_with(prefix + ":"))
            return &set;
    }
    return nullptr;
}

const CornerFloatSet* FindNormalSet(const IndexedMeshData& mesh) {
    for (const CornerFloatSet& set : mesh.cornerFloatSets) {
        if (set.componentCount == 3u && set.IsValid(mesh.faces.size()) &&
            set.name.starts_with("normal:")) {
            return &set;
        }
    }
    return nullptr;
}

Vec3 PositionAt(const IndexedMeshData& mesh, int vertex) {
    if (vertex < 0 || static_cast<size_t>(vertex) >= mesh.vertices.size() / 3u)
        return {};
    const size_t offset = static_cast<size_t>(vertex) * 3u;
    return {mesh.vertices[offset], mesh.vertices[offset + 1u], mesh.vertices[offset + 2u]};
}

int FaceCornerForVertex(std::span<const int> face, int vertex) {
    const auto found = std::find(face.begin(), face.end(), vertex);
    return found == face.end() ? -1 : static_cast<int>(std::distance(face.begin(), found));
}

std::optional<Vec2> UvAt(const CornerFloatSet& set, size_t face, size_t corner) {
    if (face >= set.loops.size()) return std::nullopt;
    const std::span<const int> loop = set.loops[face];
    if (corner >= loop.size() || loop[corner] < 0) return std::nullopt;
    const size_t value = static_cast<size_t>(loop[corner]);
    const size_t offset = value * 2u;
    if (offset + 1u >= set.values.size()) return std::nullopt;
    return Vec2{set.values[offset], set.values[offset + 1u]};
}

std::optional<Vec3> NormalAt(const CornerFloatSet& set, size_t face, size_t corner) {
    if (face >= set.loops.size()) return std::nullopt;
    const std::span<const int> loop = set.loops[face];
    if (corner >= loop.size() || loop[corner] < 0) return std::nullopt;
    const size_t value = static_cast<size_t>(loop[corner]);
    const size_t offset = value * 3u;
    if (offset + 2u >= set.values.size()) return std::nullopt;
    const Vec3 normal{set.values[offset], set.values[offset + 1u], set.values[offset + 2u]};
    return IsFinite(normal) && normal.LengthSq() > 1.0e-12f
        ? std::optional<Vec3>(SafeNormalize(normal)) : std::nullopt;
}

bool TriangleUv(const IndexedMeshData& mesh,
                const CornerFloatSet& uvSet,
                size_t faceIndex,
                const std::array<int, 3>& triangle,
                std::array<Vec2, 3>& uv) {
    if (faceIndex >= mesh.faces.size()) return false;
    const std::span<const int> face = mesh.faces[faceIndex];
    for (size_t corner = 0; corner < 3u; ++corner) {
        const int faceCorner = FaceCornerForVertex(face, triangle[corner]);
        const auto value = faceCorner < 0 ? std::optional<Vec2>{}
            : UvAt(uvSet, faceIndex, static_cast<size_t>(faceCorner));
        if (!value) return false;
        uv[corner] = *value;
    }
    return true;
}

bool NativeTextureCoordinates(const TransferMaterialTextureUse& use,
                              const IndexedMeshData& mesh,
                              size_t face,
                              const std::array<int, 3>& triangle,
                              std::array<Vec2, 3>& uv) {
    if (use.filePropertyPath.empty() || face >= mesh.faces.size())
        return false;
    for (size_t corner = 0; corner < 3u; ++corner) {
        const int faceCorner = FaceCornerForVertex(mesh.faces[face], triangle[corner]);
        if (faceCorner < 0) return false;
        Vec2 coordinate{use.coordinateFallback[0], use.coordinateFallback[1]};
        if (use.hasCoordinatePrimvar) {
            for (const auto& set : mesh.cornerFloatSets) {
                if (set.componentCount != 2u ||
                    ExtractUVSetPrimvarName(set.name) != use.coordinatePrimvar) {
                    continue;
                }
                if (const auto value = UvAt(set, face, static_cast<size_t>(faceCorner)))
                    coordinate = *value;
                break;
            }
        } else if (const CornerFloatSet* fallbackSet = FindUvSet(mesh, use.uvSetIndex)) {
            if (const auto value = UvAt(*fallbackSet, face, static_cast<size_t>(faceCorner)))
                coordinate = *value;
        }
        const auto& affine = use.coordinateTransform;
        uv[corner] = {
            affine[0] * coordinate.x + affine[1] * coordinate.y + affine[2],
            affine[3] * coordinate.x + affine[4] * coordinate.y + affine[5]
        };
    }
    return true;
}

Vec3 GeometricNormal(const std::array<Vec3, 3>& positions) {
    const Vec3 area = (positions[1] - positions[0]).Cross(positions[2] - positions[0]);
    return area.LengthSq() > 1.0e-12f ? SafeNormalize(area) : Vec3{};
}

Vec3 TransformNormal(const Mat4& normalToWorld, Vec3 normal) {
    const Vec3 transformed = normalToWorld.TransformVector(normal);
    return transformed.LengthSq() > 1.0e-12f ? SafeNormalize(transformed) : Vec3{};
}

bool TriangleWorldNormals(const IndexedMeshData& mesh,
                          const CornerFloatSet* normalSet,
                          size_t faceIndex,
                          const std::array<int, 3>& triangle,
                          const Mat4& normalToWorld,
                          std::array<Vec3, 3>& normals) {
    if (!normalSet || faceIndex >= mesh.faces.size()) return false;
    const std::span<const int> face = mesh.faces[faceIndex];
    for (size_t corner = 0; corner < 3u; ++corner) {
        const int faceCorner = FaceCornerForVertex(face, triangle[corner]);
        const auto value = faceCorner < 0 ? std::optional<Vec3>{}
            : NormalAt(*normalSet, faceIndex, static_cast<size_t>(faceCorner));
        if (!value) return false;
        normals[corner] = TransformNormal(normalToWorld, *value);
        if (normals[corner].LengthSq() <= 1.0e-12f) return false;
    }
    return true;
}

Vec3 InterpolatedWorldNormal(const std::array<Vec3, 3>& normals,
                             bool hasNormals,
                             Vec3 barycentric,
                             Vec3 fallback) {
    if (!hasNormals) return fallback;
    const Vec3 world = normals[0] * barycentric.x +
                       normals[1] * barycentric.y +
                       normals[2] * barycentric.z;
    return world.LengthSq() > 1.0e-12f ? SafeNormalize(world) : fallback;
}

Vec3 RotateBetweenNormals(Vec3 direction, Vec3 from, Vec3 to) {
    if (from.LengthSq() <= 1.0e-12f || to.LengthSq() <= 1.0e-12f)
        return direction;
    from = SafeNormalize(from);
    to = SafeNormalize(to);
    const float cosine = std::clamp(from.Dot(to), -1.0f, 1.0f);
    if (cosine > 1.0f - 1.0e-6f) return direction;
    if (cosine < -1.0f + 1.0e-6f) {
        Vec3 axis = std::fabs(from.x) < 0.8f
            ? from.Cross({1.0f, 0.0f, 0.0f})
            : from.Cross({0.0f, 1.0f, 0.0f});
        if (axis.LengthSq() <= 1.0e-12f) return direction * -1.0f;
        axis = SafeNormalize(axis);
        return axis * (2.0f * axis.Dot(direction)) - direction;
    }
    const Vec3 cross = from.Cross(to);
    return direction + cross.Cross(direction) +
           cross.Cross(cross.Cross(direction)) * (1.0f / (1.0f + cosine));
}

struct TangentFrame {
    Vec3 tangent{};
    Vec3 bitangent{};
    Vec3 normal{};
};

bool BuildTangentFrame(const std::array<Vec3, 3>& positions,
                       const std::array<Vec2, 3>& uv,
                       Vec3 shadingNormal,
                       TangentFrame& frame) {
    const Vec3 e1 = positions[1] - positions[0];
    const Vec3 e2 = positions[2] - positions[0];
    const float du1 = uv[1].x - uv[0].x;
    const float dv1 = uv[1].y - uv[0].y;
    const float du2 = uv[2].x - uv[0].x;
    const float dv2 = uv[2].y - uv[0].y;
    const float determinant = du1 * dv2 - dv1 * du2;
    if (std::fabs(determinant) <= 1.0e-12f || shadingNormal.LengthSq() <= 1.0e-12f)
        return false;
    const float inverse = 1.0f / determinant;
    const Vec3 tangentHint = (e1 * dv2 - e2 * dv1) * inverse;
    const Vec3 bitangentHint = (e2 * du1 - e1 * du2) * inverse;
    frame.normal = SafeNormalize(shadingNormal);
    Vec3 tangent = tangentHint - frame.normal * frame.normal.Dot(tangentHint);
    if (tangent.LengthSq() <= 1.0e-12f) {
        // When an authored shading normal lies collinear with dP/du, recover an
        // orthonormal tangent basis from dP/dv so non-degenerate UV triangles
        // still produce a well-defined tangent frame.
        Vec3 bitangent = bitangentHint - frame.normal * frame.normal.Dot(bitangentHint);
        if (bitangent.LengthSq() <= 1.0e-12f)
            return false;
        bitangent = SafeNormalize(bitangent);
        const Vec3 recoveredTangent = bitangent.Cross(frame.normal);
        if (recoveredTangent.LengthSq() <= 1.0e-12f)
            return false;
        frame.tangent = SafeNormalize(recoveredTangent);
        frame.bitangent = frame.normal.Cross(frame.tangent);
        return frame.bitangent.LengthSq() > 1.0e-12f;
    }
    frame.tangent = SafeNormalize(tangent);
    const float handedness =
        frame.normal.Cross(frame.tangent).Dot(bitangentHint) < 0.0f ? -1.0f : 1.0f;
    frame.bitangent = frame.normal.Cross(frame.tangent) * handedness;
    return frame.bitangent.LengthSq() > 1.0e-12f;
}

float Edge(Vec2 a, Vec2 b, Vec2 point) {
    return (point.x - a.x) * (b.y - a.y) - (point.y - a.y) * (b.x - a.x);
}

std::optional<Vec3> Barycentric2D(Vec2 point, Vec2 a, Vec2 b, Vec2 c) {
    const float area = Edge(a, b, c);
    if (std::fabs(area) <= 1.0e-12f) return std::nullopt;
    const float x = Edge(b, c, point) / area;
    const float y = Edge(c, a, point) / area;
    const float z = 1.0f - x - y;
    constexpr float epsilon = -1.0e-5f;
    if (x < epsilon || y < epsilon || z < epsilon) return std::nullopt;
    return Vec3{x, y, z};
}

float SrgbToLinear(float value) {
    value = std::clamp(value, 0.0f, 1.0f);
    return value <= 0.04045f
        ? value / 12.92f
        : std::pow((value + 0.055f) / 1.055f, 2.4f);
}

float LinearToSrgb(float value) {
    value = std::clamp(value, 0.0f, 1.0f);
    return value <= 0.0031308f
        ? value * 12.92f
        : 1.055f * std::pow(value, 1.0f / 2.4f) - 0.055f;
}

std::array<float, 4> Pixel(const TransferTextureImageData& image,
                           int x,
                           int y,
                           bool srgb,
                           const TransferMaterialTextureUse* use = nullptr) {
    const auto repeat = [](int coordinate, int extent) {
        const int wrapped = coordinate % extent;
        return wrapped < 0 ? wrapped + extent : wrapped;
    };
    const auto address = [&](int value, int extent, std::string_view mode) {
        if (mode == "black" && (value < 0 || value >= extent)) return -1;
        if (mode == "clamp") return std::clamp(value, 0, extent - 1);
        if (mode == "mirror") {
            const int folded = repeat(value, extent * 2);
            return folded < extent ? folded : extent * 2 - 1 - folded;
        }
        return repeat(value, extent);
    };
    x = address(x, image.width, use ? std::string_view(use->wrapS) : std::string_view("repeat"));
    y = address(y, image.height, use ? std::string_view(use->wrapT) : std::string_view("repeat"));
    if (x < 0 || y < 0) return {};
    const size_t offset =
        (static_cast<size_t>(y) * static_cast<size_t>(image.width) +
         static_cast<size_t>(x)) * 4u;
    std::array<float, 4> value{};
    for (size_t component = 0; component < 4u; ++component)
        value[component] = image.rgba8[offset + component] / 255.0f;
    if (srgb) {
        value[0] = SrgbToLinear(value[0]);
        value[1] = SrgbToLinear(value[1]);
        value[2] = SrgbToLinear(value[2]);
    }
    return value;
}

std::array<float, 4> SampleBilinear(const TransferTextureImageData& image,
                                    Vec2 uv,
                                    bool srgb,
                                    const TransferMaterialTextureUse* use = nullptr) {
    const float x = uv.x * static_cast<float>(image.width) - 0.5f;
    const float y = (1.0f - uv.y) * static_cast<float>(image.height) - 0.5f;
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const int x1 = x0 + 1;
    const int y1 = y0 + 1;
    const float tx = x - std::floor(x);
    const float ty = y - std::floor(y);
    const auto p00 = Pixel(image, x0, y0, srgb, use);
    const auto p10 = Pixel(image, x1, y0, srgb, use);
    const auto p01 = Pixel(image, x0, y1, srgb, use);
    const auto p11 = Pixel(image, x1, y1, srgb, use);
    std::array<float, 4> result{};
    for (size_t component = 0; component < 4u; ++component) {
        const float top = p00[component] * (1.0f - tx) + p10[component] * tx;
        const float bottom = p01[component] * (1.0f - tx) + p11[component] * tx;
        result[component] = top * (1.0f - ty) + bottom * ty;
        if (use)
            result[component] = result[component] * use->imageScale[component] + use->imageBias[component];
    }
    return result;
}

uint8_t ToByte(float value) {
    return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0f, 1.0f) * 255.0f));
}

size_t ComponentIndex(TransferTextureComponent component) {
    return static_cast<size_t>(component);
}

const TransferTextureSource* FindSource(std::span<const TransferTextureSource> sources,
                                        std::string_view materialId) {
    const auto exact = std::find_if(
        sources.begin(), sources.end(), [&](const TransferTextureSource& source) {
            return source.materialId == materialId;
        });
    if (exact != sources.end()) return &*exact;
    return sources.size() == 1u ? &sources.front() : nullptr;
}

struct SourceUvTriangleData {
    bool valid = false;
    std::array<Vec2, 3> uv{};
};

struct SourceNormalTriangleData {
    bool valid = false;
    bool hasNormals = false;
    std::array<Vec3, 3> world{};
    std::array<Vec3, 3> worldNormals{};
    Vec3 geometric{};
};

struct RasterTriangle {
    size_t faceIndex = 0u;
    MeshTriangleIndices vertices{-1, -1, -1};
    std::array<Vec2, 3> uv{};
    std::array<Vec3, 3> world{};
    std::array<Vec3, 3> worldNormals{};
    bool hasNormals = false;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    int x0 = 0;
    int x1 = -1;
    int y0 = 0;
    int y1 = -1;
};

struct AtlasSample {
    uint32_t pixel = 0u;
    uint32_t targetTriangle = 0u;
    int sourceTriangle = -1;
    Vec3 sourceBarycentric{};
};

template <typename TriangleData>
const TriangleData* SourceTriangle(std::span<const TriangleData> triangles,
                                   const TransferSurfaceSample& sample) {
    if (!sample.accepted || sample.sourceDenseTriangle < 0 ||
        static_cast<size_t>(sample.sourceDenseTriangle) >= triangles.size()) {
        return nullptr;
    }
    const TriangleData& triangle = triangles[static_cast<size_t>(sample.sourceDenseTriangle)];
    return triangle.valid ? &triangle : nullptr;
}

bool SourceUv(std::span<const SourceUvTriangleData> triangles,
              const TransferSurfaceSample& sample,
              Vec2& uv) {
    const SourceUvTriangleData* triangle = SourceTriangle(triangles, sample);
    if (!triangle) return false;
    uv = triangle->uv[0] * sample.barycentric.x +
         triangle->uv[1] * sample.barycentric.y +
         triangle->uv[2] * sample.barycentric.z;
    return IsFinite(uv);
}

bool WriteNormalSample(
    TransferTextureImageData& output,
    size_t pixel,
    const TransferTextureRequest& request,
    const TransferTextureSource& source,
    std::span<const SourceUvTriangleData> sourceUvTriangles,
    std::span<const SourceNormalTriangleData> sourceNormalTriangles,
    const TransferSurfaceSample& sample,
    Vec3 targetBarycentric,
    const std::array<Vec2, 3>& targetUv,
    const std::array<Vec3, 3>& targetWorld,
    const std::array<Vec3, 3>& targetWorldNormals,
    bool targetHasNormals,
    Vec3 targetGeometric) {
    const SourceNormalTriangleData* triangle = SourceTriangle(sourceNormalTriangles, sample);
    if (!triangle || triangle->geometric.LengthSq() <= 1.0e-12f) return false;
    const Vec3 sourceShading = InterpolatedWorldNormal(
        triangle->worldNormals, triangle->hasNormals,
        sample.barycentric, triangle->geometric);
    if (sourceShading.LengthSq() <= 1.0e-12f) return false;

    const Vec3 targetShading = InterpolatedWorldNormal(
        targetWorldNormals, targetHasNormals, targetBarycentric, targetGeometric);
    TangentFrame targetFrame;
    if (!BuildTangentFrame(targetWorld, targetUv, targetShading, targetFrame))
        return false;

    Vec3 sourceWorldNormal = sourceShading;
    if (source.image.IsValid()) {
        const SourceUvTriangleData* uvTriangle = SourceTriangle(sourceUvTriangles, sample);
        if (!uvTriangle) return false;
        TangentFrame sourceFrame;
        if (!BuildTangentFrame(triangle->world, uvTriangle->uv, sourceShading, sourceFrame))
            return false;
        const Vec2 sourceUv =
            uvTriangle->uv[0] * sample.barycentric.x +
            uvTriangle->uv[1] * sample.barycentric.y +
            uvTriangle->uv[2] * sample.barycentric.z;
        const bool isSrgb = source.nativeUse &&
            source.nativeUse->colorPolicy != TransferTextureColorPolicy::RawLinear;
        const auto encodedSource = SampleBilinear(
            source.image, sourceUv, isSrgb,
            source.nativeUse ? &*source.nativeUse : nullptr);
        Vec3 tangentNormal{
            encodedSource[0] * 2.0f - 1.0f,
            encodedSource[1] * 2.0f - 1.0f,
            encodedSource[2] * 2.0f - 1.0f};
        if (source.nativeUse &&
            (source.nativeUse->imageScale[0] != 1.0f || source.nativeUse->imageBias[0] != 0.0f)) {
            tangentNormal = Vec3{encodedSource[0], encodedSource[1], encodedSource[2]};
        }
        tangentNormal.x *= source.normalScale;
        tangentNormal.y *= source.normalScale;
        tangentNormal = tangentNormal.LengthSq() > 1.0e-12f
            ? SafeNormalize(tangentNormal) : Vec3{0.0f, 0.0f, 1.0f};
        sourceWorldNormal =
            sourceFrame.tangent * tangentNormal.x +
            sourceFrame.bitangent * tangentNormal.y +
            sourceFrame.normal * tangentNormal.z;
    }
    if (sourceWorldNormal.LengthSq() <= 1.0e-12f) return false;
    sourceWorldNormal = SafeNormalize(sourceWorldNormal);

    Vec3 targetTangentNormal{
        sourceWorldNormal.Dot(targetFrame.tangent),
        sourceWorldNormal.Dot(targetFrame.bitangent),
        sourceWorldNormal.Dot(targetFrame.normal)};
    if (request.expectedTargetNormalScale <= 1.0e-6f) return false;
    targetTangentNormal.x /= request.expectedTargetNormalScale;
    targetTangentNormal.y /= request.expectedTargetNormalScale;
    if (targetTangentNormal.LengthSq() <= 1.0e-12f) return false;
    targetTangentNormal = SafeNormalize(targetTangentNormal);

    const size_t offset = pixel * 4u;
    output.rgba8[offset] = ToByte(targetTangentNormal.x * 0.5f + 0.5f);
    output.rgba8[offset + 1u] = ToByte(targetTangentNormal.y * 0.5f + 0.5f);
    output.rgba8[offset + 2u] = ToByte(targetTangentNormal.z * 0.5f + 0.5f);
    output.rgba8[offset + 3u] = 255u;
    return true;
}

TransferTextureImageData MakeFallback(const TransferTextureRequest& request,
                                      const TransferCancellation& isCancelled,
                                      bool& wasCancelled) {
    TransferTextureImageData output;
    output.width = request.width;
    output.height = request.height;
    output.rgba8.resize(
        static_cast<size_t>(request.width) * static_cast<size_t>(request.height) * 4u);
    if (request.fallback.IsValid()) {
        std::atomic<bool> cancelled{false};
        ParallelForRanges(output.height, 16, [&](int begin, int end) {
            for (int y = begin; y < end; ++y) {
                if (cancelled.load(std::memory_order_relaxed)) return;
                if (isCancelled && isCancelled()) {
                    cancelled.store(true, std::memory_order_relaxed);
                    return;
                }
                for (int x = 0; x < output.width; ++x) {
                    const Vec2 uv{
                        (static_cast<float>(x) + 0.5f) / static_cast<float>(output.width),
                        1.0f - (static_cast<float>(y) + 0.5f) / static_cast<float>(output.height)};
                    const auto value = SampleBilinear(
                        request.fallback, uv,
                        request.channel == TransferTextureChannel::Albedo);
                    const size_t offset =
                        (static_cast<size_t>(y) * static_cast<size_t>(output.width) +
                         static_cast<size_t>(x)) * 4u;
                    for (size_t component = 0; component < 4u; ++component) {
                        const float encoded =
                            (request.channel == TransferTextureChannel::Albedo && component < 3u)
                                ? LinearToSrgb(value[component]) : value[component];
                        output.rgba8[offset + component] = ToByte(encoded);
                    }
                }
            }
        });
        wasCancelled = cancelled.load(std::memory_order_relaxed);
        return output;
    }
    if (request.channel == TransferTextureChannel::Normal) {
        for (size_t offset = 0; offset < output.rgba8.size(); offset += 4u) {
            output.rgba8[offset] = 128u;
            output.rgba8[offset + 1u] = 128u;
            output.rgba8[offset + 2u] = 255u;
            output.rgba8[offset + 3u] = 255u;
        }
        return output;
    }
    uint8_t scalar = 0u;
    if (request.channel == TransferTextureChannel::Roughness) scalar = 128u;
    const uint8_t ch = request.channel == TransferTextureChannel::Albedo ? 255u : scalar;
    for (size_t offset = 0; offset < output.rgba8.size(); offset += 4u) {
        output.rgba8[offset] = ch;
        output.rgba8[offset + 1u] = ch;
        output.rgba8[offset + 2u] = ch;
        output.rgba8[offset + 3u] = 255u;
    }
    return output;
}

void WriteSample(TransferTextureImageData& output,
                 size_t pixel,
                 const TransferTextureRequest& request,
                 const TransferTextureSource& source,
                 Vec2 sourceUv) {
    const auto* use = source.nativeUse ? &*source.nativeUse : nullptr;
    const bool srgb = use ? use->colorPolicy != TransferTextureColorPolicy::RawLinear
                          : request.channel == TransferTextureChannel::Albedo;
    const auto sampled = SampleBilinear(source.image, sourceUv, srgb, use);
    const size_t offset = pixel * 4u;
    if (request.channel == TransferTextureChannel::Albedo) {
        output.rgba8[offset] = ToByte(LinearToSrgb(sampled[0]));
        output.rgba8[offset + 1u] = ToByte(LinearToSrgb(sampled[1]));
        output.rgba8[offset + 2u] = ToByte(LinearToSrgb(sampled[2]));
        output.rgba8[offset + 3u] = ToByte(sampled[3]);
        return;
    }
    if (request.channel == TransferTextureChannel::Normal) return;
    const uint8_t value = ToByte(sampled[ComponentIndex(source.component)]);
    output.rgba8[offset] = value;
    output.rgba8[offset + 1u] = value;
    output.rgba8[offset + 2u] = value;
    output.rgba8[offset + 3u] = 255u;
}

void PadMappedPixels(TransferTextureImageData& image,
                     std::vector<uint8_t>& mapped,
                     const std::vector<uint8_t>& occupied,
                     int iterations,
                     const TransferCancellation& isCancelled,
                     bool& cancelled) {
    if (iterations <= 0) return;
    const size_t pixelCount = mapped.size();
    constexpr uint16_t unvisited = std::numeric_limits<uint16_t>::max();
    std::vector<uint16_t> distance(pixelCount, unvisited);
    std::vector<uint32_t> frontier;
    frontier.reserve(static_cast<size_t>(
        std::count(mapped.begin(), mapped.end(), static_cast<uint8_t>(1u))));
    for (size_t pixel = 0; pixel < pixelCount; ++pixel) {
        if (!mapped[pixel]) continue;
        distance[pixel] = 0u;
        frontier.push_back(static_cast<uint32_t>(pixel));
    }
    constexpr std::array<std::array<int, 2>, 4> neighbors{{
        {{-1, 0}}, {{1, 0}}, {{0, -1}}, {{0, 1}},
    }};
    for (size_t head = 0; head < frontier.size(); ++head) {
        if ((head & 4095u) == 0u && isCancelled && isCancelled()) {
            cancelled = true;
            return;
        }
        const size_t pixel = frontier[head];
        if (distance[pixel] >= static_cast<uint16_t>(iterations)) continue;
        const int x = static_cast<int>(pixel % static_cast<size_t>(image.width));
        const int y = static_cast<int>(pixel / static_cast<size_t>(image.width));
        for (const auto& delta : neighbors) {
            const int nx = x + delta[0];
            const int ny = y + delta[1];
            if (nx < 0 || ny < 0 || nx >= image.width || ny >= image.height)
                continue;
            const size_t neighbor = static_cast<size_t>(ny) * static_cast<size_t>(image.width) +
                                    static_cast<size_t>(nx);
            if (mapped[neighbor] || occupied[neighbor]) continue;
            std::copy_n(
                image.rgba8.begin() + static_cast<std::ptrdiff_t>(pixel * 4u),
                4u,
                image.rgba8.begin() + static_cast<std::ptrdiff_t>(neighbor * 4u));
            mapped[neighbor] = 1u;
            distance[neighbor] = static_cast<uint16_t>(distance[pixel] + 1u);
            frontier.push_back(static_cast<uint32_t>(neighbor));
        }
    }
}

} // namespace

struct TransferTextureCorrespondenceAtlas::Storage {
    TransferRevisionFingerprint fingerprint;
    uint64_t solutionFingerprint = 0u;
    int targetUvSetIndex = 0;
    int width = 0;
    int height = 0;
    std::string targetMaterialId;
    std::string targetCoordinateKey;
    int tilesX = 0;
    int tilesY = 0;
    std::vector<RasterTriangle> triangles;
    std::vector<std::vector<AtlasSample>> samplesByTile;
    std::vector<uint8_t> occupied;
    size_t occupiedTexelCount = 0u;
    size_t correspondenceQueryCount = 0u;

    bool Matches(const TransferCorrespondenceMap& map,
                 const TransferTextureRequest& request) const {
        return fingerprint == map.Fingerprint() &&
               solutionFingerprint == map.SolutionFingerprint() &&
               targetUvSetIndex == request.targetUvSetIndex &&
               width == request.width && height == request.height &&
               targetMaterialId == request.targetMaterialId &&
               targetCoordinateKey == (request.targetUse ? request.targetUse->key : std::string{});
    }
};

TransferTextureRequest BuildTextureTransferRequest(
    const TransferTextureSelection& selection,
    std::vector<TransferTextureImageData> sourceImages,
    TransferTextureImageData fallback,
    std::span<const TransferMaterialTextureUse> nativeSources,
    std::optional<TransferMaterialTextureUse> targetUse) {
    TransferTextureRequest request;
    request.channel = selection.channel;
    request.sourceUvSetIndex = selection.sourceUvSetIndex;
    request.targetUvSetIndex = selection.targetUvSetIndex;
    request.width = selection.width;
    request.height = selection.height;
    request.paddingPixels = selection.paddingPixels;
    request.targetMaterialId = selection.targetMaterialId;
    request.expectedTargetAuthoredPath = selection.expectedTargetAuthoredPath;
    request.expectedTargetKey = selection.expectedTargetKey;
    request.expectedTargetNormalScale = selection.expectedTargetNormalScale;
    request.fallbackResolvedPath = selection.fallbackResolvedPath;
    request.destinationMode = selection.destinationMode;
    request.outputPath = selection.outputPath;
    request.authoredOutputPath = selection.authoredOutputPath;
    request.fallback = std::move(fallback);
    request.targetUse = std::move(targetUse);
    request.sources.reserve(selection.sources.size());
    for (size_t index = 0; index < selection.sources.size(); ++index) {
        const TransferTextureSourceSelection& source = selection.sources[index];
        TransferTextureSource decoded;
        decoded.materialId = source.materialId;
        decoded.authoredPath = source.authoredPath;
        decoded.resolvedPath = source.resolvedPath;
        decoded.component = source.component;
        decoded.normalScale = source.normalScale;
        if (index < nativeSources.size()) decoded.nativeUse = nativeSources[index];
        if (index < sourceImages.size()) decoded.image = std::move(sourceImages[index]);
        request.sources.push_back(std::move(decoded));
    }
    return request;
}

TransferTextureStageResult StageTextureTransfer(
    const TransferCorrespondenceMap& map,
    const TransferTextureRequest& request,
    const TransferCancellation& isCancelled,
    const TransferProgress& reportProgress,
    std::shared_ptr<const TransferTextureCorrespondenceAtlas> reusableAtlas) {
    TransferTextureStageResult result;
    result.stage.channel = request.channel;
    result.stage.sourceUvSetIndex = request.sourceUvSetIndex;
    result.stage.targetUvSetIndex = request.targetUvSetIndex;
    result.stage.paddingPixels = request.paddingPixels;
    result.stage.targetMaterialId = request.targetMaterialId;
    result.stage.expectedTargetAuthoredPath = request.expectedTargetAuthoredPath;
    result.stage.expectedTargetKey = request.expectedTargetKey;
    result.stage.expectedTargetNormalScale = request.expectedTargetNormalScale;
    result.stage.fallbackResolvedPath = request.fallbackResolvedPath;
    result.stage.destinationMode = request.destinationMode;
    result.stage.outputPath = request.outputPath;
    result.stage.authoredOutputPath = request.authoredOutputPath;
    result.stage.sources.reserve(request.sources.size());
    for (const TransferTextureSource& source : request.sources) {
        result.stage.sources.push_back({
            source.materialId,
            source.authoredPath,
            source.resolvedPath,
            source.component,
            source.normalScale,
            source.nativeUse ? source.nativeUse->key : std::string{}
        });
    }

    if (request.width <= 0 || request.height <= 0 ||
        request.width > kMaximumTextureExtent ||
        request.height > kMaximumTextureExtent) {
        result.error = "Texture transfer resolution must be between 1 and 4096 pixels.";
        return result;
    }
    if (request.paddingPixels < 0 || request.paddingPixels > 256) {
        result.error = "Texture transfer padding must be between 0 and 256 pixels.";
        return result;
    }
    const bool invalidSourceImage = std::any_of(
        request.sources.begin(), request.sources.end(),
        [&](const TransferTextureSource& source) {
            if (source.image.IsValid()) return false;
            return request.channel != TransferTextureChannel::Normal ||
                   !source.authoredPath.empty() ||
                   !source.resolvedPath.empty();
        });
    if (request.targetUse && !request.targetUse->authoringDiagnostic.empty()) {
        result.error = request.targetUse->authoringDiagnostic;
        return result;
    }
    if (request.destinationMode == TransferTextureDestinationMode::UpdateExisting &&
        !request.fallback.IsValid()) {
        result.error = "The existing target must decode losslessly as an 8-bit image before transfer.";
        return result;
    }
    if (request.sources.empty() || invalidSourceImage) {
        result.error = "Texture transfer requires valid decoded 8-bit source images.";
        for (const auto& source : request.sources) {
            if (source.nativeUse && !source.nativeUse->authoringDiagnostic.empty()) {
                result.error = source.nativeUse->authoringDiagnostic;
                break;
            }
        }
        return result;
    }
    if (request.channel == TransferTextureChannel::Normal &&
        (!std::isfinite(request.expectedTargetNormalScale) ||
         request.expectedTargetNormalScale <= 1.0e-6f ||
         std::any_of(request.sources.begin(), request.sources.end(),
                     [](const TransferTextureSource& source) {
                         return !std::isfinite(source.normalScale) || source.normalScale < 0.0f;
                     }))) {
        result.error =
            "Normal transfer requires finite non-negative source normal scales and a positive target normal scale.";
        return result;
    }
    for (size_t source = 0; source < request.sources.size(); ++source) {
        for (size_t other = source + 1u; other < request.sources.size(); ++other) {
            if (request.sources[source].materialId == request.sources[other].materialId) {
                result.error =
                    "A source material has multiple candidate textures for this channel.";
                return result;
            }
        }
    }

    const auto& sourceMesh = *map.Source().mesh;
    const auto& targetMesh = *map.Target().mesh;
    const auto* sourceUvSet = FindUvSet(sourceMesh, request.sourceUvSetIndex);
    const auto* targetUvSet = FindUvSet(targetMesh, request.targetUvSetIndex);
    const auto* sourceNormalSet = FindNormalSet(sourceMesh);
    const auto* targetNormalSet = FindNormalSet(targetMesh);
    const bool sourceUvRequired =
        request.channel != TransferTextureChannel::Normal ||
        std::any_of(request.sources.begin(), request.sources.end(),
                    [](const TransferTextureSource& source) {
                        return source.image.IsValid();
                    });
    if (sourceUvRequired && !sourceUvSet &&
        std::any_of(request.sources.begin(), request.sources.end(),
                    [](const auto& source) { return !source.nativeUse; })) {
        result.error = "Source UV set " + std::to_string(request.sourceUvSetIndex) + " is unavailable.";
        return result;
    }
    if (!targetUvSet && !request.targetUse) {
        result.error = "Target UV set " + std::to_string(request.targetUvSetIndex) + " is unavailable.";
        return result;
    }

    Mat4 sourceNormalToWorld = Mat4::Identity();
    Mat4 targetNormalToWorld = Mat4::Identity();
    if (request.channel == TransferTextureChannel::Normal) {
        sourceNormalToWorld = map.SourceLocalToSolve().Inverse().Transpose();
        targetNormalToWorld = map.TargetLocalToSolve().Inverse().Transpose();
    }

    const size_t sourceTriangleCount = map.SourceSurface().TriangleCount();
    std::vector<const TransferTextureSource*> sourceTextures(sourceTriangleCount, nullptr);
    std::vector<SourceUvTriangleData> sourceUvTriangles(sourceTriangleCount);
    std::vector<SourceNormalTriangleData> sourceNormalTriangles;
    if (request.channel == TransferTextureChannel::Normal)
        sourceNormalTriangles.resize(sourceTriangleCount);

    const std::span<const Vec3> sourceWorld = map.SourcePositions();
    std::atomic<bool> cancelled{false};
    ParallelForRanges(static_cast<int>(sourceTriangleCount), 2048, [&](int begin, int end) {
        for (int triangleIndex = begin; triangleIndex < end; ++triangleIndex) {
            if (cancelled.load(std::memory_order_relaxed)) return;
            if ((triangleIndex & 255) == 0 && isCancelled && isCancelled()) {
                cancelled.store(true, std::memory_order_relaxed);
                return;
            }
            const IndexedTriangle& indexed =
                map.SourceSurface().Triangle(static_cast<size_t>(triangleIndex));
            if (indexed.faceIndex < 0 ||
                static_cast<size_t>(indexed.faceIndex) >= sourceMesh.faces.size()) {
                continue;
            }
            const size_t faceIndex = static_cast<size_t>(indexed.faceIndex);
            const std::string_view materialId = map.Source().FaceMaterial(faceIndex);
            sourceTextures[static_cast<size_t>(triangleIndex)] =
                FindSource(request.sources, materialId);
            if (!sourceUvTriangles.empty()) {
                SourceUvTriangleData& uvTriangle =
                    sourceUvTriangles[static_cast<size_t>(triangleIndex)];
                const auto* source = sourceTextures[static_cast<size_t>(triangleIndex)];
                if (source && source->nativeUse && !source->nativeUse->filePropertyPath.empty()) {
                    uvTriangle.valid = NativeTextureCoordinates(
                        *source->nativeUse, sourceMesh, faceIndex, indexed.vertices, uvTriangle.uv);
                } else if (sourceUvSet) {
                    uvTriangle.valid = TriangleUv(
                        sourceMesh, *sourceUvSet, faceIndex, indexed.vertices, uvTriangle.uv);
                }
            }
            if (!sourceNormalTriangles.empty()) {
                SourceNormalTriangleData& normalTriangle =
                    sourceNormalTriangles[static_cast<size_t>(triangleIndex)];
                bool validVertices = true;
                for (size_t corner = 0; corner < 3u; ++corner) {
                    const int vertex = indexed.vertices[corner];
                    if (vertex < 0 || static_cast<size_t>(vertex) >= sourceWorld.size()) {
                        validVertices = false;
                        break;
                    }
                    normalTriangle.world[corner] = sourceWorld[static_cast<size_t>(vertex)];
                }
                if (!validVertices) continue;
                normalTriangle.geometric = GeometricNormal(normalTriangle.world);
                normalTriangle.hasNormals = TriangleWorldNormals(
                    sourceMesh, sourceNormalSet, faceIndex,
                    indexed.vertices, sourceNormalToWorld,
                    normalTriangle.worldNormals);
                normalTriangle.valid = true;
            }
        }
    });
    if (cancelled.load(std::memory_order_relaxed) || (isCancelled && isCancelled())) {
        result.cancelled = true;
        return result;
    }

    result.stage.image = MakeFallback(request, isCancelled, result.cancelled);
    if (result.cancelled) return result;

    const size_t pixelCount = static_cast<size_t>(request.width) * static_cast<size_t>(request.height);
    std::shared_ptr<const TransferTextureCorrespondenceAtlas> atlas;
    if (reusableAtlas && reusableAtlas->storage &&
        reusableAtlas->storage->Matches(map, request)) {
        atlas = std::move(reusableAtlas);
        if (reportProgress) reportProgress(0.7f, "Reusing texture correspondence atlas");
    } else {
        auto storage = std::make_shared<TransferTextureCorrespondenceAtlas::Storage>();
        storage->fingerprint = map.Fingerprint();
        storage->solutionFingerprint = map.SolutionFingerprint();
        storage->targetUvSetIndex = request.targetUvSetIndex;
        storage->width = request.width;
        storage->height = request.height;
        storage->targetMaterialId = request.targetMaterialId;
        storage->targetCoordinateKey = request.targetUse ? request.targetUse->key : std::string{};
        storage->tilesX = (request.width + kTextureRasterTileSize - 1) / kTextureRasterTileSize;
        storage->tilesY = (request.height + kTextureRasterTileSize - 1) / kTextureRasterTileSize;
        const int tileCount = storage->tilesX * storage->tilesY;
        storage->occupied.assign(pixelCount, 0u);
        storage->triangles.reserve(targetMesh.faces.size() * 2u);

        std::vector<MeshTriangleIndices> triangles;
        for (size_t faceIndex = 0; faceIndex < targetMesh.faces.size(); ++faceIndex) {
            if ((faceIndex & 31u) == 0u && isCancelled && isCancelled()) {
                result.cancelled = true;
                return result;
            }
            if (!request.targetMaterialId.empty() &&
                map.Target().FaceMaterial(faceIndex) != request.targetMaterialId) {
                continue;
            }
            TriangulatePolygon(targetMesh.faces[faceIndex], targetMesh.vertices, triangles);
            for (const MeshTriangleIndices& triangle : triangles) {
                RasterTriangle raster;
                raster.faceIndex = faceIndex;
                raster.vertices = triangle;
                const bool useNativeTarget = request.targetUse && !request.targetUse->filePropertyPath.empty();
                if (!(useNativeTarget
                        ? NativeTextureCoordinates(*request.targetUse, targetMesh, faceIndex, triangle, raster.uv)
                        : (targetUvSet && TriangleUv(targetMesh, *targetUvSet, faceIndex, triangle, raster.uv)))) {
                    continue;
                }
                for (size_t corner = 0; corner < 3u; ++corner) {
                    raster.world[corner] =
                        map.SolvedTargetPositions()[static_cast<size_t>(triangle[corner])];
                }
                const float minimumU = std::min({raster.uv[0].x, raster.uv[1].x, raster.uv[2].x});
                const float maximumU = std::max({raster.uv[0].x, raster.uv[1].x, raster.uv[2].x});
                const float minimumV = std::min({raster.uv[0].y, raster.uv[1].y, raster.uv[2].y});
                const float maximumV = std::max({raster.uv[0].y, raster.uv[1].y, raster.uv[2].y});
                raster.normal = (raster.world[1] - raster.world[0]).Cross(
                    raster.world[2] - raster.world[0]);
                raster.normal = raster.normal.LengthSq() > 1.0e-12f
                    ? SafeNormalize(raster.normal) : Vec3{0.0f, 1.0f, 0.0f};
                raster.hasNormals = TriangleWorldNormals(
                    targetMesh, targetNormalSet, faceIndex, triangle,
                    targetNormalToWorld, raster.worldNormals);
                if (raster.hasNormals) {
                    std::array<Vec3, 3> originalWorld;
                    for (size_t corner = 0; corner < 3u; ++corner) {
                        originalWorld[corner] = map.TargetLocalToSolve().TransformPoint(
                            PositionAt(targetMesh, triangle[corner]));
                    }
                    const Vec3 originalGeometric = GeometricNormal(originalWorld);
                    TangentFrame originalFrame, solvedFrame;
                    const bool hasFrames =
                        BuildTangentFrame(originalWorld, raster.uv, originalGeometric, originalFrame) &&
                        BuildTangentFrame(raster.world, raster.uv, raster.normal, solvedFrame);
                    for (Vec3& normal : raster.worldNormals) {
                        normal = hasFrames
                            ? solvedFrame.tangent * normal.Dot(originalFrame.tangent) +
                              solvedFrame.bitangent * normal.Dot(originalFrame.bitangent) +
                              solvedFrame.normal * normal.Dot(originalFrame.normal)
                            : RotateBetweenNormals(normal, originalGeometric, raster.normal);
                        if (normal.LengthSq() > 1.0e-12f) normal = SafeNormalize(normal);
                    }
                }
                const auto addRaster = [&](RasterTriangle copy) {
                    const float minU = std::min({copy.uv[0].x, copy.uv[1].x, copy.uv[2].x});
                    const float maxU = std::max({copy.uv[0].x, copy.uv[1].x, copy.uv[2].x});
                    const float minV = std::min({copy.uv[0].y, copy.uv[1].y, copy.uv[2].y});
                    const float maxV = std::max({copy.uv[0].y, copy.uv[1].y, copy.uv[2].y});
                    copy.x0 = std::clamp(static_cast<int>(std::floor(minU * request.width)), 0, request.width - 1);
                    copy.x1 = std::clamp(static_cast<int>(std::ceil(maxU * request.width)) - 1, 0, request.width - 1);
                    copy.y0 = std::clamp(static_cast<int>(std::floor((1.0f - maxV) * request.height)), 0, request.height - 1);
                    copy.y1 = std::clamp(static_cast<int>(std::ceil((1.0f - minV) * request.height)) - 1, 0, request.height - 1);
                    if (copy.x0 <= copy.x1 && copy.y0 <= copy.y1)
                        storage->triangles.push_back(std::move(copy));
                };
                if (!useNativeTarget) {
                    addRaster(std::move(raster));
                } else {
                    const auto& use = *request.targetUse;
                    const bool wrapU = use.wrapS != "black" && use.wrapS != "clamp";
                    const bool wrapV = use.wrapT != "black" && use.wrapT != "clamp";
                    const int firstU = wrapU ? static_cast<int>(std::floor(minimumU)) : 0;
                    const int lastU = wrapU ? static_cast<int>(std::floor(maximumU)) : 0;
                    const int firstV = wrapV ? static_cast<int>(std::floor(minimumV)) : 0;
                    const int lastV = wrapV ? static_cast<int>(std::floor(maximumV)) : 0;
                    if (static_cast<int64_t>(lastU - firstU + 1) * (lastV - firstV + 1) > 4096) {
                        result.error = "The target coordinate span exceeds the texture transfer raster budget.";
                        return result;
                    }
                    for (int v = firstV; v <= lastV; ++v) {
                        for (int u = firstU; u <= lastU; ++u) {
                            auto copy = raster;
                            for (auto& uv : copy.uv) {
                                uv = {uv.x - static_cast<float>(u), uv.y - static_cast<float>(v)};
                                if (use.wrapS == "mirror" && u % 2 != 0) uv.x = 1.0f - uv.x;
                                if (use.wrapT == "mirror" && v % 2 != 0) uv.y = 1.0f - uv.y;
                            }
                            addRaster(std::move(copy));
                        }
                    }
                }
            }
        }
        if (reportProgress) reportProgress(0.05f, "Preparing texture correspondence atlas");

        std::vector<std::vector<uint32_t>> tileTriangles(static_cast<size_t>(tileCount));
        for (uint32_t triangleIndex = 0; triangleIndex < storage->triangles.size(); ++triangleIndex) {
            const RasterTriangle& triangle = storage->triangles[triangleIndex];
            const int firstTileX = triangle.x0 / kTextureRasterTileSize;
            const int lastTileX = triangle.x1 / kTextureRasterTileSize;
            const int firstTileY = triangle.y0 / kTextureRasterTileSize;
            const int lastTileY = triangle.y1 / kTextureRasterTileSize;
            for (int tileY = firstTileY; tileY <= lastTileY; ++tileY) {
                for (int tileX = firstTileX; tileX <= lastTileX; ++tileX) {
                    tileTriangles[static_cast<size_t>(tileY * storage->tilesX + tileX)]
                        .push_back(triangleIndex);
                }
            }
        }

        storage->samplesByTile.resize(static_cast<size_t>(tileCount));
        std::vector<size_t> queryCounts(static_cast<size_t>(tileCount), 0u);
        cancelled.store(false, std::memory_order_relaxed);
        std::atomic<int> completedTiles{0};
        std::atomic<int> lastReportedPercent{-1};
        std::mutex progressMutex;
        ParallelForRanges(tileCount, 1, [&](int begin, int end) {
            for (int tileIndex = begin; tileIndex < end; ++tileIndex) {
                if (cancelled.load(std::memory_order_relaxed)) return;
                if (isCancelled && isCancelled()) {
                    cancelled.store(true, std::memory_order_relaxed);
                    return;
                }
                const int tileX = tileIndex % storage->tilesX;
                const int tileY = tileIndex / storage->tilesX;
                const int tileX0 = tileX * kTextureRasterTileSize;
                const int tileY0 = tileY * kTextureRasterTileSize;
                const int tileX1 = std::min(request.width - 1, tileX0 + kTextureRasterTileSize - 1);
                const int tileY1 = std::min(request.height - 1, tileY0 + kTextureRasterTileSize - 1);
                std::vector<AtlasSample>& samples = storage->samplesByTile[static_cast<size_t>(tileIndex)];
                size_t queryCount = 0u;
                for (uint32_t triangleIndex : tileTriangles[static_cast<size_t>(tileIndex)]) {
                    const RasterTriangle& triangle = storage->triangles[triangleIndex];
                    const int y0 = std::max(tileY0, triangle.y0);
                    const int y1 = std::min(tileY1, triangle.y1);
                    const int x0 = std::max(tileX0, triangle.x0);
                    const int x1 = std::min(tileX1, triangle.x1);
                    for (int y = y0; y <= y1; ++y) {
                        for (int x = x0; x <= x1; ++x) {
                            const Vec2 targetUv{
                                (static_cast<float>(x) + 0.5f) / static_cast<float>(request.width),
                                1.0f - (static_cast<float>(y) + 0.5f) / static_cast<float>(request.height)};
                            const auto barycentric = Barycentric2D(
                                targetUv, triangle.uv[0], triangle.uv[1], triangle.uv[2]);
                            if (!barycentric) continue;
                            const size_t pixel = static_cast<size_t>(y) * static_cast<size_t>(request.width) +
                                                 static_cast<size_t>(x);
                            storage->occupied[pixel] = 1u;
                            const Vec3 point =
                                triangle.world[0] * barycentric->x +
                                triangle.world[1] * barycentric->y +
                                triangle.world[2] * barycentric->z;
                            ++queryCount;
                            const TransferSurfaceSample sample = map.QueryTargetPoint(point, triangle.normal);
                            if (sample.accepted) {
                                samples.push_back({
                                    static_cast<uint32_t>(pixel),
                                    triangleIndex,
                                    sample.sourceDenseTriangle,
                                    sample.barycentric,
                                });
                            }
                        }
                    }
                }
                queryCounts[static_cast<size_t>(tileIndex)] = queryCount;
                const int done = completedTiles.fetch_add(1, std::memory_order_relaxed) + 1;
                ReportTileProgress(done, tileCount, 0.05f, 0.7f,
                                   "Building texture correspondence atlas",
                                   lastReportedPercent, progressMutex, reportProgress);
            }
        });
        if (cancelled.load(std::memory_order_relaxed)) {
            result.cancelled = true;
            return result;
        }
        storage->occupiedTexelCount = static_cast<size_t>(
            std::count(storage->occupied.begin(), storage->occupied.end(), static_cast<uint8_t>(1u)));
        storage->correspondenceQueryCount =
            std::accumulate(queryCounts.begin(), queryCounts.end(), size_t{0});
        auto builtAtlas = std::make_shared<TransferTextureCorrespondenceAtlas>();
        builtAtlas->storage = std::move(storage);
        atlas = std::move(builtAtlas);
    }

    result.correspondenceAtlas = atlas;
    const auto& atlasStorage = *atlas->storage;
    result.stage.occupiedTexelCount = atlasStorage.occupiedTexelCount;
    if (result.stage.occupiedTexelCount == 0u) {
        result.error = "The selected target UV set has no rasterizable texels.";
        return result;
    }

    std::vector<uint8_t> mapped(pixelCount, 0u);
    const int tileCount = atlasStorage.tilesX * atlasStorage.tilesY;
    std::vector<size_t> tangentFrameRejectedByTile(static_cast<size_t>(tileCount), 0u);
    cancelled.store(false, std::memory_order_relaxed);
    std::atomic<int> completedTiles{0};
    std::atomic<int> lastReportedPercent{-1};
    std::mutex progressMutex;

    ParallelForRanges(tileCount, 1, [&](int begin, int end) {
        for (int tileIndex = begin; tileIndex < end; ++tileIndex) {
            if (cancelled.load(std::memory_order_relaxed)) return;
            if (isCancelled && isCancelled()) {
                cancelled.store(true, std::memory_order_relaxed);
                return;
            }
            size_t rejected = 0u;
            for (const AtlasSample& atlasSample : atlasStorage.samplesByTile[static_cast<size_t>(tileIndex)]) {
                TransferSurfaceSample sample;
                sample.accepted = true;
                sample.sourceDenseTriangle = atlasSample.sourceTriangle;
                sample.barycentric = atlasSample.sourceBarycentric;
                const TransferTextureSource* source =
                    (sample.sourceDenseTriangle >= 0 &&
                     static_cast<size_t>(sample.sourceDenseTriangle) < sourceTextures.size())
                        ? sourceTextures[static_cast<size_t>(sample.sourceDenseTriangle)]
                        : nullptr;
                if (!source || atlasSample.targetTriangle >= atlasStorage.triangles.size())
                    continue;
                const RasterTriangle& triangle = atlasStorage.triangles[atlasSample.targetTriangle];
                const int x = static_cast<int>(atlasSample.pixel % static_cast<uint32_t>(request.width));
                const int y = static_cast<int>(atlasSample.pixel / static_cast<uint32_t>(request.width));
                const Vec2 targetUv{
                    (static_cast<float>(x) + 0.5f) / static_cast<float>(request.width),
                    1.0f - (static_cast<float>(y) + 0.5f) / static_cast<float>(request.height)};
                const auto targetBarycentric = Barycentric2D(
                    targetUv, triangle.uv[0], triangle.uv[1], triangle.uv[2]);
                if (!targetBarycentric) continue;
                if (request.channel == TransferTextureChannel::Normal) {
                    if (!WriteNormalSample(
                            result.stage.image, atlasSample.pixel, request,
                            *source, sourceUvTriangles, sourceNormalTriangles,
                            sample, *targetBarycentric, triangle.uv,
                            triangle.world, triangle.worldNormals,
                            triangle.hasNormals, triangle.normal)) {
                        ++rejected;
                        continue;
                    }
                } else {
                    Vec2 sourceUv{};
                    if (!SourceUv(sourceUvTriangles, sample, sourceUv))
                        continue;
                    WriteSample(result.stage.image, atlasSample.pixel, request, *source, sourceUv);
                }
                mapped[atlasSample.pixel] = 1u;
            }
            tangentFrameRejectedByTile[static_cast<size_t>(tileIndex)] = rejected;
            const int done = completedTiles.fetch_add(1, std::memory_order_relaxed) + 1;
            ReportTileProgress(done, tileCount, 0.7f, 0.95f,
                               "Sampling transferred texture",
                               lastReportedPercent, progressMutex, reportProgress);
        }
    });
    if (cancelled.load(std::memory_order_relaxed)) {
        result.cancelled = true;
        return result;
    }

    const size_t tangentFrameRejectedTexels = std::accumulate(
        tangentFrameRejectedByTile.begin(), tangentFrameRejectedByTile.end(), size_t{0});
    result.stage.transferredTexelCount = static_cast<size_t>(
        std::count(mapped.begin(), mapped.end(), static_cast<uint8_t>(1u)));
    if (result.stage.transferredTexelCount == 0u) {
        result.error = "Texture transfer found no accepted target correspondence.";
        return result;
    }
    result.stage.coverage =
        static_cast<float>(result.stage.transferredTexelCount) /
        static_cast<float>(result.stage.occupiedTexelCount);
    if (result.stage.transferredTexelCount < result.stage.occupiedTexelCount) {
        result.stage.warnings.push_back(
            std::to_string(result.stage.occupiedTexelCount - result.stage.transferredTexelCount) +
            " occupied target texels retained their prior or default value.");
    }
    if (tangentFrameRejectedTexels != 0u) {
        result.stage.warnings.push_back(
            std::to_string(tangentFrameRejectedTexels) +
            " normal texels retained their prior or neutral value because a source or target tangent frame was degenerate.");
    }
    if (reportProgress) reportProgress(0.96f, "Padding transferred texture");
    PadMappedPixels(result.stage.image, mapped, atlasStorage.occupied,
                    request.paddingPixels, isCancelled, result.cancelled);
    if (result.cancelled) return result;

    if (request.targetUse) {
        const auto& use = *request.targetUse;
        const auto channels = MaterialTextureTargetStorageChannels(use);
        for (size_t lane = 0; lane < 4u; ++lane) {
            if (channels[lane] && use.imageScale[lane] == 0.0f) {
                result.error = "A zero texture scale prevents writing this target channel. Replace its source before transfer.";
                return result;
            }
        }
        const auto original = MakeFallback(request, isCancelled, result.cancelled);
        if (result.cancelled) return result;
        for (size_t pixel = 0; pixel < pixelCount; ++pixel) {
            const size_t offset = pixel * 4u;
            std::array<uint8_t, 4> semantic;
            std::copy_n(result.stage.image.rgba8.begin() + static_cast<std::ptrdiff_t>(offset),
                        4u, semantic.begin());
            for (size_t lane = 0; lane < 4u; ++lane) {
                if (!channels[lane] || !mapped[pixel]) {
                    result.stage.image.rgba8[offset + lane] = original.rgba8[offset + lane];
                    continue;
                }
                const size_t sourceLane = (use.output == "rgb" || use.output.empty()) ? lane : size_t{0};
                float value = semantic[sourceLane] / 255.0f;
                if (request.channel == TransferTextureChannel::Albedo)
                    value = SrgbToLinear(value);
                else if (request.channel == TransferTextureChannel::Normal)
                    value = value * 2.0f - 1.0f;
                value = (value - use.imageBias[lane]) / use.imageScale[lane];
                if (use.colorPolicy != TransferTextureColorPolicy::RawLinear && lane < 3u)
                    value = LinearToSrgb(value);
                result.stage.image.rgba8[offset + lane] = ToByte(value);
            }
        }
    }

    if (reportProgress) reportProgress(1.0f, "Texture transfer staged");
    return result;
}

} // namespace clay::transfer
