#include "SkinBounds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <vector>

namespace clay_skin {
namespace {

constexpr ClayBBox3 EmptyBox() noexcept {
    return {{1e10f, 1e10f, 1e10f}, {-1e10f, -1e10f, -1e10f}};
}

constexpr ClayMat4 IdentityMat4() noexcept {
    return {{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    }};
}

bool IsValidBox(const ClayBBox3& b) noexcept {
    return b.min.x <= b.max.x;
}

bool IsFiniteVec(ClayVec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool Finite(const ClayBBox3& b) noexcept {
    const ClayVec3 center{
        (b.min.x + b.max.x) * 0.5f,
        (b.min.y + b.max.y) * 0.5f,
        (b.min.z + b.max.z) * 0.5f,
    };
    const ClayVec3 size = IsValidBox(b)
        ? ClayVec3{b.max.x - b.min.x, b.max.y - b.min.y, b.max.z - b.min.z}
        : ClayVec3{0.0f, 0.0f, 0.0f};
    return b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z &&
           IsFiniteVec(b.min) && IsFiniteVec(b.max) &&
           IsFiniteVec(center) && IsFiniteVec(size);
}

ClayBBox3 MergePoint(const ClayBBox3& b, ClayVec3 p) noexcept {
    if (!IsValidBox(b))
        return {p, p};
    return {
        {std::min(b.min.x, p.x), std::min(b.min.y, p.y), std::min(b.min.z, p.z)},
        {std::max(b.max.x, p.x), std::max(b.max.y, p.y), std::max(b.max.z, p.z)},
    };
}

ClayBBox3 MergeBox(const ClayBBox3& a, const ClayBBox3& b) noexcept {
    if (!IsValidBox(b)) return a;
    if (!IsValidBox(a)) return b;
    return {
        {std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)},
        {std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y), std::max(a.max.z, b.max.z)},
    };
}

float Outward(double v, bool upper) noexcept {
    return std::nextafter(
        static_cast<float>(v),
        upper ? std::numeric_limits<float>::infinity()
              : -std::numeric_limits<float>::infinity());
}

ClayBBox3 Intervals(const std::array<double, 3>& lo, const std::array<double, 3>& hi) noexcept {
    const ClayBBox3 b{
        {Outward(lo[0], false), Outward(lo[1], false), Outward(lo[2], false)},
        {Outward(hi[0], true), Outward(hi[1], true), Outward(hi[2], true)},
    };
    return Finite(b) ? b : EmptyBox();
}

bool Affine(const ClayMat4& m) noexcept {
    for (size_t i = 0; i < 16; ++i) {
        if (!std::isfinite(m.m[i]))
            return false;
    }
    return m.m[3] == 0.0f && m.m[7] == 0.0f && m.m[11] == 0.0f && m.m[15] == 1.0f;
}

ClayBBox3 TransformBox(const ClayBBox3& b, const ClayMat4& m) noexcept {
    if (!Finite(b) || !Affine(m))
        return EmptyBox();
    const double low[]{b.min.x, b.min.y, b.min.z};
    const double high[]{b.max.x, b.max.y, b.max.z};
    std::array<double, 3> lo{}, hi{};
    for (size_t r = 0; r < 3; ++r) {
        lo[r] = hi[r] = m.m[12 + r];
        double magnitude = std::abs(lo[r]);
        for (size_t c = 0; c < 3; ++c) {
            const double a = m.m[4 * c + r] * low[c];
            const double z = m.m[4 * c + r] * high[c];
            lo[r] += std::min(a, z);
            hi[r] += std::max(a, z);
            magnitude += std::max(std::abs(a), std::abs(z));
        }
        if (magnitude > static_cast<double>(std::numeric_limits<float>::max()) /
            (1.0 + 16.0 * static_cast<double>(std::numeric_limits<float>::epsilon()))) {
            return EmptyBox();
        }
        const double err = magnitude * (16.0 * static_cast<double>(std::numeric_limits<float>::epsilon()));
        lo[r] -= err;
        hi[r] += err;
    }
    return Intervals(lo, hi);
}

ClayBBox3 TransformPosition(const ClayBBox3& bounds, ClayMat4 matrix) noexcept {
    // Skinning takes .xyz after the joint and mesh transforms. Only the
    // geom-bind transform passes its homogeneous output to another matrix.
    matrix.m[3] = matrix.m[7] = matrix.m[11] = 0.0f;
    matrix.m[15] = 1.0f;
    return TransformBox(bounds, matrix);
}

ClayBBox3 ScaleBox(const ClayBBox3& b, double low, double high, uint64_t terms = 1) noexcept {
    if (!Finite(b) || !std::isfinite(low) || !std::isfinite(high) || low > high ||
        static_cast<double>(terms) * static_cast<double>(std::numeric_limits<float>::epsilon()) > 0.125) {
        return EmptyBox();
    }
    const double a[]{b.min.x, b.min.y, b.min.z};
    const double z[]{b.max.x, b.max.y, b.max.z};
    std::array<double, 3> lo{}, hi{};
    for (size_t i = 0; i < 3; ++i) {
        const std::array<double, 4> values{a[i] * low, a[i] * high, z[i] * low, z[i] * high};
        const double err = std::max(std::abs(a[i]), std::abs(z[i])) *
            std::max(std::abs(low), std::abs(high)) *
            (8.0 * static_cast<double>(terms + 1u) * static_cast<double>(std::numeric_limits<float>::epsilon()));
        lo[i] = *std::min_element(values.begin(), values.end()) - err;
        hi[i] = *std::max_element(values.begin(), values.end()) + err;
    }
    return Intervals(lo, hi);
}

template <typename T>
bool ReadElement(std::span<const ClayDeformerPayloadSlice> payloads,
                 uint64_t index,
                 size_t element,
                 T& out) noexcept {
    if (index == CLAY_INVALID_INDEX64 || index >= payloads.size())
        return false;
    const ClayDeformerPayloadSlice& p = payloads[static_cast<size_t>(index)];
    if (!p.data || element >= static_cast<size_t>(p.size) / sizeof(T))
        return false;
    std::memcpy(&out, p.data + element * sizeof(T), sizeof(T));
    return true;
}

class SkinBoundsEvaluator final : public clay::ext::BoundsEvaluator {
public:
    struct Joint {
        int32_t skeletonIndex = -1;
        ClayBBox3 bind = EmptyBox();
    };

    std::vector<Joint> joints;
    ClayBBox3 unskinned = EmptyBox();
    ClayMat4 geomBind = IdentityMat4();
    uint64_t transforms = CLAY_INVALID_INDEX64;
    uint64_t meshFromSkeleton = CLAY_INVALID_INDEX64;
    double minimumSum = std::numeric_limits<double>::infinity();
    double maximumSum = 0.0;
    uint32_t influenceCount = 0;
    bool sourceInput = false;
    bool hasUnskinned = false;

    bool Evaluate(const ClayBBox3& input,
                  std::span<const ClayDeformerPayloadSlice> payloads,
                  ClayBBox3& outBounds,
                  uint64_t& outWorkItems) const override {
        if (!Finite(input))
            return false;
        if (joints.empty()) {
            outBounds = input;
            outWorkItems = 1u;
            return true;
        }
        ClayMat4 toMesh{};
        if (!ReadElement(payloads, meshFromSkeleton, 0u, toMesh))
            return false;
        const ClayBBox3 bindInput = sourceInput ? EmptyBox() : TransformBox(input, geomBind);
        if (!sourceInput && !Finite(bindInput))
            return false;

        ClayBBox3 posed = EmptyBox();
        for (const auto& joint : joints) {
            ClayMat4 transform = IdentityMat4();
            // Unmapped palette entries intentionally use the shader's identity.
            if (joint.skeletonIndex >= 0 && transforms < payloads.size() &&
                static_cast<size_t>(joint.skeletonIndex) <
                    static_cast<size_t>(payloads[static_cast<size_t>(transforms)].size) / sizeof(ClayMat4) &&
                !ReadElement(payloads, transforms, static_cast<size_t>(joint.skeletonIndex), transform)) {
                return false;
            }
            const ClayBBox3 bound = TransformPosition(sourceInput ? joint.bind : bindInput, transform);
            if (!Finite(bound))
                return false;
            posed = MergeBox(posed, bound);
        }
        // The kernel does not normalize positive weights. Their sum scales a
        // convex combination of the joint envelopes, before meshFromSkeleton.
        posed = TransformPosition(ScaleBox(posed, minimumSum, maximumSum, influenceCount), toMesh);
        if (!Finite(posed))
            return false;
        if (hasUnskinned)
            posed = MergeBox(posed, sourceInput ? unskinned : input);
        outBounds = posed;
        outWorkItems = static_cast<uint64_t>(joints.size() + 1u);
        return true;
    }
};

} // namespace

std::unique_ptr<clay::ext::BoundsEvaluator> CompileSkinBounds(
    const clay::ext::BoundsCompileHelper& c) {
    auto result = std::make_unique<SkinBoundsEvaluator>();
    const auto payloads = c.Payloads();
    const auto sourcePositions = c.SourcePositions();
    const uint64_t indices = c.FindPayloadIndex(CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, "skel:jointIndices");
    const uint64_t weights = c.FindPayloadIndex(CLAY_DEFORM_STREAM_PRIMVAR_BUFFER, "skel:jointWeights");
    const uint64_t palette = c.FindPayloadIndex(CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "jointPalette");
    result->transforms = c.FindPayloadIndex(CLAY_DEFORM_STREAM_SKELETON_POSE_BUFFER, "jointTransforms");
    result->meshFromSkeleton = c.FindPayloadIndex(CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "meshFromSkeleton");
    result->sourceInput = c.SourceInput();

    const uint64_t influenceIdx = c.FindPayloadIndex(CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "influenceCount");
    const uint64_t geomBindIdx = c.FindPayloadIndex(CLAY_DEFORM_STREAM_COMPONENT_ATTRIBUTE_BUFFER, "geomBindTransform");
    if (!ReadElement(payloads, influenceIdx, 0u, result->influenceCount) ||
        !ReadElement(payloads, geomBindIdx, 0u, result->geomBind) ||
        !Affine(result->geomBind) ||
        palette >= payloads.size() ||
        result->transforms >= payloads.size()) {
        return {};
    }

    const size_t paletteCount =
        static_cast<size_t>(payloads[static_cast<size_t>(palette)].size) / sizeof(int32_t);
    std::vector<ClayBBox3> bounds(paletteCount + 1u, EmptyBox());
    std::vector<uint8_t> used(paletteCount + 1u, 0u);
    const size_t vertexCount = sourcePositions.size() / 3u;

    uint64_t staticWork = 0u;
    struct WorkFlush {
        const clay::ext::BoundsCompileHelper& ctx;
        uint64_t& work;
        ~WorkFlush() noexcept {
            if (work > 0u)
                ctx.AddStaticWork(work);
        }
    } flushGuard{c, staticWork};

    for (size_t v = 0; v < vertexCount; ++v) {
        const ClayVec3 p{
            sourcePositions[3u * v + 0u],
            sourcePositions[3u * v + 1u],
            sourcePositions[3u * v + 2u],
        };
        double sum = 0.0;
        ++staticWork;
        for (uint32_t i = 0; i < result->influenceCount; ++i) {
            int32_t joint = -1;
            float weight = 0.0f;
            const size_t at = v * static_cast<size_t>(result->influenceCount) + i;
            if (!ReadElement(payloads, indices, at, joint) ||
                !ReadElement(payloads, weights, at, weight)) {
                return {};
            }
            ++staticWork;
            if (joint < 0 || !(weight > 1e-5f))
                continue;
            if (!std::isfinite(weight))
                return {};
            // The shader transports this index through float before converting
            // back to int; reject values beyond exact integer representation.
            if (joint > 16777216)
                return {};
            const size_t slot = static_cast<size_t>(joint) < paletteCount
                ? static_cast<size_t>(joint)
                : paletteCount;
            used[slot] = 1u;
            bounds[slot] = MergePoint(bounds[slot], p);
            sum += static_cast<double>(weight);
        }
        if (sum > 1e-5) {
            result->minimumSum = std::min(result->minimumSum, sum);
            result->maximumSum = std::max(result->maximumSum, sum);
        } else {
            result->hasUnskinned = true;
            result->unskinned = MergePoint(result->unskinned, p);
        }
    }

    for (size_t i = 0; i < used.size(); ++i) {
        if (!used[i])
            continue;
        SkinBoundsEvaluator::Joint joint;
        if (i < paletteCount && !ReadElement(payloads, palette, i, joint.skeletonIndex))
            return {};
        joint.bind = TransformBox(bounds[i], result->geomBind);
        if (!Finite(joint.bind))
            return {};
        result->joints.push_back(joint);
    }

    return result;
}

} // namespace clay_skin
