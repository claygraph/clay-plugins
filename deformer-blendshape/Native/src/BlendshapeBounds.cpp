#include "BlendshapeBounds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <vector>

namespace clay_blendshape {
namespace {

constexpr ClayBBox3 EmptyBox() noexcept {
    return {{1e10f, 1e10f, 1e10f}, {-1e10f, -1e10f, -1e10f}};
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

ClayBBox3 AddBox(const ClayBBox3& a, const ClayBBox3& b) noexcept {
    if (!Finite(a) || !Finite(b))
        return EmptyBox();
    const double al[]{a.min.x, a.min.y, a.min.z};
    const double ah[]{a.max.x, a.max.y, a.max.z};
    const double bl[]{b.min.x, b.min.y, b.min.z};
    const double bh[]{b.max.x, b.max.y, b.max.z};
    std::array<double, 3> lo{}, hi{};
    for (size_t i = 0; i < 3; ++i) {
        const double err = (std::max(std::abs(al[i]), std::abs(ah[i])) +
                            std::max(std::abs(bl[i]), std::abs(bh[i]))) *
            (8.0 * static_cast<double>(std::numeric_limits<float>::epsilon()));
        lo[i] = al[i] + bl[i] - err;
        hi[i] = ah[i] + bh[i] + err;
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

class BlendshapeBoundsEvaluator final : public clay::ext::BoundsEvaluator {
public:
    std::vector<ClayBBox3> deltas;
    std::vector<uint32_t> terms;
    std::vector<std::array<double, 3>> magnitudes;
    uint64_t weights = CLAY_INVALID_INDEX64;

    bool Evaluate(const ClayBBox3& input,
                  std::span<const ClayDeformerPayloadSlice> payloads,
                  ClayBBox3& outBounds,
                  uint64_t& outWorkItems) const override {
        if (!Finite(input))
            return false;
        ClayBBox3 bounds = input;
        std::array<double, 3> magnitude{
            std::max(std::abs(static_cast<double>(input.min.x)), std::abs(static_cast<double>(input.max.x))),
            std::max(std::abs(static_cast<double>(input.min.y)), std::abs(static_cast<double>(input.max.y))),
            std::max(std::abs(static_cast<double>(input.min.z)), std::abs(static_cast<double>(input.max.z))),
        };
        uint64_t additions = 1u;
        for (size_t i = 0; i < deltas.size(); ++i) {
            float weight = 0.0f;
            if (!ReadElement(payloads, weights, i, weight) || !std::isfinite(weight))
                return false;
            if (weight == 0.0f)
                continue;
            additions += terms[i];
            for (size_t axis = 0; axis < 3; ++axis) {
                magnitude[axis] += std::abs(static_cast<double>(weight)) * magnitudes[i][axis];
                if (magnitude[axis] > static_cast<double>(std::numeric_limits<float>::max()) /
                    (1.0 + 8.0 * static_cast<double>(additions + 1u) *
                               static_cast<double>(std::numeric_limits<float>::epsilon()))) {
                    return false;
                }
            }
            bounds = AddBox(bounds, ScaleBox(deltas[i], weight, weight, terms[i]));
            if (!Finite(bounds))
                return false;
        }
        outBounds = bounds;
        outWorkItems = static_cast<uint64_t>(deltas.size());
        return true;
    }
};

} // namespace

std::unique_ptr<clay::ext::BoundsEvaluator> CompileBlendshapeBounds(
    const clay::ext::BoundsCompileHelper& c) {
    auto result = std::make_unique<BlendshapeBoundsEvaluator>();
    const auto payloads = c.Payloads();
    const uint64_t ranges = c.FindPayloadIndex(CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, "ranges");
    const uint64_t points = c.FindPayloadIndex(CLAY_DEFORM_STREAM_BLENDSHAPE_DELTAS, "pointDeltas");
    const uint64_t parameters = c.FindPayloadIndex(CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "blendShapeParameters");
    result->weights = c.FindPayloadIndex(CLAY_DEFORM_STREAM_BLENDSHAPE_WEIGHTS, "weights");

    std::array<uint32_t, 4> params{};
    if (!ReadElement(payloads, parameters, 0u, params) ||
        result->weights >= payloads.size() ||
        params[0] != c.SourceVertexCount()) {
        return {};
    }

    const size_t count =
        static_cast<size_t>(payloads[static_cast<size_t>(result->weights)].size) / sizeof(float);
    result->deltas.assign(count, EmptyBox());
    result->terms.assign(count, 0u);
    result->magnitudes.assign(count, std::array<double, 3>{});

    std::vector<ClayBBox3> sums(count, EmptyBox());
    std::vector<std::array<double, 3>> magnitudes(count);
    std::vector<size_t> stamps(count, std::numeric_limits<size_t>::max());
    std::vector<size_t> covered(count, 0u);
    std::vector<uint32_t> terms(count, 0u);
    std::vector<size_t> touched;

    uint64_t staticWork = 0u;
    struct WorkFlush {
        const clay::ext::BoundsCompileHelper& ctx;
        uint64_t& work;
        ~WorkFlush() noexcept {
            if (work > 0u)
                ctx.AddStaticWork(work);
        }
    } flushGuard{c, staticWork};

    for (size_t v = 0; v < params[0]; ++v) {
        std::array<uint32_t, 2> range{};
        if (!ReadElement(payloads, ranges, v, range) ||
            range[0] > params[2] ||
            range[1] > params[2] - range[0]) {
            return {};
        }
        touched.clear();
        ++staticWork;
        for (uint32_t at = range[0]; at < range[0] + range[1]; ++at) {
            std::array<float, 4> d{};
            if (!ReadElement(payloads, points, at, d) ||
                !std::isfinite(d[3]) || d[3] < 0.0f ||
                static_cast<double>(d[3]) + 0.5 >= static_cast<double>(count)) {
                return {};
            }
            const size_t target = static_cast<size_t>(d[3] + 0.5f);
            const ClayVec3 delta{d[0], d[1], d[2]};
            if (!IsFiniteVec(delta))
                return {};
            if (stamps[target] != v) {
                stamps[target] = v;
                sums[target] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
                terms[target] = 0u;
                touched.push_back(target);
                magnitudes[target] = {};
            }
            sums[target] = AddBox(sums[target], {delta, delta});
            if (!Finite(sums[target]))
                return {};
            ++terms[target];
            ++staticWork;
            for (size_t axis = 0; axis < 3; ++axis)
                magnitudes[target][axis] += std::abs(static_cast<double>(d[axis]));
        }
        for (const size_t target : touched) {
            result->deltas[target] = MergeBox(result->deltas[target], sums[target]);
            result->terms[target] = std::max(result->terms[target], terms[target]);
            for (size_t axis = 0; axis < 3; ++axis) {
                result->magnitudes[target][axis] =
                    std::max(result->magnitudes[target][axis], magnitudes[target][axis]);
            }
            ++covered[target];
        }
    }

    // Missing sparse entries contribute zero. Dense translations must not
    // include the old source location merely because zero was a default bound.
    for (size_t i = 0; i < count; ++i) {
        if (covered[i] < params[0] || !Finite(result->deltas[i]))
            result->deltas[i] = MergePoint(result->deltas[i], ClayVec3{0.0f, 0.0f, 0.0f});
    }
    return result;
}

} // namespace clay_blendshape
