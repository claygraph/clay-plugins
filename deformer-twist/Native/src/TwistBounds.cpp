#include "TwistBounds.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace clay_twist {
namespace {

bool IsFiniteVec3(const ClayVec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool IsFiniteBox(const ClayBBox3& b) noexcept {
    return IsFiniteVec3(b.min) && IsFiniteVec3(b.max) &&
           b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z;
}

bool IsAffine(const ClayMat4& m) noexcept {
    for (float v : m.m) {
        if (!std::isfinite(v))
            return false;
    }
    return std::abs(m.m[3]) <= 1e-6f && std::abs(m.m[7]) <= 1e-6f &&
           std::abs(m.m[11]) <= 1e-6f && std::abs(m.m[15] - 1.0f) <= 1e-6f;
}

double ColLength(const ClayMat4& m, int col) noexcept {
    const double x = m.m[col * 4 + 0];
    const double y = m.m[col * 4 + 1];
    const double z = m.m[col * 4 + 2];
    return std::sqrt(x * x + y * y + z * z);
}

ClayMat4 InvertAxis(const ClayMat4& m, double determinant) noexcept {
    const double a = m.m[0], b = m.m[4], c = m.m[8];
    const double d = m.m[1], e = m.m[5], f = m.m[9];
    const double g = m.m[2], h = m.m[6], i = m.m[10];
    const double inv[3][3] = {
        {(e * i - f * h) / determinant, (c * h - b * i) / determinant, (b * f - c * e) / determinant},
        {(f * g - d * i) / determinant, (a * i - c * g) / determinant, (c * d - a * f) / determinant},
        {(d * h - e * g) / determinant, (b * g - a * h) / determinant, (a * e - b * d) / determinant},
    };
    ClayMat4 out{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};
    for (int r = 0; r < 3; ++r) {
        double tx = 0.0;
        for (int col = 0; col < 3; ++col) {
            out.m[col * 4 + r] = static_cast<float>(inv[r][col]);
            tx -= inv[r][col] * static_cast<double>(m.m[12 + col]);
        }
        out.m[12 + r] = static_cast<float>(tx);
    }
    return out;
}

float Outward(double v, bool upper) noexcept {
    return std::nextafter(static_cast<float>(v),
                          upper ? std::numeric_limits<float>::infinity()
                                : -std::numeric_limits<float>::infinity());
}

ClayBBox3 Intervals(const double lo[3], const double hi[3]) noexcept {
    ClayBBox3 box{};
    box.min = {Outward(lo[0], false), Outward(lo[1], false), Outward(lo[2], false)};
    box.max = {Outward(hi[0], true), Outward(hi[1], true), Outward(hi[2], true)};
    return box;
}

ClayBBox3 TransformBox(const ClayBBox3& b, const ClayMat4& m) noexcept {
    double lo[3] = {m.m[12], m.m[13], m.m[14]};
    double hi[3] = {m.m[12], m.m[13], m.m[14]};
    const double bmin[3] = {b.min.x, b.min.y, b.min.z};
    const double bmax[3] = {b.max.x, b.max.y, b.max.z};
    for (int col = 0; col < 3; ++col) {
        for (int r = 0; r < 3; ++r) {
            const double coeff = static_cast<double>(m.m[col * 4 + r]);
            const double p0 = coeff * bmin[col];
            const double p1 = coeff * bmax[col];
            lo[r] += std::min(p0, p1);
            hi[r] += std::max(p0, p1);
        }
    }
    return Intervals(lo, hi);
}

ClayBBox3 MergeBoxes(const ClayBBox3& a, const ClayBBox3& b) noexcept {
    return ClayBBox3{
        {std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)},
        {std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y), std::max(a.max.z, b.max.z)},
    };
}

class TwistBounds final : public clay::ext::BoundsEvaluator {
public:
    TwistBounds(uint64_t axisIdx, uint64_t paramIdx)
        : axis_(axisIdx), parameters_(paramIdx) {}

    bool Evaluate(const ClayBBox3& input,
                  std::span<const ClayDeformerPayloadSlice> payloads,
                  ClayBBox3& outBounds,
                  uint64_t& outWorkItems) const override {
        float angle = 0.0f;
        if (!IsFiniteBox(input) || !ReadPayloadValue(payloads, parameters_, 0, angle) ||
            !std::isfinite(angle)) {
            return false;
        }
        if (std::abs(angle) < 1e-6f) {
            outBounds = input;
            outWorkItems = 1;
            return true;
        }
        ClayMat4 toMesh{};
        if (!ReadPayloadValue(payloads, axis_, 0, toMesh) || !IsAffine(toMesh))
            return false;

        const double determinant =
            double(toMesh.m[0]) * (double(toMesh.m[5]) * toMesh.m[10] - double(toMesh.m[9]) * toMesh.m[6]) +
            double(toMesh.m[4]) * (double(toMesh.m[9]) * toMesh.m[2] - double(toMesh.m[1]) * toMesh.m[10]) +
            double(toMesh.m[8]) * (double(toMesh.m[1]) * toMesh.m[6] - double(toMesh.m[5]) * toMesh.m[2]);
        const double scale = std::max({ColLength(toMesh, 0), ColLength(toMesh, 1), ColLength(toMesh, 2)});
        const double inverseLimit = std::cbrt(double(std::numeric_limits<float>::max()) / 128.0);
        for (float v : toMesh.m) {
            if (std::abs(double(v)) > inverseLimit)
                return false;
        }
        if (std::abs(determinant) <= 1e-6 * scale * scale * scale ||
            std::abs(determinant) < 128.0 * double(std::numeric_limits<float>::min())) {
            return false;
        }

        const ClayMat4 toAxis = InvertAxis(toMesh, determinant);
        ClayBBox3 b = TransformBox(input, toAxis);
        if (!IsFiniteBox(b))
            return false;

        const double maxY = std::max(std::abs(double(b.min.y)), std::abs(double(b.max.y)));
        if (std::abs(double(angle)) * maxY >
            double(std::numeric_limits<float>::max()) / (1.0 + 8.0 * std::numeric_limits<float>::epsilon())) {
            return false;
        }

        const double x = std::max(std::abs(double(b.min.x)), std::abs(double(b.max.x)));
        const double z = std::max(std::abs(double(b.min.z)), std::abs(double(b.max.z)));
        const double radius = std::hypot(x, z);
        const double inverseScale = std::max({ColLength(toAxis, 0), ColLength(toAxis, 1), ColLength(toAxis, 2)});
        const double error = std::max({radius, std::abs(double(b.min.y)), std::abs(double(b.max.y))}) *
            scale * inverseScale * (64.0 * std::numeric_limits<float>::epsilon());
        const double lo[3] = {-radius - error, double(b.min.y) - error, -radius - error};
        const double hi[3] = {radius + error, double(b.max.y) + error, radius + error};
        b = TransformBox(Intervals(lo, hi), toMesh);
        if (!IsFiniteBox(b))
            return false;

        outBounds = MergeBoxes(b, input);
        outWorkItems = 1;
        return true;
    }

private:
    uint64_t axis_ = CLAY_INVALID_INDEX64;
    uint64_t parameters_ = CLAY_INVALID_INDEX64;
};

} // namespace

std::unique_ptr<clay::ext::BoundsEvaluator> CompileTwistBounds(
    const clay::ext::BoundsCompileHelper& helper) {
    return std::make_unique<TwistBounds>(
        helper.FindPayloadIndex(CLAY_DEFORM_STREAM_OBJECT_TRANSFORM_BUFFER, "axisTransform"),
        helper.FindPayloadIndex(CLAY_DEFORM_STREAM_PARAMETER_BLOCK, "twistParameters"));
}

} // namespace clay_twist
