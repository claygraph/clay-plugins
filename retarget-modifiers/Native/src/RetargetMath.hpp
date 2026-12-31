/**
 * @file RetargetMath.hpp
 * @brief Retarget calibration helpers and prepared joint chains built on
 *        clay::ext::math (Host ABI 1.0) for clay.retarget.modifiers.
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

namespace clay::ext::retarget_modifiers {

using clay::ext::Quat;
using clay::ext::Transform;
using clay::ext::Vec3;

inline bool IsFinite(float v) noexcept { return std::isfinite(v); }
inline bool IsFinite(double v) noexcept { return std::isfinite(v); }

inline bool IsFinite(Vec3 v) noexcept {
    return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
}

inline bool IsFinite(Quat v) noexcept {
    return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z) && IsFinite(v.w);
}

inline bool IsFinite(const Transform& v) noexcept {
    return IsFinite(v.position) && IsFinite(v.rotation) && IsFinite(v.scale);
}

inline Vec3 Rotate(Quat q, Vec3 value) noexcept {
    return q.Rotate(value);
}

inline Transform CombineTransforms(const Transform& parent,
                                   const Transform& child) noexcept {
    return parent.Compose(child);
}

inline Transform ToLocalTransform(const Transform& parent,
                                  const Transform& object) noexcept {
    const Quat inverse = parent.rotation.Normalized().Conjugate();
    Transform result;
    result.position =
        inverse.Rotate(object.position - parent.position) / parent.scale;
    result.rotation = (inverse * object.rotation).Normalized();
    result.scale = object.scale / parent.scale;
    return result;
}

inline Transform BlendTransforms(const Transform& a,
                                 const Transform& b,
                                 float t) noexcept {
    return Transform::Blend(a, b, t);
}

inline bool RetargetScaleCollapsed(Vec3 scale) noexcept {
    return scale.x == 0.0f || scale.y == 0.0f || scale.z == 0.0f;
}

inline Transform RetargetLocalTransform(const Transform& parent,
                                        const Transform& object,
                                        const Transform& fallback = {}) noexcept {
    const Quat inverse = parent.rotation.Conjugate();
    const Vec3 position = inverse.Rotate(object.position - parent.position);
    const auto divide = [](float value, float scale, float fallbackValue) {
        if (scale == 0.0f) return fallbackValue;
        const float quotient = value / scale;
        return std::isfinite(quotient) ? quotient : fallbackValue;
    };
    return {{divide(position.x, parent.scale.x, fallback.position.x),
             divide(position.y, parent.scale.y, fallback.position.y),
             divide(position.z, parent.scale.z, fallback.position.z)},
            (inverse * object.rotation).Normalized(),
            {divide(object.scale.x, parent.scale.x, fallback.scale.x),
             divide(object.scale.y, parent.scale.y, fallback.scale.y),
             divide(object.scale.z, parent.scale.z, fallback.scale.z)}};
}

inline bool ValidateRotation(Quat rotation, Quat& out, std::string& error) {
    if (!IsFinite(rotation)) {
        error = "Rotation must be finite.";
        return false;
    }
    const float magnitude = std::max({std::abs(rotation.x), std::abs(rotation.y),
                                      std::abs(rotation.z), std::abs(rotation.w)});
    if (magnitude == 0.0f) {
        error = "Rotation must be nonzero.";
        return false;
    }
    out = Quat{rotation.x / magnitude, rotation.y / magnitude,
               rotation.z / magnitude, rotation.w / magnitude}.Normalized();
    return true;
}

inline bool ValidateStrength(float strength, std::string& error) {
    if (!std::isfinite(strength) || strength < 0.0f || strength > 1.0f) {
        error = "Modifier strength must be between zero and one.";
        return false;
    }
    return true;
}

// Binary layout parity checks against clay_types.h C11 types.
static_assert(std::is_standard_layout_v<Vec3> && sizeof(Vec3) == sizeof(ClayVec3));
static_assert(std::is_standard_layout_v<Quat> && sizeof(Quat) == sizeof(ClayQuat));
static_assert(std::is_standard_layout_v<Transform> && sizeof(Transform) == sizeof(ClayTransform));

inline Vec3 ToVec3(ClayVec3 v) noexcept { return Vec3(v); }
inline Quat ToQuat(ClayQuat q) noexcept { return Quat(q); }
inline ClayTransform ToClayTransform(const Transform& t) noexcept {
    return static_cast<ClayTransform>(t);
}

inline std::span<const Transform> AsTransforms(std::span<const ClayTransform> s) noexcept {
    return {reinterpret_cast<const Transform*>(s.data()), s.size()};
}
inline std::span<Transform> AsMutableTransforms(std::span<ClayTransform> s) noexcept {
    return {reinterpret_cast<Transform*>(s.data()), s.size()};
}
inline std::span<const ClayTransform> AsClayTransforms(std::span<const Transform> s) noexcept {
    return {reinterpret_cast<const ClayTransform*>(s.data()), s.size()};
}
inline std::span<ClayTransform> AsMutableClayTransforms(std::span<Transform> s) noexcept {
    return {reinterpret_cast<ClayTransform*>(s.data()), s.size()};
}
inline std::span<const ClayVec3> AsClayVec3s(std::span<const Vec3> s) noexcept {
    return {reinterpret_cast<const ClayVec3*>(s.data()), s.size()};
}

inline bool IsJointIgnored(std::span<const ClayBool> ignored, int32_t joint) noexcept {
    return joint >= 0 && static_cast<size_t>(joint) < ignored.size() && ignored[static_cast<size_t>(joint)] != CLAY_FALSE;
}

inline std::span<const Transform> ResolveCommonRest(
    std::span<const int32_t> parents,
    std::span<const Transform> restLocal,
    Quat commonRot,
    std::span<const ClayTransform> restWorldHint,
    std::vector<Transform>& scratch) {
    if (restWorldHint.size() == restLocal.size() && !restWorldHint.empty())
        return AsTransforms(restWorldHint);
    scratch.resize(restLocal.size());
    Transform commonFrame;
    commonFrame.rotation = commonRot.Normalized();
    for (size_t i = 0; i < restLocal.size(); ++i) {
        const int32_t p = (i < parents.size()) ? parents[i] : -1;
        const Transform& parentTf = (p >= 0 && static_cast<size_t>(p) < i)
            ? scratch[static_cast<size_t>(p)]
            : commonFrame;
        scratch[i] = CombineTransforms(parentTf, restLocal[i]);
    }
    return scratch;
}

inline Quat ParentRestRotation(std::span<const int32_t> parents,
                               std::span<const Transform> commonRest,
                               Quat commonRot,
                               int32_t joint) noexcept {
    const int32_t parent = parents[static_cast<size_t>(joint)];
    return parent < 0 ? commonRot : commonRest[static_cast<size_t>(parent)].rotation;
}

inline Transform CommonPose(std::span<const int32_t> parents,
                            Quat commonRot,
                            std::span<const Transform> pose,
                            int32_t joint) noexcept {
    Transform commonFrame;
    commonFrame.rotation = commonRot;
    if (joint < 0) return commonFrame;
    Transform result = pose[static_cast<size_t>(joint)];
    for (int32_t p = parents[static_cast<size_t>(joint)]; p >= 0; p = parents[static_cast<size_t>(p)])
        result = CombineTransforms(pose[static_cast<size_t>(p)], result);
    return CombineTransforms(commonFrame, result);
}

inline Transform ObjectPose(std::span<const int32_t> parents,
                            std::span<const Transform> pose,
                            int32_t joint) noexcept {
    Transform result;
    for (int32_t i = joint; i >= 0; i = parents[static_cast<size_t>(i)])
        result = CombineTransforms(pose[static_cast<size_t>(i)], result);
    return result;
}

inline void ComputeMinMaxCommonRestY(std::span<const Transform> commonRest,
                                     float& minY,
                                     float& maxY) noexcept {
    minY = std::numeric_limits<float>::infinity();
    maxY = -minY;
    for (const auto& t : commonRest) {
        minY = std::min(minY, t.position.y);
        maxY = std::max(maxY, t.position.y);
    }
}

// Numeric adapter for a physical, parent-first joint chain (clean-room port).
class PreparedJointChain {
public:
    bool Init(std::span<const int32_t> joints,
              std::span<const int32_t> parents,
              std::span<const uint8_t> ignoredMask,
              std::string& error) {
        joints_.assign(joints.begin(), joints.end());
        ignored_.clear();
        active_.clear();
        solve_.clear();
        identity_ = false;
        if (joints_.empty()) {
            error = "A joint chain cannot be empty.";
            return false;
        }
        ignored_.reserve(joints_.size());
        active_.reserve(joints_.size());
        for (size_t i = 0; i < joints_.size(); ++i) {
            const int32_t j = joints_[i];
            if (j < 0 || static_cast<size_t>(j) >= parents.size() ||
                (i > 0 && parents[static_cast<size_t>(j)] != joints_[i - 1])) {
                error = "Physical joint chains must be contiguous and parent-first.";
                return false;
            }
            const bool ign = IsJointIgnored(ignoredMask, j);
            ignored_.push_back(ign ? 1u : 0u);
            if (!ign) active_.push_back(i);
        }
        identity_ = active_.size() == joints_.size();
        solve_ = active_;
        if (!active_.empty() && solve_.back() != joints_.size() - 1u)
            solve_.push_back(joints_.size() - 1u);
        return true;
    }

    const std::vector<size_t>& ActiveOffsets() const noexcept { return active_; }
    const std::vector<size_t>& SolveOffsets() const noexcept { return solve_; }
    const std::vector<int32_t>& Joints() const noexcept { return joints_; }
    bool IsIgnoredOffset(size_t offset) const noexcept { return ignored_[offset] != 0u; }

    void Pack(std::span<const Transform> physical, std::span<Transform> compact) const noexcept {
        if (identity_) {
            std::copy(physical.begin(), physical.end(), compact.begin());
            return;
        }
        Transform accumulated;
        size_t next = 0u;
        for (size_t i = 0; i < physical.size() && next < solve_.size(); ++i) {
            accumulated = CombineTransforms(accumulated, physical[i]);
            if (i == solve_[next]) {
                compact[next++] = accumulated;
                accumulated = Transform{};
            }
        }
    }

    void Expand(std::span<const Transform> compact,
                std::span<const Transform> baseline,
                std::span<Transform> physical) const noexcept {
        if (identity_) {
            std::copy(compact.begin(), compact.end(), physical.begin());
            return;
        }
        Transform parent, solvedParent;
        size_t next = 0u;
        for (size_t i = 0; i < physical.size(); ++i) {
            Transform local = baseline[i];
            if (next < solve_.size() && i == solve_[next]) {
                solvedParent = CombineTransforms(solvedParent, compact[next++]);
                local = ToLocalTransform(parent, solvedParent);
                if (ignored_[i] != 0u) local.rotation = baseline[i].rotation;
            }
            physical[i] = local;
            parent = CombineTransforms(parent, local);
        }
    }

private:
    bool identity_ = false;
    std::vector<int32_t> joints_;
    std::vector<uint8_t> ignored_;
    std::vector<size_t> active_, solve_;
};

} // namespace clay::ext::retarget_modifiers
