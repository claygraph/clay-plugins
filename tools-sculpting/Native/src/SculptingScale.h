#pragma once

#include "SculptMath.h"
#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace clay::sculpting {

struct SculptingAdaptiveDefaults {
    float sculptStrengthDefault = 0.05f;
    float sculptStrengthMin = 0.001f;
    float sculptStrengthMax = 0.5f;
    float sculptStrengthDragSpeed = 0.001f;
    float sculptStrengthScrollStep = 0.005f;
};

inline double SculptingStageMetersPerUnit(const clay::ext::Scene& scene) noexcept {
    double metersPerUnit = 0.01;
    if (scene.Available()) {
        const auto settings = scene.GetStageSettings(nullptr);
        if (settings.Ok()) {
            metersPerUnit = settings.Value().metersPerUnit;
        }
    }
    if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0) {
        metersPerUnit = 0.01;
    }
    return metersPerUnit;
}

inline float SculptingStageUnitsFromMeters(const clay::ext::Scene& scene,
                                           double meters) noexcept {
    return static_cast<float>(meters / SculptingStageMetersPerUnit(scene));
}

inline bool TryGetMeshWorldBounds(const clay::ext::Scene& scene,
                                  const std::string& primPath,
                                  BBox3& outBounds) noexcept {
    outBounds = BBox3::Empty();
    if (!scene.Available() || primPath.empty())
        return false;
    const auto boundsRes = scene.GetBounds(nullptr, primPath.c_str(), /*worldSpace=*/true, /*includeHierarchy=*/false);
    if (!boundsRes.Ok())
        return false;
    const BBox3& b = boundsRes.Value();
    if (!std::isfinite(b.min.x) || !std::isfinite(b.min.y) || !std::isfinite(b.min.z) ||
        !std::isfinite(b.max.x) || !std::isfinite(b.max.y) || !std::isfinite(b.max.z) ||
        !b.IsValid()) {
        return false;
    }
    outBounds = b;
    return true;
}

inline float SculptingMeshWorldDiameter(const clay::ext::Scene& scene,
                                        const std::string& primPath) noexcept {
    BBox3 bounds{};
    if (!TryGetMeshWorldBounds(scene, primPath, bounds))
        return 0.0f;
    const float diameter = (bounds.max - bounds.min).Length();
    return (std::isfinite(diameter) && diameter > 1.0e-6f) ? diameter : 0.0f;
}

inline float SculptingReferenceLength(const clay::ext::Scene& scene,
                                      const std::string& primPath) noexcept {
    const float meshDiameter = SculptingMeshWorldDiameter(scene, primPath);
    if (meshDiameter > 0.0f)
        return meshDiameter;
    const float oneMeter = SculptingStageUnitsFromMeters(scene, 1.0);
    return (std::isfinite(oneMeter) && oneMeter > 1.0e-6f) ? oneMeter : 1.0f;
}

inline SculptingAdaptiveDefaults BuildSculptingAdaptiveDefaults(
    const clay::ext::Scene& scene,
    const std::string& primPath) noexcept {
    SculptingAdaptiveDefaults defaults;

    const float referenceLength = SculptingReferenceLength(scene, primPath);
    const float minUsableDistance = SculptingStageUnitsFromMeters(scene, 0.0005);
    const float minMaxDistance = SculptingStageUnitsFromMeters(scene, 0.01);

    defaults.sculptStrengthDefault =
        std::max(referenceLength * 0.02f, minUsableDistance);
    defaults.sculptStrengthMax =
        std::max({referenceLength * 0.20f,
                  defaults.sculptStrengthDefault * 4.0f,
                  minMaxDistance});
    defaults.sculptStrengthMin =
        std::max(defaults.sculptStrengthDefault * 0.02f,
                 SculptingStageUnitsFromMeters(scene, 0.00001));
    defaults.sculptStrengthDragSpeed =
        std::max(defaults.sculptStrengthMax * 0.001f,
                 SculptingStageUnitsFromMeters(scene, 0.00005));
    defaults.sculptStrengthScrollStep =
        std::max(defaults.sculptStrengthDefault * 0.10f,
                 defaults.sculptStrengthMax * 0.01f);

    return defaults;
}

} // namespace clay::sculpting
