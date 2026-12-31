/**
 * @file StopMotionModifier.cpp
 * @brief Stepped-hold Animation Mixer modifier ("ClayStopMotionModifier") over
 *        clay.anim_modifier (Host ABI 1.0).
 *
 * Holds the composed incoming animation stream on a placement-relative timeline
 * frame grid with phase-wrapped integer frame offsets, deterministic cache
 * event emission, and exact cache-time remapping.
 */
#include "StopMotionModifier.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace clay::ext::anim_modifiers {
namespace {

struct StopMotionState {
    double period = 0.0;
    double offset = 0.0;
};

double ComputeHeldTime(const StopMotionState& state,
                       double startTimeCode,
                       double compositionTimeCode) noexcept {
    if (!std::isfinite(state.period) || state.period <= 0.0 || !std::isfinite(state.offset))
        return compositionTimeCode;
    const double origin = startTimeCode + state.offset;
    const double index = std::floor((compositionTimeCode - origin) / state.period);
    double held = std::fma(index, state.period, origin);
    if (held > compositionTimeCode) {
        held = std::fma(index - 1.0, state.period, origin);
    } else if (const double next = std::fma(index + 1.0, state.period, origin);
               next <= compositionTimeCode) {
        held = next;
    }
    return std::max(startTimeCode, held);
}

} // namespace

bool RegisterStopMotionModifier(const clay::ext::HostContext& host,
                                clay::ext::AnimModifierRegistry& registry,
                                std::string& error) {
    clay::ext::AnimModifierSpec<StopMotionState> spec;
    spec.schemaName = "ClayStopMotionModifier";
    spec.displayName = "Stop Motion";
    spec.category = "Motion";
    spec.outputMode = CLAY_ANIM_OUTPUT_COMPOSED_POSE;
    spec.transitionGroup = 0u;
    spec.generatesMotion = false;
    spec.requiresSequentialCache = false;
    spec.usesHistory = true;
    spec.usesPoseAccess = false;
    spec.samplesParameters = false;
    spec.supportsTransitions = false;
    spec.smoothCachedSkeleton = true;
    spec.showInAddMenu = true;

    spec.fields.push_back(clay::ext::AnimModifierFieldSpec{
        "holdFrames", "Hold Frames", CLAY_ANIM_FIELD_INT, false, 2.0,
        false, {}, true, 1.0, true, 2147483647.0});
    spec.fields.push_back(clay::ext::AnimModifierFieldSpec{
        "frameOffset", "Frame Offset", CLAY_ANIM_FIELD_INT, false, 0.0,
        false, {}, true, -2147483648.0, true, 2147483647.0});

    spec.prepare = [](StopMotionState& state,
                      const clay::ext::AnimModifierPrepareView& view,
                      std::string& outCacheRevision,
                      std::string& outError) -> bool {
        const double hold = view.Number("holdFrames", 2.0);
        const double offset = view.Number("frameOffset", 0.0);
        const double fps = view.FramesPerSecond();
        const double tcps = view.TimeCodesPerSecond();
        if (!std::isfinite(hold) || hold < 1.0 ||
            hold > static_cast<double>(std::numeric_limits<int>::max()) ||
            std::floor(hold) != hold ||
            !std::isfinite(offset) ||
            offset < static_cast<double>(std::numeric_limits<int>::min()) ||
            offset > static_cast<double>(std::numeric_limits<int>::max()) ||
            std::floor(offset) != offset ||
            !std::isfinite(fps) || fps <= 0.0 ||
            !std::isfinite(tcps) || tcps <= 0.0) {
            outError =
                "Stop Motion requires positive integer Hold Frames, integer Frame Offset and a valid frame rate.";
            return false;
        }
        const double frameDuration = tcps / fps;
        state.period = hold * frameDuration;
        // Offsets select a phase, rather than introducing extra empty holds.
        const double phase = std::fmod(std::fmod(offset, hold) + hold, hold);
        state.offset = phase * frameDuration;
        if (!std::isfinite(state.period) || state.period <= 0.0 || !std::isfinite(state.offset)) {
            outError = "Stop Motion frame spacing cannot be represented.";
            return false;
        }
        clay::ext::AppendCacheBindingNumber(outCacheRevision, fps);
        return true;
    };

    spec.appendCacheBindings = [](const StopMotionState& state, std::string& outBindings) {
        clay::ext::AppendCacheBindingNumber(outBindings, state.period);
        clay::ext::AppendCacheBindingNumber(outBindings, state.offset);
    };

    spec.cacheSampleTime = [](StopMotionState& state,
                              double startTc,
                              double /*endTc*/,
                              double /*tcps*/,
                              double tc,
                              std::span<const ClayAnimModifierParamValue>) -> double {
        return ComputeHeldTime(state, startTc, tc);
    };

    spec.appendCacheEvents = [](StopMotionState& state,
                                double startTc,
                                double endTc,
                                double /*tcps*/,
                                std::span<const ClayAnimModifierParamValue>,
                                std::vector<double>& outEvents,
                                std::string& outError) -> bool {
        if (!std::isfinite(state.period) || state.period <= 0.0 || !std::isfinite(state.offset)) {
            outError = "Stop Motion frame spacing cannot be represented.";
            return false;
        }
        const double origin = startTc + state.offset;
        const double count = std::floor((endTc - origin) / state.period);
        if (!std::isfinite(count) || count > 1000000.0) {
            outError = "Stop Motion exceeds the bounded cache hold count.";
            return false;
        }
        outEvents.push_back(startTc);
        for (int i = 0; static_cast<double>(i) <= count; ++i)
            outEvents.push_back(std::fma(static_cast<double>(i), state.period, origin));
        return true;
    };

    spec.evaluate = [](StopMotionState& state,
                       clay::ext::AnimModifierEvalView& view,
                       std::string& outError) -> bool {
        if (view.Influence() <= 0.0f)
            return true;
        const double held = ComputeHeldTime(state, view.StartTimeCode(), view.CompositionTimeCode());
        return view.ApplyInputSample(held, &outError);
    };

    return registry.Register(host, std::move(spec), error);
}

} // namespace clay::ext::anim_modifiers
