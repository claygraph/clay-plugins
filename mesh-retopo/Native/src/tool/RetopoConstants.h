#pragma once

#include "RetopoMathTypes.h"

namespace clay::retopo {

constexpr float kMinSegmentLength = 1.0e-5f;
constexpr float kIntersectionEndpointPad = 0.005f;
constexpr float kClickMovementPixels = 4.0f;
constexpr int kStrokeStartSnapAnchorId = 0;

constexpr ColorRGBA8 kCurveColor = {117, 216, 240, 235};
constexpr ColorRGBA8 kLoopCurveColor = {110, 235, 178, 242};
constexpr ColorRGBA8 kLoopSiblingHoverColor = {175, 248, 212, 245};
constexpr ColorRGBA8 kCurveHoverColor = {247, 200, 95, 245};
constexpr ColorRGBA8 kCurveDeleteHoverColor = {255, 82, 82, 245};
constexpr ColorRGBA8 kStrokeColor = {205, 246, 224, 235};
constexpr ColorRGBA8 kSlicePreviewFrontColor = {145, 240, 192, 245};
constexpr ColorRGBA8 kSlicePreviewBackColor = {145, 240, 192, 95};
constexpr ColorRGBA8 kBoundaryCurveColor = {176, 169, 255, 190};
constexpr ColorRGBA8 kBoundaryCurveHoverColor = {223, 216, 255, 235};
constexpr ColorRGBA8 kSuppressedPatchMarkerColor = {255, 82, 82, 245};
constexpr ColorRGBA8 kSuppressedPatchMarkerBackplateColor = {18, 10, 10, 205};
constexpr ColorRGBA8 kTransientAnchorFillColor = {146, 150, 158, 150};
constexpr ColorRGBA8 kTransientAnchorOutlineColor = {218, 222, 230, 235};
constexpr ColorRGBA8 kMergeIndicatorLineColor = {255, 196, 64, 245};
constexpr ColorRGBA8 kMergeIndicatorFillColor = {255, 220, 110, 210};
constexpr ColorRGBA8 kMergeIndicatorOutlineColor = {255, 248, 215, 255};
constexpr ColorRGBA8 kMergeParallelHighlightColor = {255, 165, 50, 240};
// Clay Graph theme-inspired pole & junction indicators (oxide, violet, clay, signal)
constexpr ColorRGBA8 kPoleEColor = {235, 118, 58, 245};
constexpr ColorRGBA8 kPoleNColor = {194, 138, 218, 245};
constexpr ColorRGBA8 kPoleOutlineColor = {240, 228, 208, 245};
constexpr ColorRGBA8 kPoleTargetRingColor = {247, 200, 95, 255};
constexpr ColorRGBA8 kSmoothAnchorColor = {117, 216, 240, 235};
constexpr ColorRGBA8 kSpineStrokeColor = {245, 186, 84, 245};
constexpr ColorRGBA8 kSpineCenterlineColor = {245, 186, 84, 155};
constexpr ColorRGBA8 kSpineAutoCapRingColor = {247, 200, 95, 245};
constexpr ColorRGBA8 kFlowGuideColor = {245, 186, 84, 240};
constexpr ColorRGBA8 kHardEdgeColor = {110, 235, 178, 248};

} // namespace clay::retopo
