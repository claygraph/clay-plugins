#pragma once

#include "tool/RetopoTypes.h"

#include <cstddef>
#include <optional>
#include <vector>

namespace clay::retopo {

float RetopoClamp01(float value);
float ScreenSegmentWorldParameter(const CameraState& camera, Vec3 a, Vec3 b, float screenT);
bool HasUsableNormal(const SurfacePoint& point);
Anchor* FindAnchor(std::span<Anchor> anchors, int id);
const Anchor* FindAnchor(std::span<const Anchor> anchors, int id);
Segment* FindSegment(std::span<Segment> segments, int id);
const Segment* FindSegment(std::span<const Segment> segments, int id);
const Anchor* FindAnchor(MeshingGuideView guides, int id);
const Segment* FindSegment(MeshingGuideView guides, int id);
float DistancePointSegment2D(Vec2 point, Vec2 a, Vec2 b, float* outT = nullptr);
float DistancePointSegment3D(Vec3 point, Vec3 a, Vec3 b);
bool IntersectSegments2D(Vec2 a,
                         Vec2 b,
                         Vec2 c,
                         Vec2 d,
                         float& outAB,
                         float& outCD);
Vec3 HermitePoint(Vec3 p0, Vec3 tangent0, Vec3 p1, Vec3 tangent1, float t);
Vec3 ClampCurveTangentToChord(Vec3 tangent, Vec3 chord);
size_t NearestInteriorControlIndex(size_t count, float t);
float PolylineLength(const std::vector<Vec3>& points);
// Allocate a prescribed count across new spans by length, retaining its total.
// Too few divisions for one edge per span is a conflict, never an implicit raise.
std::vector<int> PartitionRetopoDivisions(int divisions, std::span<const float> lengths, std::string& error);
Vec3 SamplePolylinePoint(const std::vector<Vec3>& points, float t);
float BeamNudgeWeight(float t, float centerT);
SurfacePoint LerpSurfacePoint(const SurfacePoint& a,
                              const SurfacePoint& b,
                              float t);
SurfacePoint SampleSurfaceControlFrame(
    const std::vector<SurfacePoint>& controls,
    float t);
SurfacePoint SampleSurfaceControls(
    const std::vector<SurfacePoint>& controls,
    const std::vector<Vec3>& renderPoints,
    float t);
std::optional<int> FixedBoundaryDivisionCount(const Segment& segment);
SurfacePoint SampleSegmentSurfacePoint(const Segment& segment, float t);
// Render-index coordinate used by picking/splitting; distinct from arc length.
SurfacePoint SampleSegmentRenderPoint(const Segment& segment, float t);
SurfacePoint ResolveAnchorSurfacePoint(MeshingGuideView guides,
                                       const Anchor& anchor);
std::optional<Vec3> PatchFaceCentroid(MeshingGuideView guides,
                                      const PatchFace& face);
bool SurfacePointNear(const SurfacePoint& a,
                      const SurfacePoint& b,
                      float epsilon);
bool ControlsHaveExtentFromStart(const std::vector<SurfacePoint>& controls,
                                 float minDistance);
bool StrokeSampleIsPinned(const StrokeSample& sample);
float StrokeTurnDegrees(const std::vector<StrokeSample>& samples,
                        size_t index);
bool SegmentRenderable(const Segment& segment);

} // namespace clay::retopo
