#include "meshing/RetopoFieldGuidedSolver.h"

#include "RetopoMeshIndex.h"
#include "meshing/RetopoGuidedInstantMeshes.h"
#include "tool/RetopoGeometry.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <unordered_set>
#include <utility>
#include <vector>

namespace clay::retopo {
namespace {

uint64_t EdgeKey(int a, int b) {
    const uint32_t lo = static_cast<uint32_t>(std::min(a, b));
    const uint32_t hi = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi);
}

float ClosestPointOnSegmentSq(Vec3 p, Vec3 a, Vec3 b, Vec3* outPoint = nullptr) {
    const Vec3  ab    = b - a;
    const float denom = ab.LengthSq();
    float       t     = 0.0f;
    if (denom > 1.0e-14f)
        t = std::clamp((p - a).Dot(ab) / denom, 0.0f, 1.0f);
    const Vec3 q = a + ab * t;
    if (outPoint)
        *outPoint = q;
    return DistanceSq(p, q);
}

void AppendPreviewBuffers(RetopoMeshBuildResult& result) {
    result.previewFillVerts.clear();
    result.previewFillPatchIds.clear();
    result.previewWireVerts.clear();
    result.previewFillVerts.reserve(result.faces.size() * 6u);
    result.previewFillPatchIds.reserve(result.faces.size() * 2u);
    result.previewWireVerts.reserve(result.faces.size() * 8u);

    const size_t nv = result.vertices.size();
    for (size_t fi = 0; fi < result.faces.size(); ++fi) {
        const auto& face = result.faces[fi];
        if (face.size() < 3u)
            continue;
        bool validFace = true;
        for (int v : face) {
            if (v < 0 || static_cast<size_t>(v) >= nv) {
                validFace = false;
                break;
            }
        }
        if (!validFace)
            continue;
        const int pid = fi < result.facePatchIds.size() ? result.facePatchIds[fi] : 1;
        for (size_t k = 1u; k + 1u < face.size(); ++k) {
            result.previewFillVerts.push_back(result.vertices[face[0]]);
            result.previewFillVerts.push_back(result.vertices[face[k]]);
            result.previewFillVerts.push_back(result.vertices[face[k + 1u]]);
            result.previewFillPatchIds.push_back(pid);
        }
        for (size_t k = 0; k < face.size(); ++k) {
            result.previewWireVerts.push_back(result.vertices[face[k]]);
            result.previewWireVerts.push_back(result.vertices[face[(k + 1u) % face.size()]]);
        }
    }
}

} // namespace

RetopoMeshBuildResult BuildFieldGuidedRetopoMeshFromRaw(const FieldGuidedSolverInput& input) {
    RetopoMeshBuildResult result;

    if (input.vertices.size() < 9u || input.faces.empty()) {
        result.status         = "Field Guided solver requires a valid reference mesh.";
        result.statusSeverity = RetopoMeshStatusSeverity::Error;
        return result;
    }

    RetopoTriangleSurface fullSurface;
    if (!fullSurface.Build(input.vertices, input.faces)) {
        result.status         = "Field Guided solver could not index the reference mesh.";
        result.statusSeverity = RetopoMeshStatusSeverity::Error;
        return result;
    }

    struct HardCurveRef {
        int               sourceSegmentId = -1;
        std::vector<Vec3> points;
        bool              closed = false;
    };
    std::vector<GuidedRetopoGuidePolyline> guides;
    std::vector<HardCurveRef>              hardCurves;
    size_t                                 hardEdgeCount  = 0u;
    size_t                                 flowGuideCount = 0u;

    for (const Segment& seg : input.guides.segments) {
        if (!seg.patchGraph || seg.boundary || !SegmentRenderable(seg))
            continue;

        GuidedRetopoGuidePolyline poly;
        poly.closed   = seg.closed;
        poly.hardEdge = seg.hardEdge;
        poly.points.reserve(seg.renderPoints.size() * 3u);
        poly.normals.reserve(seg.renderPoints.size() * 3u);

        const float totalLen        = PolylineLength(seg.renderPoints);
        float       walked          = 0.0f;
        bool        allNormalsValid = true;
        for (size_t i = 0; i < seg.renderPoints.size(); ++i) {
            const Vec3 p = seg.renderPoints[i];
            if (i > 0u)
                walked += Distance(seg.renderPoints[i - 1u], p);
            poly.points.push_back(p.x);
            poly.points.push_back(p.y);
            poly.points.push_back(p.z);

            const float        t     = totalLen > 1.0e-6f ? (walked / totalLen) : 0.0f;
            const SurfacePoint frame = SampleSurfaceControlFrame(seg.controls, t);
            if (frame.hasNormal && frame.normal.LengthSq() > 1.0e-12f) {
                const Vec3 n = frame.normal.Normalized();
                poly.normals.push_back(n.x);
                poly.normals.push_back(n.y);
                poly.normals.push_back(n.z);
            } else {
                allNormalsValid = false;
            }
        }
        if (!allNormalsValid)
            poly.normals.clear();

        if (seg.hardEdge) {
            ++hardEdgeCount;
            hardCurves.push_back({seg.sourceSegmentId > 0 ? seg.sourceSegmentId : seg.id,
                                  seg.renderPoints, seg.closed});
        } else {
            ++flowGuideCount;
        }
        guides.push_back(std::move(poly));
    }

    GuidedInstantMeshesParams imParams;
    imParams.baseEdgeLength    = std::max(input.settings.edgeLength, 1.0e-4f);
    imParams.adaptiveDensity   = std::clamp(input.settings.adaptiveDensity, 0.0f, 1.0f);
    imParams.guideStrength     = std::clamp(input.settings.guideStrength, 0.05f, 1.0f);
    imParams.creaseAngle       = -1.0f;
    imParams.smoothIterations  = std::clamp(input.settings.relaxIterations, 2, 12);
    imParams.pureQuad          = true;
    imParams.extrinsic         = true;
    imParams.alignToBoundaries = true;
    imParams.deterministic     = true;

    const GuidedInstantMeshesResult im = RunGuidedInstantMeshesRaw(
        input.vertices.data(), input.vertices.size() / 3u, input.faces, guides, imParams);
    if (!im.success || im.vertices.empty() || im.faces.empty()) {
        result.status         = im.error.empty() ? "Field Guided solver could not generate quads." : im.error;
        result.statusSeverity = RetopoMeshStatusSeverity::Error;
        return result;
    }

    const size_t nv = im.vertices.size() / 3u;
    result.vertices.resize(nv);
    result.vertexBindings.resize(nv);
    for (size_t i = 0; i < nv; ++i) {
        Vec3 p{im.vertices[i * 3u + 0u], im.vertices[i * 3u + 1u], im.vertices[i * 3u + 2u]};
        if (!IsFinite(p)) {
            result.status         = "Field Guided solver produced non-finite vertex positions.";
            result.statusSeverity = RetopoMeshStatusSeverity::Error;
            return result;
        }
        if (const auto hit = fullSurface.FindClosestPoint(p))
            p = hit->point;
        result.vertices[i] = p;
    }
    result.faces = im.faces;
    result.facePatchIds.assign(result.faces.size(), 1);
    result.patchCount        = 1;
    result.patternPatchCount = 1;

    if (!hardCurves.empty()) {
        const float      snapRad   = std::max(input.settings.edgeLength * 0.42f, 1.0e-4f);
        const float      snapRadSq = snapRad * snapRad;
        std::vector<int> vertHardCurve(nv, -1);

        for (size_t vi = 0; vi < nv; ++vi) {
            const Vec3 p       = result.vertices[vi];
            float      bestSq  = snapRadSq;
            Vec3       bestPos = p;
            int        bestSeg = -1;
            for (const HardCurveRef& hc : hardCurves) {
                const size_t nPts = hc.points.size();
                if (nPts < 2u)
                    continue;
                const size_t nSeg = hc.closed ? nPts : (nPts - 1u);
                for (size_t k = 0; k < nSeg; ++k) {
                    Vec3        q;
                    const float dSq = ClosestPointOnSegmentSq(p, hc.points[k], hc.points[(k + 1u) % nPts], &q);
                    if (dSq < bestSq) {
                        bestSq  = dSq;
                        bestPos = q;
                        bestSeg = hc.sourceSegmentId;
                    }
                }
            }
            if (bestSeg > 0) {
                result.vertices[vi] = bestPos;
                vertHardCurve[vi]   = bestSeg;
            }
        }

        std::unordered_set<uint64_t> countedEdges;
        for (const auto& f : result.faces) {
            const size_t m = f.size();
            for (size_t k = 0; k < m; ++k) {
                const int a = f[k];
                const int b = f[(k + 1u) % m];
                if (a < 0 || b < 0 || static_cast<size_t>(a) >= nv || static_cast<size_t>(b) >= nv)
                    continue;
                if (vertHardCurve[a] > 0 && vertHardCurve[a] == vertHardCurve[b]) {
                    if (countedEdges.insert(EdgeKey(a, b)).second)
                        ++result.guideDivisions[vertHardCurve[a]];
                }
            }
        }
    }

    AppendPreviewBuffers(result);

    std::ostringstream ss;
    ss << "Field Guided preview: " << result.faces.size() << " quads";
    if (hardEdgeCount > 0u || flowGuideCount > 0u) {
        ss << " (" << hardEdgeCount << " hard edge" << (hardEdgeCount == 1u ? "" : "s")
           << ", " << flowGuideCount << " flow guide" << (flowGuideCount == 1u ? "" : "s") << ")";
    }
    ss << ".";
    result.status         = ss.str();
    result.statusSeverity = RetopoMeshStatusSeverity::Info;
    return result;
}

RetopoMeshBuildResult BuildFieldGuidedRetopoMesh(
    const std::vector<std::string>& referenceMeshIds,
    MeshingGuideView guides,
    const RetopoMeshSettings& settings,
    ClayCommandContext* cmdCtx) {
    RetopoMeshBuildResult merged;
    if (referenceMeshIds.empty()) {
        merged.status         = "Select a reference mesh to preview Field Guided retopology.";
        merged.statusSeverity = RetopoMeshStatusSeverity::Info;
        return merged;
    }

    auto&       cache         = GetRetopoMeshCache();
    int         solvedObjects = 0;
    std::string firstError;

    for (const std::string& id : referenceMeshIds) {
        const auto index = cache.Acquire(id, cmdCtx, true, false);
        if (!index || !index->IsValid() || index->VertexCount() < 3u || index->FaceCount() == 0u)
            continue;

        const auto positions = index->Positions();
        const Mat4 transform = index->WorldTransform();

        FieldGuidedSolverInput input;
        input.objectId = id;
        input.guides   = guides;
        input.settings = settings;
        input.vertices.reserve(positions.size());
        bool finiteOk = true;
        for (size_t i = 0; i + 2u < positions.size(); i += 3u) {
            const Vec3 p = transform.TransformPoint({positions[i], positions[i + 1u], positions[i + 2u]});
            if (!IsFinite(p)) {
                finiteOk = false;
                break;
            }
            input.vertices.push_back(p.x);
            input.vertices.push_back(p.y);
            input.vertices.push_back(p.z);
        }
        if (!finiteOk)
            continue;

        input.faces.reserve(index->FaceCount());
        for (size_t f = 0; f < index->FaceCount(); ++f) {
            const auto poly = index->FaceVerticesDense(static_cast<int>(f));
            if (poly.size() >= 3u)
                input.faces.emplace_back(poly.begin(), poly.end());
        }

        RetopoMeshBuildResult part = BuildFieldGuidedRetopoMeshFromRaw(input);
        if (!part.HasMesh()) {
            if (firstError.empty())
                firstError = part.status;
            continue;
        }

        const int vertOffset  = static_cast<int>(merged.vertices.size());
        const int patchOffset = merged.patchCount;
        merged.vertices.insert(merged.vertices.end(), part.vertices.begin(), part.vertices.end());
        merged.vertexBindings.insert(merged.vertexBindings.end(), part.vertexBindings.begin(), part.vertexBindings.end());
        for (auto& f : part.faces) {
            for (int& v : f)
                v += vertOffset;
            merged.faces.push_back(std::move(f));
        }
        for (int pid : part.facePatchIds)
            merged.facePatchIds.push_back(pid + patchOffset);
        for (const auto& [segId, divs] : part.guideDivisions)
            merged.guideDivisions[segId] += divs;
        merged.patchCount += part.patchCount;
        merged.patternPatchCount += part.patternPatchCount;
        if (solvedObjects == 0)
            merged.status = part.status;
        ++solvedObjects;
    }

    if (solvedObjects == 0) {
        merged.status         = firstError.empty() ? "No valid reference mesh found for Field Guided retopology." : firstError;
        merged.statusSeverity = RetopoMeshStatusSeverity::Error;
        return merged;
    }

    AppendPreviewBuffers(merged);
    if (solvedObjects > 1) {
        std::ostringstream ss;
        ss << "Field Guided preview: " << merged.faces.size() << " quads across " << solvedObjects << " meshes.";
        merged.status = ss.str();
    }
    merged.statusSeverity = RetopoMeshStatusSeverity::Info;
    return merged;
}

} // namespace clay::retopo
