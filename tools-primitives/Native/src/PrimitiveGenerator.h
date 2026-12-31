#pragma once

#include <clay_ext/clay_ext.hpp>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace clay::primitives {

struct StageSpace {
    ClayUpAxis upAxis = CLAY_UP_AXIS_Y;
    double metersPerUnit = 0.01; // Default cm stage (100 units/m)

    double UnitsPerMeter() const noexcept {
        if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0)
            return 100.0;
        return 1.0 / metersPerUnit;
    }

    float UnitsFromMeters(double meters) const noexcept {
        return static_cast<float>(meters * UnitsPerMeter());
    }
};

inline void ApplyUpAxisCorrectionToPoints(std::vector<float>& points,
                                          ClayUpAxis sourceAxis,
                                          ClayUpAxis destinationAxis) noexcept {
    if (sourceAxis == destinationAxis)
        return;
    for (size_t i = 0; i + 2 < points.size(); i += 3) {
        const float x = points[i];
        const float y = points[i + 1];
        const float z = points[i + 2];
        if (sourceAxis == CLAY_UP_AXIS_Y && destinationAxis == CLAY_UP_AXIS_Z) {
            points[i] = x;
            points[i + 1] = -z;
            points[i + 2] = y;
        } else if (sourceAxis == CLAY_UP_AXIS_Z && destinationAxis == CLAY_UP_AXIS_Y) {
            points[i] = x;
            points[i + 1] = z;
            points[i + 2] = -y;
        }
    }
}

inline clay::ext::EulerTRS DecomposeMatrixToEulerTRS(const clay::ext::Mat4& m) noexcept {
    clay::ext::Vec3 s{m.Col0().Length(), m.Col1().Length(), m.Col2().Length()};
    if (s.x < 1e-6f) s.x = 1.0f;
    if (s.y < 1e-6f) s.y = 1.0f;
    if (s.z < 1e-6f) s.z = 1.0f;
    return clay::ext::EulerTRS{
        m.GetTranslation(),
        clay::ext::Quat::FromMat4(m).ToEulerDeg(CLAY_ROT_XYZ),
        s,
        CLAY_ROT_XYZ
    };
}

class PrimitiveGenerator {
public:
    enum class PlatonicSolidType {
        Tetrahedron,
        Cube,
        Octahedron,
        Dodecahedron,
        Icosahedron
    };

    enum class GeneratedNormalMode {
        Smooth,
        Hard
    };

    struct PrimitiveMeshData {
        std::vector<float> verts;
        std::vector<std::vector<int>> faces;
        std::vector<float> uvs;
        std::vector<float> loopUVs;
        std::vector<float> normalValues;
        std::vector<std::vector<int>> normalLoops;
        std::string normalSetName = "normals";
        GeneratedNormalMode generatedNormalMode = GeneratedNormalMode::Smooth;

        bool HasUVs() const;
        bool HasLoopUVs() const;
        bool HasNormals() const;
    };

    struct IndexedPrimitiveMesh {
        std::vector<float> vertices;
        std::vector<std::vector<int>> faces;
        std::string uvSetName = "UVMap";
        std::vector<clay::ext::Vec2> uvValues;
        std::vector<uint32_t> faceVertexCounts;
        std::vector<int32_t> uvLoopIndices;
        std::string normalSetName = "normals";
        std::vector<float> normalValues;
        std::vector<std::vector<int>> normalLoops;

        bool Empty() const noexcept { return vertices.empty() || faces.empty(); }
    };

    static IndexedPrimitiveMesh BuildIndexedMesh(
        PrimitiveMeshData meshData,
        const std::string& uvSetName = "UVMap");

    static PrimitiveMeshData GeneratePlane(int xDiv, int zDiv, float xSize = 1.0f, float zSize = 1.0f);
    static PrimitiveMeshData GenerateCube(int xDiv, int yDiv, int zDiv, float size = 1.0f);
    static PrimitiveMeshData GeneratePlatonicSolid(PlatonicSolidType type, float size = 1.0f);
    static PrimitiveMeshData GenerateSphere(int vertDiv, int horizDiv, float radius = 0.5f);
    static PrimitiveMeshData GenerateCone(float height, int divisions, float radius = 0.5f);
    static PrimitiveMeshData GenerateCylinder(float height, int lengthDivisions,
                                              int widthDivisions, float radius = 0.5f,
                                              bool fillTop = true, bool fillBottom = true);
    static PrimitiveMeshData GenerateTorus(float innerRadius, float outerRadius,
                                           int tubeSegments, int radialSegments);
};

} // namespace clay::primitives
