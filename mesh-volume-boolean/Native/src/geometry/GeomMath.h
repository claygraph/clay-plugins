#pragma once

/**
 * Clay Graph Geometry Engine — GeomMath.h
 *
 * Self-contained inline geometric math (zero clay_core / OpenUSD headers):
 *   - Vec2f / Vec3f / Mat4f / AABB primitives
 *   - Closest-point-on-triangle (Ericson 2005, §5.1.5)
 *   - SIMD-accelerated in-place CSG operations on float arrays:
 *       csg_union_inplace        a[i] = min(a[i], b[i])
 *       csg_intersection_inplace a[i] = max(a[i], b[i])
 *       csg_difference_inplace   a[i] = max(a[i], -b[i])
 *
 * SIMD detection (compile-time):
 *   - AVX2  -> 8 floats/cycle (primary x86-64 path)
 *   - SSE2  -> 4 floats/cycle (fallback x86)
 *   - Scalar-> compiler auto-vectorises on ARM/WASM
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

// ============================================================================
// SIMD headers — detected at compile time
// ============================================================================
#if defined(__AVX2__)
#  include <immintrin.h>
#  define CLAY_HAS_AVX2 1
#elif defined(__SSE2__) || defined(_M_X64) || \
      (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#  include <emmintrin.h>
#  define CLAY_HAS_SSE2 1
#endif

namespace clay::Geometry {

// ============================================================================
// Vec2f — minimal 2-vector
// ============================================================================

struct Vec2f {
    float x = 0.f;
    float y = 0.f;

    constexpr Vec2f() = default;
    constexpr Vec2f(float x, float y) : x(x), y(y) {}

    constexpr Vec2f operator+(Vec2f b) const { return {x + b.x, y + b.y}; }
    constexpr Vec2f operator-(Vec2f b) const { return {x - b.x, y - b.y}; }
    constexpr Vec2f operator*(float s) const { return {x * s, y * s}; }
};

// ============================================================================
// Vec3f — minimal 3-vector (stays POD for SoA compatibility)
// ============================================================================

struct Vec3f {
    float x, y, z;

    constexpr Vec3f() : x(0.f), y(0.f), z(0.f) {}
    constexpr Vec3f(float x, float y, float z) : x(x), y(y), z(z) {}

    constexpr Vec3f  operator+(Vec3f b) const { return {x+b.x, y+b.y, z+b.z}; }
    constexpr Vec3f  operator-(Vec3f b) const { return {x-b.x, y-b.y, z-b.z}; }
    constexpr Vec3f  operator*(float s) const { return {x*s, y*s, z*s}; }
    constexpr Vec3f& operator+=(Vec3f b)      { x+=b.x; y+=b.y; z+=b.z; return *this; }

    constexpr float  dot  (Vec3f b) const { return x*b.x + y*b.y + z*b.z; }
    constexpr Vec3f  cross(Vec3f b) const {
        return { y*b.z - z*b.y, z*b.x - x*b.z, x*b.y - y*b.x };
    }
    constexpr float  lengthSq() const { return x*x + y*y + z*z; }
    constexpr float  length2()  const { return lengthSq(); }
    float            length()   const { return std::sqrt(lengthSq()); }
    Vec3f            normalized() const {
        const float l = length();
        return l > 1e-10f ? Vec3f{x/l, y/l, z/l} : Vec3f{0.f, 1.f, 0.f};
    }
};

inline Vec3f vmin(Vec3f a, Vec3f b) {
    return {std::min(a.x,b.x), std::min(a.y,b.y), std::min(a.z,b.z)};
}
inline Vec3f vmax(Vec3f a, Vec3f b) {
    return {std::max(a.x,b.x), std::max(a.y,b.y), std::max(a.z,b.z)};
}

// ============================================================================
// Mat4f — column-major 4x4 matrix matching ClayMat4 / clay::Mat4 layout
// ============================================================================

struct Mat4f {
    float m[16] = {
        1.f, 0.f, 0.f, 0.f,
        0.f, 1.f, 0.f, 0.f,
        0.f, 0.f, 1.f, 0.f,
        0.f, 0.f, 0.f, 1.f
    };

    constexpr Mat4f() = default;
    explicit Mat4f(const float* data16) { std::memcpy(m, data16, 16 * sizeof(float)); }

    static constexpr Mat4f identity() { return Mat4f{}; }

    Mat4f operator*(const Mat4f& r) const {
        Mat4f out;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row < 4; ++row) {
                out.m[col * 4 + row] =
                    m[row]      * r.m[col * 4 + 0] +
                    m[4 + row]  * r.m[col * 4 + 1] +
                    m[8 + row]  * r.m[col * 4 + 2] +
                    m[12 + row] * r.m[col * 4 + 3];
            }
        }
        return out;
    }

    Mat4f inverted() const {
        float inv[16];
        inv[0]  =  m[5]*m[10]*m[15] - m[5]*m[11]*m[14] - m[9]*m[6]*m[15] + m[9]*m[7]*m[14] + m[13]*m[6]*m[11] - m[13]*m[7]*m[10];
        inv[4]  = -m[4]*m[10]*m[15] + m[4]*m[11]*m[14] + m[8]*m[6]*m[15] - m[8]*m[7]*m[14] - m[12]*m[6]*m[11] + m[12]*m[7]*m[10];
        inv[8]  =  m[4]*m[9]*m[15]  - m[4]*m[11]*m[13] - m[8]*m[5]*m[15] + m[8]*m[7]*m[13] + m[12]*m[5]*m[11] - m[12]*m[7]*m[9];
        inv[12] = -m[4]*m[9]*m[14]  + m[4]*m[10]*m[13] + m[8]*m[5]*m[14] - m[8]*m[6]*m[13] - m[12]*m[5]*m[10] + m[12]*m[6]*m[9];
        inv[1]  = -m[1]*m[10]*m[15] + m[1]*m[11]*m[14] + m[9]*m[2]*m[15] - m[9]*m[3]*m[14] - m[13]*m[2]*m[11] + m[13]*m[3]*m[10];
        inv[5]  =  m[0]*m[10]*m[15] - m[0]*m[11]*m[14] - m[8]*m[2]*m[15] + m[8]*m[3]*m[14] + m[12]*m[2]*m[11] - m[12]*m[3]*m[10];
        inv[9]  = -m[0]*m[9]*m[15]  + m[0]*m[11]*m[13] + m[8]*m[1]*m[15] - m[8]*m[3]*m[13] - m[12]*m[1]*m[11] + m[12]*m[3]*m[9];
        inv[13] =  m[0]*m[9]*m[14]  - m[0]*m[10]*m[13] - m[8]*m[1]*m[14] + m[8]*m[2]*m[13] + m[12]*m[1]*m[10] - m[12]*m[2]*m[9];
        inv[2]  =  m[1]*m[6]*m[15]  - m[1]*m[7]*m[14]  - m[5]*m[2]*m[15] + m[5]*m[3]*m[14]  + m[13]*m[2]*m[7]  - m[13]*m[3]*m[6];
        inv[6]  = -m[0]*m[6]*m[15]  + m[0]*m[7]*m[14]  + m[4]*m[2]*m[15] - m[4]*m[3]*m[14]  - m[12]*m[2]*m[7]  + m[12]*m[3]*m[6];
        inv[10] =  m[0]*m[5]*m[15]  - m[0]*m[7]*m[13]  - m[4]*m[1]*m[15] + m[4]*m[3]*m[13]  + m[12]*m[1]*m[7]  - m[12]*m[3]*m[5];
        inv[14] = -m[0]*m[5]*m[14]  + m[0]*m[6]*m[13]  + m[4]*m[1]*m[14] - m[4]*m[2]*m[13]  - m[12]*m[1]*m[6]  + m[12]*m[2]*m[5];
        inv[3]  = -m[1]*m[6]*m[11]  + m[1]*m[7]*m[10]  + m[5]*m[2]*m[11] - m[5]*m[3]*m[10]  - m[9]*m[2]*m[7]   + m[9]*m[3]*m[6];
        inv[7]  =  m[0]*m[6]*m[11]  - m[0]*m[7]*m[10]  - m[4]*m[2]*m[11] + m[4]*m[3]*m[10]  + m[8]*m[2]*m[7]   - m[8]*m[3]*m[6];
        inv[11] = -m[0]*m[5]*m[11]  + m[0]*m[7]*m[9]   + m[4]*m[1]*m[11] - m[4]*m[3]*m[9]   - m[8]*m[1]*m[7]   + m[8]*m[3]*m[5];
        inv[15] =  m[0]*m[5]*m[10]  - m[0]*m[6]*m[9]   - m[4]*m[1]*m[10] + m[4]*m[2]*m[9]   + m[8]*m[1]*m[6]   - m[8]*m[2]*m[5];
        float det = m[0]*inv[0] + m[1]*inv[4] + m[2]*inv[8] + m[3]*inv[12];
        if (std::fabs(det) < 1e-10f)
            return identity();
        det = 1.0f / det;
        Mat4f out;
        for (int i = 0; i < 16; ++i)
            out.m[i] = inv[i] * det;
        return out;
    }

    Vec3f transformPoint(Vec3f p) const {
        return {
            m[0]*p.x + m[4]*p.y + m[8]*p.z  + m[12],
            m[1]*p.x + m[5]*p.y + m[9]*p.z  + m[13],
            m[2]*p.x + m[6]*p.y + m[10]*p.z + m[14]
        };
    }
};

// ============================================================================
// AABB
// ============================================================================

struct AABB {
    Vec3f mn{  FLT_MAX,  FLT_MAX,  FLT_MAX};
    Vec3f mx{ -FLT_MAX, -FLT_MAX, -FLT_MAX};

    bool isEmpty() const { return mn.x > mx.x; }

    void expand(Vec3f p)      { mn = vmin(mn, p);   mx = vmax(mx, p);   }
    void expand(const AABB& o){ mn = vmin(mn, o.mn); mx = vmax(mx, o.mx);}

    Vec3f centroid() const {
        return {(mn.x+mx.x)*0.5f, (mn.y+mx.y)*0.5f, (mn.z+mx.z)*0.5f};
    }
    // Surface area (used in SAH cost)
    float halfArea() const {
        const float dx = mx.x - mn.x, dy = mx.y - mn.y, dz = mx.z - mn.z;
        return dx*dy + dy*dz + dz*dx;
    }
    // Minimum squared distance from point p to AABB (0 if inside)
    float minDistSq(Vec3f p) const {
        const float dx = std::max(0.f, std::max(mn.x-p.x, p.x-mx.x));
        const float dy = std::max(0.f, std::max(mn.y-p.y, p.y-mx.y));
        const float dz = std::max(0.f, std::max(mn.z-p.z, p.z-mx.z));
        return dx*dx + dy*dy + dz*dz;
    }
};

// ============================================================================
// Closest point on triangle to query point P
//
// Algorithm: Ericson, "Real-Time Collision Detection" (2005) §5.1.5
// Returns the closest point and the UNSIGNED squared distance.
// Also returns the face normal (un-normalised ab×ac) for sign tests.
// ============================================================================

struct TriClosest {
    Vec3f  point;     // closest point on triangle surface
    float  distSq;    // squared distance from query to point
    Vec3f  normal;    // un-normalised face normal (ab × ac)
};

inline TriClosest closestPointOnTriangle(Vec3f p,
                                          Vec3f a, Vec3f b, Vec3f c)
{
    const Vec3f ab = b - a;
    const Vec3f ac = c - a;
    const Vec3f ap = p - a;
    const Vec3f n  = ab.cross(ac);   // face normal (un-normalised)

    const float d1 = ab.dot(ap);
    const float d2 = ac.dot(ap);

    // Vertex region A
    if (d1 <= 0.f && d2 <= 0.f)
        return {a, (p-a).length2(), n};

    const Vec3f bp = p - b;
    const float d3 = ab.dot(bp);
    const float d4 = ac.dot(bp);

    // Vertex region B
    if (d3 >= 0.f && d4 <= d3)
        return {b, (p-b).length2(), n};

    // Edge region AB
    const float vc = d1*d4 - d3*d2;
    if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) {
        const float v = d1 / (d1 - d3);
        const Vec3f q = a + ab * v;
        return {q, (p-q).length2(), n};
    }

    const Vec3f cp = p - c;
    const float d5 = ab.dot(cp);
    const float d6 = ac.dot(cp);

    // Vertex region C
    if (d6 >= 0.f && d5 <= d6)
        return {c, (p-c).length2(), n};

    // Edge region AC
    const float vb = d5*d2 - d1*d6;
    if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) {
        const float w = d2 / (d2 - d6);
        const Vec3f q = a + ac * w;
        return {q, (p-q).length2(), n};
    }

    // Edge region BC
    const float va = d3*d6 - d5*d4;
    if (va <= 0.f && (d4-d3) >= 0.f && (d5-d6) >= 0.f) {
        const float w = (d4-d3) / ((d4-d3) + (d5-d6));
        const Vec3f q = b + (c-b) * w;
        return {q, (p-q).length2(), n};
    }

    // Interior of face
    const float denom = 1.f / (va + vb + vc);
    const float v = vb * denom;
    const float w = vc * denom;
    const Vec3f q = a + ab*v + ac*w;
    return {q, (p-q).length2(), n};
}

// ============================================================================
// SIMD-accelerated in-place CSG float-array operations
//
// All three are trivially parallelisable and spend most time in the SIMD loop.
// The scalar tail handles the remainder when n is not a multiple of 8.
// ============================================================================

inline void csg_union_inplace(float* __restrict a,
                               const float* __restrict b, int n)
{
    int i = 0;
#ifdef CLAY_HAS_AVX2
    for (; i + 8 <= n; i += 8) {
        _mm256_storeu_ps(a+i, _mm256_min_ps(_mm256_loadu_ps(a+i),
                                            _mm256_loadu_ps(b+i)));
    }
#endif
#ifdef CLAY_HAS_SSE2
    for (; i + 4 <= n; i += 4) {
        _mm_storeu_ps(a+i, _mm_min_ps(_mm_loadu_ps(a+i), _mm_loadu_ps(b+i)));
    }
#endif
    for (; i < n; ++i) a[i] = std::min(a[i], b[i]);
}

inline void csg_intersection_inplace(float* __restrict a,
                                      const float* __restrict b, int n)
{
    int i = 0;
#ifdef CLAY_HAS_AVX2
    for (; i + 8 <= n; i += 8) {
        _mm256_storeu_ps(a+i, _mm256_max_ps(_mm256_loadu_ps(a+i),
                                            _mm256_loadu_ps(b+i)));
    }
#endif
#ifdef CLAY_HAS_SSE2
    for (; i + 4 <= n; i += 4) {
        _mm_storeu_ps(a+i, _mm_max_ps(_mm_loadu_ps(a+i), _mm_loadu_ps(b+i)));
    }
#endif
    for (; i < n; ++i) a[i] = std::max(a[i], b[i]);
}

inline void csg_difference_inplace(float* __restrict a,
                                    const float* __restrict b, int n)
{
    // a = max(a, -b)
    int i = 0;
#ifdef CLAY_HAS_AVX2
    {
        const __m256 signBit = _mm256_set1_ps(-0.f);
        for (; i + 8 <= n; i += 8) {
            __m256 negB = _mm256_xor_ps(_mm256_loadu_ps(b+i), signBit);
            _mm256_storeu_ps(a+i, _mm256_max_ps(_mm256_loadu_ps(a+i), negB));
        }
    }
#endif
#ifdef CLAY_HAS_SSE2
    {
        const __m128 signBit = _mm_set1_ps(-0.f);
        for (; i + 4 <= n; i += 4) {
            __m128 negB = _mm_xor_ps(_mm_loadu_ps(b+i), signBit);
            _mm_storeu_ps(a+i, _mm_max_ps(_mm_loadu_ps(a+i), negB));
        }
    }
#endif
    for (; i < n; ++i) a[i] = std::max(a[i], -b[i]);
}

} // namespace clay::Geometry
