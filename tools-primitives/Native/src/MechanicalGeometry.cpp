#include "MechanicalGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>

namespace clay::primitives {
namespace {

constexpr double kPi = 3.14159265358979323846;
using Mesh = PrimitiveGenerator::PrimitiveMeshData;
using Params = MechanicalGeometry::Parameters;

struct V {
    double x = 0, y = 0, z = 0;
    V operator+(V b) const { return {x + b.x, y + b.y, z + b.z}; }
    V operator-(V b) const { return {x - b.x, y - b.y, z - b.z}; }
    V operator*(double s) const { return {x * s, y * s, z * s}; }
};

double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double length(V a) { return std::sqrt(dot(a, a)); }
V unit(V a) { const double l = length(a); return l > 1e-12 ? a * (1.0 / l) : V{0, 1, 0}; }

double get(const Params& p, const char* key, double fallback) {
    const auto it = p.find(key);
    return it == p.end() ? fallback : it->second;
}

int vertex(Mesh& m, V p) {
    const int i = static_cast<int>(m.verts.size() / 3);
    m.verts.insert(m.verts.end(), {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)});
    return i;
}

void quad(Mesh& m, int a, int b, int c, int d) { m.faces.push_back({a, b, c, d}); }

void flip(Mesh& m) {
    for (auto& face : m.faces) std::reverse(face.begin(), face.end());
}

void sweep(Mesh& m, const std::vector<V>& path, double radius, int sides) {
    if (path.size() < 2) return;
    const int base = static_cast<int>(m.verts.size() / 3);
    V previousN;
    for (size_t i = 0; i < path.size(); ++i) {
        const V tangent = unit(path[std::min(i + 1, path.size() - 1)] - path[i == 0 ? 0 : i - 1]);
        V n;
        if (i == 0) {
            n = unit(cross(std::abs(tangent.y) < 0.9 ? V{0, 1, 0} : V{1, 0, 0}, tangent));
        } else {
            n = previousN - tangent * dot(previousN, tangent);
            n = length(n) > 1e-8 ? unit(n) : unit(cross(V{1, 0, 0}, tangent));
        }
        const V b = unit(cross(tangent, n));
        previousN = n;
        for (int j = 0; j < sides; ++j) {
            const double a = 2.0 * kPi * j / sides;
            vertex(m, path[i] + (n * std::cos(a) + b * std::sin(a)) * radius);
        }
    }
    for (int i = 0; i < static_cast<int>(path.size()) - 1; ++i) {
        for (int j = 0; j < sides; ++j) {
            const int k = (j + 1) % sides;
            quad(m, base + i * sides + j, base + i * sides + k,
                 base + (i + 1) * sides + k, base + (i + 1) * sides + j);
        }
    }
    std::vector<int> bottom, top;
    for (int j = sides - 1; j >= 0; --j) bottom.push_back(base + j);
    for (int j = 0; j < sides; ++j) top.push_back(base + (static_cast<int>(path.size()) - 1) * sides + j);
    m.faces.push_back(std::move(bottom));
    m.faces.push_back(std::move(top));
}

Mesh gear(const Params& p) {
    const int teeth = std::clamp(static_cast<int>(get(p, "teeth", 20)), 6, 200);
    const double module = get(p, "module", 0.001), width = get(p, "faceWidth", 0.01);
    const double toothLength = get(p, "toothLength", 2.25 * module);
    const double pressure = get(p, "pressureAngle", 20) * kPi / 180.0;
    const double pitch = module * teeth / 2.0, base = pitch * std::cos(pressure);
    const double root = std::max(module * 0.5, pitch - 1.25 * module);
    const double tip = root + toothLength, bore = get(p, "boreDiameter", 5 * module) / 2.0;
    const double backlash = get(p, "backlash", 0);
    if (module <= 0 || width <= 0 || toothLength <= 0)
        throw std::invalid_argument("Invalid gear dimensions: module, tooth length, and face width must be positive.");
    if (bore < 0 || bore >= root || backlash < 0 || backlash >= kPi * module / 2.0)
        throw std::invalid_argument("Invalid gear dimensions: bore must fit below the root circle and backlash below half a tooth pitch.");

    constexpr int profileSamples = 14;
    const int samples = teeth * profileSamples;
    auto involute = [](double r, double rb) {
        if (r <= rb) return 0.0;
        const double t = std::sqrt((r / rb) * (r / rb) - 1.0);
        return t - std::atan(t);
    };
    const double pitchInv = involute(pitch, base);
    Mesh m;
    std::vector<int> lower(samples), upper(samples);
    std::vector<double> rootLeftAngle(teeth), rootRightAngle(teeth);
    std::vector<int> innerLower, innerUpper;
    for (int i = 0; i < samples; ++i) {
        const int u = i % profileSamples + 1;
        const double sector = 2.0 * kPi / teeth, center = (i / profileSamples + 0.5) * sector;
        const double rootHalf = std::min(0.43 * sector,
            (kPi * module / 2.0 - backlash) / (2.0 * pitch) + pitchInv - involute(root, base));
        const double tipHalf = std::max(0.02 * sector,
            (kPi * module / 2.0 - backlash) / (2.0 * pitch) + pitchInv - involute(tip, base));
        double radius = root, a = center;
        if (u == 1) {
            a = center - rootHalf;
        } else if (u >= 2 && u <= 7) {
            const double t = (u - 1) / 6.0;
            radius = root + (tip - root) * t;
            const double half = (kPi * module / 2.0 - backlash) / (2.0 * pitch) + pitchInv - involute(radius, base);
            a = center - std::clamp(half, tipHalf, rootHalf);
        } else if (u == 8) {
            radius = tip;
            a = center + tipHalf;
        } else if (u >= 9 && u <= 14) {
            const double t = (u - 8) / 6.0;
            radius = tip - (tip - root) * t;
            const double half = (kPi * module / 2.0 - backlash) / (2.0 * pitch) + pitchInv - involute(radius, base);
            a = center + std::clamp(half, tipHalf, rootHalf);
        }
        lower[i] = vertex(m, {radius * std::cos(a), 0, radius * std::sin(a)});
        upper[i] = vertex(m, {radius * std::cos(a), width, radius * std::sin(a)});
        if (u == 1) rootLeftAngle[i / profileSamples] = a;
        if (u == 14) rootRightAngle[i / profileSamples] = a;
    }
    if (bore > 0) {
        const int innerSamples = teeth * 2;
        innerLower.resize(innerSamples);
        innerUpper.resize(innerSamples);
        for (int i = 0; i < innerSamples; ++i) {
            const int tooth = i / 2;
            const double a = i % 2 == 0 ? rootLeftAngle[tooth] : rootRightAngle[tooth];
            if (bore >= root * std::cos((rootRightAngle[tooth] - rootLeftAngle[tooth]) * 0.5))
                throw std::invalid_argument("Invalid gear dimensions: bore reaches the tooth base.");
            innerLower[i] = vertex(m, {bore * std::cos(a), 0, bore * std::sin(a)});
            innerUpper[i] = vertex(m, {bore * std::cos(a), width, bore * std::sin(a)});
        }
    }
    for (int i = 0; i < samples; ++i) {
        const int j = (i + 1) % samples;
        quad(m, lower[i], lower[j], upper[j], upper[i]);
    }
    if (bore > 0) {
        const int innerSamples = static_cast<int>(innerLower.size());
        for (int i = 0; i < innerSamples; ++i) {
            const int j = (i + 1) % innerSamples;
            quad(m, innerUpper[i], innerUpper[j], innerLower[j], innerLower[i]);
        }
    }
    const int centerLower = bore == 0 ? vertex(m, {0, 0, 0}) : -1;
    const int centerUpper = bore == 0 ? vertex(m, {0, width, 0}) : -1;
    for (int tooth = 0; tooth < teeth; ++tooth) {
        const int start = tooth * profileSamples;
        const int next = ((tooth + 1) % teeth) * profileSamples;
        const int left = start, right = start + profileSamples - 1;
        for (int step = 1; step < 7; ++step) {
            const int l = start + step - 1, ln = l + 1;
            const int r = start + profileSamples - step, rn = r - 1;
            quad(m, upper[l], upper[ln], upper[rn], upper[r]);
            quad(m, lower[r], lower[rn], lower[ln], lower[l]);
        }
        if (bore > 0) {
            const int innerLeft = tooth * 2, innerRight = innerLeft + 1;
            const int nextInnerLeft = (innerLeft + 2) % (teeth * 2);
            quad(m, upper[left], upper[right], innerUpper[innerRight], innerUpper[innerLeft]);
            quad(m, innerLower[innerLeft], innerLower[innerRight], lower[right], lower[left]);
            m.faces.push_back({upper[right], upper[next], innerUpper[nextInnerLeft], innerUpper[innerRight]});
            m.faces.push_back({innerLower[innerRight], innerLower[nextInnerLeft], lower[next], lower[right]});
        } else {
            m.faces.push_back({upper[left], upper[right], centerUpper});
            m.faces.push_back({centerLower, lower[right], lower[left]});
            m.faces.push_back({upper[right], upper[next], centerUpper});
            m.faces.push_back({centerLower, lower[next], lower[right]});
        }
    }
    flip(m);
    m.generatedNormalMode = PrimitiveGenerator::GeneratedNormalMode::Hard;
    return m;
}

Mesh spring(const Params& p) {
    const double wire = get(p, "wireDiameter", 0.001), outer = get(p, "outsideDiameter", 0.01);
    const double height = get(p, "freeLength", 0.03), coils = get(p, "coils", 6);
    const int endStyle = static_cast<int>(get(p, "endStyle", get(p, "closedEnds", 1) > 0.5 ? 1 : 0));
    const bool closed = endStyle != 0 && coils > 2 && height > 3 * wire;
    if (wire <= 0 || outer <= wire * 2 || height <= wire || coils < 1 || coils > 256 || endStyle < 0 || endStyle > 2)
        throw std::invalid_argument("Invalid spring dimensions.");
    const int steps = std::clamp(static_cast<int>(std::ceil(coils * 32)), 64, 8192);
    const double r = (outer - wire) / 2.0, hand = get(p, "leftHanded", 0) > 0.5 ? -1.0 : 1.0;
    std::vector<V> path;
    path.reserve(steps + 1);
    for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        double y = t * (height - wire) + wire / 2.0;
        if (closed) {
            const double turns = t * coils;
            if (turns < 1.0) y = wire / 2.0 + turns * wire;
            else if (turns > coils - 1.0) y = height - wire / 2.0 - (coils - turns) * wire;
            else y = 1.5 * wire + (turns - 1.0) * (height - 3.0 * wire) / (coils - 2.0);
            if (endStyle == 2) {
                if (turns < 1.0) y = wire / 2.0;
                else if (turns > coils - 1.0) y = height - wire / 2.0;
                else y = wire / 2.0 + (turns - 1.0) * (height - wire) / (coils - 2.0);
            }
        }
        const double a = hand * 2.0 * kPi * coils * t;
        path.push_back({r * std::cos(a), y, r * std::sin(a)});
    }
    Mesh m;
    sweep(m, path, wire / 2.0, 10);
    return m;
}

void threadedShaft(Mesh& m, double diameter, double pitch, double lengthY, int segments, bool internal, double startY = 0) {
    const double depth = 0.61343 * pitch;
    const double major = diameter / 2.0;
    const int rings = static_cast<int>(std::clamp(std::ceil(lengthY / pitch * 16.0), 8.0, 4096.0));
    const int base = static_cast<int>(m.verts.size() / 3);
    for (int i = 0; i <= rings; ++i) {
        const double y = startY + lengthY * i / rings;
        for (int j = 0; j < segments; ++j) {
            const double a = 2.0 * kPi * j / segments;
            const double phase = std::fmod(y / pitch - a / (2.0 * kPi) + 10000.0, 1.0);
            const double ridge = std::clamp(1.0 - 4.0 * std::abs(phase - 0.5), 0.0, 1.0);
            const double r = internal ? major - depth * ridge : major - depth * (1.0 - ridge);
            vertex(m, {r * std::cos(a), y, r * std::sin(a)});
        }
    }
    for (int i = 0; i < rings; ++i) {
        for (int j = 0; j < segments; ++j) {
            const int k = (j + 1) % segments;
            if (internal) quad(m, base + i * segments + k, base + i * segments + j,
                               base + (i + 1) * segments + j, base + (i + 1) * segments + k);
            else quad(m, base + i * segments + j, base + i * segments + k,
                      base + (i + 1) * segments + k, base + (i + 1) * segments + j);
        }
    }
}

std::vector<int> boltThreadedShaft(Mesh& m, double diameter, double pitch,
                                   double threadLength, double shaftLength, int segments) {
    const double major = diameter * 0.5;
    const double minor = major - 0.61343 * pitch;
    const double runout = std::min(pitch * 0.5, threadLength * 0.2);
    const double helixEnd = threadLength - runout;
    const double turnsNeeded = std::ceil(helixEnd / pitch);
    if (!std::isfinite(turnsNeeded) || turnsNeeded > 512)
        throw std::invalid_argument("Bolt thread has too many turns.");
    const int turns = static_cast<int>(turnsNeeded);

    constexpr std::array<double, 4> offsets = {-0.375, -0.0625, 0.0625, 0.375};
    const double tolerance = std::max(1e-10, std::min(pitch, major) * 1e-7);
    std::map<std::array<long long, 3>, int> indexed;
    auto position = [&](int row, int column) {
        const int turn = row >= 0 ? row / 4 : (row - 3) / 4;
        const int profile = row - turn * 4;
        const double angle = 2.0 * kPi * column / segments;
        const double radius = (profile == 1 || profile == 2) ? major : minor;
        const double y = (turn + static_cast<double>(column) / segments + offsets[profile]) * pitch;
        return V{radius * std::cos(angle), y, radius * std::sin(angle)};
    };
    auto meshVertex = [&](V p) {
        const std::array<long long, 3> key = {
            std::llround(p.x / tolerance), std::llround(p.y / tolerance), std::llround(p.z / tolerance)};
        const auto found = indexed.find(key);
        if (found != indexed.end()) return found->second;
        const int id = vertex(m, p);
        indexed.emplace(key, id);
        return id;
    };
    auto clip = [](const std::vector<V>& polygon, double plane, bool keepAbove) {
        std::vector<V> result;
        for (size_t i = 0; i < polygon.size(); ++i) {
            const V a = polygon[i], b = polygon[(i + 1) % polygon.size()];
            const bool inA = keepAbove ? a.y >= plane : a.y <= plane;
            const bool inB = keepAbove ? b.y >= plane : b.y <= plane;
            if (inA != inB) {
                const double t = (plane - a.y) / (b.y - a.y);
                V hit = a + (b - a) * t;
                hit.y = plane;
                result.push_back(hit);
            }
            if (inB) result.push_back(b);
        }
        return result;
    };
    for (int row = -16; row < (turns + 4) * 4; ++row) {
        for (int column = 0; column < segments; ++column) {
            const int next = (column + 1) % segments;
            const int wrap = next == 0 ? 4 : 0;
            std::vector<V> face = {position(row, column), position(row + wrap, next),
                                   position(row + 1 + wrap, next), position(row + 1, column)};
            face = clip(face, 0, true);
            if (face.size() < 3) continue;
            face = clip(face, helixEnd, false);
            if (face.size() < 3) continue;
            std::vector<int> corners;
            for (V point : face) {
                const int id = meshVertex(point);
                if (corners.empty() || corners.back() != id) corners.push_back(id);
            }
            if (corners.size() > 1 && corners.front() == corners.back()) corners.pop_back();
            if (corners.size() < 3) continue;
            bool hasArea = false;
            for (size_t i = 1; i + 1 < corners.size(); ++i) {
                const int a = corners[0], b = corners[i], c = corners[i + 1];
                const auto point = [&](int id) {
                    const size_t k = static_cast<size_t>(id) * 3;
                    return V{m.verts[k], m.verts[k + 1], m.verts[k + 2]};
                };
                if (length(cross(point(b) - point(a), point(c) - point(a))) > tolerance * tolerance) {
                    hasArea = true;
                    break;
                }
            }
            if (hasArea) m.faces.push_back(std::move(corners));
        }
    }

    struct EdgeUse { int count = 0, from = -1, to = -1; };
    std::map<std::pair<int, int>, EdgeUse> edges;
    for (const auto& face : m.faces) {
        for (size_t i = 0; i < face.size(); ++i) {
            const int a = face[i], b = face[(i + 1) % face.size()];
            auto& edge = edges[std::minmax(a, b)];
            ++edge.count;
            edge.from = a;
            edge.to = b;
        }
    }
    auto boundary = [&](double plane) {
        std::map<int, int> next;
        const double epsilon = std::max(1e-9, shaftLength * 1e-7);
        for (const auto& [key, edge] : edges) {
            if (edge.count != 1) continue;
            const double fromY = m.verts[static_cast<size_t>(edge.from) * 3 + 1];
            const double toY = m.verts[static_cast<size_t>(edge.to) * 3 + 1];
            if (std::abs(fromY - plane) > epsilon || std::abs(toY - plane) > epsilon) continue;
            if (!next.emplace(edge.from, edge.to).second)
                throw std::invalid_argument("Bolt thread boundary branches.");
        }
        if (next.size() < 3) throw std::invalid_argument("Bolt thread boundary is incomplete.");
        std::vector<int> loop;
        int current = next.begin()->first;
        do {
            loop.push_back(current);
            const auto found = next.find(current);
            if (found == next.end() || loop.size() > next.size())
                throw std::invalid_argument("Bolt thread boundary is open.");
            current = found->second;
        } while (current != loop.front());
        if (loop.size() != next.size())
            throw std::invalid_argument("Bolt thread has multiple boundary loops.");
        return loop;
    };

    const std::vector<int> bottom = boundary(0);
    const std::vector<int> upper = boundary(helixEnd);
    const int center = vertex(m, {0, 0, 0});
    for (size_t i = 0; i < bottom.size(); ++i)
        m.faces.push_back({center, bottom[(i + 1) % bottom.size()], bottom[i]});

    std::map<int, int> runoutVertices;
    for (int id : upper) {
        const size_t k = static_cast<size_t>(id) * 3;
        const double angle = std::atan2(m.verts[k + 2], m.verts[k]);
        runoutVertices[id] = vertex(m, {major * std::cos(angle), threadLength, major * std::sin(angle)});
    }
    for (size_t i = 0; i < upper.size(); ++i) {
        const int a = upper[i], b = upper[(i + 1) % upper.size()];
        quad(m, b, a, runoutVertices[a], runoutVertices[b]);
    }
    std::vector<int> ring;
    ring.reserve(upper.size());
    for (int id : upper) ring.push_back(runoutVertices[id]);
    double signedArea = 0;
    for (size_t i = 0; i < ring.size(); ++i) {
        const size_t a = static_cast<size_t>(ring[i]) * 3;
        const size_t b = static_cast<size_t>(ring[(i + 1) % ring.size()]) * 3;
        signedArea += m.verts[a] * m.verts[b + 2] - m.verts[b] * m.verts[a + 2];
    }
    if (signedArea < 0) std::reverse(ring.begin(), ring.end());
    if (threadLength < shaftLength) {
        std::vector<int> shank;
        shank.reserve(ring.size());
        for (int id : ring) {
            const size_t k = static_cast<size_t>(id) * 3;
            shank.push_back(vertex(m, {m.verts[k], shaftLength, m.verts[k + 2]}));
        }
        for (size_t i = 0; i < ring.size(); ++i) {
            const size_t j = (i + 1) % ring.size();
            quad(m, ring[i], ring[j], shank[j], shank[i]);
        }
        return shank;
    }
    return ring;
}

Mesh bolt(const Params& p) {
    const double d = get(p, "diameter", 0.008), pitch = get(p, "pitch", 0.00125), lengthY = get(p, "length", 0.03);
    const double headD = get(p, "headDiameter", 1.625 * d), headH = get(p, "headHeight", 0.6625 * d);
    const double threadLength = get(p, "threadLength", lengthY);
    const int style = static_cast<int>(get(p, "headType", 0));
    const double radialDivisions = get(p, "radialDivisions", 48);
    if (d <= 0 || pitch <= 0 || pitch >= d / 2 || lengthY <= 0 || threadLength <= 0 ||
        threadLength > lengthY || headD <= d || headH <= 0 || style < 0 || style > 3 ||
        !std::isfinite(radialDivisions) || radialDivisions < 12 || radialDivisions > 128 ||
        std::floor(radialDivisions) != radialDivisions)
        throw std::invalid_argument("Invalid bolt dimensions, head type, or radial divisions.");
    Mesh m;
    const std::vector<int> shaftTop = boltThreadedShaft(m, d, pitch, threadLength, lengthY,
        static_cast<int>(radialDivisions));
    const int n = static_cast<int>(shaftTop.size());
    std::vector<double> angles(n);
    for (int j = 0; j < n; ++j) {
        const size_t k = static_cast<size_t>(shaftTop[j]) * 3;
        angles[j] = std::atan2(m.verts[k + 2], m.verts[k]);
        if (angles[j] < 0) angles[j] += 2.0 * kPi;
    }
    const int base = static_cast<int>(m.verts.size() / 3);
    const int headRings = style == 2 ? 6 : 2;
    for (int ring = 0; ring < headRings; ++ring) {
        for (int j = 0; j < n; ++j) {
            const double a = angles[j];
            const double t = static_cast<double>(ring) / (headRings - 1);
            double r = headD / 2.0;
            if (style == 0) r = headD / (2.0 * std::cos(std::fmod(a + kPi / 6.0, kPi / 3.0) - kPi / 6.0));
            if (style == 2) r *= std::sqrt(std::max(0.01, 1.0 - t * t));
            if (style == 3) r = d / 2.0 + (headD - d) * t / 2.0;
            vertex(m, {r * std::cos(a), lengthY + t * headH, r * std::sin(a)});
        }
    }
    for (int ring = 0; ring < headRings - 1; ++ring) {
        for (int j = 0; j < n; ++j) {
            const int k = (j + 1) % n;
            quad(m, base + ring * n + j, base + ring * n + k,
                 base + (ring + 1) * n + k, base + (ring + 1) * n + j);
        }
    }
    const size_t undersideStart = m.faces.size();
    for (int j = 0; j < n; ++j) {
        const int k = (j + 1) % n;
        quad(m, shaftTop[j], base + j, base + k, shaftTop[k]);
    }
    const int topBase = base + (headRings - 1) * n;
    if (style == 1) {
        const int socketTop = static_cast<int>(m.verts.size() / 3);
        for (int ring = 0; ring < 2; ++ring) {
            for (int j = 0; j < n; ++j) {
                const double a = angles[j];
                const double r = d * 0.32 / std::cos(std::fmod(a + kPi / 6.0, kPi / 3.0) - kPi / 6.0);
                vertex(m, {r * std::cos(a), lengthY + headH - (ring ? headH * 0.55 : 0.0), r * std::sin(a)});
            }
        }
        for (int j = 0; j < n; ++j) {
            const int k = (j + 1) % n;
            quad(m, topBase + j, topBase + k, socketTop + k, socketTop + j);
            quad(m, socketTop + j, socketTop + k, socketTop + n + k, socketTop + n + j);
        }
        std::vector<int> floor;
        for (int j = 0; j < n; ++j) floor.push_back(socketTop + n + j);
        m.faces.push_back(std::move(floor));
    } else {
        std::vector<int> top;
        for (int j = 0; j < n; ++j) top.push_back(topBase + j);
        m.faces.push_back(std::move(top));
    }
    flip(m);
    for (size_t i = undersideStart; i < undersideStart + n; ++i)
        std::reverse(m.faces[i].begin(), m.faces[i].end());
    return m;
}

Mesh nut(const Params& p) {
    const double d = get(p, "diameter", 0.008), pitch = get(p, "pitch", 0.00125);
    const double across = get(p, "acrossFlats", 0.013), height = get(p, "height", 0.0065);
    const int style = static_cast<int>(get(p, "nutType", 0));
    if (d <= 0 || pitch <= 0 || pitch >= d / 2 || across <= d || height <= 0 || style < 0 || style > 2)
        throw std::invalid_argument("Invalid nut dimensions or type.");
    Mesh m;
    constexpr int n = 48;
    threadedShaft(m, d, pitch, height, n, true);
    const int outer = static_cast<int>(m.verts.size() / 3);
    const int exteriorRings = style == 2 ? 4 : 2;
    for (int ring = 0; ring < exteriorRings; ++ring) {
        for (int j = 0; j < n; ++j) {
            const double a = 2.0 * kPi * j / n;
            const bool flange = style == 2 && ring < 2;
            const double r = flange ? across * 0.8 : across / (2.0 * std::cos(std::fmod(a + kPi / 6.0, kPi / 3.0) - kPi / 6.0));
            const double y = style == 2 ? (ring < 3 ? height * 0.2 * ring / 2.0 : height) : (ring ? height : 0.0);
            vertex(m, {r * std::cos(a), y, r * std::sin(a)});
        }
    }
    const int innerTop = outer - n;
    for (int ring = 0; ring < exteriorRings - 1; ++ring) {
        for (int j = 0; j < n; ++j) {
            const int k = (j + 1) % n;
            quad(m, outer + ring * n + j, outer + ring * n + k,
                 outer + (ring + 1) * n + k, outer + (ring + 1) * n + j);
        }
    }
    const int outerTop = outer + (exteriorRings - 1) * n;
    const size_t capStart = m.faces.size();
    for (int j = 0; j < n; ++j) {
        const int k = (j + 1) % n;
        quad(m, outerTop + j, outerTop + k, innerTop + k, innerTop + j);
        quad(m, k, j, outer + j, outer + k);
    }
    flip(m);
    for (size_t i = capStart + 1; i < m.faces.size(); i += 2)
        std::reverse(m.faces[i].begin(), m.faces[i].end());
    return m;
}

Mesh rope(const Params& p, const std::vector<float>& rawPath) {
    const double diameter = get(p, "diameter", 0.008), lengthY = get(p, "length", 0.3), lay = get(p, "layLength", 0.04);
    const int strands = std::clamp(static_cast<int>(get(p, "strands", 12)), 4, 24);
    if (diameter <= 0 || lengthY <= 0 || lay <= diameter)
        throw std::invalid_argument("Invalid rope diameter, length, or lay length.");
    std::vector<V> rail;
    if (rawPath.size() >= 6 && rawPath.size() % 3 == 0) {
        for (size_t i = 0; i < rawPath.size(); i += 3)
            rail.push_back({rawPath[i], rawPath[i + 1], rawPath[i + 2]});
    } else {
        rail = {{0, 0, 0}, {0, lengthY, 0}};
    }
    double total = 0;
    for (size_t i = 1; i < rail.size(); ++i) total += length(rail[i] - rail[i - 1]);
    if (total <= 1e-8) throw std::invalid_argument("Rope path has zero length.");
    const int steps = static_cast<int>(std::clamp(std::ceil(total / lay * 64.0), 32.0, 4096.0));
    std::vector<V> centers;
    centers.reserve(steps + 1);
    for (int i = 0; i <= steps; ++i) {
        double distance = total * i / steps;
        for (size_t k = 1; k < rail.size(); ++k) {
            const double segment = length(rail[k] - rail[k - 1]);
            if (distance <= segment || k == rail.size() - 1) {
                centers.push_back(rail[k - 1] + (rail[k] - rail[k - 1]) * (segment > 0 ? std::clamp(distance / segment, 0.0, 1.0) : 0.0));
                break;
            }
            distance -= segment;
        }
    }
    Mesh m;
    const double packing = std::sin(kPi / strands);
    const double strandRadius = diameter * packing / (2.0 * (1.0 + packing));
    const double orbit = diameter / 2.0 - strandRadius * 1.18;
    std::vector<V> frameN(steps + 1), frameB(steps + 1);
    V previousN;
    for (int i = 0; i <= steps; ++i) {
        const V tangent = unit(centers[std::min(i + 1, steps)] - centers[i == 0 ? 0 : i - 1]);
        V n;
        if (i == 0) {
            n = unit(cross(std::abs(tangent.y) < 0.9 ? V{0, 1, 0} : V{1, 0, 0}, tangent));
        } else {
            n = previousN - tangent * dot(previousN, tangent);
            n = length(n) > 1e-8 ? unit(n) : unit(cross(V{1, 0, 0}, tangent));
        }
        frameN[i] = n;
        frameB[i] = unit(cross(tangent, n));
        previousN = n;
    }
    for (int s = 0; s < strands; ++s) {
        std::vector<V> path;
        path.reserve(centers.size());
        for (int i = 0; i <= steps; ++i) {
            const double travel = total * i / steps / lay;
            const double hand = s % 2 == 0 ? 1.0 : -1.0;
            const double a = 2.0 * kPi * (static_cast<double>(s) / strands + hand * travel);
            const double crossing = std::sin(2.0 * kPi * travel * strands / 2.0 + s * kPi);
            const double r = orbit + strandRadius * 0.18 * crossing;
            path.push_back(centers[i] + (frameN[i] * std::cos(a) + frameB[i] * std::sin(a)) * r);
        }
        sweep(m, path, strandRadius, 8);
    }
    return m;
}

} // namespace

PrimitiveGenerator::PrimitiveMeshData MechanicalGeometry::Generate(
    const std::string& type,
    const Parameters& parameters,
    const std::vector<float>& pathPoints) {
    if (type == "gear") return gear(parameters);
    if (type == "spring") return spring(parameters);
    if (type == "bolt") return bolt(parameters);
    if (type == "nut") return nut(parameters);
    if (type == "rope") return rope(parameters, pathPoints);
    throw std::invalid_argument("Unknown mechanical primitive type: " + type);
}

} // namespace clay::primitives
