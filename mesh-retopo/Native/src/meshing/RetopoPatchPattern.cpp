#include "meshing/RetopoPatchPattern.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <utility>

namespace clay::retopo {
namespace {
using Quad = std::array<int, 4>;
using Edge = std::pair<int, int>;
Edge Key(int a, int b) {
    return std::minmax(a, b);
}

struct Seed {
    std::vector<int>  counts;
    std::vector<Quad> quads;
    int               vertices;
    Edge              xEdge;
    Edge              yEdge;
    std::vector<int>  xFlow;
    std::vector<int>  yFlow;
};

const std::vector<Seed>& Seeds(int n) {
    static const std::vector<Seed> triangle = {
        {{2, 1, 1}, {{0, 1, 2, 3}}, 4, {}, {}, {0, 0, 0}, {0, 0, 0}},
        {{4, 1, 1}, {{0, 1, 6, 5}, {1, 2, 3, 6}, {3, 4, 5, 6}}, 7, {0, 1}, {}, {2, 0, 0}, {0, 0, 0}}};
    static const std::vector<Seed> rectangle = {
        {{1, 1, 1, 1}, {{0, 1, 2, 3}}, 4, {}, {}, {0, 0, 0, 0}, {0, 0, 0, 0}},
        {{2, 2, 1, 1}, {{0, 1, 6, 5}, {1, 2, 3, 6}, {6, 3, 4, 5}}, 7, {0, 1}, {}, {1, 1, 0, 0}, {0, 0, 0, 0}},
        {{3, 1, 1, 1}, {{0, 1, 4, 5}, {1, 2, 3, 4}}, 6, {1, 2}, {0, 5}, {1, 1, 0, 0}, {1, 0, 0, 1}},
        {{3, 1, 1, 1},
         {{0, 1, 6, 5}, {1, 2, 7, 6}, {2, 3, 4, 7}, {6, 7, 4, 5}},
         8,
         {0, 1},
         {},
         {2, 0, 0, 0},
         {0, 0, 0, 0}},
        {{4, 2, 1, 1},
         {{0, 1, 8, 7}, {1, 2, 9, 8}, {2, 3, 10, 9}, {3, 4, 5, 10}, {10, 5, 6, 9}, {9, 6, 7, 8}},
         11,
         {0, 1},
         {2, 3},
         {2, 0, 0, 0},
         {1, 1, 0, 0}}};
    static const std::vector<Seed> pentagon = {
        {{2, 1, 1, 1, 1}, {{0, 1, 4, 5}, {1, 2, 3, 4}}, 6, {}, {}, {0, 0, 0, 0, 0}, {0, 0, 0, 0, 0}},
        {{2, 1, 1, 1, 1}, {{0, 1, 2, 3}, {0, 3, 4, 5}}, 6, {0, 1}, {}, {1, 1, 0, 0, 0}, {0, 0, 0, 0, 0}},
        {{4, 1, 1, 1, 1},
         {{0, 1, 9, 8}, {1, 2, 3, 9}, {3, 4, 8, 9}, {0, 8, 6, 7}, {8, 4, 5, 6}},
         10,
         {0, 1},
         {},
         {2, 0, 0, 0, 0},
         {0, 0, 0, 0, 0}},
        {{5, 2, 1, 1, 1},
         {{0, 1, 10, 9},
          {1, 2, 11, 10},
          {2, 3, 12, 11},
          {3, 4, 13, 12},
          {4, 5, 6, 13},
          {13, 6, 7, 12},
          {12, 7, 8, 11},
          {11, 8, 9, 10}},
         14,
         {0, 1},
         {3, 4},
         {2, 0, 0, 0, 0},
         {1, 1, 0, 0, 0}}};
    static const std::vector<Seed> hexagon = {
        {{1, 1, 1, 1, 1, 1}, {{0, 1, 2, 5}, {5, 2, 3, 4}}, 6, {0, 1}, {}, {1, 0, 0, 1, 0, 0}, {0, 0, 0, 0, 0, 0}},
        {{2, 2, 1, 1, 1, 1},
         {{0, 1, 9, 8}, {1, 2, 3, 9}, {9, 3, 4, 8}, {8, 4, 5, 6}, {8, 6, 7, 0}},
         10,
         {0, 1},
         {},
         {1, 1, 0, 0, 0, 0},
         {0, 0, 0, 0, 0, 0}},
        {{3, 1, 1, 1, 1, 1},
         {{0, 1, 10, 8}, {1, 2, 11, 10}, {2, 3, 9, 11}, {10, 11, 9, 8}, {0, 8, 6, 7}, {8, 9, 5, 6}, {9, 3, 4, 5}},
         12,
         {0, 1},
         {1, 2},
         {2, 0, 0, 0, 0, 0},
         {1, 0, 0, 1, 0, 0}},
        {{4, 2, 1, 1, 1, 1},
         {{0, 1, 12, 9},
          {1, 2, 13, 12},
          {2, 3, 14, 13},
          {3, 4, 5, 14},
          {14, 5, 6, 13},
          {12, 13, 11, 10},
          {9, 12, 10, 8},
          {10, 11, 7, 8},
          {11, 13, 6, 7}},
         15,
         {0, 1},
         {2, 3},
         {2, 0, 0, 0, 0, 0},
         {1, 1, 0, 0, 0, 0}}};
    switch (n) {
    case 3:
        return triangle;
    case 4:
        return rectangle;
    case 5:
        return pentagon;
    default:
        return hexagon;
    }
}

RetopoPatchPattern Instantiate(const Seed& seed) {
    RetopoPatchPattern mesh;
    mesh.vertexCount   = seed.vertices;
    mesh.quads         = seed.quads;
    int       cursor   = 0;
    const int boundary = std::accumulate(seed.counts.begin(), seed.counts.end(), 0);
    for (int count : seed.counts) {
        std::vector<int> side;
        for (int j = 0; j <= count; ++j)
            side.push_back((cursor + j) % boundary);
        mesh.sides.push_back(std::move(side));
        cursor += count;
    }
    return mesh;
}

bool InsertFlow(RetopoPatchPattern& mesh, Edge start, int count) {
    if (count == 0)
        return true;
    std::map<Edge, std::vector<std::pair<size_t, int>>> incidence;
    for (size_t f = 0; f < mesh.quads.size(); ++f)
        for (int e = 0; e < 4; ++e)
            incidence[Key(mesh.quads[f][e], mesh.quads[f][(e + 1) % 4])].push_back({f, e});
    std::vector<Edge>     edges = {Key(start.first, start.second)};
    std::map<size_t, int> affected;
    std::set<Edge>        crossed = {edges.front()};
    for (size_t i = 0; i < edges.size(); ++i) {
        const auto found = incidence.find(edges[i]);
        if (found == incidence.end())
            return false;
        for (auto [face, edge] : found->second) {
            if (affected.contains(face))
                continue;
            affected.emplace(face, edge);
            const Quad& q        = mesh.quads[face];
            const Edge  opposite = Key(q[(edge + 2) % 4], q[(edge + 3) % 4]);
            if (crossed.insert(opposite).second)
                edges.push_back(opposite);
        }
    }
    std::map<Edge, std::vector<int>> split;
    for (Edge edge : edges) {
        auto& chain = split[edge];
        chain.push_back(edge.first);
        for (int i = 0; i < count; ++i)
            chain.push_back(mesh.vertexCount++);
        chain.push_back(edge.second);
    }
    auto chain = [&](int a, int b) {
        auto value = split.at(Key(a, b));
        if (a > b)
            std::reverse(value.begin(), value.end());
        return value;
    };
    std::vector<Quad> quads;
    for (size_t f = 0; f < mesh.quads.size(); ++f) {
        const Quad& q     = mesh.quads[f];
        const auto  found = affected.find(f);
        if (found == affected.end()) {
            quads.push_back(q);
            continue;
        }
        const int e = found->second;
        auto      a = chain(q[e], q[(e + 1) % 4]);
        auto      b = chain(q[(e + 3) % 4], q[(e + 2) % 4]);
        for (int i = 0; i <= count; ++i)
            quads.push_back({a[i], a[i + 1], b[i + 1], b[i]});
    }
    mesh.quads = std::move(quads);
    for (auto& side : mesh.sides) {
        std::vector<int> expanded;
        for (size_t j = 0; j + 1 < side.size(); ++j) {
            expanded.push_back(side[j]);
            if (split.contains(Key(side[j], side[j + 1]))) {
                auto values = chain(side[j], side[j + 1]);
                expanded.insert(expanded.end(), values.begin() + 1, values.end() - 1);
            }
        }
        expanded.push_back(side.back());
        side = std::move(expanded);
    }
    return true;
}

void PadSide(RetopoPatchPattern& mesh, size_t k, int rows) {
    const size_t n = mesh.sides.size();
    for (int row = 0; row < rows; ++row) {
        const auto       old = mesh.sides[k];
        std::vector<int> next(old.size());
        for (int& vertex : next)
            vertex = mesh.vertexCount++;
        for (size_t j = 0; j + 1 < old.size(); ++j)
            mesh.quads.push_back({old[j + 1], old[j], next[j], next[j + 1]});
        mesh.sides[(k + n - 1) % n].push_back(next.front());
        mesh.sides[(k + 1) % n].insert(mesh.sides[(k + 1) % n].begin(), next.back());
        mesh.sides[k] = std::move(next);
    }
}

std::vector<double> SolvePadding(const std::vector<int>& delta) {
    const int n = static_cast<int>(delta.size());
    if (n == 4) {
        if (delta[0] != delta[2] || delta[1] != delta[3] || delta[0] < 0 || delta[1] < 0)
            return {};
        return {double(delta[1] / 2), double(delta[0] / 2), double(delta[1] - delta[1] / 2),
                double(delta[0] - delta[0] / 2)};
    }
    double a[6][7] = {};
    for (int i = 0; i < n; ++i) {
        a[i][(i + n - 1) % n] = 1.0;
        a[i][(i + 1) % n]     = 1.0;
        a[i][n]               = delta[i];
    }
    for (int k = 0; k < n; ++k) {
        int pivot = k;
        while (pivot < n && std::abs(a[pivot][k]) < 1e-8)
            ++pivot;
        if (pivot == n)
            return {};
        for (int j = 0; j <= n; ++j)
            std::swap(a[k][j], a[pivot][j]);
        const double divisor = a[k][k];
        for (int j = k; j <= n; ++j)
            a[k][j] /= divisor;
        for (int i = 0; i < n; ++i)
            if (i != k) {
                const double factor = a[i][k];
                for (int j = k; j <= n; ++j)
                    a[i][j] -= factor * a[k][j];
            }
    }
    std::vector<double> result;
    for (int i = 0; i < n; ++i)
        result.push_back(a[i][n]);
    return result;
}

struct Solution {
    int              x = 0, y = 0, offset = 0, direction = 1, score = -1;
    std::vector<int> padding;
};

bool PaddingIntegers(const std::vector<double>& values, std::vector<int>& result) {
    if (values.empty())
        return false;
    result.clear();
    for (double value : values) {
        const double rounded = std::round(value);
        if (rounded < 0 || std::abs(value - rounded) > 1e-7)
            return false;
        result.push_back(static_cast<int>(rounded));
    }
    return true;
}

std::vector<Solution> FindSolutions(const Seed& seed, const std::vector<int>& counts, int pattern) {
    const int             n = static_cast<int>(counts.size());
    std::vector<Solution> solutions;
    for (int direction : {1, -1})
        for (int offset = 0; offset < n; ++offset) {
            Solution                     best;
            std::map<unsigned, Solution> alternatives;
            std::vector<int>             delta(n);
            int                          maxX = 0, maxY = 0;
            bool                         possible = true;
            bool                         hasX = false, hasY = false;
            for (int i = 0; i < n; ++i) {
                delta[i] = counts[(offset + direction * i + n * 2) % n] - seed.counts[i];
                if (delta[i] < 0) {
                    possible = false;
                    break;
                }
                if (seed.xFlow[i]) {
                    maxX = hasX ? std::min(maxX, delta[i] / seed.xFlow[i]) : delta[i] / seed.xFlow[i];
                    hasX = true;
                }
                if (seed.yFlow[i]) {
                    maxY = hasY ? std::min(maxY, delta[i] / seed.yFlow[i]) : delta[i] / seed.yFlow[i];
                    hasY = true;
                }
            }
            if (!possible)
                continue;
            if (n == 4) {
                int       x = 0, y = 0;
                const int d0 = delta[0] - delta[2], d1 = delta[1] - delta[3];
                switch (pattern) {
                case 0:
                    if (d0 || d1)
                        continue;
                    break;
                case 1:
                    if (d0 != d1)
                        continue;
                    x = d0;
                    break;
                case 2:
                    if ((d0 + d1) % 2)
                        continue;
                    x = (d0 + d1) / 2;
                    y = (d0 - d1) / 2;
                    break;
                case 3:
                    if (d1 || d0 % 2)
                        continue;
                    x = d0 / 2;
                    break;
                case 4:
                    if ((d0 - d1) % 2)
                        continue;
                    x = (d0 - d1) / 2;
                    y = d1;
                    break;
                }
                if (x < 0 || y < 0 || x > maxX || y > maxY)
                    continue;
                for (int i = 0; i < n; ++i)
                    delta[i] -= x * seed.xFlow[i] + y * seed.yFlow[i];
                std::vector<int> padding;
                if (!PaddingIntegers(SolvePadding(delta), padding))
                    continue;
                const int score = std::accumulate(padding.begin(), padding.end(), 0);
                solutions.push_back({x, y, offset, direction, score, std::move(padding)});
                continue;
            }
            auto base = SolvePadding(delta);
            auto dx   = SolvePadding(seed.xFlow);
            auto dy   = SolvePadding(seed.yFlow);
            for (int x = 0; x <= maxX; ++x)
                for (int y = 0; y <= maxY; ++y) {
                    std::vector<double> values(n);
                    for (int i = 0; i < n; ++i)
                        values[i] = base[i] - x * dx[i] - y * dy[i];
                    std::vector<int> padding;
                    if (!PaddingIntegers(values, padding))
                        continue;
                    const int score     = std::accumulate(padding.begin(), padding.end(), 0);
                    unsigned  signature = 0;
                    for (int i = 0; i < n; ++i)
                        if (padding[i] == 0)
                            signature |= 1u << i;
                    auto found = alternatives.find(signature);
                    if (found == alternatives.end() || score > found->second.score)
                        alternatives[signature] = {x, y, offset, direction, score, padding};
                    if (score > best.score)
                        best = {x, y, offset, direction, score, std::move(padding)};
                }
            if (best.score >= 0) {
                solutions.push_back(best);
                for (auto& [signature, alternative] : alternatives)
                    if (alternative.padding != best.padding || alternative.x != best.x || alternative.y != best.y)
                        solutions.push_back(std::move(alternative));
            }
        }
    std::stable_sort(solutions.begin(), solutions.end(),
                     [](const auto& a, const auto& b) { return a.score > b.score; });
    return solutions;
}

bool Validate(const RetopoPatchPattern& mesh, const std::vector<int>& counts) {
    std::map<Edge, std::pair<int, int>> edges;
    std::set<int>                       used;
    for (const Quad& q : mesh.quads) {
        if (std::set<int>(q.begin(), q.end()).size() != 4u)
            return false;
        for (int i = 0; i < 4; ++i) {
            if (q[i] < 0 || q[i] >= mesh.vertexCount)
                return false;
            used.insert(q[i]);
            auto& [incidence, orientation] = edges[Key(q[i], q[(i + 1) % 4])];
            ++incidence;
            orientation += q[i] < q[(i + 1) % 4] ? 1 : -1;
        }
    }
    std::set<Edge> boundary;
    for (size_t k = 0; k < counts.size(); ++k) {
        if (mesh.sides[k].size() != static_cast<size_t>(counts[k] + 1) ||
            mesh.sides[k].back() != mesh.sides[(k + 1) % counts.size()].front())
            return false;
        for (size_t i = 0; i + 1 < mesh.sides[k].size(); ++i)
            if (!boundary.insert(Key(mesh.sides[k][i], mesh.sides[k][i + 1])).second)
                return false;
    }
    for (const auto& [edge, state] : edges)
        if (boundary.contains(edge) ? state.first != 1 : (state.first != 2 || state.second != 0))
            return false;
    for (Edge edge : boundary)
        if (!edges.contains(edge))
            return false;
    return used.size() == static_cast<size_t>(mesh.vertexCount) && static_cast<long long>(used.size()) -
                                                                           static_cast<long long>(edges.size()) +
                                                                           static_cast<long long>(mesh.quads.size()) ==
                                                                       1;
}
} // namespace

bool VisitRetopoPatchPatterns(const std::vector<int>&                               sideCounts,
                              const std::function<bool(const RetopoPatchPattern&)>& accept, std::string& error) {
    error.clear();
    if (sideCounts.size() < 3u || sideCounts.size() > 6u) {
        error = "Pattern meshing supports patches with three to six corners. Split this patch with another guide.";
        return false;
    }
    long long perimeter = 0;
    for (int count : sideCounts) {
        if (count < 1 || count > 4096) {
            error = "Invalid patch side subdivision count.";
            return false;
        }
        perimeter += count;
    }
    if (perimeter % 2) {
        error = "An odd fixed boundary cannot be filled entirely with quads. Add or split a boundary edge.";
        return false;
    }
    if ((perimeter / 2 + 1) * (perimeter / 2 + 1) > 250000) {
        error = "Patch exceeds the Retopo mesh budget. Increase Spacing.";
        return false;
    }
    bool        generated = false;
    const auto& seeds     = Seeds(static_cast<int>(sideCounts.size()));
    for (size_t p = 0; p < seeds.size(); ++p) {
        for (const auto& solution : FindSolutions(seeds[p], sideCounts, static_cast<int>(p))) {
            auto result = Instantiate(seeds[p]);
            if (!InsertFlow(result, seeds[p].xEdge, solution.x) || !InsertFlow(result, seeds[p].yEdge, solution.y))
                continue;
            for (size_t k = 0; k < solution.padding.size(); ++k)
                PadSide(result, k, solution.padding[k]);
            auto sides = result.sides;
            for (size_t k = 0; k < sides.size(); ++k) {
                if (solution.direction < 0)
                    std::reverse(sides[k].begin(), sides[k].end());
                result.sides[(solution.offset + solution.direction * static_cast<int>(k) +
                              2 * static_cast<int>(sides.size())) %
                             sides.size()] = std::move(sides[k]);
            }
            if (solution.direction < 0)
                for (auto& q : result.quads)
                    std::reverse(q.begin(), q.end());
            if (!Validate(result, sideCounts))
                continue;
            generated = true;
            if (accept(result))
                return true;
        }
    }
    if (!generated)
        error = "No valid quad pattern was generated for this patch.";
    return false;
}

RetopoPatchPattern BuildRetopoPatchPattern(const std::vector<int>& sideCounts) {
    RetopoPatchPattern result;
    VisitRetopoPatchPatterns(
        sideCounts,
        [&](const auto& candidate) {
            result = candidate;
            return true;
        },
        result.error);
    return result;
}
} // namespace clay::retopo
