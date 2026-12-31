#include "meshing/RetopoChartMath.h"

#include <Eigen/SparseCholesky>

namespace clay::retopo::detail {
// Symmetric positive weights give a Dirichlet system with a unique solution.
// Sparse direct factorization avoids accepting a poorly converged chart.
bool SolveDisk(std::vector<RetopoUV>& uv, const std::vector<std::map<int, double>>& graph,
               const std::vector<bool>& fixed) {
    std::vector<int> unknown(uv.size(), -1);
    int              count = 0;
    for (size_t i = 0; i < uv.size(); ++i)
        if (!fixed[i])
            unknown[i] = count++;
    if (!count)
        return true;
    Eigen::Matrix<double, Eigen::Dynamic, 2> rhs(count, 2);
    rhs.setZero();
    std::vector<Eigen::Triplet<double>> entries;
    for (size_t i = 0; i < uv.size(); ++i)
        if (!fixed[i]) {
            double sum = 0;
            for (const auto& [j, w] : graph[i]) {
                sum += w;
                if (!fixed[j])
                    entries.emplace_back(unknown[i], unknown[j], -w);
                else {
                    rhs(unknown[i], 0) += w * uv[j][0];
                    rhs(unknown[i], 1) += w * uv[j][1];
                }
            }
            if (sum <= 0)
                return false;
            entries.emplace_back(unknown[i], unknown[i], sum);
        }
    Eigen::SparseMatrix<double> matrix(count, count);
    matrix.setFromTriplets(entries.begin(), entries.end());
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(matrix);
    if (solver.info() != Eigen::Success)
        return false;
    const Eigen::Matrix<double, Eigen::Dynamic, 2> result = solver.solve(rhs);
    if (solver.info() != Eigen::Success || !result.allFinite())
        return false;
    if ((matrix * result - rhs).norm() > 1e-9 * std::max(1.0, rhs.norm()))
        return false;
    for (size_t i = 0; i < uv.size(); ++i)
        if (!fixed[i])
            uv[i] = {result(unknown[i], 0), result(unknown[i], 1)};
    return true;
}
} // namespace clay::retopo::detail
