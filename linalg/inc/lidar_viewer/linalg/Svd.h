//
// Created by pawel on 9.10.2026.
//

#ifndef LIDAR_VIEWER_SVD_H
#define LIDAR_VIEWER_SVD_H
#include "Static2DMatrix.h"
#include "Vector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace lidar_viewer::linalg
{

/// Singular value decomposition of a 3x3 matrix: `A == u * diag(singularValues) * vᵀ`, the singular values sorted largest
/// first. `u` and `v` are orthogonal but may have determinant -1. Used as a function object: `Svd3{}(a)`.
struct Svd3 {
    using M3x3 = Static2DMatrix<double, 3, 3>;
    using Vec3D = Vector3D<double>;
    using Column = Vec3D;
    M3x3 u;
    Vec3D singularValues;      // sorted, largest first
    M3x3 v;       // A == u * diag(s) * vᵀ

    /// One-sided Jacobi (Hestenes) decomposition: the columns of `a` are rotated in pairs until orthogonal, which keeps small
    /// singular values accurate. The matrix is scaled by its largest element first; for a rank deficient matrix the missing
    /// columns of `u` are completed to an orthonormal basis.
    /// @param a the matrix to decompose
    /// @return the decomposition
    [[nodiscard]] Svd3 operator ()(const Static2DMatrix<double, 3, 3>& a) const
    {
        constexpr size_t N = 3;
        constexpr int maxSweeps = 30;
        constexpr double eps = std::numeric_limits<double>::epsilon();

        const double scale = *std::max_element(a.begin(), a.end(),
                                               [](double x, double y) { return std::abs(x) < std::abs(y); });
        const double inverseScale = scale != 0.0 ? 1.0 / std::abs(scale) : 0.0;

        std::array<Column, N> w{};   // columns of the scaled matrix, rotated until mutually orthogonal
        std::array<Column, N> vColumns{};   // columns of V: the accumulated rotations
        for (size_t c = 0; c < N; ++c)
        {
            for (size_t r = 0; r < N; ++r)
            {
                w[c][r] = a(c, r) * inverseScale;
            }
            vColumns[c][c] = 1.0;
        }

        // 1. rotate pairs of columns until every pair is orthogonal
        rotateColumnsUntilOrthogonal(maxSweeps,eps,w,vColumns);

        // 2. singular values are the column lengths, ordered from the largest
        std::array<size_t, N> order;
        auto sigma = getOrder(w,order);

        // 3. U is made of the normalised columns; the ones of zero singular values are completed
        std::array<Column, N> uColumns = createU(eps,w,order,sigma);

        // 4. assemble: V's columns follow the same order, the scaling goes back into the singular values
        Svd3 result;
        result.u = std::apply([](const auto& ... c) { return M3x3::fromColumns(c...); }, uColumns);
        result.v = M3x3::fromColumns(vColumns[order[0]], vColumns[order[1]], vColumns[order[2]]);
        const auto sigmaOrdered = Vec3D{{sigma[order[0]], sigma[order[1]], sigma[order[2]]}};
        result.singularValues = sigmaOrdered * std::abs(scale);
        return result;
    }

    template <std::size_t N>
    void rotateColumnsUntilOrthogonal(int maxSweeps, double eps, std::array<Vec3D, N>& w, std::array<Vec3D, N>& vColumns) const {
        constexpr std::array<std::array<size_t, 2>, 3> pairs{{{0, 1}, {0, 2}, {1, 2}}};
        for (int sweep = 0; sweep < maxSweeps; ++sweep)
        {
            bool rotated = false;
            for (const auto& [p, q] : pairs)
            {
                const double alpha = dot(w[p], w[p]);
                const double beta = dot(w[q], w[q]);
                const double gamma = dot(w[p], w[q]);
                if (std::abs(gamma) <= eps * std::sqrt(alpha * beta))
                {
                    continue;   // already orthogonal (this also covers a zero column)
                }
                const double zeta = (beta - alpha) / (2.0 * gamma);
                const double t = std::copysign(1.0, zeta) / (std::abs(zeta) + std::sqrt(1.0 + zeta * zeta));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = c * t;
                for (auto* columns : {&w, &vColumns})   // the same rotation for the columns of W and V
                {
                    const Column cp = (*columns)[p];
                    const Column cq = (*columns)[q];
                    (*columns)[p] = cp * c - cq * s;
                    (*columns)[q] = cp * s + cq * c;
                }
                rotated = true;
            }
            if (!rotated)
            {
                break;
            }
        }
    }

    template <std::size_t N>
    Vec3D getOrder(std::array<Column, N> w, std::array<size_t, N> &order) const
    {
        Vec3D sigma{};
        for (size_t i = 0; i < N; ++i)
        {
            sigma[i] = norm(w[i]);
        }
        order = {0, 1, 2};
        std::stable_sort(order.begin(), order.end(), [&sigma](size_t x, size_t y) { return sigma[x] > sigma[y]; });
        return sigma;
    }


    template <std::size_t N>
    std::array<Column, N> createU(double eps, std::array<Column, N> w, std::array<size_t, N> order, Vec3D sigma) const
    {
        const double tolerance = 3.0 * eps * sigma[order[0]];
        std::array<Column, N> uColumns{};
        size_t rank = 0;
        for (size_t i = 0; i < N; ++i)
        {
            if (sigma[order[i]] > tolerance)
            {
                uColumns[i] = w[order[i]] / sigma[order[i]];
                ++rank;
            }
        }
        if (rank == 0)
        {
            uColumns = {Column{{1, 0, 0}}, Column{{0, 1, 0}}, Column{{0, 0, 1}}};
        }
        else if (rank == 1)
        {
            const Column helper = leastAlignedAxis(uColumns[0]);
            uColumns[1] = normalised(helper - uColumns[0] * dot(helper, uColumns[0]));
            uColumns[2] = cross(uColumns[0], uColumns[1]);
        }
        else if (rank == 2)
        {
            uColumns[2] = cross(uColumns[0], uColumns[1]);
        }
        return uColumns;
    }
};

} // namespace lidar_viewer::linalg

#endif //LIDAR_VIEWER_SVD_H
