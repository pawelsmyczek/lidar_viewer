#ifndef LIDAR_VIEWER_SYMMETRICEIGEN_H
#define LIDAR_VIEWER_SYMMETRICEIGEN_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>

namespace lidar_viewer::linalg
{

/// Eigenvalues and eigenvectors of a symmetric matrix, see symmetricEigen().
/// @tparam N size of the matrix
template <size_t N>
struct SymmetricEigen
{
    /// eigenvalues, largest first
    std::array<double, N> values{};
    /// `vectors[k]` is the unit eigenvector belonging to `values[k]`; the vectors are mutually orthogonal
    std::array<std::array<double, N>, N> vectors{};
};

/// Eigen decomposition of a symmetric matrix by the classical Jacobi method (plane rotations zeroing off-diagonal elements);
/// simple and accurate for small matrices such as the 6x6 normal equations of a registration. Only the upper triangle is read.
/// @tparam N size of the matrix
/// @param matrix the symmetric matrix, `matrix[row][column]`
/// @return the eigenvalues, largest first, and the matching unit eigenvectors
template <size_t N>
SymmetricEigen<N> symmetricEigen(std::array<std::array<double, N>, N> matrix)
{
    constexpr int maxSweeps = 60;
    std::array<std::array<double, N>, N> v{};   // columns accumulate the rotations
    for (size_t i = 0; i < N; ++i)
    {
        v[i][i] = 1.0;
        for (size_t j = i + 1; j < N; ++j)
        {
            matrix[j][i] = matrix[i][j];   // symmetric by construction
        }
    }

    double total = 0.0;   // the size of the matrix, to judge "small" against
    for (const auto& row : matrix)
    {
        for (const auto element : row)
        {
            total += element * element;
        }
    }

    for (int sweep = 0; sweep < maxSweeps; ++sweep)
    {
        double offDiagonal = 0.0;
        for (size_t p = 0; p < N; ++p)
        {
            for (size_t q = p + 1; q < N; ++q)
            {
                offDiagonal += matrix[p][q] * matrix[p][q];
            }
        }
        if (offDiagonal <= 1e-30 * total || offDiagonal == 0.0)
        {
            break;
        }

        for (size_t p = 0; p < N; ++p)
        {
            for (size_t q = p + 1; q < N; ++q)
            {
                const double apq = matrix[p][q];
                if (apq == 0.0)
                {
                    continue;
                }
                // the rotation by the angle with tan(angle) = t zeroes the element (p, q)
                const double theta = (matrix[q][q] - matrix[p][p]) / (2.0 * apq);
                const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0);
                const double s = t * c;

                for (size_t k = 0; k < N; ++k)   // columns p and q of the matrix
                {
                    const double kp = matrix[k][p];
                    const double kq = matrix[k][q];
                    matrix[k][p] = c * kp - s * kq;
                    matrix[k][q] = s * kp + c * kq;
                }
                for (size_t k = 0; k < N; ++k)   // rows p and q of the matrix
                {
                    const double pk = matrix[p][k];
                    const double qk = matrix[q][k];
                    matrix[p][k] = c * pk - s * qk;
                    matrix[q][k] = s * pk + c * qk;
                }
                for (size_t k = 0; k < N; ++k)   // columns p and q of the eigenvectors
                {
                    const double kp = v[k][p];
                    const double kq = v[k][q];
                    v[k][p] = c * kp - s * kq;
                    v[k][q] = s * kp + c * kq;
                }
            }
        }
    }

    std::array<size_t, N> order{};
    std::iota(order.begin(), order.end(), size_t{0});
    std::sort(order.begin(), order.end(), [&matrix](const size_t a, const size_t b) { return matrix[a][a] > matrix[b][b]; });

    SymmetricEigen<N> result;
    for (size_t k = 0; k < N; ++k)
    {
        result.values[k] = matrix[order[k]][order[k]];
        for (size_t i = 0; i < N; ++i)
        {
            result.vectors[k][i] = v[i][order[k]];
        }
    }
    return result;
}

} // namespace lidar_viewer::linalg

#endif //LIDAR_VIEWER_SYMMETRICEIGEN_H
