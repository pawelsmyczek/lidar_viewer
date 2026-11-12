#include "lidar_viewer/linalg/SymmetricEigen.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>

namespace lidar_viewer::tests::units
{

using lidar_viewer::linalg::symmetricEigen;

namespace
{

template <size_t N>
std::array<std::array<double, N>, N> randomSymmetric(const unsigned seed)
{
    std::mt19937 generator{seed};
    std::uniform_real_distribution<double> value{-2.0, 2.0};
    std::array<std::array<double, N>, N> m{};
    for (size_t i = 0; i < N; ++i)
    {
        for (size_t j = i; j < N; ++j)
        {
            m[i][j] = m[j][i] = value(generator);
        }
    }
    return m;
}

} // namespace

TEST(SymmetricEigenTest, DiagonalMatrixGivesItsDiagonalSortedLargestFirst)
{
    const auto eigen = symmetricEigen<3>({{{1.0, 0.0, 0.0}, {0.0, 5.0, 0.0}, {0.0, 0.0, 3.0}}});

    EXPECT_NEAR(eigen.values[0], 5.0, 1e-12);
    EXPECT_NEAR(eigen.values[1], 3.0, 1e-12);
    EXPECT_NEAR(eigen.values[2], 1.0, 1e-12);
    EXPECT_NEAR(std::abs(eigen.vectors[0][1]), 1.0, 1e-12);   // the vector of 5 is the y axis
    EXPECT_NEAR(std::abs(eigen.vectors[1][2]), 1.0, 1e-12);
    EXPECT_NEAR(std::abs(eigen.vectors[2][0]), 1.0, 1e-12);
}

TEST(SymmetricEigenTest, KnownTwoByTwo)
{
    // [[2, 1], [1, 2]] has the eigenvalues 3 (vector (1, 1)/sqrt 2) and 1 (vector (1, -1)/sqrt 2)
    const auto eigen = symmetricEigen<2>({{{2.0, 1.0}, {1.0, 2.0}}});

    EXPECT_NEAR(eigen.values[0], 3.0, 1e-12);
    EXPECT_NEAR(eigen.values[1], 1.0, 1e-12);
    EXPECT_NEAR(std::abs(eigen.vectors[0][0]), std::sqrt(0.5), 1e-12);
    EXPECT_NEAR(eigen.vectors[0][0] * eigen.vectors[0][1], 0.5, 1e-12);    // same signs
    EXPECT_NEAR(eigen.vectors[1][0] * eigen.vectors[1][1], -0.5, 1e-12);   // opposite signs
}

TEST(SymmetricEigenTest, ReconstructsTheMatrixAndTheVectorsAreOrthonormal)
{
    for (unsigned seed = 1; seed <= 5; ++seed)
    {
        const auto m = randomSymmetric<6>(seed);
        const auto eigen = symmetricEigen<6>(m);

        for (size_t i = 0; i < 6; ++i)
        {
            for (size_t j = 0; j < 6; ++j)
            {
                // A == sum_k lambda_k v_k v_kT
                double rebuilt = 0.0;
                for (size_t k = 0; k < 6; ++k) { rebuilt += eigen.values[k] * eigen.vectors[k][i] * eigen.vectors[k][j]; }
                EXPECT_NEAR(rebuilt, m[i][j], 1e-10) << "seed " << seed << " element " << i << "," << j;

                double dot = 0.0;
                for (size_t k = 0; k < 6; ++k) { dot += eigen.vectors[i][k] * eigen.vectors[j][k]; }
                EXPECT_NEAR(dot, i == j ? 1.0 : 0.0, 1e-10);
            }
        }
        for (size_t k = 1; k < 6; ++k)
        {
            EXPECT_GE(eigen.values[k - 1], eigen.values[k]) << "sorted, seed " << seed;
        }
    }
}

TEST(SymmetricEigenTest, EachVectorSatisfiesTheEigenEquation)
{
    const auto m = randomSymmetric<6>(42u);
    const auto eigen = symmetricEigen<6>(m);

    for (size_t k = 0; k < 6; ++k)
    {
        for (size_t i = 0; i < 6; ++i)
        {
            double product = 0.0;
            for (size_t j = 0; j < 6; ++j) { product += m[i][j] * eigen.vectors[k][j]; }
            EXPECT_NEAR(product, eigen.values[k] * eigen.vectors[k][i], 1e-10);
        }
    }
}

TEST(SymmetricEigenTest, RankDeficientMatrixHasZeroEigenvalues)
{
    // a * aT has a single nonzero eigenvalue |a|^2, the other five are zero
    const std::array<double, 6> a{1.0, 2.0, 0.0, -1.0, 0.5, 3.0};
    std::array<std::array<double, 6>, 6> m{};
    for (size_t i = 0; i < 6; ++i) { for (size_t j = 0; j < 6; ++j) { m[i][j] = a[i] * a[j]; } }

    const auto eigen = symmetricEigen<6>(m);

    EXPECT_NEAR(eigen.values[0], 1.0 + 4.0 + 1.0 + 0.25 + 9.0, 1e-10);
    for (size_t k = 1; k < 6; ++k)
    {
        EXPECT_NEAR(eigen.values[k], 0.0, 1e-10);
    }
}

TEST(SymmetricEigenTest, ZeroMatrixDoesNotLoopForever)
{
    const auto eigen = symmetricEigen<3>({});

    for (const auto value : eigen.values)
    {
        EXPECT_EQ(value, 0.0);
    }
}

} // namespace lidar_viewer::tests::units
