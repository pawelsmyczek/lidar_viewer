#include "lidar_viewer/linalg/Static2DMatrix.h"
#include "lidar_viewer/linalg/Svd.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace lidar_viewer::tests::units
{

using lidar_viewer::linalg::outer;
using lidar_viewer::linalg::Static2DMatrix;
using lidar_viewer::linalg::Svd3;
using lidar_viewer::linalg::Vector3D;

namespace
{

using Matrix3 = Static2DMatrix<double, 3, 3>;

/// 3x3 matrix from values given row by row
Matrix3 matrix3(const std::vector<double>& values)
{
    Matrix3 m;
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t col = 0; col < 3; ++col)
        {
            m(col, row) = values[row * 3 + col];
        }
    }
    return m;
}

/// Frobenius norm, computed with scaling so that it neither overflows nor underflows
double frobenius(const Matrix3& m)
{
    double largest = 0.0;
    for (const double x : m)
    {
        largest = std::max(largest, std::abs(x));
    }
    if (largest == 0.0)
    {
        return 0.0;
    }
    double sum = 0.0;
    for (const double x : m)
    {
        sum += (x / largest) * (x / largest);
    }
    return largest * std::sqrt(sum);
}

Matrix3 diagonal(const Vector3D<double>& s)
{
    Matrix3 d;
    for (size_t i = 0; i < 3; ++i)
    {
        d(i, i) = s[i];
    }
    return d;
}

Matrix3 reconstruct(const Svd3& svd)
{
    return svd.u * diagonal(svd.singularValues) * svd.v.transpose();
}

Matrix3 randomMatrix(std::mt19937& generator, const double scale = 1.0)
{
    std::uniform_real_distribution<double> element{-1.0, 1.0};
    Matrix3 m;
    for (double& x : m)
    {
        x = element(generator) * scale;
    }
    return m;
}

/// the decomposition is valid: A = U S Vᵀ, U and V orthonormal, singular values sorted and non-negative
void expectValidDecomposition(const Matrix3& a, const Svd3& svd, const double tolerance = 1e-13)
{
    const double size = std::max(frobenius(a), std::numeric_limits<double>::min());
    EXPECT_LE(frobenius(reconstruct(svd) - a) / size, tolerance) << "reconstruction";
    EXPECT_LE(frobenius(svd.u.transpose() * svd.u - Matrix3::identity()), tolerance) << "U orthonormal";
    EXPECT_LE(frobenius(svd.v.transpose() * svd.v - Matrix3::identity()), tolerance) << "V orthonormal";
    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_GE(svd.singularValues[i], 0.0) << "singular value " << i;
        EXPECT_TRUE(std::isfinite(svd.singularValues[i])) << "singular value " << i;
        if (i > 0)
        {
            EXPECT_LE(svd.singularValues[i], svd.singularValues[i - 1]) << "sorted at " << i;
        }
    }
}

} // namespace

TEST(SvdTest, IdentityHasSingularValuesOne)
{
    const auto svd = Svd3{}(Matrix3::identity());

    EXPECT_DOUBLE_EQ(svd.singularValues[0], 1.0);
    EXPECT_DOUBLE_EQ(svd.singularValues[1], 1.0);
    EXPECT_DOUBLE_EQ(svd.singularValues[2], 1.0);
    expectValidDecomposition(Matrix3::identity(), svd);
}

TEST(SvdTest, DiagonalMatrixGivesTheSortedAbsoluteValues)
{
    const auto a = matrix3({-2, 0, 0,
                             0, 3, 0,
                             0, 0, -0.5});

    const auto svd = Svd3{}(a);

    EXPECT_NEAR(svd.singularValues[0], 3.0, 1e-14);
    EXPECT_NEAR(svd.singularValues[1], 2.0, 1e-14);
    EXPECT_NEAR(svd.singularValues[2], 0.5, 1e-14);
    expectValidDecomposition(a, svd);
}

TEST(SvdTest, RotationMatrixHasAllSingularValuesOne)
{
    const double c = std::cos(0.7);
    const double s = std::sin(0.7);
    const auto rotation = matrix3({c, -s, 0,
                                   s,  c, 0,
                                   0,  0, 1});

    const auto svd = Svd3{}(rotation);

    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(svd.singularValues[i], 1.0, 1e-14) << "singular value " << i;
    }
    expectValidDecomposition(rotation, svd);
}

TEST(SvdTest, PermutationMatrixHasAllSingularValuesOne)
{
    const auto permutation = matrix3({0, 1, 0,
                                      1, 0, 0,
                                      0, 0, 1});

    const auto svd = Svd3{}(permutation);

    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(svd.singularValues[i], 1.0, 1e-14) << "singular value " << i;
    }
    expectValidDecomposition(permutation, svd);
}

TEST(SvdTest, RecoversKnownSingularValuesOfARotatedScaling)
{
    // A = Rz * diag(5, 3, 1) * Rx has exactly the singular values 5, 3, 1
    const double cz = std::cos(0.4), sz = std::sin(0.4);
    const double cx = std::cos(0.9), sx = std::sin(0.9);
    const auto rz = matrix3({cz, -sz, 0,
                             sz,  cz, 0,
                             0,   0,  1});
    const auto rx = matrix3({1, 0,   0,
                             0, cx, -sx,
                             0, sx,  cx});
    const auto a = rz * diagonal(Vector3D<double>{{5.0, 3.0, 1.0}}) * rx;

    const auto svd = Svd3{}(a);

    EXPECT_NEAR(svd.singularValues[0], 5.0, 1e-13);
    EXPECT_NEAR(svd.singularValues[1], 3.0, 1e-13);
    EXPECT_NEAR(svd.singularValues[2], 1.0, 1e-13);
    expectValidDecomposition(a, svd);
}

TEST(SvdTest, RandomMatricesAreDecomposedAccurately)
{
    std::mt19937 generator{7};
    for (int i = 0; i < 1000; ++i)
    {
        const auto a = randomMatrix(generator);
        expectValidDecomposition(a, Svd3{}(a));
    }
}

TEST(SvdTest, RandomMatricesOfVeryDifferentMagnitudesAreDecomposedAccurately)
{
    std::mt19937 generator{11};
    std::uniform_real_distribution<double> exponent{-8.0, 8.0};
    for (int i = 0; i < 1000; ++i)
    {
        const auto a = randomMatrix(generator, std::pow(10.0, exponent(generator)));
        expectValidDecomposition(a, Svd3{}(a));
    }
}

TEST(SvdTest, ProductOfSingularValuesIsTheAbsoluteDeterminant)
{
    std::mt19937 generator{3};
    for (int i = 0; i < 200; ++i)
    {
        const auto a = randomMatrix(generator);

        const auto svd = Svd3{}(a);

        const double product = svd.singularValues[0] * svd.singularValues[1] * svd.singularValues[2];
        EXPECT_NEAR(product, std::abs(a.determinant()), 1e-13);
    }
}

TEST(SvdTest, TransposeHasTheSameSingularValues)
{
    std::mt19937 generator{5};
    for (int i = 0; i < 200; ++i)
    {
        const auto a = randomMatrix(generator);

        const auto svd = Svd3{}(a);
        const auto transposed = Svd3{}(a.transpose());

        for (size_t k = 0; k < 3; ++k)
        {
            EXPECT_NEAR(svd.singularValues[k], transposed.singularValues[k], 1e-13) << "singular value " << k;
        }
    }
}

TEST(SvdTest, ScalingTheMatrixScalesTheSingularValues)
{
    std::mt19937 generator{9};
    const auto a = randomMatrix(generator);

    const auto svd = Svd3{}(a);
    const auto scaled = Svd3{}(a * 4.0);
    const auto negated = Svd3{}(a * -1.0);

    for (size_t k = 0; k < 3; ++k)
    {
        EXPECT_NEAR(scaled.singularValues[k], 4.0 * svd.singularValues[k], 1e-12) << "singular value " << k;
        EXPECT_NEAR(negated.singularValues[k], svd.singularValues[k], 1e-13) << "singular value " << k;
    }
}

TEST(SvdTest, RankOneMatrixHasASingleNonZeroSingularValue)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{-1.0, 0.5, 2.0}};
    const auto rankOne = outer(a, b);

    const auto svd = Svd3{}(rankOne);

    const double expected = std::sqrt(14.0) * std::sqrt(5.25);   // |a| |b|
    EXPECT_NEAR(svd.singularValues[0], expected, 1e-13);
    EXPECT_NEAR(svd.singularValues[1], 0.0, 1e-13);
    EXPECT_NEAR(svd.singularValues[2], 0.0, 1e-13);
    expectValidDecomposition(rankOne, svd);   // U and V stay orthonormal although two columns had no data
}

TEST(SvdTest, MatrixOfOnesIsRankOne)
{
    Matrix3 ones;
    for (double& x : ones)
    {
        x = 1.0;
    }

    const auto svd = Svd3{}(ones);

    EXPECT_NEAR(svd.singularValues[0], 3.0, 1e-14);
    EXPECT_NEAR(svd.singularValues[1], 0.0, 1e-14);
    EXPECT_NEAR(svd.singularValues[2], 0.0, 1e-14);
    expectValidDecomposition(ones, svd);
}

TEST(SvdTest, RankTwoMatrixHasAZeroThirdSingularValue)
{
    const auto rankTwo = outer(Vector3D<double>{{1.0, 2.0, 3.0}}, Vector3D<double>{{-1.0, 0.5, 2.0}})
                         + outer(Vector3D<double>{{0.0, 1.0, -1.0}}, Vector3D<double>{{2.0, 1.0, 0.0}});

    const auto svd = Svd3{}(rankTwo);

    EXPECT_GT(svd.singularValues[1], 1.0);
    EXPECT_NEAR(svd.singularValues[2], 0.0, 1e-13);
    expectValidDecomposition(rankTwo, svd);
}

TEST(SvdTest, ZeroMatrixHasZeroSingularValuesAndOrthonormalFactors)
{
    const auto svd = Svd3{}(Matrix3{});

    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_DOUBLE_EQ(svd.singularValues[i], 0.0) << "singular value " << i;
    }
    expectValidDecomposition(Matrix3{}, svd);
}

TEST(SvdTest, NearlySingularMatrixShowsASmallSingularValue)
{
    auto a = outer(Vector3D<double>{{1.0, 2.0, 3.0}}, Vector3D<double>{{-1.0, 0.5, 2.0}})
             + outer(Vector3D<double>{{0.0, 1.0, -1.0}}, Vector3D<double>{{2.0, 1.0, 0.0}});
    a(2, 0) += 1e-9;   // takes it away from rank two

    const auto svd = Svd3{}(a);

    EXPECT_GT(svd.singularValues[2], 1e-11);
    EXPECT_LT(svd.singularValues[2], 1e-8);
    expectValidDecomposition(a, svd);
}

TEST(SvdTest, VeryLargeMatrixDoesNotOverflow)
{
    auto a = matrix3({1, 1, 1,
                      1, 3, 1,
                      1, 1, 1});
    a = a * 1e150;

    const auto svd = Svd3{}(a);

    EXPECT_NEAR(svd.singularValues[0] / 1e150, 4.0, 1e-12);
    EXPECT_NEAR(svd.singularValues[1] / 1e150, 1.0, 1e-12);
    expectValidDecomposition(a, svd);
}

TEST(SvdTest, VerySmallMatrixDoesNotUnderflow)
{
    auto a = matrix3({1, 1, 1,
                      1, 3, 1,
                      1, 1, 1});
    a = a * 1e-200;

    const auto svd = Svd3{}(a);

    EXPECT_NEAR(svd.singularValues[0] / 1e-200, 4.0, 1e-12);
    EXPECT_NEAR(svd.singularValues[1] / 1e-200, 1.0, 1e-12);
    expectValidDecomposition(a, svd);
}

TEST(SvdTest, DoesNotModifyTheInput)
{
    const auto a = matrix3({2, -3, 1,
                            2,  0, -1,
                            1,  4, 5});

    const auto svd = Svd3{}(a);
    (void) svd;

    EXPECT_DOUBLE_EQ(a(0, 0), 2.0);
    EXPECT_DOUBLE_EQ(a(1, 0), -3.0);
    EXPECT_DOUBLE_EQ(a(2, 2), 5.0);
}

TEST(SvdTest, CanBeCalledOnAConstFunctionObject)
{
    const Svd3 decompose{};

    const auto svd = decompose(Matrix3::identity());

    EXPECT_DOUBLE_EQ(svd.singularValues[0], 1.0);
}

TEST(SvdTest, SingularVectorsMapEachOtherThroughTheMatrix)
{
    // A v_i = s_i u_i for every singular triplet
    const auto a = matrix3({2, -3, 1,
                            2,  0, -1,
                            1,  4, 5});

    const auto svd = Svd3{}(a);

    for (size_t i = 0; i < 3; ++i)
    {
        const Vector3D<double> v{{svd.v(i, 0), svd.v(i, 1), svd.v(i, 2)}};
        const auto av = a * v;
        for (size_t r = 0; r < 3; ++r)
        {
            EXPECT_NEAR(av[r], svd.singularValues[i] * svd.u(i, r), 1e-13) << "triplet " << i << ", row " << r;
        }
    }
}

} // namespace lidar_viewer::tests::units
