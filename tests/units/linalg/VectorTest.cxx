#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <cmath>
#include <type_traits>

namespace lidar_viewer::tests::units
{

using lidar_viewer::linalg::Point;
using lidar_viewer::linalg::cross;
using lidar_viewer::linalg::dot;
using lidar_viewer::linalg::leastAlignedAxis;
using lidar_viewer::linalg::norm;
using lidar_viewer::linalg::normalised;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::squaredNorm;
using lidar_viewer::linalg::Vector;
using lidar_viewer::linalg::toPoint;
using lidar_viewer::linalg::toVector;
using lidar_viewer::linalg::Vector3D;
using lidar_viewer::linalg::VectorOf;

TEST(VectorTest, ToVectorKeepsTheCoordinates)
{
    const Point3D<double> p{{1.5, -2.0, 3.25}};

    const auto v = toVector<double>(p);

    EXPECT_DOUBLE_EQ(v[0], 1.5);
    EXPECT_DOUBLE_EQ(v[1], -2.0);
    EXPECT_DOUBLE_EQ(v[2], 3.25);
}

TEST(VectorTest, ToVectorConvertsTheCoordinateType)
{
    const Point3D<float> p{{1.5f, -2.0f, 3.25f}};

    const auto v = toVector<double>(p);

    static_assert(std::is_same_v<std::remove_const_t<decltype(v)>, Vector3D<double>>);
    EXPECT_DOUBLE_EQ(v[0], 1.5);
    EXPECT_DOUBLE_EQ(v[1], -2.0);
    EXPECT_DOUBLE_EQ(v[2], 3.25);
}

TEST(VectorTest, ToPointConvertsTheCoordinateType)
{
    const Vector3D<double> v{{1.5, -2.0, 3.25}};

    const auto p = toPoint<float>(v);

    static_assert(std::is_same_v<std::remove_const_t<decltype(p)>, Point3D<float>>);
    EXPECT_FLOAT_EQ(p[0], 1.5f);
    EXPECT_FLOAT_EQ(p[1], -2.0f);
    EXPECT_FLOAT_EQ(p[2], 3.25f);
}

TEST(VectorTest, ToPointTruncatesWhenConvertingToIntegers)
{
    const Vector3D<double> v{{1.9, -2.9, 3.5}};

    const auto p = toPoint<int>(v);

    EXPECT_EQ(p[0], 1);
    EXPECT_EQ(p[1], -2);
    EXPECT_EQ(p[2], 3);
}

TEST(VectorTest, ToVectorAndToPointRoundTrip)
{
    const Point3D<float> p{{1.5f, -2.0f, 3.25f}};

    const auto back = toPoint<float>(toVector<double>(p));

    EXPECT_FLOAT_EQ(back[0], p[0]);
    EXPECT_FLOAT_EQ(back[1], p[1]);
    EXPECT_FLOAT_EQ(back[2], p[2]);
}

TEST(VectorTest, ToVectorAndToPointWorkAtCompileTime)
{
    constexpr Point3D<float> p{{1.5f, 2.0f, 3.0f}};
    constexpr auto v = toVector<double>(p);
    static_assert(v[0] == 1.5 && v[1] == 2.0 && v[2] == 3.0);

    constexpr auto back = toPoint<float>(v);
    static_assert(back[0] == 1.5f && back[1] == 2.0f && back[2] == 3.0f);
    SUCCEED();
}

TEST(VectorTest, VectorOfAcceptsExactlyAVectorOfTheGivenTypeAndSize)
{
    static_assert(VectorOf<Vector3D<double>, double, 3>);
    static_assert(VectorOf<Vector<float, 5>, float, 5>);
    static_assert(!VectorOf<Point3D<double>, double, 3>);          // a Point is not a Vector

    static_assert(!VectorOf<Vector3D<double>, double, 2>);         // wrong size
    static_assert(!VectorOf<Vector3D<float>, double, 3>);          // wrong coordinate type
    static_assert(!VectorOf<const Vector3D<double>, double, 3>);   // no qualifiers
    static_assert(!VectorOf<double, double, 3>);                   // not a vector at all
    SUCCEED();
}

TEST(VectorTest, DotProductOfKnownVectors)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{4.0, -5.0, 6.0}};

    EXPECT_DOUBLE_EQ(dot(a, b), 12.0);   // 4 - 10 + 18
}

TEST(VectorTest, DotProductIsCommutativeAndZeroForOrthogonalVectors)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{-2.0, 1.0, 0.5}};

    EXPECT_DOUBLE_EQ(dot(a, b), dot(b, a));
    EXPECT_DOUBLE_EQ(dot(Vector3D<double>{{1.0, 0.0, 0.0}}, Vector3D<double>{{0.0, 5.0, 0.0}}), 0.0);
}

TEST(VectorTest, DotProductIsLinear)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{-2.0, 1.0, 0.5}};
    const Vector3D<double> c{{0.5, 0.5, -4.0}};

    EXPECT_NEAR(dot(a, b + c), dot(a, b) + dot(a, c), 1e-12);
    EXPECT_NEAR(dot(a * 3.0, b), 3.0 * dot(a, b), 1e-12);
}

TEST(VectorTest, DotProductWorksForOtherDimensionsAndTypes)
{
    EXPECT_DOUBLE_EQ((dot(Vector<double, 2>{{3.0, 4.0}}, Vector<double, 2>{{2.0, 1.0}})), 10.0);
    EXPECT_EQ((dot(Vector<int, 5>{{1, 2, 3, 4, 5}}, Vector<int, 5>{{5, 4, 3, 2, 1}})), 35);
    EXPECT_FLOAT_EQ((dot(Vector<float, 1>{{2.5f}}, Vector<float, 1>{{4.0f}})), 10.0f);
}

TEST(VectorTest, NormOfThreeFourFive)
{
    const Vector<double, 2> v{{3.0, 4.0}};

    EXPECT_DOUBLE_EQ(squaredNorm(v), 25.0);
    EXPECT_DOUBLE_EQ(norm(v), 5.0);
}

TEST(VectorTest, NormOfZeroVectorIsZeroAndSignDoesNotMatter)
{
    EXPECT_DOUBLE_EQ(norm(Vector3D<double>{}), 0.0);
    EXPECT_DOUBLE_EQ(norm(Vector3D<double>{{-1.0, -2.0, -2.0}}), 3.0);
}

TEST(VectorTest, NormalisedHasUnitLengthAndKeepsTheDirection)
{
    const Vector3D<double> v{{2.0, -3.0, 6.0}};   // length 7

    const auto unit = normalised(v);

    EXPECT_NEAR(norm(unit), 1.0, 1e-15);
    EXPECT_NEAR(unit[0], 2.0 / 7.0, 1e-15);
    EXPECT_NEAR(unit[1], -3.0 / 7.0, 1e-15);
    EXPECT_NEAR(unit[2], 6.0 / 7.0, 1e-15);
}

TEST(VectorTest, NormalisedDoesNotModifyTheVector)
{
    const Vector3D<double> v{{2.0, -3.0, 6.0}};

    const auto unit = normalised(v);
    (void) unit;

    EXPECT_DOUBLE_EQ(v[0], 2.0);
    EXPECT_DOUBLE_EQ(v[1], -3.0);
    EXPECT_DOUBLE_EQ(v[2], 6.0);
}

TEST(VectorTest, NormalisedZeroVectorIsNotFinite)
{
    const auto unit = normalised(Vector3D<double>{});

    EXPECT_FALSE(std::isfinite(unit[0]));
}

TEST(VectorTest, CrossProductOfTheUnitVectorsIsRightHanded)
{
    const Vector3D<double> x{{1.0, 0.0, 0.0}};
    const Vector3D<double> y{{0.0, 1.0, 0.0}};
    const Vector3D<double> z{{0.0, 0.0, 1.0}};

    const auto xy = cross(x, y);
    const auto yz = cross(y, z);
    const auto zx = cross(z, x);

    EXPECT_DOUBLE_EQ(xy[2], 1.0);
    EXPECT_DOUBLE_EQ(xy[0] + xy[1], 0.0);
    EXPECT_DOUBLE_EQ(yz[0], 1.0);
    EXPECT_DOUBLE_EQ(yz[1] + yz[2], 0.0);
    EXPECT_DOUBLE_EQ(zx[1], 1.0);
    EXPECT_DOUBLE_EQ(zx[0] + zx[2], 0.0);
}

TEST(VectorTest, CrossProductOfKnownVectors)
{
    const auto result = cross(Vector3D<double>{{1.0, 2.0, 3.0}}, Vector3D<double>{{4.0, 5.0, 6.0}});

    EXPECT_DOUBLE_EQ(result[0], -3.0);
    EXPECT_DOUBLE_EQ(result[1], 6.0);
    EXPECT_DOUBLE_EQ(result[2], -3.0);
}

TEST(VectorTest, CrossProductIsAntiCommutativeAndZeroForParallelVectors)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{-2.0, 1.0, 0.5}};

    const auto ab = cross(a, b);
    const auto ba = cross(b, a);
    const auto parallel = cross(a, a * 2.5);

    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_DOUBLE_EQ(ab[i], -ba[i]) << "coordinate " << i;
        EXPECT_DOUBLE_EQ(parallel[i], 0.0) << "coordinate " << i;
    }
}

TEST(VectorTest, CrossProductIsOrthogonalToBothInputsAndHasTheRightLength)
{
    const Vector3D<double> a{{1.0, 2.0, 3.0}};
    const Vector3D<double> b{{-2.0, 1.0, 0.5}};

    const auto c = cross(a, b);

    EXPECT_NEAR(dot(c, a), 0.0, 1e-12);
    EXPECT_NEAR(dot(c, b), 0.0, 1e-12);
    // Lagrange's identity: |a x b|^2 == |a|^2 |b|^2 - (a . b)^2
    EXPECT_NEAR(squaredNorm(c), squaredNorm(a) * squaredNorm(b) - dot(a, b) * dot(a, b), 1e-10);
}

TEST(VectorTest, DotCrossAndNormWorkAtCompileTime)
{
    constexpr Vector3D<int> a{{1, 2, 3}};
    constexpr Vector3D<int> b{{4, 5, 6}};
    static_assert(dot(a, b) == 32);
    static_assert(squaredNorm(a) == 14);
    constexpr auto c = cross(a, b);
    static_assert(c[0] == -3 && c[1] == 6 && c[2] == -3);
    SUCCEED();
}

TEST(VectorTest, LeastAlignedAxisIsTheAxisOfTheSmallestCoordinate)
{
    const auto fromX = leastAlignedAxis(Vector3D<double>{{0.1, 5.0, -3.0}});
    const auto fromY = leastAlignedAxis(Vector3D<double>{{4.0, -0.2, 3.0}});
    const auto fromZ = leastAlignedAxis(Vector3D<double>{{-4.0, 7.0, 0.5}});

    EXPECT_DOUBLE_EQ(fromX[0], 1.0);
    EXPECT_DOUBLE_EQ(fromX[1] + fromX[2], 0.0);
    EXPECT_DOUBLE_EQ(fromY[1], 1.0);
    EXPECT_DOUBLE_EQ(fromY[0] + fromY[2], 0.0);
    EXPECT_DOUBLE_EQ(fromZ[2], 1.0);
    EXPECT_DOUBLE_EQ(fromZ[0] + fromZ[1], 0.0);
}

TEST(VectorTest, LeastAlignedAxisUsesAbsoluteValuesAndTakesTheFirstOnTies)
{
    const auto negative = leastAlignedAxis(Vector3D<double>{{-0.1, 5.0, 3.0}});   // |-0.1| is the smallest
    EXPECT_DOUBLE_EQ(negative[0], 1.0);

    const auto tie = leastAlignedAxis(Vector3D<double>{{2.0, 1.0, -1.0}});
    EXPECT_DOUBLE_EQ(tie[1], 1.0);

    const auto zero = leastAlignedAxis(Vector3D<double>{});
    EXPECT_DOUBLE_EQ(zero[0], 1.0);
}

TEST(VectorTest, LeastAlignedAxisIsAUnitVectorNotParallelToTheInput)
{
    const Vector3D<double> v{{1.0, 2.0, 3.0}};

    const auto axis = leastAlignedAxis(v);

    EXPECT_DOUBLE_EQ(norm(axis), 1.0);
    // not parallel: a cross product with it is non-zero, so a vector orthogonal to v can be built
    EXPECT_GT(norm(cross(v, axis)), 0.1);
}

TEST(VectorTest, DefaultConstructedVectorIsZero)
{
    const Vector<double, 3> v;

    EXPECT_EQ(v[0], 0.0);
    EXPECT_EQ(v[1], 0.0);
    EXPECT_EQ(v[2], 0.0);
}

TEST(VectorTest, ConstructedFromAnArrayOfCoordinates)
{
    const Vector<int, 3> v({1, 2, 3});

    EXPECT_EQ(v[0], 1);
    EXPECT_EQ(v[1], 2);
    EXPECT_EQ(v[2], 3);
    EXPECT_EQ(v.at(1), 2);
    EXPECT_EQ(*v.data(), 1);
}

TEST(VectorTest, ConvertingConstructorCastsEveryCoordinate)
{
    const Vector<double, 3> v({1.9, -2.9, 3.5});

    const Vector<int, 3> converted{v};

    EXPECT_EQ(converted[0], 1);
    EXPECT_EQ(converted[1], -2);
    EXPECT_EQ(converted[2], 3);
}

TEST(VectorTest, UnaryMinusNegatesEveryCoordinate)
{
    const Vector<int, 3> v({1, -2, 3});

    const auto negated = -v;

    EXPECT_EQ(negated[0], -1);
    EXPECT_EQ(negated[1], 2);
    EXPECT_EQ(negated[2], -3);
    EXPECT_EQ(v[0], 1);
}

TEST(VectorTest, ToVectorAndToPointMatchTheExplicitConstructors)
{
    const Point3D<float> p({1.5f, 2.0f, 3.0f});

    EXPECT_DOUBLE_EQ(toVector<double>(p)[0], Vector3D<double>{p}[0]);
    EXPECT_FLOAT_EQ(toPoint<float>(Vector3D<double>{p})[2], 3.0f);
}

TEST(VectorTest, AdditionOperator)
{
    Vector<int, 3> p1({1, 2, 3});
    Vector<int, 3> p2({4, 5, 6});
    Vector<int, 3> result = p1 + p2;

    ASSERT_EQ(result[0], 5);
    ASSERT_EQ(result[1], 7);
    ASSERT_EQ(result[2], 9);
}

TEST(VectorTest, SubtractionOperator)
{
    Vector<int, 3> p1({5, 7, 9});
    Vector<int, 3> p2({1, 2, 3});
    Vector<int, 3> result = p1 - p2;

    ASSERT_EQ(result[0], 4);
    ASSERT_EQ(result[1], 5);
    ASSERT_EQ(result[2], 6);
}

TEST(VectorTest, AdditionAssignmentOperator)
{
    Vector<int, 2> p1({1, 2});
    Vector<int, 2> p2({3, 4});
    p1 += p2;

    ASSERT_EQ(p1[0], 4);
    ASSERT_EQ(p1[1], 6);
}

TEST(VectorTest, DivisionOperator)
{
    Vector<int, 2> p({10, 20});
    p = p / 2;

    ASSERT_EQ(p[0], 5);
    ASSERT_EQ(p[1], 10);
}

TEST(VectorTest, AdditionAndSubtractionWorkOnConstPoints)
{
    const Vector<int, 3> a({1, 2, 3});
    const Vector<int, 3> b({10, 20, 30});

    const auto sum = a + b;
    const auto difference = b - a;

    EXPECT_EQ(sum[0], 11);
    EXPECT_EQ(sum[1], 22);
    EXPECT_EQ(sum[2], 33);
    EXPECT_EQ(difference[0], 9);
    EXPECT_EQ(difference[1], 18);
    EXPECT_EQ(difference[2], 27);
}

TEST(VectorTest, AdditionAndSubtractionDoNotModifyTheOperands)
{
    const Vector<int, 2> a({1, 2});
    const Vector<int, 2> b({3, 4});

    const auto sum = a + b;
    const auto difference = a - b;
    (void) sum;
    (void) difference;

    EXPECT_EQ(a[0], 1);
    EXPECT_EQ(a[1], 2);
    EXPECT_EQ(b[0], 3);
    EXPECT_EQ(b[1], 4);
}

TEST(VectorTest, SubtractAssignSubtractsInPlace)
{
    Vector<int, 3> a({10, 20, 30});
    const Vector<int, 3> b({1, 2, 3});

    auto& result = (a -= b);

    EXPECT_EQ(&result, &a);
    EXPECT_EQ(a[0], 9);
    EXPECT_EQ(a[1], 18);
    EXPECT_EQ(a[2], 27);
}

TEST(VectorTest, ArithmeticWorksAtCompileTime)
{
    constexpr Vector<int, 3> a{{1, 2, 3}};
    constexpr Vector<int, 3> b{{10, 20, 30}};
    constexpr auto sum = a + b;
    constexpr auto difference = b - a;
    static_assert(sum[0] == 11 && sum[1] == 22 && sum[2] == 33);
    static_assert(difference[0] == 9 && difference[1] == 18 && difference[2] == 27);

    constexpr auto accumulated = [a]
    {
        Vector<int, 3> p{{1, 1, 1}};
        p += a;
        p -= Vector<int, 3>{{0, 1, 2}};
        return p;
    }();
    static_assert(accumulated[0] == 2 && accumulated[1] == 2 && accumulated[2] == 2);
    SUCCEED();
}

TEST(VectorTest, ArithmeticWorksForOtherDimensions)
{
    const Vector<double, 1> one1({2.0});
    const Vector<double, 1> one2({3.0});
    EXPECT_DOUBLE_EQ((one1 + one2)[0], 5.0);

    const Vector<int, 5> five1({1, 2, 3, 4, 5});
    const Vector<int, 5> five2({5, 4, 3, 2, 1});
    const auto sum = five1 + five2;
    for (size_t i = 0; i < 5; ++i)
    {
        EXPECT_EQ(sum[i], 6) << "coordinate " << i;
    }
}

TEST(VectorTest, DivisionReturnsANewVectorAndKeepsTheOperand)
{
    const Vector<double, 3> v({2.0, 4.0, 6.0});

    const auto halved = v / 2;

    EXPECT_DOUBLE_EQ(halved[0], 1.0);
    EXPECT_DOUBLE_EQ(halved[1], 2.0);
    EXPECT_DOUBLE_EQ(halved[2], 3.0);
    EXPECT_DOUBLE_EQ(v[0], 2.0);   // the operand is not modified
    EXPECT_DOUBLE_EQ(v[2], 6.0);
}

TEST(VectorTest, DivideAssignDividesInPlaceAndReturnsTheVector)
{
    Vector<double, 3> v({2.0, 4.0, 6.0});

    auto& result = (v /= 2);

    EXPECT_EQ(&result, &v);
    EXPECT_DOUBLE_EQ(v[0], 1.0);
    EXPECT_DOUBLE_EQ(v[1], 2.0);
    EXPECT_DOUBLE_EQ(v[2], 3.0);
}

TEST(VectorTest, MultiplyingByAScalarScalesEveryCoordinate)
{
    const Vector<double, 3> p({1.0, -2.0, 3.0});

    const auto scaled = p * 2.5;

    EXPECT_DOUBLE_EQ(scaled[0], 2.5);
    EXPECT_DOUBLE_EQ(scaled[1], -5.0);
    EXPECT_DOUBLE_EQ(scaled[2], 7.5);
}

TEST(VectorTest, MultiplyingByAScalarDoesNotModifyTheVector)
{
    const Vector<int, 3> p({1, 2, 3});

    const auto scaled = p * 10;
    (void) scaled;

    EXPECT_EQ(p[0], 1);
    EXPECT_EQ(p[1], 2);
    EXPECT_EQ(p[2], 3);
}

TEST(VectorTest, MultiplyingByZeroAndMinusOne)
{
    const Vector<int, 3> p({1, -2, 3});

    const auto zero = p * 0;
    const auto negated = p * -1;

    EXPECT_EQ(zero[0], 0);
    EXPECT_EQ(zero[1], 0);
    EXPECT_EQ(zero[2], 0);
    EXPECT_EQ(negated[0], -1);
    EXPECT_EQ(negated[1], 2);
    EXPECT_EQ(negated[2], -3);
}

TEST(VectorTest, ScalarOnTheLeftGivesTheSameResult)
{
    const Vector<double, 3> p({1.0, -2.0, 3.0});

    const auto left = 2.0 * p;
    const auto right = p * 2.0;

    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_DOUBLE_EQ(left[i], right[i]) << "coordinate " << i;
    }
}

TEST(VectorTest, MultiplyAssignScalesInPlace)
{
    Vector<float, 2> p({1.5f, -2.0f});

    auto& result = (p *= 2.0f);

    EXPECT_EQ(&result, &p);
    EXPECT_FLOAT_EQ(p[0], 3.0f);
    EXPECT_FLOAT_EQ(p[1], -4.0f);
}

TEST(VectorTest, ScalarOfAnotherArithmeticTypeIsConverted)
{
    const Vector<float, 2> p({1.5f, 2.0f});

    const auto scaled = p * 2;   // int scalar for a float point

    static_assert(std::is_same_v<std::remove_const_t<decltype(scaled)>, Vector<float, 2>>);
    EXPECT_FLOAT_EQ(scaled[0], 3.0f);
    EXPECT_FLOAT_EQ(scaled[1], 4.0f);
}

TEST(VectorTest, ScalarMultiplicationWorksAtCompileTime)
{
    constexpr Vector<int, 3> p{{1, 2, 3}};
    constexpr auto right = p * 3;
    constexpr auto left = 3 * p;
    static_assert(right[0] == 3 && right[1] == 6 && right[2] == 9);
    static_assert(left[0] == 3 && left[1] == 6 && left[2] == 9);
    SUCCEED();
}

TEST(VectorTest, ScalarMultiplicationWorksForOtherDimensions)
{
    const auto one = Vector<double, 1>({4.0}) * 0.5;
    EXPECT_DOUBLE_EQ(one[0], 2.0);

    const auto five = Vector<int, 5>({1, 2, 3, 4, 5}) * 2;
    for (size_t i = 0; i < 5; ++i)
    {
        EXPECT_EQ(five[i], static_cast<int>(2 * (i + 1))) << "coordinate " << i;
    }
}

TEST(VectorTest, AveragingBySumTimesInverseCount)
{
    // the use in a centroid: (p1 + p2 + p3) * (1 / 3)
    const Vector<double, 3> sum = Vector<double, 3>({3.0, 6.0, 9.0}) + Vector<double, 3>({3.0, 0.0, 3.0})
                                 + Vector<double, 3>({0.0, 0.0, 0.0});

    const auto mean = sum * (1.0 / 3.0);

    EXPECT_NEAR(mean[0], 2.0, 1e-12);
    EXPECT_NEAR(mean[1], 2.0, 1e-12);
    EXPECT_NEAR(mean[2], 4.0, 1e-12);
}

} // namespace lidar_viewer::tests::units
