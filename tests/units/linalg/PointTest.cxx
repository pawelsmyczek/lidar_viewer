#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <type_traits>

namespace lidar_viewer::tests::units
{

namespace
{

template <typename A, typename B>
constexpr bool canAdd = requires(A a, B b) { a + b; };

template <typename A, typename B>
constexpr bool canSubtract = requires(A a, B b) { a - b; };

template <typename A, typename S>
constexpr bool canMultiply = requires(A a, S s) { a * s; };

} // namespace


using lidar_viewer::linalg::Point;
using lidar_viewer::linalg::Vector;

TEST(PointTest, ConstructorInitialization)
{
    std::array<int, 3> values {1, 2, 3};
    Point<int, 3> p(values);

    ASSERT_EQ(p[0], 1);
    ASSERT_EQ(p[1], 2);
    ASSERT_EQ(p[2], 3);
}

TEST(PointTest, BracketOperator)
{
    Point<float, 2> p({4.5f, 5.5f});

    ASSERT_FLOAT_EQ(p[0], 4.5);
    ASSERT_FLOAT_EQ(p[1], 5.5);
}

TEST(PointTest, AtMethod)
{
    Point<float, 2> p({7.1f, 8.2f});

    ASSERT_FLOAT_EQ(p.at(0), 7.1);
    ASSERT_FLOAT_EQ(p.at(1), 8.2);
}

TEST(PointTest, DataMethod) {
    Point<int, 3> p({1, 2, 3});
    const int* data_ptr = p.data();

    ASSERT_EQ(data_ptr[0], 1);
    ASSERT_EQ(data_ptr[1], 2);
    ASSERT_EQ(data_ptr[2], 3);
}

TEST(PointTest, DefaultConstructor)
{
    Point<int, 2>{};
    // No direct check, but ensures default construction doesn't fail
}

// Test copy constructor
TEST(PointTest, CopyConstructor) {
    Point<int, 2> p1({1, 2});
    Point<int, 2> p2(p1);

    ASSERT_EQ(p2[0], 1);
    ASSERT_EQ(p2[1], 2);
}

// Test move constructor
TEST(PointTest, MoveConstructor) {
    Point<int, 2> p1({1, 2});
    Point<int, 2> p2(std::move(p1));

    ASSERT_EQ(p2[0], 1);
    ASSERT_EQ(p2[1], 2);
}

// Test copy assignment
TEST(PointTest, CopyAssignment) {
    Point<int, 2> p1({3, 4});
    Point<int, 2> p2;
    p2 = p1;

    ASSERT_EQ(p2[0], 3);
    ASSERT_EQ(p2[1], 4);
}

// Test move assignment
TEST(PointTest, MoveAssignment) {
    Point<int, 2> p1({3, 4});
    Point<int, 2> p2;
    p2 = std::move(p1);

    ASSERT_EQ(p2[0], 3);
    ASSERT_EQ(p2[1], 4);
}

TEST(PointTest, DefaultConstructedPointIsZero)
{
    const Point<double, 3> p3;
    const Point<int, 2> p2;
    const Point<float, 5> p5;

    for (size_t i = 0; i < 3; ++i) { EXPECT_EQ(p3[i], 0.0); }
    for (size_t i = 0; i < 2; ++i) { EXPECT_EQ(p2[i], 0); }
    for (size_t i = 0; i < 5; ++i) { EXPECT_EQ(p5[i], 0.0f); }
}

TEST(PointTest, ConstructionAndAccessWorkAtCompileTime)
{
    constexpr Point<int, 3> p{{1, 2, 3}};
    static_assert(p[0] == 1 && p[1] == 2 && p[2] == 3);
    static_assert(p.at(1) == 2);
    static_assert(*p.data() == 1);

    constexpr Point<int, 3> zero;
    static_assert(zero[0] == 0 && zero[1] == 0 && zero[2] == 0);
    SUCCEED();
}

TEST(PointTest, ConvertingConstructorCastsEveryCoordinate)
{
    const Point<float, 3> p{{1.5f, -2.0f, 3.25f}};

    const Point<double, 3> converted{p};

    EXPECT_DOUBLE_EQ(converted[0], 1.5);
    EXPECT_DOUBLE_EQ(converted[1], -2.0);
    EXPECT_DOUBLE_EQ(converted[2], 3.25);
}

TEST(PointTest, ConvertingConstructorTruncatesToIntegers)
{
    const Point<double, 2> p{{1.9, -2.9}};

    const Point<int, 2> converted{p};

    EXPECT_EQ(converted[0], 1);
    EXPECT_EQ(converted[1], -2);
}

TEST(PointTest, ConvertingConstructorDoesNotModifyTheSource)
{
    const Point<float, 3> p{{1.5f, -2.0f, 3.25f}};

    const Point<double, 3> converted{p};
    (void) converted;

    EXPECT_FLOAT_EQ(p[0], 1.5f);
    EXPECT_FLOAT_EQ(p[1], -2.0f);
    EXPECT_FLOAT_EQ(p[2], 3.25f);
}

TEST(PointTest, ConvertingConstructorWorksAtCompileTime)
{
    constexpr Point<float, 3> p{{1.5f, 2.0f, 3.0f}};
    constexpr Point<double, 3> converted{p};
    static_assert(converted[0] == 1.5 && converted[1] == 2.0 && converted[2] == 3.0);
    SUCCEED();
}

TEST(PointTest, ConvertingConstructorIsExplicitAndKeepsTheDimension)
{
    static_assert(std::is_constructible_v<Point<double, 3>, const Point<float, 3>&>);
    static_assert(!std::is_convertible_v<Point<float, 3>, Point<double, 3>>);          // explicit
    static_assert(!std::is_constructible_v<Point<float, 2>, const Point<float, 3>&>);  // other dimension
    SUCCEED();
}

TEST(PointTest, SameTypeCopyStillCopies)
{
    const Point<float, 3> p{{1.5f, -2.0f, 3.25f}};

    const Point<float, 3> copy{p};

    EXPECT_FLOAT_EQ(copy[0], 1.5f);
    EXPECT_FLOAT_EQ(copy[1], -2.0f);
    EXPECT_FLOAT_EQ(copy[2], 3.25f);
}

TEST(PointTest, ConvertingConstructorWorksForOtherDimensions)
{
    const Point<float, 1> one({1.5f});
    const Point<double, 1> convertedOne{one};
    EXPECT_DOUBLE_EQ(convertedOne[0], 1.5);

    const Point<double, 5> five({1.5, 2.5, 3.5, 4.5, 5.5});
    const Point<float, 5> convertedFive{five};
    for (size_t i = 0; i < 5; ++i)
    {
        EXPECT_FLOAT_EQ(convertedFive[i], static_cast<float>(five[i])) << "coordinate " << i;
    }
}

TEST(PointTest, DifferenceOfTwoPointsIsAVector)
{
    const Point<int, 3> from({1, 2, 3});
    const Point<int, 3> to({5, 7, 9});

    const auto displacement = to - from;

    static_assert(std::is_same_v<std::remove_const_t<decltype(displacement)>, Vector<int, 3>>);
    EXPECT_EQ(displacement[0], 4);
    EXPECT_EQ(displacement[1], 5);
    EXPECT_EQ(displacement[2], 6);
}

TEST(PointTest, PointMovedByAVectorIsAPoint)
{
    const Point<double, 2> p({1.0, 2.0});
    const Vector<double, 2> v({10.0, 20.0});

    const auto moved = p + v;
    const auto movedFromTheLeft = v + p;
    const auto movedBack = moved - v;

    static_assert(std::is_same_v<std::remove_const_t<decltype(moved)>, Point<double, 2>>);
    EXPECT_DOUBLE_EQ(moved[0], 11.0);
    EXPECT_DOUBLE_EQ(moved[1], 22.0);
    EXPECT_DOUBLE_EQ(movedFromTheLeft[0], 11.0);
    EXPECT_DOUBLE_EQ(movedFromTheLeft[1], 22.0);
    EXPECT_DOUBLE_EQ(movedBack[0], 1.0);
    EXPECT_DOUBLE_EQ(movedBack[1], 2.0);
}

TEST(PointTest, MoveAssignmentOperatorsMoveInPlace)
{
    Point<int, 3> p({1, 2, 3});

    auto& afterAdd = (p += Vector<int, 3>({10, 10, 10}));
    EXPECT_EQ(&afterAdd, &p);
    EXPECT_EQ(p[0], 11);

    p -= Vector<int, 3>({1, 2, 3});
    EXPECT_EQ(p[0], 10);
    EXPECT_EQ(p[1], 10);
    EXPECT_EQ(p[2], 10);
}

TEST(PointTest, PointArithmeticDoesNotModifyTheOperands)
{
    const Point<int, 2> a({1, 2});
    const Point<int, 2> b({3, 4});
    const Vector<int, 2> v({5, 6});

    const auto difference = b - a;
    const auto moved = a + v;
    (void) difference;
    (void) moved;

    EXPECT_EQ(a[0], 1);
    EXPECT_EQ(b[1], 4);
    EXPECT_EQ(v[0], 5);
}

TEST(PointTest, DifferenceMovedOntoThePointGivesTheOtherPoint)
{
    const Point<double, 3> a({1.0, -2.0, 3.0});
    const Point<double, 3> b({4.0, 5.0, -6.0});

    const auto reached = a + (b - a);

    EXPECT_DOUBLE_EQ(reached[0], 4.0);
    EXPECT_DOUBLE_EQ(reached[1], 5.0);
    EXPECT_DOUBLE_EQ(reached[2], -6.0);
}

TEST(PointTest, AffineOperationsWorkAtCompileTime)
{
    constexpr Point<int, 3> a{{1, 2, 3}};
    constexpr Point<int, 3> b{{4, 6, 8}};
    constexpr auto displacement = b - a;
    static_assert(displacement[0] == 3 && displacement[1] == 4 && displacement[2] == 5);
    constexpr auto moved = a + displacement;
    static_assert(moved[0] == 4 && moved[1] == 6 && moved[2] == 8);
    SUCCEED();
}

TEST(PointTest, PointsCannotBeAddedOrScaled)
{
    using P = Point<double, 3>;
    using V = Vector<double, 3>;
    static_assert(canAdd<P, V>);          // Point + Vector
    static_assert(canAdd<V, P>);          // Vector + Point
    static_assert(canAdd<V, V>);          // Vector + Vector
    static_assert(!canAdd<P, P>);         // Point + Point has no meaning
    static_assert(!canMultiply<P, double>);   // nor has scaling a position
    static_assert(canMultiply<V, double>);
    static_assert(!canSubtract<V, P>);    // Vector - Point has no meaning
    static_assert(canSubtract<P, P>);
    SUCCEED();
}

TEST(PointTest, PointAndVectorConvertOnlyExplicitly)
{
    const Point<float, 3> p({1.5f, 2.0f, 3.0f});

    const Vector<double, 3> asVector{p};
    const Point<double, 3> back{asVector};

    EXPECT_DOUBLE_EQ(asVector[0], 1.5);
    EXPECT_DOUBLE_EQ(back[2], 3.0);
    static_assert(!std::is_convertible_v<Point<float, 3>, Vector<float, 3>>);
    static_assert(!std::is_convertible_v<Vector<float, 3>, Point<float, 3>>);
    static_assert(std::is_constructible_v<Vector<float, 3>, Point<float, 3>>);
    static_assert(std::is_constructible_v<Point<float, 3>, Vector<float, 3>>);
}

} // namespace lidar_viewer::tests::units
