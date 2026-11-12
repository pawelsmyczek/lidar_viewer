#ifndef LIDAR_VIEWER_VECTOR_H
#define LIDAR_VIEWER_VECTOR_H

#include "CoordinateBase.h"

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <functional>
#include <numeric>

namespace lidar_viewer::linalg
{

template <typename CoordType, size_t Dimension>
struct Point;

/// A displacement or direction with `Dimension` coordinates: the difference of two Points, a
/// translation, an axis. Vectors can be added, subtracted and scaled. A Vector is not a position:
/// transforms rotate it but do not translate it (see Transform3D::rotate).
/// @tparam CoordType type of a single coordinate, e.g. float
/// @tparam Dimension number of coordinates
template <typename CoordType, size_t Dimension>
struct Vector
        : public CoordinateBase<Vector<CoordType, Dimension>, CoordType, Dimension>
{
    using Base = CoordinateBase<Vector<CoordType, Dimension>, CoordType, Dimension>;

    /// the zero vector
    constexpr Vector() = default;

    /// constructs the vector from an array of coordinates
    constexpr explicit Vector(const std::array<CoordType, Dimension>& coordinates)
        : Base{coordinates}
    {}

    /// converts a vector with another coordinate type, every coordinate is cast with static_cast
    template <typename U>
    constexpr explicit Vector(const Vector<U, Dimension>& other)
        : Base{other}
    {}

    /// the position `position` seen as a vector from the origin (see also toVector())
    template <typename U>
    constexpr explicit Vector(const Point<U, Dimension>& position)
        : Base{position}
    {}

    /// adds `rhs` coordinate-wise in place
    constexpr Vector& operator += (const Vector& rhs)
    {
        this->combine(rhs, std::plus<>{});
        return *this;
    }

    /// subtracts `rhs` coordinate-wise in place
    constexpr Vector& operator -= (const Vector& rhs)
    {
        this->combine(rhs, std::minus<>{});
        return *this;
    }

    /// multiplies every coordinate by `scalar` in place
    constexpr Vector& operator *= (const CoordType& scalar)
    {
        this->transform([&scalar](const CoordType& value) { return value * scalar; });
        return *this;
    }

    /// divides every coordinate by `scalar` in place; `scalar` must not be zero
    constexpr Vector& operator /= (const CoordType& scalar)
    {
        this->transform([&scalar](const CoordType& value) { return value / scalar; });
        return *this;
    }

    /// the opposite vector
    constexpr Vector operator - () const
    {
        Vector result{*this};
        result.transform(std::negate<>{});
        return result;
    }

    /// coordinate-wise sum, returns a new vector
    friend constexpr Vector operator + (Vector lhs, const Vector& rhs)
    {
        lhs += rhs;
        return lhs;
    }

    /// coordinate-wise difference, returns a new vector
    friend constexpr Vector operator - (Vector lhs, const Vector& rhs)
    {
        lhs -= rhs;
        return lhs;
    }

    /// every coordinate multiplied by `scalar`, returns a new vector
    friend constexpr Vector operator * (Vector vector, const CoordType& scalar)
    {
        vector *= scalar;
        return vector;
    }

    /// `scalar * vector`, same as `vector * scalar`
    friend constexpr Vector operator * (const CoordType& scalar, Vector vector)
    {
        vector *= scalar;
        return vector;
    }

    /// every coordinate divided by `scalar`, returns a new vector; `scalar` must not be zero
    friend constexpr Vector operator / (Vector vector, const CoordType& scalar)
    {
        vector /= scalar;
        return vector;
    }
};

/// two dimensional vector
template <typename CoordType>
using Vector2D = Vector<CoordType, 2>;

/// three dimensional vector
template <typename CoordType>
using Vector3D = Vector<CoordType, 3>;

/// `V` is exactly a Vector with `D` coordinates of type `T`, no conversions allowed
/// @tparam V the type to check
/// @tparam T the required coordinate type
/// @tparam D the required number of coordinates
template <typename V, typename T, size_t D>
concept VectorOf = std::same_as<V, Vector<T, D>>;

/// Dot (scalar) product of two vectors of the same size.
template <typename T, size_t D>
constexpr T dot(const Vector<T, D>& a, const Vector<T, D>& b)
{
    return std::inner_product(a.data(), a.data() + D, b.data(), T{0});
}

/// Squared Euclidean length of a vector, `dot(v, v)`.
template <typename T, size_t D>
constexpr T squaredNorm(const Vector<T, D>& v)
{
    return dot(v, v);
}

/// Euclidean length of a vector.
/// @note the sum of squares can overflow or underflow for coordinates outside of about 1e-150..1e150
template <typename T, size_t D>
T norm(const Vector<T, D>& v)
{
    return std::sqrt(squaredNorm(v));
}

/// The vector scaled to unit length, the direction is kept.
/// @note the vector must not be zero, the result is not finite otherwise
template <typename T, size_t D>
Vector<T, D> normalised(const Vector<T, D>& v)
{
    return v / norm(v);
}

/// Cross product of two three dimensional vectors, right handed: `cross(x, y) == z`.
/// The result is orthogonal to both inputs and has the length |a||b|sin(angle).
template <typename T>
constexpr Vector3D<T> cross(const Vector3D<T>& a, const Vector3D<T>& b)
{
    return Vector3D<T>{{a[1] * b[2] - a[2] * b[1],
                        a[2] * b[0] - a[0] * b[2],
                        a[0] * b[1] - a[1] * b[0]}};
}

/// The unit vector of the coordinate axis least aligned with `v` (the smallest absolute coordinate, first on ties).
template <typename T, size_t D>
Vector<T, D> leastAlignedAxis(const Vector<T, D>& v)
{
    const auto smallest = std::min_element(v.data(), v.data() + D,
                                           [](const T x, const T y) { return std::abs(x) < std::abs(y); });
    Vector<T, D> axis;
    axis[static_cast<size_t>(smallest - v.data())] = T{1};
    return axis;
}

} // namespace lidar_viewer::linalg

#endif //LIDAR_VIEWER_VECTOR_H
