#ifndef LIDAR_VIEWER_POINT_H
#define LIDAR_VIEWER_POINT_H

#include "CoordinateBase.h"
#include "Vector.h"

namespace lidar_viewer::linalg
{

/// A position with `Dimension` coordinates of type `CoordType`.
/// Points follow the rules of an affine space: the difference of two Points is a Vector, a Point
/// moved by a Vector is a Point, and Points cannot be added to each other (to average positions,
/// add up Vectors, see toVector()).
/// @tparam CoordType type of a single coordinate, e.g. float
/// @tparam Dimension number of coordinates
template<typename CoordType, size_t Dimension>
struct Point
        : public CoordinateBase<Point<CoordType, Dimension>, CoordType, Dimension>
{
    using Base = CoordinateBase<Point<CoordType, Dimension>, CoordType, Dimension>;

    /// the origin: default constructed point has all coordinates equal to zero
    constexpr Point() = default;

    /// constructs the point from an array of coordinates
    constexpr explicit Point(const std::array<CoordType, Dimension>& coordinates)
        : Base{coordinates}
    {}

    /// converts a point with another coordinate type, every coordinate is cast with static_cast
    template <typename U>
    constexpr explicit Point(const Point<U, Dimension>& other)
        : Base{other}
    {}

    /// the position at the end of the vector `displacement` drawn from the origin (see also toPoint())
    template <typename U>
    constexpr explicit Point(const Vector<U, Dimension>& displacement)
        : Base{displacement}
    {}

    /// moves this point by `displacement` in place
    constexpr Point& operator += (const Vector<CoordType, Dimension>& displacement)
    {
        this->combine(displacement, std::plus<>{});
        return *this;
    }

    /// moves this point by `-displacement` in place
    constexpr Point& operator -= (const Vector<CoordType, Dimension>& displacement)
    {
        this->combine(displacement, std::minus<>{});
        return *this;
    }

    /// the point moved by `displacement`, returns a new point
    friend constexpr Point operator + (Point point, const Vector<CoordType, Dimension>& displacement)
    {
        point += displacement;
        return point;
    }

    /// `displacement + point`, same as `point + displacement`
    friend constexpr Point operator + (const Vector<CoordType, Dimension>& displacement, Point point)
    {
        point += displacement;
        return point;
    }

    /// the point moved by `-displacement`, returns a new point
    friend constexpr Point operator - (Point point, const Vector<CoordType, Dimension>& displacement)
    {
        point -= displacement;
        return point;
    }

    /// the vector leading from `from` to `to`
    friend constexpr Vector<CoordType, Dimension> operator - (const Point& to, const Point& from)
    {
        Vector<CoordType, Dimension> result{to};
        result -= Vector<CoordType, Dimension>{from};
        return result;
    }
};

/// three dimensional point
template <typename CoordType>
using Point3D = Point<CoordType, 3>;

/// two dimensional point
template <typename CoordType>
using Point2D = Point<CoordType, 2>;

/// The position `p` seen as a vector from the origin, with the coordinates converted to `T`.
/// @tparam T coordinate type of the result, to be given explicitly: `toVector<double>(p)`
template <typename T, typename C>
constexpr Vector3D<T> toVector(const Point3D<C>& p)
{
    return Vector3D<T>{p};
}

/// The vector `v` seen as a position, with the coordinates converted to `C`.
/// @tparam C coordinate type of the result, to be given explicitly: `toPoint<float>(v)`
template <typename C, typename T>
constexpr Point3D<C> toPoint(const Vector3D<T>& v)
{
    return Point3D<C>{v};
}

} // namespace lidar_viewer::linalg

#endif //LIDAR_VIEWER_POINT_H
