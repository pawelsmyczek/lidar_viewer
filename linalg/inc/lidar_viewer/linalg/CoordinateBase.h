#ifndef LIDAR_VIEWER_COORDINATEBASE_H
#define LIDAR_VIEWER_COORDINATEBASE_H

#include <array>
#include <cstddef>
#include <utility>

namespace lidar_viewer::linalg
{

/// CRTP base of Point and Vector: storage of `Dimension` coordinates and access to them. The arithmetic differs between the
/// derived classes, so the base only offers protected `combine` and `transform`.
/// @tparam Derived the class deriving from this base
/// @tparam CoordType type of a single coordinate, e.g. float
/// @tparam Dimension number of coordinates
template <typename Derived, typename CoordType, size_t Dimension>
struct CoordinateBase
{
    /// number of coordinates
    static constexpr auto Dim = Dimension;

    using value_type = CoordType;
    using pointer = value_type*;
    using const_pointer = const value_type*;
    using reference = value_type&;
    using const_reference = const value_type&;

    /// unchecked coordinate access, `id` must be lower than Dim
    constexpr const_reference operator [] (size_t id) const
    {
        return x[id];
    }

    constexpr reference operator [] (size_t id)
    {
        return x[id];
    }

    /// coordinate access by value (unchecked, like operator[])
    constexpr value_type at(size_t id)
    {
        return x[id];
    }

    constexpr value_type at(size_t id) const
    {
        return x[id];
    }

    /// pointer to the first coordinate, coordinates are stored contiguously
    constexpr const_pointer data () const
    {
        return x.data();
    }

protected:
    /// all coordinates equal to zero
    constexpr CoordinateBase()
        : x{}
    {}

    constexpr explicit CoordinateBase(const std::array<CoordType, Dimension>& coordinates)
        : x{coordinates}
    {}

    /// converts the coordinates of any other CoordinateBase of the same dimension with static_cast
    template <typename OtherDerived, typename U>
    constexpr explicit CoordinateBase(const CoordinateBase<OtherDerived, U, Dimension>& other)
        : CoordinateBase{other, std::make_index_sequence<Dimension>{}}
    {}

    CoordinateBase(const CoordinateBase&) = default;
    CoordinateBase& operator = (const CoordinateBase&) = default;
    CoordinateBase(CoordinateBase&&) = default;
    CoordinateBase& operator = (CoordinateBase&&) = default;
    ~CoordinateBase() = default;

    /// `x[i] = operation(x[i], other[i])` for every coordinate
    template <typename Other, typename Operation>
    constexpr void combine(const Other& other, Operation operation)
    {
        [this, &other, &operation]<size_t... Is>(std::index_sequence<Is...>)
        {
            ((x[Is] = operation(x[Is], other[Is])), ...);
        }(std::make_index_sequence<Dimension>{});
    }

    /// `x[i] = operation(x[i])` for every coordinate
    template <typename Operation>
    constexpr void transform(Operation operation)
    {
        [this, &operation]<size_t... Is>(std::index_sequence<Is...>)
        {
            ((x[Is] = operation(x[Is])), ...);
        }(std::make_index_sequence<Dimension>{});
    }

private:
    /// expands the indices, so that all the coordinates are cast in one braced initialisation
    template <typename OtherDerived, typename U, size_t... Is>
    constexpr CoordinateBase(const CoordinateBase<OtherDerived, U, Dimension>& other, std::index_sequence<Is...>)
        : x{static_cast<CoordType>(other[Is])...}
    {}

    std::array<CoordType, Dimension> x;
};

} // namespace lidar_viewer::linalg

#endif //LIDAR_VIEWER_COORDINATEBASE_H
