#ifndef LIDAR_VIEWER_DEV_STATUSOR_H
#define LIDAR_VIEWER_DEV_STATUSOR_H

#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace lidar_viewer::dev::io
{
enum class Status { OK = 0u, BAD };

/* Example usage
StatusOr<int> Divide(int a, int b) {
    if (b == 0) {
        return MakeStatusOrError<int>("Division by zero");
    }
    return MakeStatusOr<int>(a / b);
}

int main() {
    auto result = Divide(10, 2);
    if (result.ok()) {
        std::cout << "Result: " << result.value() << std::endl;
    } else {
        std::cout << "Error: " << result.error_message() << std::endl;
    }

    auto error_result = Divide(10, 0);
    if (error_result.ok()) {
        std::cout << "Result: " << error_result.value() << std::endl;
    } else {
        std::cout << "Error: " << error_result.error_message() << std::endl;
    }

    return 0;
}
*/
/// A value or the status explaining why there is none.
/// @tparam T the value
/// @tparam StatusType the type of the status; it must be default constructible and its default value stands for "no error"
template <typename T, typename StatusType = Status>
class StatusOr
{
public:
    // Constructors for success or error
    /// A valid object holding a default constructed value, to be filled in place through value(). It avoids building the
    /// value elsewhere and moving it in, which for big values (frames) is a copy. See setError().
    StatusOr() : has_value_(true), value_{}, error_{} {}
    StatusOr(const T &value) : has_value_(true), value_(value), error_{} {}
    StatusOr(T &&value) : has_value_(true), value_(std::move(value)), error_{} {}
    StatusOr(const StatusType &error) : has_value_(false), value_{}, error_(error) {}

    // Accessors
    bool ok() const { return has_value_; }

    /// turns the object into an error, e.g. when filling the value in place failed; the value is left as it is
    void setError(const StatusType &error)
    {
        has_value_ = false;
        error_ = error;
    }

    const T &value() const
    {
        if (!ok())
        {
            throw std::runtime_error(
                "Attempted to access value of an error StatusOr");
        }
        return value_;
    }

    T &value()
    {
        if (!ok())
        {
            throw std::runtime_error(
                "Attempted to access value of an error StatusOr");
        }
        return value_;
    }

    const StatusType &error() const
    {
        if (ok())
        {
            throw std::runtime_error(
            "Attempted to access error message of a valid StatusOr");
        }
        return error_;
    }

private:
    bool has_value_;
    T value_;
    StatusType error_;
};

// Helper functions to create StatusOr objects
template <typename T> StatusOr<T> MakeStatusOr(const T &value) {
  return StatusOr<T>(value);
}

template <typename T> StatusOr<T> MakeStatusOr(T &&value) {
  return StatusOr<T>(std::move(value));
}

template <typename T, typename StatusType = Status>
StatusOr<T, StatusType> MakeStatusOrError(const StatusType &error) {
  return StatusOr<T, StatusType>(error);
}

} // namespace lidar_viewer::dev::io

#endif // LIDAR_VIEWER_DEV_STATUSOR_H