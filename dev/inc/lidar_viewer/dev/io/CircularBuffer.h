#ifndef LIDAR_VIEWER_CIRCULARBUFFER_H
#define LIDAR_VIEWER_CIRCULARBUFFER_H

#include <array>
#include <atomic>
#include <cstddef>
#include <optional>
#include <utility>

namespace lidar_viewer::dev::io
{

// Single-producer / single-consumer ring buffer.
// One slot is kept free to tell full from empty: usable capacity is Size - 1.
template <typename T, std::size_t Size>
class CircularBuffer
{
    static_assert(Size >= 2, "needs at least one usable slot");

public:
    CircularBuffer() = default;
    CircularBuffer(const CircularBuffer&) = delete;
    CircularBuffer& operator=(const CircularBuffer&) = delete;

    [[nodiscard]] bool isEmpty() const
    {
        return write_position_.load(std::memory_order_acquire) == read_position_.load(std::memory_order_acquire);
    }

    [[nodiscard]] bool isFull() const
    {
        return next(write_position_.load(std::memory_order_acquire)) == read_position_.load(std::memory_order_acquire);
    }

    [[nodiscard]] bool push(T&& value)
    {
        return emplace(std::move(value));
    }
    [[nodiscard]] bool push(const T& value)
    {
        return emplace(value);
    }

    [[nodiscard]] std::optional<T> pop()
    {
        const auto read_pos = read_position_.load(std::memory_order_relaxed);
        if (read_pos == write_position_.load(std::memory_order_acquire))
        {
            return std::nullopt;
        }
        std::optional<T> ret{std::move(buffer_[read_pos])};
        read_position_.store(next(read_pos), std::memory_order_release);
        return ret;
    }

    [[nodiscard]] std::size_t size() const
    {
        const auto read_pos = read_position_.load(std::memory_order_acquire);
        const auto write_pos = write_position_.load(std::memory_order_acquire);
        return (write_pos + Size - read_pos) % Size;
    }

    [[nodiscard]] static constexpr std::size_t capacity()
    {
        return Size - 1;
    }

    T* getCurrentWrite()
    {
        const auto write_pos = write_position_.load(std::memory_order_relaxed);
        if (next(write_pos) == read_position_.load(std::memory_order_acquire))
        {
            return nullptr;
        }
        return &buffer_[write_pos];
    }

    void publishWrite()
    {
        const auto write_pos = write_position_.load(std::memory_order_acquire);
        write_position_.store(next(write_pos), std::memory_order_release);
    }

    const T* getCurrentRead() const
    {
        const auto read_pos = read_position_.load(std::memory_order_relaxed);
        if (read_pos == write_position_.load(std::memory_order_acquire))
        {
            return nullptr;
        }
        return &buffer_[read_pos];
    }

    void publishRead()
    {
        const auto read_pos = read_position_.load(std::memory_order_relaxed);
        read_position_.store(next(read_pos), std::memory_order_release);
    }

private:
    template <typename U>
    bool emplace(U&& value)
    {
        const auto write_pos = write_position_.load(std::memory_order_relaxed);
        if (next(write_pos) == read_position_.load(std::memory_order_acquire))
        {
            return false;
        }
        buffer_[write_pos] = std::forward<U>(value);
        write_position_.store(next(write_pos), std::memory_order_release);
        return true;
    }

    static constexpr std::size_t next(const std::size_t position)
    {
        return (position + 1) % Size;
    }

    std::array<T, Size> buffer_{};
    alignas(64) std::atomic<std::size_t> read_position_{0};
    alignas(64) std::atomic<std::size_t> write_position_{0};
};

}//  namespace lidar_viewer::dev::io

#endif //LIDAR_VIEWER_CIRCULARBUFFER_H
