#ifndef LIDAR_VIEWER_WORKER_H
#define LIDAR_VIEWER_WORKER_H

#include <atomic>
#include <exception>
#include <functional>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace lidar_viewer::dev::io
{

/// A thread which runs a task in the background over and over until a stop request has been received.
///
/// It is meant to be a member of the class whose work it does, declared after every member the task uses: the members
/// are destroyed in the reverse order, so the worker stops the thread before anything the task touches is gone.
class Worker
{
public:
    /// a piece of work done in the worker thread
    using Task = std::function<void()>;

    /// @param name distinct name of the thread, used when a failure is reported
    /// @param task called over and over in the thread until stop(); it is up to the task to control its call frequency
    ///        (e.g. to sleep when there is nothing to do)
    /// @param onStop called once in the thread after a stop request, when the loop of the task has ended without a
    ///        failure; may be empty. An exception thrown here is reported like one of the task.
    /// @throws std::invalid_argument when the task is empty
    Worker(std::string_view name, Task task, Task onStop = {})
            : name_{name}
            , task_{std::move(task)}
            , onStop{std::move(onStop)}
    {
        if (!task_)
        {
            throw std::invalid_argument{"Worker: the task must not be empty"};
        }
    }

    /// stops the thread, see stop()
    ~Worker() noexcept
    {
        stop();
    }

    /// true when the task (or onStop) threw; the thread ended then
    [[nodiscard]] bool failed() const noexcept
    {
        return failed_.load();
    }

    /// starts the worker thread
    void start()
    {
        rxFuture = std::async(std::launch::async, [this]()
        {
            try
            {
                for ( ; !stopRequested.load(); )
                {
                    task_();
                }
                if (onStop)
                {
                    onStop();
                }
            }
            catch (const std::exception& e)
            {
                failed_.store(true);
                std::cerr << "Failure in " << name_ << " operation: " << e.what() << '\n';
            }
            catch (...)
            {
                failed_.store(true);
                std::cerr << "Unknown failure in " << name_ << " operation\n";
            }
        });
    }

    /// Asks the thread to finish and waits for it: the iteration in progress and onStop are done before it returns.
    void stop()
    {
        stopRequested.store(true);
        if (rxFuture.valid())
        {
            rxFuture.wait();
        }
    }

    Worker(const Worker&) = delete;
    Worker(Worker&&) = delete;
    Worker& operator = (const Worker&) = delete;
    Worker& operator = (Worker&&) = delete;

private:
    const std::string name_;
    const Task task_;
    const Task onStop;
    std::atomic<bool> stopRequested{false};
    std::atomic<bool> failed_{false};
    std::future<void> rxFuture{};   // last: if anything waits for the thread on destruction, the rest is still alive
};

} // namespace lidar_viewer::dev::io

#endif //LIDAR_VIEWER_WORKER_H
