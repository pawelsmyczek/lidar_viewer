#include "lidar_viewer/dev/io/Worker.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>

namespace lidar_viewer::tests::units
{

using lidar_viewer::dev::io::Worker;
using namespace std::chrono_literals;

namespace
{

/// The work given to a worker: it counts the calls of the task and of onStop, and does in each of them what the test set.
/// It is declared before the worker in a test, so it outlives it, like the members of the owner of a worker do.
struct Work
{
    Worker::Task task()
    {
        return [this]
        {
            const auto count = iterations.fetch_add(1u) + 1u;
            if (body)
            {
                body(count);
            }
            else
            {
                std::this_thread::sleep_for(1ms);
            }
        };
    }

    Worker::Task onStop()
    {
        return [this]
        {
            stopCalls.fetch_add(1u);
            if (stopBody)
            {
                stopBody();
            }
        };
    }

    bool waitForIterations(const std::size_t count) const
    {
        const auto until = std::chrono::steady_clock::now() + 3s;
        while (std::chrono::steady_clock::now() < until)
        {
            if (iterations.load() >= count)
            {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    }

    std::function<void(std::size_t)> body{};
    std::function<void()> stopBody{};
    std::atomic<std::size_t> iterations{0u};
    std::atomic<std::size_t> stopCalls{0u};
};

} // namespace

TEST(WorkerTest, AnEmptyTaskIsRejected)
{
    EXPECT_THROW((Worker{"empty", Worker::Task{}}), std::invalid_argument);
    EXPECT_NO_THROW((Worker{"no onStop", [] {}}));
}

TEST(WorkerTest, ANewWorkerHasNotFailedAndDoesNotRun)
{
    Work work;
    Worker worker{"worker", work.task()};
    std::this_thread::sleep_for(10ms);

    EXPECT_FALSE(worker.failed());
    EXPECT_EQ(work.iterations.load(), 0u);
}

TEST(WorkerTest, TheTaskIsCalledRepeatedlyUntilStopped)
{
    Work work;
    Worker worker{"worker", work.task()};

    worker.start();
    ASSERT_TRUE(work.waitForIterations(5));
    worker.stop();

    EXPECT_FALSE(worker.failed());
}

TEST(WorkerTest, TheTaskIsNotCalledAfterStopReturns)
{
    Work work;
    Worker worker{"worker", work.task()};
    worker.start();
    ASSERT_TRUE(work.waitForIterations(1));

    worker.stop();
    const auto afterStop = work.iterations.load();
    std::this_thread::sleep_for(20ms);

    EXPECT_EQ(work.iterations.load(), afterStop);
}

TEST(WorkerTest, StopWaitsForTheIterationInProgress)
{
    Work work;
    std::atomic<bool> inside{false};
    std::atomic<bool> finished{false};
    work.body = [&](std::size_t)
    {
        inside.store(true);
        std::this_thread::sleep_for(50ms);
        finished.store(true);
    };
    Worker worker{"worker", work.task()};
    worker.start();
    while (!inside.load())
    {
        std::this_thread::sleep_for(1ms);
    }

    worker.stop();

    EXPECT_TRUE(finished.load());
    EXPECT_EQ(work.iterations.load(), 1u);
}

TEST(WorkerTest, StoppingWithoutStartingOrTwiceIsFine)
{
    Work idle;
    Worker never{"never", idle.task()};
    EXPECT_NO_THROW(never.stop());
    EXPECT_NO_THROW(never.stop());
    EXPECT_FALSE(never.failed());

    Work work;
    Worker worker{"worker", work.task()};
    worker.start();
    ASSERT_TRUE(work.waitForIterations(1));
    worker.stop();
    EXPECT_NO_THROW(worker.stop());
}

TEST(WorkerTest, TheDestructorStopsARunningWorker)
{
    Work work;
    {
        Worker worker{"worker", work.task(), work.onStop()};
        worker.start();
        ASSERT_TRUE(work.waitForIterations(3));
    }   // no explicit stop

    const auto afterDestruction = work.iterations.load();
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(work.iterations.load(), afterDestruction);
    EXPECT_EQ(work.stopCalls.load(), 1u) << "onStop is done by the destructor too";
}

TEST(WorkerTest, AnExceptionEndsTheThreadIsReportedAndDoesNotEscape)
{
    Work work;
    work.body = [](std::size_t count)
    {
        if (count == 3)
        {
            throw std::runtime_error{"boom"};
        }
    };
    Worker worker{"exploding worker", work.task()};

    testing::internal::CaptureStderr();
    EXPECT_NO_THROW({
        worker.start();
        ASSERT_TRUE(work.waitForIterations(3));
        std::this_thread::sleep_for(20ms);
        worker.stop();
    });
    const auto error = testing::internal::GetCapturedStderr();

    EXPECT_TRUE(worker.failed());
    EXPECT_EQ(work.iterations.load(), 3u) << "no iteration after the failing one";
    EXPECT_NE(error.find("Failure in exploding worker operation: boom"), std::string::npos) << error;
}

TEST(WorkerTest, AnExceptionOfAnyTypeIsReported)
{
    Work work;
    work.body = [](std::size_t) { throw 42; };
    Worker worker{"odd worker", work.task()};

    testing::internal::CaptureStderr();
    EXPECT_NO_THROW({
        worker.start();
        ASSERT_TRUE(work.waitForIterations(1));
        std::this_thread::sleep_for(20ms);
        worker.stop();
    });
    const auto error = testing::internal::GetCapturedStderr();

    EXPECT_TRUE(worker.failed());
    EXPECT_EQ(work.iterations.load(), 1u);
    EXPECT_NE(error.find("Unknown failure in odd worker"), std::string::npos) << error;
}

TEST(WorkerTest, OnStopIsCalledOnceAfterTheLastIteration)
{
    Work work;
    std::atomic<std::size_t> iterationsAtStop{0u};
    work.stopBody = [&] { iterationsAtStop.store(work.iterations.load()); };
    Worker worker{"worker", work.task(), work.onStop()};
    worker.start();
    ASSERT_TRUE(work.waitForIterations(2));

    worker.stop();
    const auto iterations = work.iterations.load();
    worker.stop();

    EXPECT_EQ(work.stopCalls.load(), 1u);
    EXPECT_EQ(iterationsAtStop.load(), iterations) << "no iteration after onStop";
}

TEST(WorkerTest, OnStopIsNotCalledWithoutStarting)
{
    Work work;
    Worker worker{"worker", work.task(), work.onStop()};
    worker.stop();

    EXPECT_EQ(work.stopCalls.load(), 0u);
}

TEST(WorkerTest, OnStopIsNotCalledAfterAFailure)
{
    Work work;
    work.body = [](std::size_t) { throw std::runtime_error{"boom"}; };
    Worker worker{"worker", work.task(), work.onStop()};

    testing::internal::CaptureStderr();
    worker.start();
    ASSERT_TRUE(work.waitForIterations(1));
    worker.stop();
    testing::internal::GetCapturedStderr();

    EXPECT_TRUE(worker.failed());
    EXPECT_EQ(work.stopCalls.load(), 0u);
}

TEST(WorkerTest, AnExceptionInOnStopIsReported)
{
    Work work;
    work.stopBody = [] { throw std::runtime_error{"cannot flush"}; };
    Worker worker{"stopping worker", work.task(), work.onStop()};
    worker.start();
    ASSERT_TRUE(work.waitForIterations(1));

    testing::internal::CaptureStderr();
    EXPECT_NO_THROW(worker.stop());
    const auto error = testing::internal::GetCapturedStderr();

    EXPECT_TRUE(worker.failed());
    EXPECT_NE(error.find("Failure in stopping worker operation: cannot flush"), std::string::npos) << error;
}

} // namespace lidar_viewer::tests::units
