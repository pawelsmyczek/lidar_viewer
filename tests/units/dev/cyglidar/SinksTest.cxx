#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"

#include <gtest/gtest.h>

#include <atomic>
#include <thread>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::cyglidar;
using lidar_viewer::dev::io::Timestamp;
using lidar_viewer::dev::io::fromNanoseconds;
using lidar_viewer::dev::io::toNanoseconds;

namespace
{

DepthImage3D imageOf(const uint16_t value)
{
    DepthImage3D image{};
    image.fill(value);
    return image;
}

Frame3D frameMarked(const uint8_t mark)
{
    Frame3D::Payload payload{};
    payload[1] = mark;
    return Frame3D{payload};
}

} // namespace

// ------------------------------------------------------------------ LatestImageSink

TEST(LatestImageSinkTest, BeforeTheFirstFrameItHoldsAnEmptyImageWithTheEpochTimestamp)
{
    LatestImage3D sink;
    bool called = false;

    sink.use([&](const DepthImage3D& image, Timestamp timestamp)
    {
        called = true;
        EXPECT_EQ(image, DepthImage3D{});
        EXPECT_EQ(timestamp, Timestamp{});
    });

    EXPECT_TRUE(called);
}

TEST(LatestImageSinkTest, KeepsOnlyTheNewestImageWithItsTimestamp)
{
    LatestImage3D sink;
    Sink3D& asSink = sink;

    asSink.consume(Frame3D{}, imageOf(1), fromNanoseconds(10));
    asSink.consume(Frame3D{}, imageOf(2), fromNanoseconds(20));

    sink.use([](const DepthImage3D& image, Timestamp timestamp)
    {
        EXPECT_EQ(image, imageOf(2));
        EXPECT_EQ(timestamp, fromNanoseconds(20));
    });
}

TEST(LatestImageSinkTest, ItKeepsACopy)
{
    LatestImage3D sink;
    auto image = imageOf(5);

    sink.consume(Frame3D{}, image, fromNanoseconds(1));
    image.fill(9);

    sink.use([](const DepthImage3D& kept, Timestamp) { EXPECT_EQ(kept, imageOf(5)); });
}

TEST(LatestImageSinkTest, TheImageAndTheTimestampOfAReaderBelongTogether)
{
    LatestImage3D sink;
    std::atomic<bool> stop{false};
    std::thread producer{[&]
    {
        for (uint16_t i = 1; !stop.load(); ++i)
        {
            sink.consume(Frame3D{}, imageOf(i), fromNanoseconds(i));
        }
    }};

    for (int i = 0; i < 2000; ++i)
    {
        sink.use([](const DepthImage3D& image, Timestamp timestamp)
        {
            ASSERT_EQ(static_cast<std::int64_t>(image.front()), toNanoseconds(timestamp))
                    << "a torn read: the image comes from another frame than the timestamp";
            ASSERT_EQ(image.front(), image.back());
        });
    }
    stop.store(true);
    producer.join();
}

TEST(LatestImageSinkTest, ItIsASinkOfTheTwoDimensionalImageToo)
{
    LatestImage2D sink;
    DepthImage2D image{};
    image.fill(7);

    sink.consume(Frame2D{}, image, fromNanoseconds(3));

    sink.use([](const DepthImage2D& kept, Timestamp timestamp)
    {
        EXPECT_EQ(kept.front(), 7u);
        EXPECT_EQ(timestamp, fromNanoseconds(3));
    });
}

// ------------------------------------------------------------------ QueueSink

TEST(QueueSinkTest, AnEmptyQueueGivesNothing)
{
    DepthImageQueue3D queue;

    EXPECT_EQ(queue.peek(), nullptr);
    EXPECT_FALSE(queue.pop().has_value());
    EXPECT_EQ(queue.dropped(), 0u);
}

TEST(QueueSinkTest, EntriesComeOutInTheOrderTheyWentIn)
{
    DepthImageQueue3D queue;

    queue.consume(Frame3D{}, imageOf(1), fromNanoseconds(10));
    queue.consume(Frame3D{}, imageOf(2), fromNanoseconds(20));
    queue.consume(Frame3D{}, imageOf(3), fromNanoseconds(30));

    for (uint16_t expected = 1; expected <= 3; ++expected)
    {
        const auto entry = queue.pop();
        ASSERT_TRUE(entry.has_value());
        EXPECT_EQ(entry->image, imageOf(expected));
        EXPECT_EQ(entry->timestamp, fromNanoseconds(expected * 10));
    }
    EXPECT_FALSE(queue.pop().has_value());
}

TEST(QueueSinkTest, PeekShowsTheOldestEntryInPlaceUntilItIsReleased)
{
    DepthImageQueue3D queue;
    queue.consume(Frame3D{}, imageOf(1), fromNanoseconds(10));
    queue.consume(Frame3D{}, imageOf(2), fromNanoseconds(20));

    const auto* first = queue.peek();
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(first->image, imageOf(1));
    EXPECT_EQ(queue.peek(), first) << "peeking again does not take anything";

    queue.release();
    const auto* second = queue.peek();
    ASSERT_NE(second, nullptr);
    EXPECT_EQ(second->image, imageOf(2));
    queue.release();
    EXPECT_EQ(queue.peek(), nullptr);
}

TEST(QueueSinkTest, AFullQueueDropsTheNewFramesAndCountsThem)
{
    DepthImageQueue3D queue;
    static_assert(DepthImageQueue3D::capacity() == 8u);

    for (uint16_t i = 1; i <= 11; ++i)
    {
        queue.consume(Frame3D{}, imageOf(i), fromNanoseconds(i));
    }

    EXPECT_EQ(queue.dropped(), 3u);
    for (uint16_t expected = 1; expected <= 8; ++expected)
    {
        ASSERT_EQ(queue.pop()->image, imageOf(expected)) << "the oldest are kept, the newest are dropped";
    }
    EXPECT_FALSE(queue.pop().has_value());
}

TEST(QueueSinkTest, ASlotIsFreeAgainAfterItWasTaken)
{
    DepthImageQueue3D queue;
    for (uint16_t i = 1; i <= 8; ++i)
    {
        queue.consume(Frame3D{}, imageOf(i), fromNanoseconds(i));
    }
    ASSERT_TRUE(queue.pop().has_value());

    queue.consume(Frame3D{}, imageOf(9), fromNanoseconds(9));

    EXPECT_EQ(queue.dropped(), 0u);
}

TEST(QueueSinkTest, TheRecordingQueueKeepsTheRawFrameAndNotTheImage)
{
    FrameQueue3D queue;
    static_assert(FrameQueue3D::capacity() == 16u);

    queue.consume(frameMarked(0x42), imageOf(1), fromNanoseconds(77));

    const auto* entry = queue.peek();
    ASSERT_NE(entry, nullptr);
    EXPECT_EQ(entry->frame.payload()->at(1), 0x42u);
    EXPECT_EQ(entry->timestamp, fromNanoseconds(77));
    queue.release();
    EXPECT_EQ(queue.peek(), nullptr);
}

TEST(QueueSinkTest, ItWorksThroughTheBaseClassAndWithTheTwoDimensionalImage)
{
    DepthImageQueue2D queue;
    Sink2D& asSink = queue;
    DepthImage2D image{};
    image.fill(4);

    asSink.consume(Frame2D{}, image, fromNanoseconds(5));

    const auto entry = queue.pop();
    ASSERT_TRUE(entry.has_value());
    EXPECT_EQ(entry->image.front(), 4u);
    EXPECT_EQ(entry->timestamp, fromNanoseconds(5));
}

TEST(QueueSinkTest, AProducerAndAConsumerOnTwoThreadsLoseNothingButTheDropped)
{
    DepthImageQueue3D queue;
    constexpr int frames = 5000;
    std::thread producer{[&]
    {
        for (int i = 1; i <= frames; ++i)
        {
            queue.consume(Frame3D{}, imageOf(static_cast<uint16_t>(i % 60000)), fromNanoseconds(i));
        }
    }};

    std::int64_t last = 0;
    std::size_t received = 0;
    while (received + queue.dropped() < frames)
    {
        if (const auto* entry = queue.peek(); entry)
        {
            const auto ns = toNanoseconds(entry->timestamp);
            EXPECT_GT(ns, last) << "entries must come in order";
            EXPECT_EQ(entry->image.front(), static_cast<uint16_t>(ns % 60000)) << "an entry is one frame, not a mix";
            last = ns;
            ++received;
            queue.release();
        }
    }
    producer.join();

    EXPECT_EQ(received + queue.dropped(), static_cast<std::size_t>(frames));
}

} // namespace lidar_viewer::tests::units
