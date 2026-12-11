#include <chrono>
#include <future>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "frames.hpp"
#include "sensorstream_driver/bounded_queue.hpp"
#include "sensorstream_driver/protocol_handler.hpp"

namespace sensorstream::test {
using namespace std::chrono_literals;

TEST(Queue, BurstAndOverflow) {
  EXPECT_THROW(BoundedQueue<int>(0), std::invalid_argument);
  BoundedQueue<int> queue(64);
  for (int i = 0; i < 64; ++i) EXPECT_TRUE(queue.push(i));
  EXPECT_FALSE(queue.push(64));
  EXPECT_EQ(queue.status().pending, 64u);
  for (int i = 1; i <= 64; ++i) EXPECT_EQ(queue.pop()->value, i);
  EXPECT_EQ(queue.status().pending, 0u);
  EXPECT_EQ(queue.status().oldest_age, 0us);
  BoundedQueue<int> latest(1);
  EXPECT_TRUE(latest.push(1));
  EXPECT_FALSE(latest.push(2));
  EXPECT_EQ(latest.pop()->value, 2);
}

TEST(Queue, CloseWakesConsumer) {
  BoundedQueue<int> queue(8);
  auto consumer = std::async(std::launch::async, [&queue] { return queue.pop(); });
  queue.close();
  ASSERT_EQ(consumer.wait_for(1s), std::future_status::ready);
  EXPECT_FALSE(consumer.get());
  EXPECT_FALSE(queue.push(4));
}

class Protocol : public ::testing::Test {
protected:
  TransportStats stats;
  std::vector<uint64_t> received;
  MessageHandler handler = [this](sensor::SensorMessage&& msg) {
    if (!msg.has_imu() || !msg.imu().timestamp()) return false;
    received.push_back(msg.imu().timestamp());
    return true;
  };
  StreamDecoder wifi_decoder{Transport::WiFi, handler, stats};
  StreamDecoder usb_decoder{Transport::USB, handler, stats};
  StreamDecoder::Clock::time_point now{};

  bool send(StreamDecoder& decoder, const std::string& data) {
    return decoder.feed(reinterpret_cast<const uint8_t*>(data.data()), data.size(), now);
  }
};

TEST_F(Protocol, FragmentedAndCombinedFramesOnBothTransports) {
  for (const auto& frame : {wifi(1, 0, true, imu(1)), usb(imu(2))}) {
    auto& decoder = received.empty() ? wifi_decoder : usb_decoder;
    for (char byte : frame) ASSERT_TRUE(send(decoder, std::string(1, byte)));
  }
  ASSERT_TRUE(send(wifi_decoder, wifi(2, 0, true, imu(3)) + wifi(3, 0, true, imu(4))));
  ASSERT_TRUE(send(usb_decoder, peertalk(201, "") + usb(imu(5)) + usb(imu(6))));
  EXPECT_EQ(received, (std::vector<uint64_t>{1, 2, 3, 4, 5, 6}));
  EXPECT_EQ(stats.rejected.load(), 0u);
}

TEST_F(Protocol, InterleavedIdsGapsAndDuplicates) {
  const auto bytes = imu(10);
  const auto first = wifi(1, 0, false, bytes.substr(0, 5));
  const auto second = wifi(1, 1, false, bytes.substr(5, 4));
  const auto last = wifi(1, 2, true, bytes.substr(9));
  ASSERT_TRUE(send(wifi_decoder, first + last + last + wifi(2, 0, true, imu(11))));
  EXPECT_EQ(received, (std::vector<uint64_t>{11}));
  ASSERT_TRUE(send(wifi_decoder, second));
  ASSERT_TRUE(send(wifi_decoder, last + second + first));
  EXPECT_EQ(received, (std::vector<uint64_t>{11, 10, 10}));
}

TEST_F(Protocol, InterleavedMessagesKeepTheirOwnData) {
  const auto a = imu(101);
  const auto b = imu(202);
  for (uint32_t round = 0; round < 3; ++round) {
    ASSERT_TRUE(
        send(wifi_decoder, wifi(1, 0, false, a.substr(0, 4)) + wifi(2, 0, false, b.substr(0, 3)) +
                               wifi(1, 3, true, a.substr(10)) + wifi(1, 2, false, a.substr(7, 3)) +
                               wifi(2, 1, true, b.substr(3)) + wifi(1, 1, false, a.substr(4, 3))));
  }
  EXPECT_EQ(received, (std::vector<uint64_t>{202, 101, 202, 101, 202, 101}));
  EXPECT_EQ(stats.rejected.load(), 0u);
}

TEST_F(Protocol, RejectsContradictoryTerminalSequenceAndResetsOnReuse) {
  ASSERT_TRUE(
      send(wifi_decoder, wifi(1, 0, false, "a") + wifi(1, 2, true, "c") + wifi(1, 3, false, "d")));
  ASSERT_TRUE(send(wifi_decoder, wifi(1, 0, false, "old") + wifi(1, 0, true, imu(21))));
  const auto bytes = imu(22);
  ASSERT_TRUE(send(wifi_decoder, wifi(2, 0, false, "old") + wifi(2, 0, false, bytes.substr(0, 2)) +
                                     wifi(2, 1, true, bytes.substr(2))));
  EXPECT_EQ(received, (std::vector<uint64_t>{21, 22}));
  EXPECT_EQ(stats.rejected.load(), 3u);
}

TEST_F(Protocol, ExpiresIncompleteMessagesAndBoundsPendingIds) {
  for (uint32_t i = 0; i <= StreamDecoder::kMaxPending; ++i) {
    ASSERT_TRUE(send(wifi_decoder, wifi(i, 0, false, "a")));
  }
  EXPECT_EQ(stats.rejected.load(), 1u);
  now += StreamDecoder::kTimeout;
  ASSERT_TRUE(wifi_decoder.expire(now));
  EXPECT_EQ(stats.rejected.load(), StreamDecoder::kMaxPending + 1);
  ASSERT_TRUE(send(wifi_decoder, wifi(0, 0, true, imu(33))));
  EXPECT_EQ(received, (std::vector<uint64_t>{33}));
}

TEST_F(Protocol, ExpiresPartialHeaderAndPartialPayload) {
  ASSERT_TRUE(send(wifi_decoder, "short"));
  ASSERT_TRUE(send(usb_decoder, usb(imu(12)).substr(0, 20)));
  now += StreamDecoder::kTimeout;
  EXPECT_FALSE(wifi_decoder.expire(now));
  EXPECT_FALSE(usb_decoder.expire(now));
  EXPECT_EQ(stats.rejected.load(), 2u);
}

TEST_F(Protocol, RejectsLargeLengthsWithoutWaitingForBytes) {
  EXPECT_FALSE(send(wifi_decoder, be32(0) + be32(0) + char(1) + be32(UINT32_MAX)));
  EXPECT_FALSE(send(usb_decoder, be32(1) + be32(200) + be32(0) + be32(UINT32_MAX)));
  EXPECT_EQ(stats.rejected.load(), 2u);
}

TEST_F(Protocol, BoundsChunkIndices) {
  EXPECT_FALSE(send(wifi_decoder, wifi(0, StreamDecoder::kMaxChunks, true, "x")));
  EXPECT_TRUE(received.empty());
}

TEST_F(Protocol, AssemblyBudgetIsSharedAcrossMessageIdsAndReleasedOnExpiry) {
  const std::string part(65536, 'x');
  for (uint32_t i = 0; i < StreamDecoder::kMaxMessageBytes / part.size(); ++i) {
    ASSERT_TRUE(send(wifi_decoder, wifi(i % 2, i / 2, false, part)));
  }
  EXPECT_EQ(stats.rejected.load(), 0u);
  ASSERT_TRUE(send(wifi_decoder, wifi(3, 0, false, "over budget")));
  EXPECT_EQ(stats.rejected.load(), 1u);
  now += StreamDecoder::kTimeout;
  ASSERT_TRUE(wifi_decoder.expire(now));
  EXPECT_EQ(stats.rejected.load(), 3u);
  const auto bytes = imu(701);
  ASSERT_TRUE(send(wifi_decoder,
                   wifi(3, 0, false, bytes.substr(0, 4)) + wifi(3, 1, true, bytes.substr(4))));
  EXPECT_EQ(received, (std::vector<uint64_t>{701}));
}

TEST_F(Protocol, RecoversAfterBadPayloadsAndSkippedMetadata) {
  ASSERT_TRUE(send(usb_decoder, peertalk(200, "a") + peertalk(200, be32(UINT32_MAX)) + usb("bad") +
                                    usb(imu(0)) + usb(imu(12))));
  ASSERT_TRUE(send(wifi_decoder, wifi(1, 0, true, "bad") + wifi(2, 0, true, imu(13))));
  EXPECT_EQ(received, (std::vector<uint64_t>{12, 13}));
  EXPECT_EQ(stats.rejected.load(), 5u);
}

TEST_F(Protocol, LargePointsCrossReceiveBoundaries) {
  sensor::SensorMessage message;
  auto* cloud = message.mutable_pointcloud();
  cloud->set_data(std::string(256 * 1024, 'x'));
  int delivered = 0;
  StreamDecoder decoder(
      Transport::WiFi,
      [&](sensor::SensorMessage&& result) {
        EXPECT_EQ(result.pointcloud().data(), cloud->data());
        ++delivered;
        return true;
      },
      stats);
  const auto payload = message.SerializeAsString();
  ASSERT_TRUE(send(decoder, wifi(1, 0, false, payload.substr(0, 100000)) +
                                wifi(1, 1, true, payload.substr(100000))));
  ASSERT_TRUE(send(decoder, wifi(2, 0, true, payload)));
  EXPECT_EQ(delivered, 2);
  EXPECT_EQ(stats.rejected.load(), 0u);
}

}  // namespace sensorstream::test
