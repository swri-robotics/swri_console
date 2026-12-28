// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************


#include <gtest/gtest.h>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QMetaType>
#include <QObject>

#include <algorithm>
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <ratio>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

#include "swri_console/log_database.hpp"
#include "swri_console/ros_thread.hpp"

namespace
{
using rcl_interfaces::msg::Log;

/// Handles events until a condition is true.  Returns false if it takes too long.
bool waitFor(const std::function<bool()> & condition)
{
  QElapsedTimer timer;
  timer.start();
  while (!condition()) {
    if (timer.elapsed() > 15000) {
      return false;
    }
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
  }
  return true;
}
}  // namespace

TEST(RosThread, ReceivesEveryMessageOfABurst)
{
  // This arrives between two spins of the thread, and is more than the default
  // queue of RosoutQoS (1000) can hold.
  const int message_count = 4000;

  int argc = 1;
  char name[] = "test_ros_thread";
  char * argv[] = {name, nullptr};
  swri_console::RosThread thread(argc, argv);
  swri_console::LogDatabase database;
  QObject::connect(
    &thread, SIGNAL(logReceived(std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>)),
    &database, SLOT(queueMessages(const std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>&)));
  QObject::connect(&thread, SIGNAL(spun()), &database, SLOT(processQueue()));

  auto node = std::make_shared<rclcpp::Node>("test_ros_thread");
  auto publisher = node->create_publisher<Log>(
    "/rosout", rclcpp::QoS(message_count).reliable().transient_local());
  thread.start();

  // Other nodes can publish to /rosout too, including the ones in this test.
  const auto received = [&](const std::string & logger) {
      return std::count_if(
        database.log().begin(), database.log().end(),
        [&](const swri_console::LogEntry & entry) {return entry.node == logger;});
    };

  // The publisher can find the subscription before the subscription finds the
  // publisher, and the first messages can be lost until then.  Wait until one
  // arrives, because this only tests the queue.
  Log message;
  message.level = Log::INFO;
  message.name = "connection";
  const bool is_connected = waitFor(
    [&]() {
      publisher->publish(message);
      // Without a pause, these would fill the queue.
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      QCoreApplication::processEvents();
      return received("connection") > 0;
    });
  EXPECT_TRUE(is_connected);

  message.name = "burst";
  for (int i = 0; i < message_count; i++) {
    message.line = i;
    publisher->publish(message);
  }

  waitFor([&]() {return received("burst") >= message_count;});
  EXPECT_EQ(message_count, received("burst"));

  thread.shutdown();
  EXPECT_TRUE(thread.wait(5000));
}

/// Publishes messages with the normal QoS and with another one, and returns how often each
/// one was received.  The first ones have odd numbers, and the other ones have even numbers.
std::map<int, int> receiveFromTwoPublishers(const rclcpp::QoS & other_qos, int message_count)
{
  int argc = 1;
  char name[] = "test_ros_thread";
  char * argv[] = {name, nullptr};
  swri_console::RosThread thread(argc, argv);
  swri_console::LogDatabase database;
  QObject::connect(
    &thread, SIGNAL(logReceived(std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>)),
    &database, SLOT(queueMessages(const std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>&)));
  QObject::connect(&thread, SIGNAL(spun()), &database, SLOT(processQueue()));

  auto node = std::make_shared<rclcpp::Node>("test_ros_thread");
  auto normal = node->create_publisher<Log>("/rosout", rclcpp::RosoutQoS());
  auto other = node->create_publisher<Log>("/rosout", other_qos);
  const auto publish = [](const rclcpp::Publisher<Log>::SharedPtr & publisher, int number) {
      Log message;
      message.level = Log::INFO;
      message.name = "numbered";
      message.line = number;
      publisher->publish(message);
    };
  const auto received = [&]() {
      std::map<int, int> counts;
      for (const auto & entry : database.log()) {
        if (entry.node == "numbered") {
          counts[static_cast<int>(entry.line)]++;
        }
      }
      return counts;
    };

  // The normal QoS also makes messages arrive that were sent before the thread connects.
  publish(normal, 1);
  thread.start();
  EXPECT_TRUE(waitFor([&]() {return received().count(1) > 0;}));
  // This one isn't received until the thread has found its publisher.
  EXPECT_TRUE(
    waitFor(
      [&]() {
        publish(other, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return received().count(0) > 0;
      }));

  for (int i = 1; i < message_count; i++) {
    publish(normal, 2 * i + 1);
    publish(other, 2 * i);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
  }
  // Wait until the last ones have arrived, and for duplicates that shouldn't.
  const int last = 2 * message_count - 1;
  EXPECT_TRUE(waitFor([&]() {return received().count(last) > 0;}));
  QElapsedTimer timer;
  timer.start();
  waitFor([&]() {return timer.elapsed() > 300;});
  thread.shutdown();
  std::map<int, int> counts = received();
  // This was sent any number of times.
  counts.erase(0);
  return counts;
}

TEST(RosThread, ReceivesMessagesFromVolatilePublishers)
{
  const int message_count = 100;
  const std::map<int, int> counts = receiveFromTwoPublishers(
    rclcpp::QoS(1000).reliable().durability_volatile(), message_count);
  // Both subscriptions receive the messages of the normal publisher.
  EXPECT_EQ(2u * message_count - 1, counts.size());
  for (const auto & count : counts) {
    EXPECT_EQ(1, count.second) << count.first;
  }
}

TEST(RosThread, ReceivesMessagesFromBestEffortPublishers)
{
  const int message_count = 100;
  const std::map<int, int> counts = receiveFromTwoPublishers(
    rclcpp::QoS(1000).best_effort().durability_volatile(), message_count);
  int normal_count = 0;
  int other_count = 0;
  for (const auto & count : counts) {
    EXPECT_EQ(1, count.second) << count.first;
    (count.first % 2 == 1 ? normal_count : other_count)++;
  }
  EXPECT_EQ(message_count, normal_count);
  // Some of these can be lost.
  EXPECT_GT(other_count, message_count / 2);
}

TEST(RosThread, CanBeShutDownWhileItConnects)
{
  int argc = 1;
  char name[] = "test_ros_thread";
  char * argv[] = {name, nullptr};

  // Find out how long it takes to connect.
  std::chrono::nanoseconds duration{0};
  {
    swri_console::RosThread thread(argc, argv);
    bool is_connected = false;
    QObject::connect(
      &thread, &swri_console::RosThread::connected,
      QCoreApplication::instance(), [&](bool connected) {is_connected = connected;});
    const auto start = std::chrono::steady_clock::now();
    thread.start();
    EXPECT_TRUE(waitFor([&]() {return is_connected;}));
    duration = std::chrono::steady_clock::now() - start;
    thread.shutdown();
    ASSERT_TRUE(thread.wait(5000));
  }

  // It can be much slower once, which would make this test take very long.
  duration = std::min<std::chrono::nanoseconds>(duration, std::chrono::milliseconds(250));

  // This used to throw an exception in the thread, which ended the process.
  const int step_count = 40;
  for (int i = 0; i < step_count; i++) {
    swri_console::RosThread thread(argc, argv);
    thread.start();
    std::this_thread::sleep_for(duration * i / step_count);
    thread.shutdown();
    EXPECT_TRUE(thread.isFinished());
    EXPECT_FALSE(rclcpp::ok());
  }
}

TEST(RosThread, DoesNotUseTheSignalHandlersOfRclcpp)
{
  // They would shut ROS down while the thread is using it.
  int argc = 1;
  char name[] = "test_ros_thread";
  char * argv[] = {name, nullptr};
  swri_console::RosThread thread(argc, argv);
  EXPECT_EQ(rclcpp::SignalHandlerOptions::None, rclcpp::get_current_signal_handler_options());
  thread.shutdown();
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QCoreApplication app(argc, argv);
  // ConsoleMaster does this in the real program.
  qRegisterMetaType<std::vector<Log::ConstSharedPtr>>(
    "std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>");
  return RUN_ALL_TESTS();
}
