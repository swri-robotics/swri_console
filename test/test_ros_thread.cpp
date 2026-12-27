// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL Southwest Research Institute® BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
// OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
// DAMAGE.
//
// *****************************************************************************

#include <gtest/gtest.h>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QMetaType>

#include <algorithm>
#include <functional>
#include <memory>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

#include <swri_console/log_database.h>
#include <swri_console/ros_thread.h>

namespace
{
using rcl_interfaces::msg::Log;

/// Handles events until a condition is true.  Returns false if it takes too long.
bool waitFor(const std::function<bool()>& condition)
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
  // queues of BestAvailableQoS (10) and RosoutQoS (1000) can hold.
  const int message_count = 4000;

  int argc = 1;
  char name[] = "test_ros_thread";
  char* argv[] = {name, nullptr};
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
  const bool is_connected = waitFor([&]() {return publisher->get_subscription_count() > 0;});
  EXPECT_TRUE(is_connected);

  Log message;
  message.name = "burst";
  message.level = Log::INFO;
  for (int i = 0; i < message_count; i++) {
    message.line = i;
    publisher->publish(message);
  }

  // Other nodes can publish to /rosout too, including the ones in this test.
  const auto received = [&]() {
      return std::count_if(
        database.log().begin(), database.log().end(),
        [](const swri_console::LogEntry& entry) {return entry.node == "burst";});
    };
  waitFor([&]() {return received() >= message_count;});
  EXPECT_EQ(message_count, received());

  thread.shutdown();
  EXPECT_TRUE(thread.wait(5000));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QCoreApplication app(argc, argv);
  // ConsoleMaster does this in the real program.
  qRegisterMetaType<std::vector<Log::ConstSharedPtr>>(
    "std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>");
  return RUN_ALL_TESTS();
}
