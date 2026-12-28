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
#include <QApplication>
#include <QChar>
#include <QModelIndex>
#include <QString>
#include <QVariant>

#include <initializer_list>

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

#include "swri_console/log_database.h"
#include "swri_console/log_database_proxy_model.h"

namespace
{
using rcl_interfaces::msg::Log;

void addMessage(swri_console::LogDatabase & database, int32_t seconds, uint32_t nanoseconds = 0)
{
  auto log = std::make_shared<Log>();
  log->name = "talker";
  log->level = Log::INFO;
  log->stamp.sec = seconds;
  log->stamp.nanosec = nanoseconds;
  database.queueMessage(log);
  database.processQueue();
}

/// Returns the relative timestamps that are shown for messages with the given times.
std::vector<std::string> relativeTimes(const std::vector<int32_t> & times)
{
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  model.setNodeFilter({"talker"});
  model.setSeverityFilter(0xff);
  for (const int32_t time : times) {
    addMessage(database, time);
  }

  std::vector<std::string> shown;
  for (int i = 0; i < model.rowCount(QModelIndex()); i++) {
    // Each row starts with the level, the time, and the name of the node.
    shown.push_back(model.index(i).data().toString().section(' ', 1, 1).toStdString());
  }
  return shown;
}
}  // namespace

TEST(LogDatabase, AcceptsNegativeTimes)
{
  // These used to throw an exception.
  swri_console::LogDatabase database;
  addMessage(database, -5);
  addMessage(database, -1, 999999999);
  addMessage(database, INT32_MIN);
  ASSERT_EQ(3u, database.log().size());
  for (const auto & entry : database.log()) {
    EXPECT_EQ(0, entry.stamp.nanoseconds());
  }
  EXPECT_EQ(3u, database.messageCounts().at("talker"));
}

TEST(LogDatabase, KeepsTheTimesOfMessages)
{
  swri_console::LogDatabase database;
  addMessage(database, 0, 1);
  addMessage(database, INT32_MAX, 999999999);
  ASSERT_EQ(2u, database.log().size());
  EXPECT_EQ(1, database.log()[0].stamp.nanoseconds());
  EXPECT_EQ(INT32_MAX * int64_t{1000000000} + 999999999, database.log()[1].stamp.nanoseconds());
  EXPECT_EQ(1, database.minTime().nanoseconds());
}

TEST(LogDatabase, StartsAtTheEarliestRealTime)
{
  swri_console::LogDatabase database;
  for (const int32_t time : {-5, 0, 300, 200, -5, 0, 400}) {
    addMessage(database, time);
  }
  EXPECT_EQ(200, database.minTime().seconds());
}

TEST(LogDatabase, StartsAgainAfterItIsCleared)
{
  swri_console::LogDatabase database;
  addMessage(database, 100);
  database.clear();
  EXPECT_TRUE(database.log().empty());
  EXPECT_TRUE(database.messageCounts().empty());
  addMessage(database, 300);
  addMessage(database, 200);
  EXPECT_EQ(200, database.minTime().seconds());
}

TEST(LogDatabase, ClearsMessagesThatAreNotProcessedYet)
{
  swri_console::LogDatabase database;
  database.queueMessage(std::make_shared<Log>());
  database.clear();
  database.processQueue();
  EXPECT_TRUE(database.log().empty());
  EXPECT_TRUE(database.messageCounts().empty());
}

TEST(LogDatabaseProxyModel, ShowsRelativeTimesAfterTheDatabaseIsCleared)
{
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  model.setNodeFilter({"talker"});
  model.setSeverityFilter(0xff);
  addMessage(database, 1000);
  database.clear();
  addMessage(database, 1700000000);
  addMessage(database, 1700000001);
  ASSERT_EQ(2, model.rowCount(QModelIndex()));
  EXPECT_EQ("0:00:00:000", model.index(0).data().toString().section(' ', 1, 1).toStdString());
  EXPECT_EQ("0:00:01:000", model.index(1).data().toString().section(' ', 1, 1).toStdString());
}

TEST(LogDatabaseProxyModel, ShowsRelativeTimesWithMessagesWithoutOne)
{
  const std::vector<std::string> expected = {
    "0:00:00:000", "0:00:00:000", "0:00:00:000", "1:01:01:000", "0:00:00:000"};
  EXPECT_EQ(expected, relativeTimes({-5, 0, 1000000, 1003661, 0}));
  EXPECT_EQ((std::vector<std::string>{"0:00:00:000", "0:00:00:000"}), relativeTimes({0, -5}));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  // LogDatabaseProxyModel gets its default colors from the palette.
  QApplication app(argc, argv);
  return RUN_ALL_TESTS();
}
