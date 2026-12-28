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
#include <QByteArray>
#include <QChar>
#include <QDir>
#include <QFile>
#include <QIODevice>
#include <QLatin1Char>
#include <QList>
#include <QModelIndex>
#include <QSettings>
#include <QString>
#include <Qt>
#include <QTemporaryDir>
#include <QTextDocument>
#include <QVariant>

#include <sys/resource.h>

#include <csignal>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

#include "swri_console/log_database.hpp"
#include "swri_console/log_database_proxy_model.hpp"
#include "swri_console/node_list_model.hpp"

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

/// Returns the contents of a file, or an empty string if it doesn't exist.
std::string readFile(const QString & filename)
{
  QFile file(filename);
  return file.open(QIODevice::ReadOnly) ? file.readAll().toStdString() : "";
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

TEST(LogDatabaseProxyModel, ShowsEveryMillisecond)
{
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  model.setNodeFilter({"talker"});
  model.setSeverityFilter(0xff);
  model.setHumanReadableTime(true);
  addMessage(database, 1700000000);
  for (uint32_t i = 0; i < 1000; i++) {
    addMessage(database, 1700000007, i * 1000000);
  }
  // Times are rounded down.
  addMessage(database, 1700000007, 999999999);
  ASSERT_EQ(1002, model.rowCount(QModelIndex()));

  for (const bool is_absolute : {false, true}) {
    SCOPED_TRACE(is_absolute);
    model.setAbsoluteTime(is_absolute);
    int wrong_count = 0;
    for (int i = 0; i <= 1000; i++) {
      // The milliseconds are after the last colon of the header.
      const QString shown =
        model.index(i + 1).data().toString().section(" [", 0, 0).section(':', -2);
      const int milliseconds = i < 1000 ? i : 999;
      const QString seconds = is_absolute ? "27" : "07";
      if (shown != seconds + QString(":%1").arg(milliseconds, 3, 10, QLatin1Char('0'))) {
        wrong_count++;
      }
    }
    EXPECT_EQ(0, wrong_count);
  }
}

TEST(LogDatabaseProxyModel, ShowsTheDetailsOfMessages)
{
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  // These would all be changed if they were shown as HTML or used as a format.
  auto log = std::make_shared<Log>();
  log->name = "<b>talker</b>";
  log->level = Log::ERROR;
  log->stamp.sec = 1700000000;
  log->stamp.nanosec = 250000000;
  log->function = "operator<<";
  log->file = "%1 %s &amp;.cpp";
  log->line = 42;
  log->msg = "std::vector<int> failed\n  a < b && c > d";
  model.setNodeFilter({log->name});
  model.setSeverityFilter(0xff);
  database.queueMessage(log);
  database.processQueue();
  ASSERT_EQ(2, model.rowCount(QModelIndex()));

  const std::string details =
    "Timestamp: 1700000000.250000\n"
    "Node: <b>talker</b>\n"
    "Function: operator<<\n"
    "File: %1 %s &amp;.cpp\n"
    "Line: 42\n";
  QTextDocument tooltip;
  tooltip.setHtml(model.index(1).data(Qt::ToolTipRole).toString());
  EXPECT_EQ(details + "\n" + log->msg, tooltip.toPlainText().toStdString());
  EXPECT_EQ(
    details + "Message: " + log->msg,
    model.index(1).data(swri_console::LogDatabaseProxyModel::ExtendedLogRole)
    .toString().toStdString());
}

TEST(LogDatabaseProxyModel, SavesTheMessagesThatAreShown)
{
  const QTemporaryDir directory;
  ASSERT_TRUE(directory.isValid());
  const QString filename = directory.filePath("logs.txt");
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  model.setNodeFilter({"talker"});
  model.setSeverityFilter(0xff);
  model.setOutputFormat("{severity} {message}");

  EXPECT_EQ("", model.saveToFile(filename).toStdString());
  EXPECT_TRUE(QFile::exists(filename));
  EXPECT_EQ("", readFile(filename));

  auto log = std::make_shared<Log>();
  log->name = "talker";
  log->level = Log::WARN;
  log->msg = "25 \u00b0C\nsecond line";
  database.queueMessage(log);
  auto hidden = std::make_shared<Log>();
  hidden->name = "listener";
  hidden->msg = "hidden";
  database.queueMessage(hidden);
  database.processQueue();
  EXPECT_EQ("", model.saveToFile(filename).toStdString());
  EXPECT_EQ("WARN 25 \u00b0C\nWARN second line\n", readFile(filename));
}

TEST(LogDatabaseProxyModel, ReportsErrorsWhenItSaves)
{
  const QTemporaryDir directory;
  ASSERT_TRUE(directory.isValid());
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel model(&database);
  model.setNodeFilter({"talker"});
  model.setSeverityFilter(0xff);
  for (int i = 0; i < 1000; i++) {
    addMessage(database, 1);
  }
  EXPECT_NE("", model.saveToFile(directory.filePath("missing/logs.txt")).toStdString());
  EXPECT_NE("", model.saveToFile(directory.path()).toStdString());

  // Limiting the size of files has the same effect as a full disk.
  const QString filename = directory.filePath("logs.txt");
  QFile file(filename);
  ASSERT_TRUE(file.open(QIODevice::WriteOnly));
  file.write("old");
  file.close();
  rlimit original_limit = {};
  ASSERT_EQ(0, getrlimit(RLIMIT_FSIZE, &original_limit));
  rlimit limit = original_limit;
  limit.rlim_cur = 4096;
  const auto original_handler = std::signal(SIGXFSZ, SIG_IGN);
  ASSERT_EQ(0, setrlimit(RLIMIT_FSIZE, &limit));
  const QString error = model.saveToFile(filename);
  EXPECT_EQ(0, setrlimit(RLIMIT_FSIZE, &original_limit));
  std::signal(SIGXFSZ, original_handler);
  EXPECT_NE("", error.toStdString());
  EXPECT_EQ("old", readFile(filename));
  // There isn't a temporary file left either.
  EXPECT_EQ(1, QDir(directory.path()).entryList(QDir::Files | QDir::Hidden).size());

  EXPECT_EQ("", model.saveToFile(filename).toStdString());
  EXPECT_GT(readFile(filename).size(), 4096u);
}

TEST(LogDatabaseProxyModel, HasNoDataForInvalidRows)
{
  swri_console::LogDatabase database;
  swri_console::LogDatabaseProxyModel messages(&database);
  swri_console::NodeListModel nodes(&database);
  messages.setNodeFilter({"talker"});
  messages.setSeverityFilter(0xff);
  addMessage(database, 1);
  const QModelIndex message = messages.index(0);
  const QModelIndex node = nodes.index(0);
  EXPECT_TRUE(messages.data(message, Qt::DisplayRole).isValid());
  EXPECT_TRUE(nodes.data(node, Qt::DisplayRole).isValid());
  EXPECT_EQ("talker", nodes.nodeName(node));

  EXPECT_FALSE(messages.data(QModelIndex(), Qt::DisplayRole).isValid());
  EXPECT_FALSE(nodes.data(QModelIndex(), Qt::DisplayRole).isValid());
  EXPECT_EQ("", nodes.nodeName(QModelIndex()));
  // These rows don't exist anymore.
  database.clear();
  nodes.clear();
  EXPECT_FALSE(messages.data(message, Qt::DisplayRole).isValid());
  EXPECT_FALSE(nodes.data(node, Qt::DisplayRole).isValid());
  EXPECT_EQ("", nodes.nodeName(node));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  // LogDatabaseProxyModel gets its default colors from the palette.
  QApplication app(argc, argv);
  // Don't use or change the settings of the user who runs the tests.
  const QTemporaryDir directory;
  QSettings::setDefaultFormat(QSettings::IniFormat);
  QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory.path());
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  return RUN_ALL_TESTS();
}
