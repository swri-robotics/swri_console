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
#include <QDateTime>
#include <QFile>
#include <QFileInfo>
#include <QObject>
#include <QString>
#include <QTemporaryDir>

#include <ostream>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

#include "swri_console/log_database.hpp"
#include "swri_console/rosout_log_loader.hpp"

namespace
{
using rcl_interfaces::msg::Log;

/// The parts of a message that are in a log file.
struct Entry
{
  int level;
  int64_t time;
  std::string name;
  std::string text;

  bool operator==(const Entry & other) const
  {
    return level == other.level && time == other.time && name == other.name && text == other.text;
  }
};

std::ostream & operator<<(std::ostream & stream, const Entry & entry)
{
  return stream << "level " << entry.level << ", time " << entry.time << ", name '" <<
         entry.name << "', text '" << entry.text << "'";
}

class RosoutLogLoaderTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(directory_.isValid());
    QObject::connect(
      &loader_, &swri_console::RosoutLogLoader::logReceived,
      [this](const Log::ConstSharedPtr log) {
        entries_.push_back(
          {log->level, rclcpp::Time(log->stamp).nanoseconds(), log->name, log->msg});
        functions_.push_back(log->function);
        database_.queueMessage(log);
      });
    QObject::connect(
      &loader_, &swri_console::RosoutLogLoader::finishedReading,
      [this]() {finished_count_++;});
  }

  QString writeFile(const std::string & contents, const QString & name = "test.log")
  {
    QFile file(directory_.filePath(name));
    EXPECT_TRUE(file.open(QFile::WriteOnly));
    file.write(contents.data(), contents.size());
    return file.fileName();
  }

  std::vector<Entry> load(const std::string & contents)
  {
    entries_.clear();
    functions_.clear();
    loader_.loadRosLog(writeFile(contents));
    return entries_;
  }

  QTemporaryDir directory_;
  swri_console::RosoutLogLoader loader_;
  swri_console::LogDatabase database_;
  std::vector<Entry> entries_;
  std::vector<std::string> functions_;
  int finished_count_ = 0;
};
}  // namespace

TEST_F(RosoutLogLoaderTest, ReadsTheLogOfANode)
{
  const std::vector<Entry> expected = {
    {Log::DEBUG, 1798414248288405535, "robot.talker", "debug"},
    {Log::INFO, 1798414248288575577, "robot.talker", "[brackets] [inside]: yes"},
    {Log::WARN, 1798414248288708328, "robot.talker.sub", "colon: x"},
    {Log::ERROR, 1798414249000000001, "talker", "unicode \u00e9 \u65e5"},
    {Log::FATAL, 1798414249000000002, "talker", ""},
  };
  EXPECT_EQ(
    expected, load(
      "[DEBUG] [1798414248.288405535] [robot.talker]: debug\n"
      "[INFO] [1798414248.288575577] [robot.talker]: [brackets] [inside]: yes\n"
      "[WARN] [1798414248.288708328] [robot.talker.sub]: colon: x\n"
      "[ERROR] [1798414249.000000001] [talker]: unicode \u00e9 \u65e5\n"
      "[FATAL] [1798414249.000000002] [talker]: \n"));
  EXPECT_EQ(1, finished_count_);
}

TEST_F(RosoutLogLoaderTest, KeepsTheLinesOfAMessageTogether)
{
  const std::vector<Entry> expected = {
    {Log::ERROR, 1000000000, "talker", "one\n\n  two\n[INFO] not a header\n[item-1] x\nend"},
    {Log::INFO, 2000000000, "talker", "next"},
  };
  EXPECT_EQ(
    expected, load(
      "[ERROR] [1.000000000] [talker]: one\n"
      "\n"
      "  two\n"
      "[INFO] not a header\n"
      "[item-1] x\n"
      "end\n"
      "[INFO] [2.000000000] [talker]: next\n"));
}

TEST_F(RosoutLogLoaderTest, ReadsTheLogOfRos2Launch)
{
  // It has fewer digits in its times, and Python's names for the levels.
  const std::vector<Entry> expected = {
    {Log::INFO, 1798414305080297000, "launch", "All log files can be found below /tmp"},
    {Log::WARN, 1798414305500000000, "launch", "warning"},
    {Log::ERROR, 1798414305098457600, "talker-3", "process has died [exit code 3]"},
    {Log::FATAL, 1798414306000000000, "launch.user", "critical"},
  };
  EXPECT_EQ(
    expected, load(
      "1798414305.0802970 [INFO] [launch]: All log files can be found below /tmp\n"
      "1798414305.5 [WARNING] [launch]: warning\n"
      "1798414305.0984576 [ERROR] [talker-3]: process has died [exit code 3]\n"
      "1798414306.0000000 [CRITICAL] [launch.user]: critical\n"));
}

TEST_F(RosoutLogLoaderTest, SeparatesTheOutputOfProcessesInTheLogOfRos2Launch)
{
  const std::vector<Entry> expected = {
    {Log::WARN, 100100000000, "a", "one\ntwo\n\nthree"},
    {Log::INFO, 100200000000, "b", "other\nend"},
    {Log::INFO, 100001000000, "launch", "started"},
    {Log::INFO, 101000000000, "a-1", "printed later"},
    {Log::INFO, 101000100000, "c-3", "only prints"},
    {Log::INFO, 101000200000, "c-3", "more"},
  };
  EXPECT_EQ(
    expected, load(
      "100.0000100 [a-1] \x1b[33m[WARN] [100.100000000] [a]: one\r\n"
      "100.0000200 [b-2] [INFO] [100.200000000] [b]: other\n"
      "100.0000300 [a-1] two\r\n"
      "100.0000400 [a-1] \r\n"
      "100.0010000 [INFO] [launch]: started\n"
      "100.0000500 [b-2] end\n"
      "100.0000600 [a-1] three\x1b[0m\r\n"
      "101.0000000 [a-1] printed later\n"
      "101.0001000 [c-3] only prints\n"
      "101.0002000 [c-3] more\n"));
}

TEST_F(RosoutLogLoaderTest, ReadsTheOutputFileOfAProcess)
{
  const std::vector<Entry> expected = {
    {Log::INFO, 5000000000, "a-1", "printed first"},
    {Log::INFO, 5000000000, "robot.a", "one\ntwo"},
    {Log::ERROR, 6000000000, "robot.a", "next"},
  };
  EXPECT_EQ(
    expected, load(
      "[a-1] printed first\n"
      "[a-1] [INFO] [5.000000000] [robot.a]: one\n"
      "[a-1] two\n"
      "[a-1] [ERROR] [6.000000000] [robot.a]: next\n"));
}

TEST_F(RosoutLogLoaderTest, ReadsTheNamesOfFunctions)
{
  const std::vector<Entry> expected = {
    {Log::INFO, 1724314618146484723, "robot.talker", "with a function"},
    {Log::INFO, 1724314619000000000, "robot.talker", "without one"},
  };
  EXPECT_EQ(
    expected, load(
      "1724314618.146484723 [INFO] [robot.talker::publish]: with a function\n"
      "1724314619.000000000 [INFO] [robot.talker]: without one\n"));
  EXPECT_EQ((std::vector<std::string>{"publish", ""}), functions_);
}

TEST_F(RosoutLogLoaderTest, UsesTheTimesOfOtherMessagesForLinesWithoutOne)
{
  const std::vector<Entry> expected = {
    {Log::DEBUG, 7000000000, "test.log-unparsed", "a"},
    {Log::DEBUG, 7000000000, "test.log-unparsed", "b"},
    {Log::INFO, 7000000000, "talker", "first"},
  };
  EXPECT_EQ(expected, load("a\n\nb\n[INFO] [7.000000000] [talker]: first\n"));
}

TEST_F(RosoutLogLoaderTest, UsesTheTimeOfTheFileWithoutAnyMessages)
{
  const auto entries = load("only\ntext\n");
  ASSERT_EQ(2u, entries.size());
  const QFileInfo file_info(directory_.filePath("test.log"));
  const int64_t time = file_info.lastModified().toMSecsSinceEpoch() * 1000000;
  EXPECT_EQ((Entry{Log::DEBUG, time, "test.log-unparsed", "only"}), entries[0]);
  EXPECT_EQ((Entry{Log::DEBUG, time, "test.log-unparsed", "text"}), entries[1]);
}

TEST_F(RosoutLogLoaderTest, DoesNotChangeTheStartOfOtherMessages)
{
  // This used to become the start of the relative timestamps, with a time of 0.
  auto live = std::make_shared<Log>();
  live->stamp.sec = 1000;
  database_.queueMessage(live);
  load("a line without a header\n");
  EXPECT_EQ(1000.0, database_.minTime().seconds());
}

TEST_F(RosoutLogLoaderTest, ReadsLongWordsAndLines)
{
  // These used to overflow buffers on the stack.
  const std::string word(100000, 'x');
  const std::vector<std::string> lines = {
    "1.5 " + word + " more",
    "[" + word + "][" + word + "] text",
    "1.5 [" + word + "] [talker]: text",
    "1.5 INFO [" + word + ":1(" + word + ") [topics: " + word + "] text",
  };
  for (const std::string & line : lines) {
    const auto entries = load(line + "\n");
    ASSERT_EQ(1u, entries.size());
    EXPECT_EQ(line, entries[0].text);
  }

  const auto entries = load("[INFO] [1.000000000] [" + word + "]: " + word + "\n");
  ASSERT_EQ(1u, entries.size());
  EXPECT_EQ(word, entries[0].name);
  EXPECT_EQ(word, entries[0].text);
}

TEST_F(RosoutLogLoaderTest, HandlesTimesThatDoNotFit)
{
  const auto entries = load(
    "[INFO] [99999999999.000000000] [talker]: too large\n"
    "[INFO] [5.1234567891234] [talker]: too many digits\n"
    "[INFO] [-5.000000000] [talker]: negative\n");
  ASSERT_EQ(2u, entries.size());
  EXPECT_EQ("too large", entries[0].text);
  EXPECT_EQ(5123456789, entries[0].time);
  EXPECT_EQ("too many digits\n[INFO] [-5.000000000] [talker]: negative", entries[1].text);
  EXPECT_EQ(5123456789, entries[1].time);
}

TEST_F(RosoutLogLoaderTest, HandlesFilesWithoutLines)
{
  EXPECT_TRUE(load("").empty());
  EXPECT_TRUE(load("\n\n").empty());
  loader_.loadRosLog(directory_.filePath("missing.log"));
  EXPECT_TRUE(entries_.empty());
  EXPECT_EQ(3, finished_count_);
}

TEST_F(RosoutLogLoaderTest, ReadsEveryLogFileInADirectory)
{
  writeFile("[INFO] [1.000000000] [a]: x\n", "a.log");
  writeFile("[INFO] [2.000000000] [b]: x\n", "b.log");
  writeFile("[INFO] [3.000000000] [c]: x\n", "c.txt");
  loader_.loadRosLogDirectory(directory_.path());
  EXPECT_EQ(2u, entries_.size());
  EXPECT_EQ(2, finished_count_);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QCoreApplication app(argc, argv);
  return RUN_ALL_TESTS();
}
