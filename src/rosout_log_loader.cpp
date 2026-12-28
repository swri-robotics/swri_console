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


#include "swri_console/rosout_log_loader.hpp"

#include <QChar>
#include <QDateTime>
#include <QDir>
#include <QDirIterator>
#include <QFileDialog>
#include <QFileInfo>
#include <QList>
#include <QRegularExpression>
#include <QRegularExpressionMatch>
#include <QStringList>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>

namespace swri_console
{
namespace
{
using rcl_interfaces::msg::Log;

constexpr int64_t kNanosecondsPerSecond = 1000000000;

/// ros2 launch adds a time to each line of a program's output.  A line without a header
/// is part of the message before it if it was read at most this much later.
constexpr int64_t kMaxMessageDuration = 50000000;

/// The parts of a line in a log file.
struct Line
{
  /// False if the line doesn't have a header.
  bool is_message = false;
  /// The program that wrote the line, such as "talker-1", if ros2 launch started it.
  QString process;
  /// When the message was logged, in nanoseconds, or -1 if that's not in the line.
  int64_t time = -1;
  /// When ros2 launch read the line, in nanoseconds, or -1 if that's not in the line.
  int64_t read_time = -1;
  uint8_t level = Log::DEBUG;
  QString name;
  QString text;
};

struct Message
{
  Log::SharedPtr log;
  int64_t time = -1;
  int64_t read_time = -1;
};

struct Formats
{
  QRegularExpression node;
  QRegularExpression launch;
  QRegularExpression output;

  Formats()
  {
    const QString time("(\\d+)\\.(\\d+)");
    const QString level("\\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL|CRITICAL)\\]");
    const QString name_and_text("\\[([^\\]]*)\\]: ?(.*)$");
    // ros2 launch adds a number to the name of every program.
    const QString prefix("^(?:" + time + " )?(?:\\[([^\\]\\s]+-\\d+)\\] )?");

    // [INFO] [1798405116.917107059] [robot.talker]: Hello
    // 1798405116.9172144 [talker-1] [INFO] [1798405116.917107059] [robot.talker]: Hello
    node.setPattern(prefix + level + " \\[" + time + "\\] " + name_and_text);
    // 1798405116.9172144 [INFO] [launch]: Hello
    launch.setPattern("^" + time + " " + level + " " + name_and_text);
    // 1798405116.9172144 [talker-1] Hello
    output.setPattern("^(?:" + time + " )?\\[([^\\]\\s]+-\\d+)\\](?: (.*))?$");
  }
};

uint8_t parseLevel(const QString & level)
{
  // ros2 launch uses Python's names for the levels.
  if (level == "FATAL" || level == "CRITICAL") {
    return Log::FATAL;
  }
  if (level == "ERROR") {
    return Log::ERROR;
  }
  if (level == "WARN" || level == "WARNING") {
    return Log::WARN;
  }
  return level == "INFO" ? Log::INFO : Log::DEBUG;
}

/// Returns a time in nanoseconds, or -1 if there is none or it doesn't fit in a message.
int64_t parseTime(const QString & seconds, const QString & fraction)
{
  bool ok = false;
  const int64_t whole_seconds = seconds.toInt(&ok);
  if (!ok) {
    return -1;
  }
  // Nodes write 9 digits, but ros2 launch only writes 7.
  return whole_seconds * kNanosecondsPerSecond + fraction.leftJustified(9, '0', true).toInt();
}

Line parseLine(const QString & text)
{
  static const Formats formats;

  Line line;
  QRegularExpressionMatch match = formats.node.match(text);
  if (match.hasMatch()) {
    line.is_message = true;
    line.read_time = parseTime(match.captured(1), match.captured(2));
    line.process = match.captured(3);
    line.level = parseLevel(match.captured(4));
    line.time = parseTime(match.captured(5), match.captured(6));
    line.name = match.captured(7);
    line.text = match.captured(8);
    return line;
  }

  match = formats.launch.match(text);
  if (match.hasMatch()) {
    line.is_message = true;
    line.time = parseTime(match.captured(1), match.captured(2));
    line.level = parseLevel(match.captured(3));
    line.name = match.captured(4);
    line.text = match.captured(5);
    return line;
  }

  match = formats.output.match(text);
  if (match.hasMatch()) {
    line.read_time = parseTime(match.captured(1), match.captured(2));
    line.time = line.read_time;
    line.process = match.captured(3);
    line.text = match.captured(4);
    return line;
  }

  line.text = text;
  return line;
}

/// Removes the color codes and carriage returns that programs write to a terminal.
QString cleanText(QString text)
{
  static const QRegularExpression colors("\x1b\\[[0-9;]*m");
  if (text.contains('\x1b')) {
    text.remove(colors);
  }
  if (text.endsWith('\r')) {
    text.chop(1);
  }
  return text;
}

Log::SharedPtr makeLog(const Line & line, const QString & file_name)
{
  auto log = std::make_shared<Log>();
  log->msg = line.text.toStdString();
  if (line.is_message) {
    log->level = line.level;
    // There's only a function if RCUTILS_CONSOLE_OUTPUT_FORMAT was set to something like
    // "{time} [{severity}] [{name}::{function_name}]: {message}".
    log->name = line.name.section("::", 0, 0).toStdString();
    log->function = line.name.section("::", 1).toStdString();
    if (log->name.empty()) {
      log->name = file_name.toStdString();
    }
  } else if (!line.process.isEmpty()) {
    // The program printed this without using a logger.
    log->level = Log::INFO;
    log->name = line.process.toStdString();
  } else {
    log->level = Log::DEBUG;
    log->name = file_name.toStdString() + "-unparsed";
  }
  return log;
}

std::vector<Message> readMessages(std::istream & file, const QString & file_name)
{
  std::vector<Message> messages;
  // The index of the last message of each process, or of an empty name if ros2 launch
  // didn't add one.  The output of several processes can be mixed in one file.
  std::map<QString, size_t> last_messages;

  for (std::string raw_line; std::getline(file, raw_line); ) {
    const QString text = cleanText(QString::fromStdString(raw_line));
    Line line = parseLine(text);

    if (!line.is_message) {
      // In a node's own log, this is only text that looks like the output of a process.
      if (line.read_time < 0 && last_messages.count(QString()) > 0) {
        line = Line();
        line.text = text;
      }

      const auto last = last_messages.find(line.process);
      if (last != last_messages.end()) {
        const Message & message = messages[last->second];
        if (line.read_time < 0 || line.read_time - message.read_time <= kMaxMessageDuration) {
          message.log->msg += "\n" + line.text.toStdString();
          continue;
        }
      }
      if (line.text.trimmed().isEmpty()) {
        continue;
      }
    }

    if (line.is_message) {
      last_messages[line.process] = messages.size();
    }
    Message message;
    message.log = makeLog(line, file_name);
    message.time = line.time;
    message.read_time = line.read_time;
    messages.push_back(message);
  }
  return messages;
}

/// Sets the time of every message.  Those without one use the time of the message before
/// them, or else of the first message that has one, or else the default.  They can't use 0,
/// because that would become the start of the relative timestamps of all of the messages.
void setTimes(const std::vector<Message> & messages, int64_t default_time)
{
  int64_t time = default_time;
  for (const Message & message : messages) {
    if (message.time >= 0) {
      time = message.time;
      break;
    }
  }
  for (const Message & message : messages) {
    if (message.time >= 0) {
      time = message.time;
    }
    message.log->stamp.sec = static_cast<int32_t>(time / kNanosecondsPerSecond);
    message.log->stamp.nanosec = static_cast<uint32_t>(time % kNanosecondsPerSecond);
  }
}
}  // namespace

void RosoutLogLoader::loadRosLogDirectory(const QString & logdirectory_name)
{
  QDirIterator it(logdirectory_name, QStringList() << "*.log", QDir::Files);
  while (it.hasNext()) {
    QString filename = it.next();
    printf("Loading log file %s ...\n", filename.toStdString().c_str());
    loadRosLog(filename);
  }
}

void RosoutLogLoader::loadRosLog(const QString & logfile_name)
{
  const QFileInfo file_info(logfile_name);
  std::ifstream logfile(logfile_name.toStdString());
  const std::vector<Message> messages = readMessages(logfile, file_info.fileName());
  setTimes(messages, file_info.lastModified().toMSecsSinceEpoch() * 1000000);
  for (const Message & message : messages) {
    emit logReceived(message.log);
  }
  emit finishedReading();
}

void RosoutLogLoader::promptForLogFile()
{
  QString filename = QFileDialog::getOpenFileName(
    nullptr,
    tr("Open ROS Log File"),
    QDir::homePath(),
    tr("Log Files (*.log)"));

  if (filename != nullptr) {
    loadRosLog(filename);
  }
}

void RosoutLogLoader::promptForLogDirectory()
{
  QString dirname = QFileDialog::getExistingDirectory(
    nullptr,
    tr("Open directory containing log files"),
    QDir::homePath());

  if (dirname != nullptr) {
    loadRosLogDirectory(dirname);
  }
}


}  // namespace swri_console
