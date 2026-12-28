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


#include "swri_console/log_database.h"

#include <QChar>

#include <limits>
#include <memory>

namespace swri_console
{
namespace
{
/// Returns the earliest time before there are any messages, which is later than any real one.
rclcpp::Time initialMinTime()
{
  return rclcpp::Time(std::numeric_limits<rcl_time_point_value_t>::max());
}
}  // namespace

LogDatabase::LogDatabase()
: min_time_(initialMinTime())
{
}

void LogDatabase::clear()
{
  msg_counts_.clear();
  log_.clear();
  new_msgs_.clear();
  min_time_ = initialMinTime();
  Q_EMIT databaseCleared();
}

void LogDatabase::queueMessage(const rcl_interfaces::msg::Log::ConstSharedPtr msg)
{
  // rclcpp::Time throws an exception for a negative time.
  rclcpp::Time stamp_time(0, 0, min_time_.get_clock_type());
  if (msg->stamp.sec >= 0) {
    stamp_time = rclcpp::Time(msg->stamp, min_time_.get_clock_type());
  }
  // A time of 0 is not a real one.  If it was the earliest, the relative timestamps of all
  // of the other messages would start in 1970.
  if (stamp_time.nanoseconds() > 0 && stamp_time < min_time_) {
    min_time_ = stamp_time;
    Q_EMIT minTimeUpdated();
  }

  msg_counts_[msg->name]++;

  LogEntry log;
  log.stamp = stamp_time;
  log.setLogLvl(msg->level);
  log.node = msg->name;
  log.file = msg->file;
  log.function = msg->function;
  log.line = msg->line;
  log.text = QString(msg->msg.c_str()).split('\n');
  // log.seq = msg->header.seq;
  new_msgs_.push_back(log);
}

void LogDatabase::queueMessages(const std::vector<rcl_interfaces::msg::Log::ConstSharedPtr> & msgs)
{
  for (const auto & msg : msgs) {
    queueMessage(msg);
  }
}

void LogDatabase::processQueue()
{
  if (new_msgs_.empty()) {
    return;
  }

  log_.insert(
    log_.end(),
    new_msgs_.begin(),
    new_msgs_.end());
  new_msgs_.clear();

  Q_EMIT messagesAdded();
}
}  // namespace swri_console
