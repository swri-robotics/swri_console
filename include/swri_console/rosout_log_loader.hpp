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


#ifndef SWRI_CONSOLE__ROSOUT_LOG_LOADER_HPP_
#define SWRI_CONSOLE__ROSOUT_LOG_LOADER_HPP_

#include <QObject>
#include <QString>

#include <rcl_interfaces/msg/log.hpp>

namespace swri_console
{
class RosoutLogLoader : public QObject
{
  Q_OBJECT

public:
  /**
   * Reads a log file that was written by a ROS 2 node or by ros2 launch.
   *
   * Lines without a header are part of the message before them.
   */
  void loadRosLog(const QString & filename);

  /**
   * Reads every log file in a directory, but not in its subdirectories.
   */
  void loadRosLogDirectory(const QString & logdirectory_name);

public Q_SLOTS:
  void promptForLogFile();
  void promptForLogDirectory();

Q_SIGNALS:
  /**
   * Emitted every time a log message is received.  This will likely be emitted several times
   * per log file; finishedReading will be emitted when we're done.
   */
  void logReceived(const rcl_interfaces::msg::Log::ConstSharedPtr msg);

  /**
   * Emitted after we're completely done reading the log file.
   */
  void finishedReading();
};
}  // namespace swri_console

#endif  // SWRI_CONSOLE__ROSOUT_LOG_LOADER_HPP_
