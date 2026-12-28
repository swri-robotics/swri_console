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


#include "swri_console/bag_reader.hpp"

#include <QDebug>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QtGlobal>

#include <exception>

#include <cstddef>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>

namespace swri_console
{
QString BagReader::readBagFile(const QString & filename)
{
  size_t message_count = 0;
  size_t damaged_count = 0;
  QString error;
  // Every one of these functions throws an exception if there's something wrong with the bag.
  try {
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = filename.toStdString();
    auto reader = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
    reader->open(storage_options);

    const rclcpp::Serialization<rcl_interfaces::msg::Log> serialization;
    while (reader->has_next()) {
      auto msg = reader->read_next();

      if (msg->topic_name != "/rosout") {
        continue;
      }

      auto log = std::make_shared<rcl_interfaces::msg::Log>();
      try {
        rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
        serialization.deserialize_message(&serialized_msg, log.get());
      } catch (const std::exception & e) {
        // The messages after it can still be good.
        qWarning() << "Skipped a damaged message in" << filename << ":" << e.what();
        damaged_count++;
        continue;
      }

      message_count++;
      emit logReceived(log);
    }
  } catch (const std::exception & e) {
    error = message_count == 0 ?
      tr("The bag could not be read: %1").arg(e.what()) :
      tr("The bag could not be read completely: %1").arg(e.what());
  }

  // This also shows the messages that were read before an error.
  emit finishedReading();

  if (error.isEmpty() && damaged_count > 0) {
    error = tr("Some messages were skipped, because they are damaged: %1").arg(damaged_count);
  } else if (error.isEmpty() && message_count == 0) {
    error = tr(
      "The bag has no messages on /rosout. If it should have some, it could be incomplete.");
  }
  if (error.isEmpty()) {
    qInfo() << "Finished reading " << filename;
  } else {
    qWarning() << "Problem reading" << filename << ":" << error;
  }
  return error;
}

void BagReader::promptForBagFile()
{
  // rosbag2 adds .zstd to the names of compressed files.
  QString filename = QFileDialog::getOpenFileName(
    nullptr,
    tr("Open Bag File"),
    QDir::homePath(),
    tr("Bag Files (*.mcap *.db3 *.mcap.zstd *.db3.zstd)"));

  if (filename.isEmpty()) {
    return;
  }

  QString path = QFileInfo(filename).dir().absolutePath();
  if (QFileInfo::exists(path + "/metadata.yaml")) {
    qInfo() << "Reading bag directory:" << path;
  } else {
    qWarning() << "Bag directory " << path <<
      " does not contain metadata.yaml. Reading may fail.";
    path = filename;
  }

  const QString error = readBagFile(path);
  if (!error.isEmpty()) {
    QMessageBox::warning(nullptr, tr("Open Bag File"), path + "\n\n" + error);
  }
}
}  // namespace swri_console
