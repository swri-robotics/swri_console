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


#include "swri_console/bag_reader.h"

#include <QDebug>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QtGlobal>

#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>

namespace swri_console
{
void BagReader::readBagFile(const QString & filename)
{
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = filename.toStdString();
  auto reader = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
  try {
    reader->open(storage_options);
  } catch (const std::runtime_error & e) {
    qCritical() << "Bag " << filename << " failed to open with error: " << e.what();
    return;
  }

  while (reader->has_next()) {
    auto msg = reader->read_next();

    if (msg->topic_name != "/rosout") {
      continue;
    }

    // Deserialize the message
    rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
    auto log = std::make_shared<rcl_interfaces::msg::Log>();
    rclcpp::Serialization<rcl_interfaces::msg::Log> serialization_;
    serialization_.deserialize_message(&serialized_msg, log.get());

    emit logReceived(log);
  }

  qInfo() << "Finished reading " << filename;
  emit finishedReading();
}

void BagReader::promptForBagFile()
{
  QString filename = QFileDialog::getOpenFileName(
    nullptr,
    tr("Open Bag File"),
    QDir::homePath(),
    tr("Bag Files (*.mcap *.db3)"));

  if (filename != nullptr) {
    QString bagDir = QFileInfo(filename).dir().absolutePath();
    qInfo() << "Reading bag directory:" << bagDir;

    if (!QFileInfo::exists(bagDir + "/metadata.yaml")) {
      qWarning() << "Bag directory " << bagDir <<
        " does not contain metadata.yaml. Reading may fail.";
      readBagFile(filename);
      return;
    }

    readBagFile(bagDir);
  }
}
}  // namespace swri_console
