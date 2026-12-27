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
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QLineEdit>
#include <QList>
#include <QMessageBox>
#include <QMetaObject>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>

#include <initializer_list>

#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <rosbag2_transport/record_options.hpp>

#include "swri_console/bag_reader.h"

namespace
{
using rcl_interfaces::msg::Log;

const char kLogType[] = "rcl_interfaces/msg/Log";

struct BagFormat
{
  std::string storage;
  std::string compression_mode;
};

class BagReaderTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(directory_.isValid());
    QObject::connect(
      &reader_, &swri_console::BagReader::logReceived,
      [this](const Log::ConstSharedPtr log) {received_.push_back(log->msg);});
    QObject::connect(
      &reader_, &swri_console::BagReader::finishedReading, [this]() {finished_count_++;});
  }

  /// Writes a bag with the messages "a", "b" and "c", and returns its directory.  With
  /// @p damaged, the data of "b" is incomplete.
  QString writeBag(
    const BagFormat & format, bool damaged = false, const std::string & topic = "/rosout")
  {
    const QString path = directory_.filePath("bag");
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = path.toStdString();
    storage_options.storage_id = format.storage;
    rosbag2_transport::RecordOptions record_options;
    record_options.rmw_serialization_format = "cdr";
    if (!format.compression_mode.empty()) {
      record_options.compression_mode = format.compression_mode;
      record_options.compression_format = "zstd";
    }
    auto writer = rosbag2_transport::ReaderWriterFactory::make_writer(record_options);
    writer->open(storage_options, {"cdr", "cdr"});

    int64_t time = 1;
    for (const std::string text : {"a", "b", "c"}) {
      Log log;
      log.name = "talker";
      log.msg = text;
      auto message = std::make_shared<rclcpp::SerializedMessage>();
      rclcpp::Serialization<Log>().serialize_message(&log, message.get());
      if (damaged && text == "b") {
        message->get_rcl_serialized_message().buffer_length = 10;
      }
      writer->write(message, topic, kLogType, rclcpp::Time(time++));
    }
    writer.reset();
    return path;
  }

  /// Returns the file with the messages, not metadata.yaml.
  QString findDataFile(const QString & bag)
  {
    const QStringList files = QDir(bag).entryList({"*.mcap", "*.db3", "*.zstd"}, QDir::Files);
    EXPECT_EQ(1, files.size());
    return files.isEmpty() ? QString() : QDir(bag).filePath(files[0]);
  }

  void writeFile(const QString & name, const std::string & contents)
  {
    QFile file(name);
    EXPECT_TRUE(file.open(QFile::WriteOnly));
    file.write(contents.data(), contents.size());
  }

  /// Picks a file in the dialog that opens next.
  void pickFile(const QString & name)
  {
    QTimer::singleShot(
      100, [this, name]() {
        auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
        ASSERT_NE(nullptr, dialog);
        // The dialog only lists the files that match one of these.
        for (const QString & filter : dialog->nameFilters()) {
          const QString patterns = filter.section('(', 1).section(')', 0, 0);
          is_listed_ |= QDir::match(patterns.split(' '), QFileInfo(name).fileName());
        }
        dialog->findChild<QLineEdit *>("fileNameEdit")->setText(name);
        QMetaObject::invokeMethod(dialog, "accept");
      });
  }

  /// Closes the message box that opens next, and saves its text.
  void closeMessageBox()
  {
    auto * timer = new QTimer(&reader_);
    QObject::connect(
      timer, &QTimer::timeout, [this, timer]() {
        if (auto * box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
          message_box_text_ = box->text();
          timer->stop();
          box->accept();
        }
      });
    timer->start(50);
  }

  QTemporaryDir directory_;
  swri_console::BagReader reader_;
  std::vector<std::string> received_;
  int finished_count_ = 0;
  bool is_listed_ = false;
  QString message_box_text_;
};

class BagFormats : public BagReaderTest, public testing::WithParamInterface<BagFormat>
{
};

const std::vector<std::string> kAll = {"a", "b", "c"};
}  // namespace

TEST_P(BagFormats, CanBeRead)
{
  EXPECT_EQ("", reader_.readBagFile(writeBag(GetParam())).toStdString());
  EXPECT_EQ(kAll, received_);
  EXPECT_EQ(1, finished_count_);
}

TEST_P(BagFormats, CanBePicked)
{
  pickFile(findDataFile(writeBag(GetParam())));
  reader_.promptForBagFile();
  EXPECT_TRUE(is_listed_);
  EXPECT_EQ(kAll, received_);
}

INSTANTIATE_TEST_SUITE_P(
  Formats, BagFormats,
  testing::Values(
    BagFormat{"mcap", ""}, BagFormat{"sqlite3", ""},
    BagFormat{"mcap", "file"}, BagFormat{"sqlite3", "file"},
    BagFormat{"sqlite3", "message"}),
  [](const auto & info) {return info.param.storage + info.param.compression_mode;});

TEST_F(BagReaderTest, ReadsFilesWithoutMetadata)
{
  for (const std::string storage : {"mcap", "sqlite3"}) {
    SCOPED_TRACE(storage);
    received_.clear();
    const QString bag = writeBag({storage, ""});
    EXPECT_EQ("", reader_.readBagFile(findDataFile(bag)).toStdString());
    EXPECT_EQ(kAll, received_);
    EXPECT_TRUE(QDir(bag).removeRecursively());
  }
}

TEST_F(BagReaderTest, SkipsDamagedMessages)
{
  const QString error = reader_.readBagFile(writeBag({"mcap", ""}, true));
  EXPECT_TRUE(error.contains("damaged: 1")) << error.toStdString();
  EXPECT_EQ((std::vector<std::string>{"a", "c"}), received_);
  EXPECT_EQ(1, finished_count_);
}

TEST_F(BagReaderTest, ReportsInvalidMetadata)
{
  const QString bag = writeBag({"mcap", ""});
  writeFile(bag + "/metadata.yaml", "x: [");
  EXPECT_FALSE(reader_.readBagFile(bag).isEmpty());
  EXPECT_TRUE(received_.empty());
  EXPECT_EQ(1, finished_count_);
}

TEST_F(BagReaderTest, ReportsFilesThatAreNotBags)
{
  for (const QString name : {"junk.mcap", "junk.db3", "junk.mcap.zstd"}) {
    SCOPED_TRACE(name.toStdString());
    writeFile(directory_.filePath(name), std::string(5000, 'x'));
    EXPECT_FALSE(reader_.readBagFile(directory_.filePath(name)).isEmpty());
  }
  EXPECT_FALSE(reader_.readBagFile(directory_.filePath("missing.mcap")).isEmpty());
  EXPECT_TRUE(received_.empty());
}

TEST_F(BagReaderTest, ReportsIncompleteFiles)
{
  for (const std::string storage : {"mcap", "sqlite3"}) {
    SCOPED_TRACE(storage);
    const QString bag = writeBag({storage, ""});
    const QString file = findDataFile(bag);
    EXPECT_TRUE(QFile::resize(file, QFileInfo(file).size() / 3));
    EXPECT_FALSE(reader_.readBagFile(bag).isEmpty());
    EXPECT_FALSE(reader_.readBagFile(file).isEmpty());
    EXPECT_TRUE(QDir(bag).removeRecursively());
  }
}

TEST_F(BagReaderTest, ReportsBagsWithoutLogs)
{
  const QString error = reader_.readBagFile(writeBag({"mcap", ""}, false, "/other"));
  EXPECT_TRUE(error.contains("no messages")) << error.toStdString();
  EXPECT_TRUE(received_.empty());
}

TEST_F(BagReaderTest, ShowsProblemsInAMessageBox)
{
  const QString bag = writeBag({"mcap", ""}, true);
  pickFile(findDataFile(bag));
  closeMessageBox();
  reader_.promptForBagFile();
  EXPECT_TRUE(message_box_text_.contains("damaged: 1")) << message_box_text_.toStdString();
  EXPECT_TRUE(message_box_text_.contains(bag));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  return RUN_ALL_TESTS();
}
