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
#include <QAbstractItemModel>
#include <QApplication>
#include <QListView>
#include <QModelIndex>
#include <QSettings>
#include <QString>
#include <QTemporaryDir>
#include <QVariant>

#include <cstddef>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>

#include "swri_console/console_window.h"
#include "swri_console/log_database.h"

namespace
{
using rcl_interfaces::msg::Log;

class ConsoleWindowTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(directory_.isValid());
    // Don't use or change the settings of the user who runs the tests.
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory_.path());
    window_ = std::make_unique<swri_console::ConsoleWindow>(&database_);
    nodes_ = window_->findChild<QListView *>("nodeList");
    messages_ = window_->findChild<QListView *>("messageList");
    ASSERT_NE(nullptr, nodes_);
    ASSERT_NE(nullptr, messages_);
  }

  void addMessage(const std::string & name, const std::string & text)
  {
    auto log = std::make_shared<Log>();
    log->name = name;
    log->msg = text;
    log->level = Log::INFO;
    log->stamp.sec = 1;
    database_.queueMessage(log);
    database_.processQueue();
  }

  /// Selects one of the nodes in the list, which are sorted by name.
  void selectNode(int row)
  {
    nodes_->setCurrentIndex(nodes_->model()->index(row, 0));
  }

  /// Returns the text of the messages that are shown, without their headers.
  std::vector<std::string> shownMessages()
  {
    // Messages that were received before a filter changed are added when Qt is idle.
    for (int i = 0; i < 10; i++) {
      QApplication::processEvents();
    }
    std::vector<std::string> shown;
    for (int i = 0; i < messages_->model()->rowCount(QModelIndex()); i++) {
      const QString text = messages_->model()->index(i, 0).data().toString();
      shown.push_back(text.section("] ", 1).toStdString());
    }
    return shown;
  }

  QTemporaryDir directory_;
  swri_console::LogDatabase database_;
  std::unique_ptr<swri_console::ConsoleWindow> window_;
  QListView * nodes_ = nullptr;
  QListView * messages_ = nullptr;
};
}  // namespace

TEST_F(ConsoleWindowTest, ShowsTheMessagesOfNodesWithUnusualNames)
{
  // Selecting the first two used to crash.
  const std::vector<std::string> names = {"", "/", "//", "robot.talker"};
  for (const std::string & name : names) {
    addMessage(name, "from '" + name + "'");
  }
  ASSERT_EQ(static_cast<int>(names.size()), nodes_->model()->rowCount(QModelIndex()));

  for (size_t i = 0; i < names.size(); i++) {
    SCOPED_TRACE(names[i]);
    selectNode(static_cast<int>(i));
    EXPECT_EQ((std::vector<std::string>{"from '" + names[i] + "'"}), shownMessages());
    EXPECT_EQ("SWRI Console (" + names[i] + ")", window_->windowTitle().toStdString());
  }

  nodes_->selectAll();
  EXPECT_EQ(names.size(), shownMessages().size());
}

TEST_F(ConsoleWindowTest, ShowsTheNamesOfTheSelectedNodesInItsTitle)
{
  addMessage("robot.camera", "a");
  addMessage("robot.camera.driver", "b");
  nodes_->selectAll();
  EXPECT_EQ(
    "SWRI Console (robot.camera, robot.camera.driver)", window_->windowTitle().toStdString());
  nodes_->clearSelection();
  EXPECT_EQ("SWRI Console ()", window_->windowTitle().toStdString());
  EXPECT_TRUE(shownMessages().empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  return RUN_ALL_TESTS();
}
