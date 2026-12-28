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
#include <QAction>
#include <QApplication>
#include <QByteArray>
#include <QCheckBox>
#include <QDateTime>
#include <QInputDialog>
#include <QLineEdit>
#include <QListView>
#include <QModelIndex>
#include <QObject>
#include <QScrollBar>
#include <QSettings>
#include <QString>
#include <Qt>
#include <QTemporaryDir>
#include <QTest>
#include <QtGlobal>
#include <QTimer>
#include <QVariant>
#include <QWidget>

#include <cstddef>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>

#include "swri_console/console_window.h"
#include "swri_console/log_database.h"
#include "swri_console/settings_keys.h"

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
    qunsetenv("RCUTILS_CONSOLE_OUTPUT_FORMAT");
    openWindow();
  }

  /// Opens a new window, which loads the settings, in place of the last one.
  void openWindow()
  {
    window_.reset();
    window_ = std::make_unique<swri_console::ConsoleWindow>(&database_);
    nodes_ = find<QListView>("nodeList");
    messages_ = find<QListView>("messageList");
    window_->show();
    // Fields only get the focus in the active window.
    window_->activateWindow();
    QTest::qWait(50);
  }

  template<class T>
  T * find(const char * name)
  {
    T * object = window_->findChild<T *>(name);
    EXPECT_NE(nullptr, object) << name;
    return object;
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

  /// Returns the rows that are shown in the list of messages.
  std::vector<std::string> shownRows()
  {
    // Messages that were received before a filter changed are added when Qt is idle.
    for (int i = 0; i < 10; i++) {
      QApplication::processEvents();
    }
    std::vector<std::string> shown;
    for (int i = 0; i < messages_->model()->rowCount(QModelIndex()); i++) {
      shown.push_back(messages_->model()->index(i, 0).data().toString().toStdString());
    }
    return shown;
  }

  /// Returns the text of the messages that are shown, without their headers.
  std::vector<std::string> shownMessages()
  {
    std::vector<std::string> shown = shownRows();
    for (std::string & row : shown) {
      row = QString::fromStdString(row).section("] ", 1).toStdString();
    }
    return shown;
  }

  /// Returns the messages that are highlighted because they match an unfinished filter.
  std::vector<std::string> highlightedMessages()
  {
    const std::vector<std::string> shown = shownMessages();
    std::vector<std::string> highlighted;
    for (size_t i = 0; i < shown.size(); i++) {
      if (messages_->model()->index(static_cast<int>(i), 0).data(Qt::BackgroundRole).isValid()) {
        highlighted.push_back(shown[i]);
      }
    }
    return highlighted;
  }

  /// Adds the messages "spam", "eggs" and "ham", and selects their node.
  void addMenu()
  {
    for (const std::string text : {"spam", "eggs", "ham"}) {
      addMessage("talker", text);
    }
    nodes_->selectAll();
  }

  /// Adds more messages than fit in the window from two nodes, and selects both.
  void fillWindow()
  {
    for (int i = 0; i < 150; i++) {
      addMessage(i % 3 == 0 ? "listener" : "talker", "message " + std::to_string(i));
    }
    nodes_->selectAll();
    shownRows();
    ASSERT_GT(messages_->verticalScrollBar()->maximum(), 10);
  }

  /// Changes everything that changes which messages are shown, and calls a function each time.
  void changeFilters(const std::function<void()> & check)
  {
    const std::vector<std::pair<const char *, std::function<void()>>> changes = {
      {"include", [this]() {find<QLineEdit>("includeText")->setText("message");}},
      {"exclude", [this]() {find<QLineEdit>("excludeText")->setText("9");}},
      {"regular expressions", [this]() {
          find<QAction>("action_RegularExpressions")->toggle();
        }},
      {"severity", [this]() {find<QCheckBox>("checkDebug")->toggle();}},
      {"one node", [this]() {selectNode(1);}},
      {"both nodes", [this]() {nodes_->selectAll();}},
      {"no messages", [this]() {find<QLineEdit>("includeText")->setText("nothing");}},
      {"all messages", [this]() {find<QLineEdit>("includeText")->clear();}},
    };
    for (const auto & change : changes) {
      SCOPED_TRACE(change.first);
      change.second();
      shownRows();
      check();
    }
  }

  bool isFollowing()
  {
    const bool is_checked = find<QCheckBox>("checkFollowNewest")->isChecked();
    // The setting is also saved each time.
    const QSettings settings;
    EXPECT_EQ(
      is_checked, settings.value(swri_console::SettingsKeys::FOLLOW_NEWEST, true).toBool());
    return is_checked;
  }

  bool isAtEnd()
  {
    const QScrollBar * scroll_bar = messages_->verticalScrollBar();
    return scroll_bar->value() == scroll_bar->maximum();
  }

  /// Answers the dialog for the format of the messages.
  void enterFormat(const QString * format)
  {
    QTimer::singleShot(
      50, [format]() {
        auto * dialog = qobject_cast<QInputDialog *>(QApplication::activeModalWidget());
        ASSERT_NE(nullptr, dialog);
        if (format != nullptr) {
          dialog->setTextValue(*format);
        }
        dialog->accept();
      });
    window_->selectMessageFormat();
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

using Messages = std::vector<std::string>;

TEST_F(ConsoleWindowTest, RestoresTheFilters)
{
  addMenu();
  for (const bool use_regexps : {false, true}) {
    SCOPED_TRACE(use_regexps);
    find<QAction>("action_RegularExpressions")->setChecked(use_regexps);
    find<QLineEdit>("includeText")->setText("am");
    find<QLineEdit>("excludeText")->setText("spam");
    find<QLineEdit>("highlightText")->setText("ham");

    openWindow();
    EXPECT_EQ("am", find<QLineEdit>("includeText")->text());
    EXPECT_EQ("spam", find<QLineEdit>("excludeText")->text());
    EXPECT_EQ("ham", find<QLineEdit>("highlightText")->text());
    addMessage("talker", "more ham");
    nodes_->selectAll();
    EXPECT_EQ("ham", shownMessages().at(0));

    // Clearing the filter has to be saved too.
    find<QLineEdit>("excludeText")->clear();
    openWindow();
    EXPECT_EQ("", find<QLineEdit>("excludeText")->text());
  }
}

TEST_F(ConsoleWindowTest, SavesAFilterThatIsBeingTyped)
{
  auto * exclude = find<QLineEdit>("excludeText");
  exclude->setFocus();
  QTest::keyClicks(exclude, "spam");
  openWindow();
  EXPECT_EQ("spam", find<QLineEdit>("excludeText")->text());
}

TEST_F(ConsoleWindowTest, ExcludesMessagesAfterEnterIsPressed)
{
  addMenu();
  for (const bool use_regexps : {false, true}) {
    SCOPED_TRACE(use_regexps);
    find<QAction>("action_RegularExpressions")->setChecked(use_regexps);
    auto * exclude = find<QLineEdit>("excludeText");
    exclude->clear();
    exclude->setFocus();
    ASSERT_TRUE(exclude->hasFocus());

    QTest::keyClicks(exclude, "spam");
    EXPECT_EQ((Messages{"spam", "eggs", "ham"}), shownMessages());
    EXPECT_EQ(Messages{"spam"}, highlightedMessages());
    QTest::keyClick(exclude, Qt::Key_Return);
    EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());

    // Moving the cursor isn't a change, so this doesn't show them again.
    QTest::keyClick(exclude, Qt::Key_Left);
    EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());

    // With Qt 6, this used to show them again, and never hid them.
    find<QLineEdit>("includeText")->setFocus();
    EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());
  }
}

TEST_F(ConsoleWindowTest, ExcludesMessagesAfterLeavingTheField)
{
  addMenu();
  auto * exclude = find<QLineEdit>("excludeText");
  exclude->setFocus();
  QTest::keyClicks(exclude, "spam");
  EXPECT_EQ((Messages{"spam", "eggs", "ham"}), shownMessages());
  find<QLineEdit>("includeText")->setFocus();
  EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());
  EXPECT_TRUE(highlightedMessages().empty());
}

TEST_F(ConsoleWindowTest, OnlyPreviewsTheTermThatIsBeingTyped)
{
  addMenu();
  auto * exclude = find<QLineEdit>("excludeText");
  exclude->setFocus();
  QTest::keyClicks(exclude, "spam");
  QTest::keyClick(exclude, Qt::Key_Return);
  QTest::keyClicks(exclude, ";eg");
  EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());
  EXPECT_EQ(Messages{"eggs"}, highlightedMessages());
  QTest::keyClick(exclude, Qt::Key_Return);
  EXPECT_EQ(Messages{"ham"}, shownMessages());
}

TEST_F(ConsoleWindowTest, RestoresTheOptions)
{
  const std::vector<const char *> names = {
    "action_ShowTimestamps", "action_AbsoluteTimestamps", "action_Use_human_readable_time",
    "action_ShowLoggerName", "action_ShowFunctionName", "action_RegularExpressions",
    "action_ColorizeLogs"};
  for (int repeat = 0; repeat < 2; repeat++) {
    std::vector<bool> expected;
    for (const char * name : names) {
      auto * action = find<QAction>(name);
      action->setChecked(!action->isChecked());
      expected.push_back(action->isChecked());
    }
    openWindow();
    for (size_t i = 0; i < names.size(); i++) {
      EXPECT_EQ(expected[i], find<QAction>(names[i])->isChecked()) << names[i];
    }
  }
}

TEST_F(ConsoleWindowTest, AppliesTheRestoredOptions)
{
  find<QAction>("action_ShowTimestamps")->setChecked(false);
  find<QAction>("action_ShowLoggerName")->setChecked(false);
  find<QAction>("action_ShowFunctionName")->setChecked(false);
  openWindow();
  addMessage("talker", "text");
  nodes_->selectAll();
  EXPECT_EQ(Messages{"I [] text"}, shownRows());
}

TEST_F(ConsoleWindowTest, DoesNotSaveTheFormatOfTheEnvironment)
{
  const QString format = "MINE {message}";
  enterFormat(&format);
  addMessage("talker", "text");

  qputenv("RCUTILS_CONSOLE_OUTPUT_FORMAT", "ENV {message}");
  openWindow();
  addMessage("talker", "text");
  nodes_->selectAll();
  EXPECT_EQ("ENV text", shownRows().at(0));
  // Accepting the dialog without a change shouldn't save it either.
  enterFormat(nullptr);

  qunsetenv("RCUTILS_CONSOLE_OUTPUT_FORMAT");
  openWindow();
  addMessage("talker", "text");
  nodes_->selectAll();
  EXPECT_EQ("MINE text", shownRows().at(0));
}

TEST_F(ConsoleWindowTest, SupportsTheFormatsOfRos)
{
  // The time of the messages is one second.
  const std::string date_time =
    QDateTime::fromMSecsSinceEpoch(1000).toString("yyyy-MM-dd hh:mm:ss.zzz").toStdString();
  const std::vector<std::pair<QString, Messages>> formats = {
    {"[{severity}] [{name}]: {message}", {"[INFO] [talker]: text"}},
    {"{time_as_nanoseconds} {message}", {"1000000000 text"}},
    {"{date_time_with_ms} {message}", {date_time + " text"}},
    {"{name}\\t{message}\\nend", {"talker\ttext", "end"}},
    {"\\x1b[1;32m{message}\\x1b[0m\\a\\b\\r", {"text"}},
    {"\x1b[32m{message}\x1b[0m", {"text"}},
  };
  addMessage("talker", "text");
  nodes_->selectAll();
  for (const auto & format : formats) {
    SCOPED_TRACE(format.first.toStdString());
    enterFormat(&format.first);
    EXPECT_EQ(format.second, shownRows());
  }
}

TEST_F(ConsoleWindowTest, FollowsTheNewestMessagesIfTheUserScrollsToTheEnd)
{
  fillWindow();
  find<QCheckBox>("checkFollowNewest")->setChecked(true);
  QScrollBar * scroll_bar = messages_->verticalScrollBar();

  scroll_bar->setValue(scroll_bar->maximum() / 2);
  EXPECT_FALSE(isFollowing());
  scroll_bar->setValue(scroll_bar->maximum());
  EXPECT_TRUE(isFollowing());

  QTest::keyClick(messages_, Qt::Key_Home);
  EXPECT_FALSE(isFollowing());
  addMessage("talker", "new");
  EXPECT_FALSE(isAtEnd());
  QTest::keyClick(messages_, Qt::Key_End);
  EXPECT_TRUE(isFollowing());
  addMessage("talker", "newer");
  EXPECT_TRUE(isAtEnd());
}

TEST_F(ConsoleWindowTest, DoesNotStartFollowingWhenAFilterChanges)
{
  fillWindow();
  QScrollBar * scroll_bar = messages_->verticalScrollBar();
  scroll_bar->setValue(scroll_bar->maximum() / 2);
  ASSERT_FALSE(isFollowing());
  changeFilters(
    [&]() {
      EXPECT_FALSE(isFollowing());
      // The list only moves when it's emptied if it isn't at the start.
      scroll_bar->setValue(scroll_bar->maximum() / 2);
    });

  window_->clearMessages();
  shownRows();
  EXPECT_FALSE(isFollowing());
  openWindow();
  EXPECT_FALSE(isFollowing());
}

TEST_F(ConsoleWindowTest, DoesNotStartFollowingWhenTheWindowIsResized)
{
  fillWindow();
  QScrollBar * scroll_bar = messages_->verticalScrollBar();
  scroll_bar->setValue(scroll_bar->maximum() - 1);
  ASSERT_FALSE(isFollowing());
  const int maximum = scroll_bar->maximum();
  window_->resize(window_->width(), window_->height() + 200);
  QTest::qWait(50);
  ASSERT_LT(scroll_bar->maximum(), maximum);
  EXPECT_FALSE(isFollowing());

  // The next change is from the user again.
  scroll_bar->setValue(0);
  scroll_bar->setValue(scroll_bar->maximum());
  EXPECT_TRUE(isFollowing());
}

TEST_F(ConsoleWindowTest, KeepsFollowingTheNewestMessagesAfterAFilterChanges)
{
  fillWindow();
  find<QCheckBox>("checkFollowNewest")->setChecked(true);
  changeFilters(
    [this]() {
      EXPECT_TRUE(isFollowing());
      EXPECT_TRUE(isAtEnd());
    });
}

TEST_F(ConsoleWindowTest, ListsTheNodesOfEarlierMessages)
{
  addMessage("talker", "text");
  addMessage("listener", "more text");
  // No other message arrives after the window is opened.
  openWindow();
  ASSERT_EQ(2, nodes_->model()->rowCount(QModelIndex()));
  EXPECT_EQ("listener (1)", nodes_->model()->index(0, 0).data().toString().toStdString());
  EXPECT_EQ("talker (1)", nodes_->model()->index(1, 0).data().toString().toStdString());
  selectNode(1);
  EXPECT_EQ(Messages{"text"}, shownMessages());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  return RUN_ALL_TESTS();
}
