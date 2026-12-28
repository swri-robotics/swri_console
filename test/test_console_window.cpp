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
#include <QChar>
#include <QCheckBox>
#include <QClipboard>
#include <QColor>
#include <QColorDialog>
#include <QDateTime>
#include <QDialog>
#include <QFile>
#include <QFileDialog>
#include <QInputDialog>
#include <QIODevice>
#include <QItemSelectionModel>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QListView>
#include <QMessageBox>
#include <QModelIndex>
#include <QModelIndexList>
#include <QObject>
#include <QPushButton>
#include <QRect>
#include <QScrollBar>
#include <QSettings>
#include <QString>
#include <QStringList>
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
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>

#include "swri_console/console_window.hpp"
#include "swri_console/log_database.hpp"
#include "swri_console/settings_keys.hpp"
#include "swri_console/theme.hpp"

namespace
{
using rcl_interfaces::msg::Log;
using swri_console::ThemeMode;

class ConsoleWindowTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(directory_.isValid());
    // Don't use or change the settings of the user who runs the tests.
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory_.path());
    // The dialogs of Qt save settings in this format.
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, directory_.path());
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

  /// Returns the key that a color is saved with for the current theme.
  static QString colorKey(const QString & key)
  {
    return swri_console::SettingsKeys::forTheme(key, swri_console::Theme::isDark());
  }

  /// Clicks the button of a color, and accepts or cancels the dialog.
  void pickColor(const char * button, const QColor & color, bool accept)
  {
    bool is_done = false;
    QTimer::singleShot(
      50, [&]() {
        auto * dialog = qobject_cast<QColorDialog *>(QApplication::activeModalWidget());
        ASSERT_NE(nullptr, dialog);
        dialog->setCurrentColor(color);
        is_done = true;
        if (accept) {
          dialog->accept();
        } else {
          dialog->reject();
        }
      });
    find<QPushButton>(button)->click();
    EXPECT_TRUE(is_done);
  }

  /// Saves the logs with the default options, except for the name of the file.
  void saveLogs(const QString & filename)
  {
    bool is_done = false;
    QTimer::singleShot(
      50, [&]() {
        auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
        ASSERT_NE(nullptr, dialog);
        // Only text files are supported.
        EXPECT_EQ(QStringList("Text Files (*.txt)"), dialog->nameFilters());
        ASSERT_EQ(1, dialog->selectedFiles().size());
        EXPECT_TRUE(dialog->selectedFiles().first().endsWith(".txt"));
        auto * edit = dialog->findChild<QLineEdit *>(QString("fileNameEdit"));
        ASSERT_NE(nullptr, edit);
        edit->setText(filename);
        is_done = true;
        static_cast<QDialog *>(dialog)->accept();
      });
    find<QAction>("action_SaveLogs")->trigger();
    EXPECT_TRUE(is_done);
  }

  /// Returns the name of the color of a row, or an empty string if it doesn't have one.
  std::string rowColor(int row, Qt::ItemDataRole role)
  {
    const QVariant color = messages_->model()->index(row, 0).data(role);
    return color.isValid() ? color.value<QColor>().name().toStdString() : "";
  }

  /// Returns the text of each row in the list of nodes.
  std::vector<std::string> nodeRows()
  {
    std::vector<std::string> rows;
    for (int i = 0; i < nodes_->model()->rowCount(QModelIndex()); i++) {
      rows.push_back(nodes_->model()->index(i, 0).data().toString().toStdString());
    }
    return rows;
  }

  /// Returns if a filter's label is red, because the filter isn't valid.
  bool isMarkedInvalid(const char * label)
  {
    return find<QLabel>(label)->text().contains("<font color=");
  }

  /// Clicks a button of the search, and returns the text of the row that it finds.
  std::string clickSearchButton(const char * name)
  {
    find<QPushButton>(name)->click();
    return foundRow();
  }

  std::string foundRow()
  {
    // Nothing is selected if the search doesn't find anything.
    const QModelIndexList selected = messages_->selectionModel()->selectedIndexes();
    return selected.isEmpty() ? "" : selected.first().data().toString().toStdString();
  }

  /// Selects rows of the list of messages in the given order.
  void selectRows(const std::vector<int> & rows)
  {
    messages_->clearSelection();
    for (const int row : rows) {
      messages_->selectionModel()->select(
        messages_->model()->index(row, 0), QItemSelectionModel::Select);
    }
  }

  /// Shows only the text of the messages.
  void hideHeaders()
  {
    const QString format = "{message}";
    enterFormat(&format);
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

TEST_F(ConsoleWindowTest, SearchesInBothDirections)
{
  hideHeaders();
  for (const std::string text : {"Spam 1", "eggs", "spam 2", "ham", "SPAM 3"}) {
    addMessage("talker", text);
  }
  nodes_->selectAll();
  shownRows();
  find<QLineEdit>("searchText")->setText(" spam ");
  EXPECT_EQ("Spam 1", foundRow());
  EXPECT_EQ("spam 2", clickSearchButton("pushNext"));
  EXPECT_EQ("SPAM 3", clickSearchButton("pushNext"));
  EXPECT_EQ("Spam 1", clickSearchButton("pushNext"));
  EXPECT_EQ("SPAM 3", clickSearchButton("pushPrev"));
  EXPECT_EQ("spam 2", clickSearchButton("pushPrev"));
  find<QLineEdit>("searchText")->setText("nothing");
  EXPECT_EQ("", foundRow());
  find<QLineEdit>("searchText")->clear();
  EXPECT_EQ("", foundRow());
}

TEST_F(ConsoleWindowTest, FindsNewMessagesAfterASearchFails)
{
  hideHeaders();
  for (const char * button : {"pushPrev", "pushNext"}) {
    SCOPED_TRACE(button);
    window_->clearMessages();
    addMenu();
    shownRows();
    find<QLineEdit>("searchText")->setText("toast");
    EXPECT_EQ("", foundRow());
    addMessage("talker", "toast");
    addMessage("talker", "beans");
    EXPECT_EQ("toast", clickSearchButton(button));
    find<QLineEdit>("searchText")->clear();
  }
}

TEST_F(ConsoleWindowTest, FindsMessagesThatWereNotLoadedDuringTheLastSearch)
{
  hideHeaders();
  const int message_count = 2000;
  for (int i = 0; i < message_count; i++) {
    addMessage("talker", i == 100 ? "needle" : "hay");
  }
  // Older messages are added to the start of the list when Qt is idle.
  nodes_->selectAll();
  const auto * model = messages_->model();
  while (model->rowCount(QModelIndex()) == 0) {
    QApplication::processEvents();
  }
  ASSERT_LT(model->rowCount(QModelIndex()), message_count / 2);
  find<QLineEdit>("searchText")->setText("needle");
  EXPECT_EQ("", foundRow());

  for (int i = 0; i < message_count && model->rowCount(QModelIndex()) < message_count; i++) {
    QApplication::processEvents();
  }
  ASSERT_EQ(message_count, model->rowCount(QModelIndex()));
  EXPECT_EQ("needle", clickSearchButton("pushNext"));
}

TEST_F(ConsoleWindowTest, OnlyFindsTheLinesThatMatch)
{
  addMessage("talker", "first\nneedle 1\nthird\nneedle 2");
  addMessage("talker", "needle 3");
  nodes_->selectAll();
  // The second format has lines before and after the message, which aren't searched.
  for (const QString format : {"{message}", "needle\\n{message}\\nneedle"}) {
    SCOPED_TRACE(format.toStdString());
    find<QLineEdit>("searchText")->clear();
    enterFormat(&format);
    shownRows();
    find<QLineEdit>("searchText")->setText("needle");
    EXPECT_EQ("needle 1", foundRow());
    EXPECT_EQ("needle 2", clickSearchButton("pushNext"));
    EXPECT_EQ("needle 3", clickSearchButton("pushNext"));
    EXPECT_EQ("needle 1", clickSearchButton("pushNext"));
    EXPECT_EQ("needle 3", clickSearchButton("pushPrev"));
  }
}

TEST_F(ConsoleWindowTest, CopiesMessagesInTheOrderOfTheList)
{
  hideHeaders();
  addMenu();
  shownRows();
  selectRows({2, 0, 1});
  window_->copyLogs();
  EXPECT_EQ("spam\neggs\nham", QApplication::clipboard()->text().toStdString());
  selectRows({2, 0});
  window_->copyLogs();
  EXPECT_EQ("spam\nham", QApplication::clipboard()->text().toStdString());

  selectRows({2, 0});
  window_->copyExtendedLogs();
  const QString copied = QApplication::clipboard()->text();
  EXPECT_EQ(2, copied.count("Message: "));
  EXPECT_LT(copied.indexOf("spam"), copied.indexOf("ham", copied.indexOf("spam") + 4));
}

TEST_F(ConsoleWindowTest, CopiesTheDetailsOfEachMessageOnce)
{
  addMessage("talker", "one\ntwo\nthree");
  // This has the same text, but is another message.
  addMessage("talker", "one\ntwo\nthree");
  addMessage("talker", "four");
  nodes_->selectAll();
  ASSERT_EQ(7u, shownRows().size());
  messages_->selectAll();
  window_->copyExtendedLogs();
  QString copied = QApplication::clipboard()->text();
  EXPECT_EQ(3, copied.count("Message: "));
  EXPECT_EQ(2, copied.count("Message: one\ntwo\nthree"));
  EXPECT_EQ(1, copied.count("Message: four"));

  // Every line that is selected is still copied without the details.
  window_->copyLogs();
  EXPECT_EQ(6, QApplication::clipboard()->text().count('\n'));

  // The first and last line of the first message.
  selectRows({2, 0});
  window_->copyExtendedLogs();
  copied = QApplication::clipboard()->text();
  EXPECT_EQ(1, copied.count("Message: "));
}

TEST_F(ConsoleWindowTest, KeepsTheLastValidIncludeFilter)
{
  addMenu();
  find<QAction>("action_RegularExpressions")->setChecked(true);
  auto * include = find<QLineEdit>("includeText");
  include->setFocus();
  QTest::keyClicks(include, "am");
  EXPECT_EQ((Messages{"spam", "ham"}), shownMessages());
  EXPECT_FALSE(isMarkedInvalid("includeLabel"));

  // This used to hide every message until the last character.
  QTest::keyClicks(include, "$(");
  EXPECT_EQ((Messages{"spam", "ham"}), shownMessages());
  EXPECT_TRUE(isMarkedInvalid("includeLabel"));
  addMessage("talker", "clam");
  addMessage("talker", "toast");
  EXPECT_EQ((Messages{"spam", "ham", "clam"}), shownMessages());

  include->setText("^(h|c)");
  EXPECT_EQ((Messages{"ham", "clam"}), shownMessages());
  EXPECT_FALSE(isMarkedInvalid("includeLabel"));
  include->clear();
  EXPECT_EQ(5u, shownMessages().size());
}

TEST_F(ConsoleWindowTest, KeepsTheLastValidExcludeFilter)
{
  addMenu();
  find<QAction>("action_RegularExpressions")->setChecked(true);
  auto * exclude = find<QLineEdit>("excludeText");
  exclude->setFocus();
  // The preview works in the same way as the filter.
  QTest::keyClicks(exclude, "spam");
  EXPECT_EQ(Messages{"spam"}, highlightedMessages());
  QTest::keyClicks(exclude, "|(");
  EXPECT_TRUE(isMarkedInvalid("excludeLabel"));
  EXPECT_FALSE(highlightedMessages().empty());

  exclude->clear();
  QTest::keyClicks(exclude, "spam");
  QTest::keyClick(exclude, Qt::Key_Return);
  EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());
  QTest::keyClicks(exclude, "(");
  QTest::keyClick(exclude, Qt::Key_Return);
  EXPECT_EQ((Messages{"eggs", "ham"}), shownMessages());
  EXPECT_TRUE(isMarkedInvalid("excludeLabel"));
  exclude->setText("(eggs)");
  QTest::keyClick(exclude, Qt::Key_Return);
  EXPECT_EQ((Messages{"spam", "ham"}), shownMessages());
  EXPECT_FALSE(isMarkedInvalid("excludeLabel"));
}

TEST_F(ConsoleWindowTest, KeepsTheLastValidHighlightFilter)
{
  addMenu();
  find<QAction>("action_RegularExpressions")->setChecked(true);
  auto * highlight = find<QLineEdit>("highlightText");
  highlight->setText("eggs");
  EXPECT_EQ(Messages{"eggs"}, highlightedMessages());
  highlight->setText("eggs(");
  EXPECT_EQ(Messages{"eggs"}, highlightedMessages());
  EXPECT_TRUE(isMarkedInvalid("highlightLabel"));
  highlight->setText("(ham)");
  EXPECT_EQ((Messages{"ham"}), highlightedMessages());
  EXPECT_FALSE(isMarkedInvalid("highlightLabel"));
}

TEST_F(ConsoleWindowTest, ShowsEveryMessageIfTheSavedFilterIsInvalid)
{
  find<QAction>("action_RegularExpressions")->setChecked(true);
  find<QLineEdit>("includeText")->setText("a (b");
  openWindow();
  addMenu();
  EXPECT_EQ("a (b", find<QLineEdit>("includeText")->text().toStdString());
  EXPECT_TRUE(isMarkedInvalid("includeLabel"));
  EXPECT_EQ(3u, shownMessages().size());
}

TEST_F(ConsoleWindowTest, UsesTheDefaultColorsOfTheThemeWithoutSavingThem)
{
  // Earlier versions always saved their default colors with keys like this one.
  QSettings().setValue(QString("Colors/InfoColor"), QColor("#010203"));
  addMessage("talker", "text");
  find<QLineEdit>("highlightText")->setText("text");
  for (const bool dark : {false, true}) {
    SCOPED_TRACE(dark);
    swri_console::Theme::apply(dark ? ThemeMode::Dark : ThemeMode::Light);
    openWindow();
    nodes_->selectAll();
    shownRows();
    const swri_console::MessageColors colors = swri_console::Theme::messageColors(dark);
    EXPECT_EQ(colors.info.name().toStdString(), rowColor(0, Qt::ForegroundRole));
    EXPECT_EQ(colors.highlight.name().toStdString(), rowColor(0, Qt::BackgroundRole));
    for (const QString & key : QSettings().allKeys()) {
      EXPECT_FALSE(key.startsWith("Colors/Light/")) << key.toStdString();
      EXPECT_FALSE(key.startsWith("Colors/Dark/")) << key.toStdString();
    }
  }
}

TEST_F(ConsoleWindowTest, KeepsTheColorsOfEachThemeSeparate)
{
  addMenu();
  shownRows();
  swri_console::Theme::apply(ThemeMode::Light);
  window_->updateTheme();
  pickColor("infoColorWidget", QColor("#123456"), true);

  // The list isn't loaded again when the theme changes.
  selectRows({1});
  swri_console::Theme::apply(ThemeMode::Dark);
  window_->updateTheme();
  EXPECT_EQ(1, messages_->selectionModel()->selectedIndexes().size());
  EXPECT_EQ(
    swri_console::Theme::messageColors(true).info.name().toStdString(),
    rowColor(0, Qt::ForegroundRole));
  pickColor("infoColorWidget", QColor("#fedcba"), true);

  swri_console::Theme::apply(ThemeMode::Light);
  window_->updateTheme();
  EXPECT_EQ("#123456", rowColor(0, Qt::ForegroundRole));
  swri_console::Theme::apply(ThemeMode::Dark);
  openWindow();
  nodes_->selectAll();
  shownRows();
  EXPECT_EQ("#fedcba", rowColor(0, Qt::ForegroundRole));
}

TEST_F(ConsoleWindowTest, ColorsTheExcludePreviewAndInvalidFiltersForTheTheme)
{
  addMenu();
  auto * exclude = find<QLineEdit>("excludeText");
  exclude->setFocus();
  QTest::keyClicks(exclude, "spam");
  find<QAction>("action_RegularExpressions")->setChecked(true);
  find<QLineEdit>("highlightText")->setText("(");
  shownRows();
  for (const bool dark : {false, true}) {
    SCOPED_TRACE(dark);
    swri_console::Theme::apply(dark ? ThemeMode::Dark : ThemeMode::Light);
    window_->updateTheme();
    const swri_console::MessageColors colors = swri_console::Theme::messageColors(dark);
    EXPECT_EQ(colors.exclude_preview.name().toStdString(), rowColor(0, Qt::BackgroundRole));
    EXPECT_TRUE(find<QLabel>("highlightLabel")->text().contains(colors.error.name()));
  }
}

TEST_F(ConsoleWindowTest, OnlySavesTheColorsThatThePickerAccepts)
{
  addMessage("talker", "text");
  nodes_->selectAll();
  shownRows();
  const std::string original = rowColor(0, Qt::ForegroundRole);
  pickColor("infoColorWidget", QColor("#123456"), false);
  EXPECT_EQ(original, rowColor(0, Qt::ForegroundRole));
  EXPECT_FALSE(QSettings().contains(colorKey(swri_console::SettingsKeys::INFO_COLOR)));

  pickColor("infoColorWidget", QColor("#123456"), true);
  pickColor("highlightColorWidget", QColor("#abcdef"), true);
  EXPECT_FALSE(QSettings().contains(colorKey(swri_console::SettingsKeys::DEBUG_COLOR)));
  find<QLineEdit>("highlightText")->setText("text");
  openWindow();
  nodes_->selectAll();
  shownRows();
  EXPECT_EQ("#123456", rowColor(0, Qt::ForegroundRole));
  EXPECT_EQ("#abcdef", rowColor(0, Qt::BackgroundRole));
}

TEST_F(ConsoleWindowTest, KeepsTheSelectionWhenAColorChanges)
{
  addMenu();
  shownRows();
  selectRows({1});
  const std::vector<const char *> buttons = {
    "debugColorWidget", "infoColorWidget", "warnColorWidget", "errorColorWidget",
    "fatalColorWidget", "highlightColorWidget"};
  for (const char * button : buttons) {
    SCOPED_TRACE(button);
    pickColor(button, QColor("#123456"), true);
    // The list isn't loaded again either.
    ASSERT_EQ(3, messages_->model()->rowCount(QModelIndex()));
    const QModelIndexList selected = messages_->selectionModel()->selectedIndexes();
    ASSERT_EQ(1, selected.size());
    EXPECT_EQ(1, selected.first().row());
  }
  EXPECT_EQ("#123456", rowColor(1, Qt::ForegroundRole));
}

TEST_F(ConsoleWindowTest, KeepsTheNodeColorsOfOtherWindows)
{
  const std::vector<std::string> names = {"a", "b", "c"};
  for (const std::string & name : names) {
    addMessage(name, "text");
  }
  const auto expect_colors = [&](const std::vector<std::string> & expected) {
      openWindow();
      nodes_->selectAll();
      ASSERT_EQ(3u, shownRows().size());
      for (int i = 0; i < 3; i++) {
        EXPECT_EQ(expected[i], rowColor(i, Qt::BackgroundRole)) << names[i];
      }
    };

  // Neither window has the color that the other one sets.
  auto other = std::make_unique<swri_console::ConsoleWindow>(&database_);
  window_->setNodeColor("a", QColor("#ff0000"));
  other->setNodeColor("b", QColor("#00ff00"));
  window_->setNodeColor("c", QColor("#0000ff"));
  expect_colors({"#ff0000", "#00ff00", "#0000ff"});

  window_->clearNodeColor("b");
  expect_colors({"#ff0000", "", "#0000ff"});
  // This window doesn't know about this color.
  other->clearNodeColor("c");
  expect_colors({"#ff0000", "", ""});
}

TEST_F(ConsoleWindowTest, KeepsTheNodesInOrderAfterMessagesAreCleared)
{
  for (const std::string name : {"c", "b", "d"}) {
    addMessage(name, "old");
  }
  selectNode(1);
  window_->clearMessages();
  for (const std::string name : {"z", "m", "c", "a"}) {
    addMessage(name, "new");
  }
  EXPECT_EQ((Messages{"a (1)", "b (0)", "c (1)", "d (0)", "m (1)", "z (1)"}), nodeRows());
  // The same node is still selected.
  EXPECT_EQ("SWRI Console (c)", window_->windowTitle().toStdString());
  ASSERT_EQ(1, nodes_->selectionModel()->selectedIndexes().size());
  EXPECT_EQ(2, nodes_->selectionModel()->selectedIndexes().first().row());

  window_->clearAll();
  addMessage("n", "new");
  EXPECT_EQ(Messages{"n (1)"}, nodeRows());
}

TEST_F(ConsoleWindowTest, SavesLogsAsTextByDefault)
{
  hideHeaders();
  addMenu();
  shownRows();
  const QString filename = directory_.filePath("logs.txt");
  saveLogs(filename);
  QFile file(filename);
  ASSERT_TRUE(file.open(QIODevice::ReadOnly));
  EXPECT_EQ("spam\neggs\nham\n", file.readAll().toStdString());
}

TEST_F(ConsoleWindowTest, ShowsAnErrorIfLogsCannotBeSaved)
{
  const QString filename = directory_.filePath("missing/logs.txt");
  QString message;
  // The message is shown after the file dialog is closed.
  QTimer timer;
  QObject::connect(
    &timer, &QTimer::timeout, [&]() {
      if (auto * box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
        message = box->text();
        box->accept();
      }
    });
  timer.start(20);
  saveLogs(filename);
  EXPECT_TRUE(message.contains(filename)) << message.toStdString();
}

TEST_F(ConsoleWindowTest, HasAShortcutWithOneKeyForEachAction)
{
  std::set<QString> shortcuts;
  for (const QAction * action : window_->findChildren<QAction *>()) {
    if (!action->shortcut().isEmpty()) {
      const QString shortcut = action->shortcut().toString();
      EXPECT_EQ(1, action->shortcut().count()) << shortcut.toStdString();
      EXPECT_TRUE(shortcuts.insert(shortcut).second) << shortcut.toStdString();
    }
  }
  EXPECT_EQ(1u, shortcuts.count("Ctrl+D"));
}

TEST_F(ConsoleWindowTest, AlignsTheRowsOfTheFilters)
{
  const auto * previous = find<QPushButton>("pushPrev");
  const auto * color = find<QPushButton>("highlightColorWidget");
  EXPECT_EQ(previous->geometry().left(), color->geometry().left());
  EXPECT_EQ(previous->geometry().right(), color->geometry().right());
  for (const char * name : {"includeText", "excludeText"}) {
    EXPECT_EQ(previous->geometry().right(), find<QLineEdit>(name)->geometry().right()) << name;
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  return RUN_ALL_TESTS();
}
