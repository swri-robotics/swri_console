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
#include <QAction>
#include <QApplication>
#include <QColor>
#include <QElapsedTimer>
#include <QFont>
#include <QFontDatabase>
#include <QFontDialog>
#include <QFontInfo>
#include <QListView>
#include <QObject>
#include <QPointer>
#include <QPushButton>
#include <QSettings>
#include <QStatusBar>
#include <QString>
#include <QTemporaryDir>
#include <QTest>
#include <QTimer>
#include <QVariant>
#include <QWidget>

#include <algorithm>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "swri_console/console_master.hpp"
#include "swri_console/console_window.hpp"
#include "swri_console/settings_keys.hpp"
#include "swri_console/theme.hpp"

namespace
{
using swri_console::ConsoleWindow;
using swri_console::Theme;
using swri_console::ThemeMode;

/// Handles events until a condition is true.  Returns false if it takes too long.
bool waitFor(const std::function<bool()> & condition)
{
  QElapsedTimer timer;
  timer.start();
  while (!condition()) {
    if (timer.elapsed() > 15000) {
      return false;
    }
    // This also deletes closed windows, unlike processEvents().
    QTest::qWait(10);
  }
  return true;
}

class ConsoleMasterTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(directory_.isValid());
    // Don't use or change the settings of the user who runs the tests.
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory_.path());
    int argc = 1;
    char name[] = "test_console_master";
    char * argv[] = {name, nullptr};
    master_ = std::make_unique<swri_console::ConsoleMaster>(argc, argv);
  }

  static std::vector<ConsoleWindow *> windows()
  {
    std::vector<ConsoleWindow *> windows;
    for (QWidget * widget : QApplication::topLevelWidgets()) {
      if (auto * window = qobject_cast<ConsoleWindow *>(widget)) {
        windows.push_back(window);
      }
    }
    return windows;
  }

  /// Opens a window, and returns it.
  ConsoleWindow * openWindow()
  {
    const std::vector<ConsoleWindow *> before = windows();
    master_->createNewWindow();
    for (ConsoleWindow * window : windows()) {
      if (std::find(before.begin(), before.end(), window) == before.end()) {
        return window;
      }
    }
    return nullptr;
  }

  static std::string status(const ConsoleWindow * window)
  {
    return window->statusBar()->currentMessage().toStdString();
  }

  /// Returns the size of the font that a window uses for the messages.
  static int fontSize(const ConsoleWindow * window)
  {
    const auto * messages = window->findChild<QListView *>(QString("messageList"));
    return messages == nullptr ? 0 : messages->font().pointSize();
  }

  /// Returns the size of the font that is saved, or 0 if there isn't one.
  static int savedFontSize()
  {
    const QVariant font = QSettings().value(swri_console::SettingsKeys::FONT);
    return font.isValid() ? font.value<QFont>().pointSize() : 0;
  }

  /// Tries fonts of two sizes in the font dialog, and accepts or cancels it.
  void selectFont(const ConsoleWindow * window, bool accept)
  {
    const int saved_size = savedFontSize();
    bool is_done = false;
    QTimer::singleShot(
      50, [&]() {
        auto * dialog = qobject_cast<QFontDialog *>(QApplication::activeModalWidget());
        ASSERT_NE(nullptr, dialog);
        const std::vector<int> sizes = {30, 20};
        for (const int size : sizes) {
          QFont font = dialog->currentFont();
          font.setPointSize(size);
          dialog->setCurrentFont(font);
          // The window shows a preview, which isn't saved.
          EXPECT_EQ(size, fontSize(window));
          EXPECT_EQ(saved_size, savedFontSize());
        }
        is_done = true;
        if (accept) {
          dialog->accept();
        } else {
          dialog->reject();
        }
      });
    master_->selectFont();
    EXPECT_TRUE(is_done);
  }

  QTemporaryDir directory_;
  std::unique_ptr<swri_console::ConsoleMaster> master_;
};
}  // namespace

TEST_F(ConsoleMasterTest, ShowsTheStatusInEveryWindow)
{
  const ConsoleWindow * first = openWindow();
  ASSERT_NE(nullptr, first);
  EXPECT_TRUE(waitFor([&]() {return status(first) == "Listening for logs.";})) << status(first);
  // This was already connected when the window was opened.
  const ConsoleWindow * second = openWindow();
  ASSERT_NE(nullptr, second);
  EXPECT_EQ("Listening for logs.", status(second));

  rclcpp::shutdown();
  EXPECT_TRUE(waitFor([&]() {return status(first) == "ROS has shut down.";})) << status(first);
  EXPECT_EQ("ROS has shut down.", status(second));
  const ConsoleWindow * third = openWindow();
  ASSERT_NE(nullptr, third);
  EXPECT_EQ("ROS has shut down.", status(third));
}

TEST_F(ConsoleMasterTest, DeletesClosedWindows)
{
  const QPointer<ConsoleWindow> first = openWindow();
  const QPointer<ConsoleWindow> second = openWindow();
  const QPointer<ConsoleWindow> third = openWindow();
  ASSERT_EQ(3u, windows().size());

  first->close();
  second->close();
  EXPECT_TRUE(waitFor([&]() {return first.isNull() && second.isNull();}));
  ASSERT_FALSE(third.isNull());
  EXPECT_TRUE(third->isVisible());

  // These use the list of windows.
  EXPECT_TRUE(waitFor([&]() {return status(third) == "Listening for logs.";})) << status(third);
  const QPointer<ConsoleWindow> fourth = openWindow();
  ASSERT_FALSE(fourth.isNull());
  EXPECT_EQ("Listening for logs.", status(fourth));

  // The windows that are still open are deleted too.
  master_.reset();
  EXPECT_TRUE(third.isNull());
  EXPECT_TRUE(fourth.isNull());
}

TEST_F(ConsoleMasterTest, UsesTheDefaultFontsOfTheDesktop)
{
  const ConsoleWindow * window = openWindow();
  ASSERT_NE(nullptr, window);
  const QFont list_font = window->findChild<QListView *>(QString("messageList"))->font();
  EXPECT_EQ(
    list_font.toString().toStdString(),
    window->findChild<QListView *>(QString("nodeList"))->font().toString().toStdString());
  const QFont fixed_font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  // Not every platform that runs the tests has one.
  if (QFontInfo(fixed_font).fixedPitch()) {
    EXPECT_EQ(fixed_font.family().toStdString(), list_font.family().toStdString());
    EXPECT_EQ(fixed_font.pointSize(), list_font.pointSize());
  }

  for (const char * name : {"includeLabel", "includeText", "pushNext", "checkDebug", "menubar"}) {
    const auto * widget = window->findChild<QWidget *>(QString(name));
    ASSERT_NE(nullptr, widget) << name;
    EXPECT_EQ(QApplication::font(widget).family(), widget->font().family()) << name;
    EXPECT_EQ(QApplication::font(widget).pointSize(), widget->font().pointSize()) << name;
  }
}

TEST_F(ConsoleMasterTest, OnlySavesTheFontWhenItIsAccepted)
{
  const ConsoleWindow * first = openWindow();
  ASSERT_NE(nullptr, first);
  const int original_size = fontSize(first);

  selectFont(first, false);
  EXPECT_EQ(original_size, fontSize(first));
  EXPECT_EQ(0, savedFontSize());
  const ConsoleWindow * second = openWindow();
  ASSERT_NE(nullptr, second);
  EXPECT_EQ(original_size, fontSize(second));

  selectFont(first, true);
  EXPECT_EQ(20, fontSize(first));
  EXPECT_EQ(20, fontSize(second));
  EXPECT_EQ(20, savedFontSize());
  const ConsoleWindow * third = openWindow();
  ASSERT_NE(nullptr, third);
  EXPECT_EQ(20, fontSize(third));

  // Canceling it goes back to the font that was accepted before.
  selectFont(first, false);
  EXPECT_EQ(20, fontSize(first));
  EXPECT_EQ(20, savedFontSize());
}

TEST_F(ConsoleMasterTest, ChangesTheThemeOfEveryWindow)
{
  const auto is_checked = [](const ConsoleWindow * window, const char * name) {
      const auto * action = window->findChild<QAction *>(QString(name));
      return action != nullptr && action->isChecked();
    };
  const ConsoleWindow * first = openWindow();
  const ConsoleWindow * second = openWindow();
  ASSERT_NE(nullptr, first);
  ASSERT_NE(nullptr, second);
  EXPECT_TRUE(is_checked(first, "action_ThemeSystem"));

  for (const bool dark : {true, false}) {
    SCOPED_TRACE(dark);
    const char * name = dark ? "action_ThemeDark" : "action_ThemeLight";
    const char * other_name = dark ? "action_ThemeLight" : "action_ThemeDark";
    first->findChild<QAction *>(QString(name))->trigger();
    EXPECT_EQ(dark, Theme::isDark());
    EXPECT_EQ(dark ? ThemeMode::Dark : ThemeMode::Light, Theme::savedMode());
    for (const ConsoleWindow * window : {first, second}) {
      EXPECT_TRUE(is_checked(window, name));
      EXPECT_FALSE(is_checked(window, other_name));
      // The button of a color shows it, and is updated too.
      EXPECT_TRUE(
        window->findChild<QPushButton *>(QString("errorColorWidget"))->styleSheet().contains(
          Theme::messageColors(dark).error.name()));
    }
  }

  // The theme is also used the next time.
  Theme::saveMode(ThemeMode::Dark);
  master_.reset();
  int argc = 1;
  char program[] = "test_console_master";
  char * argv[] = {program, nullptr};
  master_ = std::make_unique<swri_console::ConsoleMaster>(argc, argv);
  EXPECT_TRUE(Theme::isDark());
  EXPECT_TRUE(is_checked(openWindow(), "action_ThemeDark"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  QApplication::setQuitOnLastWindowClosed(false);
  return RUN_ALL_TESTS();
}
