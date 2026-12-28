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
#include <QElapsedTimer>
#include <QObject>
#include <QPointer>
#include <QSettings>
#include <QStatusBar>
#include <QString>
#include <QTemporaryDir>
#include <QTest>
#include <QWidget>

#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "swri_console/console_master.h"
#include "swri_console/console_window.h"

namespace
{
using swri_console::ConsoleWindow;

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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  QApplication::setQuitOnLastWindowClosed(false);
  return RUN_ALL_TESTS();
}
