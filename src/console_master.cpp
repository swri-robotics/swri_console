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


#include "swri_console/console_master.hpp"

#include <QDebug>
#include <QDialog>
#include <QFontDatabase>
#include <QFontDialog>
#include <QFontInfo>
#include <QGuiApplication>
#include <QMetaType>
#include <QSettings>
#include <QString>
#include <QStyleHints>
#include <Qt>
#include <QtGlobal>
#include <QVariant>

#include "swri_console/console_window.hpp"
#include "swri_console/settings_keys.hpp"
#include "swri_console/theme.hpp"

namespace swri_console
{
namespace
{
/// Returns the font of the lists if the user hasn't selected one.  It's the desktop's
/// default one with a fixed width, which the lines of the messages need to be aligned.
QFont defaultFont()
{
  const QFont font = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  if (QFontInfo(font).fixedPitch()) {
    return font;
  }
  // Use the one that comes with swri_console if none is installed.
  return QFont("Ubuntu Mono", QGuiApplication::font().pointSize());
}
}  // namespace

ConsoleMaster::ConsoleMaster(int argc, char ** argv)
: ros_thread_(argc, argv),
  window_font_(defaultFont())
{
  // The RosThread takes advantage of queued connections when emitting log messages
  // to ensure that the messages are processed in the console window's event thread.
  // In order for that to work, we have to manually register the message type with
  // Qt's QMetaType system.
  qRegisterMetaType<rcl_interfaces::msg::Log::ConstSharedPtr>(
    "rcl_interfaces::msg::Log::ConstSharedPtr");
  qRegisterMetaType<std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>>(
    "std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>");

  QObject::connect(
    &bag_reader_,
    SIGNAL(logReceived(const rcl_interfaces::msg::Log::ConstSharedPtr)),
    &db_, SLOT(queueMessage(const rcl_interfaces::msg::Log::ConstSharedPtr)));
  QObject::connect(
    &bag_reader_, SIGNAL(finishedReading()),
    &db_, SLOT(processQueue()));
  QObject::connect(
    &log_reader_,
    SIGNAL(logReceived(const rcl_interfaces::msg::Log::ConstSharedPtr)),
    &db_, SLOT(queueMessage(const rcl_interfaces::msg::Log::ConstSharedPtr)));
  QObject::connect(
    &log_reader_, SIGNAL(finishedReading()),
    &db_, SLOT(processQueue()));

  QObject::connect(
    &ros_thread_, &RosThread::connected,
    this, &ConsoleMaster::setConnected);

  Theme::apply(Theme::savedMode());
#if QT_VERSION >= 0x060500
  QObject::connect(
    QGuiApplication::styleHints(), &QStyleHints::colorSchemeChanged,
    this, [this]() {
      if (Theme::currentMode() == ThemeMode::System) {
        applyTheme(ThemeMode::System);
      }
    });
#endif
}

ConsoleMaster::~ConsoleMaster()
{
  ros_thread_.shutdown();
  ros_thread_.wait();

  // These use the database, so they have to be deleted before it is.
  while (!windows_.isEmpty()) {
    delete windows_.takeFirst();
  }
}

void ConsoleMaster::createNewWindow()
{
  auto * win = new ConsoleWindow(&db_);
  windows_.append(win);
  // Otherwise, a closed window would keep processing every message.
  win->setAttribute(Qt::WA_DeleteOnClose);
  QObject::connect(
    win, &QObject::destroyed,
    this, [this, win]() {windows_.removeAll(win);});

  QSettings settings;
  window_font_ = settings.value(SettingsKeys::FONT, defaultFont()).value<QFont>();
  win->setFont(window_font_);
  QObject::connect(
    win, SIGNAL(createNewWindow()),
    this, SLOT(createNewWindow()));

  if (connected_.has_value()) {
    win->connected(*connected_);
  }

  QObject::connect(
    this,
    SIGNAL(fontChanged(const QFont&)),
    win, SLOT(setFont(const QFont&)));

  QObject::connect(
    win, SIGNAL(selectFont()),
    this, SLOT(selectFont()));

  QObject::connect(
    win, &ConsoleWindow::selectTheme,
    this, &ConsoleMaster::selectTheme);

  QObject::connect(
    win, SIGNAL(readBagFile()),
    &bag_reader_, SLOT(promptForBagFile()));

  QObject::connect(
    win, SIGNAL(readLogFile()),
    &log_reader_, SLOT(promptForLogFile()));

  QObject::connect(
    win, SIGNAL(readLogDirectory()),
    &log_reader_, SLOT(promptForLogDirectory()));


  if (!ros_thread_.isRunning()) {
    // There's only one ROS thread, and it services every window.  We need to initialize
    // it and its connections to the LogDatabase when we first create a window, but
    // after that it doesn't need to be modified again.
    QObject::connect(
      &ros_thread_,
      SIGNAL(logReceived(std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>)),
      &db_,
      SLOT(queueMessages(const std::vector<rcl_interfaces::msg::Log::ConstSharedPtr>&)));

    QObject::connect(
      &ros_thread_, SIGNAL(spun()),
      &db_, SLOT(processQueue()));

    ros_thread_.start();
  }

  win->show();
}

void ConsoleMaster::setConnected(bool connected)
{
  connected_ = connected;
  for (ConsoleWindow * win : windows_) {
    win->connected(connected);
  }
}

void ConsoleMaster::selectTheme(ThemeMode mode)
{
  Theme::saveMode(mode);
  applyTheme(mode);
}

void ConsoleMaster::applyTheme(ThemeMode mode)
{
  Theme::apply(mode);
  for (ConsoleWindow * win : windows_) {
    win->updateTheme();
  }
}

void ConsoleMaster::fontSelectionChanged(const QFont & font)
{
  window_font_ = font;
  QSettings settings;
  settings.setValue(SettingsKeys::FONT, font);
  Q_EMIT fontChanged(window_font_);
}

void ConsoleMaster::selectFont()
{
  QFontDialog dlg(window_font_);

  // Show each font that the user tries, but don't save it until it's accepted.
  QObject::connect(
    &dlg, &QFontDialog::currentFontChanged,
    this, &ConsoleMaster::fontChanged);

  if (dlg.exec() == QDialog::Accepted) {
    fontSelectionChanged(dlg.selectedFont());
  } else {
    Q_EMIT fontChanged(window_font_);
  }
}
}  // namespace swri_console
