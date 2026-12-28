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
#include <QColor>
#include <QPalette>
#include <QRegularExpression>
#include <QRegularExpressionMatch>
#include <QSettings>
#include <QString>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <string>
#include <utility>

#include "swri_console/theme.hpp"

namespace
{
using swri_console::MessageColors;
using swri_console::Theme;
using swri_console::ThemeMode;

double luminance(const QColor & color)
{
  const auto channel = [](double value) {
      return value <= 0.03928 ? value / 12.92 : std::pow((value + 0.055) / 1.055, 2.4);
    };
  return 0.2126 * channel(color.redF()) + 0.7152 * channel(color.greenF()) +
         0.0722 * channel(color.blueF());
}

/// WCAG contrast ratio; 4.5 is the threshold for body text.
double contrast(const QColor & a, const QColor & b)
{
  const double la = luminance(a);
  const double lb = luminance(b);
  return (std::max(la, lb) + 0.05) / (std::min(la, lb) + 0.05);
}

/// Returns a color that the style sheet sets for the list of messages.
QColor listColor(bool dark, const QString & property)
{
  const QRegularExpression regexp("#messageList \\{[^}]*\\s" + property + ": (#[0-9a-f]{6});");
  const QRegularExpressionMatch match =
    regexp.match(Theme::styleSheet(Theme::palette(dark)));
  EXPECT_TRUE(match.hasMatch()) << property.toStdString();
  return QColor(match.captured(1));
}
}  // namespace

TEST(Theme, TextIsReadable)
{
  for (const bool dark : {false, true}) {
    SCOPED_TRACE(dark);
    const QPalette palette = Theme::palette(dark);
    EXPECT_GE(
      contrast(palette.color(QPalette::WindowText), palette.color(QPalette::Window)), 7.0);
    EXPECT_GE(contrast(palette.color(QPalette::Text), palette.color(QPalette::Base)), 7.0);
    EXPECT_GE(
      contrast(palette.color(QPalette::ButtonText), palette.color(QPalette::Button)), 7.0);
    EXPECT_GE(
      contrast(palette.color(QPalette::ToolTipText), palette.color(QPalette::ToolTipBase)), 7.0);
    // This is the text of the selected messages.
    EXPECT_GE(
      contrast(palette.color(QPalette::HighlightedText), palette.color(QPalette::Highlight)),
      4.5);
    // The labels of invalid filters have this color.
    EXPECT_GE(
      contrast(Theme::messageColors(dark).error, palette.color(QPalette::Window)), 4.5);
  }
}

TEST(Theme, MessagesAreReadableOnEveryBackground)
{
  for (const bool dark : {false, true}) {
    const MessageColors colors = Theme::messageColors(dark);
    const std::map<std::string, QColor> texts = {
      {"debug", colors.debug}, {"info", colors.info}, {"warn", colors.warn},
      {"error", colors.error}, {"fatal", colors.fatal}};
    const std::map<std::string, QColor> backgrounds = {
      {"list", listColor(dark, "background")},
      {"alternate row", listColor(dark, "alternate-background-color")},
      {"highlight", colors.highlight},
      {"exclude preview", colors.exclude_preview}};
    for (const auto & text : texts) {
      for (const auto & background : backgrounds) {
        EXPECT_GE(contrast(text.second, background.second), 4.5)
          << text.first << " on " << background.first << (dark ? " (dark)" : " (light)");
      }
    }
  }
}

TEST(Theme, StyleSheetResolvesEveryColor)
{
  for (const bool dark : {false, true}) {
    const QString sheet = Theme::styleSheet(Theme::palette(dark));
    EXPECT_FALSE(sheet.isEmpty());
    // An '@' left behind would be a placeholder with no matching color.
    EXPECT_FALSE(sheet.contains('@')) << sheet.mid(sheet.indexOf('@'), 30).toStdString();
  }
}

TEST(Theme, ApplySwitchesThePalette)
{
  for (const bool dark : {false, true, false}) {
    const ThemeMode mode = dark ? ThemeMode::Dark : ThemeMode::Light;
    Theme::apply(mode);
    EXPECT_EQ(mode, Theme::currentMode());
    EXPECT_EQ(dark, Theme::isDark());
    EXPECT_EQ(
      Theme::palette(dark).color(QPalette::Window),
      QApplication::palette().color(QPalette::Window));
  }
  Theme::apply(ThemeMode::System);
  EXPECT_EQ(Theme::systemPrefersDark(), Theme::isDark());
}

TEST(Theme, SavesTheMode)
{
  EXPECT_EQ(ThemeMode::System, Theme::savedMode());
  for (const ThemeMode mode : {ThemeMode::Light, ThemeMode::Dark, ThemeMode::System}) {
    Theme::saveMode(mode);
    EXPECT_EQ(mode, Theme::savedMode());
  }
  EXPECT_EQ(ThemeMode::Dark, Theme::modeFromString(" Dark "));
  EXPECT_EQ(ThemeMode::System, Theme::modeFromString("solarized"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  // Don't use or change the settings of the user who runs the tests.
  const QTemporaryDir directory;
  QSettings::setDefaultFormat(QSettings::IniFormat);
  QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory.path());
  QApplication::setOrganizationName("swri_console_test");
  QApplication::setApplicationName("swri_console_test");
  return RUN_ALL_TESTS();
}
