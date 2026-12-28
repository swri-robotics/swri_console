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

#ifndef SWRI_CONSOLE__THEME_HPP_
#define SWRI_CONSOLE__THEME_HPP_

#include <QColor>
#include <QPalette>
#include <QString>

namespace swri_console
{
/// Which color scheme the application should use.
enum class ThemeMode
{
  System,  ///< Follow the desktop's light/dark preference
  Light,
  Dark
};

/// The default colors of the list of messages.
struct MessageColors
{
  // Text colors, which are readable on each of the backgrounds of the list
  QColor debug;
  QColor info;
  QColor warn;
  QColor error;
  QColor fatal;
  // Backgrounds
  QColor highlight;
  QColor exclude_preview;
};

/**
 * The look of swri_console: the Fusion widget style with a light and a dark
 * palette, and a style sheet whose colors are derived from the palette.  The
 * palettes are the same as the ones of mapviz and rqt_gnss_skyview, except for
 * a darker selection color in the dark one, so that text on it is readable.
 */
class Theme
{
public:
  /// Applies the theme to the whole application.
  static void apply(ThemeMode mode);

  /// The mode most recently passed to apply().
  static ThemeMode currentMode();

  /// Reads / writes the user's preferred mode in the settings.
  static ThemeMode savedMode();
  static void saveMode(ThemeMode mode);

  /// True if the desktop is using a dark color scheme.
  static bool systemPrefersDark();

  /// True if the application is using a dark palette.
  static bool isDark();

  static QPalette palette(bool dark);

  static MessageColors messageColors(bool dark);

  /// The style sheet with every color resolved against the given palette.
  static QString styleSheet(const QPalette & palette);

  static QString modeToString(ThemeMode mode);
  static ThemeMode modeFromString(const QString & text);
};
}  // namespace swri_console

#endif  // SWRI_CONSOLE__THEME_HPP_
