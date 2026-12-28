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

#include "swri_console/theme.hpp"

#include <QApplication>
#include <QBrush>
#include <QByteArray>
#include <QFile>
#include <QGuiApplication>
#include <QIODevice>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPointF>
#include <QProxyStyle>
#include <QRectF>
#include <QSettings>
#include <QStyle>
#include <QStyleFactory>
#include <QStyleHints>
#include <QStyleOption>
#include <Qt>
#include <QtGlobal>
#include <QVariant>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <utility>
#include <vector>

#include "swri_console/settings_keys.hpp"

/// The style sheet is in a static library, so it isn't available without this.  Qt
/// requires calling this macro outside of any namespace.
static void initResources()
{
  Q_INIT_RESOURCE(theme);
}

namespace swri_console
{
namespace
{
ThemeMode & currentModeRef()
{
  static ThemeMode mode = ThemeMode::System;
  return mode;
}

/// The palette the application started with, i.e. the desktop's.  It has to be
/// captured before apply() replaces it, since it is the only hint about the
/// desktop's color scheme that older Qt versions offer.
const QPalette & desktopPalette()
{
  static const QPalette palette = QGuiApplication::palette();
  return palette;
}

bool isDarkPalette(const QPalette & palette)
{
  return palette.color(QPalette::Window).lightness() <
         palette.color(QPalette::WindowText).lightness();
}

/// Blends two colors; amount = 0 gives `from`, amount = 1 gives `to`.
QColor mix(const QColor & from, const QColor & to, double amount)
{
  const double keep = 1.0 - amount;
  return QColor(
    qRound(from.red() * keep + to.red() * amount),
    qRound(from.green() * keep + to.green() * amount),
    qRound(from.blue() * keep + to.blue() * amount));
}

/**
 * Fusion with clearer check boxes and radio buttons.
 *
 * Fusion outlines indicators in a shade of the window color, which all but
 * disappears on a dark background.  These are drawn from the palette instead:
 * a visible outline when off, and an accent fill with a contrasting mark when
 * on, in both color schemes.  Everything else is left to Fusion.
 */
class ConsoleStyle : public QProxyStyle
{
public:
  ConsoleStyle()
  : QProxyStyle(QStyleFactory::create("Fusion")) {}

  void drawPrimitive(
    PrimitiveElement element, const QStyleOption * option, QPainter * painter,
    const QWidget * widget) const override
  {
    if (element == PE_IndicatorCheckBox || element == PE_IndicatorRadioButton) {
      drawIndicator(element == PE_IndicatorRadioButton, option, painter);
      return;
    }
    QProxyStyle::drawPrimitive(element, option, painter, widget);
  }

private:
  static void drawIndicator(bool radio, const QStyleOption * option, QPainter * painter)
  {
    const QPalette & palette = option->palette;
    const QStyle::State state = option->state;
    const bool enabled = state & QStyle::State_Enabled;
    const bool checked = state & (QStyle::State_On | QStyle::State_NoChange);
    const bool partial = state & QStyle::State_NoChange;
    const bool hover = enabled && (state & QStyle::State_MouseOver);
    const bool sunken = enabled && (state & QStyle::State_Sunken);

    const QColor text = palette.color(QPalette::Text);
    const QColor base = palette.color(QPalette::Active, QPalette::Base);
    const QColor accent = palette.color(QPalette::Active, QPalette::Highlight);

    QColor fill = enabled ? base : palette.color(QPalette::Window);
    QColor border = mix(base, text, enabled ? 0.45 : 0.22);
    if (checked) {
      fill = enabled ? (sunken ? accent.darker(115) : accent) : mix(base, text, 0.25);
      border = fill;
    } else if (sunken) {
      fill = mix(base, text, 0.1);
    }
    if (hover) {
      border = checked ? accent.lighter(120) : accent;
    }
    const QColor mark = enabled ?
      palette.color(QPalette::Active, QPalette::HighlightedText) :
      palette.color(QPalette::Window);

    const QRectF rect = option->rect;
    const double side = std::floor(std::min(rect.width(), rect.height()));
    const QRectF box(
      rect.x() + std::floor((rect.width() - side) / 2.0) + 0.5,
      rect.y() + std::floor((rect.height() - side) / 2.0) + 0.5,
      side - 1.0, side - 1.0);

    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(QPen(border, 1.0));
    painter->setBrush(fill);
    if (radio) {
      painter->drawEllipse(box);
      if (checked) {
        painter->setPen(Qt::NoPen);
        painter->setBrush(mark);
        painter->drawEllipse(box.center(), side * 0.2, side * 0.2);
      }
    } else {
      const double radius = std::max(2.0, side * 0.18);
      painter->drawRoundedRect(box, radius, radius);
      if (checked) {
        QPen pen(mark, std::max(1.5, side * 0.12), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        painter->setPen(pen);
        painter->setBrush(Qt::NoBrush);
        auto at = [&box](double x, double y) {
            return QPointF(box.x() + box.width() * x, box.y() + box.height() * y);
          };
        if (partial) {
          painter->drawLine(at(0.27, 0.5), at(0.73, 0.5));
        } else {
          QPainterPath tick;
          tick.moveTo(at(0.25, 0.52));
          tick.lineTo(at(0.43, 0.7));
          tick.lineTo(at(0.76, 0.32));
          painter->drawPath(tick);
        }
      }
    }
    painter->restore();
  }
};
}  // namespace

void Theme::apply(ThemeMode mode)
{
  static bool initialized = false;
  if (!initialized) {
    initialized = true;
    desktopPalette();
    // Fusion looks the same on every desktop and draws entirely from the
    // palette, which is what lets one palette swap restyle everything.
    QApplication::setStyle(new ConsoleStyle());
  }

  currentModeRef() = mode;
  const bool dark =
    mode == ThemeMode::Dark || (mode == ThemeMode::System && systemPrefersDark());
  const QPalette new_palette = palette(dark);
  QApplication::setPalette(new_palette);
  qApp->setStyleSheet(styleSheet(new_palette));
}

ThemeMode Theme::currentMode()
{
  return currentModeRef();
}

ThemeMode Theme::savedMode()
{
  const QSettings settings;
  return modeFromString(settings.value(SettingsKeys::THEME).toString());
}

void Theme::saveMode(ThemeMode mode)
{
  QSettings settings;
  settings.setValue(SettingsKeys::THEME, modeToString(mode));
}

bool Theme::systemPrefersDark()
{
#if QT_VERSION >= 0x060500
  const Qt::ColorScheme scheme = QGuiApplication::styleHints()->colorScheme();
  if (scheme != Qt::ColorScheme::Unknown) {
    return scheme == Qt::ColorScheme::Dark;
  }
#endif
  return isDarkPalette(desktopPalette());
}

bool Theme::isDark()
{
  return isDarkPalette(QGuiApplication::palette());
}

QPalette Theme::palette(bool dark)
{
  struct Colors
  {
    QColor window, text, base, alternate_base, button, highlight, link;
    QColor light, midlight, mid, dark, shadow, tooltip, tooltip_text;
  };
  const Colors c = dark ?
    Colors{
    QColor(0x1f, 0x22, 0x28), QColor(0xe3, 0xe6, 0xeb), QColor(0x30, 0x34, 0x3d),
    QColor(0x37, 0x3c, 0x46), QColor(0x33, 0x38, 0x42), QColor(0x2f, 0x6f, 0xde),
    QColor(0x6e, 0xa8, 0xfe),
    QColor(0x4a, 0x50, 0x5c), QColor(0x39, 0x3e, 0x48), QColor(0x33, 0x37, 0x40),
    QColor(0x14, 0x16, 0x1a), QColor(0x0b, 0x0c, 0x0e), QColor(0x0f, 0x11, 0x14),
    QColor(0xe3, 0xe6, 0xeb)} :
  Colors{
    QColor(0xf1, 0xf3, 0xf6), QColor(0x1d, 0x21, 0x29), QColor(0xff, 0xff, 0xff),
    QColor(0xe9, 0xec, 0xf1), QColor(0xfb, 0xfc, 0xfd), QColor(0x2f, 0x6f, 0xde),
    QColor(0x1f, 0x5f, 0xcf),
    QColor(0xff, 0xff, 0xff), QColor(0xe6, 0xe9, 0xee), QColor(0xc4, 0xc9, 0xd2),
    QColor(0x98, 0x9f, 0xab), QColor(0x5f, 0x66, 0x73), QColor(0x1d, 0x21, 0x29),
    QColor(0xf4, 0xf5, 0xf7)};

  QPalette palette;
  palette.setColor(QPalette::Window, c.window);
  palette.setColor(QPalette::WindowText, c.text);
  palette.setColor(QPalette::Base, c.base);
  palette.setColor(QPalette::AlternateBase, c.alternate_base);
  palette.setColor(QPalette::Text, c.text);
  palette.setColor(QPalette::Button, c.button);
  palette.setColor(QPalette::ButtonText, c.text);
  palette.setColor(QPalette::BrightText, Qt::white);
  palette.setColor(QPalette::Highlight, c.highlight);
  palette.setColor(QPalette::HighlightedText, Qt::white);
  palette.setColor(QPalette::Link, c.link);
  palette.setColor(QPalette::LinkVisited, c.link);
  palette.setColor(QPalette::Light, c.light);
  palette.setColor(QPalette::Midlight, c.midlight);
  palette.setColor(QPalette::Mid, c.mid);
  palette.setColor(QPalette::Dark, c.dark);
  palette.setColor(QPalette::Shadow, c.shadow);
  palette.setColor(QPalette::ToolTipBase, c.tooltip);
  palette.setColor(QPalette::ToolTipText, c.tooltip_text);
  palette.setColor(QPalette::PlaceholderText, mix(c.text, c.window, 0.45));

  const QColor disabled_text = mix(c.text, c.window, 0.58);
  for (QPalette::ColorRole role :
    {QPalette::WindowText, QPalette::Text, QPalette::ButtonText})
  {
    palette.setColor(QPalette::Disabled, role, disabled_text);
  }
  palette.setColor(QPalette::Disabled, QPalette::Base, c.window);
  palette.setColor(QPalette::Disabled, QPalette::Button, c.window);
  palette.setColor(QPalette::Disabled, QPalette::Highlight, mix(c.window, c.text, 0.25));
  palette.setColor(QPalette::Disabled, QPalette::HighlightedText, disabled_text);
  return palette;
}

MessageColors Theme::messageColors(bool dark)
{
  // The colors of the text are the same ones that mapviz and rqt_gnss_skyview use for
  // statuses, except for FATAL, which they don't have an equivalent for.
  if (dark) {
    return MessageColors{
      QColor(0xb4, 0xbc, 0xca), QColor(0xe3, 0xe6, 0xeb), QColor(0xe3, 0xb3, 0x41),
      QColor(0xff, 0x6b, 0x6b), QColor(0xe3, 0x9b, 0xff),
      QColor(0x3b, 0x32, 0x10), QColor(0x4a, 0x1f, 0x26)};
  }
  return MessageColors{
    QColor(0x5f, 0x66, 0x73), QColor(0x1d, 0x21, 0x29), QColor(0x85, 0x59, 0x00),
    QColor(0xc6, 0x28, 0x28), QColor(0x8e, 0x24, 0xaa),
    QColor(0xff, 0xeb, 0x99), QColor(0xff, 0xe3, 0xe3)};
}

QString Theme::styleSheet(const QPalette & palette)
{
  initResources();
  QFile file(":/style/swri_console.qss");
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
    return QString();
  }
  QString sheet = QString::fromUtf8(file.readAll());

  const bool dark = isDarkPalette(palette);
  const QColor window = palette.color(QPalette::Window);
  const QColor text = palette.color(QPalette::WindowText);
  const QColor button = palette.color(QPalette::Button);
  const std::vector<std::pair<QString, QColor>> tokens = {
    {"window", window},
    {"accent", palette.color(QPalette::Highlight)},
    {"border", mix(window, text, dark ? 0.22 : 0.18)},
    {"border_strong", mix(window, text, dark ? 0.38 : 0.34)},
    {"button", button},
    {"button_hover", mix(button, text, 0.07)},
    {"button_pressed", mix(button, text, 0.16)},
    {"hover", mix(window, text, 0.09)},
    {"pressed", mix(window, text, 0.18)},
    {"scroll", mix(window, text, 0.28)},
    {"scroll_hover", mix(window, text, 0.45)},
    {"tooltip", palette.color(QPalette::ToolTipBase)},
    {"tooltip_text", palette.color(QPalette::ToolTipText)},
    // The lists are white in the light theme.  In the dark one, they're only slightly
    // lighter than the window, because colored text is hard to read on a lighter gray.
    {"list", dark ? mix(window, text, 0.045) : palette.color(QPalette::Base)},
    {"list_alternate", dark ? mix(window, text, 0.075) : palette.color(QPalette::AlternateBase)},
  };
  for (const auto & token : tokens) {
    sheet.replace("@" + token.first + "@", token.second.name());
  }
  return sheet;
}

QString Theme::modeToString(ThemeMode mode)
{
  switch (mode) {
    case ThemeMode::Light:
      return "light";
    case ThemeMode::Dark:
      return "dark";
    case ThemeMode::System:
    default:
      return "system";
  }
}

ThemeMode Theme::modeFromString(const QString & text)
{
  const QString lowered = text.trimmed().toLower();
  if (lowered == "light") {
    return ThemeMode::Light;
  }
  if (lowered == "dark") {
    return ThemeMode::Dark;
  }
  return ThemeMode::System;
}
}  // namespace swri_console
