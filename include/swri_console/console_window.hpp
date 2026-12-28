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


#ifndef SWRI_CONSOLE__CONSOLE_WINDOW_HPP_
#define SWRI_CONSOLE__CONSOLE_WINDOW_HPP_

#include <QColor>
#include <QFont>
#include <QLabel>
#include <QMainWindow>
#include <QModelIndexList>
#include <QObject>
#include <QPoint>
#include <QPushButton>
#include <QSettings>
#include <QString>

#include <string>

#include "swri_console/node_click_handler.hpp"
#include "swri_console/theme.hpp"
#include "ui_console_window.h"  // NOLINT(build/include_subdir)

namespace swri_console
{
class LogDatabase;
class LogDatabaseProxyModel;
class NodeListModel;
class ConsoleWindow : public QMainWindow
{
  Q_OBJECT

public:
  explicit ConsoleWindow(LogDatabase * db);
  ~ConsoleWindow();

  void closeEvent(QCloseEvent * event) override;

Q_SIGNALS:
  void createNewWindow();
  void readBagFile();
  void readLogFile();
  void readLogDirectory();
  void selectFont();
  void selectTheme(ThemeMode mode);

public Q_SLOTS:
  void clearAll();
  void clearMessages();
  void saveLogs();
  void connected(bool);
  void setSeverityFilter();
  void nodeSelectionChanged();
  void messagesAdded();
  void showLogContextMenu(const QPoint & point);
  void selectAllLogs();
  void copyLogs();
  void copyExtendedLogs();
  void setFollowNewest(bool);
  void toggleAlternateRowColors(bool);

  /// Turns Follow Newest Messages on if the user scrolled to the end, and off otherwise.
  void userScrolled(int);
  /// Called when messages are added or removed, or the size of the list changes.
  void scrollRangeChanged();

  void includeFilterUpdated(const QString &);
  /// Saves the text of the exclude field, and shows a preview of it if the user is typing.
  void excludeTextChanged(const QString &);
  /// Hides the messages that match the term that the user was typing.
  void commitExcludeFilter();
  /// Applies the exclude field.  The term that the user is typing is only a preview.
  void updateExcludeFilter();
  void highlightFilterUpdated(const QString &);
  void searchIndex();  // VM 4/13/2017
  void updateIncludeLabel();
  void updateExcludeLabel();
  void updateHighlightLabel();

  void setFont(const QFont & font);
  /// Updates everything that depends on the theme, after it was changed.
  void updateTheme();
  void selectMessageFormat();

  void setDebugColor();
  void setInfoColor();
  void setWarnColor();
  void setErrorColor();
  void setFatalColor();
  void setHighlightColor();
  void setNodeColor(const std::string & node, const QColor & color);
  void clearNodeColor(const std::string & node);
  void prevIndex();
  void nextIndex();

protected:
  bool eventFilter(QObject * object, QEvent * event) override;

private:
  enum function {NEXT, PREV, SEARCH};
  function searchFunction_;
  void updateCurrentIndex(function sF);
  /// Returns the selected rows of the list of messages, from top to bottom.
  QModelIndexList selectedMessages() const;
  /// Lets the user pick a color, and saves it.
  void chooseButtonColor(const QString & key, QPushButton * widget);
  QColor getButtonColor(const QPushButton * button) const;
  void updateButtonColor(QPushButton * widget, const QColor & color);

  template<typename T>
  void loadBooleanSetting(const QString & key, T * element)
  {
    QSettings settings;
    bool val = settings.value(key, element->isChecked()).toBool();
    if (val != element->isChecked()) {
      element->setChecked(val);
    }
  }
  /// Loads a color that the user picked for the current theme, or uses the default one.
  void loadColorButtonSetting(
    const QString & key, const QColor & default_color, QPushButton * button);
  void updateFilterLabel(QLabel * label, const QString & text, bool is_valid);
  void loadSettings();


  Ui::ConsoleWindow ui;
  LogDatabase * db_;
  LogDatabaseProxyModel * db_proxy_;
  NodeListModel * node_list_model_;
  NodeClickHandler * node_click_handler_;

  /// If the user changed the exclude field, and hasn't pressed Enter or left it since.
  bool editing_exclude_filter_ = false;
  /// If the scroll bar is about to move because its range became smaller.
  bool ignore_next_scroll_ = false;
};  // class ConsoleWindow
}  // namespace swri_console

#endif  // SWRI_CONSOLE__CONSOLE_WINDOW_HPP_
