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


#include "swri_console/console_window.hpp"

#include <QAbstractItemModel>
#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QByteArray>
#include <QChar>
#include <QCheckBox>
#include <QClipboard>
#include <QColorDialog>
#include <QDateTime>
#include <QDir>
#include <QEvent>
#include <QFileDialog>
#include <QFocusEvent>
#include <QInputDialog>
#include <QItemSelectionModel>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QListView>
#include <QMap>
#include <QMenu>
#include <QMessageBox>
#include <QModelIndex>
#include <QModelIndexList>
#include <QRegularExpression>
#include <QRegularExpressionMatch>
#include <QScrollBar>
#include <QSettings>
#include <QSplitter>
#include <QStatusBar>
#include <QStringList>
#include <Qt>
#include <QtGlobal>
#include <QVariant>
#include <QVariantMap>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <utility>

#include "swri_console/log_database.hpp"
#include "swri_console/log_database_proxy_model.hpp"
#include "swri_console/node_list_model.hpp"
#include "swri_console/settings_keys.hpp"
#include "swri_console/theme.hpp"

namespace log_level_mask
{
static constexpr uint8_t DEBUG = 1 << 0;
static constexpr uint8_t INFO = 1 << 1;
static constexpr uint8_t WARN = 1 << 2;
static constexpr uint8_t ERROR = 1 << 3;
static constexpr uint8_t FATAL = 1 << 4;
}

namespace swri_console
{

ConsoleWindow::ConsoleWindow(LogDatabase * db)
: QMainWindow()
  , searchFunction_(SEARCH)
  , ui()
  , db_(db)
  , db_proxy_(new LogDatabaseProxyModel(db))
  , node_list_model_(new NodeListModel(db))
  , node_click_handler_(new NodeClickHandler())
{
  ui.setupUi(this);

  QObject::connect(
    ui.action_NewWindow, SIGNAL(triggered(bool)),
    this, SIGNAL(createNewWindow()));

  QObject::connect(
    ui.action_Copy, SIGNAL(triggered()),
    this, SLOT(copyLogs()));

  QObject::connect(
    ui.action_CopyExtended, SIGNAL(triggered()),
    this, SLOT(copyExtendedLogs()));

  QObject::connect(
    ui.action_SelectAll, SIGNAL(triggered()),
    this, SLOT(selectAllLogs()));

  QObject::connect(
    ui.action_ReadBagFile, SIGNAL(triggered(bool)),
    this, SIGNAL(readBagFile()));

  QObject::connect(
    ui.action_ReadLogFile, SIGNAL(triggered(bool)),
    this, SIGNAL(readLogFile()));

  QObject::connect(
    ui.action_ReadLogDirectory, SIGNAL(triggered(bool)),
    this, SIGNAL(readLogDirectory()));

  QObject::connect(
    ui.action_SaveLogs, SIGNAL(triggered(bool)),
    this, SLOT(saveLogs()));

  QObject::connect(
    ui.action_AbsoluteTimestamps, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setAbsoluteTime(bool)));

  QObject::connect(
    ui.action_Use_human_readable_time, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setHumanReadableTime(bool)));

  QObject::connect(
    ui.action_ShowTimestamps, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setDisplayTime(bool)));

  QObject::connect(
    ui.action_ShowLoggerName, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setDisplayLogger(bool)));

  QObject::connect(
    ui.action_ShowFunctionName, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setDisplayFunction(bool)));

  QObject::connect(
    ui.action_RegularExpressions, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setUseRegularExpressions(bool)));

  QObject::connect(
    ui.action_RegularExpressions, SIGNAL(toggled(bool)),
    this, SLOT(updateIncludeLabel()));

  QObject::connect(
    ui.action_RegularExpressions, SIGNAL(toggled(bool)),
    this, SLOT(updateExcludeLabel()));

  QObject::connect(
    ui.action_RegularExpressions, SIGNAL(toggled(bool)),
    this, SLOT(updateHighlightLabel()));

  QObject::connect(
    ui.action_SelectFont, SIGNAL(triggered(bool)),
    this, SIGNAL(selectFont()));

  QObject::connect(
    ui.action_MessageFormat, SIGNAL(triggered(bool)),
    this, SLOT(selectMessageFormat()));

  auto * theme_group = new QActionGroup(this);
  const std::pair<QAction *, ThemeMode> theme_actions[] = {
    {ui.action_ThemeSystem, ThemeMode::System},
    {ui.action_ThemeLight, ThemeMode::Light},
    {ui.action_ThemeDark, ThemeMode::Dark}};
  for (const auto & theme_action : theme_actions) {
    theme_group->addAction(theme_action.first);
    const ThemeMode mode = theme_action.second;
    QObject::connect(
      theme_action.first, &QAction::triggered,
      this, [this, mode]() {Q_EMIT selectTheme(mode);});
  }

  QObject::connect(
    ui.action_ColorizeLogs, SIGNAL(toggled(bool)),
    db_proxy_, SLOT(setColorizeLogs(bool)));

  QObject::connect(
    ui.debugColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setDebugColor()));
  QObject::connect(
    ui.infoColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setInfoColor()));
  QObject::connect(
    ui.warnColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setWarnColor()));
  QObject::connect(
    ui.errorColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setErrorColor()));
  QObject::connect(
    ui.fatalColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setFatalColor()));
  QObject::connect(
    ui.highlightColorWidget, SIGNAL(clicked(bool)),
    this, SLOT(setHighlightColor()));

  ui.nodeList->setModel(node_list_model_);
  ui.messageList->setModel(db_proxy_);
  ui.messageList->setUniformItemSizes(true);

  QObject::connect(
    ui.nodeList->selectionModel(),
    SIGNAL(
      selectionChanged(
        const QItemSelection&,
        const QItemSelection&)),
    this,
    SLOT(nodeSelectionChanged()));

  ui.nodeList->installEventFilter(node_click_handler_);

  QObject::connect(
    node_click_handler_, &NodeClickHandler::nodeColorSelected,
    this, &ConsoleWindow::setNodeColor);
  QObject::connect(
    node_click_handler_, &NodeClickHandler::nodeColorCleared,
    this, &ConsoleWindow::clearNodeColor);

  QObject::connect(
    ui.checkDebug, SIGNAL(toggled(bool)),
    this, SLOT(setSeverityFilter()));
  QObject::connect(
    ui.checkInfo, SIGNAL(toggled(bool)),
    this, SLOT(setSeverityFilter()));
  QObject::connect(
    ui.checkWarn, SIGNAL(toggled(bool)),
    this, SLOT(setSeverityFilter()));
  QObject::connect(
    ui.checkError, SIGNAL(toggled(bool)),
    this, SLOT(setSeverityFilter()));
  QObject::connect(
    ui.checkFatal, SIGNAL(toggled(bool)),
    this, SLOT(setSeverityFilter()));
  QObject::connect(
    db_proxy_, SIGNAL(messagesAdded()),
    this, SLOT(messagesAdded()));
  QObject::connect(
    ui.checkFollowNewest, SIGNAL(toggled(bool)),
    this, SLOT(setFollowNewest(bool)));

  // Right-click menu for the message list
  QObject::connect(
    ui.messageList, SIGNAL(customContextMenuRequested(const QPoint&)),
    this, SLOT(showLogContextMenu(const QPoint&)));

  QObject::connect(
    ui.clearAllButton, SIGNAL(clicked()),
    this, SLOT(clearAll()));
  QObject::connect(
    ui.clearMessagesButton, SIGNAL(clicked()),
    this, SLOT(clearMessages()));

  QObject::connect(
    ui.messageList->verticalScrollBar(), SIGNAL(valueChanged(int)),
    this, SLOT(userScrolled(int)));
  QObject::connect(
    ui.messageList->verticalScrollBar(), &QScrollBar::rangeChanged,
    this, &ConsoleWindow::scrollRangeChanged);

  QObject::connect(
    ui.includeText, SIGNAL(textChanged(const QString&)),
    this, SLOT(includeFilterUpdated(const QString&)));

  QObject::connect(
    ui.excludeText, &QLineEdit::textChanged,
    this, &ConsoleWindow::excludeTextChanged);
  QObject::connect(
    ui.excludeText, &QLineEdit::cursorPositionChanged,
    this, &ConsoleWindow::updateExcludeFilter);
  QObject::connect(
    ui.excludeText, &QLineEdit::returnPressed,
    this, &ConsoleWindow::commitExcludeFilter);
  // This calls commitExcludeFilter() when the field loses the focus.  With Qt 6,
  // editingFinished() isn't emitted then if Enter was pressed before.
  ui.excludeText->installEventFilter(this);
  QObject::connect(
    ui.action_RegularExpressions, SIGNAL(toggled(bool)),
    this, SLOT(updateExcludeFilter()));

  QObject::connect(
    ui.highlightText, SIGNAL(textChanged(const QString&)),
    this, SLOT(highlightFilterUpdated(const QString&)));

  // Connect 'Search' text modification to searchIndex, VCM 13 April 2017
  QObject::connect(
    ui.searchText, SIGNAL(textChanged(const QString&)),
    this, SLOT(searchIndex()));
  // Connect pushPrev to prevIndex()
  QObject::connect(
    ui.pushPrev, SIGNAL(clicked()),
    this, SLOT(prevIndex()));
  // Connect pushNext to nextIndex()
  QObject::connect(
    ui.pushNext, SIGNAL(clicked()),
    this, SLOT(nextIndex()));


  QList<int> sizes;
  sizes.append(100);
  sizes.append(1000);
  ui.splitter->setSizes(sizes);

  loadSettings();
}

ConsoleWindow::~ConsoleWindow()
{
  delete node_click_handler_;
  delete node_list_model_;
  delete db_proxy_;
}

void ConsoleWindow::clearAll()
{
  db_->clear();
  node_list_model_->clear();
}

void ConsoleWindow::clearMessages()
{
  db_->clear();
}

void ConsoleWindow::saveLogs()
{
  QString defaultname = QDateTime::currentDateTime().toString(Qt::ISODate) + ".txt";
  QString filename = QFileDialog::getSaveFileName(
    this,
    "Save Logs",
    QDir::homePath() + QDir::separator() +
    defaultname,
    tr("Text Files (*.txt)"));
  if (filename.isEmpty()) {
    return;
  }

  const QString error = db_proxy_->saveToFile(filename);
  if (!error.isEmpty()) {
    QMessageBox::warning(
      this, tr("Save Logs"), tr("Failed to save the logs to %1:\n%2").arg(filename, error));
  }
}

void ConsoleWindow::connected(bool connected)
{
  if (connected) {
    statusBar()->showMessage("Listening for logs.");
  } else {
    statusBar()->showMessage("ROS has shut down.");
  }
}

void ConsoleWindow::closeEvent(QCloseEvent * event)
{
  QMainWindow::closeEvent(event);
}

void ConsoleWindow::nodeSelectionChanged()
{
  QModelIndexList selection = ui.nodeList->selectionModel()->selectedIndexes();
  std::set<std::string> nodes;
  QStringList node_names;

  for (const auto & i : selection) {
    std::string name = node_list_model_->nodeName(i);
    nodes.insert(name);
    node_names.append(name.c_str());
  }

  db_proxy_->setNodeFilter(nodes);

  setWindowTitle(QString("SWRI Console (") + node_names.join(", ") + ")");
}

void ConsoleWindow::setSeverityFilter()
{
  uint8_t mask = 0;

  if (ui.checkDebug->isChecked()) {
    mask |= log_level_mask::DEBUG;
  }
  if (ui.checkInfo->isChecked()) {
    mask |= log_level_mask::INFO;
  }
  if (ui.checkWarn->isChecked()) {
    mask |= log_level_mask::WARN;
  }
  if (ui.checkError->isChecked()) {
    mask |= log_level_mask::ERROR;
  }
  if (ui.checkFatal->isChecked()) {
    mask |= log_level_mask::FATAL;
  }

  QSettings settings;
  settings.setValue(SettingsKeys::SHOW_DEBUG, ui.checkDebug->isChecked());
  settings.setValue(SettingsKeys::SHOW_INFO, ui.checkInfo->isChecked());
  settings.setValue(SettingsKeys::SHOW_WARN, ui.checkWarn->isChecked());
  settings.setValue(SettingsKeys::SHOW_ERROR, ui.checkError->isChecked());
  settings.setValue(SettingsKeys::SHOW_FATAL, ui.checkFatal->isChecked());

  db_proxy_->setSeverityFilter(mask);
}

void ConsoleWindow::messagesAdded()
{
  if (ui.checkFollowNewest->isChecked()) {
    ui.messageList->scrollToBottom();
  }
}


void ConsoleWindow::showLogContextMenu(const QPoint & point)
{
  QMenu contextMenu(tr("Context menu"), ui.messageList);

  QAction select_all(tr("Select All"), ui.messageList);
  connect(&select_all, SIGNAL(triggered()), this, SLOT(selectAllLogs()));

  QAction copy(tr("Copy"), ui.messageList);
  connect(&copy, SIGNAL(triggered()), this, SLOT(copyLogs()));

  QAction copy_extended(tr("Copy Extended"), ui.messageList);
  connect(&copy_extended, SIGNAL(triggered()), this, SLOT(copyExtendedLogs()));

  QAction alternate_row_colors(tr("Alternate Row Colors"), ui.messageList);
  alternate_row_colors.setCheckable(true);
  alternate_row_colors.setChecked(ui.messageList->alternatingRowColors());
  connect(
    &alternate_row_colors, SIGNAL(toggled(bool)),
    this, SLOT(toggleAlternateRowColors(bool)));

  contextMenu.addAction(&select_all);
  contextMenu.addAction(&copy);
  contextMenu.addAction(&copy_extended);
  contextMenu.addAction(&alternate_row_colors);

  contextMenu.exec(ui.messageList->mapToGlobal(point));
}

void ConsoleWindow::scrollRangeChanged()
{
  // Changing a filter empties the list for a moment.  The scroll bar emits this signal
  // first, and then moves to its new maximum, which isn't the user scrolling to the end.
  const QScrollBar * scroll_bar = ui.messageList->verticalScrollBar();
  ignore_next_scroll_ = scroll_bar->value() > scroll_bar->maximum();
}

void ConsoleWindow::userScrolled(int value)
{
  if (ignore_next_scroll_) {
    ignore_next_scroll_ = false;
    return;
  }

  if (value != ui.messageList->verticalScrollBar()->maximum()) {
    ui.checkFollowNewest->setChecked(false);
  } else {
    ui.checkFollowNewest->setChecked(true);
  }
}


void ConsoleWindow::selectAllLogs()
{
  if (ui.nodeList->hasFocus()) {
    ui.nodeList->selectAll();
  } else {
    ui.messageList->selectAll();
  }
}

QModelIndexList ConsoleWindow::selectedMessages() const
{
  // These are in the order that the user selected them in.
  QModelIndexList selected = ui.messageList->selectionModel()->selectedIndexes();
  std::sort(selected.begin(), selected.end());
  return selected;
}

void ConsoleWindow::copyLogs()
{
  QStringList buffer;
  for (const QModelIndex & index : selectedMessages()) {
    buffer << db_proxy_->data(index, Qt::DisplayRole).toString();
  }
  QApplication::clipboard()->setText(buffer.join(tr("\n")));
}

void ConsoleWindow::copyExtendedLogs()
{
  QStringList buffer;
  std::optional<size_t> last_message;
  for (const QModelIndex & index : selectedMessages()) {
    // Each row has the whole message, so only copy it once.
    const size_t message = db_proxy_->logIndex(index);
    if (message != last_message) {
      buffer << db_proxy_->data(index, LogDatabaseProxyModel::ExtendedLogRole).toString();
      last_message = message;
    }
  }
  QApplication::clipboard()->setText(buffer.join(tr("\n\n")));
}

void ConsoleWindow::setFollowNewest(bool follow)
{
  QSettings settings;
  settings.setValue(SettingsKeys::FOLLOW_NEWEST, follow);
}

void ConsoleWindow::includeFilterUpdated(const QString & text)
{
  QStringList items = text.split(";", Qt::SkipEmptyParts);
  QStringList filtered;

  for (int i = 0; i < items.size(); i++) {
    QString x = items[i].trimmed();
    if (!x.isEmpty()) {
      filtered.append(x);
    }
  }

  db_proxy_->setIncludeFilters(filtered);
  db_proxy_->setIncludeRegexpPattern(text);
  updateIncludeLabel();
}

void ConsoleWindow::highlightFilterUpdated(const QString & text)
{
  // Unlike exclude, highlighting never hides anything, so there's no harm
  // in applying it live as the user types -- same as include.
  QStringList items = text.split(";", Qt::SkipEmptyParts);
  QStringList filtered;

  for (int i = 0; i < items.size(); i++) {
    QString x = items[i].trimmed();
    if (!x.isEmpty()) {
      filtered.append(x);
    }
  }

  db_proxy_->setHighlightFilters(filtered);
  db_proxy_->setHighlightRegexpPattern(text);
  updateHighlightLabel();
}

bool ConsoleWindow::eventFilter(QObject * object, QEvent * event)
{
  // The field also loses the focus while its context menu is open.
  if (object == ui.excludeText && event->type() == QEvent::FocusOut &&
    static_cast<QFocusEvent *>(event)->reason() != Qt::PopupFocusReason)
  {
    commitExcludeFilter();
  }
  return QMainWindow::eventFilter(object, event);
}

void ConsoleWindow::excludeTextChanged(const QString & text)
{
  editing_exclude_filter_ = ui.excludeText->hasFocus();
  QSettings settings;
  settings.setValue(SettingsKeys::EXCLUDE_FILTER, text);
  updateExcludeFilter();
}

void ConsoleWindow::commitExcludeFilter()
{
  if (editing_exclude_filter_) {
    editing_exclude_filter_ = false;
    updateExcludeFilter();
  }
}

void ConsoleWindow::updateExcludeFilter()
{
  QString text = ui.excludeText->text();

  if (ui.action_RegularExpressions->isChecked()) {
    // There's no natural way to split a single regexp into "committed" and
    // "in progress" pieces, so treat the whole pattern as a preview while
    // the user is typing, and only commit it as an active filter once they
    // press Enter or move on (matches the plain-string behavior below).
    if (editing_exclude_filter_) {
      db_proxy_->setExcludePreviewFilter(text);
    } else {
      db_proxy_->setExcludeRegexpPattern(text);
      db_proxy_->setExcludePreviewFilter(QString());
    }
  } else {
    QString pending;
    QString committedText = text;

    if (editing_exclude_filter_) {
      int cursor = ui.excludeText->cursorPosition();

      // QString::lastIndexOf(ch, -1) means "search from the end", so guard
      // the cursor == 0 case explicitly rather than passing cursor - 1 == -1
      // and getting a match from the wrong end of the string.
      int start = 0;
      if (cursor > 0) {
        int prevSemicolon = text.lastIndexOf(';', cursor - 1);
        start = (prevSemicolon == -1) ? 0 : prevSemicolon + 1;
      }

      int end = text.indexOf(';', cursor);
      if (end == -1) {
        end = text.length();
      }
      pending = text.mid(start, end - start).trimmed();
      committedText.remove(start, end - start);
    }

    QStringList items = committedText.split(";", Qt::SkipEmptyParts);
    QStringList filtered;

    for (int i = 0; i < items.size(); i++) {
      QString x = items[i].trimmed();
      if (!x.isEmpty()) {
        filtered.append(x);
      }
    }

    db_proxy_->setExcludeFilters(filtered);
    db_proxy_->setExcludePreviewFilter(pending);
  }

  updateExcludeLabel();
}

// Slot called when 'Search' text modified, 13 April 2017 VCM
void ConsoleWindow::searchIndex()
{
  updateCurrentIndex(SEARCH);
}
// Slot called when 'Previous' button pushed, 13 April 2017 VCM
void ConsoleWindow::prevIndex()
{
  updateCurrentIndex(PREV);
}
// Slot called when 'Next' button pushed,  13 April 2017 VCM
void ConsoleWindow::nextIndex()
{
  updateCurrentIndex(NEXT);
}

// Search Function sF Definitions:
//   1)search - user modified 'Search' text
//   2)next   - user pressed 'Next' button
//   3)prev   - user pressed 'Previous' button
// Locates and selects the next item based on search criteria, VCM 26 April 2017
void ConsoleWindow::updateCurrentIndex(function sF)
{
  int rowSearchStart = ui.messageList->currentIndex().row();  // retrieve current index
  int increment = 1;  // used for search/next/prev; prev(ious) increment will change to -1
  QString searchText = ui.searchText->text();  // actual text to search for
  searchText = searchText.trimmed();  // remove lead/trailing spaces.
  // next button pushed
  if (sF == NEXT) {
    rowSearchStart++;  // start search row after current.
  } else if (sF == PREV) {
    // Previous button pushed
    rowSearchStart--;  // start search row before current
    increment = -1;  // -1 to move search up instead of down
  } else if (sF == SEARCH) {
    // search text modified
    if (rowSearchStart == -1) {
      rowSearchStart = 0;  // for search, no selection (-1) index change to 0
    }
  } else {
    // should not end up here
    printf("Invalid string passed to ConsoleWindow::nextIndex");
    return;
  }
  // calls getItemIndex in log_database_proxy_m, returns new index
  int newRowIndex = db_proxy_->getItemIndex(searchText, rowSearchStart, increment);
  ui.messageList->clearSelection();  // clear current selection
  if (newRowIndex == -1) {  // indicates no match.
    return;
  }

  QModelIndex index = ui.messageList->model()->index(newRowIndex, 0);  // defines desired index
  ui.messageList->setCurrentIndex(index);  // sets desired index, re-centers screen on new index
  ui.checkFollowNewest->setChecked(false);  // stops scrolling if search found
}


void ConsoleWindow::updateFilterLabel(QLabel * label, const QString & text, bool is_valid)
{
  if (is_valid) {
    label->setText(text);
  } else {
    const QColor color = Theme::messageColors(Theme::isDark()).error;
    label->setText("<font color='" + color.name() + "'>" + text + "</font>");
  }
}

void ConsoleWindow::updateIncludeLabel()
{
  updateFilterLabel(ui.includeLabel, "Include", db_proxy_->isIncludeValid());
}

void ConsoleWindow::updateExcludeLabel()
{
  updateFilterLabel(ui.excludeLabel, "Exclude", db_proxy_->isExcludeValid());
}

void ConsoleWindow::updateHighlightLabel()
{
  updateFilterLabel(ui.highlightLabel, "Highlight", db_proxy_->isHighlightValid());
}

void ConsoleWindow::setFont(const QFont & font)
{
  ui.messageList->setFont(font);
  ui.nodeList->setFont(font);
}

void ConsoleWindow::selectMessageFormat()
{
  bool ok = false;
  QString format = QInputDialog::getText(
    this,
    tr("Message Format"),
    tr(
      "Format string. Supported tokens: {severity} {name} {function_name}\n"
      "{file_name} {line_number} {time} {time_as_nanoseconds}\n"
      "{date_time_with_ms} {message}\n"
      "Use \\n for a new line and \\t for a tab.\n"
      "Leave blank to use the Show Timestamps/logger name/function name\n"
      "options instead."),
    QLineEdit::Normal,
    db_proxy_->outputFormat(),
    &ok);

  // The current format could be from the environment, so only save it if it was changed.
  if (ok && format != db_proxy_->outputFormat()) {
    QSettings settings;
    settings.setValue(SettingsKeys::OUTPUT_FORMAT, format);
    db_proxy_->setOutputFormat(format);
  }
}

void ConsoleWindow::setDebugColor()
{
  chooseButtonColor(SettingsKeys::DEBUG_COLOR, ui.debugColorWidget);
}

void ConsoleWindow::setInfoColor()
{
  chooseButtonColor(SettingsKeys::INFO_COLOR, ui.infoColorWidget);
}

void ConsoleWindow::setWarnColor()
{
  chooseButtonColor(SettingsKeys::WARN_COLOR, ui.warnColorWidget);
}

void ConsoleWindow::setErrorColor()
{
  chooseButtonColor(SettingsKeys::ERROR_COLOR, ui.errorColorWidget);
}

void ConsoleWindow::setFatalColor()
{
  chooseButtonColor(SettingsKeys::FATAL_COLOR, ui.fatalColorWidget);
}

void ConsoleWindow::setHighlightColor()
{
  chooseButtonColor(SettingsKeys::HIGHLIGHT_COLOR, ui.highlightColorWidget);
}

void ConsoleWindow::setNodeColor(const std::string & node, const QColor & color)
{
  db_proxy_->setNodeColor(node, color);

  // Other windows can have saved the colors of other nodes, so only change this one.
  QSettings settings;
  QVariantMap node_colors = settings.value(SettingsKeys::NODE_COLORS).toMap();
  node_colors.insert(QString::fromStdString(node), color);
  settings.setValue(SettingsKeys::NODE_COLORS, node_colors);
}

void ConsoleWindow::clearNodeColor(const std::string & node)
{
  db_proxy_->clearNodeColor(node);

  QSettings settings;
  QVariantMap node_colors = settings.value(SettingsKeys::NODE_COLORS).toMap();
  if (node_colors.remove(QString::fromStdString(node)) > 0) {
    settings.setValue(SettingsKeys::NODE_COLORS, node_colors);
  }
}

void ConsoleWindow::chooseButtonColor(const QString & key, QPushButton * widget)
{
  QColor old_color = getButtonColor(widget);
  QColor color = QColorDialog::getColor(old_color, this);
  if (color.isValid()) {
    updateButtonColor(widget, color);
    // Only colors that the user picked are saved.  One that is readable in the light
    // theme often isn't in the dark one, so each theme has its own.
    QSettings settings;
    settings.setValue(SettingsKeys::forTheme(key, Theme::isDark()), color);
  }
}

QColor ConsoleWindow::getButtonColor(const QPushButton * button) const
{
  QString ss = button->styleSheet();
  QRegularExpression re("background: (#\\w*);");
  QColor old_color;
  QRegularExpressionMatch match = re.match(ss);
  if (match.hasMatch()) {
    old_color = QColor(match.captured(1));
  }
  return old_color;
}

void ConsoleWindow::updateButtonColor(QPushButton * widget, const QColor & color)
{
  // Without the selector, tooltips and dialogs of the button would have this color too.
  widget->setStyleSheet("QPushButton { background: " + color.name() + "; }");
  widget->update();

  if (widget == ui.debugColorWidget) {
    db_proxy_->setDebugColor(color);
  } else if (widget == ui.infoColorWidget) {
    db_proxy_->setInfoColor(color);
  } else if (widget == ui.warnColorWidget) {
    db_proxy_->setWarnColor(color);
  } else if (widget == ui.errorColorWidget) {
    db_proxy_->setErrorColor(color);
  } else if (widget == ui.fatalColorWidget) {
    db_proxy_->setFatalColor(color);
  } else if (widget == ui.highlightColorWidget) {
    db_proxy_->setHighlightColor(color);
  } else {
    qWarning("Unexpected widget passed to ConsoleWindow::updateButtonColor.");
  }
}

void ConsoleWindow::loadColorButtonSetting(
  const QString & key, const QColor & default_color, QPushButton * button)
{
  const QSettings settings;
  const QVariant color = settings.value(SettingsKeys::forTheme(key, Theme::isDark()));
  updateButtonColor(button, color.isValid() ? color.value<QColor>() : default_color);
}

void ConsoleWindow::updateTheme()
{
  const MessageColors colors = Theme::messageColors(Theme::isDark());
  loadColorButtonSetting(SettingsKeys::DEBUG_COLOR, colors.debug, ui.debugColorWidget);
  loadColorButtonSetting(SettingsKeys::INFO_COLOR, colors.info, ui.infoColorWidget);
  loadColorButtonSetting(SettingsKeys::WARN_COLOR, colors.warn, ui.warnColorWidget);
  loadColorButtonSetting(SettingsKeys::ERROR_COLOR, colors.error, ui.errorColorWidget);
  loadColorButtonSetting(SettingsKeys::FATAL_COLOR, colors.fatal, ui.fatalColorWidget);
  loadColorButtonSetting(
    SettingsKeys::HIGHLIGHT_COLOR, colors.highlight, ui.highlightColorWidget);
  db_proxy_->setExcludePreviewColor(colors.exclude_preview);

  updateIncludeLabel();
  updateExcludeLabel();
  updateHighlightLabel();

  const ThemeMode mode = Theme::currentMode();
  ui.action_ThemeSystem->setChecked(mode == ThemeMode::System);
  ui.action_ThemeLight->setChecked(mode == ThemeMode::Light);
  ui.action_ThemeDark->setChecked(mode == ThemeMode::Dark);
}

void ConsoleWindow::toggleAlternateRowColors(bool checked)
{
  ui.messageList->setAlternatingRowColors(checked);

  QSettings settings;
  settings.setValue(SettingsKeys::ALTERNATE_LOG_ROW_COLORS, checked);
}

void ConsoleWindow::loadSettings()
{
  // First, load all the boolean settings...
  loadBooleanSetting(SettingsKeys::DISPLAY_TIMESTAMPS, ui.action_ShowTimestamps);
  loadBooleanSetting(SettingsKeys::ABSOLUTE_TIMESTAMPS, ui.action_AbsoluteTimestamps);
  loadBooleanSetting(SettingsKeys::HUMAN_READABLE_TIME, ui.action_Use_human_readable_time);
  loadBooleanSetting(SettingsKeys::DISPLAY_LOGGER, ui.action_ShowLoggerName);
  loadBooleanSetting(SettingsKeys::DISPLAY_FUNCTION, ui.action_ShowFunctionName);
  loadBooleanSetting(SettingsKeys::USE_REGEXPS, ui.action_RegularExpressions);
  loadBooleanSetting(SettingsKeys::COLORIZE_LOGS, ui.action_ColorizeLogs);
  loadBooleanSetting(SettingsKeys::FOLLOW_NEWEST, ui.checkFollowNewest);

  // The severity level has to be handled a little differently, since they're all combined
  // into a single integer mask under the hood.  First they have to be loaded from the settings,
  // then set in the UI, then the mask has to actually be applied.
  QSettings settings;
  bool displayTimestamp = settings.value(SettingsKeys::DISPLAY_TIMESTAMPS, true).toBool();
  bool showDebug = settings.value(SettingsKeys::SHOW_DEBUG, true).toBool();
  bool showInfo = settings.value(SettingsKeys::SHOW_INFO, true).toBool();
  bool showWarn = settings.value(SettingsKeys::SHOW_WARN, true).toBool();
  bool showError = settings.value(SettingsKeys::SHOW_ERROR, true).toBool();
  bool showFatal = settings.value(SettingsKeys::SHOW_FATAL, true).toBool();
  ui.action_Use_human_readable_time->setEnabled(displayTimestamp);
  ui.checkDebug->setChecked(showDebug);
  ui.checkInfo->setChecked(showInfo);
  ui.checkWarn->setChecked(showWarn);
  ui.checkError->setChecked(showError);
  ui.checkFatal->setChecked(showFatal);
  setSeverityFilter();

  updateTheme();

  QVariantMap nodeColors = settings.value(SettingsKeys::NODE_COLORS).toMap();
  for (auto it = nodeColors.constBegin(); it != nodeColors.constEnd(); ++it) {
    db_proxy_->setNodeColor(it.key().toStdString(), it.value().value<QColor>());
  }

  // RCUTILS_CONSOLE_OUTPUT_FORMAT, if set, takes priority every launch (it's
  // meant to reflect the current shell environment, not a one-time default),
  // so it isn't saved.
  // Otherwise fall back to whatever custom format the user last saved via
  // the Message Format dialog, or the legacy fixed layout if neither is set.
  QString envOutputFormat = QString::fromLocal8Bit(qgetenv("RCUTILS_CONSOLE_OUTPUT_FORMAT"));
  QString outputFormat = envOutputFormat.isEmpty() ?
    settings.value(SettingsKeys::OUTPUT_FORMAT, "").toString() :
    envOutputFormat;
  db_proxy_->setOutputFormat(outputFormat);

  // Finally, load the filter contents.
  QString includeFilter = settings.value(SettingsKeys::INCLUDE_FILTER, "").toString();
  ui.includeText->setText(includeFilter);
  QString excludeFilter = settings.value(SettingsKeys::EXCLUDE_FILTER, "").toString();
  ui.excludeText->setText(excludeFilter);
  QString highlightFilter = settings.value(SettingsKeys::HIGHLIGHT_FILTER, "").toString();
  ui.highlightText->setText(highlightFilter);

  bool alternate_row_colors = settings.value(SettingsKeys::ALTERNATE_LOG_ROW_COLORS, true).toBool();
  ui.messageList->setAlternatingRowColors(alternate_row_colors);
}
}  // namespace swri_console
