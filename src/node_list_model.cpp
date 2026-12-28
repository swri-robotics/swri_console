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


#include "swri_console/node_list_model.hpp"

#include <QString>
#include <Qt>
#include <QVariant>

#include <algorithm>
#include <cstdio>
#include <utility>

#include "swri_console/log_database.hpp"

namespace swri_console
{
NodeListModel::NodeListModel(LogDatabase * db)
: db_(db)
{
  QObject::connect(
    db_, SIGNAL(databaseCleared()),
    this, SLOT(handleDatabaseCleared()));
  QObject::connect(
    db_, SIGNAL(messagesAdded()),
    this, SLOT(handleMessagesAdded()));
  // The database can already have messages, and more might never arrive.
  handleMessagesAdded();
}

int NodeListModel::rowCount(const QModelIndex & parent) const
{
  return ordering_.size();
}

std::string NodeListModel::nodeName(const QModelIndex & index) const
{
  if (index.parent().isValid() ||
    static_cast<size_t>(index.row()) >= ordering_.size())
  {
    return "";
  }

  return ordering_[index.row()];
}

QVariant NodeListModel::data(const QModelIndex & index, int role) const
{
  if (index.parent().isValid() ||
    static_cast<size_t>(index.row()) >= ordering_.size())
  {
    return QVariant();
  }

  std::string name = ordering_[index.row()];

  if (role == Qt::DisplayRole) {
    char buffer[1023];
    snprintf(
      buffer, sizeof(buffer), "%s (%lu)",
      name.c_str(),
      data_.find(name)->second);
    return QVariant(QString(buffer));
  }

  return QVariant();
}

void NodeListModel::clear()
{
  if (ordering_.empty()) {
    return;
  }
  beginRemoveRows(
    QModelIndex(), 0,
    static_cast<int>(ordering_.size()) - 1);
  data_.clear();
  ordering_.clear();
  endRemoveRows();
}

void NodeListModel::handleDatabaseCleared()
{
  // When the database is cleared, we reset all of the counts to zero
  // instead of deleting them from the list.  This allows a user to
  // clear out the logs while retaining their node selection so that
  // they can easily reset the data without having to choose the
  // selection again.
  std::map<std::string, size_t>::iterator iter;
  for (iter = data_.begin(); iter != data_.end(); ++iter) {
    (*iter).second = 0;
  }

  Q_EMIT dataChanged(
    index(0),
    index(static_cast<int>(data_.size()) - 1));
}

void NodeListModel::handleMessagesAdded()
{
  const std::map<std::string, size_t> & msg_counts = db_->messageCounts();

  for (const auto & msg_count : msg_counts) {
    if (!data_.count(msg_count.first)) {
      // The list can have nodes that aren't in the database, because they're kept
      // after it's cleared.
      const auto position =
        std::lower_bound(ordering_.begin(), ordering_.end(), msg_count.first);
      const int row = static_cast<int>(position - ordering_.begin());
      beginInsertRows(QModelIndex(), row, row);
      data_[msg_count.first] = msg_count.second;
      ordering_.insert(position, msg_count.first);
      endInsertRows();
    } else {
      data_[msg_count.first] = msg_count.second;
    }
  }

  Q_EMIT dataChanged(
    index(0),
    index(static_cast<int>(ordering_.size()) - 1));
}
}  // namespace swri_console
