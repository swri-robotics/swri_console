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


#include "swri_console/ros_thread.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <sstream>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>

namespace swri_console
{
namespace
{
const char ROSOUT_TOPIC[] = "/rosout";

// Any messages that don't fit in the queue before the next spin are lost.  The
// default of 1000 for RosoutQoS isn't enough if many nodes start or log a lot at
// the same time.
constexpr size_t QUEUE_SIZE = 10000;
}  // namespace

RosThread::RosThread(int argc, char ** argv)
: is_connected_(false),
  is_running_(true)
{
  // The signal handlers of rclcpp shut ROS down on another thread, even while this one is
  // connecting to it.  That throws exceptions, and can crash the middleware.
  // UnixSignalHandler already quits the program for the same signals.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
}

void RosThread::run()
{
  while (is_running_) {
    bool is_initialized = rclcpp::ok();

    if (!is_connected_ && is_initialized) {
      startRos();
    } else if (is_connected_ && !is_initialized) {
      stopRos();
    } else if (is_connected_ && is_initialized) {
      spin();
      Q_EMIT spun();
    }
    msleep(50);
  }
}


void RosThread::shutdown()
{
  is_running_ = false;
  // ROS can't be shut down while the thread is using it.
  wait();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

void RosThread::startRos()
{
  is_connected_ = true;

  // ROS 2 Dashing doesn't support making an anonymous name as an init option,
  // so we manually make it anonymous.  This is the same way ros::init does
  // it in ROS 1.
  std::stringstream name;
  name << "swri_console_" << rclcpp::Clock().now().nanoseconds();

  nh_ = rclcpp::Node::make_shared(name.str());

  rosout_sub_ = nh_->create_subscription<Log>(
    ROSOUT_TOPIC, rclcpp::RosoutQoS(rclcpp::KeepLast(QUEUE_SIZE)),
    [this](Log::ConstSharedPtr first, const rclcpp::MessageInfo & info) {
      // Emit all of the messages that are already in the queue as a single batch.
      // This avoids posting one cross-thread queued signal per log message.
      std::vector<Log::ConstSharedPtr> msgs;
      takeMessages(
        *rosout_sub_, std::move(first), info,
        [&](Log::ConstSharedPtr msg, const PublisherId & publisher) {
          msgs.push_back(std::move(msg));
          if (other_sub_) {
            rosout_publishers_.insert(publisher);
          }
        });
      Q_EMIT logReceived(std::move(msgs));
    });

  executor_->add_node(nh_);

  Q_EMIT connected(true);
}

void RosThread::stopRos()
{
  if (nh_) {
    executor_->remove_node(nh_);
  }
  rclcpp::shutdown();
  is_connected_ = false;
  Q_EMIT connected(false);
}

void RosThread::spin()
{
  // If rosout_sub_ also receives messages from a publisher, the ones from other_sub_ are
  // duplicates.  It can receive them slightly later, so only decide that after another spin.
  std::vector<std::pair<PublisherId, Log::ConstSharedPtr>> last_messages;
  last_messages.swap(other_messages_);
  executor_->spin_some();

  std::vector<Log::ConstSharedPtr> msgs;
  for (auto & message : last_messages) {
    if (rosout_publishers_.count(message.first) == 0) {
      msgs.push_back(std::move(message.second));
    }
  }
  if (!msgs.empty()) {
    Q_EMIT logReceived(std::move(msgs));
  }

  // Check for new publishers about twice per second.
  if (spin_count_++ % 10 == 0) {
    updateOtherSubscription();
  }
}

void RosThread::updateOtherSubscription()
{
  bool is_needed = false;
  bool is_reliable = true;
  for (const auto & publisher : nh_->get_publishers_info_by_topic(ROSOUT_TOPIC)) {
    const rclcpp::QoS & qos = publisher.qos_profile();
    const bool is_best_effort = qos.reliability() == rclcpp::ReliabilityPolicy::BestEffort;
    if (is_best_effort || qos.durability() == rclcpp::DurabilityPolicy::Volatile) {
      is_needed = true;
    }
    if (is_best_effort) {
      is_reliable = false;
    }
  }

  if (!is_needed) {
    other_sub_.reset();
    return;
  }

  rclcpp::QoS qos{rclcpp::KeepLast(QUEUE_SIZE)};
  qos.durability_volatile();
  if (is_reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  if (other_sub_ && other_sub_->get_actual_qos().reliability() == qos.reliability()) {
    return;
  }
  other_sub_ = nh_->create_subscription<Log>(
    ROSOUT_TOPIC, qos,
    [this](Log::ConstSharedPtr first, const rclcpp::MessageInfo & info) {
      takeMessages(
        *other_sub_, std::move(first), info,
        [this](Log::ConstSharedPtr msg, const PublisherId & publisher) {
          other_messages_.emplace_back(publisher, std::move(msg));
        });
    });
}

void RosThread::takeMessages(
  rclcpp::Subscription<Log> & subscription, Log::ConstSharedPtr msg,
  const rclcpp::MessageInfo & info, const MessageFunction & function)
{
  const auto publisher = [](const rclcpp::MessageInfo & message_info) {
      PublisherId id;
      const auto & data = message_info.get_rmw_message_info().publisher_gid.data;
      std::copy(std::begin(data), std::end(data), id.begin());
      return id;
    };
  function(std::move(msg), publisher(info));

  // Stop after a full queue.  Otherwise, this would never end if messages arrived faster
  // than they can be read.
  for (size_t i = 1; i < QUEUE_SIZE; i++) {
    auto next = std::make_shared<Log>();
    rclcpp::MessageInfo next_info;
    if (!subscription.take(*next, next_info)) {
      break;
    }
    function(std::move(next), publisher(next_info));
  }
}
}  // namespace swri_console
