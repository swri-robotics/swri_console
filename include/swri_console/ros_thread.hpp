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


#ifndef SWRI_CONSOLE__ROS_THREAD_HPP_
#define SWRI_CONSOLE__ROS_THREAD_HPP_

#include <QObject>
#include <QThread>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

namespace swri_console
{
class RosThread : public QThread
{
  Q_OBJECT

public:
  RosThread(int argc, char ** argv);
  /*
   * Waits until the thread has exited, and shuts down ROS.
   */
  void shutdown();

Q_SIGNALS:
  /**
   * Emitted every time we are successfully connected to or disconnected from ROS.
   */
  void connected(bool);
  /**
   * Emitted with every batch of log messages drained from the ROS subscription queue
   * in a single spin.  This can be emitted multiple times per spin of the ROS core;
   * wait until spun() is emitted to do any processing on them.
   */
  void logReceived(std::vector<rcl_interfaces::msg::Log::ConstSharedPtr> msgs);
  /**
   * Emitted after every time ros::spinOnce() completes.
   */
  void spun();

protected:
  void run() override;

private:
  void startRos();
  void stopRos();

  using Log = rcl_interfaces::msg::Log;
  /// Identifies the publisher of a message.
  using PublisherId = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
  using MessageFunction = std::function<void (Log::ConstSharedPtr, const PublisherId &)>;

  /// Receives messages from ROS, and passes them on.
  void spin();
  /// Subscribes to publishers that rosout_sub_ can't receive messages from, if there are any.
  void updateOtherSubscription();
  /// Calls a function for a message, and for the ones after it in a subscription's queue.
  void takeMessages(
    rclcpp::Subscription<Log> & subscription, Log::ConstSharedPtr msg,
    const rclcpp::MessageInfo & info, const MessageFunction & function);

  bool is_connected_;
  std::atomic<bool> is_running_;

  rclcpp::Node::SharedPtr nh_;
  /// Receives messages from publishers with the normal QoS of /rosout.  This includes the
  /// ones that were sent just before we connected.
  rclcpp::Subscription<Log>::SharedPtr rosout_sub_;
  /// Receives messages from all publishers, or null if they all have the normal QoS.
  rclcpp::Subscription<Log>::SharedPtr other_sub_;
  /// The publishers that rosout_sub_ received messages from while other_sub_ existed.
  std::set<PublisherId> rosout_publishers_;
  /// The messages that other_sub_ received during the last spin.
  std::vector<std::pair<PublisherId, Log::ConstSharedPtr>> other_messages_;
  int spin_count_ = 0;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};
}  // namespace swri_console

#endif  // SWRI_CONSOLE__ROS_THREAD_HPP_
