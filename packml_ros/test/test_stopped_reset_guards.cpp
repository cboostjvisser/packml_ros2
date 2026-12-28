// Copyright (c) 2026 PackML ROS2 Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "packml_ros/packml_ros-new.hpp"
#include "test_helpers.hpp"

namespace {
using namespace std::chrono_literals;
using packml_ros_test::wait_until;
using State = packml_sm::State;
using Change = packml_msgs::srv::StateChange;
using Req = Change::Request;
using Status = packml_msgs::msg::Status;

constexpr auto kDiscovery = 5s;
constexpr int kHeartbeatMs = 100;
constexpr size_t kHistory = 32;

class DeferredTransitionModule : public PackmlNodeInterface
{
public:
  explicit DeferredTransitionModule(rclcpp::Node::SharedPtr node) {init(node);}

  packml_ros_test::PendingCompletion pending;
  std::atomic<State> deferred_state{State::UNDEFINED};

private:
  bool on_state_trans_req(State) override {return true;}
  bool on_mode_trans_req(packml_sm::ModeType) override {return true;}
  void on_status_changed() override {}

  bool defers_completion(State state) override
  {
    return state == State::CLEARING || state == State::STOPPING || state == State::STOPPED;
  }

  void on_deferred_work(State state, packml_ros::DeferredCompletion completion) override
  {
    if (deferred_state.load() == state) {
      pending.accept(completion);
    } else {
      completion.report(true);
    }
  }
};

class StoppedResetGuards : public ::testing::Test
{
protected:
  std::mutex observations_mutex_;
  std::vector<State> states_;
  rclcpp::Node::SharedPtr manager_node_, module_node_;
  std::unique_ptr<DeferredTransitionModule> module_;
  std::unique_ptr<SMNode_new> manager_;
  rclcpp::Subscription<Status>::SharedPtr status_;
  rclcpp::Client<Change>::SharedPtr client_;
  std::unique_ptr<packml_ros_test::SpinHelper> module_spin_, manager_spin_;

  void SetUp() override
  {
    const auto name = packml_ros_test::unique_node_name("guard_module");
    module_node_ = rclcpp::Node::make_shared(name);
    module_node_->declare_parameter(packml_ros::kParamHeartbeatIntervalMs, kHeartbeatMs);
    module_ = std::make_unique<DeferredTransitionModule>(module_node_);
    module_spin_ = std::make_unique<packml_ros_test::SpinHelper>(module_node_);

    manager_node_ = rclcpp::Node::make_shared(packml_ros_test::unique_node_name("guard_manager"));
    manager_node_->declare_parameter(packml_ros::kParamNodeNames, std::vector<std::string>{name});
    manager_node_->declare_parameter(
      packml_ros::kParamRequiredNodes, std::vector<std::string>{name});
    const auto qos = rclcpp::QoS(kHistory).transient_local().reliable();
    status_ = manager_node_->create_subscription<Status>(
      packml_ros::kStatusTopic, qos, [this](const Status & status) {
        std::lock_guard<std::mutex> lock(observations_mutex_);
        states_.push_back(static_cast<State>(status.state.val));
      });
    manager_ = std::make_unique<SMNode_new>(manager_node_);
    client_ = manager_node_->create_client<Change>("~/" + std::string(packml_ros::kChangeStateService));
    manager_spin_ = std::make_unique<packml_ros_test::SpinHelper>(manager_node_);

    ASSERT_TRUE(client_->wait_for_service(kDiscovery));
    ASSERT_GE(packml_ros_test::wait_for_healthy_heartbeats(manager_node_, name), 2);
    ASSERT_TRUE(wait_until([this] {return latest_state() == State::STOPPED;}, kDiscovery));
  }

  void TearDown() override
  {
    const auto held = module_->deferred_state.exchange(State::UNDEFINED);
    if (held != State::UNDEFINED) {
      module_->pending.report(held, true, 0, "", 200ms);
    }
    manager_spin_.reset();
    module_spin_.reset();
    manager_.reset();
    module_.reset();
  }

  State latest_state()
  {
    std::lock_guard<std::mutex> lock(observations_mutex_);
    return states_.empty() ? State::UNDEFINED : states_.back();
  }

  Change::Response send(int8_t command)
  {
    const auto response = packml_ros_test::send_state_change(client_, command);
    EXPECT_NE(response, nullptr);
    return response ? *response : Change::Response{};
  }
};

TEST_F(StoppedResetGuards, ResetFromAbortedIsRejected)
{
  ASSERT_TRUE(send(Req::ABORT).success);
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::ABORTED;}, kDiscovery));

  const auto res = send(Req::RESET);
  EXPECT_FALSE(res.success);
  EXPECT_EQ(latest_state(), State::ABORTED);
}

TEST_F(StoppedResetGuards, ClearingRefusesResetBeforeStopped)
{
  ASSERT_TRUE(send(Req::ABORT).success);
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::ABORTED;}, kDiscovery));

  module_->deferred_state.store(State::CLEARING);
  ASSERT_TRUE(send(Req::CLEAR).success);
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::CLEARING;}, kDiscovery));
  ASSERT_TRUE(module_->pending.wait_for_accept(State::CLEARING, kDiscovery));

  const auto res = send(Req::RESET);
  EXPECT_FALSE(res.success);
  EXPECT_NE(res.message.find("CLEARING"), std::string::npos);

  module_->deferred_state.store(State::UNDEFINED);
  ASSERT_TRUE(module_->pending.report(State::CLEARING, true));
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::STOPPED;}, kDiscovery));
}

TEST_F(StoppedResetGuards, StoppingRefusesResetBeforeStopped)
{
  ASSERT_TRUE(wait_until([this] {return send(Req::RESET).success;}, kDiscovery));
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::IDLE;}, kDiscovery));

  module_->deferred_state.store(State::STOPPING);
  ASSERT_TRUE(send(Req::STOP).success);
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::STOPPING;}, kDiscovery));
  ASSERT_TRUE(module_->pending.wait_for_accept(State::STOPPING, kDiscovery));

  const auto res = send(Req::RESET);
  EXPECT_FALSE(res.success);
  EXPECT_NE(res.message.find("STOPPING"), std::string::npos);

  module_->deferred_state.store(State::UNDEFINED);
  ASSERT_TRUE(module_->pending.report(State::STOPPING, true));
  ASSERT_TRUE(wait_until([this] {return latest_state() == State::STOPPED;}, kDiscovery));
}

}  // namespace
