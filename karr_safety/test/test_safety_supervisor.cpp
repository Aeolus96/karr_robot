// Tests the supervisor as a lifecycle node in-process: drive its transitions directly, feed fake relay-board
// messages from a second node, and check what reaches /karr_safety/drive_enable. No launch, no hardware.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <thread>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/node_factory.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "class_loader/class_loader.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using State = lifecycle_msgs::msg::State;

class SafetyTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Load the node through its component factory, exactly as a component container would
  void make_supervisor(const std::vector<rclcpp::Parameter> & params = {})
  {
    loader_ = std::make_unique<class_loader::ClassLoader>(KARR_SAFETY_COMPONENT_LIB);
    auto classes = loader_->getAvailableClasses<rclcpp_components::NodeFactory>();
    ASSERT_EQ(classes.size(), 1u);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(classes[0]);
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    wrapper_ = std::make_unique<rclcpp_components::NodeInstanceWrapper>(factory_->create_node_instance(opts));
    sup_ = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(wrapper_->get_node_instance());
    exec_.add_node(sup_->get_node_base_interface());

    probe_ = std::make_shared<rclcpp::Node>("probe");
    exec_.add_node(probe_);
    enable_sub_ = probe_->create_subscription<std_msgs::msg::Bool>(
      "/karr_safety/drive_enable", rclcpp::QoS(1).reliable(), [this](const std_msgs::msg::Bool & m) {
        last_enable_ = m.data;
        ++n_enable_;
      });
    estop_pub_ = probe_->create_publisher<std_msgs::msg::Bool>("/relay_board/estop", rclcpp::SensorDataQoS());
    hb_pub_ = probe_->create_publisher<std_msgs::msg::UInt32>("/relay_board/heartbeat", rclcpp::SensorDataQoS());
    reset_ = probe_->create_client<std_srvs::srv::Trigger>("/karr_safety/reset");
  }

  void TearDown() override
  {
    exec_.remove_node(probe_);
    if (sup_) exec_.remove_node(sup_->get_node_base_interface());
    sup_.reset();
    wrapper_.reset();
  }

  void spin_for(std::chrono::milliseconds d)
  {
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end) exec_.spin_some(10ms);
  }

  void board(bool estop)
  {
    std_msgs::msg::Bool e;
    e.data = estop;
    std_msgs::msg::UInt32 h;
    h.data = 1;
    estop_pub_->publish(e);
    hb_pub_->publish(h);
  }

  std::optional<bool> call_reset()
  {
    if (!reset_->wait_for_service(1s)) return std::nullopt;
    auto fut = reset_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    exec_.spin_until_future_complete(fut, 2s);
    return fut.get()->success;
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  std::unique_ptr<rclcpp_components::NodeInstanceWrapper> wrapper_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr sup_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr hb_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_;
  std::optional<bool> last_enable_;
  int n_enable_ = 0;
};

TEST_F(SafetyTest, SilentUntilActive)
{
  make_supervisor();
  spin_for(300ms);
  EXPECT_EQ(n_enable_, 0);                                    // unconfigured: no publisher at all
  ASSERT_EQ(sup_->configure().id(), State::PRIMARY_STATE_INACTIVE);
  spin_for(300ms);
  EXPECT_EQ(n_enable_, 0);                                    // inactive: lifecycle publisher drops messages
}

TEST_F(SafetyTest, StartsStoppedThenReArms)
{
  make_supervisor();
  sup_->configure();
  ASSERT_EQ(sup_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  spin_for(300ms);
  ASSERT_TRUE(last_enable_.has_value());
  EXPECT_FALSE(*last_enable_);                                // no board yet
  EXPECT_EQ(call_reset(), false);                             // can't re-arm without the board

  for (int i = 0; i < 3; ++i) { board(false); spin_for(100ms); }
  EXPECT_FALSE(*last_enable_);                                // board fine, but manual re-arm needed
  EXPECT_EQ(call_reset(), true);
  spin_for(200ms);
  EXPECT_TRUE(*last_enable_);
}

TEST_F(SafetyTest, EstopLatches)
{
  make_supervisor();
  sup_->configure();
  sup_->activate();
  for (int i = 0; i < 3; ++i) { board(false); spin_for(100ms); }
  call_reset();
  spin_for(200ms);
  ASSERT_TRUE(*last_enable_);

  board(true);
  spin_for(200ms);
  EXPECT_FALSE(*last_enable_);
  EXPECT_EQ(call_reset(), false);                             // e-stop still engaged
  board(false);
  spin_for(200ms);
  EXPECT_FALSE(*last_enable_);                                // cleared but latched until reset
}

TEST_F(SafetyTest, DeactivateSendsFinalStop)
{
  make_supervisor({rclcpp::Parameter("require_relay_board", false)});
  sup_->configure();
  sup_->activate();
  spin_for(200ms);
  ASSERT_TRUE(*last_enable_);                                 // bench mode: enabled at once
  ASSERT_EQ(sup_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  spin_for(100ms);
  EXPECT_FALSE(*last_enable_);
  const int n = n_enable_;
  spin_for(300ms);
  EXPECT_EQ(n_enable_, n);                                    // and then silence
}

TEST_F(SafetyTest, BadParameterFailsConfigure)
{
  make_supervisor({rclcpp::Parameter("rearm", "sometimes")});
  EXPECT_EQ(sup_->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(SafetyTest, AutostartActivatesItself)
{
  make_supervisor({rclcpp::Parameter("autostart", true)});
  spin_for(300ms);
  EXPECT_EQ(sup_->get_current_state().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(last_enable_.has_value());
  EXPECT_FALSE(*last_enable_);                                // active, but no board: stopped
}
