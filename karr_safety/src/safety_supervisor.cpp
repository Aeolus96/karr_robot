// K.A.R.R. safety supervisor: the one place that decides whether the drive may move.
//
// Subscribes  /relay_board/estop      std_msgs/Bool    (karr-safety-core, 1 Hz, best effort) true = stop
//             /relay_board/heartbeat  std_msgs/UInt32  (karr-safety-core, 1 Hz) stale = board or micro-ROS agent lost
// Publishes   /karr_safety/drive_enable  std_msgs/Bool at 20 Hz. karr_drive (require_drive_enable: true) holds the
//             wheels at zero speed unless it gets a fresh `true`.
//             /diagnostics  diagnostic_msgs/DiagnosticArray at 1 Hz: state + every active reason
// Service     /karr_safety/reset  std_srvs/Trigger: re-arm after a stop, once all reasons have cleared
//
// Latching: any stop reason drops drive_enable at once and keeps it false until the reasons clear AND someone calls
// reset (rearm: manual), or as soon as they clear (rearm: auto). Starts stopped.
//
// Lifecycle (managed node): unconfigured -> configure (read parameters, create interfaces) -> activate (start
// publishing) -> deactivate (publish one final `false`, go quiet) -> cleanup. Only an ACTIVE supervisor can enable the
// drive; in every other state nothing is published and karr_drive's enable timeout stops the robot (fail-safe).
// Component: karr_safety::SafetySupervisor, loadable into a component container next to karr_drive.
//
// This is a software layer on top of the hardware ones (relay board, motor watchdogs), not a replacement:
// the relay board publishes its e-stop state at 1 Hz, so this can lag a real stop by up to ~1 s.
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace karr_safety
{
using namespace std::chrono_literals;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SafetySupervisor : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit SafetySupervisor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : LifecycleNode("karr_safety", options)
  {
    // Declared here so they can be inspected/set before configure; read in on_configure
    declare_parameter("require_relay_board", true);
    declare_parameter("heartbeat_timeout", 2.5);  // s (board publishes at 1 Hz)
    declare_parameter("estop_timeout", 2.5);      // s without an estop message = unknown = stop
    declare_parameter("rearm", "manual");         // manual | auto
    // autostart: configure + activate itself once spinning. (launch_ros's ComposableLifecycleNode autostart races
    // the container load on Jazzy and left the node unconfigured on the robot.) Without it, drive the transitions
    // with `ros2 lifecycle set /karr_safety configure|activate`.
    if (declare_parameter("autostart", false)) {
      startup_timer_ = create_wall_timer(0ms, [this]() {
        startup_timer_->cancel();
        if (configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
          activate();
        }
      });
    }
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    require_board_ = get_parameter("require_relay_board").as_bool();
    heartbeat_timeout_ = get_parameter("heartbeat_timeout").as_double();
    estop_timeout_ = get_parameter("estop_timeout").as_double();
    const auto rearm = get_parameter("rearm").as_string();
    if (rearm != "manual" && rearm != "auto") {
      RCLCPP_ERROR(get_logger(), "rearm must be 'manual' or 'auto', got '%s'", rearm.c_str());
      return CallbackReturn::FAILURE;  // stays unconfigured
    }
    auto_rearm_ = rearm == "auto";

    const auto sensor_qos = rclcpp::SensorDataQoS();  // matches the board's best-effort publishers
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/relay_board/estop", sensor_qos, [this](const std_msgs::msg::Bool & m) {
        estop_ = m.data;
        last_estop_ = now();
      });
    hb_sub_ = create_subscription<std_msgs::msg::UInt32>(
      "/relay_board/heartbeat", sensor_qos, [this](const std_msgs::msg::UInt32 & m) {
        board_uptime_ = m.data;
        last_hb_ = now();
      });
    // Lifecycle publishers drop messages unless the node is active
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/karr_safety/drive_enable", rclcpp::QoS(1).reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/karr_safety/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        on_reset(*res);
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    LifecycleNode::on_activate(state);  // activates the lifecycle publishers
    latched_ = require_board_;          // bench mode (no relay board): nothing to wait for
    timer_ = create_wall_timer(50ms, [this]() { step(); });
    diag_timer_ = create_wall_timer(1s, [this]() { publish_diagnostics(); });
    RCLCPP_INFO(get_logger(), "Active, %s (rearm: %s)", latched_ ? "STOPPED" : "drive enabled (no relay board)",
                auto_rearm_ ? "auto" : "manual");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    timer_.reset();
    diag_timer_.reset();
    std_msgs::msg::Bool off;
    off.data = false;
    enable_pub_->publish(off);  // last word before going quiet: stop
    LifecycleNode::on_deactivate(state);
    RCLCPP_WARN(get_logger(), "Deactivated: drive disabled");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    estop_sub_.reset();
    hb_sub_.reset();
    enable_pub_.reset();
    diag_pub_.reset();
    reset_srv_.reset();
    last_estop_.reset();
    last_hb_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
  {
    if (enable_pub_ && enable_pub_->is_activated()) {
      on_deactivate(state);
    }
    return CallbackReturn::SUCCESS;
  }

private:
  std::vector<std::string> reasons() const
  {
    std::vector<std::string> r;
    if (!require_board_) return r;
    const auto t = now();
    if (!last_hb_ || (t - *last_hb_).seconds() > heartbeat_timeout_) {
      r.push_back("relay board heartbeat lost (board off, network, or micro_ros_agent not running)");
    }
    if (!last_estop_ || (t - *last_estop_).seconds() > estop_timeout_) {
      r.push_back("no e-stop state from relay board");
    } else if (estop_) {
      r.push_back("relay board e-stop / RC stop engaged");
    }
    return r;
  }

  static std::string join(const std::vector<std::string> & v)
  {
    std::string s;
    for (const auto & x : v) s += (s.empty() ? "" : "; ") + x;
    return s;
  }

  void on_reset(std_srvs::srv::Trigger::Response & res)
  {
    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      res.success = false;
      res.message = "karr_safety is not active";
      return;
    }
    const auto r = reasons();
    if (!r.empty()) {
      res.success = false;
      res.message = "still stopped: " + join(r);
      return;
    }
    latched_ = false;
    res.success = true;
    res.message = "re-armed";
    RCLCPP_WARN(get_logger(), "Re-armed: drive enabled");
  }

  void step()
  {
    const auto r = reasons();
    if (!r.empty() && !latched_) {
      latched_ = true;
      RCLCPP_ERROR(get_logger(), "STOP: %s", join(r).c_str());
    }
    if (r.empty() && latched_ && auto_rearm_) {
      latched_ = false;
      RCLCPP_WARN(get_logger(), "All stop reasons cleared: drive enabled (rearm: auto)");
    }
    std_msgs::msg::Bool msg;
    msg.data = !latched_;
    enable_pub_->publish(msg);
  }

  void publish_diagnostics()
  {
    const auto r = reasons();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "karr_safety: drive";
    s.hardware_id = "karr";
    if (!latched_) {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      s.message = "drive enabled";
    } else if (r.empty()) {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      s.message = "stopped, ready to re-arm (call /karr_safety/reset)";
    } else {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      s.message = "stopped: " + join(r);
    }
    auto kv = [&](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue p;
      p.key = k;
      p.value = v;
      s.values.push_back(p);
    };
    kv("estop", last_estop_ ? (estop_ ? "engaged" : "clear") : "unknown");
    kv("board_uptime_s", last_hb_ ? std::to_string(board_uptime_) : "unknown");
    kv("rearm", auto_rearm_ ? "auto" : "manual");
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    a.status.push_back(s);
    diag_pub_->publish(a);
  }

  bool require_board_{true}, auto_rearm_{false};
  double heartbeat_timeout_{2.5}, estop_timeout_{2.5};
  bool latched_{true};
  bool estop_{true};
  uint32_t board_uptime_{0};
  std::optional<rclcpp::Time> last_estop_, last_hb_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr hb_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_, diag_timer_, startup_timer_;
};

}  // namespace karr_safety

RCLCPP_COMPONENTS_REGISTER_NODE(karr_safety::SafetySupervisor)
