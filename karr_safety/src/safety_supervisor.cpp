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
// This is a software layer on top of the hardware ones (relay board, motor watchdogs), not a replacement:
// the relay board publishes its e-stop state at 1 Hz, so this can lag a real stop by up to ~1 s.
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace karr_safety
{
using namespace std::chrono_literals;

class SafetySupervisor : public rclcpp::Node
{
public:
  SafetySupervisor()
  : Node("karr_safety")
  {
    require_board_ = declare_parameter("require_relay_board", true);
    heartbeat_timeout_ = declare_parameter("heartbeat_timeout", 2.5);  // s (board publishes at 1 Hz)
    estop_timeout_ = declare_parameter("estop_timeout", 2.5);          // s without an estop message = unknown
    auto_rearm_ = declare_parameter("rearm", "manual") == "auto";
    latched_ = require_board_;  // bench mode (no relay board): nothing to wait for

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
    enable_pub_ = create_publisher<std_msgs::msg::Bool>("/karr_safety/drive_enable", rclcpp::QoS(1).reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/karr_safety/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        const auto r = reasons();
        if (!r.empty()) {
          res->success = false;
          res->message = "still stopped: " + join(r);
        } else {
          latched_ = false;
          res->success = true;
          res->message = "re-armed";
          RCLCPP_WARN(get_logger(), "Re-armed: drive enabled");
        }
        return;
      });
    timer_ = create_wall_timer(50ms, [this]() { step(); });
    diag_timer_ = create_wall_timer(1s, [this]() { publish_diagnostics(); });
    RCLCPP_INFO(get_logger(), "Started STOPPED (rearm: %s). Re-arm: ros2 service call /karr_safety/reset "
                "std_srvs/srv/Trigger", auto_rearm_ ? "auto" : "manual");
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

  bool require_board_, auto_rearm_;
  double heartbeat_timeout_, estop_timeout_;
  bool latched_{true};
  bool estop_{true};
  uint32_t board_uptime_{0};
  std::optional<rclcpp::Time> last_estop_, last_hb_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr hb_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_, diag_timer_;
};

}  // namespace karr_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<karr_safety::SafetySupervisor>());
  rclcpp::shutdown();
  return 0;
}
