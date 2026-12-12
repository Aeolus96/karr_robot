// K.A.R.R. drive node: cmd_vel -> steering angles + wheel speeds, and joint states -> wheel odometry.
//
// Subscribes  cmd_vel (geometry_msgs/Twist, or TwistStamped with use_stamped:=true; linear.x and angular.z used),
//             joint_states
//             /karr_safety/drive_enable (std_msgs/Bool) when require_drive_enable is true (real robot)
// Publishes   <steering_controller>/commands, <wheel_controller>/commands (std_msgs/Float64MultiArray, ros2_control
//             forward command controllers), odom (nav_msgs/Odometry), TF odom -> base_footprint (publish_tf),
//             cmd_vel_limited (geometry_msgs/Twist: the command after the speed/turn limits, for debugging)
//
// cmd_vel -> limits (limits.hpp: speed, acceleration, turn radius vs speed, swing turns) -> kinematics
// (kinematics.hpp) -> motors. Wheels slow down while the steering motors lag behind their targets.
//
// Change the steering mode while stopped:  ros2 param set /karr_drive steering_mode four_wheel
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "karr_control/kinematics.hpp"
#include "karr_control/limits.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace karr_control
{

class DriveNode : public rclcpp::Node
{
public:
  explicit DriveNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("karr_drive", options)
  {
    const auto mode_name = declare_parameter("steering_mode", "front");   // front | four_wheel
    const auto names = declare_parameter("modules", std::vector<std::string>{"fl", "fr", "bl", "br"});
    const auto mx = declare_parameter("module_x", std::vector<double>{0.3556, 0.3556, -0.3556, -0.3556});
    const auto my = declare_parameter("module_y", std::vector<double>{0.2286, -0.2286, 0.2286, -0.2286});
    const auto steered = declare_parameter("steered_modules", std::vector<std::string>{"fl", "fr", "bl", "br"});
    radius_ = declare_parameter("wheel_radius", 0.1225);
    max_wheel_speed_ = declare_parameter("max_wheel_speed", 21.9);        // rad/s
    steer_limit_ = declare_parameter("steering_limit", 1.5708);           // rad
    timeout_ = declare_parameter("cmd_timeout", 0.5);                     // s without cmd_vel -> stop
    const double rate = declare_parameter("rate", 50.0);                  // Hz
    const bool stamped = declare_parameter("use_stamped", false);
    const bool publish_tf = declare_parameter("publish_tf", true);
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    const auto steer_ctrl = declare_parameter("steering_controller", "steering_controller");
    const auto wheel_ctrl = declare_parameter("wheel_controller", "wheel_controller");
    // Real robot: wheels held at zero unless karr_safety sent drive_enable=true within enable_timeout
    require_enable_ = declare_parameter("require_drive_enable", false);
    enable_timeout_ = declare_parameter("enable_timeout", 0.5);  // s (karr_safety publishes at 20 Hz)

    Limits d;
    Limits lim;
    lim.max_speed = declare_parameter("limits.max_speed", d.max_speed);
    lim.max_reverse_speed = declare_parameter("limits.max_reverse_speed", d.max_reverse_speed);
    lim.max_accel = declare_parameter("limits.max_accel", d.max_accel);
    lim.max_decel = declare_parameter("limits.max_decel", d.max_decel);
    lim.max_angular_speed = declare_parameter("limits.max_angular_speed", d.max_angular_speed);
    lim.max_angular_accel = declare_parameter("limits.max_angular_accel", d.max_angular_accel);
    lim.max_lateral_accel = declare_parameter("limits.max_lateral_accel", d.max_lateral_accel);
    lim.min_turn_radius = declare_parameter("limits.min_turn_radius", d.min_turn_radius);
    lim.max_curvature_rate = declare_parameter("limits.max_curvature_rate", d.max_curvature_rate);
    lim.swing_speed_threshold = declare_parameter("limits.swing_speed_threshold", d.swing_speed_threshold);
    lim.allow_swing_turn = declare_parameter("limits.allow_swing_turn", d.allow_swing_turn);
    limiter_ = CommandLimiter(lim);
    align_full_ = declare_parameter("steering_alignment.full_speed_below", 0.1);  // rad: full speed below this
    align_stop_ = declare_parameter("steering_alignment.stop_above", 0.5);        // rad: wheels stopped above this
    mode_switch_max_ = declare_parameter("mode_switch_max_speed", 0.05);  // m/s or rad/s

    if (names.size() != mx.size() || names.size() != my.size()) {
      throw std::invalid_argument("modules, module_x and module_y must have the same length");
    }
    for (size_t i = 0; i < names.size(); ++i) {
      modules_.push_back({names[i], mx[i], my[i]});
      wheel_joints_.push_back(names[i] + "_wheel");
      steer_joints_.push_back(names[i] + "_steering");
    }
    for (const auto & s : steered) {
      const auto it = std::find(names.begin(), names.end(), s);
      if (it == names.end()) {throw std::invalid_argument("steered module '" + s + "' is not in modules");}
      steered_idx_.push_back(static_cast<size_t>(it - names.begin()));
    }
    std::string why;
    auto m = check_mode(mode_name, why);
    if (!m) {throw std::invalid_argument(why);}
    mode_ = *m;
    mode_name_ = mode_name;
    angles_.assign(modules_.size(), 0.0);
    // Steering trim (rad, + = left), one per steered module: added to every steering command and taken off the
    // measured angle, so "0 = straight" holds for kinematics and odometry. Tune while driving with
    // `ros2 run karr_control steering_trim.py` (saved to ~/.ros/karr_steering_trim.yaml, loaded by robot.launch.py).
    trim_.assign(modules_.size(), 0.0);
    for (auto i : steered_idx_) {
      rcl_interfaces::msg::ParameterDescriptor d;
      d.description = "steering trim for " + modules_[i].name + ", rad, + = left";
      d.floating_point_range.resize(1);
      d.floating_point_range[0].from_value = -kMaxTrim;
      d.floating_point_range[0].to_value = kMaxTrim;
      trim_[i] = declare_parameter("steering_trim." + modules_[i].name, 0.0, d);
    }

    steer_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/" + steer_ctrl + "/commands", 10);
    wheel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/" + wheel_ctrl + "/commands", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    limited_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_limited", 10);
    if (publish_tf) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);}
    if (stamped) {
      cmd_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {on_cmd(msg.twist);});
    } else {
      cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & msg) {on_cmd(msg);});
    }
    if (require_enable_) {
      enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/karr_safety/drive_enable", rclcpp::QoS(1).reliable(), [this](const std_msgs::msg::Bool & msg) {
          drive_enabled_ = msg.data;
          last_enable_ = now();
        });
    }
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 20, [this](const sensor_msgs::msg::JointState & msg) {on_joints(msg);});
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::duration<double>(1.0 / rate), [this]() {step();});
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) {return on_params(p);});

    std::string st;
    for (auto i : steered_idx_) {st += " " + modules_[i].name;}
    RCLCPP_INFO(
      get_logger(), "steering_mode=%s, steered modules:%s, max %.2f m/s fwd / %.2f m/s rev, lateral accel %.2f m/s^2",
      mode_name_.c_str(), st.c_str(), lim.max_speed, lim.max_reverse_speed, lim.max_lateral_accel);
  }

private:
  // --- parameters ----------------------------------------------------------------------------------------------
  std::optional<Mode> check_mode(const std::string & name, std::string & why) const
  {
    auto m = parse_mode(name);
    if (!m) {
      why = "steering_mode must be front or four_wheel";
      return std::nullopt;
    }
    if (*m == Mode::FourWheel && steered_idx_.size() != modules_.size()) {
      why = "four_wheel needs a steering motor on every module (steered_modules)";
      return std::nullopt;
    }
    return m;
  }

  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    for (const auto & p : params) {
      if (p.get_name().rfind("steering_trim.", 0) == 0) {
        const auto name = p.get_name().substr(14);
        for (auto i : steered_idx_) {
          if (modules_[i].name == name) {trim_[i] = p.as_double();}   // range checked by the descriptor
        }
        continue;
      }
      if (p.get_name() != "steering_mode") {continue;}
      std::string why;
      auto m = check_mode(p.as_string(), why);
      if (!m) {
        res.successful = false;
        res.reason = why;
        return res;
      }
      const double moving = std::max(
        {std::abs(limiter_.vx()), std::abs(limiter_.wz()), std::abs(measured_.vx), std::abs(measured_.vy),
          std::abs(measured_.wz)});
      if (moving > mode_switch_max_ && *m != mode_) {
        res.successful = false;
        res.reason = "stop the robot first: steering_mode only changes at standstill";
        return res;
      }
      mode_ = *m;
      mode_name_ = p.as_string();
      RCLCPP_INFO(get_logger(), "steering_mode -> %s", mode_name_.c_str());
    }
    return res;
  }

  // --- command path --------------------------------------------------------------------------------------------
  void on_cmd(const geometry_msgs::msg::Twist & t)
  {
    cmd_vx_ = t.linear.x;
    cmd_wz_ = t.angular.z;
    last_cmd_ = now();
  }

  void step()
  {
    const auto t = now();
    double dt = last_step_ ? (t - *last_step_).seconds() : 0.0;
    last_step_ = t;
    dt = std::clamp(dt, 0.0, 0.1);   // sim time can pause or jump
    if (require_enable_ && !(drive_enabled_ && last_enable_ && (t - *last_enable_).seconds() < enable_timeout_)) {
      hold_stopped();   // safety stop: zero wheel speed now (ODrive brakes), steering stays where it is
      return;
    }
    if (stop_logged_) {
      RCLCPP_INFO(get_logger(), "Drive enabled by karr_safety");
      stop_logged_ = false;
    }
    const bool stale = !last_cmd_ || (t - *last_cmd_).seconds() > timeout_;
    const double vx_req = stale ? 0.0 : cmd_vx_;   // timeout: slow down at max_decel
    const double wz_req = stale ? 0.0 : cmd_wz_;

    // Don't speed up while the steering motors are still far from their last targets
    double scale = 0.0;                             // no steering feedback yet: don't drive
    if (!measured_angles_.empty()) {
      std::vector<double> err;
      for (auto i : steered_idx_) {err.push_back(angles_[i] - measured_angles_[i]);}
      scale = alignment_scale(err, align_full_, align_stop_);
    }

    const auto [vx, wz] = limiter_.step(vx_req, wz_req, dt, scale);
    const auto cmds = module_commands(vx, wz, modules_, mode_, radius_, steer_limit_, max_wheel_speed_, angles_);
    std_msgs::msg::Float64MultiArray steer, wheel;
    for (size_t i = 0; i < cmds.size(); ++i) {
      angles_[i] = cmds[i].angle;
      wheel.data.push_back(cmds[i].speed * scale);
    }
    for (auto i : steered_idx_) {steer.data.push_back(cmds[i].angle + trim_[i]);}
    steer_pub_->publish(steer);
    wheel_pub_->publish(wheel);
    geometry_msgs::msg::Twist out;
    out.linear.x = vx * scale;
    out.angular.z = wz * scale;
    limited_pub_->publish(out);
  }

  void hold_stopped()
  {
    limiter_.reset();
    // Forward controllers keep their last command: send the stop at once, then refresh at 1 Hz only
    const auto t = now();
    if (stop_logged_ && last_stop_pub_ && (t - *last_stop_pub_).seconds() < 1.0) {return;}
    last_stop_pub_ = t;
    std_msgs::msg::Float64MultiArray steer, wheel;
    wheel.data.assign(modules_.size(), 0.0);
    for (auto i : steered_idx_) {steer.data.push_back(angles_[i] + trim_[i]);}
    steer_pub_->publish(steer);
    wheel_pub_->publish(wheel);
    limited_pub_->publish(geometry_msgs::msg::Twist());
    if (!stop_logged_) {
      RCLCPP_WARN(get_logger(), "Drive disabled by karr_safety (or no drive_enable): holding zero speed");
      stop_logged_ = true;
    }
  }

  // --- odometry ------------------------------------------------------------------------------------------------
  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    if (msg.velocity.size() != msg.name.size() || msg.position.size() != msg.name.size()) {return;}
    std::unordered_map<std::string, size_t> idx;
    for (size_t i = 0; i < msg.name.size(); ++i) {idx[msg.name[i]] = i;}
    std::vector<double> angles(modules_.size(), 0.0), speeds(modules_.size(), 0.0);
    for (size_t i = 0; i < modules_.size(); ++i) {
      const auto w = idx.find(wheel_joints_[i]);
      if (w == idx.end()) {return;}
      speeds[i] = msg.velocity[w->second];
      const auto s = idx.find(steer_joints_[i]);
      angles[i] = s == idx.end() ? 0.0 : msg.position[s->second] - trim_[i];
    }
    measured_angles_ = angles;

    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    if (!last_js_) {
      last_js_ = stamp;
      return;
    }
    const double dt = (stamp - *last_js_).seconds();
    last_js_ = stamp;
    if (dt <= 0 || dt > 1.0) {return;}

    measured_ = body_twist(modules_, angles, speeds, radius_);
    const double mid = th_ + 0.5 * measured_.wz * dt;
    x_ += (measured_.vx * std::cos(mid) - measured_.vy * std::sin(mid)) * dt;
    y_ += (measured_.vx * std::sin(mid) + measured_.vy * std::cos(mid)) * dt;
    th_ = std::atan2(std::sin(th_ + measured_.wz * dt), std::cos(th_ + measured_.wz * dt));

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg.header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = std::sin(th_ / 2);
    odom.pose.pose.orientation.w = std::cos(th_ / 2);
    odom.twist.twist.linear.x = measured_.vx;
    odom.twist.twist.linear.y = measured_.vy;
    odom.twist.twist.angular.z = measured_.wz;
    odom_pub_->publish(odom);
    if (tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = x_;
      tf.transform.translation.y = y_;
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_->sendTransform(tf);
    }
  }

  std::vector<Module> modules_;
  std::vector<size_t> steered_idx_;
  std::vector<std::string> wheel_joints_, steer_joints_;
  double radius_, max_wheel_speed_, steer_limit_, timeout_, align_full_, align_stop_, mode_switch_max_;
  std::string odom_frame_, base_frame_, mode_name_;
  Mode mode_ = Mode::Front;
  CommandLimiter limiter_;

  bool require_enable_ = false, drive_enabled_ = false, stop_logged_ = false;
  double enable_timeout_ = 0.5;
  std::optional<rclcpp::Time> last_enable_, last_stop_pub_;
  double cmd_vx_ = 0.0, cmd_wz_ = 0.0;
  std::optional<rclcpp::Time> last_cmd_, last_step_, last_js_;
  static constexpr double kMaxTrim = 0.1;  // rad (5.7 deg): more than that means the zero itself is off: re-center
  std::vector<double> trim_;              // steering trim, rad, module order (0 for unsteered modules)
  std::vector<double> angles_;            // last commanded steering angles, module order
  std::vector<double> measured_angles_;   // from joint_states, module order (empty until the first message)
  BodyTwist measured_{0.0, 0.0, 0.0};
  double x_ = 0.0, y_ = 0.0, th_ = 0.0;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steer_pub_, wheel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr limited_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace karr_control

// Component: load karr_control::DriveNode into a container, or run the generated `drive_node` executable
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(karr_control::DriveNode)
