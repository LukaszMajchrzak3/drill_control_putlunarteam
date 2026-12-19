#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include "drill_control/action/drill_execute.hpp"
#include "drill_control/drill_protocol.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"

namespace drill_control {

class DrillTeleopNode : public rclcpp::Node {
public:
  using DrillExecute = drill_control::action::DrillExecute;

  DrillTeleopNode()
  : Node("drill_teleop_node")
  {
    btn_spindle_toggle_ = static_cast<int>(this->declare_parameter<int64_t>("btn_spindle_toggle", 0));
    btn_spindle_reverse_ = static_cast<int>(this->declare_parameter<int64_t>("btn_spindle_reverse", 1));
    btn_cancel_action_ = static_cast<int>(this->declare_parameter<int64_t>("btn_cancel_action", 2));
    btn_auto_drill_ = static_cast<int>(this->declare_parameter<int64_t>("btn_auto_drill", 3));
    btn_retract_ = static_cast<int>(this->declare_parameter<int64_t>("btn_retract", 4));
    btn_tare_scale_ = static_cast<int>(this->declare_parameter<int64_t>("btn_tare_scale", 5));
    btn_estop_release_ = static_cast<int>(this->declare_parameter<int64_t>("btn_estop_release", 6));
    btn_estop_trigger_ = static_cast<int>(this->declare_parameter<int64_t>("btn_estop_trigger", 7));

    axis_spindle_rpm_ = static_cast<int>(this->declare_parameter<int64_t>("axis_spindle_rpm", 1));
    axis_drill_feed_ = static_cast<int>(this->declare_parameter<int64_t>("axis_drill_feed", 7));

    default_manual_rpm_ = clampNonNegI16(this->declare_parameter<int64_t>("default_manual_rpm", 120));
    max_manual_rpm_ = clampNonNegI16(this->declare_parameter<int64_t>("max_manual_rpm", 200));
    max_drill_feed_mm_s_ = clampNonNegI16(this->declare_parameter<int64_t>("max_drill_feed_mm_s", 20));
    auto_drill_rpm_ = clampToI16(this->declare_parameter<int64_t>("auto_drill_rpm", 120));
    auto_drill_feed_mm_s_ = clampToI16(this->declare_parameter<int64_t>("auto_drill_feed_mm_s", 15));
    auto_drill_timeout_sec_ = sanitizeTimeout(
      this->declare_parameter<double>("auto_drill_timeout_sec", 30.0), 30.0);
    retract_rpm_ = clampToI16(this->declare_parameter<int64_t>("retract_rpm", 0));
    retract_feed_mm_s_ = clampToI16(this->declare_parameter<int64_t>("retract_feed_mm_s", -15));
    retract_timeout_sec_ = sanitizeTimeout(
      this->declare_parameter<double>("retract_timeout_sec", 30.0), 30.0);
    tare_timeout_sec_ = sanitizeTimeout(
      this->declare_parameter<double>("tare_timeout_sec", 5.0), 5.0);

    const double raw_deadzone = this->declare_parameter<double>("deadzone", 0.1);
    deadzone_ = std::isfinite(raw_deadzone) ? std::clamp(raw_deadzone, 0.0, 0.99) : 0.1;

    const double raw_rate = this->declare_parameter<double>("publish_rate_hz", 20.0);
    const double publish_rate_hz =
      std::isfinite(raw_rate) ? std::clamp(raw_rate, 1.0, 200.0) : 20.0;

    estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/estop", rclcpp::QoS(10).reliable());
    manual_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/drill/cmd_manual", 10);
    action_client_ = rclcpp_action::create_client<DrillExecute>(this, "/drill/execute");

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10,
      std::bind(&DrillTeleopNode::onJoyMsg, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
    pub_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&DrillTeleopNode::publishManualLoop, this));
  }

private:
  static int16_t clampToI16(int64_t val)
  {
    return static_cast<int16_t>(std::clamp<int64_t>(
      val,
      std::numeric_limits<int16_t>::min(),
      std::numeric_limits<int16_t>::max()));
  }

  static int clampNonNegI16(int64_t val)
  {
    return static_cast<int>(std::clamp<int64_t>(
      val,
      0,
      std::numeric_limits<int16_t>::max()));
  }

  static double sanitizeTimeout(double val, double fallback)
  {
    if (!std::isfinite(val) || val <= 0.0) {
      return fallback;
    }
    return std::max(0.1, val);
  }

  static bool buttonPressed(
    const std::vector<int32_t> & curr,
    const std::vector<int32_t> & prev,
    int idx)
  {
    if (idx < 0 || static_cast<size_t>(idx) >= curr.size()) {
      return false;
    }
    const int32_t c = curr[static_cast<size_t>(idx)];
    const int32_t p = (static_cast<size_t>(idx) < prev.size()) ? prev[static_cast<size_t>(idx)] : 0;
    return (c == 1 && p == 0);
  }

  double readAxis(const std::vector<float> & axes, int idx) const
  {
    if (idx < 0 || static_cast<size_t>(idx) >= axes.size()) {
      return 0.0;
    }
    const double val = static_cast<double>(axes[static_cast<size_t>(idx)]);
    if (!std::isfinite(val) || std::abs(val) < deadzone_) {
      return 0.0;
    }
    return std::clamp(val, -1.0, 1.0);
  }

  void publishZeroManualIfNeeded()
  {
    if (was_publishing_manual_) {
      was_publishing_manual_ = false;
      geometry_msgs::msg::Twist stop_cmd;
      manual_pub_->publish(stop_cmd);
    }
  }

  void sendActionGoal(DrillCommand cmd, int rpm, int feed_mm_s, double timeout_sec, const char * label)
  {
    if (!action_client_->action_server_is_ready()) {
      RCLCPP_WARN(this->get_logger(), "Serwer akcji /drill/execute niedostepny (pominieto %s)", label);
      return;
    }
    DrillExecute::Goal goal;
    goal.command = static_cast<uint8_t>(cmd);
    goal.target_rpm = clampToI16(rpm);
    goal.target_feed_mm_s = clampToI16(feed_mm_s);
    goal.timeout_sec = static_cast<float>(timeout_sec);
    action_client_->async_send_goal(goal);
    RCLCPP_INFO(this->get_logger(), "Wyslano cel %s", label);
  }

  void onJoyMsg(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    // On first message only ESTOP trigger is armed (fail-safe); prevents latched buttons firing actions on boot.
    if (!has_joy_state_) {
      has_joy_state_ = true;
      prev_buttons_ = msg->buttons;
      if (btn_estop_trigger_ >= 0 &&
          static_cast<size_t>(btn_estop_trigger_) < msg->buttons.size() &&
          msg->buttons[static_cast<size_t>(btn_estop_trigger_)] == 1)
      {
        spindle_enabled_ = false;
        current_rpm_ = 0.0;
        current_feed_mm_s_ = 0.0;
        std_msgs::msg::Bool estop_msg;
        estop_msg.data = true;
        estop_pub_->publish(estop_msg);
        RCLCPP_WARN(this->get_logger(), "Przycisk ESTOP aktywny przy starcie -> aktywacja ESTOP");
      }
      return;
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_estop_trigger_)) {
      spindle_enabled_ = false;
      current_rpm_ = 0.0;
      current_feed_mm_s_ = 0.0;
      publishZeroManualIfNeeded();
      std_msgs::msg::Bool estop_msg;
      estop_msg.data = true;
      estop_pub_->publish(estop_msg);
      prev_buttons_ = msg->buttons;
      RCLCPP_WARN(this->get_logger(), "Wcisnieto Start -> aktywacja ESTOP");
      return;
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_estop_release_)) {
      std_msgs::msg::Bool estop_msg;
      estop_msg.data = false;
      estop_pub_->publish(estop_msg);
      RCLCPP_INFO(this->get_logger(), "Wcisnieto Back -> zwolnienie blokady ESTOP");
    }

    bool suppress_manual_this_tick = false;

    if (buttonPressed(msg->buttons, prev_buttons_, btn_cancel_action_)) {
      spindle_enabled_ = false;
      current_rpm_ = 0.0;
      current_feed_mm_s_ = 0.0;
      suppress_manual_this_tick = true;
      publishZeroManualIfNeeded();
      if (action_client_->action_server_is_ready()) {
        action_client_->async_cancel_all_goals();
      }
      RCLCPP_INFO(this->get_logger(), "Wcisnieto X -> anulowanie aktywnej akcji");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_auto_drill_)) {
      spindle_enabled_ = false;
      current_rpm_ = 0.0;
      current_feed_mm_s_ = 0.0;
      suppress_manual_this_tick = true;
      sendActionGoal(
        DrillCommand::AUTO_DRILL, auto_drill_rpm_, auto_drill_feed_mm_s_,
        auto_drill_timeout_sec_, "AUTO_DRILL");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_retract_)) {
      spindle_enabled_ = false;
      current_rpm_ = 0.0;
      current_feed_mm_s_ = 0.0;
      suppress_manual_this_tick = true;
      sendActionGoal(
        DrillCommand::RETRACT, retract_rpm_, retract_feed_mm_s_,
        retract_timeout_sec_, "RETRACT");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_tare_scale_)) {
      sendActionGoal(DrillCommand::TARE_SCALE, 0, 0, tare_timeout_sec_, "TARE_SCALE");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_spindle_toggle_)) {
      spindle_enabled_ = !spindle_enabled_;
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_spindle_reverse_)) {
      spindle_direction_ = -spindle_direction_;
    }

    if (!suppress_manual_this_tick) {
      const double stick_rpm = readAxis(msg->axes, axis_spindle_rpm_);
      if (std::abs(stick_rpm) > 0.0) {
        current_rpm_ = stick_rpm * static_cast<double>(max_manual_rpm_);
      } else if (spindle_enabled_) {
        current_rpm_ = static_cast<double>(spindle_direction_ * default_manual_rpm_);
      } else {
        current_rpm_ = 0.0;
      }

      const double dpad_z = readAxis(msg->axes, axis_drill_feed_);
      current_feed_mm_s_ = dpad_z * static_cast<double>(max_drill_feed_mm_s_);
    }

    prev_buttons_ = msg->buttons;
  }

  void publishManualLoop()
  {
    const bool is_nonzero = (current_rpm_ != 0.0 || current_feed_mm_s_ != 0.0);
    if (!is_nonzero) {
      publishZeroManualIfNeeded();
      return;
    }
    was_publishing_manual_ = true;
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = current_rpm_;
    cmd.linear.x = current_feed_mm_s_;
    manual_pub_->publish(cmd);
  }

  int btn_spindle_toggle_{0};
  int btn_spindle_reverse_{1};
  int btn_cancel_action_{2};
  int btn_auto_drill_{3};
  int btn_retract_{4};
  int btn_tare_scale_{5};
  int btn_estop_release_{6};
  int btn_estop_trigger_{7};

  int axis_spindle_rpm_{1};
  int axis_drill_feed_{7};

  int default_manual_rpm_{120};
  int max_manual_rpm_{200};
  int max_drill_feed_mm_s_{20};
  int auto_drill_rpm_{120};
  int auto_drill_feed_mm_s_{15};
  double auto_drill_timeout_sec_{30.0};
  int retract_rpm_{0};
  int retract_feed_mm_s_{-15};
  double retract_timeout_sec_{30.0};
  double tare_timeout_sec_{5.0};
  double deadzone_{0.1};

  bool has_joy_state_{false};
  bool spindle_enabled_{false};
  bool was_publishing_manual_{false};
  int spindle_direction_{1};
  double current_rpm_{0.0};
  double current_feed_mm_s_{0.0};
  std::vector<int32_t> prev_buttons_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr manual_pub_;
  rclcpp_action::Client<DrillExecute>::SharedPtr action_client_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

}  // namespace drill_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<drill_control::DrillTeleopNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}