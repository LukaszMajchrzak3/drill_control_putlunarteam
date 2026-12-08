#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "ambition_interfaces/action/drill_execute.hpp"
#include "drill_control/drill_protocol.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"

namespace drill_control {

class DrillTeleopNode : public rclcpp::Node {
public:
  using DrillExecute = ambition_interfaces::action::DrillExecute;

  DrillTeleopNode()
  : Node("drill_teleop_node")
  {
    btn_spindle_toggle_ = this->declare_parameter<int>("btn_spindle_toggle", 0);
    btn_spindle_reverse_ = this->declare_parameter<int>("btn_spindle_reverse", 1);
    btn_cancel_action_ = this->declare_parameter<int>("btn_cancel_action", 2);
    btn_auto_drill_ = this->declare_parameter<int>("btn_auto_drill", 3);
    btn_module_down_ = this->declare_parameter<int>("btn_module_down", 4);
    btn_module_up_ = this->declare_parameter<int>("btn_module_up", 5);
    btn_estop_release_ = this->declare_parameter<int>("btn_estop_release", 6);
    btn_estop_trigger_ = this->declare_parameter<int>("btn_estop_trigger", 7);

    axis_spindle_rpm_ = this->declare_parameter<int>("axis_spindle_rpm", 1);
    axis_module_feed_ = this->declare_parameter<int>("axis_module_feed", 4);
    axis_drill_feed_ = this->declare_parameter<int>("axis_drill_feed", 7);

    default_manual_rpm_ = this->declare_parameter<int>("default_manual_rpm", 120);
    max_manual_rpm_ = this->declare_parameter<int>("max_manual_rpm", 200);
    max_drill_feed_mm_s_ = this->declare_parameter<int>("max_drill_feed_mm_s", 20);
    max_module_feed_mm_s_ = this->declare_parameter<int>("max_module_feed_mm_s", 20);
    auto_drill_rpm_ = this->declare_parameter<int>("auto_drill_rpm", 120);
    auto_drill_feed_mm_s_ = this->declare_parameter<int>("auto_drill_feed_mm_s", 15);
    auto_drill_module_feed_mm_s_ = this->declare_parameter<int>("auto_drill_module_feed_mm_s", 0);
    auto_drill_timeout_sec_ = this->declare_parameter<double>("auto_drill_timeout_sec", 45.0);
    deadzone_ = this->declare_parameter<double>("deadzone", 0.1);
    const double publish_rate_hz = this->declare_parameter<double>("publish_rate_hz", 20.0);

    estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/estop", rclcpp::QoS(10).reliable());
    manual_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/drill/cmd_manual", 10);
    action_client_ = rclcpp_action::create_client<DrillExecute>(this, "/drill/execute");

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10,
      std::bind(&DrillTeleopNode::onJoyMsg, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz));
    pub_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&DrillTeleopNode::publishManualLoop, this));
  }

private:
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

  static bool buttonHeld(const std::vector<int32_t> & curr, int idx)
  {
    if (idx < 0 || static_cast<size_t>(idx) >= curr.size()) {
      return false;
    }
    return curr[static_cast<size_t>(idx)] == 1;
  }

  double readAxis(const std::vector<float> & axes, int idx) const
  {
    if (idx < 0 || static_cast<size_t>(idx) >= axes.size()) {
      return 0.0;
    }
    const double val = static_cast<double>(axes[static_cast<size_t>(idx)]);
    return (std::abs(val) < deadzone_) ? 0.0 : val;
  }

  void onJoyMsg(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    if (buttonPressed(msg->buttons, prev_buttons_, btn_estop_trigger_)) {
      spindle_enabled_ = false;
      std_msgs::msg::Bool estop_msg;
      estop_msg.data = true;
      estop_pub_->publish(estop_msg);
      RCLCPP_WARN(this->get_logger(), "Wcisnieto Start -> aktywacja ESTOP");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_estop_release_)) {
      std_msgs::msg::Bool estop_msg;
      estop_msg.data = false;
      estop_pub_->publish(estop_msg);
      RCLCPP_INFO(this->get_logger(), "Wcisnieto Back -> zwolnienie blokady ESTOP");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_cancel_action_)) {
      spindle_enabled_ = false;
      if (action_client_->action_server_is_ready()) {
        action_client_->async_cancel_all_goals();
      }
      RCLCPP_INFO(this->get_logger(), "Wcisnieto X -> anulowanie aktywnej akcji");
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_auto_drill_)) {
      spindle_enabled_ = false;
      if (action_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
        DrillExecute::Goal goal;
        goal.command = static_cast<uint8_t>(DrillCommand::AUTO_DRILL);
        goal.target_rpm = static_cast<int16_t>(auto_drill_rpm_);
        goal.target_feed_mm_s = static_cast<int16_t>(auto_drill_feed_mm_s_);
        goal.target_module_feed_mm_s = static_cast<int16_t>(auto_drill_module_feed_mm_s_);
        goal.timeout_sec = static_cast<float>(auto_drill_timeout_sec_);
        action_client_->async_send_goal(goal);
        RCLCPP_INFO(this->get_logger(), "Wcisnieto Y -> wyslano cel AUTO_DRILL");
      }
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_spindle_toggle_)) {
      spindle_enabled_ = !spindle_enabled_;
    }

    if (buttonPressed(msg->buttons, prev_buttons_, btn_spindle_reverse_)) {
      spindle_direction_ = -spindle_direction_;
    }

    const double stick_rpm = readAxis(msg->axes, axis_spindle_rpm_);
    if (std::abs(stick_rpm) > 0.0) {
      current_rpm_ = stick_rpm * static_cast<double>(max_manual_rpm_);
    } else if (spindle_enabled_) {
      current_rpm_ = static_cast<double>(spindle_direction_ * default_manual_rpm_);
    } else {
      current_rpm_ = 0.0;
    }

    const double dpad_z1 = readAxis(msg->axes, axis_drill_feed_);
    current_feed_z1_ = dpad_z1 * static_cast<double>(max_drill_feed_mm_s_);

    const double stick_z2 = readAxis(msg->axes, axis_module_feed_);
    if (std::abs(stick_z2) > 0.0) {
      current_feed_z2_ = stick_z2 * static_cast<double>(max_module_feed_mm_s_);
    } else if (buttonHeld(msg->buttons, btn_module_up_)) {
      current_feed_z2_ = static_cast<double>(max_module_feed_mm_s_);
    } else if (buttonHeld(msg->buttons, btn_module_down_)) {
      current_feed_z2_ = -static_cast<double>(max_module_feed_mm_s_);
    } else {
      current_feed_z2_ = 0.0;
    }

    prev_buttons_ = msg->buttons;
  }

  void publishManualLoop()
  {
    if (current_rpm_ == 0.0 && current_feed_z1_ == 0.0 && current_feed_z2_ == 0.0) {
      return;
    }
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = current_rpm_;
    cmd.linear.x = current_feed_z1_;
    cmd.linear.z = current_feed_z2_;
    manual_pub_->publish(cmd);
  }

  int btn_spindle_toggle_{0};
  int btn_spindle_reverse_{1};
  int btn_cancel_action_{2};
  int btn_auto_drill_{3};
  int btn_module_down_{4};
  int btn_module_up_{5};
  int btn_estop_release_{6};
  int btn_estop_trigger_{7};

  int axis_spindle_rpm_{1};
  int axis_module_feed_{4};
  int axis_drill_feed_{7};

  int default_manual_rpm_{120};
  int max_manual_rpm_{200};
  int max_drill_feed_mm_s_{20};
  int max_module_feed_mm_s_{20};
  int auto_drill_rpm_{120};
  int auto_drill_feed_mm_s_{15};
  int auto_drill_module_feed_mm_s_{0};
  double auto_drill_timeout_sec_{45.0};
  double deadzone_{0.1};

  bool spindle_enabled_{false};
  int spindle_direction_{1};
  double current_rpm_{0.0};
  double current_feed_z1_{0.0};
  double current_feed_z2_{0.0};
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
