#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "ambition_interfaces/action/drill_execute.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "drill_control/drill_protocol.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

namespace drill_control {

class DrillDriverNode : public rclcpp::Node {
public:
  using DrillExecute = ambition_interfaces::action::DrillExecute;
  using GoalHandleDrillExecute = rclcpp_action::ServerGoalHandle<DrillExecute>;

  DrillDriverNode()
  : Node("drill_driver_node")
  {
    can_interface_ = this->declare_parameter<std::string>("can_interface", "can0");
    default_action_timeout_sec_ = this->declare_parameter<double>("action_timeout_sec", 5.0);
    cmd_period_ms_ = this->declare_parameter<int>("cmd_period_ms", 50);
    bus_watchdog_ms_ = this->declare_parameter<int>("bus_watchdog_ms", 500);
    manual_timeout_ms_ = this->declare_parameter<int>("manual_timeout_ms", 200);
    log_file_path_ = this->declare_parameter<std::string>("log_file_path", "/tmp/drill_driver.log");

    log_file_.open(log_file_path_, std::ios::out | std::ios::trunc);

    if (!openSocketCan()) {
      RCLCPP_FATAL(this->get_logger(), "Nie udalo sie otworzyc gniazda SocketCAN na %s", can_interface_.c_str());
      throw std::runtime_error("SocketCAN initialization failed");
    }

    state_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>("/drill/state", 10);
    depth_pub_ = this->create_publisher<std_msgs::msg::Float32>("/drill/depth", 10);
    weight_pub_ = this->create_publisher<std_msgs::msg::Float32>("/drill/weight", 10);

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/estop", rclcpp::QoS(10).reliable(),
      std::bind(&DrillDriverNode::onEstopMsg, this, std::placeholders::_1));

    manual_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/drill/cmd_manual", 10,
      std::bind(&DrillDriverNode::onManualMsg, this, std::placeholders::_1));

    action_server_ = rclcpp_action::create_server<DrillExecute>(
      this,
      "/drill/execute",
      std::bind(&DrillDriverNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&DrillDriverNode::handleCancel, this, std::placeholders::_1),
      std::bind(&DrillDriverNode::handleAccepted, this, std::placeholders::_1));

    const auto now = std::chrono::steady_clock::now();
    last_rx_time_ = now;
    last_manual_time_ = now;

    running_.store(true);
    rx_thread_ = std::thread(&DrillDriverNode::rxLoop, this);

    control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(cmd_period_ms_),
      std::bind(&DrillDriverNode::controlLoop, this));

    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "Uruchomiono drill_driver_node (can_interface=%s, action_timeout_sec=%.6f, cmd_period_ms=%d, bus_watchdog_ms=%d, manual_timeout_ms=%d, log_file_path=%s)",
      can_interface_.c_str(),
      default_action_timeout_sec_,
      cmd_period_ms_,
      bus_watchdog_ms_,
      manual_timeout_ms_,
      log_file_path_.c_str());
    logEvent("START", buf);
  }

  ~DrillDriverNode() override
  {
    shutdownDriver();
  }

  void shutdownDriver()
  {
    if (!running_.exchange(false)) {
      return;
    }
    if (control_timer_) {
      control_timer_->cancel();
    }
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    if (can_fd_ >= 0) {
      ::close(can_fd_);
      can_fd_ = -1;
    }
    logEvent("STOP", "Zatrzymano drill_driver_node i zamknieto gniazdo SocketCAN");
    if (log_file_.is_open()) {
      log_file_.flush();
      log_file_.close();
    }
  }

private:
  bool openSocketCan()
  {
    can_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_fd_ < 0) {
      return false;
    }

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(can_fd_, SIOCGIFINDEX, &ifr) < 0) {
      ::close(can_fd_);
      can_fd_ = -1;
      return false;
    }

    struct timeval tv {};
    tv.tv_sec = 0;
    tv.tv_usec = 50000;
    ::setsockopt(can_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (::bind(can_fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      ::close(can_fd_);
      can_fd_ = -1;
      return false;
    }
    return true;
  }

  void sendCanFrame(uint32_t can_id, const uint8_t * data, uint8_t dlc)
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (can_fd_ < 0) {
      return;
    }
    struct can_frame frame {};
    frame.can_id = can_id;
    frame.can_dlc = dlc;
    if (data != nullptr && dlc > 0) {
      std::memcpy(frame.data, data, dlc);
    }
    const ssize_t nbytes = ::write(can_fd_, &frame, sizeof(struct can_frame));
    (void)nbytes;
  }

  void logEvent(const std::string & event, const std::string & message)
  {
    const auto now = std::chrono::system_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()) % 1000;
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf {};
    localtime_r(&t, &tm_buf);

    char ts[64];
    std::snprintf(
      ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
      tm_buf.tm_year + 1900,
      tm_buf.tm_mon + 1,
      tm_buf.tm_mday,
      tm_buf.tm_hour,
      tm_buf.tm_min,
      tm_buf.tm_sec,
      static_cast<long>(ms.count()));

    std::lock_guard<std::mutex> lock(log_mutex_);
    if (log_file_.is_open()) {
      log_file_ << "[" << ts << "] [" << event << "] " << message << "\n";
      log_file_.flush();
    }
  }

  void onEstopMsg(const std_msgs::msg::Bool::SharedPtr msg)
  {
    std::shared_ptr<GoalHandleDrillExecute> goal_to_abort;
    uint8_t abort_seq = 0;
    float abort_depth = 0.0f;
    float abort_weight = 0.0f;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (msg->data) {
        const bool was_active = estop_active_;
        estop_active_ = true;
        manual_active_ = false;

        const uint8_t estop_byte = 0x01;
        sendCanFrame(CAN_ID_GLOBAL_ESTOP, &estop_byte, 1);

        if (active_goal_) {
          goal_to_abort = active_goal_;
          abort_seq = active_seq_id_;
          abort_depth = last_status_.depth_m();
          abort_weight = last_sensors_.sample_weight_g;
          active_goal_.reset();
        }

        if (!was_active) {
          logEvent("ESTOP", "Aktywowano /estop_lock -> wyslano GLOBAL_ESTOP (0x001#01) i zatrzymano akcje/teleop");
        }
      } else {
        if (estop_active_) {
          estop_active_ = false;
          const uint8_t estop_clear = 0x00;
          sendCanFrame(CAN_ID_GLOBAL_ESTOP, &estop_clear, 1);

          DrillCmdFrame idle_cmd{};
          idle_cmd.command = DrillCommand::IDLE;
          idle_cmd.seq_id = 0;
          const auto payload = encodeDrillCmd(idle_cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);

          logEvent("ESTOP_RELEASE", "Zwolniono blokade /estop_lock (data=false) -> wyslano IDLE (0x201)");
        }
      }
    }

    if (goal_to_abort) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillStatus::ERROR);
      result->status_text = "ESTOP";
      result->error_code = static_cast<uint8_t>(DrillError::ESTOP);
      result->final_depth_m = abort_depth;
      result->sample_weight_g = abort_weight;
      if (goal_to_abort->is_active()) {
        goal_to_abort->abort(result);
      }
      (void)abort_seq;
    }
  }

  void onManualMsg(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (estop_active_ || active_goal_) {
      return;
    }

    const int16_t rpm = static_cast<int16_t>(std::lround(msg->angular.z));
    const int16_t feed_z1 = static_cast<int16_t>(std::lround(msg->linear.x));
    const int16_t feed_z2 = static_cast<int16_t>(std::lround(msg->linear.z));

    const bool has_nonzero = (rpm != 0 || feed_z1 != 0 || feed_z2 != 0);
    if (!has_nonzero) {
      if (manual_active_) {
        manual_active_ = false;
        DrillCmdFrame idle_cmd{};
        idle_cmd.command = DrillCommand::IDLE;
        idle_cmd.seq_id = current_seq_id_;
        const auto payload = encodeDrillCmd(idle_cmd);
        sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
      }
      return;
    }

    last_manual_time_ = std::chrono::steady_clock::now();
    manual_rpm_ = rpm;
    manual_feed_z1_ = feed_z1;
    manual_feed_z2_ = feed_z2;

    if (!manual_active_) {
      manual_active_ = true;
      char buf[256];
      std::snprintf(
        buf, sizeof(buf),
        "Aktywowano sterowanie reczne MANUAL (rpm=%d, feed_z1=%d, feed_z2=%d)",
        rpm, feed_z1, feed_z2);
      logEvent("MANUAL_START", buf);
    }
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const DrillExecute::Goal> goal)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (estop_active_) {
      logEvent("REJECT", "Odrzucono cel /drill/execute: aktywny stan ESTOP");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_goal_) {
      logEvent("REJECT", "Odrzucono cel /drill/execute: inna akcja jest juz w toku");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->command < static_cast<uint8_t>(DrillCommand::MANUAL) ||
        goal->command > static_cast<uint8_t>(DrillCommand::RESET_ERROR))
    {
      logEvent("REJECT", "Odrzucono cel /drill/execute: nieznany kod komendy");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleDrillExecute> goal_handle)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (active_goal_ && active_goal_ == goal_handle) {
      return rclcpp_action::CancelResponse::ACCEPT;
    }
    return rclcpp_action::CancelResponse::REJECT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleDrillExecute> goal_handle)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    manual_active_ = false;
    active_goal_ = goal_handle;
    active_goal_seen_in_progress_ = false;
    current_seq_id_ = static_cast<uint8_t>((current_seq_id_ % 250) + 1);
    active_seq_id_ = current_seq_id_;
    action_start_time_ = std::chrono::steady_clock::now();

    const auto goal = goal_handle->get_goal();
    active_timeout_sec_ = (goal->timeout_sec > 0.0f)
      ? static_cast<double>(goal->timeout_sec)
      : default_action_timeout_sec_;

    DrillCmdFrame cmd{};
    cmd.command = static_cast<DrillCommand>(goal->command);
    cmd.seq_id = active_seq_id_;
    cmd.target_rpm = goal->target_rpm;
    cmd.target_feed_mm_s = goal->target_feed_mm_s;
    cmd.target_module_feed_mm_s = goal->target_module_feed_mm_s;

    const auto payload = encodeDrillCmd(cmd);
    sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);

    char buf[256];
    std::snprintf(
      buf, sizeof(buf),
      "Start akcji /drill/execute: cmd=%s (%u), seq_id=%u, rpm=%d, feed_z1=%d, feed_z2=%d, timeout_sec=%.6f",
      commandToString(cmd.command).c_str(),
      static_cast<unsigned>(cmd.command),
      static_cast<unsigned>(active_seq_id_),
      cmd.target_rpm,
      cmd.target_feed_mm_s,
      cmd.target_module_feed_mm_s,
      active_timeout_sec_);
    logEvent("CMD", buf);
  }

  void rxLoop()
  {
    struct can_frame frame {};
    while (running_.load() && rclcpp::ok()) {
      const ssize_t nbytes = ::read(can_fd_, &frame, sizeof(struct can_frame));
      if (!running_.load() || !rclcpp::ok()) {
        break;
      }
      if (nbytes < 0) {
        continue;
      }
      if (static_cast<size_t>(nbytes) < sizeof(struct can_frame)) {
        continue;
      }

      const uint32_t id = frame.can_id & CAN_SFF_MASK;
      if (id == CAN_ID_DRILL_STATUS) {
        DrillStatusFrame st{};
        if (decodeDrillStatus(frame.data, frame.can_dlc, st)) {
          handleStatusFrame(st);
        }
      } else if (id == CAN_ID_PAYLOAD_SENSORS) {
        PayloadSensorsFrame sensors{};
        if (decodePayloadSensors(frame.data, frame.can_dlc, sensors)) {
          handleSensorsFrame(sensors);
        }
      }
    }
  }

  void handleStatusFrame(const DrillStatusFrame & st)
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    std::shared_ptr<GoalHandleDrillExecute> goal_to_finish;
    bool finish_success = false;
    bool finish_error = false;
    DrillStatusFrame status_snapshot = st;
    float weight_snapshot = 0.0f;
    uint8_t seq_snapshot = 0;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_rx_time_ = std::chrono::steady_clock::now();
      if (bus_timed_out_) {
        bus_timed_out_ = false;
        logEvent("RECOVERED", "Wznowiono odbior ramek CAN z STM32");
      }

      const bool state_changed = !has_status_ ||
        (st.status != last_status_.status) ||
        (st.error_code != last_status_.error_code);

      if (state_changed) {
        const std::string prev_str = has_status_ ? statusToString(last_status_.status) : "INIT";
        const std::string next_str = statusToString(st.status);
        const char * tag = (st.status == DrillStatus::ERROR) ? "ERROR" : "STATE";

        char buf[256];
        std::snprintf(
          buf, sizeof(buf),
          "Zmiana stanu MCU: %s -> %s (seq_id=%u, error=%s, depth_m=%.6f, current_ma=%u)",
          prev_str.c_str(),
          next_str.c_str(),
          static_cast<unsigned>(st.seq_id),
          errorToString(st.error_code).c_str(),
          st.depth_m(),
          static_cast<unsigned>(st.current_ma));
        logEvent(tag, buf);
      }

      has_status_ = true;
      last_status_ = st;
      weight_snapshot = last_sensors_.sample_weight_g;

      if (active_goal_) {
        const auto active_cmd = static_cast<DrillCommand>(active_goal_->get_goal()->command);
        const bool is_reset_cmd = (active_cmd == DrillCommand::RESET_ERROR);

        if (!is_reset_cmd &&
            (st.status == DrillStatus::ERROR || st.error_code != DrillError::OK))
        {
          // Bledy sprzetowe / symulatora (np. OVERCURRENT) przerywaja aktywna akcje
          // natychmiast, nawet jesli ramka bledu ma seq_id=0 lub niezdazyla zaktualizowac seq_id.
          goal_to_finish = active_goal_;
          finish_error = true;
          seq_snapshot = active_seq_id_;
          if (status_snapshot.status != DrillStatus::ERROR) {
            status_snapshot.status = DrillStatus::ERROR;
          }
          active_goal_.reset();

          DrillCmdFrame idle_cmd{};
          idle_cmd.command = DrillCommand::IDLE;
          idle_cmd.seq_id = seq_snapshot;
          const auto payload = encodeDrillCmd(idle_cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
        } else if (st.seq_id == active_seq_id_) {
          if (st.status == DrillStatus::IN_PROGRESS) {
            active_goal_seen_in_progress_ = true;
          } else if (st.status == DrillStatus::DONE ||
                     (is_reset_cmd && st.status == DrillStatus::IDLE && st.error_code == DrillError::OK))
          {
            goal_to_finish = active_goal_;
            finish_success = true;
            seq_snapshot = active_seq_id_;
            active_goal_.reset();

            DrillCmdFrame idle_cmd{};
            idle_cmd.command = DrillCommand::IDLE;
            idle_cmd.seq_id = seq_snapshot;
            const auto payload = encodeDrillCmd(idle_cmd);
            sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
          } else if (st.status == DrillStatus::ERROR && active_goal_seen_in_progress_) {
            goal_to_finish = active_goal_;
            finish_error = true;
            seq_snapshot = active_seq_id_;
            active_goal_.reset();

            DrillCmdFrame idle_cmd{};
            idle_cmd.command = DrillCommand::IDLE;
            idle_cmd.seq_id = seq_snapshot;
            const auto payload = encodeDrillCmd(idle_cmd);
            sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
          }
        }
      }
    }

    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    publishTelemetry(status_snapshot, weight_snapshot);

    if (goal_to_finish) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->final_status = static_cast<uint8_t>(status_snapshot.status);
      result->status_text = statusToString(status_snapshot.status);
      result->error_code = static_cast<uint8_t>(status_snapshot.error_code);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = weight_snapshot;

      if (finish_success) {
        result->success = true;
        char buf[256];
        std::snprintf(
          buf, sizeof(buf),
          "Akcja /drill/execute zakonczona sukcesem (DONE) dla seq_id=%u, final_depth_m=%.6f, sample_weight_g=%.6f",
          static_cast<unsigned>(seq_snapshot),
          result->final_depth_m,
          result->sample_weight_g);
        logEvent("DONE", buf);
        if (goal_to_finish->is_active()) {
          goal_to_finish->succeed(result);
        }
      } else if (finish_error) {
        result->success = false;
        char buf[256];
        std::snprintf(
          buf, sizeof(buf),
          "Akcja /drill/execute zakonczona bledem MCU (ERROR) dla seq_id=%u, error_code=%u (%s)",
          static_cast<unsigned>(seq_snapshot),
          static_cast<unsigned>(status_snapshot.error_code),
          errorToString(status_snapshot.error_code).c_str());
        logEvent("ERROR", buf);
        if (goal_to_finish->is_active()) {
          goal_to_finish->abort(result);
        }
      }
    }
  }

  void handleSensorsFrame(const PayloadSensorsFrame & sensors)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_rx_time_ = std::chrono::steady_clock::now();
    if (bus_timed_out_) {
      bus_timed_out_ = false;
      logEvent("RECOVERED", "Wznowiono odbior ramek CAN z STM32");
    }
    last_sensors_ = sensors;
  }

  void publishTelemetry(const DrillStatusFrame & st, float weight_g)
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    std_msgs::msg::Float32 depth_msg;
    depth_msg.data = st.depth_m();
    depth_pub_->publish(depth_msg);

    std_msgs::msg::Float32 weight_msg;
    weight_msg.data = weight_g;
    weight_pub_->publish(weight_msg);

    diagnostic_msgs::msg::DiagnosticStatus diag;
    diag.name = "drill_driver_node";
    diag.hardware_id = can_interface_;
    diag.message = statusToString(st.status);
    diag.level = (st.status == DrillStatus::ERROR)
      ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
      : diagnostic_msgs::msg::DiagnosticStatus::OK;

    auto add_kv = [&diag](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = k;
      kv.value = v;
      diag.values.push_back(kv);
    };

    add_kv("status", statusToString(st.status));
    add_kv("error", errorToString(st.error_code));
    add_kv("seq_id", std::to_string(st.seq_id));
    add_kv("depth_m", std::to_string(st.depth_m()));
    add_kv("current_ma", std::to_string(st.current_ma));
    add_kv("limit_switches", std::to_string(st.limit_switches));
    add_kv("sample_weight_g", std::to_string(weight_g));
    state_pub_->publish(diag);
  }

  void controlLoop()
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::shared_ptr<GoalHandleDrillExecute> goal_to_cancel;
    std::shared_ptr<GoalHandleDrillExecute> goal_to_timeout;
    std::shared_ptr<GoalHandleDrillExecute> goal_for_feedback;
    uint8_t seq_snapshot = 0;
    double timeout_snapshot = 0.0;
    DrillStatusFrame status_snapshot{};

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      const auto rx_silence_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_rx_time_).count();
      if (!bus_timed_out_ && rx_silence_ms > bus_watchdog_ms_) {
        bus_timed_out_ = true;
        char buf[160];
        std::snprintf(
          buf, sizeof(buf),
          "Brak ramek z STM32 od %lld ms (prog=%d ms)",
          static_cast<long long>(rx_silence_ms),
          bus_watchdog_ms_);
        logEvent("BUS_TIMEOUT", buf);
      }

      if (active_goal_) {
        seq_snapshot = active_seq_id_;
        timeout_snapshot = active_timeout_sec_;
        status_snapshot = last_status_;

        if (active_goal_->is_canceling()) {
          goal_to_cancel = active_goal_;
          active_goal_.reset();

          DrillCmdFrame idle_cmd{};
          idle_cmd.command = DrillCommand::IDLE;
          idle_cmd.seq_id = seq_snapshot;
          const auto payload = encodeDrillCmd(idle_cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
        } else {
          const double elapsed_sec = std::chrono::duration<double>(now - action_start_time_).count();
          if (elapsed_sec >= active_timeout_sec_) {
            goal_to_timeout = active_goal_;
            active_goal_.reset();

            DrillCmdFrame idle_cmd{};
            idle_cmd.command = DrillCommand::IDLE;
            idle_cmd.seq_id = seq_snapshot;
            const auto payload = encodeDrillCmd(idle_cmd);
            sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
          } else {
            const auto goal = active_goal_->get_goal();
            DrillCmdFrame cmd{};
            cmd.command = static_cast<DrillCommand>(goal->command);
            cmd.seq_id = active_seq_id_;
            cmd.target_rpm = goal->target_rpm;
            cmd.target_feed_mm_s = goal->target_feed_mm_s;
            cmd.target_module_feed_mm_s = goal->target_module_feed_mm_s;
            const auto payload = encodeDrillCmd(cmd);
            sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
            goal_for_feedback = active_goal_;
          }
        }
      } else if (manual_active_) {
        const auto manual_silence_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
          now - last_manual_time_).count();
        if (manual_silence_ms > manual_timeout_ms_) {
          manual_active_ = false;
          DrillCmdFrame idle_cmd{};
          idle_cmd.command = DrillCommand::IDLE;
          idle_cmd.seq_id = current_seq_id_;
          const auto payload = encodeDrillCmd(idle_cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);

          char buf[160];
          std::snprintf(
            buf, sizeof(buf),
            "Zanik sygnalu /drill/cmd_manual (> %d ms) -> powrot do IDLE",
            manual_timeout_ms_);
          logEvent("MANUAL_TIMEOUT", buf);
        } else {
          DrillCmdFrame cmd{};
          cmd.command = DrillCommand::MANUAL;
          cmd.seq_id = current_seq_id_;
          cmd.target_rpm = manual_rpm_;
          cmd.target_feed_mm_s = manual_feed_z1_;
          cmd.target_module_feed_mm_s = manual_feed_z2_;
          const auto payload = encodeDrillCmd(cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
        }
      } else {
        DrillCmdFrame idle_cmd{};
        idle_cmd.command = DrillCommand::IDLE;
        idle_cmd.seq_id = current_seq_id_;
        const auto payload = encodeDrillCmd(idle_cmd);
        sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), 8);
      }
    }

    if (goal_for_feedback && goal_for_feedback->is_active()) {
      auto fb = std::make_shared<DrillExecute::Feedback>();
      fb->status = static_cast<uint8_t>(status_snapshot.status);
      fb->status_text = statusToString(status_snapshot.status);
      fb->seq_id = seq_snapshot;
      fb->current_depth_m = status_snapshot.depth_m();
      fb->current_ma = status_snapshot.current_ma;
      fb->limit_switches = status_snapshot.limit_switches;
      goal_for_feedback->publish_feedback(fb);
    }

    if (goal_to_cancel) {
      char buf[160];
      std::snprintf(
        buf, sizeof(buf),
        "Przerwano akcje /drill/execute (CANCEL) dla seq_id=%u -> wyslano IDLE (0x201)",
        static_cast<unsigned>(seq_snapshot));
      logEvent("CANCEL", buf);

      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillStatus::IDLE);
      result->status_text = "CANCELED";
      result->error_code = static_cast<uint8_t>(DrillError::OK);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = last_sensors_.sample_weight_g;
      if (goal_to_cancel->is_active()) {
        goal_to_cancel->canceled(result);
      }
    }

    if (goal_to_timeout) {
      char buf[192];
      std::snprintf(
        buf, sizeof(buf),
        "Przekroczono action_timeout_sec (%.6f s) dla seq_id=%u -> przerwano akcje (IDLE)",
        timeout_snapshot,
        static_cast<unsigned>(seq_snapshot));
      logEvent("TIMEOUT", buf);

      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillStatus::ERROR);
      result->status_text = "TIMEOUT";
      result->error_code = static_cast<uint8_t>(DrillError::TIMEOUT);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = last_sensors_.sample_weight_g;
      if (goal_to_timeout->is_active()) {
        goal_to_timeout->abort(result);
      }
    }
  }

  std::string can_interface_;
  double default_action_timeout_sec_{5.0};
  int cmd_period_ms_{50};
  int bus_watchdog_ms_{500};
  int manual_timeout_ms_{200};
  std::string log_file_path_;

  int can_fd_{-1};
  std::atomic<bool> running_{false};
  std::thread rx_thread_;

  std::mutex tx_mutex_;
  std::mutex log_mutex_;
  std::mutex state_mutex_;
  std::ofstream log_file_;

  bool estop_active_{false};
  bool bus_timed_out_{false};
  bool manual_active_{false};
  bool has_status_{false};
  bool active_goal_seen_in_progress_{false};

  uint8_t current_seq_id_{0};
  uint8_t active_seq_id_{0};
  double active_timeout_sec_{5.0};

  int16_t manual_rpm_{0};
  int16_t manual_feed_z1_{0};
  int16_t manual_feed_z2_{0};

  DrillStatusFrame last_status_{};
  PayloadSensorsFrame last_sensors_{};

  std::chrono::steady_clock::time_point last_rx_time_;
  std::chrono::steady_clock::time_point last_manual_time_;
  std::chrono::steady_clock::time_point action_start_time_;

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr depth_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr weight_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_sub_;
  rclcpp_action::Server<DrillExecute>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  std::shared_ptr<GoalHandleDrillExecute> active_goal_;
};

}  // namespace drill_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<drill_control::DrillDriverNode>();
  rclcpp::on_shutdown([node]() {
    node->shutdownDriver();
  });
  rclcpp::spin(node);
  node->shutdownDriver();
  rclcpp::shutdown();
  return 0;
}
