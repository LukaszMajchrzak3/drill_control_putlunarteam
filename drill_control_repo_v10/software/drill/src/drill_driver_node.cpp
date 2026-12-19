#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "drill_control/action/drill_execute.hpp"
#include "drill_control/drill_protocol.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

namespace drill_control {

namespace {

std::string getEnvString(const char * name, const std::string & fallback)
{
  const char * val = std::getenv(name);
  if (val == nullptr || val[0] == '\0') {
    return fallback;
  }
  return std::string(val);
}

double getEnvPositiveDouble(const char * name, double fallback, bool & invalid_env)
{
  invalid_env = false;
  const char * val = std::getenv(name);
  if (val == nullptr || val[0] == '\0') {
    return fallback;
  }
  char * end = nullptr;
  const double parsed = std::strtod(val, &end);
  if (end == val || (end != nullptr && *end != '\0') || !std::isfinite(parsed) || parsed <= 0.0) {
    invalid_env = true;
    return fallback;
  }
  return parsed;
}

int16_t clampDoubleToI16(double value)
{
  if (!std::isfinite(value)) {
    return 0;
  }
  const long rounded = std::lround(std::clamp(
    value,
    static_cast<double>(std::numeric_limits<int16_t>::min()),
    static_cast<double>(std::numeric_limits<int16_t>::max())));
  return static_cast<int16_t>(rounded);
}

std::string formatFloat(float val, int precision)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << val;
  return oss.str();
}

std::string formatDouble(double val, int precision)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << val;
  return oss.str();
}

}  // namespace

class DrillDriverNode : public rclcpp::Node {
public:
  using DrillExecute = drill_control::action::DrillExecute;
  using GoalHandleDrillExecute = rclcpp_action::ServerGoalHandle<DrillExecute>;

  DrillDriverNode()
  : Node("drill_driver_node")
  {
    bool invalid_env_timeout = false;
    const std::string env_iface = getEnvString("CAN_INTERFACE", "can0");
    const double env_timeout = getEnvPositiveDouble("ACTION_TIMEOUT_SEC", 30.0, invalid_env_timeout);
    const std::string env_log = getEnvString("LOG_FILE_PATH", "/tmp/drill_driver.log");

    can_interface_ = this->declare_parameter<std::string>("can_interface", env_iface);
    const double raw_action_timeout_sec =
      this->declare_parameter<double>("action_timeout_sec", env_timeout);
    const bool valid_param_timeout =
      std::isfinite(raw_action_timeout_sec) && raw_action_timeout_sec > 0.0;
    default_action_timeout_sec_ = valid_param_timeout
      ? std::max<double>(0.1, raw_action_timeout_sec)
      : env_timeout;
    cmd_period_ms_ = static_cast<int>(std::clamp<int64_t>(
      this->declare_parameter<int64_t>("cmd_period_ms", 50),
      10,
      std::numeric_limits<int>::max()));
    bus_watchdog_ms_ = static_cast<int>(std::clamp<int64_t>(
      this->declare_parameter<int64_t>("bus_watchdog_ms", 500),
      50,
      std::numeric_limits<int>::max()));
    manual_timeout_ms_ = static_cast<int>(std::clamp<int64_t>(
      this->declare_parameter<int64_t>("manual_timeout_ms", 200),
      50,
      std::numeric_limits<int>::max()));
    log_file_path_ = this->declare_parameter<std::string>("log_file_path", env_log);

    openLogFile();

    if (invalid_env_timeout) {
      RCLCPP_WARN(
        this->get_logger(),
        "Nieprawidlowa wartosc zmiennej ACTION_TIMEOUT_SEC -> uzyto domyslnej %.2f s",
        env_timeout);
    }
    if (!valid_param_timeout) {
      RCLCPP_WARN(
        this->get_logger(),
        "Nieprawidlowa wartosc parametru action_timeout_sec -> uzyto %.2f s",
        default_action_timeout_sec_);
    }
    if (bus_watchdog_ms_ < 2 * cmd_period_ms_) {
      RCLCPP_WARN(
        this->get_logger(),
        "bus_watchdog_ms (%d ms) jest mniejszy niz 2 * cmd_period_ms (%d ms) - ryzyko falszywych BUS_TIMEOUT",
        bus_watchdog_ms_,
        cmd_period_ms_);
    }

    if (!openSocketCan()) {
      const std::string err = "Nie udalo sie otworzyc gniazda SocketCAN na " + can_interface_;
      RCLCPP_FATAL(this->get_logger(), "%s", err.c_str());
      logEvent("ERROR", err);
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

    std::ostringstream oss;
    oss << "Uruchomiono drill_driver_node (can_interface=" << can_interface_
        << ", action_timeout_sec=" << formatDouble(default_action_timeout_sec_, 2)
        << ", cmd_period_ms=" << cmd_period_ms_
        << ", bus_watchdog_ms=" << bus_watchdog_ms_
        << ", manual_timeout_ms=" << manual_timeout_ms_
        << ", log_file_path=" << log_file_path_ << ")";
    logEvent("START", oss.str());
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

    std::shared_ptr<GoalHandleDrillExecute> goal_to_abort;
    uint8_t last_seq = 0;
    float abort_depth = 0.0f;
    float abort_weight = 0.0f;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      last_seq = current_seq_id_;
      manual_active_ = false;
      manual_rpm_ = 0;
      manual_feed_mm_s_ = 0;
      if (active_goal_) {
        goal_to_abort = active_goal_;
        abort_depth = last_status_.depth_m();
        abort_weight = last_sensors_.sample_weight_g;
        active_goal_.reset();
      }
      // Best-effort final IDLE frame before closing SocketCAN
      sendIdleCmdLocked(last_seq);
    }

    if (goal_to_abort && rclcpp::ok() && goal_to_abort->is_active()) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillExecState::IDLE);
      result->status_text = "SHUTDOWN";
      result->error_code = static_cast<uint8_t>(DrillErrorCode::OK);
      result->final_depth_m = abort_depth;
      result->sample_weight_g = abort_weight;
      goal_to_abort->abort(result);
    }

    {
      std::lock_guard<std::mutex> tx_lock(tx_mutex_);
      if (can_fd_ >= 0) {
        ::close(can_fd_);
        can_fd_ = -1;
      }
    }

    logEvent("STOP", "Zatrzymano drill_driver_node i zamknieto gniazdo SocketCAN");
    std::lock_guard<std::mutex> log_lock(log_mutex_);
    if (log_file_.is_open()) {
      log_file_.flush();
      log_file_.close();
    }
  }

private:
  // Lock hierarchy: state_mutex_ -> tx_mutex_ (never reverse).
  // log_mutex_ is a leaf mutex and never acquires any other mutex.

  void openLogFile()
  {
    try {
      const std::filesystem::path p(log_file_path_);
      if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());
      }
    } catch (const std::filesystem::filesystem_error & e) {
      RCLCPP_WARN(
        this->get_logger(),
        "Nie udalo sie utworzyc katalogu logow dla %s: %s",
        log_file_path_.c_str(),
        e.what());
    }

    log_file_.open(log_file_path_, std::ios::out | std::ios::app);
    if (!log_file_.is_open()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Nie udalo sie otworzyc pliku logow %s",
        log_file_path_.c_str());
    }
  }

  bool openSocketCan()
  {
    if (can_interface_.empty() || can_interface_.size() >= IFNAMSIZ) {
      return false;
    }

    const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW);
    if (fd < 0) {
      return false;
    }

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, can_interface_.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
      ::close(fd);
      return false;
    }

    struct ifreq flags_req = ifr;
    if (::ioctl(fd, SIOCGIFFLAGS, &flags_req) == 0 && (flags_req.ifr_flags & IFF_UP) == 0) {
      RCLCPP_WARN(
        this->get_logger(),
        "Interfejs %s jest obecnie wylaczony (DOWN) - uruchom setup_can.sh",
        can_interface_.c_str());
    }

    struct timeval tv {};
    tv.tv_sec = 0;
    tv.tv_usec = 50000;
    if (::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
      RCLCPP_WARN(this->get_logger(), "Nie udalo sie ustawic SO_RCVTIMEO: %s", std::strerror(errno));
    }
    if (::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) < 0) {
      RCLCPP_WARN(this->get_logger(), "Nie udalo sie ustawic SO_SNDTIMEO: %s", std::strerror(errno));
    }

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      ::close(fd);
      return false;
    }

    can_fd_ = fd;
    return true;
  }

  bool sendCanFrame(uint32_t can_id, const uint8_t * data, uint8_t dlc)
  {
    if (dlc > CAN_MAX_DLEN) {
      return false;
    }
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (can_fd_ < 0) {
      return false;
    }

    struct can_frame frame {};
    frame.can_id = can_id & CAN_SFF_MASK;
    frame.can_dlc = dlc;
    if (data != nullptr && dlc > 0) {
      std::memcpy(frame.data, data, dlc);
    }

    int last_err = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
      const ssize_t nbytes = ::write(can_fd_, &frame, sizeof(struct can_frame));
      if (nbytes == static_cast<ssize_t>(sizeof(struct can_frame))) {
        return true;
      }
      last_err = (nbytes < 0) ? errno : EIO;
      if (last_err != EINTR) {
        break;
      }
    }

    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "Blad wysylki ramki CAN 0x%03X (dlc=%u): %s",
      can_id & CAN_SFF_MASK,
      static_cast<unsigned>(dlc),
      std::strerror(last_err));
    return false;
  }

  bool sendIdleCmdLocked(uint8_t seq_id)
  {
    DrillCmdFrame idle_cmd{};
    idle_cmd.command = DrillCommand::IDLE;
    idle_cmd.seq_id = seq_id;
    const auto payload = encodeDrillCmd(idle_cmd);
    return sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), CAN_DLC_DRILL_CMD);
  }

  void logEvent(const std::string & event, const std::string & message)
  {
    const auto now = std::chrono::system_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()) % 1000;
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf {};
    localtime_r(&t, &tm_buf);

    std::ostringstream ts;
    ts << std::setfill('0')
       << std::setw(4) << (tm_buf.tm_year + 1900) << '-'
       << std::setw(2) << (tm_buf.tm_mon + 1) << '-'
       << std::setw(2) << tm_buf.tm_mday << ' '
       << std::setw(2) << tm_buf.tm_hour << ':'
       << std::setw(2) << tm_buf.tm_min << ':'
       << std::setw(2) << tm_buf.tm_sec << '.'
       << std::setw(3) << ms.count();

    std::lock_guard<std::mutex> lock(log_mutex_);
    if (log_file_.is_open()) {
      log_file_ << "[" << ts.str() << "] [" << event << "] " << message << "\n";
      log_file_.flush();
    }
  }

  void triggerEstopLatch(bool broadcast_can_frame, const char * source_label)
  {
    std::shared_ptr<GoalHandleDrillExecute> goal_to_abort;
    uint8_t abort_seq = 0;
    float abort_depth = 0.0f;
    float abort_weight = 0.0f;
    bool log_estop_edge = false;
    bool tx_estop_ok = true;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool was_active = estop_latched_;
      estop_latched_ = true;
      manual_active_ = false;
      manual_rpm_ = 0;
      manual_feed_mm_s_ = 0;

      if (broadcast_can_frame) {
        const uint8_t estop_byte = ESTOP_TRIGGER_BYTE;
        tx_estop_ok = sendCanFrame(CAN_ID_GLOBAL_ESTOP, &estop_byte, CAN_DLC_GLOBAL_ESTOP);
      }
      sendIdleCmdLocked(0);

      if (active_goal_) {
        goal_to_abort = active_goal_;
        abort_seq = active_seq_id_;
        abort_depth = last_status_.depth_m();
        abort_weight = last_sensors_.sample_weight_g;
        active_goal_.reset();
      }

      if (!was_active || goal_to_abort) {
        log_estop_edge = true;
      }
    }

    if (broadcast_can_frame && !tx_estop_ok) {
      logEvent("ERROR", "Nie udalo sie wyslac ramki GLOBAL_ESTOP (0x001#01) na magistrale SocketCAN");
    }

    if (log_estop_edge) {
      std::ostringstream oss;
      oss << "Aktywowano ESTOP (" << source_label << ")";
      if (broadcast_can_frame) {
        oss << " -> wyslano GLOBAL_ESTOP (0x001#01)";
      }
      if (goal_to_abort) {
        oss << ", przerwano akcje seq_id=" << static_cast<unsigned>(abort_seq)
            << " (ESTOP, code=" << static_cast<unsigned>(DrillErrorCode::ESTOP) << ")";
      }
      oss << " i wymuszono IDLE";
      logEvent("ESTOP", oss.str());
    }

    if (goal_to_abort) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillExecState::ERROR);
      result->status_text = "ESTOP";
      result->error_code = static_cast<uint8_t>(DrillErrorCode::ESTOP);
      result->final_depth_m = abort_depth;
      result->sample_weight_g = abort_weight;
      if (goal_to_abort->is_active()) {
        goal_to_abort->abort(result);
      }
    }
  }

  void onEstopMsg(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (msg->data) {
      triggerEstopLatch(true, "/estop");
      return;
    }

    bool log_release_edge = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (estop_latched_) {
        estop_latched_ = false;
        // ICD_DRILL v1.0 defines only 0x001#01 trigger; release unlatches locally and sends 0x201 IDLE.
        sendIdleCmdLocked(current_seq_id_);
        log_release_edge = true;
      }
    }
    if (log_release_edge) {
      logEvent("ESTOP_RELEASE", "Zwolniono zatrzask /estop (data=false) -> wyslano IDLE (0x201)");
    }
  }

  void onManualMsg(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    bool log_manual_start = false;
    int16_t rpm = 0;
    int16_t feed = 0;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (estop_latched_ || active_goal_) {
        return;
      }

      rpm = clampDoubleToI16(msg->angular.z);
      feed = clampDoubleToI16(msg->linear.x);

      if (rpm == 0 && feed == 0) {
        if (manual_active_) {
          manual_active_ = false;
          manual_rpm_ = 0;
          manual_feed_mm_s_ = 0;
          sendIdleCmdLocked(current_seq_id_);
        }
        return;
      }

      last_manual_time_ = std::chrono::steady_clock::now();
      manual_rpm_ = rpm;
      manual_feed_mm_s_ = feed;

      if (!manual_active_) {
        manual_active_ = true;
        log_manual_start = true;
      }
    }

    if (log_manual_start) {
      std::ostringstream oss;
      oss << "Aktywowano sterowanie reczne MANUAL (rpm=" << rpm << ", feed_mm_s=" << feed << ")";
      logEvent("MANUAL_START", oss.str());
    }
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const DrillExecute::Goal> goal)
  {
    std::string reject_msg;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (estop_latched_) {
        reject_msg = "Odrzucono cel /drill/execute: aktywna blokada ESTOP";
      } else if (active_goal_) {
        reject_msg = "Odrzucono cel /drill/execute: inna akcja jest juz w toku";
      } else if (goal->command < static_cast<uint8_t>(DrillCommand::MANUAL) ||
                 goal->command > static_cast<uint8_t>(DrillCommand::TARE_SCALE))
      {
        std::ostringstream oss;
        oss << "Odrzucono cel /drill/execute: nieznany kod komendy ("
            << static_cast<unsigned>(goal->command) << ")";
        reject_msg = oss.str();
      } else if (!std::isfinite(goal->timeout_sec) || goal->timeout_sec < 0.0f) {
        reject_msg = "Odrzucono cel /drill/execute: nieprawidlowa wartosc timeout_sec (ujemna/NaN/Inf)";
      }
    }

    if (!reject_msg.empty()) {
      logEvent("REJECT", reject_msg);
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
    DrillCmdFrame cmd{};
    double timeout_sec = 0.0;
    bool abort_estop = false;
    bool abort_busy = false;
    float abort_depth = 0.0f;
    float abort_weight = 0.0f;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      // Re-validate in case /estop=true or another goal arrived between handleGoal and handleAccepted.
      if (estop_latched_) {
        abort_estop = true;
        abort_depth = last_status_.depth_m();
        abort_weight = last_sensors_.sample_weight_g;
      } else if (active_goal_) {
        abort_busy = true;
        abort_depth = last_status_.depth_m();
        abort_weight = last_sensors_.sample_weight_g;
      } else {
        manual_active_ = false;
        manual_rpm_ = 0;
        manual_feed_mm_s_ = 0;
        active_goal_ = goal_handle;
        active_goal_seen_in_progress_ = false;
        current_seq_id_ = (current_seq_id_ == 0 || current_seq_id_ == 255)
          ? 1
          : static_cast<uint8_t>(current_seq_id_ + 1);
        active_seq_id_ = current_seq_id_;
        action_start_time_ = std::chrono::steady_clock::now();

        const auto goal = goal_handle->get_goal();
        timeout_sec = (goal->timeout_sec > 0.0f)
          ? static_cast<double>(goal->timeout_sec)
          : default_action_timeout_sec_;
        active_timeout_sec_ = timeout_sec;

        cmd.command = static_cast<DrillCommand>(goal->command);
        cmd.seq_id = active_seq_id_;
        cmd.target_rpm = goal->target_rpm;
        cmd.target_feed_mm_s = goal->target_feed_mm_s;

        const auto payload = encodeDrillCmd(cmd);
        sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), CAN_DLC_DRILL_CMD);
      }
    }

    if (abort_estop || abort_busy) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillExecState::ERROR);
      result->status_text = abort_estop ? "ESTOP" : "BUSY";
      result->error_code = static_cast<uint8_t>(
        abort_estop ? DrillErrorCode::ESTOP : DrillErrorCode::OK);
      result->final_depth_m = abort_depth;
      result->sample_weight_g = abort_weight;
      logEvent(
        "REJECT",
        abort_estop
          ? "Przerwano nowo przyjety cel /drill/execute: aktywacja ESTOP przed wysylka 0x201"
          : "Przerwano nowo przyjety cel /drill/execute: inna akcja zajela sterownik");
      if (goal_handle->is_active()) {
        goal_handle->abort(result);
      }
      return;
    }

    std::ostringstream oss;
    oss << "Start akcji /drill/execute: cmd=" << commandToString(cmd.command)
        << " (" << static_cast<unsigned>(cmd.command) << ")"
        << ", seq_id=" << static_cast<unsigned>(cmd.seq_id)
        << ", rpm=" << cmd.target_rpm
        << ", feed_mm_s=" << cmd.target_feed_mm_s
        << ", timeout_sec=" << formatDouble(timeout_sec, 2);
    logEvent("CMD", oss.str());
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
        const int err = errno;
        if (err == EINTR || err == EAGAIN || err == EWOULDBLOCK) {
          continue;
        }
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "Blad odczytu SocketCAN na %s: %s",
          can_interface_.c_str(),
          std::strerror(err));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      if (static_cast<size_t>(nbytes) < sizeof(struct can_frame)) {
        continue;
      }

      if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) {
        continue;
      }

      const uint32_t id = frame.can_id & CAN_SFF_MASK;
      if (id == CAN_ID_GLOBAL_ESTOP) {
        if (frame.can_dlc >= CAN_DLC_GLOBAL_ESTOP && frame.data[0] == ESTOP_TRIGGER_BYTE) {
          triggerEstopLatch(false, "CAN 0x001#01");
        }
      } else if (id == CAN_ID_DRILL_STATUS) {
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
    std::shared_ptr<GoalHandleDrillExecute> goal_for_feedback;
    bool finish_success = false;
    bool finish_error = false;
    bool estop_snapshot = false;
    bool bus_timeout_snapshot = false;
    bool log_recovered = false;
    bool log_state_change = false;
    std::string state_change_tag;
    std::string state_change_msg;
    DrillStatusFrame status_snapshot = st;
    PayloadSensorsFrame sensors_snapshot{};
    uint8_t seq_snapshot = 0;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_rx_time_ = std::chrono::steady_clock::now();
      if (bus_timed_out_) {
        bus_timed_out_ = false;
        log_recovered = true;
      }

      const bool prev_has_status = has_status_;
      const DrillStatusFrame prev_status = last_status_;

      DrillStatusFrame normalized_st = st;
      if (normalized_st.error_code != DrillErrorCode::OK &&
          normalized_st.exec_state != DrillExecState::ERROR)
      {
        normalized_st.exec_state = DrillExecState::ERROR;
      }

      const bool state_changed = !prev_has_status ||
        (normalized_st.exec_state != prev_status.exec_state) ||
        (normalized_st.error_code != prev_status.error_code);

      if (state_changed) {
        const std::string prev_str =
          prev_has_status ? execStateToString(prev_status.exec_state) : "INIT";
        const std::string next_str = execStateToString(normalized_st.exec_state);
        state_change_tag = (normalized_st.exec_state == DrillExecState::ERROR) ? "ERROR" : "STATE";

        std::ostringstream oss;
        oss << "Zmiana stanu MCU: " << prev_str << " -> " << next_str
            << " (last_seq_id=" << static_cast<unsigned>(normalized_st.last_seq_id)
            << ", error=" << errorCodeToString(normalized_st.error_code)
            << ", limits=0x" << std::uppercase << std::hex << std::setfill('0') << std::setw(2)
            << static_cast<unsigned>(normalized_st.limit_switches) << std::dec
            << ", depth_m=" << formatFloat(normalized_st.depth_m(), 3)
            << ", current_ma=" << static_cast<unsigned>(normalized_st.motor_current_ma) << ")";
        state_change_msg = oss.str();
        log_state_change = true;
      }

      has_status_ = true;
      last_status_ = normalized_st;
      status_snapshot = normalized_st;
      estop_snapshot = estop_latched_;
      bus_timeout_snapshot = bus_timed_out_;
      sensors_snapshot = last_sensors_;

      if (active_goal_) {
        const bool is_error_frame =
          (normalized_st.exec_state == DrillExecState::ERROR) ||
          (normalized_st.error_code != DrillErrorCode::OK);
        const bool is_stale_error =
          is_error_frame &&
          !active_goal_seen_in_progress_ &&
          (normalized_st.last_seq_id != active_seq_id_) &&
          prev_has_status &&
          (prev_status.exec_state == DrillExecState::ERROR) &&
          (prev_status.error_code == normalized_st.error_code) &&
          (prev_status.last_seq_id == normalized_st.last_seq_id);

        if (!is_stale_error && is_error_frame) {
          goal_to_finish = active_goal_;
          finish_error = true;
          seq_snapshot = active_seq_id_;
          active_goal_.reset();
          sendIdleCmdLocked(seq_snapshot);
        } else if (normalized_st.last_seq_id == active_seq_id_) {
          if (normalized_st.exec_state == DrillExecState::IN_PROGRESS) {
            active_goal_seen_in_progress_ = true;
            goal_for_feedback = active_goal_;
            seq_snapshot = active_seq_id_;
          } else if (normalized_st.exec_state == DrillExecState::DONE) {
            goal_to_finish = active_goal_;
            finish_success = true;
            seq_snapshot = active_seq_id_;
            active_goal_.reset();
            sendIdleCmdLocked(seq_snapshot);
          }
        }
      }
    }

    if (log_recovered) {
      logEvent("RECOVERED", "Wznowiono odbior ramek CAN z STM32");
    }
    if (log_state_change) {
      logEvent(state_change_tag, state_change_msg);
    }

    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    publishDepth(status_snapshot);
    publishDiagState(status_snapshot, sensors_snapshot, estop_snapshot, bus_timeout_snapshot);

    if (goal_for_feedback && goal_for_feedback->is_active()) {
      auto fb = std::make_shared<DrillExecute::Feedback>();
      fb->status = static_cast<uint8_t>(status_snapshot.exec_state);
      fb->status_text = execStateToString(status_snapshot.exec_state);
      fb->seq_id = seq_snapshot;
      fb->current_depth_m = status_snapshot.depth_m();
      fb->current_ma = status_snapshot.motor_current_ma;
      fb->limit_switches = status_snapshot.limit_switches;
      goal_for_feedback->publish_feedback(fb);
    }

    if (goal_to_finish) {
      auto result = std::make_shared<DrillExecute::Result>();
      result->final_status = static_cast<uint8_t>(status_snapshot.exec_state);
      result->status_text = execStateToString(status_snapshot.exec_state);
      result->error_code = static_cast<uint8_t>(status_snapshot.error_code);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = sensors_snapshot.sample_weight_g;

      if (finish_success) {
        result->success = true;
        std::ostringstream oss;
        oss << "Akcja /drill/execute zakonczona sukcesem (DONE) dla seq_id="
            << static_cast<unsigned>(seq_snapshot)
            << ", final_depth_m=" << formatFloat(result->final_depth_m, 3)
            << ", sample_weight_g=" << formatFloat(result->sample_weight_g, 1);
        logEvent("DONE", oss.str());
        if (goal_to_finish->is_active()) {
          goal_to_finish->succeed(result);
        }
      } else if (finish_error) {
        result->success = false;
        std::ostringstream oss;
        oss << "Akcja /drill/execute zakonczona bledem MCU (ERROR) dla seq_id="
            << static_cast<unsigned>(seq_snapshot)
            << ", error_code=" << static_cast<unsigned>(status_snapshot.error_code)
            << " (" << errorCodeToString(status_snapshot.error_code) << ")";
        logEvent("ERROR", oss.str());
        if (goal_to_finish->is_active()) {
          goal_to_finish->abort(result);
        }
      }
    }
  }

  void handleSensorsFrame(const PayloadSensorsFrame & sensors)
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    bool log_recovered = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_rx_time_ = std::chrono::steady_clock::now();
      if (bus_timed_out_) {
        bus_timed_out_ = false;
        log_recovered = true;
      }
      last_sensors_ = sensors;
    }

    if (log_recovered) {
      logEvent("RECOVERED", "Wznowiono odbior ramek CAN z STM32");
    }

    std_msgs::msg::Float32 weight_msg;
    weight_msg.data = sensors.sample_weight_g;
    weight_pub_->publish(weight_msg);
  }

  void publishDepth(const DrillStatusFrame & st)
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }
    std_msgs::msg::Float32 depth_msg;
    depth_msg.data = st.depth_m();
    depth_pub_->publish(depth_msg);
  }

  void publishDiagState(
    const DrillStatusFrame & st,
    const PayloadSensorsFrame & sensors,
    bool estop_latched,
    bool bus_timed_out)
  {
    if (!running_.load() || !rclcpp::ok()) {
      return;
    }

    diagnostic_msgs::msg::DiagnosticStatus diag;
    diag.name = "drill_driver_node";
    diag.hardware_id = can_interface_;

    if (estop_latched) {
      diag.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      diag.message = "ESTOP";
    } else if (bus_timed_out) {
      diag.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      diag.message = "BUS_TIMEOUT";
    } else if (st.exec_state == DrillExecState::ERROR) {
      diag.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      diag.message = execStateToString(st.exec_state);
    } else {
      diag.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      diag.message = execStateToString(st.exec_state);
    }

    auto add_kv = [&diag](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = k;
      kv.value = v;
      diag.values.push_back(kv);
    };

    add_kv("state", diag.message);
    add_kv("seq_id", std::to_string(st.last_seq_id));
    add_kv("error_code", errorCodeToString(st.error_code));
    add_kv("limit_top", st.limit_top() ? "true" : "false");
    add_kv("limit_bottom", st.limit_bottom() ? "true" : "false");
    add_kv("current_ma", std::to_string(st.motor_current_ma));
    add_kv("depth_m", formatFloat(st.depth_m(), 3));
    add_kv("sample_weight_g", formatFloat(sensors.sample_weight_g, 1));
    add_kv("motor_temp_c", formatFloat(sensors.motor_temp_c(), 1));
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
    uint8_t seq_snapshot = 0;
    double timeout_snapshot = 0.0;
    DrillStatusFrame status_snapshot{};
    PayloadSensorsFrame sensors_snapshot{};
    bool estop_snapshot = false;
    bool bus_timeout_snapshot = false;
    bool log_bus_timeout = false;
    long long bus_silence_ms = 0;
    bool log_manual_timeout = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      bus_silence_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_rx_time_).count();
      if (!bus_timed_out_ && bus_silence_ms > bus_watchdog_ms_) {
        bus_timed_out_ = true;
        log_bus_timeout = true;
      }

      if (active_goal_) {
        seq_snapshot = active_seq_id_;
        timeout_snapshot = active_timeout_sec_;
        status_snapshot = last_status_;
        sensors_snapshot = last_sensors_;

        if (active_goal_->is_canceling()) {
          goal_to_cancel = active_goal_;
          active_goal_.reset();
          sendIdleCmdLocked(seq_snapshot);
        } else {
          const double elapsed_sec = std::chrono::duration<double>(now - action_start_time_).count();
          if (elapsed_sec >= active_timeout_sec_) {
            goal_to_timeout = active_goal_;
            active_goal_.reset();
            sendIdleCmdLocked(seq_snapshot);
          } else {
            const auto goal = active_goal_->get_goal();
            DrillCmdFrame cmd{};
            cmd.command = static_cast<DrillCommand>(goal->command);
            cmd.seq_id = active_seq_id_;
            cmd.target_rpm = goal->target_rpm;
            cmd.target_feed_mm_s = goal->target_feed_mm_s;
            const auto payload = encodeDrillCmd(cmd);
            sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), CAN_DLC_DRILL_CMD);
          }
        }
      } else if (manual_active_) {
        const auto manual_silence_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
          now - last_manual_time_).count();
        if (manual_silence_ms > manual_timeout_ms_) {
          manual_active_ = false;
          manual_rpm_ = 0;
          manual_feed_mm_s_ = 0;
          sendIdleCmdLocked(current_seq_id_);
          log_manual_timeout = true;
        } else {
          DrillCmdFrame cmd{};
          cmd.command = DrillCommand::MANUAL;
          cmd.seq_id = current_seq_id_;
          cmd.target_rpm = manual_rpm_;
          cmd.target_feed_mm_s = manual_feed_mm_s_;
          const auto payload = encodeDrillCmd(cmd);
          sendCanFrame(CAN_ID_DRILL_CMD, payload.data(), CAN_DLC_DRILL_CMD);
        }
      } else {
        sendIdleCmdLocked(current_seq_id_);
      }

      status_snapshot = last_status_;
      sensors_snapshot = last_sensors_;
      estop_snapshot = estop_latched_;
      bus_timeout_snapshot = bus_timed_out_;
    }

    if (log_bus_timeout) {
      std::ostringstream oss;
      oss << "Brak ramek CAN z STM32 od " << bus_silence_ms
          << " ms (prog=" << bus_watchdog_ms_ << " ms)";
      logEvent("BUS_TIMEOUT", oss.str());
    }

    if (log_manual_timeout) {
      std::ostringstream oss;
      oss << "Zanik sygnalu /drill/cmd_manual (> " << manual_timeout_ms_
          << " ms) -> powrot do IDLE";
      logEvent("MANUAL_TIMEOUT", oss.str());
    }

    publishDiagState(status_snapshot, sensors_snapshot, estop_snapshot, bus_timeout_snapshot);

    if (goal_to_cancel) {
      std::ostringstream oss;
      oss << "Przerwano akcje /drill/execute (CANCEL) dla seq_id="
          << static_cast<unsigned>(seq_snapshot) << " -> wyslano IDLE (0x201)";
      logEvent("CANCEL", oss.str());

      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillExecState::IDLE);
      result->status_text = "CANCELED";
      result->error_code = static_cast<uint8_t>(DrillErrorCode::OK);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = sensors_snapshot.sample_weight_g;
      if (goal_to_cancel->is_active()) {
        goal_to_cancel->canceled(result);
      }
    }

    if (goal_to_timeout) {
      std::ostringstream oss;
      oss << "Przekroczono action_timeout_sec (" << formatDouble(timeout_snapshot, 2)
          << " s) dla seq_id=" << static_cast<unsigned>(seq_snapshot)
          << " -> przerwano akcje (IDLE)";
      logEvent("TIMEOUT", oss.str());

      auto result = std::make_shared<DrillExecute::Result>();
      result->success = false;
      result->final_status = static_cast<uint8_t>(DrillExecState::ERROR);
      result->status_text = "TIMEOUT";
      result->error_code = static_cast<uint8_t>(DrillErrorCode::TIMEOUT);
      result->final_depth_m = status_snapshot.depth_m();
      result->sample_weight_g = sensors_snapshot.sample_weight_g;
      if (goal_to_timeout->is_active()) {
        goal_to_timeout->abort(result);
      }
    }
  }

  std::string can_interface_;
  double default_action_timeout_sec_{30.0};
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

  bool estop_latched_{false};
  bool bus_timed_out_{false};
  bool manual_active_{false};
  bool has_status_{false};
  bool active_goal_seen_in_progress_{false};

  uint8_t current_seq_id_{0};
  uint8_t active_seq_id_{0};
  double active_timeout_sec_{30.0};

  int16_t manual_rpm_{0};
  int16_t manual_feed_mm_s_{0};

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
  std::weak_ptr<drill_control::DrillDriverNode> weak_node = node;
  rclcpp::on_shutdown([weak_node]() {
    if (auto locked = weak_node.lock()) {
      locked->shutdownDriver();
    }
  });
  rclcpp::spin(node);
  node->shutdownDriver();
  rclcpp::shutdown();
  return 0;
}