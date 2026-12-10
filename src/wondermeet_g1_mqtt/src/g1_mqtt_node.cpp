#include <rclcpp/rclcpp.hpp>
#include <unitree_hg/msg/low_state.hpp>
#include <unitree_hg/msg/bms_state.hpp>
#include <unitree_hg/msg/sport_mode_state.hpp>
#include <unitree_hg/msg/main_board_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <mosquitto.h>
#include <nlohmann/json.hpp>
#include <openssl/hmac.h>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

static const std::vector<std::pair<uint32_t, const char *>> kMotorFaults = {
  {0x00000001u, "过流"}, {0x00000002u, "瞬态过压"}, {0x00000004u, "持续过压"},
  {0x00000008u, "瞬态欠压"}, {0x00000010u, "芯片过热"}, {0x00000020u, "MOS过热或过冷"},
  {0x00000040u, "MOS温度异常"}, {0x00000080u, "壳体过热或过冷"}, {0x00000100u, "壳体温度异常"},
  {0x00000200u, "绕组过热"}, {0x00000400u, "转子编码器1错误"}, {0x00000800u, "转子编码器2错误"},
  {0x00001000u, "输出编码器错误"}, {0x00002000u, "标定或BOOT数据错误"}, {0x00004000u, "异常复位"},
  {0x00008000u, "电机锁定、主控认证错误"}, {0x00010000u, "芯片验证错误"}, {0x00020000u, "标定模式警告"},
  {0x00040000u, "通信校验错误"}, {0x00080000u, "驱动版本过低"},
  {0x40000000u, "电机端判断PC连接超时"}, {0x80000000u, "PC端判断电机断联超时"},
};

static std::string hex32(uint32_t value) {
  std::ostringstream out;
  out << "0x" << std::uppercase << std::hex << value;
  return out.str();
}

static std::string utc_now() {
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  gmtime_r(&seconds, &tm);
  const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count() % 1000000;
  std::ostringstream s;
  s << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << '.' << std::setfill('0') << std::setw(6) << micros << 'Z';
  return s.str();
}
static std::string sign(const std::string &payload, const std::string &secret) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (!HMAC(EVP_sha256(), secret.data(), static_cast<int>(secret.size()),
      reinterpret_cast<const unsigned char *>(payload.data()), payload.size(), digest, &length))
    throw std::runtime_error("HMAC signing failed");
  std::ostringstream s;
  for (unsigned int i = 0; i < length; ++i)
    s << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned int>(digest[i]);
  return s.str();
}
class G1MqttNode : public rclcpp::Node {
 public:
  explicit G1MqttNode(const rclcpp::NodeOptions &options) : Node("wondermeet_g1_mqtt", options) {
    number_ = declare_parameter<std::string>("device_number", "G1-001");
    const auto host = declare_parameter<std::string>("mqtt_host", "192.168.1.113");
    const int port = declare_parameter<int>("mqtt_port", 1883);
    const auto prefix = declare_parameter<std::string>("topic_prefix", "wondermeet/robot");
    low_topic_ = declare_parameter<std::string>("lowstate_topic", "/lf/lowstate");
    bms_topic_ = declare_parameter<std::string>("bms_topic", "/lf/bmsstate");
    sport_topic_ = declare_parameter<std::string>("sportstate_topic", "/sportmodestate");
    selftest_topic_ = declare_parameter<std::string>("selftest_topic", "/selftest");
    battery_alarm_topic_ = declare_parameter<std::string>("battery_alarm_topic", "/lf/battery_alarm");
    mainboard_topic_ = declare_parameter<std::string>("mainboard_topic", "/lf/mainboardstate");
    const auto secret_path = declare_parameter<std::string>("token_file", "");
    const double period = declare_parameter<double>("publish_period", 1.0);
    low_timeout_ = declare_parameter<double>("lowstate_timeout", 3.0);
    bms_timeout_ = declare_parameter<double>("bms_timeout", 10.0);
    if (!std::regex_match(number_, std::regex("[A-Za-z0-9_-]{1,32}")) || host.empty() ||
        port < 1 || port > 65535 || prefix.empty() || prefix.back() == '/' ||
        prefix.find_first_of("+#") != std::string::npos || !std::isfinite(period) ||
        period < 0.1 || period > 3.0 || !std::isfinite(low_timeout_) || low_timeout_ <= 0 ||
        !std::isfinite(bms_timeout_) || bms_timeout_ <= 0)
      throw std::runtime_error("Invalid node parameters (publish_period must be 0.1 to 3 seconds)");
    if (const auto value = std::getenv("WONDERMEET_BRIDGE_TOKEN")) secret_ = value;
    if (secret_.empty()) {
      std::string path = secret_path;
      if (path.empty()) {
        const auto home = std::getenv("HOME");
        path = std::string(home ? home : ".") + "/.config/wondermeet/bridge_token";
      }
      std::ifstream file(path);
      std::getline(file, secret_);
      if (!secret_.empty() && secret_.back() == '\r') secret_.pop_back();
    }
    if (secret_.size() < 32) throw std::runtime_error("Missing shared secret: set token_file or WONDERMEET_BRIDGE_TOKEN (32+ characters)");
    mqtt_topic_ = prefix + "/" + number_ + "/state";
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    low_sub_ = create_subscription<unitree_hg::msg::LowState>(low_topic_, qos,
      [this](unitree_hg::msg::LowState::ConstSharedPtr message) {
        if (!low_ || message->tick != low_->tick) {
          low_ = std::move(message);
          low_received_ = Clock::now();
          observed_at_ = utc_now();
        }
      });
    bms_sub_ = create_subscription<unitree_hg::msg::BmsState>(bms_topic_, qos,
      [this](unitree_hg::msg::BmsState::ConstSharedPtr message) {
        bms_ = std::move(message);
        bms_received_ = Clock::now();
      });
    sport_sub_ = create_subscription<unitree_hg::msg::SportModeState>(sport_topic_, qos,
      [this](unitree_hg::msg::SportModeState::ConstSharedPtr message) {
        sport_ = std::move(message);
        sport_received_ = Clock::now();
        sport_observed_at_ = utc_now();
      });
    selftest_sub_ = create_subscription<std_msgs::msg::String>(selftest_topic_, qos,
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        selftest_raw_ = message->data;
        selftest_received_ = Clock::now();
      });
    battery_alarm_sub_ = create_subscription<std_msgs::msg::String>(battery_alarm_topic_, qos,
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        battery_alarm_raw_ = message->data;
        battery_alarm_received_ = Clock::now();
      });
    mainboard_sub_ = create_subscription<unitree_hg::msg::MainBoardState>(mainboard_topic_, qos,
      [this](unitree_hg::msg::MainBoardState::ConstSharedPtr message) {
        mainboard_state_ = message->state;
        mainboard_received_ = Clock::now();
      });
    mqtt_ = mosquitto_new(("wondermeet-g1-" + number_).c_str(), true, this);
    if (!mqtt_) throw std::runtime_error("Cannot create MQTT client");
    mosquitto_connect_callback_set(mqtt_, [](mosquitto *, void *userdata, int rc) {
      auto *self = static_cast<G1MqttNode *>(userdata);
      self->connected_ = rc == 0;
      std::cerr << "MQTT " << (rc == 0 ? "connected" : "connection refused") << " (" << rc << ")\n";
    });
    mosquitto_disconnect_callback_set(mqtt_, [](mosquitto *, void *userdata, int) {
      auto *self = static_cast<G1MqttNode *>(userdata);
      self->connected_ = false;
      if (!self->stopping_) std::cerr << "MQTT disconnected; retrying\n";
    });
    mosquitto_reconnect_delay_set(mqtt_, 1, 30, true);
    const int rc = mosquitto_connect_async(mqtt_, host.c_str(), port, 30);
    if (rc != MOSQ_ERR_SUCCESS) {
      mosquitto_destroy(mqtt_); mqtt_ = nullptr;
      throw std::runtime_error("MQTT connect initialization failed");
    }
    if (mosquitto_loop_start(mqtt_) != MOSQ_ERR_SUCCESS) {
      mosquitto_destroy(mqtt_); mqtt_ = nullptr;
      throw std::runtime_error("MQTT network loop failed");
    }
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period)), [this]() { publish_state(); });
    RCLCPP_INFO(get_logger(), "Read-only %s + %s -> %s:%d/%s", low_topic_.c_str(),
      bms_topic_.c_str(), host.c_str(), port, mqtt_topic_.c_str());
  }
  ~G1MqttNode() override {
    stopping_ = true;
    if (timer_) timer_->cancel();
    if (mqtt_) {
      mosquitto_disconnect(mqtt_);
      mosquitto_loop_stop(mqtt_, true);
      mosquitto_destroy(mqtt_);
    }
  }
 private:
  void publish_state() {
    if (!connected_) return;
    if (!low_ || std::chrono::duration<double>(Clock::now() - low_received_).count() > low_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "No fresh LowState; publishing paused");
      return;
    }
    if (observed_at_ == last_published_) return;
    Json temperature = nullptr;
    // LowState contains reserved slots beyond the fitted G1 joints.
    const size_t joint_count = low_->mode_machine == 4 ? 23 :
      ((low_->mode_machine == 5 || low_->mode_machine == 6) ? 29 : 0);
    Json faults = Json::array();
    bool has_fault = false;
    bool has_warning = false;
    uint32_t known_fault_bits = 0;
    for (const auto &[mask, unused] : kMotorFaults) known_fault_bits |= mask;
    for (size_t index = 0; index < joint_count; ++index) {
      const auto &motor = low_->motor_state[index];
      const uint32_t raw_faults = motor.motorstate;
      for (const auto &[mask, label] : kMotorFaults) {
        if ((raw_faults & mask) == 0) continue;
        const bool warning = mask == 0x00020000u;
        if (warning) has_warning = true; else has_fault = true;
        faults.push_back({
          {"code", "G1_MOTOR_" + std::to_string(index) + "_" + hex32(mask)},
          {"message", "电机 " + std::to_string(index) + "：" + label + "（原始码 " + hex32(raw_faults) + "）"},
          {"severity", warning ? "warning" : "fault"},
          {"source", "Unitree MotorState.motorstate"},
          {"raw_value", raw_faults},
        });
      }
      if ((raw_faults & ~known_fault_bits) != 0) {
        has_fault = true;
        faults.push_back({
          {"code", "G1_MOTOR_" + std::to_string(index) + "_UNKNOWN_" + hex32(raw_faults & ~known_fault_bits)},
          {"message", "电机 " + std::to_string(index) + "：未识别错误位 " + hex32(raw_faults & ~known_fault_bits) + "（原始码 " + hex32(raw_faults) + "）"},
          {"severity", "fault"}, {"source", "Unitree MotorState.motorstate"}, {"raw_value", raw_faults},
        });
      }
      for (const auto raw : motor.temperature) {
        const auto value = static_cast<double>(raw);
        if (std::isfinite(value) && value >= -50 && value <= 200 &&
            (temperature.is_null() || value > temperature.get<double>())) temperature = value;
      }
    }
    const auto meaningful_text = [](const std::string &value) {
      return !value.empty() && value != "0" && value != "OK" && value != "ok" &&
        value != "normal" && value != "正常" && value != "无故障";
    };
    if (meaningful_text(selftest_raw_)) {
      faults.push_back({{"code", "G1_SELFTEST_RAW"}, {"message", "自测话题：" + selftest_raw_},
        {"severity", "warning"}, {"source", selftest_topic_}});
      has_warning = true;
    }
    if (meaningful_text(battery_alarm_raw_)) {
      faults.push_back({{"code", "G1_BATTERY_ALARM_RAW"}, {"message", "电池告警话题：" + battery_alarm_raw_},
        {"severity", "fault"}, {"source", battery_alarm_topic_}});
      has_fault = true;
    }
    Json battery = nullptr;
    if (bms_ && std::chrono::duration<double>(Clock::now() - bms_received_).count() <= bms_timeout_ && bms_->soc <= 100)
      battery = static_cast<double>(bms_->soc);
    const bool sport_fresh = sport_ &&
      std::chrono::duration<double>(Clock::now() - sport_received_).count() <= 3.0;
    Json state = {{"observed_at", observed_at_}, {"battery_percent", battery},
      {"temperature", temperature}, {"temperature_source", "motor_max"},
      {"operating_state", "unknown"}, {"mode_machine", low_->mode_machine},
      {"fsm_id", sport_fresh ? Json(sport_->fsm_id) : Json(nullptr)},
      {"fsm_mode", sport_fresh ? Json(sport_->fsm_mode) : Json(nullptr)},
      {"task_id", sport_fresh ? Json(sport_->task_id) : Json(nullptr)},
      {"task_time", sport_fresh && std::isfinite(sport_->task_time) ? Json(sport_->task_time) : Json(nullptr)},
      {"motion_observed_at", sport_ ? Json(sport_observed_at_) : Json(nullptr)},
      {"motion_state_status", sport_fresh ? "fresh" : sport_ ? "timeout" : "unavailable"},
      {"health_status", has_fault ? "fault" : has_warning ? "warning" : "unknown"}, {"faults", faults},
      {"selftest_raw", selftest_raw_.empty() ? Json(nullptr) : Json(selftest_raw_)},
      {"battery_alarm_raw", battery_alarm_raw_.empty() ? Json(nullptr) : Json(battery_alarm_raw_)},
      {"mainboard_state_raw", mainboard_state_},
      {"diagnostic_scope", "已启用 MotorState.motorstate 官方电机故障位，并只读订阅 /selftest、/lf/battery_alarm、/lf/mainboardstate；自测和电池原始文本按实机有效样本解读。"}};
    Json payload = {{"schema", "wondermeet.g1.v1"}, {"brand", "unitree"}, {"model", "G1"},
      {"device_number", number_}, {"state", state}};
    const auto body = payload.dump();
    const auto envelope = Json{{"payload", body}, {"signature", sign(body, secret_)}}.dump();
    const int rc = mosquitto_publish(mqtt_, nullptr, mqtt_topic_.c_str(),
      static_cast<int>(envelope.size()), envelope.data(), 1, false);
    if (rc == MOSQ_ERR_SUCCESS) {
      last_published_ = observed_at_;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "Telemetry sent: battery=%s, motor max=%s",
        battery.dump().c_str(), temperature.dump().c_str());
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "MQTT publish failed (%d)", rc);
    }
  }
  mosquitto *mqtt_{nullptr};
  std::atomic<bool> connected_{false}, stopping_{false};
  std::string secret_, number_, mqtt_topic_, low_topic_, bms_topic_, sport_topic_, selftest_topic_, battery_alarm_topic_, mainboard_topic_, sport_observed_at_, selftest_raw_, battery_alarm_raw_, observed_at_, last_published_;
  double low_timeout_{3.0}, bms_timeout_{10.0};
  Clock::time_point low_received_{}, bms_received_{}, sport_received_{}, selftest_received_{}, battery_alarm_received_{}, mainboard_received_{};
  unitree_hg::msg::LowState::ConstSharedPtr low_;
  unitree_hg::msg::BmsState::ConstSharedPtr bms_;
  unitree_hg::msg::SportModeState::ConstSharedPtr sport_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr low_sub_;
  rclcpp::Subscription<unitree_hg::msg::BmsState>::SharedPtr bms_sub_;
  rclcpp::Subscription<unitree_hg::msg::SportModeState>::SharedPtr sport_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr selftest_sub_, battery_alarm_sub_;
  rclcpp::Subscription<unitree_hg::msg::MainBoardState>::SharedPtr mainboard_sub_;
  std::array<uint32_t, 6> mainboard_state_{};
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS) return 1;
  int result = 0;
  try {
    rclcpp::NodeOptions options;
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    auto node = std::make_shared<G1MqttNode>(options);
    rclcpp::spin(node);
    node.reset();
  } catch (const std::exception &error) {
    if (rclcpp::ok()) { std::cerr << error.what() << '\n'; result = 1; }
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  mosquitto_lib_cleanup();
  return result;
}
