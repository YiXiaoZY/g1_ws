#include <mosquitto.h>
#include <nlohmann/json.hpp>
#include <openssl/crypto.h>
#include <openssl/hmac.h>
#include <yaml-cpp/yaml.h>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <unistd.h>

using Json = nlohmann::json;
using SteadyClock = std::chrono::steady_clock;
using SystemClock = std::chrono::system_clock;

static volatile std::sig_atomic_t g_exit_requested = 0;

static void signal_handler(int) {
  g_exit_requested = 1;
}

static std::string utc_now() {
  const auto now = SystemClock::now();
  const auto seconds = SystemClock::to_time_t(now);

  std::tm tm{};
  gmtime_r(&seconds, &tm);

  const auto micros =
      std::chrono::duration_cast<std::chrono::microseconds>(
          now.time_since_epoch())
          .count() %
      1000000;

  std::ostringstream output;
  output << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S")
         << '.'
         << std::setfill('0')
         << std::setw(6)
         << micros
         << 'Z';

  return output.str();
}

static std::string hmac_sha256(
    const std::string &payload,
    const std::string &secret) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int digest_length = 0;

  if (!HMAC(
          EVP_sha256(),
          secret.data(),
          static_cast<int>(secret.size()),
          reinterpret_cast<const unsigned char *>(payload.data()),
          payload.size(),
          digest,
          &digest_length)) {
    throw std::runtime_error("HMAC-SHA256 calculation failed");
  }

  std::ostringstream output;
  for (unsigned int i = 0; i < digest_length; ++i) {
    output << std::hex
           << std::setw(2)
           << std::setfill('0')
           << static_cast<unsigned int>(digest[i]);
  }

  return output.str();
}

static bool secure_equal(
    const std::string &left,
    const std::string &right) {
  if (left.size() != right.size()) {
    return false;
  }

  return CRYPTO_memcmp(
             left.data(),
             right.data(),
             left.size()) == 0;
}

static bool parse_iso8601(
    const std::string &value,
    SystemClock::time_point &result) {
  if (value.size() < 20) {
    return false;
  }

  std::tm tm{};
  std::istringstream base_input(value.substr(0, 19));
  base_input >> std::get_time(&tm, "%Y-%m-%dT%H:%M:%S");

  if (base_input.fail()) {
    return false;
  }

  std::size_t position = 19;
  long long nanoseconds = 0;
  int fraction_digits = 0;

  if (position < value.size() && value[position] == '.') {
    ++position;

    while (position < value.size() &&
           std::isdigit(static_cast<unsigned char>(value[position]))) {
      if (fraction_digits < 9) {
        nanoseconds =
            nanoseconds * 10 + (value[position] - '0');
        ++fraction_digits;
      }
      ++position;
    }

    while (fraction_digits < 9) {
      nanoseconds *= 10;
      ++fraction_digits;
    }
  }

  int timezone_offset_seconds = 0;

  if (position < value.size() &&
      (value[position] == 'Z' || value[position] == 'z')) {
    ++position;
  } else {
    if (position + 6 != value.size()) {
      return false;
    }

    const char sign = value[position];

    if ((sign != '+' && sign != '-') ||
        value[position + 3] != ':') {
      return false;
    }

    const std::string hour_text = value.substr(position + 1, 2);
    const std::string minute_text = value.substr(position + 4, 2);

    if (!std::isdigit(static_cast<unsigned char>(hour_text[0])) ||
        !std::isdigit(static_cast<unsigned char>(hour_text[1])) ||
        !std::isdigit(static_cast<unsigned char>(minute_text[0])) ||
        !std::isdigit(static_cast<unsigned char>(minute_text[1]))) {
      return false;
    }

    const int hours = std::stoi(hour_text);
    const int minutes = std::stoi(minute_text);

    if (hours > 23 || minutes > 59) {
      return false;
    }

    timezone_offset_seconds = hours * 3600 + minutes * 60;

    if (sign == '-') {
      timezone_offset_seconds = -timezone_offset_seconds;
    }

    position += 6;
  }

  if (position != value.size()) {
    return false;
  }

  const std::time_t utc_seconds = timegm(&tm);

  result =
      SystemClock::from_time_t(utc_seconds) +
      std::chrono::nanoseconds(nanoseconds) -
      std::chrono::seconds(timezone_offset_seconds);

  return true;
}

struct Config {
  std::string device_number{"G1-001"};
  std::string mqtt_host{"192.168.1.113"};
  int mqtt_port{1883};
  std::string topic_prefix{"wondermeet/robot"};
  std::string network_interface{"eth0"};
  std::string token_file;

  // 下面三项是最常修改的运动速度参数。
  double forward_speed{0.5};   // m/s
  double lateral_speed{0.2};   // m/s
  double yaw_speed{0.5};       // rad/s

  double move_watchdog{0.5};   // 秒
  double velocity_duration{0.25};
  double rpc_timeout{1.0};
};

template <typename T>
static void read_yaml_value(
    const YAML::Node &node,
    const char *name,
    T &destination) {
  if (node[name]) {
    destination = node[name].as<T>();
  }
}

static Config load_config(const std::string &path) {
  const YAML::Node root = YAML::LoadFile(path);

  YAML::Node parameters =
      root["wondermeet_g1_control"]["ros__parameters"];

  if (!parameters) {
    throw std::runtime_error(
        "Missing wondermeet_g1_control.ros__parameters in " + path);
  }

  Config config;

  read_yaml_value(
      parameters, "device_number", config.device_number);
  read_yaml_value(
      parameters, "mqtt_host", config.mqtt_host);
  read_yaml_value(
      parameters, "mqtt_port", config.mqtt_port);
  read_yaml_value(
      parameters, "topic_prefix", config.topic_prefix);
  read_yaml_value(
      parameters, "network_interface", config.network_interface);
  read_yaml_value(
      parameters, "token_file", config.token_file);
  read_yaml_value(
      parameters, "forward_speed", config.forward_speed);
  read_yaml_value(
      parameters, "lateral_speed", config.lateral_speed);
  read_yaml_value(
      parameters, "yaw_speed", config.yaw_speed);
  read_yaml_value(
      parameters, "move_watchdog", config.move_watchdog);
  read_yaml_value(
      parameters, "velocity_duration", config.velocity_duration);
  read_yaml_value(
      parameters, "rpc_timeout", config.rpc_timeout);

  if (!std::regex_match(
          config.device_number,
          std::regex("[A-Za-z0-9_-]{1,32}"))) {
    throw std::runtime_error("Invalid device_number");
  }

  if (config.mqtt_host.empty() ||
      config.mqtt_port < 1 ||
      config.mqtt_port > 65535) {
    throw std::runtime_error("Invalid MQTT configuration");
  }

  if (config.topic_prefix.empty() ||
      config.topic_prefix.back() == '/' ||
      config.topic_prefix.find_first_of("+#") != std::string::npos) {
    throw std::runtime_error("Invalid topic_prefix");
  }

  if (config.network_interface.empty()) {
    throw std::runtime_error("network_interface must not be empty");
  }

  if (!std::isfinite(config.forward_speed) ||
      config.forward_speed <= 0 ||
      !std::isfinite(config.lateral_speed) ||
      config.lateral_speed <= 0 ||
      !std::isfinite(config.yaw_speed) ||
      config.yaw_speed <= 0) {
    throw std::runtime_error("Movement speeds must be positive");
  }

  if (!std::isfinite(config.move_watchdog) ||
      config.move_watchdog < 0.2 ||
      config.move_watchdog > 2.0) {
    throw std::runtime_error(
        "move_watchdog must be between 0.2 and 2.0 seconds");
  }

  if (!std::isfinite(config.velocity_duration) ||
      config.velocity_duration < 0.1 ||
      config.velocity_duration > 1.0) {
    throw std::runtime_error(
        "velocity_duration must be between 0.1 and 1.0 seconds");
  }

  if (!std::isfinite(config.rpc_timeout) ||
      config.rpc_timeout < 0.1 ||
      config.rpc_timeout > 10.0) {
    throw std::runtime_error(
        "rpc_timeout must be between 0.1 and 10.0 seconds");
  }

  return config;
}

static std::string load_secret(const Config &config) {
  if (const char *value =
          std::getenv("WONDERMEET_BRIDGE_TOKEN")) {
    if (*value) {
      const std::string secret(value);

      if (secret.size() < 32) {
        throw std::runtime_error(
            "WONDERMEET_BRIDGE_TOKEN must contain at least 32 characters");
      }

      return secret;
    }
  }

  std::string path = config.token_file;

  if (path.empty()) {
    const char *user_home = std::getenv("HOME");
    path =
        std::string(user_home ? user_home : ".") +
        "/.config/wondermeet/bridge_token";
  }

  std::ifstream input(path);
  std::string secret;
  std::getline(input, secret);

  if (!secret.empty() && secret.back() == '\r') {
    secret.pop_back();
  }

  if (secret.size() < 32) {
    throw std::runtime_error(
        "Missing bridge token or token shorter than 32 characters: " +
        path);
  }

  return secret;
}

struct PendingCommand {
  enum class Kind {
    Command,
    EmergencyStop
  };

  Kind kind{Kind::Command};
  std::string emergency_reason;

  std::string session_id;
  std::int64_t sequence{0};
  std::string action;
  std::string state;
  std::vector<std::string> directions;

  SystemClock::time_point issued_at{};
  SystemClock::time_point expires_at{};
  SteadyClock::time_point received_at{SteadyClock::now()};
};

class G1ControlBridge {
 public:
  explicit G1ControlBridge(Config config)
      : config_(std::move(config)),
        secret_(load_secret(config_)),
        control_topic_(
            config_.topic_prefix + "/" +
            config_.device_number + "/control"),
        ack_topic_(control_topic_ + "/ack") {
    unitree::robot::ChannelFactory::Instance()->Init(
        0, config_.network_interface);

    client_ =
        std::make_unique<unitree::robot::g1::LocoClient>();

    client_->Init();
    client_->SetTimeout(
        static_cast<float>(config_.rpc_timeout));

    mqtt_ = mosquitto_new(
        ("wondermeet-g1-control-" +
         config_.device_number + "-" +
         std::to_string(getpid()))
            .c_str(),
        true,
        this);

    if (!mqtt_) {
      throw std::runtime_error(
          "Cannot create MQTT control client");
    }

    mosquitto_connect_callback_set(
        mqtt_,
        [](mosquitto *mqtt, void *userdata, int result) {
          auto *self =
              static_cast<G1ControlBridge *>(userdata);
          self->on_connect(mqtt, result);
        });

    mosquitto_disconnect_callback_set(
        mqtt_,
        [](mosquitto *, void *userdata, int result) {
          auto *self =
              static_cast<G1ControlBridge *>(userdata);
          self->on_disconnect(result);
        });

    mosquitto_subscribe_callback_set(
        mqtt_,
        [](mosquitto *, void *, int, int count,
           const int *granted_qos) {
          bool accepted = count > 0;

          for (int i = 0; i < count; ++i) {
            accepted =
                accepted && granted_qos[i] >= 0 &&
                granted_qos[i] < 128;
          }

          std::cerr
              << "MQTT control subscription "
              << (accepted ? "ready" : "rejected")
              << '\n';
        });

    mosquitto_message_callback_set(
        mqtt_,
        [](mosquitto *, void *userdata,
           const mosquitto_message *message) {
          auto *self =
              static_cast<G1ControlBridge *>(userdata);
          self->on_message(message);
        });

    mosquitto_reconnect_delay_set(
        mqtt_, 1, 30, true);

    const int connect_result = mosquitto_connect_async(
        mqtt_,
        config_.mqtt_host.c_str(),
        config_.mqtt_port,
        30);

    if (connect_result != MOSQ_ERR_SUCCESS) {
      mosquitto_destroy(mqtt_);
      mqtt_ = nullptr;

      throw std::runtime_error(
          "MQTT connection initialization failed: " +
          std::string(mosquitto_strerror(connect_result)));
    }

    const int loop_result = mosquitto_loop_start(mqtt_);

    if (loop_result != MOSQ_ERR_SUCCESS) {
      mosquitto_destroy(mqtt_);
      mqtt_ = nullptr;

      throw std::runtime_error(
          "MQTT network loop failed: " +
          std::string(mosquitto_strerror(loop_result)));
    }

    worker_ =
        std::thread([this]() { worker_loop(); });

    std::cerr
        << "Control topic: " << control_topic_ << '\n'
        << "ACK topic: " << ack_topic_ << '\n'
        << "Unitree interface: "
        << config_.network_interface << '\n'
        << "Speeds: vx=" << config_.forward_speed
        << " m/s, vy=" << config_.lateral_speed
        << " m/s, omega=" << config_.yaw_speed
        << " rad/s\n";
  }

  ~G1ControlBridge() {
    stopping_ = true;

    if (mqtt_) {
      mosquitto_disconnect(mqtt_);
      mosquitto_loop_stop(mqtt_, true);
    }

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      worker_shutdown_ = true;
      queue_.clear();
    }

    queue_condition_.notify_all();

    if (worker_.joinable()) {
      worker_.join();
    }

    if (mqtt_) {
      mosquitto_destroy(mqtt_);
      mqtt_ = nullptr;
    }

    client_.reset();

    unitree::robot::ChannelFactory::Instance()->Release();
  }

 private:
  void on_connect(mosquitto *mqtt, int result) {
    connected_ = result == 0;

    if (result != 0) {
      std::cerr
          << "MQTT connection refused: "
          << result << '\n';
      return;
    }

    const int subscribe_result =
        mosquitto_subscribe(
            mqtt,
            nullptr,
            control_topic_.c_str(),
            1);

    if (subscribe_result != MOSQ_ERR_SUCCESS) {
      std::cerr
          << "MQTT subscribe failed: "
          << mosquitto_strerror(subscribe_result)
          << '\n';
    } else {
      std::cerr << "MQTT control connected\n";
    }
  }

  void on_disconnect(int result) {
    connected_ = false;

    if (stopping_) {
      return;
    }

    std::cerr
        << "MQTT disconnected (" << result
        << "); requesting safety stop\n";

    enqueue_emergency_stop("mqtt_disconnected");
  }

  bool verify_envelope(
      const std::string &raw_message,
      std::string &payload) const {
    const Json envelope = Json::parse(raw_message);

    if (!envelope.is_object() ||
        !envelope.contains("payload") ||
        !envelope["payload"].is_string() ||
        !envelope.contains("signature") ||
        !envelope["signature"].is_string()) {
      return false;
    }

    payload = envelope["payload"].get<std::string>();

    const std::string received_signature =
        envelope["signature"].get<std::string>();

    const std::string expected_signature =
        hmac_sha256(payload, secret_);

    return secure_equal(
        received_signature,
        expected_signature);
  }

  void on_message(
      const mosquitto_message *message) {
    if (!message ||
        !message->topic ||
        message->payloadlen <= 0 ||
        message->payloadlen > 65536) {
      std::cerr << "Rejected invalid MQTT message size\n";
      return;
    }

    try {
      const std::string raw_message(
          static_cast<const char *>(message->payload),
          static_cast<std::size_t>(message->payloadlen));

      std::string payload;

      if (!verify_envelope(raw_message, payload)) {
        std::cerr
            << "Rejected command with invalid signature\n";
        return;
      }

      const Json root = Json::parse(payload);

      if (root.value("schema", "") !=
              "wondermeet.control.v1" ||
          root.value("brand", "") != "unitree" ||
          root.value("model", "") != "G1" ||
          root.value("device_number", "") !=
              config_.device_number ||
          !root.contains("command") ||
          !root["command"].is_object()) {
        std::cerr
            << "Rejected command with invalid identity or schema\n";
        return;
      }

      const Json &command = root["command"];

      if (!command.contains("session_id") ||
          !command["session_id"].is_string() ||
          !command.contains("sequence") ||
          !(command["sequence"].is_number_integer() ||
            command["sequence"].is_number_unsigned()) ||
          !command.contains("action") ||
          !command["action"].is_string()) {
        std::cerr
            << "Rejected command with missing common fields\n";
        return;
      }

      PendingCommand pending;
      pending.session_id =
          command["session_id"].get<std::string>();
      pending.sequence =
          command["sequence"].get<std::int64_t>();
      pending.action =
          command["action"].get<std::string>();
      pending.received_at = SteadyClock::now();

      if (pending.session_id.empty() ||
          pending.session_id.size() > 128 ||
          pending.sequence < 0) {
        std::cerr
            << "Rejected invalid session_id or sequence\n";
        return;
      }

      if (pending.action != "stop") {
        if (!command.contains("issued_at") ||
            !command["issued_at"].is_string() ||
            !command.contains("expires_at") ||
            !command["expires_at"].is_string() ||
            !parse_iso8601(
                command["issued_at"].get<std::string>(),
                pending.issued_at) ||
            !parse_iso8601(
                command["expires_at"].get<std::string>(),
                pending.expires_at)) {
          publish_ack(
              pending,
              "rejected",
              "invalid_timestamp",
              "issued_at or expires_at is invalid",
              std::nullopt,
              Json::object(),
              false);
          return;
        }
      }

      if (pending.action == "state") {
        if (!command.contains("state") ||
            !command["state"].is_string()) {
          publish_ack(
              pending,
              "rejected",
              "invalid_state",
              "state field is required",
              std::nullopt,
              Json::object(),
              false);
          return;
        }

        pending.state =
            command["state"].get<std::string>();

        static const std::set<std::string> allowed_states = {
            "damp",
            "stand_up",
            "start",
            "squat_up",
            "zero_torque"};

        if (allowed_states.count(pending.state) == 0) {
          publish_ack(
              pending,
              "rejected",
              "unsupported_state",
              "Unsupported state: " + pending.state,
              std::nullopt,
              Json::object(),
              false);
          return;
        }
      } else if (pending.action == "move") {
        if (command.value("speed", "") != "default") {
          publish_ack(
              pending,
              "rejected",
              "unsupported_speed",
              "Only speed=default is supported",
              std::nullopt,
              Json::object(),
              false);
          return;
        }

        const bool has_direction =
            command.contains("direction");
        const bool has_directions =
            command.contains("directions");

        if (has_direction == has_directions) {
          publish_ack(
              pending,
              "rejected",
              "invalid_directions",
              "Provide exactly one of direction or directions",
              std::nullopt,
              Json::object(),
              false);
          return;
        }

        if (has_direction) {
          if (!command["direction"].is_string()) {
            throw std::runtime_error(
                "direction must be a string");
          }

          pending.directions.push_back(
              command["direction"].get<std::string>());
        } else {
          if (!command["directions"].is_array() ||
              command["directions"].empty() ||
              command["directions"].size() > 6) {
            throw std::runtime_error(
                "directions must be a non-empty array");
          }

          for (const auto &direction :
               command["directions"]) {
            if (!direction.is_string()) {
              throw std::runtime_error(
                  "Every direction must be a string");
            }

            pending.directions.push_back(
                direction.get<std::string>());
          }
        }

        static const std::set<std::string>
            allowed_directions = {
                "forward",
                "backward",
                "left",
                "right",
                "turn_left",
                "turn_right"};

        std::set<std::string> unique_directions;

        for (const auto &direction :
             pending.directions) {
          if (allowed_directions.count(direction) == 0) {
            publish_ack(
                pending,
                "rejected",
                "unsupported_direction",
                "Unsupported direction: " + direction,
                std::nullopt,
                Json::object(),
                false);
            return;
          }

          unique_directions.insert(direction);
        }

        pending.directions.assign(
            unique_directions.begin(),
            unique_directions.end());
      } else if (pending.action != "stop") {
        publish_ack(
            pending,
            "rejected",
            "unsupported_action",
            "Unsupported action: " + pending.action,
            std::nullopt,
            Json::object(),
            false);
        return;
      }

      enqueue_command(std::move(pending));
    } catch (const std::exception &error) {
      std::cerr
          << "Rejected malformed command: "
          << error.what() << '\n';
    }
  }

  void enqueue_command(PendingCommand command) {
    bool accepted = true;

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);

      if (command.action == "stop") {
        queue_.erase(
            std::remove_if(
                queue_.begin(),
                queue_.end(),
                [](const PendingCommand &queued) {
                  return queued.kind ==
                             PendingCommand::Kind::Command &&
                         queued.action == "move";
                }),
            queue_.end());

        queue_.push_front(std::move(command));
      } else if (command.action == "state") {
        queue_.erase(
            std::remove_if(
                queue_.begin(),
                queue_.end(),
                [](const PendingCommand &queued) {
                  return queued.kind ==
                             PendingCommand::Kind::Command &&
                         queued.action == "move";
                }),
            queue_.end());

        if (queue_.size() >= 128) {
          accepted = false;
        } else {
          queue_.push_back(std::move(command));
        }
      } else {
        queue_.erase(
            std::remove_if(
                queue_.begin(),
                queue_.end(),
                [&](const PendingCommand &queued) {
                  return queued.kind ==
                             PendingCommand::Kind::Command &&
                         queued.action == "move" &&
                         queued.session_id ==
                             command.session_id;
                }),
            queue_.end());

        if (queue_.size() >= 128) {
          accepted = false;
        } else {
          queue_.push_back(std::move(command));
        }
      }
    }

    if (!accepted) {
      std::cerr << "Control queue full; command rejected\n";
      return;
    }

    queue_condition_.notify_one();
  }

  void enqueue_emergency_stop(
      const std::string &reason) {
    PendingCommand command;
    command.kind =
        PendingCommand::Kind::EmergencyStop;
    command.emergency_reason = reason;

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);

      queue_.erase(
          std::remove_if(
              queue_.begin(),
              queue_.end(),
              [](const PendingCommand &queued) {
                return queued.kind ==
                           PendingCommand::Kind::Command &&
                       queued.action == "move";
              }),
          queue_.end());

      queue_.push_front(std::move(command));
    }

    queue_condition_.notify_one();
  }

  std::string cache_key(
      const PendingCommand &command) const {
    return command.session_id + "\n" +
           std::to_string(command.sequence);
  }

  void remember_result(
      const std::string &key,
      const std::string &envelope) {
    if (ack_cache_.count(key) == 0) {
      ack_cache_order_.push_back(key);
    }

    ack_cache_[key] = envelope;

    while (ack_cache_order_.size() > 256) {
      ack_cache_.erase(ack_cache_order_.front());
      ack_cache_order_.pop_front();
    }
  }

  bool publish_raw_ack(
      const std::string &envelope) {
    if (!mqtt_ || !connected_) {
      return false;
    }

    const int result = mosquitto_publish(
        mqtt_,
        nullptr,
        ack_topic_.c_str(),
        static_cast<int>(envelope.size()),
        envelope.data(),
        1,
        false);

    if (result != MOSQ_ERR_SUCCESS) {
      std::cerr
          << "ACK publish failed: "
          << mosquitto_strerror(result)
          << '\n';
      return false;
    }

    return true;
  }

  std::string build_ack_envelope(
      const PendingCommand &command,
      const std::string &status,
      const std::string &code,
      const std::string &message,
      std::optional<std::int32_t> return_code,
      const Json &details) const {
    Json ack = {
        {"session_id", command.session_id},
        {"sequence", command.sequence},
        {"action", command.action},
        {"status", status},
        {"code", code},
        {"message", message},
        {"processed_at", utc_now()}};

    if (return_code.has_value()) {
      ack["return_code"] = *return_code;
    } else {
      ack["return_code"] = nullptr;
    }

    if (!command.state.empty()) {
      ack["state"] = command.state;
    }

    if (!command.directions.empty()) {
      ack["directions"] = command.directions;
    }

    if (!details.empty()) {
      ack["details"] = details;
    }

    const Json body_json = {
        {"schema", "wondermeet.control.ack.v1"},
        {"brand", "unitree"},
        {"model", "G1"},
        {"device_number", config_.device_number},
        {"ack", ack}};

    const std::string body = body_json.dump();

    return Json{
        {"payload", body},
        {"signature", hmac_sha256(body, secret_)}}
        .dump();
  }

  void publish_ack(
      const PendingCommand &command,
      const std::string &status,
      const std::string &code,
      const std::string &message,
      std::optional<std::int32_t> return_code,
      const Json &details,
      bool cache) {
    const std::string envelope =
        build_ack_envelope(
            command,
            status,
            code,
            message,
            return_code,
            details);

    if (cache) {
      remember_result(cache_key(command), envelope);
    }

    publish_raw_ack(envelope);
  }

  bool timestamps_valid(
      const PendingCommand &command,
      std::string &error_code,
      std::string &error_message) const {
    if (command.action == "stop") {
      return true;
    }

    const auto now = SystemClock::now();

    if (command.expires_at <= command.issued_at) {
      error_code = "invalid_expiry";
      error_message =
          "expires_at must be later than issued_at";
      return false;
    }

    const double ttl =
        std::chrono::duration<double>(
            command.expires_at - command.issued_at)
            .count();

    const double maximum_ttl =
        command.action == "move" ? 2.0 : 35.0;

    if (ttl > maximum_ttl) {
      error_code = "ttl_too_long";
      error_message = "Command TTL is too long";
      return false;
    }

    if (command.issued_at >
        now + std::chrono::seconds(5)) {
      error_code = "clock_skew";
      error_message =
          "issued_at is too far in the future";
      return false;
    }

    if (now >= command.expires_at) {
      error_code = "expired";
      error_message = "Command has expired";
      return false;
    }

    return true;
  }

  void worker_loop() {
    while (true) {
      PendingCommand command;
      bool has_command = false;
      bool watchdog_expired = false;

      {
        std::unique_lock<std::mutex> lock(queue_mutex_);

        if (queue_.empty() && !worker_shutdown_) {
          if (moving_) {
            const auto deadline =
                last_move_received_ +
                std::chrono::duration_cast<
                    SteadyClock::duration>(
                    std::chrono::duration<double>(
                        config_.move_watchdog));

            queue_condition_.wait_until(
                lock,
                deadline,
                [this]() {
                  return worker_shutdown_ ||
                         !queue_.empty();
                });
          } else {
            queue_condition_.wait(
                lock,
                [this]() {
                  return worker_shutdown_ ||
                         !queue_.empty();
                });
          }
        }

        if (worker_shutdown_) {
          break;
        }

        if (!queue_.empty()) {
          command = std::move(queue_.front());
          queue_.pop_front();
          has_command = true;
        } else if (
            moving_ &&
            SteadyClock::now() - last_move_received_ >=
                std::chrono::duration<double>(
                    config_.move_watchdog)) {
          watchdog_expired = true;
        }
      }

      if (watchdog_expired) {
        stop_for_watchdog("move_watchdog_timeout");
        continue;
      }

      if (!has_command) {
        continue;
      }

      try {
        if (command.kind ==
            PendingCommand::Kind::EmergencyStop) {
          stop_for_watchdog(command.emergency_reason);
        } else {
          process_command(command);
        }
      } catch (const std::exception &error) {
        std::cerr
            << "Command processing exception: "
            << error.what() << '\n';

        publish_ack(
            command,
            "failed",
            "internal_error",
            error.what(),
            std::nullopt,
            Json::object(),
            true);
      }
    }

    if (moving_ && client_) {
      client_->StopMove();
      moving_ = false;
    }
  }

  void process_command(
      const PendingCommand &command) {
    const std::string key = cache_key(command);

    const auto cached = ack_cache_.find(key);

    if (cached != ack_cache_.end()) {
      if (!cached->second.empty()) {
        publish_raw_ack(cached->second);
      }
      return;
    }

    auto sequence_it =
        last_sequence_.find(command.session_id);

    if (command.action != "stop" &&
        sequence_it != last_sequence_.end() &&
        command.sequence <= sequence_it->second) {
      publish_ack(
          command,
          "rejected",
          "stale_sequence",
          "Duplicate or out-of-order command",
          std::nullopt,
          Json::object(),
          true);
      return;
    }

    if (sequence_it == last_sequence_.end()) {
      last_sequence_[command.session_id] =
          command.sequence;
    } else {
      sequence_it->second =
          std::max(
              sequence_it->second,
              command.sequence);
    }

    std::string timestamp_error_code;
    std::string timestamp_error_message;

    if (!timestamps_valid(
            command,
            timestamp_error_code,
            timestamp_error_message)) {
      publish_ack(
          command,
          "rejected",
          timestamp_error_code,
          timestamp_error_message,
          std::nullopt,
          Json::object(),
          true);
      return;
    }

    if (command.action == "state") {
      process_state(command);
    } else if (command.action == "move") {
      process_move(command);
    } else if (command.action == "stop") {
      process_stop(command);
    }
  }

  void process_state(
      const PendingCommand &command) {
    const std::int32_t pre_stop_result =
        client_->StopMove();

    moving_ = false;
    active_vx_ = 0;
    active_vy_ = 0;
    active_omega_ = 0;

    std::int32_t result = -1;

    if (command.state == "damp") {
      result = client_->Damp();
    } else if (command.state == "stand_up") {
      result = client_->StandUp();
    } else if (command.state == "start") {
      result = client_->SetFsmId(501);
    } else if (command.state == "squat_up") {
      result = client_->SetFsmId(706);
    } else if (command.state == "zero_torque") {
      result = client_->ZeroTorque();
    }

    Json details = {
        {"pre_stop_return_code", pre_stop_result}};

    if (result == 0) {
      publish_ack(
          command,
          "succeeded",
          "state_call_succeeded",
          "Unitree state API returned success",
          result,
          details,
          true);
    } else {
      publish_ack(
          command,
          "failed",
          "state_call_failed",
          "Unitree state API returned an error",
          result,
          details,
          true);
    }

    std::cerr
        << "State command " << command.state
        << " returned " << result << '\n';
  }

  void process_move(
      const PendingCommand &command) {
    double vx = 0;
    double vy = 0;
    double omega = 0;

    for (const auto &direction :
         command.directions) {
      if (direction == "forward") {
        vx += config_.forward_speed;
      } else if (direction == "backward") {
        vx -= config_.forward_speed;
      } else if (direction == "left") {
        vy += config_.lateral_speed;
      } else if (direction == "right") {
        vy -= config_.lateral_speed;
      } else if (direction == "turn_left") {
        omega += config_.yaw_speed;
      } else if (direction == "turn_right") {
        omega -= config_.yaw_speed;
      }
    }

    const bool zero_velocity =
        std::abs(vx) < 1e-6 &&
        std::abs(vy) < 1e-6 &&
        std::abs(omega) < 1e-6;

    if (zero_velocity) {
      const bool was_moving = moving_;
      const std::int32_t result =
          client_->StopMove();

      moving_ = false;
      active_vx_ = 0;
      active_vy_ = 0;
      active_omega_ = 0;

      if (was_moving || result != 0) {
        publish_ack(
            command,
            result == 0 ? "succeeded" : "failed",
            result == 0
                ? "movement_stopped"
                : "stop_failed",
            result == 0
                ? "Opposing directions cancelled movement"
                : "Failed to stop cancelled movement",
            result,
            Json::object(),
            true);
      } else {
        remember_result(cache_key(command), "");
      }

      return;
    }

    const bool changed =
        !moving_ ||
        std::abs(vx - active_vx_) > 1e-6 ||
        std::abs(vy - active_vy_) > 1e-6 ||
        std::abs(omega - active_omega_) > 1e-6;

    const std::int32_t result =
        client_->SetVelocity(
            static_cast<float>(vx),
            static_cast<float>(vy),
            static_cast<float>(omega),
            static_cast<float>(
                config_.velocity_duration));

    if (result == 0) {
      moving_ = true;
      last_move_received_ = command.received_at;
      active_command_ = command;
      active_vx_ = vx;
      active_vy_ = vy;
      active_omega_ = omega;

      if (changed) {
        publish_ack(
            command,
            "succeeded",
            "movement_started",
            "Velocity command accepted",
            result,
            Json{
                {"vx", vx},
                {"vy", vy},
                {"omega", omega}},
            true);
      } else {
        // 正常的 10 Hz 心跳不逐条回执。
        remember_result(cache_key(command), "");
      }
    } else {
      client_->StopMove();

      moving_ = false;
      active_vx_ = 0;
      active_vy_ = 0;
      active_omega_ = 0;

      const auto now = SteadyClock::now();

      if (now - last_move_error_ack_ >=
          std::chrono::seconds(1)) {
        publish_ack(
            command,
            "failed",
            "velocity_call_failed",
            "Unitree SetVelocity returned an error",
            result,
            Json{
                {"vx", vx},
                {"vy", vy},
                {"omega", omega}},
            true);

        last_move_error_ack_ = now;
      } else {
        remember_result(cache_key(command), "");
      }
    }
  }

  void process_stop(
      const PendingCommand &command) {
    const std::int32_t result =
        client_->StopMove();

    moving_ = false;
    active_vx_ = 0;
    active_vy_ = 0;
    active_omega_ = 0;

    publish_ack(
        command,
        result == 0 ? "succeeded" : "failed",
        result == 0
            ? "movement_stopped"
            : "stop_failed",
        result == 0
            ? "StopMove returned success"
            : "StopMove returned an error",
        result,
        Json::object(),
        true);

    std::cerr
        << "Stop command returned "
        << result << '\n';
  }

  void stop_for_watchdog(
      const std::string &reason) {
    if (!moving_) {
      return;
    }

    const PendingCommand command = active_command_;
    const std::int32_t result =
        client_->StopMove();

    moving_ = false;
    active_vx_ = 0;
    active_vy_ = 0;
    active_omega_ = 0;

    publish_ack(
        command,
        result == 0 ? "stopped" : "failed",
        result == 0
            ? reason
            : "safety_stop_failed",
        result == 0
            ? "Movement stopped by safety watchdog"
            : "Safety watchdog could not confirm stop",
        result,
        Json{{"reason", reason}},
        false);

    std::cerr
        << "Safety stop: " << reason
        << ", return_code=" << result
        << '\n';
  }

 private:
  Config config_;
  std::string secret_;
  std::string control_topic_;
  std::string ack_topic_;

  std::unique_ptr<
      unitree::robot::g1::LocoClient> client_;

  mosquitto *mqtt_{nullptr};
  std::atomic<bool> connected_{false};
  std::atomic<bool> stopping_{false};

  std::mutex queue_mutex_;
  std::condition_variable queue_condition_;
  std::deque<PendingCommand> queue_;
  bool worker_shutdown_{false};
  std::thread worker_;

  bool moving_{false};
  SteadyClock::time_point last_move_received_{};
  SteadyClock::time_point last_move_error_ack_{};
  PendingCommand active_command_;

  double active_vx_{0};
  double active_vy_{0};
  double active_omega_{0};

  std::unordered_map<
      std::string,
      std::int64_t> last_sequence_;

  std::unordered_map<
      std::string,
      std::string> ack_cache_;

  std::deque<std::string> ack_cache_order_;
};

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr
        << "Usage: " << argv[0]
        << " /absolute/path/to/g1.yaml\n";
    return 2;
  }

  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS) {
    std::cerr << "mosquitto_lib_init failed\n";
    return 1;
  }

  int result = 0;

  try {
    {
      G1ControlBridge bridge(load_config(argv[1]));

      while (!g_exit_requested) {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(200));
      }
    }
  } catch (const std::exception &error) {
    std::cerr
        << "g1_control_node fatal error: "
        << error.what() << '\n';
    result = 1;
  }

  mosquitto_lib_cleanup();
  return result;
}
