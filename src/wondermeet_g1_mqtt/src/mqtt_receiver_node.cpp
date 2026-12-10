#include <rclcpp/rclcpp.hpp>
#include <mosquitto.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unistd.h>

using Json = nlohmann::json;
static std::mutex output_mutex;
static void emit(const Json &event) {
  std::lock_guard<std::mutex> lock(output_mutex);
  std::cout << event.dump() << std::endl;
}
static std::string env(const char *name, const char *fallback) {
  const auto value = std::getenv(name);
  return value && *value ? value : fallback;
}
class MQTTReceiver : public rclcpp::Node {
 public:
  explicit MQTTReceiver(const rclcpp::NodeOptions &options) : Node("wondermeet_mqtt_receiver", options) {
    const auto host = declare_parameter<std::string>("mqtt_host", env("WONDERMEET_MQTT_HOST", "127.0.0.1"));
    const int port = declare_parameter<int>("mqtt_port", std::stoi(env("WONDERMEET_MQTT_PORT", "1883")));
    const auto prefix = declare_parameter<std::string>("topic_prefix", env("WONDERMEET_MQTT_TOPIC_PREFIX", "wondermeet/robot"));
    if (host.empty() || port < 1 || port > 65535 || prefix.empty() || prefix.back() == '/' || prefix.find_first_of("+#") != std::string::npos)
      throw std::runtime_error("Invalid MQTT receiver parameters");
    subscription_ = prefix + "/+/state";
    mqtt_ = mosquitto_new(("wondermeet-receiver-" + std::to_string(getpid())).c_str(), true, this);
    if (!mqtt_) throw std::runtime_error("Cannot create MQTT receiver");
    mosquitto_connect_callback_set(mqtt_, [](mosquitto *client, void *userdata, int rc) {
      auto *self = static_cast<MQTTReceiver *>(userdata);
      emit({{"event", "connection"}, {"connected", rc == 0}});
      if (rc == 0) mosquitto_subscribe(client, nullptr, self->subscription_.c_str(), 1);
    });
    mosquitto_subscribe_callback_set(mqtt_, [](mosquitto *, void *, int, int count, const int *granted) {
      bool ok = count > 0;
      for (int i = 0; i < count; ++i) ok = ok && granted[i] < 128;
      emit({{"event", "subscription"}, {"subscribed", ok}});
    });
    mosquitto_disconnect_callback_set(mqtt_, [](mosquitto *, void *, int) {
      emit({{"event", "connection"}, {"connected", false}});
    });
    mosquitto_message_callback_set(mqtt_, [](mosquitto *, void *, const mosquitto_message *message) {
      if (message->payloadlen <= 0 || message->payloadlen > 65536) {
        emit({{"event", "rejected"}});
        return;
      }
      try {
        const std::string payload(static_cast<const char *>(message->payload), message->payloadlen);
        emit({{"event", "message"}, {"topic", message->topic}, {"payload", payload}});
      } catch (const Json::exception &) {
        emit({{"event", "rejected"}});
      }
    });
    mosquitto_reconnect_delay_set(mqtt_, 1, 30, true);
    const int rc = mosquitto_connect_async(mqtt_, host.c_str(), port, 30);
    if (rc != MOSQ_ERR_SUCCESS || mosquitto_loop_start(mqtt_) != MOSQ_ERR_SUCCESS) {
      mosquitto_destroy(mqtt_); mqtt_ = nullptr;
      throw std::runtime_error("MQTT receiver network initialization failed");
    }
  }
  ~MQTTReceiver() override {
    if (mqtt_) {
      mosquitto_disconnect(mqtt_);
      mosquitto_loop_stop(mqtt_, true);
      mosquitto_destroy(mqtt_);
    }
  }
 private:
  mosquitto *mqtt_{nullptr};
  std::string subscription_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  if (mosquitto_lib_init() != MOSQ_ERR_SUCCESS) return 1;
  int result = 0;
  try {
    rclcpp::NodeOptions options;
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    auto node = std::make_shared<MQTTReceiver>(options);
    rclcpp::spin(node);
    node.reset();
  } catch (const std::exception &error) {
    if (rclcpp::ok()) { std::cerr << error.what() << '\n'; result = 1; }
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  mosquitto_lib_cleanup();
  return result;
}
