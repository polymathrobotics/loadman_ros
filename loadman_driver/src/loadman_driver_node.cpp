// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
// Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "axiomatic_adapter/axiomatic_adapter.hpp"
#include "axiomatic_adapter/axiomatic_model.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "loadman_driver/loadman_driver.hpp"
#include "loadman_driver/loadman_driver_node_base.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace polymath::loadman_driver
{

/// @brief Publishes the load and total of each print read from the scale's serial stream, in kilograms.
/// The stream comes from the `source` parameter: `tcp` connects to the AX142100A through axiomatic_adapter, and
/// `topic` reads `raw_data`, such as from axiomatic_adapter_ros, which then owns the connection to the converter.
/// Publishes a `diagnostic_name` status on `/diagnostics` while active: WARN while no reading has arrived within
/// `stale_timeout_s`, counting from activation, and OK otherwise.
/// Connecting and disconnecting follow configure and cleanup; reading follows activate and deactivate.
class LoadmanDriverNode : public LoadmanDriverNodeBase
{
public:
  explicit LoadmanDriverNode(const rclcpp::NodeOptions & options)
  : LoadmanDriverNodeBase(options)
  {}

  CallbackReturn handle_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    const auto node_params = params();
    if (SOURCE_TCP != node_params->source) {
      return CallbackReturn::SUCCESS;
    }
    std::unique_ptr<const polymath::can::AxiomaticModel> model = polymath::can::makeModel(node_params->model);
    if (!model->supportsRawData()) {
      RCLCPP_ERROR(
        get_logger(), "Model %s does not forward serial data, so there is nothing to read", node_params->model.c_str());
      return CallbackReturn::FAILURE;
    }
    adapter_ = std::make_unique<polymath::can::AxiomaticAdapter>(
      node_params->ip_address,
      std::to_string(node_params->port),
      [](std::unique_ptr<const polymath::socketcan::CanFrame> /*frame*/) {},
      [this](polymath::can::AxiomaticAdapter::socket_error_string_t error) { onError(error); },
      polymath::can::AxiomaticAdapter::DEFAULT_SOCKET_RECEIVE_TIMEOUT_MS,
      true,
      std::move(model),
      [this](std::vector<uint8_t> data) { handleRawData(data); });
    if (!adapter_->openSocket()) {
      RCLCPP_ERROR(
        get_logger(),
        "Could not connect to %s:%s",
        node_params->ip_address.c_str(),
        std::to_string(node_params->port).c_str());
      adapter_.reset();
      return CallbackReturn::FAILURE;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn handle_activate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    last_reading_ = std::chrono::steady_clock::now();
    if (adapter_ && !adapter_->startReceptionThread()) {
      RCLCPP_ERROR(get_logger(), "Could not start reading from the scale");
      return CallbackReturn::FAILURE;
    }
    stale_timer_ = create_wall_timer(
      std::chrono::duration<double>(params()->stale_timeout_s / 2.0), [this]() { publishDiagnostics(); });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn handle_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    stale_timer_.reset();
    if (adapter_ && !adapter_->joinReceptionThread()) {
      RCLCPP_WARN(get_logger(), "Reception thread did not stop in time");
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn handle_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    disconnect();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn handle_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    disconnect();
    return CallbackReturn::SUCCESS;
  }

protected:
  /// Runs on the executor, and only delivers while `source` is `topic`
  void on_raw_data(std_msgs::msg::UInt8MultiArray::ConstSharedPtr msg) override
  {
    if (SOURCE_TOPIC == params()->source) {
      handleRawData(msg->data);
    }
  }

private:
  static constexpr char SOURCE_TCP[] = "tcp";
  static constexpr char SOURCE_TOPIC[] = "topic";
  static constexpr char RECEIVE_TIMEOUT_ERROR[] = "Receive operation timed out";
  static constexpr int ERROR_LOG_PERIOD_MS = 5000;

  void disconnect()
  {
    if (adapter_) {
      adapter_->closeSocket();
      adapter_.reset();
    }
  }

  /// Runs on the reception thread for `tcp`, and on the executor for `topic`
  void handleRawData(const std::vector<uint8_t> & data)
  {
    const std::lock_guard<std::mutex> lock(parser_mutex_);
    for (const Reading & reading : parser_.parse(data)) {
      last_reading_ = std::chrono::steady_clock::now();
      std_msgs::msg::Float64 load;
      load.data = reading.load_kg;
      pub_load_->publish(load);
      std_msgs::msg::Float64 total;
      total.data = reading.total_kg;
      pub_total_->publish(total);
    }
  }

  /// Runs on the reception thread; the scale prints about once a second, so most reads time out
  void onError(const polymath::can::AxiomaticAdapter::socket_error_string_t & error)
  {
    if (RECEIVE_TIMEOUT_ERROR != error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), ERROR_LOG_PERIOD_MS, "%s", error.c_str());
    }
  }

  /// Runs on the executor
  void publishDiagnostics()
  {
    const std::chrono::duration<double> timeout(params()->stale_timeout_s);
    const bool stale = std::chrono::steady_clock::now() - last_reading_.load() > timeout;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = params()->diagnostic_name;
    status.hardware_id = get_fully_qualified_name();
    status.level = stale ? diagnostic_msgs::msg::DiagnosticStatus::WARN : diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = stale ? "No reading from the scale" : "OK";
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(status);
    pub_diagnostics_->publish(array);
  }

  std::atomic<std::chrono::steady_clock::time_point> last_reading_;
  std::mutex parser_mutex_;
  PrintParser parser_;
  std::unique_ptr<polymath::can::AxiomaticAdapter> adapter_;
  rclcpp::TimerBase::SharedPtr stale_timer_;
};

}  // namespace polymath::loadman_driver

RCLCPP_COMPONENTS_REGISTER_NODE(polymath::loadman_driver::LoadmanDriverNode)
