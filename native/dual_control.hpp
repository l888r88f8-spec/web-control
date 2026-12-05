#pragma once
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "catalog.hpp"
#include "http_server.hpp"
#include "tf_tree.hpp"

namespace web_control
{
class DualControl
{
public:
  DualControl(rclcpp::Node & node, const TfTree & tf);
  ~DualControl();
  void attach(rclcpp::Executor & executor);
  void shutdown();
  void clear_tracks();
  bool busy() const;
  bool map_in_use() const;
  bool target_running(const std::string & target) const;
  std::string active_mapping_robot() const;
  nlohmann::json state(
    const std::string & focus, const std::optional<std::string> & selected_map = std::nullopt) const;
  std::optional<HttpResponse> route(
    const HttpRequest & request, const MapSelection & map);

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace web_control
