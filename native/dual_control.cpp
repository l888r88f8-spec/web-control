#include "dual_control.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

#include <dddmr_coop_msgs/msg/mission_state.hpp>
#include <dddmr_coop_msgs/msg/motion_state.hpp>
#include <dddmr_coop_msgs/msg/mppi_safety_scale.hpp>
#include <dddmr_coop_msgs/msg/process_status.hpp>
#include <dddmr_coop_msgs/msg/robot_health_status.hpp>
#include <dddmr_coop_msgs/msg/robot_summary.hpp>
#include <dddmr_coop_msgs/srv/get_process_logs.hpp>
#include <dddmr_coop_msgs/srv/mission_control.hpp>
#include <dddmr_coop_msgs/srv/process_control.hpp>
#include <dddmr_coop_msgs/srv/set_mission.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/io/pcd_io.h>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "cloud_response.hpp"
#include "robot_control.hpp"
#include "wall_clock.hpp"

namespace web_control
{
namespace
{
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr auto time_mode_service_timeout = 500ms;
constexpr auto external_obstacle_timeout = 1s;
using dddmr_coop_msgs::msg::MissionState;
using dddmr_coop_msgs::msg::MissionTask;
using dddmr_coop_msgs::msg::MotionState;
using dddmr_coop_msgs::msg::MppiSafetyScale;
using dddmr_coop_msgs::msg::ProcessStatus;
using dddmr_coop_msgs::msg::ProcessTargetState;
using dddmr_coop_msgs::msg::RobotHealthStatus;
using dddmr_coop_msgs::srv::GetProcessLogs;
using dddmr_coop_msgs::srv::MissionControl;
using dddmr_coop_msgs::srv::ProcessControl;
using dddmr_coop_msgs::srv::SetMission;
using rcl_interfaces::srv::GetParameters;
using rcl_interfaces::srv::SetParametersAtomically;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using std_srvs::srv::SetBool;

HttpResponse reply(bool ok, const std::string & message, int status)
{
  return HttpResponse::json({{"ok", ok}, {"message", message}, {"stamp", wall_time()}}, status);
}

template<typename Interface>
typename Interface::Response::SharedPtr call(
  const typename rclcpp::Client<Interface>::SharedPtr & client,
  const typename Interface::Request::SharedPtr & message,
  std::chrono::milliseconds timeout = 1500ms)
{
  if (!client->service_is_ready()) {
    return nullptr;
  }
  auto future = client->async_send_request(message);
  if (future.wait_for(timeout) != std::future_status::ready) {
    client->remove_pending_request(future);
    return nullptr;
  }
  return future.get();
}

template<typename Point>
json xyz(const Point & p)
{
  return {{"x", p.x}, {"y", p.y}, {"z", p.z}};
}

template<typename Point>
json pose(const Point & p, const geometry_msgs::msg::Quaternion & q)
{
  auto result = xyz(p);
  result.update({{"qx", q.x}, {"qy", q.y}, {"qz", q.z}, {"qw", q.w},
    {"yaw", std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))}});
  return result;
}

json process(const ProcessTargetState & item)
{
  return {{"target", item.target}, {"running", item.running}, {"pid", item.pid},
    {"last_exit_code", item.last_exit_code}, {"map_path", item.active_map_path},
    {"planner", item.active_planner}, {"detail", item.detail}};
}

std::string query(const HttpRequest & request, const std::string & key)
{
  const auto item = request.query.find(key);
  return item == request.query.end() ? std::string{} : item->second;
}

template<typename Pose>
void append_position(json & data, const Pose & pose)
{
  const auto & p = pose.position;
  if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
    data.push_back(xyz(p));
  }
}

bool has_float32_xyz(const PointCloud2 & msg)
{
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;
  for (const auto & field : msg.fields) {
    if (field.datatype != PointField::FLOAT32) {
      continue;
    }
    if (field.name == "x") has_x = true;
    else if (field.name == "y") has_y = true;
    else if (field.name == "z") has_z = true;
  }
  return has_x && has_y && has_z;
}

json parse_external_obstacles(const PointCloud2 & msg)
{
  json points = json::array();
  if (msg.header.frame_id != "map" && msg.header.frame_id != "/map") {
    return points;
  }
  const std::size_t total =
    static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if (total == 0 || msg.data.empty() || !has_float32_xyz(msg)) {
    return points;
  }
  const std::size_t stride = std::max<std::size_t>(1, (total + 511) / 512);
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
  for (std::size_t i = 0; i < total; ++i, ++iter_x, ++iter_y, ++iter_z) {
    if (i % stride != 0) {
      continue;
    }
    const float x = *iter_x;
    const float y = *iter_y;
    const float z = *iter_z;
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      points.push_back({x, y, z});
    }
  }
  return points;
}

struct Track
{
  json values = json::array();
  Clock::time_point received{};
};

struct TimeModeNode
{
  std::string name;
  rclcpp::Client<GetParameters>::SharedPtr get;
  rclcpp::Client<SetParametersAtomically>::SharedPtr set;
};

struct Vehicle
{
  explicit Vehicle(std::string id) : name(std::move(id)) {}

  void clear_tracks()
  {
    path = {};
    trajectory = {};
    probe = {};
  }

  const std::string name;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<RobotControl> robot;
  rclcpp::Client<ProcessControl>::SharedPtr agent;
  rclcpp::Client<GetProcessLogs>::SharedPtr logs;
  rclcpp::Client<SetBool>::SharedPtr authorize;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  ProcessStatus processes;
  Clock::time_point process_received{};
  MotionState motion;
  Clock::time_point motion_received{};
  Clock::time_point motion_report_received{};
  bool motion_report_active = false;
  RobotHealthStatus health;
  Clock::time_point health_received{};
  MppiSafetyScale safety;
  Clock::time_point safety_received{};
  json external_obstacles = json::array();
  Clock::time_point external_obstacles_received{};
  Track path, trajectory, probe;
};

std::optional<std::int32_t> navigation_pid(const ProcessStatus & status)
{
  const auto navigation = std::find_if(status.targets.begin(), status.targets.end(),
      [](const auto & target) {return target.target == "navigation" && target.running;});
  return navigation == status.targets.end() ? std::nullopt : std::make_optional(navigation->pid);
}

bool control_path(std::string_view path)
{
  return path == "/api/goal" || path == "/api/teleop" || path == "/api/initialpose" ||
         path == "/api/navigation/pause" || path == "/api/navigation/resume" ||
         path == "/api/navigation/clear";
}
}  // namespace

class DualControl::Impl
{
public:
  explicit Impl(rclcpp::Node & node, const TfTree & tf)
  : node_(node), tf_(tf),
    use_sim_time_(node.declare_parameter<bool>(
      "cooperative_use_sim_time", node.get_parameter("use_sim_time").as_bool())),
    mission_client_(node.create_client<MissionControl>("/coop/mission/control")),
    tasks_client_(node.create_client<SetMission>("/coop/mission/set_tasks")),
    append_tasks_client_(node.create_client<SetMission>("/coop/mission/append_tasks")),
    teleop_deadzone_(node.has_parameter("teleop_deadzone") ?
      std::clamp(node.get_parameter("teleop_deadzone").as_double(), 0.0, 0.99) : 0.08)
  {
    if (node_.get_parameter("use_sim_time").as_bool() != use_sim_time_ &&
      !node_.set_parameter(rclcpp::Parameter("use_sim_time", use_sim_time_)).successful)
    {
      throw std::runtime_error("could not set the Web clock from the cooperative launch setting");
    }
    for (const auto * name : {"/coop_mission_coordinator", "/peer_obstacle_bridge",
      "/diff_drive/motion_guard", "/diff_drive/process_agent",
      "/ackermann/motion_guard", "/ackermann/process_agent"})
    {
      const std::string path(name);
      time_mode_nodes_.push_back({path,
        node.create_client<GetParameters>(path + "/get_parameters"),
        node.create_client<SetParametersAtomically>(path + "/set_parameters_atomically")});
    }
    clock_sub_ = node.create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(),
      [this](const rosgraph_msgs::msg::Clock & msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        sim_clock_received_ = msg.clock.sec > 0 || (msg.clock.sec == 0 && msg.clock.nanosec > 0) ?
          Clock::now() : Clock::time_point{};
      });
    mission_sub_ = node.create_subscription<MissionState>(
      "/coop/mission_state", rclcpp::QoS(1).transient_local(),
      [this](const MissionState & message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        mission_ = message;
        mission_received_ = Clock::now();
      });
    for (auto & vehicle : vehicles_) {
      setup_vehicle(vehicle);
    }
    // Keep parameter service responses on the default callback group.
    time_mode_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    time_mode_timer_ = node_.create_wall_timer(1s, [this]() {sync_time_mode_at_startup();},
        time_mode_group_);
  }

  void setup_vehicle(Vehicle & vehicle)
  {
    const auto prefix = "/" + vehicle.name;
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    const auto record = node_.get_parameter("navigation_record_path").as_string();
    const auto record_path = std::filesystem::path(record);
    const auto named_record = record.empty() ? std::string{} :
      (record_path.parent_path() /
      (record_path.stem().string() + "_dual_" + vehicle.name + record_path.extension().string())).string();
    options.append_parameter_override("navigation_record_path", named_record);
    options.append_parameter_override("use_sim_time", use_sim_time_);
    options.append_parameter_override("initialpose_topic", prefix + "/initialpose");
    options.append_parameter_override("goal_topic", prefix + "/goal_pose_3d");
    options.append_parameter_override("cancel_goal_service", prefix + "/p2p_move_base/_action/cancel_goal");
    options.append_parameter_override("action_status_topic", prefix + "/p2p_move_base/_action/status");
    options.append_parameter_override("teleop_cmd_vel_topic", prefix + "/coop/cmd_vel_manual");
    for (const char * name : {"teleop_max_linear_speed", "teleop_wheelbase",
      "teleop_max_steer_angle", "teleop_steering_exponent", "teleop_deadzone",
      "teleop_publish_rate", "teleop_command_timeout"})
    {
      if (node_.has_parameter(name)) {
        options.append_parameter_override(name, node_.get_parameter(name).as_double());
      }
    }
    vehicle.node = std::make_shared<rclcpp::Node>("web_control_" + vehicle.name, "/", options);
    vehicle.robot = std::make_unique<RobotControl>(*vehicle.node);
    vehicle.agent = node_.create_client<ProcessControl>(prefix + "/process_agent/control");
    vehicle.logs = node_.create_client<GetProcessLogs>(prefix + "/process_agent/get_logs");
    vehicle.authorize = node_.create_client<SetBool>(prefix + "/coop/manual_navigation");
    auto & subscriptions = vehicle.subscriptions;
    subscriptions.push_back(node_.create_subscription<ProcessStatus>(
      prefix + "/process_agent/status", rclcpp::QoS(1).transient_local(),
      [this, &vehicle](const ProcessStatus & msg) {
        if (msg.robot_id == vehicle.name) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          const auto previous_pid = navigation_pid(vehicle.processes);
          if (previous_pid && previous_pid != navigation_pid(msg)) {
            vehicle.clear_tracks();
          }
          vehicle.processes = msg;
          vehicle.process_received = Clock::now();
        }
      }));
    subscriptions.push_back(node_.create_subscription<MotionState>(
      prefix + "/coop/motion_state", rclcpp::SensorDataQoS().keep_last(1),
      [this, &vehicle](const MotionState & msg) {
        const bool current = fresh(msg.stamp);
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle.motion_report_received = now;
        vehicle.motion_report_active = msg.nav_permitted || msg.manual_active;
        if (current) {
          vehicle.motion = msg;
          vehicle.motion_received = now;
        }
      }));
    subscriptions.push_back(node_.create_subscription<RobotHealthStatus>(
      prefix + "/coop/health_status", rclcpp::SensorDataQoS().keep_last(1),
      [this, &vehicle](const RobotHealthStatus & msg) {
        if (msg.robot_id == vehicle.name && fresh(msg.stamp)) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          vehicle.health = msg;
          vehicle.health_received = Clock::now();
        }
      }));
    subscriptions.push_back(node_.create_subscription<MppiSafetyScale>(
      prefix + "/coop/mppi_safety_scale", rclcpp::SensorDataQoS().keep_last(1),
      [this, &vehicle](const MppiSafetyScale & msg) {
        if (fresh(msg.stamp)) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          vehicle.safety = msg;
          vehicle.safety_received = Clock::now();
        }
      }));
    subscriptions.push_back(node_.create_subscription<PointCloud2>(
      prefix + "/coop/external_obstacles", rclcpp::SensorDataQoS().keep_last(2),
      [this, &vehicle](const PointCloud2 & msg) {
        const rclcpp::Time stamp(msg.header.stamp);
        if (stamp.nanoseconds() != 0 && !fresh(msg.header.stamp)) {
          return;
        }
        auto parsed = parse_external_obstacles(msg);
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle.external_obstacles = std::move(parsed);
        vehicle.external_obstacles_received = Clock::now();
      }));
    subscriptions.push_back(node_.create_subscription<nav_msgs::msg::Path>(
      prefix + "/global_path", rclcpp::QoS(1).reliable().transient_local(),
      [this, &vehicle](const nav_msgs::msg::Path & msg) {
        save_track(vehicle.path, msg.header.frame_id, msg.poses,
          [](const auto & item) -> const auto & {return item.pose;});
      }));
    for (const auto & entry : std::array<std::pair<std::string, Track *>, 2>{
      std::make_pair("best_trajectory", &vehicle.trajectory),
      std::make_pair("best_trajectory_probe", &vehicle.probe)})
    {
      subscriptions.push_back(node_.create_subscription<geometry_msgs::msg::PoseArray>(
        prefix + "/" + entry.first, 1,
        [this, track = entry.second](const geometry_msgs::msg::PoseArray & msg) {
          save_track(*track, msg.header.frame_id, msg.poses,
            [](const auto & item) -> const auto & {return item;});
        }));
    }
  }

  template<typename Poses, typename GetPose>
  void save_track(Track & track, const std::string & frame, const Poses & poses, GetPose get_pose)
  {
    if (frame != "map" && frame != "/map") {
      return;
    }
    json data = json::array();
    if (!poses.empty()) {
      const auto stride = std::max<std::size_t>(1, (poses.size() + 511) / 512);
      std::size_t last_pushed = 0;
      for (std::size_t i = 0; i < poses.size(); i += stride) {
        append_position(data, get_pose(poses[i]));
        last_pushed = i;
      }
      if (last_pushed + 1 < poses.size()) {
        append_position(data, get_pose(poses.back()));
      }
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    track.values = std::move(data);
    track.received = Clock::now();
  }

  bool fresh(const builtin_interfaces::msg::Time & stamp) const
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000) {
      return false;
    }
    const rclcpp::Time time(stamp);
    const auto age = (node_.get_clock()->now() - time).seconds();
    return time.nanoseconds() > 0 && age >= -2.0 && age <= 3.0;
  }

  Vehicle * find(const std::string & name)
  {
    for (auto & vehicle : vehicles_) {
      if (vehicle.name == name) {
        return &vehicle;
      }
    }
    return nullptr;
  }

  json mission_state_unlocked() const
  {
    json tasks = json::array();
    for (const auto & item : mission_.tasks) {
      tasks.push_back({{"task_id", item.task_id}, {"status", item.status},
        {"target_pose", pose(item.target_pose.pose.position, item.target_pose.pose.orientation)},
        {"preferred_robot", item.preferred_robot}, {"assigned_robot", item.assigned_robot},
        {"failed_robots", item.failed_robots}, {"note", item.note}});
    }
    return {{"status", mission_.mission_status}, {"available", mission_available_unlocked()},
      {"tasks", std::move(tasks)}};
  }

  bool mission_available_unlocked() const
  {
    return Clock::now() - mission_received_ <= 3s && fresh(mission_.stamp);
  }

  const dddmr_coop_msgs::msg::RobotSummary * find_summary(const std::string & name) const
  {
    const auto summary = std::find_if(mission_.vehicles.begin(), mission_.vehicles.end(),
        [&](const auto & item) {return item.robot_id == name;});
    return summary == mission_.vehicles.end() ? nullptr : &*summary;
  }

  std::pair<json, bool> vehicle_pose(
    const Vehicle & vehicle, const dddmr_coop_msgs::msg::RobotSummary * summary) const
  {
    const auto tf = tf_.lookup_transform("map", vehicle.name + "/base_link");
    if (tf && fresh(tf->header.stamp)) {
      return {pose(tf->transform.translation, tf->transform.rotation), true};
    }
    if (summary && summary->pose_valid && fresh(summary->pose.header.stamp)) {
      return {pose(summary->pose.pose.position, summary->pose.pose.orientation), false};
    }
    return {nullptr, false};
  }

  HttpResponse pose_response(bool include_external_obstacles) const
  {
    json poses = json::object();
    json ranges = json::object();
    std::vector<float> points;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      for (const auto & vehicle : vehicles_) {
        poses[vehicle.name] = vehicle_pose(vehicle, find_summary(vehicle.name)).first;
        if (!include_external_obstacles) {
          continue;
        }
        const auto start = points.size() / 3;
        if (now - vehicle.external_obstacles_received <= external_obstacle_timeout) {
          for (const auto & point : vehicle.external_obstacles) {
            for (const auto & coordinate : point) {
              points.push_back(coordinate.get<float>());
            }
          }
        }
        ranges[vehicle.name] = {{"start", start}, {"count", points.size() / 3 - start}};
      }
    }
    if (!include_external_obstacles) {
      return HttpResponse::json(std::move(poses));
    }
    const json metadata = {{"format", "points"}, {"count", points.size() / 3},
      {"poses", std::move(poses)}, {"obstacle_ranges", std::move(ranges)}};
    return HttpResponse::bytes(
      std::make_shared<const std::string>(cloud_response(metadata, points, nullptr)),
      "application/octet-stream");
  }

  json state(const std::string & focus, const std::optional<std::string> & selected_map) const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    json vehicles = json::object();
    const auto now = Clock::now();
    for (const auto & vehicle : vehicles_) {
      json data{{"online", false}, {"pose", nullptr}, {"role", 0},
        {"health", 4}, {"confidence", 1.0}, {"localization_residual", nullptr},
        {"health_reason", ""}, {"safety_scale", nullptr},
        {"external_obstacles", json::array()}, {"active_task_id", 0},
        {"clock_skew_sec", 0.0}, {"processes", json::object()}, {"agent_online", false}};
      data["navigation_control"] = vehicle.robot->status(selected_map).at("navigation_control");
      const auto * summary = find_summary(vehicle.name);
      const bool summary_ok = summary && mission_available_unlocked();
      if (summary_ok) {
        data.update({{"online", summary->online}, {"role", summary->role},
          {"health", summary->health_state}, {"confidence", summary->confidence},
          {"clock_skew_sec", summary->clock_skew_sec}, {"active_task_id", summary->active_task_id},
          {"completed_count", summary->completed_count}});
      }
      auto [current_pose, has_fresh_tf] = vehicle_pose(vehicle, summary);
      data["pose"] = std::move(current_pose);
      if (has_fresh_tf) {
        data["online"] = true;
      }
      if (now - vehicle.health_received <= 3s && fresh(vehicle.health.stamp)) {
        data["health"] = vehicle.health.health_state;
        data["localization_status"] = vehicle.health.reason;
        data["health_reason"] = vehicle.health.reason;
        data["confidence"] = vehicle.health.confidence;
        data["localization_residual"] = vehicle.health.localization_residual;
        if (!summary_ok) {
          data["clock_skew_sec"] = vehicle.health.clock_skew_sec;
        }
      }
      if (now - vehicle.safety_received <= 2s && fresh(vehicle.safety.stamp)) {
        data["safety_scale"] = {
          {"safety_margin_scale", vehicle.safety.safety_margin_scale},
          {"speed_limit_scale", vehicle.safety.speed_limit_scale},
          {"speed_penalty_scale", vehicle.safety.speed_penalty_scale},
          {"force_stop", vehicle.safety.force_stop},
          {"active", true}};
      }
      if (now - vehicle.external_obstacles_received <= external_obstacle_timeout) {
        data["external_obstacles"] = vehicle.external_obstacles;
      }
      if (now - vehicle.process_received <= 3s) {
        data["agent_online"] = true;
        for (const auto & entry : vehicle.processes.targets) {
          data["processes"][entry.target] = process(entry);
        }
      }
      if (now - vehicle.motion_received <= 500ms) {
        data["locked"] = vehicle.motion.locked;
        data["stopped"] = vehicle.motion.stopped;
      }
      data["path"] = vehicle.path.values;
      for (const auto & entry : std::array<std::pair<std::string, const Track *>, 2>{
        std::make_pair("trajectory", &vehicle.trajectory),
        std::make_pair("probe", &vehicle.probe)})
      {
        data[entry.first] = data["online"] == true && now - entry.second->received <= 4s ?
          entry.second->values : json::array();
      }
      vehicles[vehicle.name] = std::move(data);
    }
    const auto name = focus == "ackermann" ? focus : "diff_drive";
    return {{"map_frame", "map"}, {"server_time", wall_time()},
      {"use_sim_time", use_sim_time_},
      {"sim_clock_ready", sim_clock_received_ != Clock::time_point{} &&
        now - sim_clock_received_ <= 2s},
      {"time_mode_synced", time_mode_synced_.load()},
      {"selected_map", selected_map.value_or("")},
      {"odom", {{"vehicle_pose", vehicles[name]["pose"]}}},
      {"vehicles", std::move(vehicles)}, {"mission", mission_state_unlocked()}};
  }

  bool busy() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return (mission_available_unlocked() && mission_.mission_status == MissionState::RUNNING) ||
      std::any_of(vehicles_.begin(), vehicles_.end(), [](const Vehicle & vehicle) {
        return Clock::now() - vehicle.motion_received <= 500ms &&
          (vehicle.motion.nav_permitted || vehicle.motion.manual_active);
      });
  }

  bool map_in_use() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return std::any_of(vehicles_.begin(), vehicles_.end(), [](const Vehicle & vehicle) {
        return Clock::now() - vehicle.process_received <= 3s &&
          std::any_of(vehicle.processes.targets.begin(), vehicle.processes.targets.end(),
            [](const ProcessTargetState & item) {
              return item.running && (item.target == "localization" || item.target == "navigation");
            });
      });
  }

  struct TimeModes
  {
    std::vector<bool> values;
    std::optional<HttpResponse> error;
  };

  TimeModes read_time_modes() const
  {
    const auto names = node_.get_node_names();
    auto query = std::make_shared<GetParameters::Request>();
    query->names = {"use_sim_time"};
    TimeModes modes;
    for (const auto & target : time_mode_nodes_) {
      const auto count = std::count(names.begin(), names.end(), target.name);
      // A DDS Router can forward services without forwarding the ROS node graph.
      if (count > 1) {
        modes.error = reply(false, target.name + " 存在同名节点，请先停止重复实例", 409);
        break;
      }
      const auto response = call<GetParameters>(target.get, query, time_mode_service_timeout);
      if (!response || response->values.size() != 1 ||
        response->values.front().type != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL)
      {
        modes.error = reply(false, "无法读取 " + target.name + " 的时间模式", 503);
        break;
      }
      modes.values.push_back(response->values.front().bool_value);
    }
    return modes;
  }

  void sync_time_mode_at_startup()
  {
    if (time_mode_synced_) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      if (mission_received_ == Clock::time_point{} || now - mission_received_ > 3s ||
        std::any_of(vehicles_.begin(), vehicles_.end(), [now](const auto & vehicle) {
          return vehicle.process_received == Clock::time_point{} ||
                 now - vehicle.process_received > 3s;
        }))
      {
        return;
      }
    }
    std::unique_lock<std::mutex> lock(command_mutex_, std::try_to_lock);
    if (lock.owns_lock() && !time_mode_synced_) {
      confirm_time_mode();
    }
  }

  std::optional<HttpResponse> confirm_time_mode()
  {
    time_mode_synced_ = false;
    if (node_.get_parameter("use_sim_time").as_bool() != use_sim_time_ ||
      std::any_of(vehicles_.begin(), vehicles_.end(), [this](const auto & vehicle) {
        return vehicle.node->get_parameter("use_sim_time").as_bool() != use_sim_time_;
      }))
    {
      return reply(false, "Web 节点的时间模式与启动参数不同，请停止任务后重新启动双车 Web", 409);
    }
    const auto modes = read_time_modes();
    if (modes.error) {
      return modes.error;
    }
    if (std::any_of(modes.values.begin(), modes.values.end(),
      [this](bool enabled) {return enabled != use_sim_time_;}))
    {
      if (const auto error = synchronize_time_mode(modes.values)) {
        return error;
      }
    }
    time_mode_synced_ = true;
    return std::nullopt;
  }

  std::optional<HttpResponse> verify_time_mode()
  {
    if (const auto error = confirm_time_mode()) {
      return error;
    }
    return verify_sim_clock();
  }

  std::optional<HttpResponse> verify_sim_clock() const
  {
    if (use_sim_time_) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (sim_clock_received_ == Clock::time_point{} || Clock::now() - sim_clock_received_ > 2s ||
        node_.get_clock()->now().nanoseconds() == 0)
      {
        return reply(false, "尚未收到有效的 /clock，请启动或继续仿真", 409);
      }
    }
    return std::nullopt;
  }

  std::optional<HttpResponse> synchronize_time_mode(const std::vector<bool> & previous)
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      // Check reception time so an existing clock mismatch cannot hide a running task.
      if (mission_received_ == Clock::time_point{} || now - mission_received_ > 3s) {
        return reply(false, "等待协同调度器报告任务状态", 503);
      }
      if (mission_.mission_status == MissionState::RUNNING ||
        std::any_of(mission_.vehicles.begin(), mission_.vehicles.end(),
          [](const auto & vehicle) {return vehicle.active_task_id != 0;}))
      {
        return reply(false, "请先暂停或取消协同任务，并等待当前目标停止", 409);
      }
      for (const auto & vehicle : vehicles_) {
        if (vehicle.process_received == Clock::time_point{} || now - vehicle.process_received > 3s) {
          return reply(false, vehicle.name + " 进程代理未报告状态", 503);
        }
        if (vehicle.motion_report_received == Clock::time_point{} ||
          now - vehicle.motion_report_received > 500ms)
        {
          return reply(false, vehicle.name + " 运动保护节点未报告状态", 503);
        }
        if (std::any_of(vehicle.processes.targets.begin(), vehicle.processes.targets.end(),
          [](const auto & target) {return target.running;}) ||
          vehicle.motion_report_active)
        {
          return reply(false, "请停止车辆运动与两车的定位、导航和硬件进程", 409);
        }
      }
    }
    const rclcpp::Parameter mode("use_sim_time", use_sim_time_);
    auto set = std::make_shared<SetParametersAtomically::Request>();
    set->parameters = {mode.to_parameter_msg()};
    for (std::size_t i = 0; i < previous.size(); ++i) {
      if (previous[i] == use_sim_time_) {
        continue;
      }
      const auto & target = time_mode_nodes_[i];
      const auto response = call<SetParametersAtomically>(target.set, set, time_mode_service_timeout);
      if (!response || !response->result.successful) {
        return reply(false, target.name + " 未应用时间模式。请检查节点后重试" +
          (response ? "，" + response->result.reason : ""), response ? 409 : 503);
      }
    }
    const auto updated = read_time_modes();
    if (updated.error) {
      return *updated.error;
    }
    for (std::size_t i = 0; i < updated.values.size(); ++i) {
      if (updated.values[i] != use_sim_time_) {
        return reply(false, time_mode_nodes_[i].name + " 的时间模式尚未一致，请重试", 409);
      }
    }
    return std::nullopt;
  }

  HttpResponse mission_request(const HttpRequest & request)
  {
    if (request.method == "GET") {
      auto snapshot = state("", std::nullopt);
      auto data = std::move(snapshot["mission"]);
      data["vehicles"] = std::move(snapshot["vehicles"]);
      return HttpResponse::json(std::move(data));
    }
    const auto & body = request.body;
    if (body.contains("tasks")) {
      const auto & items = body.at("tasks");
      if (!items.is_array() || items.empty() || items.size() > 500) {
        return reply(false, "provide between 1 and 500 tasks", 400);
      }
      auto cmd = std::make_shared<SetMission::Request>();
      cmd->auto_start = body.value("auto_start", false);
      if (cmd->auto_start) {
        if (const auto error = verify_time_mode()) {
          return *error;
        }
      }
      for (const auto & item : items) {
        const auto & raw_id = item.at("task_id");
        if (!raw_id.is_number_integer() || raw_id.is_boolean()) {
          return reply(false, "task_id must be a positive integer", 400);
        }
        const auto parsed_id = raw_id.get<std::int64_t>();
        if (parsed_id <= 0 || parsed_id > std::numeric_limits<std::uint32_t>::max()) {
          return reply(false, "task_id out of range", 400);
        }
        MissionTask message;
        message.task_id = static_cast<std::uint32_t>(parsed_id);
        auto & target = message.target_pose;
        target.header.frame_id = "map";
        target.header.stamp = node_.get_clock()->now();
        target.pose.position.x = item.at("x").get<double>();
        target.pose.position.y = item.at("y").get<double>();
        target.pose.position.z = item.value("z", 0.0);
        const auto yaw = item.value("yaw", 0.0);
        if (!std::isfinite(yaw) || !std::isfinite(target.pose.position.x) ||
          !std::isfinite(target.pose.position.y) || !std::isfinite(target.pose.position.z))
        {
          return reply(false, "task coordinates must be finite", 400);
        }
        target.pose.orientation.z = std::sin(yaw / 2);
        target.pose.orientation.w = std::cos(yaw / 2);
        message.preferred_robot = item.value("preferred_robot", std::string("auto"));
        cmd->tasks.push_back(std::move(message));
      }
      const auto & client = body.value("append", false) ? append_tasks_client_ : tasks_client_;
      const auto result = call<SetMission>(client, cmd);
      const bool ok = result && result->ok;
      return reply(ok, result ? result->message : "mission coordinator unavailable",
        result ? (ok ? 200 : 409) : 503);
    }
    const auto action = body.value("action", std::string{});
    const std::array<std::string, 7> actions{
      "start", "pause", "resume", "cancel", "clear", "takeover", "recover_robot"};
    const auto found = std::find(actions.begin(), actions.end(), action);
    if (found == actions.end()) {
      return reply(false, "invalid mission command", 400);
    }
    if (action == "start" || action == "resume") {
      if (const auto error = verify_time_mode()) {
        return *error;
      }
    }
    return change_mission(std::distance(actions.begin(), found), body.value("robot", std::string{}));
  }

  HttpResponse change_mission(std::uint8_t command, const std::string & target)
  {
    auto cmd = std::make_shared<MissionControl::Request>();
    cmd->command = command;
    cmd->target_robot = target;
    const auto result = call<MissionControl>(mission_client_, cmd, command == cmd->PAUSE ? 300ms : 1500ms);
    const bool ok = result && result->ok;
    return reply(ok, result ? result->message : "mission coordinator unavailable",
      result ? (ok ? 200 : 409) : 503);
  }

  HttpResponse process_request(const HttpRequest & request, const MapSelection & map)
  {
    if (request.method == "GET") {
      auto * vehicle = find(query(request, "robot"));
      if (!vehicle) {
        return reply(false, "invalid robot", 400);
      }
      auto cmd = std::make_shared<GetProcessLogs::Request>();
      cmd->target = query(request, "target");
      const auto requested_lines = query(request, "lines");
      std::int64_t line_count = 100;
      if (!requested_lines.empty()) {
        std::size_t parsed_len = 0;
        line_count = std::stoll(requested_lines, &parsed_len);
        if (parsed_len != requested_lines.size()) {
          return reply(false, "invalid lines query parameter", 400);
        }
      }
      cmd->max_lines = static_cast<std::int32_t>(std::clamp<std::int64_t>(line_count, 1, 500));
      const auto result = call<GetProcessLogs>(vehicle->logs, cmd);
      if (!result) {
        return reply(false, "process agent unavailable", 503);
      }
      return HttpResponse::json({{"ok", result->ok}, {"message", result->message},
          {"lines", result->lines}}, result->ok ? 200 : 400);
    }
    const auto & body = request.body;
    auto * vehicle = find(body.value("robot", std::string{}));
    if (!vehicle) {
      return reply(false, "invalid robot", 400);
    }
    auto cmd = std::make_shared<ProcessControl::Request>();
    cmd->target = body.value("target", std::string{});
    cmd->action = body.value("action", std::string{});
    cmd->map_path = body.value("map_path", map.name.value_or(""));
    cmd->planner = body.value("planner", std::string("grid"));
    cmd->use_sim = use_sim_time_;
    if (cmd->action == "start" || cmd->action == "restart") {
      if (const auto error = verify_time_mode()) {
        return *error;
      }
    }
    const auto result = call<ProcessControl>(vehicle->agent, cmd, 3500ms);
    if (!result) {
      return reply(false, "process agent unavailable", 503);
    }
    if (result->ok && cmd->target == "navigation" && cmd->action != "start") {
      if (cmd->action == "stop") {
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle->clear_tracks();
      }
      vehicle->robot->navigation_stopped();
    }
    return HttpResponse::json({{"ok", result->ok}, {"message", result->message},
        {"state", process(result->state)}}, result->ok ? 200 : 409);
  }

  static json downsample_pcd(const std::filesystem::path & path, std::size_t max_points)
  {
    json points = json::array();
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (path.empty() || !std::filesystem::exists(path) ||
      pcl::io::loadPCDFile(path.string(), cloud) < 0)
    {
      return points;
    }
    const auto stride = std::max<std::size_t>(1, (cloud.size() + max_points - 1) / max_points);
    for (std::size_t i = 0; i < cloud.size(); i += stride) {
      const auto & p = cloud[i];
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        points.push_back({p.x, p.y, p.z});
      }
    }
    return points;
  }

  HttpResponse map_request(const MapSelection & selection)
  {
    if (!selection.entry) {
      return HttpResponse::json({
        {"points", json::array()}, {"ground_points", json::array()}, {"map", ""}});
    }
    std::lock_guard<std::mutex> lock(map_mutex_);
    const auto & path = selection.entry->global_map_path;
    const auto & ground = selection.entry->ground_map_path;
    if (map_path_ != path) {
      auto points = downsample_pcd(path, 26000);
      if (points.empty()) {
        pcl::PointCloud<pcl::PointXYZ> probe;
        if (pcl::io::loadPCDFile(path.string(), probe) < 0) {
          return reply(false, "could not read the local prior map", 404);
        }
      }
      map_path_ = path;
      map_points_ = std::move(points);
      ground_points_ = downsample_pcd(ground, 20000);
    }
    return HttpResponse::json({
      {"points", map_points_}, {"ground_points", ground_points_}, {"map", map_path_.string()}});
  }

  HttpResponse vehicle_action(const HttpRequest & request, const MapSelection & map)
  {
    auto * vehicle = find(request.body.value("robot", std::string{}));
    if (!vehicle) {
      return reply(false, "provide robot diff_drive or ackermann", 400);
    }
    const bool joystick = request.path == "/api/teleop";
    const double throttle = joystick ? request.body.value("throttle", 0.0) : 0.0;
    const double steering = joystick ? request.body.value("steering", 0.0) : 0.0;
    const bool zero = joystick &&
      std::isfinite(throttle) && std::isfinite(steering) &&
      std::abs(throttle) < teleop_deadzone_ && std::abs(steering) < teleop_deadzone_;
    if (joystick && !zero) {
      if (const auto error = verify_sim_clock()) {
        return *error;
      }
    }
    bool running, available, handoff, guard_available;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      available = mission_available_unlocked();
      running = mission_.mission_status == MissionState::RUNNING;
      guard_available = Clock::now() - vehicle->motion_received <= 500ms && !vehicle->motion.locked;
      const bool goals_stopped = std::none_of(mission_.vehicles.begin(), mission_.vehicles.end(),
          [](const auto & item) {return item.active_task_id != 0;});
      handoff = guard_available && !vehicle->motion.nav_permitted &&
        goals_stopped && (vehicle->motion.stopped || vehicle->motion.manual_active);
    }
    if (request.path != "/api/initialpose" && !zero) {
      if (!available) {
        return reply(false, "mission coordinator unavailable", 503);
      }
      if (running) {
        if (joystick) {
          auto response = change_mission(MissionControl::Request::PAUSE, "");
          if (response.status != 200) {
            return response;
          }
          return HttpResponse::json({{"ok", true}, {"pending", true},
              {"message", "waiting for vehicles to stop"}}, 202);
        }
        return reply(false, "pause mission and wait for navigation to stop", 409);
      }
      if (joystick && !handoff) {
        return guard_available ?
          HttpResponse::json({{"ok", true}, {"pending", true},
              {"message", "waiting for the vehicle to stop"}}, 202) :
          reply(false, "vehicle motion guard unavailable or locked", 409);
      }
    }
    const bool authorize = request.path == "/api/goal" || request.path == "/api/navigation/resume";
    if (authorize || (joystick && !zero && !time_mode_synced_)) {
      if (const auto error = authorize ? verify_time_mode() : confirm_time_mode()) {
        return *error;
      }
    }
    if (authorize) {
      if (!handoff) {
        return reply(false, "wait for the current motion to stop", 409);
      }
      auto permission = std::make_shared<SetBool::Request>();
      permission->data = true;
      auto result = call<SetBool>(vehicle->authorize, permission);
      if (!result || !result->success) {
        return reply(false, result ? result->message : "vehicle motion guard unavailable",
          result ? 409 : 503);
      }
    }
    auto response = vehicle->robot->route(request.path, request.body, map.name);
    if (authorize && response && response->status >= 400) {
      auto revoke = std::make_shared<SetBool::Request>();
      revoke->data = false;
      vehicle->authorize->async_send_request(revoke,
        [](rclcpp::Client<SetBool>::SharedFuture) {});
    }
    return HttpResponse::json(std::move(response->body), response->status);
  }

  std::optional<HttpResponse> route(const HttpRequest & request, const MapSelection & map)
  {
    const auto & path = request.path;
    if (path == "/api/coop/map" && request.method == "GET") {
      return map_request(map);
    }
    if (path == "/api/coop/poses" && request.method == "GET") {
      return pose_response(query(request, "external_obstacles") == "1");
    }
    if (request.method == "GET" && path == "/api/pose") {
      return HttpResponse::json(state(query(request, "robot"), map.name));
    }
    const bool mission = path == "/api/coop/mission";
    const bool process_route = path == "/api/coop/process" || path == "/api/coop/process/logs";
    if (!mission && !process_route && !control_path(path)) {
      return std::nullopt;
    }
    if (request.method == "POST" && !request.body.is_object()) {
      return reply(false, "request must be a JSON object", 400);
    }
    if (path == "/api/coop/process/logs" && request.method != "GET") {
      return reply(false, "method not allowed", 405);
    }
    if (request.method != "POST" && !(request.method == "GET" &&
      (mission || path == "/api/coop/process/logs")))
    {
      return reply(false, "method not allowed", 405);
    }
    if (request.method == "GET") {
      return mission ? mission_request(request) : process_request(request, map);
    }
    const std::string coop_action = mission ? request.body.value("action", std::string{}) : "";
    const bool emergency_stop =
      (mission && (coop_action == "pause" || coop_action == "cancel" || coop_action == "takeover")) ||
      (path == "/api/teleop" &&
        std::abs(request.body.value("throttle", 0.0)) < teleop_deadzone_ &&
        std::abs(request.body.value("steering", 0.0)) < teleop_deadzone_);
    std::unique_lock<std::mutex> lock(command_mutex_, std::defer_lock);
    if (!emergency_stop) {
      if (!lock.try_lock()) {
        return reply(false, "another vehicle command is pending", 409);
      }
    }
    if (process_route) {
      return process_request(request, map);
    }
    return mission ? mission_request(request) : vehicle_action(request, map);
  }

  rclcpp::Node & node_;
  const TfTree & tf_;
  const bool use_sim_time_;
  std::array<Vehicle, 2> vehicles_{Vehicle("diff_drive"), Vehicle("ackermann")};
  mutable std::mutex state_mutex_;
  std::mutex command_mutex_;
  std::vector<TimeModeNode> time_mode_nodes_;
  std::atomic_bool time_mode_synced_{false};
  rclcpp::CallbackGroup::SharedPtr time_mode_group_;
  rclcpp::TimerBase::SharedPtr time_mode_timer_;
  Clock::time_point sim_clock_received_{};
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  MissionState mission_;
  Clock::time_point mission_received_{};
  rclcpp::Client<MissionControl>::SharedPtr mission_client_;
  rclcpp::Client<SetMission>::SharedPtr tasks_client_;
  rclcpp::Client<SetMission>::SharedPtr append_tasks_client_;
  rclcpp::Subscription<MissionState>::SharedPtr mission_sub_;
  std::mutex map_mutex_;
  std::filesystem::path map_path_;
  json map_points_ = json::array();
  json ground_points_ = json::array();
  double teleop_deadzone_{0.08};
};

DualControl::DualControl(rclcpp::Node & node, const TfTree & tf)
: impl_(std::make_unique<Impl>(node, tf)) {}
DualControl::~DualControl() = default;

void DualControl::attach(rclcpp::Executor & executor)
{
  for (const auto & vehicle : impl_->vehicles_) {
    executor.add_node(vehicle.node);
  }
}

void DualControl::shutdown()
{
  impl_->time_mode_timer_->cancel();
  for (auto & vehicle : impl_->vehicles_) {
    vehicle.robot->shutdown();
  }
}

void DualControl::clear_tracks()
{
  std::lock_guard<std::mutex> lock(impl_->state_mutex_);
  for (auto & vehicle : impl_->vehicles_) {
    vehicle.clear_tracks();
  }
}

bool DualControl::busy() const {return impl_->busy();}
bool DualControl::map_in_use() const {return impl_->map_in_use();}
json DualControl::state(
  const std::string & focus, const std::optional<std::string> & selected_map) const
{
  return impl_->state(focus, selected_map);
}

std::optional<HttpResponse> DualControl::route(
  const HttpRequest & request, const MapSelection & map)
{
  try {
    return impl_->route(request, map);
  } catch (const nlohmann::json::exception & error) {
    return reply(false, error.what(), 400);
  } catch (const std::invalid_argument & error) {
    return reply(false, error.what(), 400);
  } catch (const std::out_of_range & error) {
    return reply(false, error.what(), 400);
  }
}
}  // namespace web_control
