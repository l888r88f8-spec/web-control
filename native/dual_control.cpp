#include "dual_control.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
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
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/io/pcd_io.h>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "cloud_response.hpp"
#include "robot_control.hpp"
#include "terrain.hpp"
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
using std_srvs::srv::Trigger;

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

struct Waypoint
{
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  std::string frame_id;
  Clock::time_point received{};
};

struct PlannerHeartbeat
{
  Clock::time_point received{};
  bool ready = false;
  std::string backend;
  std::string code;
  std::string detail;
  json last_plan = nullptr;
};

struct LocalizationDiag
{
  Clock::time_point received{};
  std::uint8_t level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  std::string message;
  std::optional<double> fitness;
};

json diagnostic_fields(const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  json fields = json::object();
  for (const auto & entry : status.values) {
    fields[entry.key] = entry.value;
  }
  fields["detail"] = status.message;
  return fields;
}

struct TimeModeNode
{
  std::string name;
  std::string robot;  // empty for shared nodes (/coop_mission_coordinator, /peer_obstacle_bridge)
  bool optional = false;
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
    waypoint = {};
  }

  void clear_planner()
  {
    planner = {};
  }

  void clear_localization_diag()
  {
    localization_diag = {};
  }

  const std::string name;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<RobotControl> robot;
  rclcpp::Client<ProcessControl>::SharedPtr agent;
  rclcpp::Client<GetProcessLogs>::SharedPtr logs;
  rclcpp::Client<SetBool>::SharedPtr authorize;
  rclcpp::Client<SetParametersAtomically>::SharedPtr fault_set;
  rclcpp::Client<Trigger>::SharedPtr fault_reset;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  ProcessStatus processes;
  Clock::time_point process_received{};
  json fault_status = nullptr;
  Clock::time_point fault_status_received{};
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
  PlannerHeartbeat planner;
  LocalizationDiag localization_diag;
  Clock::time_point nav_stopped_at{};
  Clock::time_point loc_stopped_at{};
  bool time_synced = false;
  Track path, mapping_path, trajectory, probe;
  Waypoint waypoint;
  std::shared_ptr<const std::string> grid_terrain_wcb1;
  std::uint64_t grid_terrain_revision{0};
};

std::array<double, 3> transform_point(
  const geometry_msgs::msg::Transform & tf, double x, double y, double z)
{
  const double qx = tf.rotation.x;
  const double qy = tf.rotation.y;
  const double qz = tf.rotation.z;
  const double qw = tf.rotation.w;
  const double tx = 2.0 * (qy * z - qz * y);
  const double ty = 2.0 * (qz * x - qx * z);
  const double tz = 2.0 * (qx * y - qy * x);
  return {
    x + qw * tx + (qy * tz - qz * ty) + tf.translation.x,
    y + qw * ty + (qz * tx - qx * tz) + tf.translation.y,
    z + qw * tz + (qx * ty - qy * tx) + tf.translation.z,
  };
}

std::optional<std::int32_t> target_pid(const ProcessStatus & status, std::string_view target_name)
{
  const auto item = std::find_if(status.targets.begin(), status.targets.end(),
      [&](const auto & target) {return target.target == target_name && target.running;});
  return item == status.targets.end() ? std::nullopt : std::make_optional(item->pid);
}

std::optional<std::int32_t> navigation_pid(const ProcessStatus & status)
{
  return target_pid(status, "navigation");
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
    sim_reset_client_(node.create_client<Trigger>("/sim/reset_world")),
    teleop_deadzone_(node.has_parameter("teleop_deadzone") ?
      std::clamp(node.get_parameter("teleop_deadzone").as_double(), 0.0, 0.99) : 0.08)
  {
    if (node_.get_parameter("use_sim_time").as_bool() != use_sim_time_ &&
      !node_.set_parameter(rclcpp::Parameter("use_sim_time", use_sim_time_)).successful)
    {
      throw std::runtime_error("could not set the Web clock from the cooperative launch setting");
    }
    const std::array<std::tuple<const char *, const char *, bool>, 8> nodes{{
      {"/coop_mission_coordinator", "", false},
      {"/peer_obstacle_bridge", "", true},
      {"/diff_drive/motion_guard", "diff_drive", false},
      {"/diff_drive/process_agent", "diff_drive", false},
      {"/diff_drive/fault_injector", "diff_drive", true},
      {"/ackermann/motion_guard", "ackermann", false},
      {"/ackermann/process_agent", "ackermann", false},
      {"/ackermann/fault_injector", "ackermann", true},
    }};
    for (const auto & [name, robot, optional] : nodes) {
      const std::string path(name);
      time_mode_nodes_.push_back({path, robot, optional,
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
    diagnostics_sub_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10),
      [this](const diagnostic_msgs::msg::DiagnosticArray & message) {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (const auto & status : message.status) {
          if (status.name != "FAST-LIO2 map localization") {
            continue;
          }
          for (auto & vehicle : vehicles_) {
            if (status.hardware_id == vehicle.name + "/base_link" ||
              status.hardware_id == vehicle.name + "_base_link")
            {
              LocalizationDiag diag;
              diag.received = now;
              diag.level = status.level;
              diag.message = status.message;
              for (const auto & kv : status.values) {
                if (kv.key == "registration_fitness_m2") {
                  try {
                    const double val = std::stod(kv.value);
                    if (std::isfinite(val)) {
                      diag.fitness = val;
                    }
                  } catch (...) {
                  }
                }
              }
              vehicle.localization_diag = std::move(diag);
            }
          }
        }
      });
    for (auto & vehicle : vehicles_) {
      setup_vehicle(vehicle);
    }
    coop_map_status_sub_ = node_.create_subscription<std_msgs::msg::String>(
      "/coop_map/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String & msg) {
        try {
          auto parsed = json::parse(msg.data);
          if (parsed.is_object()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            coop_map_status_ = std::move(parsed);
            coop_map_status_received_ = Clock::now();
          }
        } catch (const json::exception &) {
        }
      });
    coop_explore_status_sub_ = node_.create_subscription<std_msgs::msg::String>(
      "/coop_explore/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String & msg) {
        try {
          auto parsed = json::parse(msg.data);
          if (parsed.is_object()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            coop_explore_status_ = std::move(parsed);
            coop_explore_status_received_ = Clock::now();
          }
        } catch (const json::exception &) {
        }
      });
    coop_explore_markers_sub_ = node_.create_subscription<visualization_msgs::msg::MarkerArray>(
      "/coop_explore/markers", rclcpp::QoS(5).reliable(),
      [this](const visualization_msgs::msg::MarkerArray & msg) {
        json items = json::array();
        for (const auto & m : msg.markers) {
          if (m.action == visualization_msgs::msg::Marker::DELETEALL ||
            m.action == visualization_msgs::msg::Marker::DELETE)
          {
            continue;
          }
          if (m.type == visualization_msgs::msg::Marker::SPHERE) {
            if (!std::isfinite(m.pose.position.x) || !std::isfinite(m.pose.position.y) ||
              !std::isfinite(m.pose.position.z))
            {
              continue;
            }
            items.push_back({
              {"kind", "sphere"},
              {"ns", m.ns},
              {"id", m.id},
              {"color", {m.color.r, m.color.g, m.color.b}},
              {"scale", m.scale.x},
              {"pos", {m.pose.position.x, m.pose.position.y, m.pose.position.z}},
            });
          } else if (m.type == visualization_msgs::msg::Marker::ARROW && m.points.size() >= 2) {
            const auto & p0 = m.points[0];
            const auto & p1 = m.points[1];
            if (!std::isfinite(p0.x) || !std::isfinite(p0.y) || !std::isfinite(p0.z) ||
              !std::isfinite(p1.x) || !std::isfinite(p1.y) || !std::isfinite(p1.z))
            {
              continue;
            }
            items.push_back({
              {"kind", "arrow"},
              {"ns", m.ns},
              {"id", m.id},
              {"color", {m.color.r, m.color.g, m.color.b}},
              {"points", {{p0.x, p0.y, p0.z}, {p1.x, p1.y, p1.z}}},
            });
          }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        coop_explore_markers_ = std::move(items);
        coop_explore_markers_received_ = Clock::now();
      });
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
    for (const char * name : {"teleop_max_linear_speed", "teleop_max_angular_speed",
      "teleop_wheelbase", "teleop_max_steer_angle", "teleop_steering_exponent",
      "teleop_deadzone", "teleop_publish_rate", "teleop_command_timeout"})
    {
      if (node_.has_parameter(name)) {
        options.append_parameter_override(name, node_.get_parameter(name).as_double());
      }
    }
    vehicle.node = std::make_shared<rclcpp::Node>("web_control_" + vehicle.name, "/", options);
    vehicle.robot = std::make_unique<RobotControl>(*vehicle.node, vehicle.name == "ackermann");
    vehicle.agent = node_.create_client<ProcessControl>(prefix + "/process_agent/control");
    vehicle.logs = node_.create_client<GetProcessLogs>(prefix + "/process_agent/get_logs");
    vehicle.authorize = node_.create_client<SetBool>(prefix + "/coop/manual_navigation");
    vehicle.fault_set = node_.create_client<SetParametersAtomically>(
      prefix + "/fault_injector/set_parameters_atomically");
    vehicle.fault_reset = node_.create_client<Trigger>(prefix + "/coop/fault_injector/reset");
    auto & subscriptions = vehicle.subscriptions;
    subscriptions.push_back(node_.create_subscription<std_msgs::msg::String>(
      prefix + "/coop/fault_injector/status", rclcpp::QoS(1).transient_local(),
      [this, &vehicle](const std_msgs::msg::String & msg) {
        try {
          auto parsed = json::parse(msg.data);
          if (parsed.is_object()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            vehicle.fault_status = std::move(parsed);
            vehicle.fault_status_received = Clock::now();
          }
        } catch (const json::exception &) {
        }
      }));
    subscriptions.push_back(node_.create_subscription<ProcessStatus>(
      prefix + "/process_agent/status", rclcpp::QoS(1).transient_local(),
      [this, &vehicle](const ProcessStatus & msg) {
        if (msg.robot_id == vehicle.name) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          const auto previous_nav = navigation_pid(vehicle.processes);
          const auto current_nav = navigation_pid(msg);
          const auto previous_exp = target_pid(vehicle.processes, "exploration");
          const auto current_exp = target_pid(msg, "exploration");
          if ((previous_nav && previous_nav != current_nav) ||
            (previous_exp && previous_exp != current_exp))
          {
            vehicle.clear_tracks();
            vehicle.clear_planner();
          }
          const auto previous_loc = target_pid(vehicle.processes, "localization");
          const auto current_loc = target_pid(msg, "localization");
          if (previous_loc && previous_loc != current_loc) {
            vehicle.clear_localization_diag();
          }
          vehicle.processes = msg;
          vehicle.process_received = Clock::now();
        }
      }));
    subscriptions.push_back(node_.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      prefix + "/navigation/planner_readiness", rclcpp::QoS(1).reliable().durability_volatile(),
      [this, &vehicle](const diagnostic_msgs::msg::DiagnosticArray & msg) {
        using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
        const auto readiness = std::find_if(msg.status.begin(), msg.status.end(),
          [](const auto & status) {
            return status.name == "navigation/planner_readiness" &&
                   (status.hardware_id == "grid" || status.hardware_id == "original");
          });
        if (readiness == msg.status.end()) {
          return;
        }
        PlannerHeartbeat heartbeat;
        heartbeat.received = Clock::now();
        heartbeat.ready = readiness->level == DiagnosticStatus::OK;
        heartbeat.backend = readiness->hardware_id;
        const auto fields = diagnostic_fields(*readiness);
        heartbeat.code = fields.value("code", "");
        heartbeat.detail = fields.value("detail", "");
        for (const auto & status : msg.status) {
          if (status.name == "navigation/last_plan" && status.hardware_id == readiness->hardware_id) {
            auto result = diagnostic_fields(status);
            result["status"] = status.level == DiagnosticStatus::OK ? "success" :
              status.level == DiagnosticStatus::WARN ? "canceled" : "failure";
            heartbeat.last_plan = std::move(result);
            break;
          }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle.planner = std::move(heartbeat);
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
    subscriptions.push_back(node_.create_subscription<nav_msgs::msg::Path>(
      prefix + "/pgo/map_path", rclcpp::QoS(5).reliable(),
      [this, &vehicle](const nav_msgs::msg::Path & msg) {
        save_mapping_track(vehicle.mapping_path, msg.header.frame_id, msg.poses);
      }));
    subscriptions.push_back(node_.create_subscription<geometry_msgs::msg::PointStamped>(
      prefix + "/way_point", rclcpp::QoS(5).reliable(),
      [this, &vehicle](const geometry_msgs::msg::PointStamped & msg) {
        if (!std::isfinite(msg.point.x) || !std::isfinite(msg.point.y) ||
          !std::isfinite(msg.point.z))
        {
          return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle.waypoint.valid = true;
        vehicle.waypoint.x = msg.point.x;
        vehicle.waypoint.y = msg.point.y;
        vehicle.waypoint.z = msg.point.z;
        vehicle.waypoint.frame_id = msg.header.frame_id;
        vehicle.waypoint.received = Clock::now();
      }));
    subscriptions.push_back(node_.create_subscription<visualization_msgs::msg::MarkerArray>(
      prefix + "/grid_global_planner/terrain", rclcpp::QoS(1).reliable().transient_local(),
      [this, &vehicle](const visualization_msgs::msg::MarkerArray & msg) {
        auto mesh = convert_terrain(msg);
        if (mesh.positions.empty()) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (vehicle.grid_terrain_wcb1) {
            vehicle.grid_terrain_wcb1.reset();
            ++vehicle.grid_terrain_revision;
          }
          return;
        }
        const json metadata = {
          {"layer", "grid_terrain"},
          {"format", "triangles"},
          {"frame_id", mesh.frame_id.empty() ? "map" : mesh.frame_id},
          {"count", mesh.positions.size() / 3},
          {"source", "live:" + vehicle.name},
        };
        auto payload = std::make_shared<std::string>(
          terrain_cloud_response(metadata, mesh.positions, mesh.colors));
        std::lock_guard<std::mutex> lock(state_mutex_);
        vehicle.grid_terrain_wcb1 = std::move(payload);
        ++vehicle.grid_terrain_revision;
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

  void save_mapping_track(
    Track & track, const std::string & frame,
    const std::vector<geometry_msgs::msg::PoseStamped> & poses)
  {
    std::optional<geometry_msgs::msg::TransformStamped> map_tf;
    const bool in_map = (frame == "map" || frame == "/map" || frame.empty());
    if (!in_map) {
      map_tf = tf_.lookup_transform("map", frame);
    }
    json data = json::array();
    if (!poses.empty()) {
      const auto stride = std::max<std::size_t>(1, (poses.size() + 511) / 512);
      std::size_t last_pushed = 0;
      auto push_idx = [&](std::size_t i) {
          const auto & p = poses[i].pose.position;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            return;
          }
          if (map_tf) {
            const auto pt = transform_point(map_tf->transform, p.x, p.y, p.z);
            data.push_back({pt[0], pt[1], pt[2]});
          } else {
            data.push_back({p.x, p.y, p.z});
          }
        };
      for (std::size_t i = 0; i < poses.size(); i += stride) {
        push_idx(i);
        last_pushed = i;
      }
      if (last_pushed + 1 < poses.size()) {
        push_idx(poses.size() - 1);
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
    json trajectories = json::object();
    json probes = json::object();
    json ranges = json::object();
    std::vector<float> points;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      const bool mission_ok = mission_available_unlocked();
      for (const auto & vehicle : vehicles_) {
        const auto * summary = find_summary(vehicle.name);
        auto [current_pose, has_fresh_tf] = vehicle_pose(vehicle, summary);
        const bool online = has_fresh_tf || (summary && mission_ok && summary->online);
        poses[vehicle.name] = std::move(current_pose);
        trajectories[vehicle.name] = online && now - vehicle.trajectory.received <= 4s ?
          vehicle.trajectory.values : json::array();
        probes[vehicle.name] = online && now - vehicle.probe.received <= 4s ?
          vehicle.probe.values : json::array();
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
      return HttpResponse::json({
        {"poses", std::move(poses)},
        {"trajectories", std::move(trajectories)},
        {"probes", std::move(probes)}});
    }
    const json metadata = {{"format", "points"}, {"count", points.size() / 3},
      {"poses", std::move(poses)}, {"trajectories", std::move(trajectories)},
      {"probes", std::move(probes)}, {"obstacle_ranges", std::move(ranges)}};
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
      const bool agent_online = data["agent_online"] == true;
      const bool loc_running = vehicle_target_running(vehicle, "localization", now);
      const bool nav_running = vehicle_target_running(vehicle, "navigation", now);
      const bool loc_recently_stopped = !loc_running &&
        vehicle.loc_stopped_at != Clock::time_point{} &&
        now - vehicle.loc_stopped_at <= 4s &&
        vehicle.localization_diag.received <= vehicle.loc_stopped_at;
      const bool nav_recently_stopped = !nav_running &&
        vehicle.nav_stopped_at != Clock::time_point{} &&
        now - vehicle.nav_stopped_at <= 4s &&
        vehicle.planner.received <= vehicle.nav_stopped_at;
      if (loc_recently_stopped) {
        data["online"] = false;
      }
      {
        std::string active_planner;
        if (agent_online) {
          for (const auto & entry : vehicle.processes.targets) {
            if (entry.target == "navigation") {
              active_planner = entry.active_planner;
              break;
            }
          }
        }
        const bool has_heartbeat = vehicle.planner.received != Clock::time_point{};
        const double age_sec = has_heartbeat ?
          std::chrono::duration<double>(now - vehicle.planner.received).count() : 0.0;
        const bool heartbeat_fresh = !nav_recently_stopped && has_heartbeat && age_sec <= 3.0;
        const std::string planner_name = !vehicle.planner.backend.empty() ?
          vehicle.planner.backend : active_planner;
        if (nav_recently_stopped) {
          data["planner_readiness"] = {
            {"ready", false},
            {"status", "stopped"},
            {"planner", active_planner},
            {"code", ""},
            {"detail", ""},
            {"age_sec", nullptr}};
          data["planner_result"] = nullptr;
        } else if (heartbeat_fresh) {
          data["planner_readiness"] = {
            {"ready", vehicle.planner.ready},
            {"status", vehicle.planner.ready ? "ready" : "not_ready"},
            {"planner", planner_name},
            {"code", vehicle.planner.code},
            {"detail", vehicle.planner.detail},
            {"age_sec", age_sec}};
          data["planner_result"] = vehicle.planner.last_plan;
        } else if (agent_online && !nav_running) {
          data["planner_readiness"] = {
            {"ready", false},
            {"status", "stopped"},
            {"planner", active_planner},
            {"code", ""},
            {"detail", ""},
            {"age_sec", nullptr}};
          data["planner_result"] = nullptr;
        } else if (has_heartbeat) {
          data["planner_readiness"] = {
            {"ready", false},
            {"status", "timeout"},
            {"planner", planner_name},
            {"code", vehicle.planner.code},
            {"detail", vehicle.planner.detail},
            {"age_sec", age_sec}};
          data["planner_result"] = vehicle.planner.last_plan;
        } else {
          data["planner_readiness"] = {
            {"ready", false},
            {"status", nav_running ? "waiting_for_planner" : "stopped"},
            {"planner", active_planner},
            {"code", ""},
            {"detail", ""},
            {"age_sec", nullptr}};
          data["planner_result"] = nullptr;
        }
      }
      if (!loc_recently_stopped &&
        vehicle.localization_diag.received != Clock::time_point{} &&
        now - vehicle.localization_diag.received <= 4s)
      {
        data["localization_diag"] = {
          {"ok", vehicle.localization_diag.level == diagnostic_msgs::msg::DiagnosticStatus::OK},
          {"level", vehicle.localization_diag.level},
          {"message", vehicle.localization_diag.message},
          {"fitness", vehicle.localization_diag.fitness ?
            json(*vehicle.localization_diag.fitness) : json(nullptr)}};
      } else {
        data["localization_diag"] = nullptr;
      }
      if (now - vehicle.motion_received <= 500ms) {
        data["locked"] = vehicle.motion.locked;
        data["stopped"] = vehicle.motion.stopped;
      }
      {
        const bool fault_online =
          vehicle.fault_status_received != Clock::time_point{} &&
          now - vehicle.fault_status_received <= 3s &&
          vehicle.fault_status.is_object();
        data["fault_injector"] = fault_online ?
          json{{"online", true}, {"status", vehicle.fault_status}} :
          json{{"online", false}, {"status", nullptr}};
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
    std::uint64_t grid_terrain_revision = 0;
    for (const auto & vehicle : vehicles_) {
      grid_terrain_revision += vehicle.grid_terrain_revision;
    }
    return {{"map_frame", "map"}, {"server_time", wall_time()},
      {"use_sim_time", use_sim_time_},
      {"sim_clock_ready", sim_clock_received_ != Clock::time_point{} &&
        now - sim_clock_received_ <= 2s},
      {"time_mode_synced", time_mode_synced_.load()},
      {"active_mapping_robot", active_mapping_robot_unlocked(now)},
      {"mapping_running", target_running_unlocked("mapping", now)},
      {"exploration_running", target_running_unlocked("exploration", now)},
      {"selected_map", selected_map.value_or("")},
      {"grid_terrain_revision", grid_terrain_revision},
      {"odom", {{"vehicle_pose", vehicles[name]["pose"]}}},
      {"vehicles", std::move(vehicles)}, {"mission", mission_state_unlocked()}};
  }

  static bool vehicle_target_running(
    const Vehicle & vehicle, const std::string & target, Clock::time_point now)
  {
    if (vehicle.process_received == Clock::time_point{} || now - vehicle.process_received > 3s) {
      return false;
    }
    return std::any_of(vehicle.processes.targets.begin(), vehicle.processes.targets.end(),
      [&target](const ProcessTargetState & item) {
        return item.running && item.target == target;
      });
  }

  static bool vehicle_online_unlocked(const Vehicle & vehicle, Clock::time_point now)
  {
    return (vehicle.process_received != Clock::time_point{} && now - vehicle.process_received <= 3s) ||
      (vehicle.motion_report_received != Clock::time_point{} && now - vehicle.motion_report_received <= 1s);
  }

  bool target_running_unlocked(const std::string & target, Clock::time_point now) const
  {
    return std::any_of(vehicles_.begin(), vehicles_.end(),
      [&](const Vehicle & vehicle) {
        return vehicle_target_running(vehicle, target, now);
      });
  }

  std::string active_mapping_robot_unlocked(Clock::time_point now) const
  {
    for (const auto & vehicle : vehicles_) {
      if (vehicle_target_running(vehicle, "mapping", now) ||
        vehicle_target_running(vehicle, "exploration", now))
      {
        return vehicle.name;
      }
    }
    return {};
  }

  bool target_running(const std::string & target) const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_running_unlocked(target, Clock::now());
  }

  json mapping_state() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto now = Clock::now();
    json mapping_robots = json::array();
    json mapping_vehicles = json::object();
    for (const auto & vehicle : vehicles_) {
      const bool agent_online = vehicle.process_received != Clock::time_point{} &&
        now - vehicle.process_received <= 3s;
      const bool mapping_running = vehicle_target_running(vehicle, "mapping", now);
      const bool exploration_running = vehicle_target_running(vehicle, "exploration", now);
      if (mapping_running) {
        mapping_robots.push_back(vehicle.name);
      }
      auto [pose_json, has_fresh_tf] = vehicle_pose(vehicle, nullptr);
      const bool path_fresh = mapping_running &&
        vehicle.mapping_path.received != Clock::time_point{} &&
        now - vehicle.mapping_path.received <= 15s;
      const bool nav_path_ready = exploration_running &&
        vehicle.path.received != Clock::time_point{};
      const bool traj_fresh = exploration_running &&
        vehicle.trajectory.received != Clock::time_point{} &&
        now - vehicle.trajectory.received <= 4s;
      json waypoint_json = nullptr;
      if (exploration_running && vehicle.waypoint.valid &&
        now - vehicle.waypoint.received <= 15s)
      {
        const bool wp_fresh = now - vehicle.waypoint.received <= 5s;
        waypoint_json = {
          {"x", vehicle.waypoint.x},
          {"y", vehicle.waypoint.y},
          {"z", vehicle.waypoint.z},
          {"frame_id", vehicle.waypoint.frame_id},
          {"status", wp_fresh ? "fresh" : "stale"},
        };
      }
      mapping_vehicles[vehicle.name] = {
        {"agent_online", agent_online},
        {"mapping_running", mapping_running},
        {"exploration_running", exploration_running},
        {"pose", std::move(pose_json)},
        {"has_tf", has_fresh_tf},
        {"mapping_path", path_fresh ? vehicle.mapping_path.values : json::array()},
        {"exploration_path", nav_path_ready ? vehicle.path.values : json::array()},
        {"exploration_trajectory", traj_fresh ? vehicle.trajectory.values : json::array()},
        {"waypoint", std::move(waypoint_json)},
      };
    }
    const bool coop_map_valid = coop_map_status_.is_object();
    const bool coop_explore_fresh = coop_explore_status_received_ != Clock::time_point{} &&
      now - coop_explore_status_received_ <= 15s && coop_explore_status_.is_object();
    const bool markers_fresh = coop_explore_markers_received_ != Clock::time_point{} &&
      now - coop_explore_markers_received_ <= 10s && coop_explore_markers_.is_array();
    return {
      {"mapping_robots", std::move(mapping_robots)},
      {"mapping_vehicles", std::move(mapping_vehicles)},
      {"coop_map", coop_map_valid ? coop_map_status_ : json(nullptr)},
      {"coop_explore", coop_explore_fresh ? coop_explore_status_ : json(nullptr)},
      {"coop_explore_markers", markers_fresh ? coop_explore_markers_ : json::array()},
    };
  }

  std::string active_mapping_robot() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return active_mapping_robot_unlocked(Clock::now());
  }

  bool busy() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto now = Clock::now();
    return (mission_available_unlocked() && mission_.mission_status == MissionState::RUNNING) ||
      !active_mapping_robot_unlocked(now).empty() ||
      std::any_of(vehicles_.begin(), vehicles_.end(), [now](const Vehicle & vehicle) {
        return now - vehicle.motion_received <= 500ms &&
          (vehicle.motion.nav_permitted || vehicle.motion.manual_active);
      });
  }

  bool map_in_use() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto now = Clock::now();
    return std::any_of(vehicles_.begin(), vehicles_.end(), [now](const Vehicle & vehicle) {
        return vehicle_target_running(vehicle, "localization", now) ||
          vehicle_target_running(vehicle, "navigation", now) ||
          vehicle_target_running(vehicle, "mapping", now) ||
          vehicle_target_running(vehicle, "exploration", now);
      });
  }

  struct TimeModes
  {
    std::vector<std::optional<bool>> values;
    std::optional<HttpResponse> error;
  };

  // Reads use_sim_time only for nodes required by `required_robot` (empty = all currently online).
  // Offline peers are skipped cleanly so single-board operation is never blocked by a powered-off peer.
  TimeModes read_time_modes(const std::string & required_robot) const
  {
    std::array<bool, 2> online_flags{false, false};
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      for (std::size_t i = 0; i < vehicles_.size(); ++i) {
        online_flags[i] = vehicle_online_unlocked(vehicles_[i], now);
      }
    }
    const auto is_vehicle_online = [&](const std::string & robot) {
      for (std::size_t i = 0; i < vehicles_.size(); ++i) {
        if (vehicles_[i].name == robot) {
          return online_flags[i];
        }
      }
      return false;
    };

    const auto names = node_.get_node_names();
    auto query = std::make_shared<GetParameters::Request>();
    query->names = {"use_sim_time"};
    TimeModes modes;
    modes.values.resize(time_mode_nodes_.size(), std::nullopt);
    for (std::size_t i = 0; i < time_mode_nodes_.size(); ++i) {
      const auto & target = time_mode_nodes_[i];
      const bool required = target.robot.empty() ?
        !target.optional :
        (required_robot.empty() ? is_vehicle_online(target.robot) : (target.robot == required_robot));
      if (!required && !target.robot.empty() && !is_vehicle_online(target.robot)) {
        continue;
      }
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
        if (required) {
          modes.error = reply(false, "无法读取 " + target.name + " 的时间模式", 503);
          break;
        }
        continue;
      }
      modes.values[i] = response->values.front().bool_value;
    }
    return modes;
  }

  void sync_time_mode_at_startup()
  {
    bool needs_sync = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      if (mission_received_ == Clock::time_point{} || now - mission_received_ > 3s) {
        coordinator_time_synced_ = false;
        time_mode_synced_ = false;
        return;
      }
      if (!coordinator_time_synced_) {
        needs_sync = true;
      }
      std::size_t online_count = 0;
      std::size_t synced_online_count = 0;
      for (auto & vehicle : vehicles_) {
        const bool online = vehicle.process_received != Clock::time_point{} &&
          now - vehicle.process_received <= 3s &&
          vehicle.motion_report_received != Clock::time_point{} &&
          now - vehicle.motion_report_received <= 1s;
        if (!online) {
          if (vehicle.process_received == Clock::time_point{} ||
            now - vehicle.process_received > 5s)
          {
            vehicle.time_synced = false;
          }
          continue;
        }
        ++online_count;
        if (vehicle.time_synced) {
          ++synced_online_count;
        } else {
          needs_sync = true;
        }
      }
      if (online_count == 0) {
        time_mode_synced_ = false;
        return;
      }
      if (!needs_sync) {
        time_mode_synced_ = coordinator_time_synced_ && (synced_online_count == online_count);
        return;
      }
    }
    std::unique_lock<std::mutex> lock(command_mutex_, std::try_to_lock);
    if (lock.owns_lock()) {
      confirm_time_mode("");
    }
  }

  std::optional<HttpResponse> confirm_time_mode(const std::string & required_robot = "")
  {
    if (node_.get_parameter("use_sim_time").as_bool() != use_sim_time_ ||
      std::any_of(vehicles_.begin(), vehicles_.end(), [this](const auto & vehicle) {
        return vehicle.node->get_parameter("use_sim_time").as_bool() != use_sim_time_;
      }))
    {
      time_mode_synced_ = false;
      return reply(false, "Web 节点的时间模式与启动参数不同，请停止任务后重新启动 Web", 409);
    }
    const auto modes = read_time_modes(required_robot);
    if (modes.error) {
      return modes.error;
    }
    const bool any_mismatch = std::any_of(modes.values.begin(), modes.values.end(),
      [this](const std::optional<bool> & enabled) {
        return enabled.has_value() && *enabled != use_sim_time_;
      });
    if (any_mismatch) {
      if (const auto error = synchronize_time_mode(modes.values, required_robot)) {
        return error;
      }
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      coordinator_time_synced_ = true;
      for (auto & vehicle : vehicles_) {
        bool all_present = true;
        for (std::size_t i = 0; i < time_mode_nodes_.size(); ++i) {
          if (time_mode_nodes_[i].robot == vehicle.name && !modes.values[i].has_value()) {
            all_present = false;
            break;
          }
        }
        if (all_present) {
          vehicle.time_synced = true;
        }
      }
      const auto now = Clock::now();
      std::size_t online_count = 0;
      std::size_t synced_online = 0;
      for (const auto & vehicle : vehicles_) {
        if (vehicle_online_unlocked(vehicle, now)) {
          ++online_count;
          if (vehicle.time_synced) {
            ++synced_online;
          }
        }
      }
      time_mode_synced_ = coordinator_time_synced_ && online_count > 0 && synced_online == online_count;
    }
    return std::nullopt;
  }

  std::optional<HttpResponse> verify_time_mode(const std::string & required_robot = "")
  {
    if (const auto error = confirm_time_mode(required_robot)) {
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

  std::optional<HttpResponse> synchronize_time_mode(
    const std::vector<std::optional<bool>> & previous,
    const std::string & required_robot)
  {
    std::array<bool, 2> need_sync_vehicle{false, false};
    bool need_sync_shared = false;
    for (std::size_t i = 0; i < previous.size(); ++i) {
      if (!previous[i].has_value() || *previous[i] == use_sim_time_) {
        continue;
      }
      if (time_mode_nodes_[i].robot.empty()) {
        need_sync_shared = true;
      } else {
        for (std::size_t v = 0; v < vehicles_.size(); ++v) {
          if (vehicles_[v].name == time_mode_nodes_[i].robot) {
            need_sync_vehicle[v] = true;
          }
        }
      }
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      if (need_sync_shared) {
        if (mission_received_ == Clock::time_point{} || now - mission_received_ > 3s) {
          return reply(false, "等待协同调度器报告任务状态", 503);
        }
        if (mission_.mission_status == MissionState::RUNNING ||
          std::any_of(mission_.vehicles.begin(), mission_.vehicles.end(),
            [](const auto & vehicle) {return vehicle.active_task_id != 0;}))
        {
          return reply(false, "请先暂停或取消协同任务，并等待当前目标停止", 409);
        }
      }
      for (std::size_t v = 0; v < vehicles_.size(); ++v) {
        const auto & vehicle = vehicles_[v];
        if (!need_sync_vehicle[v]) {
          continue;
        }
        if (vehicle.process_received == Clock::time_point{} || now - vehicle.process_received > 3s) {
          if (required_robot.empty() || vehicle.name == required_robot) {
            return reply(false, vehicle.name + " 进程代理未报告状态", 503);
          }
          need_sync_vehicle[v] = false;
          continue;
        }
        if (vehicle.motion_report_received == Clock::time_point{} ||
          now - vehicle.motion_report_received > 500ms)
        {
          if (required_robot.empty() || vehicle.name == required_robot) {
            return reply(false, vehicle.name + " 运动保护节点未报告状态", 503);
          }
          need_sync_vehicle[v] = false;
          continue;
        }
        if (std::any_of(vehicle.processes.targets.begin(), vehicle.processes.targets.end(),
          [](const auto & target) {return target.running;}) ||
          vehicle.motion_report_active)
        {
          if (required_robot.empty() || vehicle.name == required_robot) {
            return reply(false, "请先停止 " + vehicle.name + " 的运动以及定位、导航、建图和硬件进程", 409);
          }
          // Another vehicle is busy with its own task; don't block required_robot.
          need_sync_vehicle[v] = false;
        }
      }
    }
    const rclcpp::Parameter mode("use_sim_time", use_sim_time_);
    auto set = std::make_shared<SetParametersAtomically::Request>();
    set->parameters = {mode.to_parameter_msg()};
    for (std::size_t i = 0; i < previous.size(); ++i) {
      if (!previous[i].has_value() || *previous[i] == use_sim_time_) {
        continue;
      }
      const auto & target = time_mode_nodes_[i];
      if (!target.robot.empty()) {
        bool allowed = false;
        for (std::size_t v = 0; v < vehicles_.size(); ++v) {
          if (vehicles_[v].name == target.robot && need_sync_vehicle[v]) {
            allowed = true;
          }
        }
        if (!allowed) {
          continue;
        }
      }
      const auto response = call<SetParametersAtomically>(target.set, set, time_mode_service_timeout);
      const bool required = target.robot.empty() ?
        !target.optional :
        (required_robot.empty() || target.robot == required_robot);
      if (!response || !response->result.successful) {
        if (required) {
          return reply(false, target.name + " 未应用时间模式。请检查节点后重试" +
            (response ? "，" + response->result.reason : ""), response ? 409 : 503);
        }
      }
    }
    const auto updated = read_time_modes(required_robot);
    if (updated.error) {
      return *updated.error;
    }
    for (std::size_t i = 0; i < updated.values.size(); ++i) {
      const auto & target = time_mode_nodes_[i];
      const bool required = target.robot.empty() ?
        !target.optional :
        (required_robot.empty() ? updated.values[i].has_value() : (target.robot == required_robot));
      if (required && (!updated.values[i].has_value() || *updated.values[i] != use_sim_time_)) {
        return reply(false, target.name + " 的时间模式尚未一致，请重试", 409);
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
        if (!active_mapping_robot().empty()) {
          return reply(false, "请先停止建图与探索，再启动协同任务", 409);
        }
        if (const auto error = verify_time_mode("")) {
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
      if (!active_mapping_robot().empty()) {
        return reply(false, "请先停止建图与探索，再启动协同任务", 409);
      }
      if (const auto error = verify_time_mode("")) {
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
    const std::string requested_robot = body.value("robot", std::string{});
    const std::string target = body.value("target", std::string{});
    const std::string action = body.value("action", std::string{});

    // Fleet batch control (robot == "all") for cooperative mapping/exploration:
    // starts/stops all currently online vehicles cleanly in one call.
    if (requested_robot == "all" && (target == "mapping" || target == "exploration")) {
      std::vector<Vehicle *> targets_list;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const auto now = Clock::now();
        for (auto & v : vehicles_) {
          if (v.process_received != Clock::time_point{} && now - v.process_received <= 3s) {
            targets_list.push_back(&v);
          }
        }
      }
      if (targets_list.empty()) {
        return reply(false, "当前没有在线的车端进程代理", 503);
      }
      if ((action == "start" || action == "restart") && target == "mapping" && coop_mapping_hook_) {
        coop_mapping_hook_(true);
      }
      json results = json::object();
      std::vector<std::string> ok_robots;
      std::vector<std::string> err_msgs;
      for (Vehicle * v : targets_list) {
        HttpRequest sub = request;
        sub.body = body;
        sub.body["robot"] = v->name;
        const auto res = process_single_vehicle(v, sub, map);
        json parsed_body = json::object();
        if (res.body && !res.body->empty()) {
          try {
            parsed_body = json::parse(*res.body);
          } catch (const json::exception &) {
          }
        }
        results[v->name] = {{"status", res.status}, {"body", parsed_body}};
        if (res.status == 200) {
          ok_robots.push_back(v->name);
        } else {
          err_msgs.push_back(v->name + ": " + parsed_body.value("message", "failed"));
        }
      }
      if (action == "stop" && target == "mapping" && coop_mapping_hook_ && !target_running("mapping")) {
        coop_mapping_hook_(false);
      }
      if (ok_robots.empty()) {
        std::string joined;
        for (std::size_t i = 0; i < err_msgs.size(); ++i) {
          if (i > 0) {joined += "; ";}
          joined += err_msgs[i];
        }
        return reply(false, joined.empty() ? "批量操作失败" : joined, 409);
      }
      std::string summary = (action == "stop" ? "已停止 " : "已启动 ");
      for (std::size_t i = 0; i < ok_robots.size(); ++i) {
        if (i > 0) {summary += ", ";}
        summary += ok_robots[i];
      }
      if (!err_msgs.empty()) {
        summary += "（部分跳过: " + err_msgs.front() + "）";
      }
      return HttpResponse::json({{"ok", true}, {"message", summary}, {"results", results}}, 200);
    }

    auto * vehicle = find(requested_robot);
    if (!vehicle) {
      return reply(false, "invalid robot", 400);
    }
    return process_single_vehicle(vehicle, request, map);
  }

  HttpResponse process_single_vehicle(
    Vehicle * vehicle, const HttpRequest & request, const MapSelection & map)
  {
    const auto & body = request.body;
    auto cmd = std::make_shared<ProcessControl::Request>();
    cmd->target = body.value("target", std::string{});
    cmd->action = body.value("action", std::string{});
    cmd->map_path = body.value("map_path", map.name.value_or(""));
    const std::string default_planner =
      (cmd->target == "mapping" || cmd->target == "exploration") ?
      std::string("coop") : std::string("grid");
    cmd->planner = body.value("planner", default_planner);
    cmd->use_sim = use_sim_time_;
    if (cmd->action == "start" || cmd->action == "restart") {
      // Fleet-wide & per-vehicle boundary checks before touching remote process_agent.
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const auto now = Clock::now();
        const bool is_mapping_target = (cmd->target == "mapping" || cmd->target == "exploration");
        const bool is_nav_target = (cmd->target == "localization" || cmd->target == "navigation");
        if (is_mapping_target) {
          if (mission_.mission_status == MissionState::RUNNING ||
            std::any_of(mission_.vehicles.begin(), mission_.vehicles.end(),
              [](const auto & item) {return item.active_task_id != 0;}))
          {
            return reply(false, "请先停止协同任务，再启动建图或探索", 409);
          }
          if (vehicle_target_running(*vehicle, "localization", now) ||
            vehicle_target_running(*vehicle, "navigation", now))
          {
            return reply(false, "请先停止该车的定位与导航，再启动建图或探索", 409);
          }
          if (cmd->target == "exploration" && !vehicle_target_running(*vehicle, "mapping", now)) {
            return reply(false, "请先启动该车的建图，再启动自主探索", 409);
          }
        }
        if (is_nav_target) {
          if (vehicle_target_running(*vehicle, "mapping", now) ||
            vehicle_target_running(*vehicle, "exploration", now))
          {
            return reply(false, "请先停止该车的建图与探索，再启动定位或导航", 409);
          }
        }
      }
      if (const auto error = verify_time_mode(vehicle->name)) {
        return *error;
      }
      if (cmd->target == "mapping" && coop_mapping_hook_) {
        coop_mapping_hook_(true);
      }
    }
    if (cmd->target == "mapping" && cmd->action == "stop") {
      bool exp_running = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        exp_running = vehicle_target_running(*vehicle, "exploration", Clock::now());
      }
      if (exp_running) {
        auto stop_exp = std::make_shared<ProcessControl::Request>();
        stop_exp->target = "exploration";
        stop_exp->action = "stop";
        stop_exp->use_sim = use_sim_time_;
        call<ProcessControl>(vehicle->agent, stop_exp, 3000ms);
      }
    }
    const auto result = call<ProcessControl>(vehicle->agent, cmd, 3500ms);
    if (!result) {
      return reply(false, "process agent unavailable", 503);
    }
    if (result->ok) {
      bool any_mapping_left = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const auto now = Clock::now();
        for (auto & entry : vehicle->processes.targets) {
          if (entry.target == cmd->target) {
            entry = result->state;
            break;
          }
        }
        if (cmd->target == "navigation") {
          if (cmd->action == "stop") {
            vehicle->clear_tracks();
            vehicle->planner = PlannerHeartbeat{};
            vehicle->nav_stopped_at = now;
          } else {
            vehicle->nav_stopped_at = Clock::time_point{};
          }
        } else if (cmd->target == "localization") {
          if (cmd->action == "stop") {
            vehicle->localization_diag = LocalizationDiag{};
            vehicle->loc_stopped_at = now;
          } else {
            vehicle->loc_stopped_at = Clock::time_point{};
          }
        } else if (cmd->target == "mapping" && cmd->action == "stop") {
          vehicle->mapping_path = {};
        }
        any_mapping_left = target_running_unlocked("mapping", now);
      }
      if (cmd->target == "mapping" && cmd->action == "stop" && !any_mapping_left && coop_mapping_hook_) {
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          coop_map_status_ = nullptr;
          coop_explore_status_ = nullptr;
          coop_explore_markers_ = json::array();
        }
        coop_mapping_hook_(false);
      }
      if (cmd->target == "navigation" && cmd->action != "start") {
        vehicle->robot->navigation_stopped();
      }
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

  HttpResponse grid_terrain_request(const MapSelection & selection, const std::string & preferred_robot)
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!preferred_robot.empty()) {
        for (const auto & vehicle : vehicles_) {
          if (vehicle.name == preferred_robot && vehicle.grid_terrain_wcb1) {
            return HttpResponse::bytes(vehicle.grid_terrain_wcb1, "application/octet-stream");
          }
        }
      }
      for (const auto & vehicle : vehicles_) {
        if (vehicle.grid_terrain_wcb1) {
          return HttpResponse::bytes(vehicle.grid_terrain_wcb1, "application/octet-stream");
        }
      }
    }
    if (selection.entry && !selection.entry->global_map_path.empty()) {
      const auto mesh_path = selection.entry->global_map_path.parent_path() / "GridMapMesh.wcb1";
      std::error_code ec;
      if (std::filesystem::is_regular_file(mesh_path, ec)) {
        const auto mtime = std::filesystem::last_write_time(mesh_path, ec);
        std::lock_guard<std::mutex> lock(map_mutex_);
        if (grid_mesh_path_ != mesh_path || grid_mesh_mtime_ != mtime || !grid_mesh_wcb1_) {
          std::ifstream in(mesh_path, std::ios::binary);
          if (in) {
            auto buffer = std::make_shared<std::string>(
              std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
            if (buffer->size() >= 8 && buffer->compare(0, 4, "WCB1") == 0) {
              grid_mesh_path_ = mesh_path;
              grid_mesh_mtime_ = mtime;
              grid_mesh_wcb1_ = std::move(buffer);
            }
          }
        }
        if (grid_mesh_wcb1_) {
          return HttpResponse::bytes(grid_mesh_wcb1_, "application/octet-stream");
        }
      }
    }
    const json empty_meta = {
      {"layer", "grid_terrain"},
      {"format", "triangles"},
      {"frame_id", "map"},
      {"count", 0},
      {"available", false},
    };
    static const std::vector<float> empty_vec;
    auto empty_payload = std::make_shared<std::string>(
      cloud_response(empty_meta, empty_vec, &empty_vec));
    return HttpResponse::bytes(std::move(empty_payload), "application/octet-stream");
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
    bool running, available, handoff, guard_available, mapping_active, exploration_active, vehicle_synced;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto now = Clock::now();
      available = mission_available_unlocked();
      running = mission_.mission_status == MissionState::RUNNING;
      guard_available = now - vehicle->motion_received <= 500ms && !vehicle->motion.locked;
      mapping_active = vehicle_target_running(*vehicle, "mapping", now);
      exploration_active = vehicle_target_running(*vehicle, "exploration", now);
      vehicle_synced = vehicle->time_synced;
      const bool goals_stopped = std::none_of(mission_.vehicles.begin(), mission_.vehicles.end(),
          [](const auto & item) {return item.active_task_id != 0;});
      handoff = guard_available && !vehicle->motion.nav_permitted &&
        goals_stopped && (vehicle->motion.stopped || vehicle->motion.manual_active);
    }
    if (request.path != "/api/initialpose" && !zero) {
      if (!available) {
        return reply(false, "mission coordinator unavailable", 503);
      }
      if (joystick && exploration_active) {
        return reply(false, "该车正在自主探索，请先停止探索再手动遥控", 409);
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
    if (authorize && (mapping_active || exploration_active)) {
      return reply(false, "该车正在建图或探索，请先停止后再下发导航目标", 409);
    }
    if (authorize || (joystick && !zero && !vehicle_synced)) {
      if (const auto error = authorize ? verify_time_mode(vehicle->name) : confirm_time_mode(vehicle->name)) {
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

  HttpResponse fault_injector_request(const HttpRequest & request)
  {
    if (request.method != "POST") {
      return reply(false, "method not allowed", 405);
    }
    if (!request.body.is_object()) {
      return reply(false, "request must be a JSON object", 400);
    }
    auto * vehicle = find(request.body.value("robot", std::string{}));
    if (!vehicle) {
      return reply(false, "请选择 diff_drive 或 ackermann", 400);
    }
    const auto action = request.body.value("action", std::string{"apply"});
    const std::string label = vehicle->name == "ackermann" ? "阿克曼车" : "差速车";

    if (action == "reset") {
      auto req = std::make_shared<Trigger::Request>();
      const auto res = call<Trigger>(vehicle->fault_reset, req);
      if (!res) {
        return reply(false, label + " 未启动 fault_injector 节点", 503);
      }
      return reply(res->success, res->success ? (label + " 故障注入器已复位") : res->message,
        res->success ? 200 : 409);
    }

    auto set_req = std::make_shared<SetParametersAtomically::Request>();
    auto push_param = [&set_req](const rclcpp::Parameter & p) {
        set_req->parameters.push_back(p.to_parameter_msg());
      };

    if (action == "stop") {
      push_param(rclcpp::Parameter("active", false));
      push_param(rclcpp::Parameter("fault_mode", std::string{"none"}));
      push_param(rclcpp::Parameter("comms_degrade_enabled", false));
    } else if (action == "apply") {
      const auto mode = request.body.value("fault_mode", std::string{"none"});
      const bool active = request.body.value("active", true);
      const bool comms_degrade = request.body.value("comms_degrade_enabled", false);
      push_param(rclcpp::Parameter("fault_mode", mode));
      push_param(rclcpp::Parameter("comms_degrade_enabled", comms_degrade));

      if (request.body.contains("params") && request.body["params"].is_object()) {
        static const std::array<const char *, 19> kDoubleParams = {
          "lidar_drop_rate", "lidar_noise_stddev_m", "lidar_outlier_ratio",
          "lidar_outlier_range_m", "low_cost_max_range_m", "low_cost_fov_deg",
          "drift_rate_x_mps", "drift_rate_y_mps", "drift_rate_z_mps",
          "drift_rate_yaw_rps", "drift_max_xy_m", "drift_max_yaw_rad",
          "comms_drop_rate", "comms_burst_loss_prob", "comms_burst_duration_sec",
          "comms_latency_ms", "comms_jitter_ms", "trigger_after_sec", "duration_sec"
        };
        static const std::array<const char *, 2> kBoolParams = {
          "low_cost_full_mask", "low_cost_publish_empty"
        };
        const auto & p = request.body["params"];
        for (const char * key : kDoubleParams) {
          if (p.contains(key) && p[key].is_number()) {
            const double val = p[key].get<double>();
            if (!std::isfinite(val)) {
              return reply(false, std::string("无效数值参数: ") + key, 400);
            }
            push_param(rclcpp::Parameter(key, val));
          }
        }
        for (const char * key : kBoolParams) {
          if (p.contains(key) && p[key].is_boolean()) {
            push_param(rclcpp::Parameter(key, p[key].get<bool>()));
          }
        }
      }
      push_param(rclcpp::Parameter("active", active));
    } else {
      return reply(false, "未知操作: " + action, 400);
    }

    const auto res = call<SetParametersAtomically>(vehicle->fault_set, set_req);
    if (!res) {
      return reply(false, label + " 未启动 fault_injector 节点", 503);
    }
    if (!res->result.successful) {
      return reply(false, label + " 参数被拒绝: " + res->result.reason, 400);
    }
    return reply(true, action == "stop" ?
      (label + " 已恢复正常（透传）") :
      (label + " 已应用故障注入配置"), 200);
  }

  HttpResponse sim_reset_request(const HttpRequest & request)
  {
    if (request.method != "POST") {
      return reply(false, "method not allowed", 405);
    }
    if (!sim_reset_client_->service_is_ready()) {
      return reply(false, "未检测到仿真重置服务 /sim/reset_world", 503);
    }
    auto req = std::make_shared<Trigger::Request>();
    const auto res = call<Trigger>(sim_reset_client_, req, 8000ms);
    if (!res) {
      return reply(false, "调用 /sim/reset_world 超时或失败", 503);
    }
    if (!res->success) {
      return reply(false, res->message.empty() ? "仿真端重置失败" : res->message, 409);
    }
    return reply(true, res->message.empty() ? "仿真端已重置" : ("仿真端已重置: " + res->message), 200);
  }

  std::optional<HttpResponse> route(const HttpRequest & request, const MapSelection & map)
  {
    const auto & path = request.path;
    if (path == "/api/sim/reset") {
      return sim_reset_request(request);
    }
    if (path == "/api/coop/fault_injector") {
      return fault_injector_request(request);
    }
    if (path == "/api/coop/map" && request.method == "GET") {
      return map_request(map);
    }
    if (path == "/api/coop/grid_terrain" && request.method == "GET") {
      return grid_terrain_request(map, query(request, "robot"));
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
  bool coordinator_time_synced_{false};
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
  rclcpp::Client<Trigger>::SharedPtr sim_reset_client_;
  rclcpp::Subscription<MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr coop_map_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr coop_explore_status_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr coop_explore_markers_sub_;
  json coop_map_status_ = nullptr;
  Clock::time_point coop_map_status_received_{};
  json coop_explore_status_ = nullptr;
  Clock::time_point coop_explore_status_received_{};
  json coop_explore_markers_ = json::array();
  Clock::time_point coop_explore_markers_received_{};
  std::function<void(bool)> coop_mapping_hook_;
  std::mutex map_mutex_;
  std::filesystem::path map_path_;
  json map_points_ = json::array();
  json ground_points_ = json::array();
  std::filesystem::path grid_mesh_path_;
  std::filesystem::file_time_type grid_mesh_mtime_{};
  std::shared_ptr<const std::string> grid_mesh_wcb1_;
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

void DualControl::set_coop_mapping_hook(std::function<void(bool ensure_running)> hook)
{
  impl_->coop_mapping_hook_ = std::move(hook);
}

bool DualControl::busy() const {return impl_->busy();}
bool DualControl::map_in_use() const {return impl_->map_in_use();}
bool DualControl::target_running(const std::string & target) const
{
  return impl_->target_running(target);
}
std::string DualControl::active_mapping_robot() const
{
  return impl_->active_mapping_robot();
}
json DualControl::mapping_state() const
{
  return impl_->mapping_state();
}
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
